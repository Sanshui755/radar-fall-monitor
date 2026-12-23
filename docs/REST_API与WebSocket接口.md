# REST API 与 WebSocket 接口（定案）

> 状态：**已定案**（2026-10-13）
> 决策来源：工单《补齐 6 份前置文档》(issues/09-6.md) 的执行缺口，依《文档体系与唯一真源》(issues/07-untitled.md) 立为权威文档 **A8**
> 上游依据：`docs/通信协议_内部帧与MQTT主题表.md`（A1，事件/状态/ack 字段）、`docs/判定与报警时效口径.md`（A3，告警级别与事件阶段）
> 本文是**唯一真源**：后端接口与前端调用以本文为准。系统设计说明 §8.2 只保留路径表并引用本文。

---

## 0. 定位与前端数据来源

家属端**不直接订阅 MQTT**，只与后端交互：

```text
设备 ──MQTT──► 后端（唯一订阅者与校验者）
                 ├─ 持久化 SQLite
                 ├─ REST API   → 前端拉取（历史、状态、分页）
                 └─ WebSocket  → 前端实时推送（新事件、状态变化）
```

**为什么前端不直连 MQTT**：MQTT 主题携带设备维度与原始字段，让浏览器直连会暴露 Broker、绕过鉴权、且无法做事件去重与状态落库。**后端是唯一可信入口。**

> **接口冻结原则**：本文一经定案，后端与前端可**并行开工**；任何字段增删须先改本文（A8），再同步两侧。

---

## 1. 通用约定

| 项 | 约定 |
|---|---|
| 基础路径 | `/api` |
| 传输 | 首轮 **HTTP + WS 明码**（与 A1 §4.2 的 MQTT 1883 一致）；第二阶段 **HTTPS + WSS**。**部署形态、TLS 与证书一律以 A1 §4.3 为准**（docs/通信协议_内部帧与MQTT主题表.md） |
| 编码 | 请求与响应均为 `application/json; charset=utf-8` |
| 鉴权 | **JWT Bearer**：`Authorization: Bearer <token>`。除 `/api/auth/login` 外**全部**需要 |
| 时间格式 | **ISO 8601 带时区**，如 `2026-11-05T14:23:07.512+08:00`（与 A1 一致）。例外（2026-10-25 定口径）：`sensor_samples.ts` 与 §3.2 samples 接口的 `ts` **统一 UTC Z**（如 `2026-11-05T06:23:07.000Z`） |
| 分页 | 游标式：请求 `?limit=&cursor=`，响应含 `next_cursor`（`null` 表示结束）。默认 `limit=50`，上限 200 |
| `device_id` | 小写字母数字，如 `bath01`；与 MQTT 主题段一致 |
| 事件状态 | `active` / `acknowledged` / `cancelled` / `resolved` |
| 告警级别 | `L1` / `L2` / `L3`，页面显示为 提示 / 预警 / 紧急 |

### 1.1 统一响应包装

**成功**

```json
{ "ok": true, "data": { }, "next_cursor": null }
```

**失败**

```json
{ "ok": false, "error": { "code": "EVENT_NOT_FOUND", "message": "事件不存在", "detail": {} } }
```

### 1.2 错误码

| HTTP | `code` | 含义 |
|---:|---|---|
| 400 | `BAD_REQUEST` | 参数缺失或格式错误 |
| 400 | `BAD_CURSOR` | 分页游标非法 |
| 401 | `UNAUTHORIZED` | 未登录或 token 缺失 |
| 401 | `TOKEN_EXPIRED` | token 过期，需重新登录 |
| 401 | `BAD_CREDENTIALS` | 账号或密码错误 |
| 403 | `FORBIDDEN` | 无权访问该设备／事件；`guest` 角色调用写接口（见 §3.1 `user.role`） |
| 404 | `DEVICE_NOT_FOUND` | 设备不存在 |
| 404 | `EVENT_NOT_FOUND` | 事件不存在 |
| 404 | `NOT_FOUND` | 未知 `/api/*` 路径（返回 JSON 信封而非 HTML；2026-10-25 补录） |
| 409 | `INVALID_STATE_TRANSITION` | 事件状态不允许该操作（如已 `resolved` 再 `ack`） |
| 429 | `RATE_LIMITED` | 登录尝试过多 |
| 500 | `INTERNAL` | 服务端错误 |

> **安全约定**：登录失败一律返回 `BAD_CREDENTIALS`，**不区分"账号不存在"与"密码错误"**，避免账号枚举。

---

## 2. 数据模型

### 2.1 Device

```json
{
  "device_id": "bath01",
  "name": "卫生间节点",
  "room": "卫生间",
  "online": true,
  "last_seen": "2026-11-05T14:23:07.512+08:00",
  "alarm_level": "none",
  "fw": { "esp32": "0.1.0", "stm32": "0.1.0" }
}
```

| 字段 | 类型 | 说明 |
|---|---|---|
| `device_id` | string | 主键 |
| `name` / `room` | string | 展示名与房间，可由设置页修改 |
| `online` | boolean | 由心跳超时（>90 s 未收到 `state`）或收到 LWT 置 `false` |
| `last_seen` | string | 最近一次心跳时间 |
| `alarm_level` | enum | `none` / `L1` / `L2` / `L3` |
| `fw` | object | 固件版本，来自 A1 §5.2 的 `state` |

### 2.2 DeviceState（设备详情）

在 `Device` 之外附加链路与传感器诊断位：

```json
{
  "device_id": "bath01",
  "online": true,
  "last_seen": "…",
  "radar": { "present": true, "height_m": 1.94, "link_ok": true },
  "pir_active": false,
  "mq2": { "raw": 412, "over": false },
  "mq4": { "raw": 388, "over": false },
  "voice_ok": true,
  "link_stm32": true,
  "alarm_level": "none"
}
```

> `radar.link_ok` 与 `link_stm32` **必须暴露给前端**：否则"雷达正常但本地报警哑掉"这类故障完全隐形（见 A1 §5.2）。

### 2.3 Event

```json
{
  "event_id": "bath01-00001234",
  "device_id": "bath01",
  "type": "fall",
  "severity": "L3",
  "status": "active",
  "timestamp": "2026-11-05T14:23:07.512+08:00",
  "received_at": "2026-11-05T14:23:08.021+08:00",
  "source": "stm32",
  "sensor_type": "mmwave",
  "stay_seconds": 0,
  "offline_replayed": false,
  "payload": {
    "stage": "local_alarm",
    "t_radar_ms": 15000,
    "t_local_ms": 180,
    "tx2_confirmed": true
  }
}
```

| 字段 | 类型 | 说明 |
|---|---|---|
| `event_id` | string | 主键；`{device_id}-{8位十进制}`，**设备内单调递增且掉电保持** |
| `type` | enum | `fall` / `stay` / `help` / `activity` / `environment`（**不带 `event/` 前缀**） |
| `severity` | enum | `L1` / `L2` / `L3` |
| `status` | enum | 见 §1 通用约定 |
| `timestamp` | string | **设备时间**（ESP32 经 SNTP 校时） |
| `received_at` | string | **后端接收时间**；无网补传时二者差异即断网时长 |
| `source` | enum | `stm32` / `esp32` |
| `sensor_type` | enum | `mmwave` / `pir` / `mq2` / `mq4` / `voice` |
| `stay_seconds` | number | 仅 `type=stay` 有意义，其余为 0 |
| `offline_replayed` | boolean | 是否为断网补传 |
| `payload` | object | 按 `type` 各自定义，见 A1 §5.1 |

### 2.4 SensorSample

```json
{ "device_id": "bath01", "ts": "2026-11-05T14:23:00.000+08:00", "kind": "mq2", "value": 412, "over": false }
```

| 字段 | 类型 | 说明 |
|---|---|---|
| `kind` | enum | `pir` / `mq2` / `mq4` / `radar_height` |
| `value` | number | ADC 原始值（**分压后的读数**）／高度（m）／PIR 为 0 或 1 |
| `over` | boolean | 是否越阈值（仅 MQ 有） |

> **不换算 ppm、不输出"浓度"**（与设计说明口径一致）。前端趋势图纵轴标注"相对值"。

---

## 3. REST 接口

#### `GET /api/health`

运维探活，**无需鉴权**，无业务字段。

**响应 200**：`{ "ok": true, "data": { "status": "ok", "now": "<ISO 8601>" } }`

（2026-10-25 补录）

### 3.1 认证

#### `POST /api/auth/login`

**请求**
```json
{ "username": "family", "password": "••••••" }
```

**响应 200**
```json
{
  "ok": true,
  "data": {
    "token": "eyJhbGciOi…",
    "expires_in": 43200,
    "user": { "username": "family", "display_name": "家属", "role": "family" }
  }
}
```

| 字段 | 说明 |
|---|---|
| `token` | JWT，后续放入 `Authorization` 头 |
| `expires_in` | 秒；首轮 12 h |
| `user.role` | 账号角色：`family` 可读写；`guest` **只读**——GET 全部放行，写接口（`PATCH /api/devices/:id`、`POST /api/events/:id/ack`、`/resolve`）返回 `403 FORBIDDEN`。角色存于 users 表并随 `requireAuth` 每次请求从库中读取，**改角色立即生效，无需等 token 过期**（2026-10-25 补录只读访客） |

**失败**：`401 BAD_CREDENTIALS`；连续失败 5 次转 `429 RATE_LIMITED`。限流按 **username 与来源 IP 双维度**计数（IP 维度阈值为 username 阈值的 4 倍，防恶意锁号；本机回环地址豁免 IP 维度）。2026-10-25 补录。

#### `POST /api/auth/logout`

**响应 200**：`{ "ok": true, "data": { "logged_out": true } }`

> 首轮用无状态 JWT，登出由前端丢弃 token 实现；后端仅记录审计。

### 3.2 设备

#### `GET /api/devices`

**响应 200**
```json
{ "ok": true, "data": [ { "device_id": "bath01", "name": "卫生间节点", "room": "卫生间",
  "online": true, "last_seen": "…", "alarm_level": "none" } ] }
```

#### `GET /api/devices/:id/state`

**响应 200**：`data` 为 §2.2 的 DeviceState
**失败**：`404 DEVICE_NOT_FOUND`

#### `GET /api/devices/:id/samples?from=&to=&kind=`

| 参数 | 必填 | 说明 |
|---|---|---|
| `from` / `to` | 否 | ISO 8601；默认最近 24 h |
| `kind` | 否 | 过滤某一路：`pir` / `mq2` / `mq4` / `radar_height` |
| `limit` / `cursor` | 否 | 分页。`cursor` 为上一页响应 `next_cursor` 原样回传（服务端不透明串，base64），与 `limit` / `from` / `to` 可组合使用；升序翻页，非法 cursor 返回 `400 BAD_CURSOR` |

**响应 200**（`ts` 统一 UTC Z，2026-10-25 定口径；降采样行 `ts` 为 1 min 桶起点）
```json
{ "ok": true, "data": [
  { "ts": "2026-11-05T06:23:07.000Z", "kind": "mq2", "value": 412, "over": false },
  { "ts": "2026-11-05T06:23:08.000Z", "kind": "pir",  "value": 0,   "over": null }
], "next_cursor": null }
```

> **采样降采样约定**：区间 > 6 h 时后端自动按 1 min 聚合（取平均，`over` 取"区间内是否曾越限"），避免前端拉回巨量点；命中时响应带 **`X-Downsampled: 1min`** 头，未命中为 `none`（2026-10-25 补录）。

#### `PATCH /api/devices/:id`

用于设置页修改房间名与展示名。

**请求**：`{ "name": "卫生间节点", "room": "卫生间" }`（字段可选）
**响应 200**：返回更新后的 `data`（§2.1 结构）
**失败**：`404`、`400 BAD_REQUEST`

### 3.3 事件

#### `GET /api/events`

| 参数 | 必填 | 说明 |
|---|---|---|
| `from` / `to` | 否 | ISO 8601 时间范围；默认最近 7 天 |
| `type` | 否 | 逗号分隔多值：`fall,stay,help,activity,environment` |
| `status` | 否 | 逗号分隔多值：`active,acknowledged,cancelled,resolved` |
| `severity` | 否 | `L1,L2,L3` |
| `device_id` | 否 | 多节点时过滤 |
| `limit` / `cursor` | 否 | 分页 |

**响应 200**：`data` 为 Event 数组（§2.3），**按 `timestamp` 倒序**（最新在前）

#### `GET /api/events/:id`

**响应 200**：`data` 为单条 Event，附加 `status_history`：

```json
{
  "ok": true,
  "data": {
    "event_id": "bath01-00001234",
    "type": "fall",
    "status": "acknowledged",
    "status_history": [
      { "status": "active",       "at": "2026-11-05T14:23:08.021+08:00", "by": "system" },
      { "status": "acknowledged", "at": "2026-11-05T14:24:10.500+08:00", "by": "family" }
    ]
  }
}
```

> `status_history` 是**事件详情页的核心价值**：家属要知道"报警什么时候被谁处理了"。

#### `POST /api/events/:id/ack` · 确认已看到

**请求**：`{}`（无体）或 `{ "note": "已电话联系" }`
**响应 200**：返回更新后的 Event

| 前置状态 | 结果 |
|---|---|
| `active` | → `acknowledged` |
| `acknowledged` | 幂等成功（返回当前值） |
| `cancelled` / `resolved` | `409 INVALID_STATE_TRANSITION` |

#### `POST /api/events/:id/resolve` · 标记已处理

**请求**：`{ "note": "已到场确认无碍" }`
**响应 200**：返回更新后的 Event
**允许转换**：`active` / `acknowledged` / `cancelled` → `resolved`；已是 `resolved` 幂等成功。

> **前端确认动作会经后端 → MQTT `ack` 下发设备**（A1 §4），用于停止本地声光。若设备离线，后端记录该确认状态并在设备重连时补发。

### 3.4 状态转换图（后端校验依据）

```text
active ──ack──► acknowledged ──resolve──► resolved
   │                  │
   └────── resolve ───┘
   │
   └──（设备侧语音/按键取消）──► cancelled ──resolve──► resolved
```

---

## 4. WebSocket 实时推送

### 4.1 连接

| 项 | 约定 |
|---|---|
| 路径 | `ws://<host>/ws` |
| 鉴权 | **首帧**发送 `auth`（不把 token 放查询串，避免进日志） |
| 心跳 | 服务端每 30 s 发 `ping`，客户端回 `pong` |
| 断线 | 客户端指数退避重连（1s / 2s / 4s … 上限 30 s）；**重连后必须用 REST 补齐空窗**（见 §4.4） |

### 4.2 客户端 → 服务端

```json
{ "action": "auth", "token": "eyJhbGciOi…" }
{ "action": "subscribe", "topics": ["events", "device.bath01"] }
{ "action": "pong" }
```

> **2026-10-25 注销** `set_status` action：实现从未接线且无客户端使用（前端状态变更走 REST §3.3 的 ack/resolve），不再支持。

### 4.3 服务端 → 客户端

```json
{ "type": "auth_ok",   "data": { "user": "family" } }
{ "type": "error",     "data": { "code": "UNAUTHORIZED", "message": "…" } }
{ "type": "subscribed", "data": { "topics": ["events", "device.bath01"] } }
{ "type": "event",     "data": { "event": { } } }
{ "type": "event_update", "data": { "event_id": "…", "status": "acknowledged", "at": "…" } }
{ "type": "device_state", "data": { } }
{ "type": "ping" }
```

> `subscribed` / `ping` 为 2026-10-25 补录（实现一直存在，文档漏列）：`subscribed` 回显本次 `subscribe` 的 `topics`；`ping` 为心跳帧，**无 `data` 字段**，客户端回 `{ "action": "pong" }`。

- `event` 的 `data.event` 与 REST §2.3 **完全同构**（同一序列化函数，避免两侧字段漂移）；
- `event_update` 只发增量（状态变更），不重发整条事件；
- `device_state` 在设备心跳或链路位变化时推送（§2.2 结构）。

### 4.4 断线补齐（必须实现）

**规则**：WebSocket 只保证"在线期间的实时性"，**不保证不丢**。前端在每次重连成功后必须调用：

```
GET /api/events?from=<last_event_timestamp>-1s&to=<now>&status=active,acknowledged
```

以补回断线期间的事件。**这是"页面刷新或断线后通过 REST 补齐历史数据"的具体落地方式。**

---

## 5. 后端订阅 MQTT 的处理规则（供后端实现）

| 步骤 | 规则 |
|---|---|
| 1 | 订阅 `elder/+/event/#` 与 `elder/+/state`（A1 §4） |
| 2 | 校验主题段与载荷 `device_id` **一致**，不符即拒并记日志 |
| 3 | 校验 `event_id` 格式与单调性（同设备序号须严格递增；**序号 ≤ 已有最大序号即拒收**——不落库、不 ack、记日志）；**以 `event_id` 幂等去重**，去重判定先于单调性判定（QoS 1 重复与断网补传走同一路径）。违反处置 2026-10-25 明确 |
| 4 | 落库 `events`；写入 `received_at` |
| 5 | 经 WebSocket 推 `event` 给已鉴权客户端 |
| 6 | `state` 更新设备在线状态、`last_seen`、各链路位；**超 90 s 未收到 `state` 视为离线** |
| 7 | 收到 LWT 载荷（`online=false, reason=lwt`）立即置离线并推送 `device_state` |

---

## 6. 数据表（SQLite，首轮）

| 表 | 关键列 |
|---|---|
| `users` | `id`, `username`(uniq), `password_hash`, `display_name`, `role`（`family`/`guest`，默认 `family`，2026-10-25 补录）, `created_at` |
| `devices` | `device_id`(pk), `name`, `room`, `online`, `last_seen`, `alarm_level`, `fw_esp32`, `fw_stm32`, `radar_present`, `radar_height_m`, `radar_link_ok`, `pir_active`, `mq2_raw`, `mq2_over`, `mq4_raw`, `mq4_over`, `voice_ok`, `link_stm32`, `updated_at`（2026-10-25 按实现补全） |
| `events` | `event_id`(pk), `device_id`, `type`, `severity`, `status`, `timestamp`, `received_at`, `source`, `sensor_type`, `stay_seconds`, `offline_replayed`, `payload_json` |
| `event_status_log` | `id`, `event_id`(fk), `status`, `at`, `by` —— 支撑 §3.3 的 `status_history` |
| `sensor_samples` | `id`, `device_id`, `ts`（统一 UTC Z，2026-10-25 定口径）, `kind`, `value`, `over` |

索引：`events(timestamp)`、`events(status)`、`events(device_id, timestamp)`、`sensor_samples(device_id, kind, ts)`、`event_status_log(event_id)`（2026-10-25 补录）。

> **不建 `tracks` 表**（轨迹功能已砍出首轮，见 issues/08-untitled.md）。

---

## 7. 与既有文档的关系

- **系统设计说明 §8.2**：路径表保留，改为引用本文；`GET /api/devices/:id/track` 已删除；
- **A1（通信协议_内部帧与MQTT主题表）**：设备↔后端链路，本文是其后端对外接口；两者字段必须一致，**本文 §2.3 与 A1 §5.1 同源**；
- **A3（判定与报警时效口径）**：`severity` 与事件 `stage` 取值来自 A3 §5 与 §2；
- **实施计划 §5.1**：原"API 草案（路径／请求／响应／错误码）"缺口**由本文补齐**。

---

## 8. 未决（不阻塞并行开工）

- [x] ~~TLS/WSS 与部署形态（局域网 vs 公网）~~ ——**已结清（2026-10-15）**，见 A1 §4.3《连接层与部署形态》（docs/通信协议_内部帧与MQTT主题表.md）；本文只锁首轮明码，第二阶段为 HTTPS + WSS；
- [ ] token 有效期与刷新机制（首轮 12 h 无刷新）；
- [ ] 多用户与角色权限（首轮单家属账号）；
- [ ] 事件保留策略与归档（首轮不清理）。
