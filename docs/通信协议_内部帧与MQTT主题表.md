# 通信协议：STM32 ↔ ESP32-S3 内部帧 与 MQTT 主题表

> 状态：**已定案**（2026-10-13）
> 决策来源：工单《定案：STM32↔ESP32 内部帧与 MQTT 主题表》(issues/04-stm32-esp32-mqtt.md)
> 上游依据：《LD6002C 跌倒检测模组规格书 V1.1》《LD6002C 跌倒检测串口协议文档》
> 本文是**唯一真源**：帧格式与主题表以本文为准，其余文档一律引用，不再各自内联一份。

---

## 0. 三条链路必须分清（审计 P1-1 的根治）

系统里有**两段完全不同的串口链路**，此前文档把它们混为一谈，导致「雷达用 TinyFrame、节点内部却自定 CRC16 帧」看起来像矛盾。实际不是矛盾，是两条链路：

| 链路 | 两端 | 协议 | 真源文档 |
|---|---|---|---|
| **链路 A：雷达链路** | LD6002C ⇄ ESP32-S3 | **TinyFrame**（厂商协议，不可改） | `docs/通信协议_LD6002C_TF帧.md` |
| **链路 B：节点内部链路** | STM32F103 ⇄ ESP32-S3 | **本项目自定义二进制帧 + CRC16**（本文定义） | 本文 §1–§3 |
| **链路 C：上行链路** | ESP32-S3 ⇄ MQTT Broker ⇄ 后端 | **MQTT + JSON** | 本文 §4–§6 |

**关键区分（必须记住）**：雷达链路的 TYPE 码（`0x0E02`/`0x0E0E`/`0x0F09`）与内部链路的命令码（`0x01`/`0x10`…）**分属两条链路，编码空间互不相干**，不得互相套用。ESP32-S3 是唯一同时面对两条链路的器件：对雷达用 TF 状态机，对 STM32 用本文 §1 的定长头 + CRC16 帧。

> 关于「说好的 TinyFrame 去哪了」：TinyFrame 只存在于**链路 A**。T03 研究工单的产出就是这条链路的解析规格；本文不重复它，只规定链路 B 与 C。

---

## 1. 链路 B：STM32 ↔ ESP32-S3 内部帧格式（定案）

### 1.1 帧结构

```text
偏移  长度  字段            说明
 0     2    HEAD 帧头       固定 0xEB 0x90（区别于雷达 SOF=0x01，便于共线/日志排查）
 2     1    VERSION         协议版本，当前 0x01
 3     2    SEQ             帧序号，大端，0~65535 循环
 5     1    CMD             命令码（见 §2）
 6     2    LEN             负载长度，大端，0~256
 8     4    TICK            发送方 1 ms 运行计数，小端（用于时延测量与丢帧判断）
12   LEN    DATA            负载，格式见 §2
12+LEN 2     CRC16          覆盖 HEAD..DATA 全部字节，小端，算法见 §3
```

整帧长度 = `14 + LEN` 字节。`LEN = 0` 时无 DATA，CRC 覆盖 12 字节。

**字段定案要点**

| 项 | 定案 | 理由 |
|---|---|---|
| 帧头 | 2 字节 `0xEB 0x90` | 雷达 TF 的 SOF 是 `0x01`；内部帧避开 `0x01`，串口日志里一眼能分清两条链路 |
| `SEQ` | **2 字节大端**（0~65535 循环） | 原设计写 1 字节；232 字节预算下 1 字节回绕太快，补传判断易误判。2 字节回绕窗口足够覆盖一次断网 |
| `LEN` | 2 字节大端，**上限 256** | 节点内部帧没有长负载（最大是 0x14 语音播报文本）；256 上限让接收缓冲固定 270 字节即可 |
| `TICK` | 4 字节小端，**必填**（不是可选） | 报警延迟要拆成「雷达判定时延」与「判定→声光动作时延」，需要单调时基 |
| 校验 | **CRC16/MODBUS**（不是异或） | 链路 B 是自定义链路，用标准 CRC16 比雷达的异或取反更强；两者不必统一 |
| 字节序 | 头部大端、`TICK` 与 `DATA` 小端 | 与雷达 TF 的既有习惯保持一致，减少固件里的序转换错误 |

### 1.2 接收端状态机要求

接收方（两端对称实现）必须：

1. 按字节流扫描 `0xEB 0x90` 同步；
2. 收齐固定头后先验 `VERSION` 与 `LEN ≤ 256`，不合法立即丢弃并重新同步；
3. 按 `LEN` 收齐 DATA 后算 CRC16，失败丢弃整帧、从下一个 `0x90` 之后重新同步；
4. **整帧超时**：开始收帧后 100 ms 未收齐则丢弃，避免半包永久挂起；
5. 丢帧不得阻塞主循环；连续 N 次（建议 5）通信失败时，ESP32 侧上报 `state.link_stm32 = false`。

---

## 2. 链路 B 命令码与负载格式（定案）

命令码保持原设计的 9 条，**补全每条的数据格式**，并消除 `0x01` 在两条链路里都出现的歧义（本链路 `0x01` 仅表示「雷达状态转发」，雷达链路的 `0x0E02` 等只出现在 ESP32 内部解析后）。

| CMD | 名称 | 方向 | DATA 格式（小端） | 说明 |
|---|---|---|---|---|
| `0x01` | 雷达状态转发 | ESP32 → STM32 | `u8 present; u8 is_fall; f32 height_m; u8 source;` = 7 B | `source`: 0=UART, 1=TX2 硬线, 2=两者一致。ESP32 已解析完 TF，STM32 只能看到规范化后的结果 |
| `0x02` | PIR 活动状态 | STM32 → ESP32 | `u8 pir_active; u16 active_ms;` = 3 B | 活动辅助，不参与跌倒主判定 |
| `0x03` | MQ 环境读数 | STM32 → ESP32 | `u8 ch; u16 raw_adc; u8 over_threshold;` = 4 B | `ch`: 2=MQ-2, 4=MQ-4；只报相对值与越限，不报「浓度」 |
| `0x04` | 语音模块结果 | STM32 → ESP32 | `u8 voice_cmd;` = 1 B | 1=呼救词, 2=取消词, 3=应答 |
| `0x10` | 跌倒事件 | STM32 → ESP32 | `u8 stage; u8 severity; u32 t_radar_ms; u32 t_local_ms; u8 flags;` = 11 B | `stage`: 1=候选, 2=本地报警, 3=已确认上报, 4=已取消；`flags` bit0=TX2 证实, bit1=语音/按键取消 |
| `0x11` | 取消本地报警 | ESP32 → STM32 | 无（LEN=0） | 家属端或后端下发的取消 |
| `0x12` | 接收确认/重传请求 | 双向 | `u16 acked_seq; u8 result;` = 3 B | `result`: 0=OK, 1=CRC 错, 2=未知 CMD。**用于 0x10/0x13 两条关键帧的端到端确认** |
| `0x13` | 久滞事件 | STM32 → ESP32 | `u8 stage; u8 severity; u32 stay_seconds; u8 scene;` = 7 B | `stage`: 1=观察, 2=预警, 3=无应答；`scene`: 1=卫浴, 2=卧室 |
| `0x14` | 语音播报指令 | ESP32 → STM32 | `u8 phrase_id; u8 resp_timeout_s;` = 2 B | `phrase_id` 映射到 SU-03T 词条；`resp_timeout_s` 为等待语音/按键应答秒数 |

**可靠性的关键决定**：只有 `0x10`（跌倒）与 `0x13`（久滞）两条帧走「**发送方等 `0x12` 确认，200 ms 未确认则重发，最多 3 次**」；其余帧（传感器状态类）丢一帧无妨，不重传。这避免了整条链路因为重传风暴而拥塞。

---

## 3. CRC16 算法（定案）

采用 **CRC16/MODBUS**：多项式 `0xA001`（反射 0x8005），初值 `0xFFFF`，输入/输出均反射，无最终异或。发送方计算结果按**小端**写入 CRC 字段。

```c
uint16_t crc16_modbus(const uint8_t *buf, uint16_t len) {
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < len; i++) {
        crc ^= buf[i];
        for (uint8_t b = 0; b < 8; b++) {
            if (crc & 0x0001) { crc = (crc >> 1) ^ 0xA001; }
            else              { crc >>= 1; }
        }
    }
    return crc;
}
```

发送方校验范围 = `HEAD` 起、到 `DATA` 末字节止（即偏移 0 到 `11 + LEN`）。

---

## 4. 链路 C：MQTT 主题表（定案，共 7 条）

统一前缀 `elder/{device_id}/`。`device_id` 为设备烧录的短编号（如 `bath01`），小写字母数字，**不含 `/`、`+`、`#`**。

| # | 主题 | 方向 | 用途 | QoS | Retain |
|---|---|---|---|---|---|
| 1 | `elder/{device_id}/event/fall` | 设备 → 后端 | 跌倒事件 | 1 | 否 |
| 2 | `elder/{device_id}/event/stay` | 设备 → 后端 | 久滞事件（观察/预警/无应答） | 1 | 否 |
| 3 | `elder/{device_id}/event/help` | 设备 → 后端 | 语音呼救事件 | 1 | 否 |
| 4 | `elder/{device_id}/event/activity` | 设备 → 后端 | 活动辅助事件 | 1 | 否 |
| 5 | `elder/{device_id}/event/environment` | 设备 → 后端 | 环境超限预警 | 1 | 否 |
| 6 | `elder/{device_id}/state` | 设备 → 后端 | 心跳、在线状态、传感器状态 | 1 | **是** |
| 7 | `elder/{device_id}/ack` | 双向 | 事件确认与处理结果回执 | 1 | 否 |

**后端订阅表达式（定案）**

```text
elder/+/event/#     事件类，QoS 1
elder/+/state       状态类，QoS 1
```

**为什么事件主题不 Retain**：事件是时序事实，Retain 会让新订阅者/重连的家属端**每次都重放最后一条旧报警**，制造假警。状态主题必须 Retain——家属端一上线就要立刻看到设备在线与否。

**为什么 `ack` 不 Retain**：回执是一次性结果，保留无意义且会误导处理状态。

### 4.1 QoS 定案理由

全部 7 条取 **QoS 1（至少一次）**。安全类事件不能丢，QoS 0 会丢、QoS 2 握手开销高于本场景价值；配合后端 `event_id` 幂等去重，QoS 1 的重复投递被无害吸收。

### 4.2 遗嘱（LWT）与连接参数（定案，补审计缺失项）

**遗嘱消息**：设备异常掉线（断电、Wi-Fi 丢失、崩溃）时由 Broker 代发，这是「设备离线」能被后端**立即**知道的唯一机制：

| 项 | 值 |
|---|---|
| LWT 主题 | `elder/{device_id}/state` |
| LWT QoS / Retain | QoS 1 / **Retain 是** |
| LWT 载荷 | `{"device_id":"…","online":false,"reason":"lwt","ts":…}` |

**连接参数**

| 项 | 值 | 说明 |
|---|---|---|
| Keep Alive | 60 s | 设备每 30 s 发一次心跳（state 主题），留一倍余量 |
| 客户端 ID | `{device_id}-node` | 固定，避免重连产生幽灵会话 |
| Clean Session | `true`（首轮） | 可靠性由应用层 `event_id` + 本地缓存保证，不依赖 Broker 会话持久化 |
| 传输 | 首轮 **明码 1883**；第二阶段 **TLS 8883**（部署形态见 **§4.3**） | 阶段划分、TLS 证书、鉴权与回退**全部以 §4.3 为准** |

---

### 4.3 连接层与部署形态（定案，2026-10-15）

> 决策来源：工单《定案：后端与前端的部署形态（局域网／公网、TLS、Broker 位置）》(issues/13-tls-broker.md)；执行规格见 `issues/14-untitled.md`。
> 本节**只加连接层，不动 §4 的主题表、QoS、Retain、LWT 与 §5 的消息字段**——协议结构以 §4/§5 为准，连接层以本节为准。

**一句话**：**首轮局域网明码 1883，第二阶段公网 TLS 8883。** 一套代码、两种部署（本地档／云端档），代码零分支，只由外部配置区分。

#### 4.3.1 两个阶段（定案）

| 阶段 | 时点 | 部署 | MQTT | 家属端 |
|---|---|---|---|---|
| **第一阶段（本地档）** | W4–W7 | 本机／局域网一台主机跑 Broker＋后端＋前端 | **明码 1883** | 同 Wi-Fi 访问 |
| **第二阶段（云端档）** | 切换最迟 **W8 初** | 云主机同机跑 Broker＋后端＋前端 | **TLS 8883** | 任意网络 `https://` |

- **采购（服务器＋域名）最迟 W6 尾**，切换完成最迟 W8 初（与端到端验收同周，须预留调试缓冲）。
- 第一阶段**不推翻**：§4.2 的「首轮明码 1883」在 W4–W7 依然有效，TLS 是其**之上的连接层升级**，故 §4.2 无需回溯改写。
- **切换 = 改三个配置值**（host／port／TLS 开关），不改协议结构、不动主题表与字段。

#### 4.3.2 传输安全（定案：全链路 TLS，不自签）

| 段 | 第二阶段取值 | 证书 |
|---|---|---|
| 设备 → Broker | `mqtts://<域名>:8883` | 公开 CA（Let's Encrypt） |
| 浏览器 → 后端（REST） | `https://<域名>/api` | 同上，**同一张证书** |
| 浏览器 → 后端（WebSocket） | `wss://<域名>/ws` | 同上 |

- **MQTT、REST、WebSocket 三段同时上 TLS**，不允许部分加密。
- **一律使用公开 CA，不使用自签证书**：自签会使浏览器在答辩现场弹「不安全」警告，且设备侧需手写指纹或自定义 CA 校验。
- ~~**域名是硬前置**：Let's Encrypt 不签发 IP 证书。~~ **2026-10-23 更正：该前提已不成立。** Let's Encrypt 自 2026-01-15 起**向公众签发 IP 地址证书**（必须搭配 `shortlived` 6 天档 profile），Certbot 5.3+ 用 `--ip-address` 申请。实测已签出 `SAN IP:SERVER_IP` 的可信证书并同时服务 443 与 8883（详见 §4.3.8）。**域名仍是"最好有"（换机器不掉线、可读、可上 CDN），但不再是 TLS 的硬前置。**
- **时间前置**：TLS 校验要求设备时间正确，依赖 §6 的 SNTP 校时；校时不可用会导致握手失败。
- **设备侧已实装（2026-10-24）**：`ESP32-code/elder-fall-node/main/mqtt_conn.c` 按 URI 方案判断——`strncasecmp(uri, "mqtts://", 8) == 0` 时挂 `esp_crt_bundle_attach`（根证书 bundle，不钉单张服务器证书，避免 6 天档证书到期即失效）；`Kconfig.projbuild` 的 `ELDER_MQTT_URI` 默认值已是 `mqtts://SERVER_IP:8883`。实现细节与踩坑见 [ESP32-code/README.md](../ESP32-code/README.md) §改动记录。

#### 4.3.3 Broker 鉴权与 ACL（定案：匿名全禁＋设备级账号）

- `allow_anonymous false`，所有连接必须认证。
- **设备账号（按设备粒度）**：只允许**发布** `elder/{自己的 device_id}/#`；只允许**订阅** `elder/{自己的 device_id}/ack`。
- **后端账号（独立）**：订阅 `elder/+/#`（即 §4 的 `elder/+/event/#` 与 `elder/+/state`）。
- **前端不持有任何 Broker 凭据，不直连 Broker**——与《REST_API与WebSocket接口》§0「后端是唯一可信入口」一致。

**读方向也生效（实测，详见 §4.3.8）**：设备账号 `SUBSCRIBE elder/#` 时 Mosquitto 回 `granted qos1`，**但实际收不到别的设备的 `elder/bath02/ack`**；同一探针换成 `elder/bath01/ack` 就能收到，证明不是探针失灵。retained 与 `$SYS` 两条路径同样不投递。

> **对实现的含义**：`granted` 只是 SUBACK 回执，**不能当鉴权通过的证据**；判断自己被允许读什么，只能看是否真的收到消息。设备端（`mqtt_conn.c`）已按这条写注释。

> **为什么单靠 TLS 不够**：加密只防窃听，不防冒用。仅上 TLS 而不设账号时，公网上的任何人都能连上 Broker 发布**假跌倒事件**，或订阅 `elder/+/state` 窥探家中是否有人。设备级账号把泄露损失限制在单台设备。

#### 4.3.4 前端托管（定案）

同机 **nginx** 托管家属端静态文件，并反向代理 `/api` 与 `/ws` 到后端。结果是**单域名、单证书、同源无 CORS**；《REST_API与WebSocket接口》§4 的 `ws://<host>/ws` 上 TLS 后即 `wss://<host>/ws`，`<host>` 就是这一个域名。

#### 4.3.5 设备身份与命名（定案）

| 项 | 取值 | 说明 |
|---|---|---|
| `device_id` | 规则 **`{room}{NN}`**（房间拼音缩写＋两位序号）；首轮 **`bath01`** | 小写字母数字，不含 `/`、`+`、`#`（与 §4 一致） |
| 客户端 ID | `{device_id}-node` | 与 §4.2 一致，**全程不变** |
| Clean Session | **全程 `true`** | 与 §4.2 一致；**云端档同样保持 true** |

> **云端档为何不改 Clean Session**：§4.2 已写明「可靠性由应用层 `event_id` ＋本地缓存保证，不依赖 Broker 会话持久化」。改为 `false` 会引入 Broker 会话补投这**第二条补传路径**，与 §6 的设备侧补传责任重叠，造成重复投递。
> **身份全程不变的另一个理由**：若 `client_id` 在跨网络时重复，云端 Broker 会出现同名客户端互踢、LWT 连发 `online:false`，家属端看到假离线——这个故障**只在跨网络时出现，本地无法复现**。

#### 4.3.6 双轨回退（定案）

- **本地档常备不删**，云端档只是额外加的一条路。
- 「**云端不可达时，本地部署仍可完成端到端演示**」是**必须验证项**，已扩入《开工任务清单》WP10 的验收条件。
- 安全组只开放 `443`（家属端）、`8883`（设备）与受限来源的 `22`，其余关闭。

#### 4.3.7 本节对既有表述的取代关系

- **§4.2「连接参数」表的「传输」行**：原「首轮明码 1883，部署形态（TLS/WSS、内网 vs 公网）由后续工单定」→ 已改为**引用本节**，阶段划分以 §4.3.1 为准。
- **§7 待实机确认**中「Broker 部署与 TLS：属后续部署工单」一条：**已由本节结清**，不再悬空。

#### 4.3.8 落地现状与偏离记录（2026-10-23）

> 本节记录**实际部署**与上述定案的差异，供答辩时如实说明。定案（§4.3.1–§4.3.6）不改，偏离项带回收条件。

**已上线组合**（阿里云 ECS，深圳，Ubuntu 24.04）：

| 组件 | 实况 | 与定案 |
|---|---|---|
| Mosquitto 2.0.18 | 监听 `1883@127.0.0.1`（本机后端用）与 `9001@0.0.0.0`（设备用）；`allow_anonymous false`＋`password_file`＋`acl_file`＋`max_keepalive 120`（`/etc/mosquitto/conf.d/10-elder.conf`） | **偏离 §4.3.2**：明文 9001 而非 TLS 8883，见下 |
| 后端（Node.js 24.22.1） | `/opt/elder-backend`，pm2 名 `elder-backend`，监听 `127.0.0.1:8080`；配置经 `/root/elder-server-env.sh`（600，不入库）注入；`pm2-root.service` enabled＋active，开机自启 | 符合 §4.3.4 |
| nginx 1.24 | `/app/`（家属端静态产物）+ `/api/` 与 `/ws`（含 Upgrade）反代至 8080 | 符合 §4.3.4；家属端已上线（2026-10-24，`https://SERVER_IP/app/`，见偏离 2） |

**偏离 1（✅ 已回收，2026-10-23 晚）：设备侧 8883/TLS 已上线**

原先的判断是「ICP 未过 → 拿不到证书 → `mqtts 8883` 无法成立」，所以临时用 **9001 明文**。当晚实测把这条判断推翻了，两处：

1. **8883 从来没有被"上游协议拦截"。** 旧结论来自 A/B 测试的误判。逐项实测（裸 socket + 真实 TLS 握手）证明：拦截是按**域名**做的，与端口无关 ——
   | 探测 | 结果 |
   |---|---|
   | :8883 TLS，`SNI=mqtt.example.com` | **握手被 RST** |
   | :8883 TLS，无 SNI / 陌生域名 SNI | **TLS 1.3 握手成功，双向收发正常** |
   | :443 TLS，`SNI=bishe.example.com` | **握手被 RST** |
   | :443 TLS，`SNI=47-107-100-41.sslip.io` | TLS 1.3 握手成功 |
   | :80 `Host: bishe.example.com` | 403 `Server: Beaver` |
   | :80 `Host: <陌生域名>` 或裸 IP | 200 nginx |
   结论：备案层（Beaver）拦的是 **SNI/Host 里出现 `*.example.com`** 的流量，**不是 8883 端口**。所以「8883 不通」与「没备案」是两件事。

   **2026-10-25 复测（阻断矩阵更新）**：`:8883 TLS` 带 `SNI=mqtt.example.com` 已能完成 TLS 1.3 握手（链校验通过）——备案层行为已变化，**现只拦 80（Host）/443（SNI），不再按 SNI 拦 8883**；上表 8883 行的「握手被 RST」仅代表 10-23 当时的实测。80/443 的拦截依旧（`Host/SNI=*.example.com` → 403 Beaver / Connection reset，四域名 7/7 复现），备案仍未放行。另：`mqtt.example.com` 至今**没有 A 记录**（NXDOMAIN）；设备侧为 IP 直连，当前无需该解析，**换域名前必须先补配**。
2. **Let's Encrypt 已能签 IP 证书**（§4.3.2 已更正）。裸 IP 访问 :80 不被备案层拦，HTTP-01 校验能过。

**已落地的组合**（不用等 ICP）：
- 证书：`/etc/letsencrypt/live/ip-SERVER_IP/`，SAN = `IP Address:SERVER_IP`，签发者 Let's Encrypt，`shortlived` 6 天档，自动续期（certbot 5.8.0 装在 `/opt/certbot-venv`，systemd override 已接管定时续期；系统的 certbot 2.9.0 太老，续不了 IP 证书）。
- Mosquitto：`listener 8883 0.0.0.0` + `certfile/keyfile` + `tls_version tlsv1.2`；**9001 明文已删除**；1883 仍只听 `127.0.0.1`。
- nginx：新增 `site-https`，443 用同一张证书托管毕设 8 页站（`/var/www/bishe`）。
- 续期后自动同步：`/etc/letsencrypt/renewal-hooks/deploy/sync-certs.sh` 把证书复制成 mosquitto 可读（`640 mosquitto:mosquitto`）并重启服务。

**验收实测**（外部机器，严格校验证书链，未加 `-k`）：
- `openssl s_client` 连 8883：`Verify return code: 0 (ok)`、`Protocol: TLSv1.3`；
- Python `ssl.create_default_context()` 连 8883：**公网 CA 校验通过**，`subjectAltName` 为 `IP Address:SERVER_IP`；
- `mosquitto_pub` 经 8883 + TLS 发 `elder/bath01/ack` → **PUBLISH OK**；跨 listener 订阅回环也通；
- 匿名连接 → `Connection Refused: not authorised`；错密码 → 同样被拒；
- `https://SERVER_IP/` → 200（`ssl_verify_result=0`），8 页站点、`assets/site.css`、`sitemap.xml` 全 200，未知路径 404。

**仍留的偏离**：设备侧连的是 `mqtts://SERVER_IP:8883`（**IP，不是域名**）。备案通过后换域名证书即可，设备侧只改 host 一个值（端口/TLS 开关都不变），符合 §4.3.1「切换 = 改配置值」。
**新增运维风险**：IP 证书只能是 6 天档，续期依赖 ①机器在线 ②:80 的 ACME 路径可达。连续两天续不上就会断。答辩前若长期关机，需提前手动跑一次续期。
**安全组现状**：80、443、8883 全网开放；22 于 2026-10-25 放开为 `0.0.0.0/0`（校园网出口 IP 动态变化、逐次收紧不可持续；兜底＝仅密钥登录＋fail2ban，理由与决定见 issues/16 §二）；`100.104.0.0/16`（Workbench 通道）保留；9001 已撤。

**偏离 2（✅ 已回收，2026-10-24）：家属端静态托管已上线**——nginx 三段反代：`location ^~ /app/`（静态产物，`VITE_BASE=/app/` 构建）+ `/api/` + `/ws`（Upgrade），入口 `https://SERVER_IP/app/`；与 `/api/health`、登录、wss 75 s 稳态共同验收通过（issues/16 §七#4）。备案放行后随域名证书一并切换 `server_name`，前端零改动。

**ACL 语义实测（判据校订）**：Mosquitto 2.0.18 对**越权发布**返回正常 `PUBACK`、连接**不断开**，消息被静默丢弃（本地 aedes 开发 Broker 则会拒绝/断开）。故验收判据必须是「**订阅方是否真的收到**」，不能以是否断开或是否报错为准。

**验收方式**：`backend/tools/e2e-deploy-check.mjs` 共 12 项（REST 鉴权与查询、WS 鉴权与推送、MQTT 发布入库、离线巡检双向），秘密由环境变量 `E2E_SEED_PW`／`E2E_BATH_PW` 提供，不落盘、不入库；`--offline` 追加 90 s 合法离线项。

---

## 5. 消息载荷（JSON 字段，定案）

### 5.1 事件消息（主题 1–5 共用一套信封）

```json
{
  "device_id": "bath01",
  "event_id": "bath01-00001234",
  "source": "stm32",
  "sensor_type": "mmwave",
  "timestamp": "2026-11-05T14:23:07.512+08:00",
  "severity": "L3",
  "stay_seconds": 0,
  "offline_replayed": false,
  "payload": { }
}
```

| 字段 | 类型 | 约束 | 说明 |
|---|---|---|---|
| `device_id` | string | 与主题段一致 | 后端校验一致性，不符即拒 |
| `event_id` | string | **`{device_id}-{8位十进制}`，设备内单调递增且掉电保持** | 去重主键；掉电保持是关键，否则重启后编号回退会造成误判重复 |
| `source` | enum | `stm32` / `esp32` | 事件由谁判定 |
| `sensor_type` | enum | `mmwave` / `pir` / `mq2` / `mq4` / `voice` | 主判据传感器 |
| `timestamp` | string | ISO 8601 带时区 | 时间源见 §6 |
| `severity` | enum | `L1` / `L2` / `L3` | 提示 / 预警 / 紧急，与三级告警对齐 |
| `stay_seconds` | number | 仅 `event/stay` 有意义，其余为 0 | 审计 P1-5 指出开题报告漏此字段，已补 |
| `offline_replayed` | boolean | 补传消息为 `true` | 后端据此标记，不改变去重行为 |
| `payload` | object | 按主题各自定义 | 见下 |

**`payload` 按主题**

| 主题 | payload 字段 |
|---|---|
| `event/fall` | `stage`(candidate/local_alarm/confirmed/cancelled)、`t_radar_ms`、`t_local_ms`、`tx2_confirmed`(bool) |
| `event/stay` | `stage`(watch/warning/no_response)、`scene`(bath/bedroom)、`stay_seconds` |
| `event/help` | `phrase`(救命/帮帮我/我没事)、`cancelled`(bool) |
| `event/activity` | `active_ms`、`pir_active` |
| `event/environment` | `channel`(mq2/mq4)、`raw_adc`、`over_threshold` |

### 5.2 状态消息（主题 6）

```json
{
  "device_id": "bath01",
  "online": true,
  "ts": "2026-11-05T14:23:07.512+08:00",
  "radar": { "present": true, "height_m": 1.94, "link_ok": true },
  "pir_active": false,
  "mq2": { "raw": 412, "over": false },
  "mq4": { "raw": 388, "over": false },
  "voice_ok": true,
  "link_stm32": true,
  "alarm_level": "none",
  "fw": { "esp32": "0.1.0", "stm32": "0.1.0" }
}
```

`link_stm32` 与 `vigil` 一样是**诊断用**：STM32 链路连续失败时必须能被家属端看见，否则一个「雷达正常但本地报警哑掉」的故障会完全隐形。

### 5.3 确认消息（主题 7）

```json
{ "device_id": "bath01", "event_id": "bath01-00001234", "action": "acknowledged", "by": "family", "ts": "…" }
```

`action` 取 `acknowledged` / `cancelled` / `resolved`，与事件状态机对齐。

---

## 6. 时间源、序号与去重（定案）

| 项 | 定案 |
|---|---|
| 时间源 | **ESP32-S3 经 SNTP 校时**后打 `timestamp`；STM32 不维护绝对时间，只用 `TICK` 相对计时 |
| 无网时 | 时间不可信，事件照常入本地缓存，`offline_replayed=true`；后端以**接收时刻**为准并保留设备原始 `timestamp` 供比对 |
| 去重 | 后端以 `event_id` 为唯一键；QoS 1 的重复投递与断网补传走同一条去重路径 |
| 补传顺序 | 按 `event_id` 递增顺序补传，避免家属端看到乱序报警 |
| 缓存上限 | 本地最多缓存 500 条事件，溢出丢弃最旧并置位「缓存溢出」标志，在 `state` 中上报 |

---

## 7. 待实机确认（不阻塞本定案）

- [x] 内部帧波特率：**已结清（2026-10-23）**——115200 8N1，UART2（GPIO15=TX/GPIO16=RX）与雷达口分开；
- [ ] `0x14` 语音播报的实际 `phrase_id` 映射：等 SU-03T 词条配置资料补齐；
- [ ] MQ-2/MQ-4 的 `raw_adc` 分压后满量程：等实测（属 [定案：节点硬件清单与供电方案]）；
- [x] Broker 部署与 TLS：**已结清（2026-10-15）**——见 §4.3《连接层与部署形态》（issues/13-tls-broker.md）。

---

## 7.1 ESP32 侧实现已确认的强制约束（2026-10-23 补）

以下两条在 ESP32 侧编码实现时被实测证伪/确认，STM32 侧实现同一协议时同样适用。

### ① `0x10`/`0x13` 的「等确认方」是 STM32，不是 ESP32

§2.3 的原文是「**发送方**等 `0x12` 确认」。`0x10` 与 `0x13` 的发送方是 STM32，因此：

- **STM32 侧**：发出 `0x10`/`0x13` 后启动 200 ms 定时器；收到 SEQ 匹配的 `0x12` 且 `result=0` 才算送达，否则重发，最多 3 次。
- **ESP32 侧**：收到即回 `0x12`，**必须在接收路径里立刻发**，不能排队到主循环节拍——实测 20 ms 的节拍叠加 UART 发送耗时后容易逼近 200 ms 上限。
- **重发去重**：STM32 重发时 SEQ 不变，ESP32 必须以「SEQ + CMD」为键去重，否则同一次跌倒会上报多条 `event/fall`。去重不影响回确认——不回确认 STM32 会一直重发到 3 次用尽。

### ② 重同步不能「整帧丢弃后找下一个 0xEB」

§1 曾建议 CRC 校验失败即丢弃整帧、从下一个 `0xEB 0x90` 重新同步。**实测这条会把紧随其后的真帧永久错位**：

假帧头（例如垃圾里的 `EB 90` 后面跟着凑巧合法的 LEN）会把真帧的开头几个字节吃掉，等发现 CRC 错时真帧已经错位，再往后找 `0xEB` 也找不回来。

正确做法：CRC 校验失败时，把**已消费但可能夹着真帧头的字节**（DATA 与两个 CRC 字节）重新喂回状态机重扫。ESP32 侧实现见 `stm32_link.c` 的 `sl_replay_begin` / `sl_replay_pump`——用「存缓冲 + 迭代重扫」而不是递归调用，否则一次回吐最多 258 字节会直接把任务栈打爆（实测 `exit=0xC00000FD`）。

---

## 8. 本文对既有文档的取代关系

- **`系统设计说明.md` §7.1**：其「帧头(2B) | 版本(1B) | 序号(1B) | …」为**旧版草案**，`SEQ` 宽度与本文不一致。以本文 §1 为准，该节改为引用本文。
- **`系统设计说明.md` §7.2 与 `毕业设计实施计划.md` 主题表**：与本文 §4 一致（同为 7 条），改为引用本文，不再各自内联。
- **`开题报告_正文.md` §5.3**：只列 5 个主题、缺 `event/stay`、`event/help` 与 `stay_seconds`（审计 P1-5）。**开题报告已提交，不回溯修订**；在论文中按本文 §4/§5 表述，并在论文里说明主题表已扩展为 7 条。
- **`docs/通信协议_LD6002C_TF帧.md`**：链路 A 的真源，本文不重复其内容。