# 单模块测试记录（主机侧）

这几套测试**不碰硬件**：`fall_sm`、`sl_frame`、`link_pending` 都是纯 C 逻辑，
用 MinGW gcc 在 PC 上编译并逐条断言。这样做的好处是改一行逻辑就能立刻知道有没有破坏原有行为，
不必等烧录。

运行：

```powershell
powershell -ExecutionPolicy Bypass -File STM32-code/test/run_tests.ps1
```

**当前结果：573 项全绿**（`test_sl_frame` 59 / `test_fall_sm` 191 / `test_link_pending` 76 / `test_cross_link` 97 / `test_e2e_stack` 150）。

脚本最后还会构建 `build/test_e2e_live.exe`（WP10 真 broker 联调用的固件侧驱动）并跑一次 `-q` 自检。

---

## 一、`test_sl_frame.c` —— 内部帧编解码（59 项）

**为什么测这些**：`sl_frame.c` 是照 ESP32 `stm32_link.c` 移植的，字节级不兼容会让两条 MCU 直接失联，
而且这种错误在实机上表现为「完全没反应」，极难定位。所以用**对端已有的测试向量**反向验证移植正确性。

| 组 | 覆盖内容 |
|---|---|
| CRC 基线 | `CRC16/MODBUS("123456789") == 0x4B37`、`{0x01} == 0x807E`、`{0x00} == 0x40BF`、空串/NULL → `0xFFFF` |
| 编码向量 | `seq=0x1234 cmd=0x01 len=7 tick=1000000` → 21 B，头 8 字节 `EB 90 01 12 34 01 00 07`，CRC `0xB061`（字节 `61 B0`） |
| | `seq=0xFFFF cmd=0x11 len=0 tick=0` → 14 B 整帧，CRC 覆盖 12 字节头 |
| | LEN=256 → 整帧 270 B（`SL_MAX_FRAME_LEN`），`data[255]==0x5A` |
| 解码 | 逐字节喂满一帧，`SL_BYTE_FRAME` 且字段与编码前一致 |
| 粘包 | 一次喂入两帧连续字节，解出两帧 |
| 假帧头 | CRC 失败后回吐 `DATA+2` 字节重扫，真帧不被吞 |
| 越界 | `LEN=257` 丢弃且不回吐 |
| 版本错 | `VERSION != 0x01` 回吐 2 字节 `{0x90, bad}` |
| 半包超时 | 100 ms 未凑齐 → `sl_dec_check_timeout()` 返回 true 并复位 |
| SEQ | `sl_encode()` 内部 SEQ 从 1 递增、跳过 0 |

> 测试向量来源：`ESP32-code/elder-fall-node/test/sl_test.c`。
> **注意**：`docs/通信协议_LD6002C_TF帧.md` §11 的示例帧是**雷达 TF 帧**，CRC 算法是「异或取反」，
> 与内部帧的 CRC16/MODBUS **不是同一套**，不能拿来当内部帧向量。

## 二、`test_fall_sm.c` —— 跌倒／久滞状态机（191 项）

**为什么测这些**：这是整个系统「判不判、报不报」的核心，也是答辩最可能被追问的地方。
每个用例都对应 A3 的一条口径，测试名直接写出它验证的是哪一条。

11 组用例：

1. **确认通过**：雷达上报跌倒 + 高度持续低于阈值 + PIR 无活动 + 5 s 满窗 → `SM_LOCAL_ALARM`，立刻 `alarm_on`；
2. **确认失败（PIR 有活动）**：5 s 内 PIR 触发 → 退回 `SM_OCCUPIED`，`candidates++`（无后果候选），不上报；
3. **确认失败（高度回升）**：高度恢复立即判失败，**不等满窗**（人站起来就该撤销）；
4. **取消窗口从 `t_radar` 起算**：进 `LOCAL_ALARM` 后 30 s 内按键取消 → `SM_CANCELLED`，`fall_stage=CANCELLED`；
5. **超过 30 s 取消无效**：窗口过了再按按键不改状态；
6. **TX2 单判据**：无 `0x01`、无高度时只靠 TX2 电平与 PIR 也能确认（退化路径可工作）；
7. **10 min 不告警**：有人但活动正常，10 min 内 `stay` 停在 `STAY_NONE`；
8. **20 min 进预警**：首次有人起 5 min 观察 → 满 20 min 进 `STAY_WARNING`（L2，短鸣 + 语音询问）；
9. **60 s 无应答升 L3**：预警后 60 s 没有语音应答 → `STAY_NO_RESPONSE`，`alarm_on`；
10. **语音应答重置**：应答后久滞计时归零；
11. **活动重置 / 空闲进出**：明显活动把停留计时挪到现在；人离开 → 全清。

> 这套测试抓到过一个真 bug：久滞「首次有人锚点」用 `stay_start == 0` 当哨兵，
> 而测试从 `now_ms = 0` 起跑，锚点永不生效、`dwell` 恒 0，20 min 预警永不触发。
> 修法是加 `bool stay_active` 显式标记。**毫秒计时里 0 不是空值**。

## 三、`test_link_pending.c` —— 待确认队列（76 项）

**为什么测这些**：`0x10` 跌倒 / `0x13` 久滞 的可靠性全靠这套队列。它出错有两种后果，都很严重：
**少发** → 报警丢失；**多发**（换 SEQ 重发）→ 对端当成新事件，云端出现两条跌倒。

12 组用例：

| 组 | 覆盖内容 |
|---|---|
| 空队列 | `lp_due()` 返回 `LP_DUE_NONE` |
| 入队 | 整帧原样存下，`frame/len/seq/cmd` 与编码结果一致 |
| 超时边界 | **1199 ms 未到期 / 1200 ms 到期**（200 ms 判据的精确边界） |
| 重发上限 | 3 次重发后返回 `LP_DUE_GIVE_UP` 并释放槽位 |
| ACK 停止 | `lp_on_ack()` 后不再重发；重复 ACK 不再命中 |
| SEQ/CMD 配对 | SEQ 命中但 CMD 不同 → 不消耗重试 |
| 多帧独立 | FALL 与 STAY 各自计时（0 ms / 100 ms 发 → 200 ms 只有 FALL 到期） |
| 队列满 | 返回 -1，旧项完好 |
| 缓冲不够 | 不消耗重试次数（避免因调用方缓冲小而把帧提前放弃） |
| 放弃后重入 | 新 push 重置重试预算 |
| 异 SEQ ACK | 忽略 |
| 参数校验 | NULL / 零长帧 / 超长帧被拒绝 |

> 这套测试抓到过一个真 bug：`lp_due()` 在 `LP_DUE_RESEND` 分支只填了 `out_len`，
> **没填 `out_seq`**，调用方日志拿不到正在重发的 SEQ（首跑 4 条断言失败，`got=0 want=7` 等）。

---

## 四、`test_cross_link.c` —— 双端编解码交叉验证（97 项）

**为什么测这些**：链路 B 两端是**两份独立写的 C 代码**（ESP32 `main/stm32_link.c` + `stm32_app.c`
与 STM32 `Core/Src/sl_frame.c`）。它们在实机上不一致时的表现是「完全没反应」，
日志里看不出是谁的错。所以把两边**编进同一个可执行文件**逐字节对拍。

怎么做到的（两边头文件同名同宏，不能共处一个翻译单元）：

- ESP32 源码原样参与编译，只用 `-D` 把它的 `sl_*` 公开符号改名成 `esp_sl_*`（见 `run_tests.ps1` 的 `$espDefs`）；
- `esp_shim.c/.h` 是唯一桥接层，对外只暴露 `esp_shim_*` 与普通类型，ESP32 的宏与结构体不外泄；
- 断言跨端：CRC 一致 → 同输入编码字节完全相同 → STM32 编 / ESP32 解字段一致 →
  ESP32 回 `0x12` / STM32 解出 `acked_seq` → 同 SEQ 重发被判 dup **但仍回 ACK**（否则 STM32 会一直重发）→
  未知 CMD 回 `result=2` → ESP32 的 `0x01` 雷达帧与 `0x11` 零长帧 STM32 都能解 → **零长帧双向对称**（STM32 编、ESP32 也能解）。

两组语义用例（这两条是「为什么这个模块值得存在」的答案）：

1. **ACK 丢失不重复上报**：`lp_push` 一帧 → ESP32 首次判 `dup=0` 并回 ACK → ACK 在路上丢了 → 199 ms 未到期、200 ms 重发 → 重发字节与首发**完全相同**（`memcmp` 断言）→ ESP32 判 `dup=1`（上层不重复上报）但仍回 ACK → 补到的 ACK 让队列清空。
2. **反向对照（防回归）**：把重发改成「重新编码换新 SEQ」→ ESP32 判 `dup=0`，云端会出现两条跌倒。这条故意把错误行为钉成测试，防止后来者「优化」重传路径时改错。

> 这套测试抓到一个**单端测试照不到的真 bug（2026-10-24）**：`sl_frame.c` 在 TICK 收完进入 CRC 状态时
> 没把 `idx` 归零，而 CRC 状态正是用 `idx` 区分高低字节——结果 **`LEN=0` 的帧（`0x11` 取消、`0x12` 确认）
> 永远校验失败**。编码侧完全正确，`test_sl_frame` 原有用例也全绿，因为它一直在测 `LEN>0` 的帧。
> 修好后补了 `test_zero_len_roundtrip`（本文件第一节）作为回归用例。

---

## 五、`test_e2e_stack.c` —— 端到端软件在环（150 项）

**为什么测这些**：前四套各自只能证明「本模块对」，证明不了「两次转换之间字段没错位」。
WP10 要的是「跌倒 → 本地声光 → 家属端可见」，实机还没上板，但链路里最容易错的是**字节与字段的契约**——
这些在主机上完全可测。做法是把两端固件**真实源码**编进同一个可执行文件：STM32 `fall_sm.c` 产生判定 →
`sl_frame.c` 编码 0x10/0x13 → ESP32 `stm32_app.c` 解码 →（测试照抄 `main.c` 的 `handle_event` 拆包）→
ESP32 `uplink.c` + `app_json.c` 产出真实 MQTT 主题与 JSON。

**唯一被复制的是 0x10 / 0x13 / 0x04 / 0x03 的字段偏移**（`main.c` 的 `handle_event` 拆包逻辑），
字节本身全部由两端真实编解码产生。

| 组 | 覆盖内容 |
|---|---|
| [1] 跌倒整链 | `sm_step` 在 t=7000 进 `LOCAL_ALARM`（确认窗 5 s）→ 0x10 帧 25 B → ESP32 `kind=FALL`、`dup=0` → topic `elder/bath01/event/fall`、`retain=0`，信封逐字段核对（`event_id=bath01-00000001`、`source=stm32`、`sensor_type=mmwave`、`severity=L3`、`stage=local_alarm`、`t_radar_ms=2000`、`tx2_confirmed=true`、`offline_replayed=false`） |
| [2] 确认阶段 | 30 s 后 `stage=confirmed`，event_id 递增到 2（**故意不 reset**，延续 [1] 的节点生命周期） |
| [3] 反向取消 | ESP32 编 0x11（14 B 零长帧）→ STM32 解出 → `stage=cancelled`、`alarm_on=false`、`flags & VOICE_CANCEL`、severity 降为 L1 |
| [4] 久滞 | t≥1200000 进 `STAY_WARNING`（20 min）→ 0x13 帧 21 B → `event/stay`、`scene=bath`、`stay_seconds=1200`、`severity=L2` |
| [5] state 快照 | `elder/bath01/state` + **`retain=1`**，含 `radar.height_m=1.94`、`mq2/mq4 raw`、`link_stm32`、`fw.esp32/stm32`、`cache_overflow` |
| [6] 断网补传 | 离线发 → `pub_count` 不增、缓存 1 条 → 上线 `pump_replay` → 发布成功、`offline_replayed=true`、**event_id 与离线时相同** |
| [7] 掉电重启 | 缓存 3 条 + `event_id` 高水位 → `reboot`（保留 cache 与 eid 存档）→ 补传 3 条、event_id 严格递增、不回落 |
| [8] 其它传感器 | voice help → `event/help`/`sensor_type=voice`/L3；voice cancel → `cancelled=true`/L1；**voice answer 必须不上云**；mq2/mq4 over → `event/environment`；pir → `event/activity` |
| [9] 后端契约 | 信封九个必填键全在、`event_id` 8 位十进制、枚举值都在后端白名单内（对齐 `backend/src/mqtt/ingest.js`） |

> 这套测试抓到过一个真 bug（2026-10-24）：`app_json.c` 的 `write_payload()` 末尾写的是 `"}}"`，
> **每条事件 payload 都多一个右花括号**，信封拼出 `..."payload":{...}}}`，后端 `JSON.parse` 整条拒收 ——
> 也就是说**所有跌倒/久滞/呼救/活动/环境事件都会被静默丢弃**，状态主题却正常。
> 992 项 ESP32 单测（当时）全绿也没发现，因为 `aj_test.c` 只做子串断言与「首尾字符对」。
> 修法是改成 `"}"`（信封的闭合括号归调用方），并在 `aj_test.c` 加了 `json_braces_ok()` 逐字符括号配平检查（96 项）。

## 六、`test_e2e_live.c` —— 真 broker 联调的固件侧驱动

`run_tests.ps1` 会把它构建成 `build/test_e2e_live.exe`，但**真正的验收要配 Node 跑**：

```powershell
cd backend; node tools/e2e-firmware-live.mjs
```

该 exe 用固件真实代码产出 7 条真实载荷（跌倒 → 同 payload 重发 → 久滞 → 呼救 → 燃气 → state → 断网补传）逐行打印 JSON，
Node 侧搬到真 Mosquitto，再用 REST 断言后端落库、去重、`offline_replayed`、state 快照、`ack` 反向送达。
参数：`-q` 只打 selftest 行、`-s N` 指定 event_id 起点（默认 90000001，避免与库里已有事件撞号）。

**实测结果：`ALLPASS=true`，18 条 PASS。** 这条链路证明的是「两份固件代码 + 真 broker + 真后端」串得起来，
仍然**不等于实机验收**（没有真实传感器、没有声光、没有看门狗）。
## 七、没有覆盖的部分（如实写明）

| 未测 | 原因 | 怎么补 |
|---|---|---|
| `board.c` / `sensors.c` / `alarm.c` / `voice.c` / `oled.c` / `log.c` | 直接依赖 HAL 与具体引脚，主机上编不过 | 实机逐项验收（WP3 的 11 条） |
| `link_app.c` 的收发编排 | 依赖 USART2 中断与 HAL（**编解码本身已由 `test_cross_link` 覆盖**） | 实机对测（WP4） |
| `app.c` 的十一步循环 | 编排层，逻辑都在被调用模块里 | 实机长跑 + 日志核对 |
| 真实传感器值 / 声光 / 看门狗 | `test_e2e_stack` 用的是构造出来的 `sm_in_t`，不是 ADC / PIR / TX2 的真实电平 | 实机验收（WP3 的 11 条） |
| 时序抖动 / 最坏路径 | 主机测不出中断延迟 | 逻辑分析仪或 GPIO 打点 |

写论文时这一节要照实写：**主机单测覆盖的是纯逻辑层，硬件层靠实机验收**，不能混为一谈。