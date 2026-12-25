# STM32 控制器固件（STM32F103C8T6）

跌倒／久滞的**判定**与**本地报警**都在这一侧完成：雷达是「传感器」，ESP32 是「上行网关」，
真正决定「这算不算一次跌倒」「要不要现在就响」的是这里。所以本目录的代码不是数据搬运，
而是整个系统的判定内核。

技术口径**不在本文件重复**：

- 内部帧字节序／CRC／命令码 → **A1** [通信协议_内部帧与MQTT主题表](../docs/通信协议_内部帧与MQTT主题表.md)
- 跌倒确认窗口、30 s 取消窗口起算点、久滞三级、告警级别 → **A3** [判定与报警时效口径](../docs/判定与报警时效口径.md)
- 引脚分配（PA5 红灯 / PA6 绿灯 / PB5 蜂鸣器 / PB8 按键 / PB9 看门狗 / PB0 PIR / PB1 TX2 / PB6-PB7 OLED I²C1） → **A9** [接线图与连线表](../docs/接线图与连线表.md) §2.3
- 验收项 → [开工任务清单](../项目文档/开工任务清单.md) WP3 / WP4

---

## 一、这一版做了什么（2026-10-24）

从上电到「本地响铃」的完整闭环已经能编译、能跑单测，缺的只是实机联调。

| 模块 | 状态 | 说明 |
|---|---|---|
| 内部帧编解码 `sl_frame` | 完成 | 与 ESP32 `stm32_link.c` 逐条对齐，含错帧回吐重扫 |
| 待确认队列 `link_pending` | 完成 | 200 ms 超时、同 SEQ 重发、最多 3 次 |
| 判定状态机 `fall_sm` | 完成 | 跌倒六态 + 久滞四级，纯整数毫秒 |
| 板级驱动 `board` | 完成 | 声光 / 按键消抖 / 看门狗 / 1 ms 节拍 |
| 传感器 `sensors` | 完成 | ADC-DMA 三通道 + 回差 + 加热稳定期屏蔽 |
| 语音 `voice` | 完成 | USART3 SU-03T 收发 |
| 报警模式 `alarm` | 完成 | L3 一秒一通断、L2 三秒一短鸣 |
| OLED `oled` | 完成 | SSD1306 128×64，限速分页刷新，失败自动停试 |
| 编排 `app` | 完成 | 十一步非阻塞主循环；上电声光回读自检 + 每分钟 `[stat]` 诊断行 |
| 日志 `log` | 完成 | USART1 非阻塞环形缓冲 |
| 主机单测 | **573 项全绿** | 五套：59 + 191 + 76 + 97 + 150 |
| 整机编译 | **0 errors / 0 warnings** | `text 38640  data 96  bss 7344`（clean rebuild） |

**2026-10-24 第二轮通读又修掉 4 个「编译通过、单测全绿、却根本没接上」的缺口**（详见 §3.12）：
ADC DMA 缓冲类型错（MQ-4/V5 读数整体错位）、USART3 发送完成回调缺失（SU-03T 只播第一句）、
`0x14` 播报标志只置不清（会每 1 ms 重播）、PB8 取消按键零调用（按下去没反应）。

**尚未做的**：实机联调（烧录、雷达/ESP32 对测、长跑）；WP3/WP4 的验收勾选要等硬件到位。

---

## 二、目录结构

```text
STM32-code/
├── STM32_code/                 CubeMX 工程（CubeIDE 1.19.0）
│   ├── Core/
│   │   ├── Inc/                头文件（含 CubeMX 生成 + 本工程新增）
│   │   ├── Src/                源文件（同上）
│   │   └── Startup/
│   └── Drivers/                HAL + CMSIS（勿手改）
└── test/                       主机侧单元测试（MinGW gcc，不碰硬件）
    ├── run_tests.ps1           一条命令编译并跑五套 + 构建 live 驱动
    ├── test_sl_frame.c         内部帧编解码 59 项
    ├── test_fall_sm.c          判定状态机 191 项
    ├── test_link_pending.c     待确认队列 76 项
    ├── test_cross_link.c       双端编解码交叉验证 97 项
    ├── test_e2e_stack.c        端到端软件在环 150 项
    ├── test_e2e_live.c         真 broker 联调的固件侧驱动（打印真实载荷）
    ├── esp_shim.c/.h           把 ESP32 链路 B 代码接进主机测试的桥
    └── esp_uplink_shim.c/.h    把 ESP32 上行（uplink/app_json）接进主机测试的桥
```

### 业务模块（全部在 `Core/Inc` + `Core/Src`）

| 文件 | 职责 |
|---|---|
| `app_config.h` | **所有阈值／超时／引脚号以外的常量集中处**。改参数只改这里 |
| `board_pins.h` | 引脚宏（唯一允许出现 `GPIOA`/`GPIO_PIN_x` 的地方） |
| `board.c` | 引脚到语义的翻译：`board_pir_active()`、`board_button_pressed()` |
| `sensors.c` | ADC-DMA 快照、MQ 阈值回差、加热稳定期 |
| `sl_frame.c` | 内部帧 `0xEB90` 编解码 + CRC16/MODBUS + 重同步 |
| `link_pending.c` | 待确认帧队列（纯逻辑，可主机单测） |
| `link_app.c` | USART2 业务层：收帧分派、发帧登记、链路健康 |
| `fall_sm.c` | 跌倒／久滞状态机（纯逻辑，可主机单测） |
| `alarm.c` | 把「要不要报」翻译成闪烁／断续鸣叫 |
| `voice.c` | SU-03T 收发（USART3） |
| `log.c` | USART1 非阻塞日志 |
| `uart_tx.c` | 通用非阻塞串口发送（voice/log 共用） |
| `oled.c` | SSD1306 状态显示（I2C1） |
| `app.c` | 编排层：`app_init()` / `app_loop()` |

CubeMX 生成的文件（`main.c` / `gpio.c` / `adc.c` / `usart.c` / `tim.c` / `i2c.c` / `dma.c` /
`stm32f1xx_it.c`）**只动 `USER CODE BEGIN/END` 段**，其余保持原样。

---

## 三、关键设计决定与理由

这一节是为后续接手的人（包括半年后的我）写的：每个「为什么这样写」都在这里，
而不是散在代码注释里等人去翻。

### 3.1 业务代码放在 `Core/Src` + `Core/Inc`，不新建 `App/`

`硬件搭建说明书` §4.3 建议过 `App/` 目录。**没有采用**，原因是构建配置：

`STM32_code/.cproject` 的 `<sourceEntries>` 只有两条 sourcePath——`Core` 和 `Drivers`，
include 路径也只有 `../Core/Inc` 与 Drivers 三处。在项目根新建 `App/` 目录**不会被编译**，
必须改 `.cproject`；而 `.cproject` 是 CubeMX 管理的，下次重新生成工程时改动手工配置不保证保留。

`Core` 是递归 sourcePath，所以放进 `Core/Src` 的新 `.c` 会被**自动纳入编译**——
本次新增 12 个 `.c` 全部零构建配置改动就编进去了（`subdir.mk` 现列 24 个 `.c`：12 个自建 + 12 个 CubeMX 生成）。
`Core/Inc` 已在 include 路径里，头文件同理。

### 3.2 `app_config.h` 必须只放纯数字，不能 include HAL

这是为了让 `fall_sm.c` 能在 PC 上用 gcc 编。状态机是**纯逻辑**：它不知道 GPIO 是什么，
只知道「现在有人吗、PIR 在动吗、高度是多少毫米」。如果 `app_config.h` 里出现 `#define APP_LED_PORT GPIOA`，
它就得 `#include "main.h"` → 需要 `stm32f1xx_hal.h` → 主机编译直接报错：
```text
Core/Inc/main.h:30:10: fatal error: stm32f1xx_hal.h: No such file or directory
```
所以引脚宏全部隔离到 `board_pins.h`（只在固件里 include），`app_config.h` 保持纯数字。
**这条约束是 573 项主机单测能存在的前提**，后续加配置项时不要往 `app_config.h` 里塞指针或 HAL 类型。

### 3.3 状态机用整数毫秒，不用浮点

Cortex-M3 **没有 FPU**。浮点比较走 `__aeabi_fcmp*` 软件模拟，在 1 ms 主循环里既没必要也浪费。
所以 `sm_cfg_t.height_fall_mm` 是 `int32_t` 毫米，`sl_get_f32_le()` 解出的高度在 `link_app.c` 里
立刻乘 1000 变成整数再交给状态机。只有「解析帧里的 IEEE754 字段」这一处还碰浮点。

### 3.4 内部帧解码的「回吐重扫」是和 ESP32 逐条对齐的

`sl_frame.c` 是**对照 `ESP32-code/elder-fall-node/main/stm32_link.c` 移植**的，不是照协议文档重写。
差别在于错误恢复：CRC 校验失败时不能简单 `soft_reset`——如果那一帧是假帧头，
真帧的字节已经被吞掉了，后续会永久错位。

对端的做法是：把 `DATA + 2 字节 CRC`（**不回吐 12 字节头**）放进 replay 缓冲重扫。
`sl_frame.c` 一字不差地照做，包括三个容易搞错的细节：

1. VERSION 错只回吐 2 字节 `{0x90, bad}`，不是整帧；
2. `LEN > 256` 时**不回吐**，直接丢；
3. `EB EB` 连续两个帧头字节时，第二个要留在 HEAD2 状态等 `0x90`，不能消费掉。

> 硬件搭建说明书 §4.4.4 给的是**简化版**骨架（没有回吐重扫），不能直接用。
> 这条差异已经写进 `sl_frame.c` 的文件头注释。

### 3.5 STM32 重发必须用**同一个 SEQ**

ESP32 侧的去重只记最后一组 `(seq, cmd)`。如果 STM32 重发时重新编码（换新 SEQ），
对端会当成一次**新事件**再上报一遍——云端就会出现两条跌倒。所以：

- `link_app.c: send_need_ack()` 先 `sl_encode()` 拿到整帧，从 `buf[3]<<8|buf[4]` 反解出 SEQ；
- 待确认队列里存的是**已编码的整帧**，重发时 `memcpy` 原样发；
- SEQ / TICK / CRC 全部不变，对端才认得出这是重发，只回 ACK 不再上报。

### 3.6 确认窗口的 PIR 判据默认取「完全不许有活动」，但留了可调口

A3 §2.2 写的是「PIR 窗口内无活动」。但真实跌倒瞬间人砸到地上，HC-SR501 多半会触发一次；
严格 0 会让确认几乎不可能通过。

所以 `sm_cfg_t.confirm_pir_max_ms` 默认 **0（守文档）**，但留成配置项，并在 `fall_sm.c` 里写明：
实测若确认率过低，改这个值并把理由写进论文实验章节。**没有偷偷放宽**——这一点答辩会被问。

### 3.7 久滞计时不能用 0 当哨兵

第一版 `stay_step()` 用 `if (sm->stay_start == 0u) sm->stay_start = now;` 做「首次有人锚点」。
主机单测从 `now_ms = 0` 开始跑，**0 是合法时刻**，于是锚点永不生效、`dwell` 恒为 0，
20 min 预警永远不触发（3 条断言失败）。

修法：`sm_t` 加 `bool stay_active` 显式标记是否已锚定；`enter_occupied()` 进 OCCUPIED 时直接锚定。
**教训**：毫秒计时里 `0` 不是「空值」，任何拿 0 当哨兵的写法都要先确认时间基准不可能为 0。

### 3.8 OLED 不能干扰判定链

128×64 单色整屏 1024 B，100 kHz I²C 下**光传输就 92 ms**——直接整屏刷会打断 1 ms 节拍，
严重时能把 5 s 确认窗口的判断推迟到不可接受。所以：

- 内容与上次不同才重画（按文本行比对，一行 = SSD1306 的一页，比逐字节快得多）；
- 单次 `oled_poll()` 最多刷 2 页（128 B/页）；
- `APP_OLED_REFRESH_MS` 限速；
- **连续失败 3 次就整体停试，每 30 s 才重试一次**——屏没接时不能每 200 ms 白等一次超时；
- 所有接口失败时安静退化为空操作，不返回值、不阻塞、不 assert。

地址自动探测 `0x3C → 0x3D`（`HAL_I2C_IsDeviceReady`），因为 0.96" 模块两种地址都常见；
总线拉死时只调 `HAL_I2C_DeInit()` + CubeMX 的 `MX_I2C1_Init()` 复位，不手写寄存器。

> 踩过一个坑：`oled.c` 里 `#define OLED_H 64u` 撞了 `oled.h` 的 include guard（`#ifndef OLED_H`）。
> 编译器只报一条 `warning: "OLED_H" redefined`，但头文件里的声明**静默消失**。
> 宏已改名 `OLED_SCR_W` / `OLED_SCR_H`，并在宏旁边写了为什么不能叫 `OLED_H`。

### 3.9 ADC DMA 缓冲必须是 `uint16_t[3]`（这条先前写反了，已纠正）

CubeMX 把 DMA 配成 `MINC/PDATAALIGN_HALFWORD/MDATAALIGN_HALFWORD`。`HAL_ADC_Start_DMA(&hadc1, pData, Length)`
把 `Length` **原样**交给 DMA 的 `CNDTR`（`stm32f1xx_hal_dma.c`：`hdma->Instance->CNDTR = DataLength`，
**没有任何按数据宽度换算的逻辑**），元素宽度只由 `CCR` 里的 `PSIZE/MSIZE` 决定。

所以 `Length = 3`、宽度 HALFWORD 时只写 **6 字节**。若缓冲声明成 `uint32_t[3]`：

- `rank1` → `s_dma[0]` 低半字（低地址端，小端下正好落在低 16 位）✔
- `rank2` → `s_dma[0]` **高半字**，被 `clamp12` 掩掉 ✘
- `rank3` → `s_dma[1]` 低半字 ✘

于是 `APP_ADC_IDX_MQ4(1)` 读到的是 rank3（PA4 的 5 V 检测），`APP_ADC_IDX_V5(2)` 恒为 0——
**数值看着合理但整体错位**，比崩溃更难查。正确写法是 `uint16_t[3]` + 启动时强转成 HAL 形参要求的 `uint32_t*`：

```c
static uint16_t s_dma[APP_ADC_BUF_LEN];
HAL_ADC_Start_DMA(&hadc1, (uint32_t *)(uintptr_t)s_dma, APP_ADC_BUF_LEN);
```

> 教训：注释里「HAL 会替我做某种换算」这类断言必须回到 HAL 源码逐层验证：
> `HAL_ADC_Start_DMA` → `HAL_DMA_Start_IT` → `DMA_SetConfig` → `CNDTR`。

### 3.10 看门狗主用片内 IWDG，外部 TPL5010 降为预留

**主用片内 IWDG**（`board.c` 直接写寄存器，约 20 行，不依赖 HAL 的 IWDG 驱动）：

- `KR=0xCCCC` 启动 → `KR=0x5555` 允许改写 → `PR=/64`、`RLR=625` → 等 `SR` 的 PVU/RVU 清零 → `KR=0xAAAA` 重装
- 定时：LSI ≈40 kHz ÷64 ≈ 625 Hz，625 计数 → **标称 1.0 s**；LSI 30~60 kHz 频偏下实际 **0.67~1.33 s**
- 喂狗周期 `APP_WDG_FEED_MS = 200 ms`（5 倍余量），喂狗即 `KR=0xAAAA`
- **启动点**：`app_init()` 最后一行 `board_watchdog_start()`。IWDG 一旦启动只能靠复位停止（F1 安全特性），放最后启动可避免初始化卡死 → 复位 → 再卡死 的循环
- 副作用（有意）：`Error_Handler()` 里的 `while(1)` 现在会在 1 s 后被 IWDG 打回重启，而不是永久挂死
- 复位来源可查：`RCC->CSR` 的 `IWDGRSTF`（`RCC_FLAG_IWDGRST`）——现场排查「是喂狗超时还是上电复位」用这个标志

**外部 TPL5010 保留为预留**：`board_watchdog_feed()` 仍会翻转 PB9，未装芯片时空转无副作用；只有当需要「外设供电域一起断电重启」时才装（片内 IWDG 只能复位 MCU，救不了雷达模组自己死机）。

> 为什么不启用 `HAL_IWDG_MODULE_ENABLED`：仓库里没有 `stm32f1xx_hal_iwdg.c`，开宏会导致 CubeMX 重生成后链接失败；直接写 4 个寄存器更稳，也不受 CubeMX 影响。

---

### 3.11 双端编解码用同一个可执行文件交叉验证（`test_cross_link`）

链路 B 的两端是**两份独立写的 C 代码**（ESP32 `main/stm32_link.c` 与 STM32 `Core/Src/sl_frame.c`）。
它们在实机上不一致时的表现是「完全没反应」，日志里看不出是谁的错。所以测试把两边**编进同一个可执行文件**：

- ESP32 侧源码原样参与编译，只用 `-D` 把它的 `sl_*` 公开符号改名成 `esp_sl_*`（两边头文件同名同宏，无法共处一个翻译单元）；
- `test/esp_shim.c` 是唯一桥接层，对外只暴露 `esp_shim_*` 与普通类型，ESP32 的宏与结构体不外泄；
- 断言覆盖：CRC 一致 → 同输入编码字节相同 → STM32 发 / ESP32 解字段一致 → ESP32 回 `0x12` / STM32 解出 acked_seq → 同 SEQ 重发被判 dup 但仍回 ACK → 未知 CMD 回 result=2 → ESP32 的 `0x01` 雷达帧 / `0x11` 零长帧 STM32 都能解；
- 两组端到端语义用例：① **ACK 丢失 → 200 ms 后重发同一帧 → ESP32 判 dup 不重复上报 → 补到的 ACK 让队列清空**；② **反向对照**：若把重发改成重新编码换新 SEQ，ESP32 判 `dup=0` 会再上报一次——这条用例把「换 SEQ = 云端两条跌倒」钉成回归测试，防止有人「优化」重传路径时改错。

**这套交叉测试抓到了一个真 bug（2026-10-24）**：`sl_frame.c` 在 TICK 收完进入 CRC 状态时没把 `idx` 归零，
而 CRC 状态正是用 `idx` 区分高低字节。结果 **`LEN=0` 的帧（`0x11` 取消、`0x12` 确认）永远校验失败**——
编码侧完全正确、单端往返用例也照不到（单端测试一直用 LEN>0 的帧）。修好后补了 `test_zero_len_roundtrip` 回归用例。
这个 bug 不进 `test_cross_link` 就发现不了：它只在「一端编、另一端解」且恰好是零长负载时暴露。

### 3.12 编译通过 ≠ 接线正确：四个「写好了却没人调用」的缺口

573 项单测只覆盖**纯逻辑**模块（`sl_frame`/`fall_sm`/`link_pending`/`cross_link`/`e2e_stack`），
碰 HAL 的外设路径一行都没被测到。逐行通读 12 个模块 + 回查 HAL 源码，抓到四个互相独立、且**全部 0 warning** 的缺口：

| 缺口 | 为什么编译器不报 | 修法 |
|---|---|---|
| `uart_tx_on_complete()` 零调用 → SU-03T 只播第一句 | 非 static 外部函数，没人调不产生 warning | `voice_on_tx_complete()` + `HAL_UART_TxCpltCallback` 的 USART3 分支 |
| `board_button_pressed()` 零调用 → PB8 按键完全没反应 | 同上 | `app_loop()` 第 4 步并入 `in.cancel_req` |
| `announce_req` 只置不清 → 修好上一条后会每 1 ms 重播一句 | `bool` 字段置 true 后再没人置 false，编译器不管 | `link_app_take_announce()` 取走式接口 |
| ADC DMA 缓冲类型错 → MQ-4 / V5 数值整体错位 | 强转能编译、数值也不越界，只能读 HAL 源码发现 | 见 §3.9 |

另外一处语义收紧：`a || f()` 里**带副作用的函数放在右边会被短路跳过**。
`in.cancel_req = voice_cancel || link_app_take_cancel() || btn_cancel` 会在语音取消为真时跳过 `link_app_take_cancel()`，
把 `0x11` 标志留在结构体里，下一拍再触发一次取消。改为三个来源各自先求值再合并。

**纪律**：新加一个对外 API 后，用 grep 确认**至少有一个调用点**；只有声明+定义、没有调用点的函数要么接上，要么删掉——不要指望编译器替你查这个。

---

### 3.13 端到端软件在环：把「两次转换之间」也测掉（`test_e2e_stack`）

前四套测试各自只证明「本模块对」。但 WP10 要的是「跌倒 → 本地声光 → 家属端可见」，
链路上最容易错的不是单个模块，而是**两次转换之间的字节与字段**：`fall_sm` 的 `sm_out_t` → `sl_frame` 编码 →
ESP32 `stm32_app.c` 解码 →（`main.c` 的 `handle_event` 拆包）→ `uplink.c` 的 JSON。这一段错一个偏移，
表现就是「云端没反应」或「字段对不上」，而且两边日志看起来都正常。

做法与 §3.11 同源：把**两端固件真实源码**编进同一个主机可执行文件（ESP32 侧用同一组 `-Dsl_xxx=esp_sl_xxx` 改名），
再让一个跌倒事件真的走完全程，断言最终发出的 MQTT 主题、`retain` 标志与信封里的每个字段。
唯一被复制的是 `handle_event` 的字段偏移（它依赖 `app_json.h` 的结构体，无法直接复用 ESP32 的 `main.c`），
字节本身全部由两端真实编解码产生。

150 项断言里，最值得留意的四条：

| 断言 | 为什么它值钱 |
|---|---|
| [6] 断网补传后 `event_id` **与离线时相同** | 补传若重新分配号码，同一场跌倒会在云端变成两条。号码必须在入队时定死 |
| [7] 掉电重启后缓存与 `event_id` 高水位都留住，号码**严格递增不回落** | 高水位回落会与库里已有事件撞号，后端 `findEvent` 去重会把新事件当重复丢掉 |
| [8] voice answer(3) **必须不上云** | 「我没事」是应答不是事件，上云会让家属端多出一条无意义告警 |
| [9] 信封九个必填键 + 枚举白名单对齐 `backend/src/mqtt/ingest.js` | 后端拒收是**静默**的（只打日志、不回报），字段名写错在设备侧看不出来 |

**这套测试第一次跑就抓到一个致命 bug**：ESP32 `app_json.c` 的 `write_payload()` 末尾写的是 `"}}"`，
每条事件 payload 都多一个右花括号，信封拼出 `..."payload":{...}}}` → 后端 `JSON.parse` 抛异常、整条拒收。
也就是说**所有跌倒/久滞/呼救/活动/环境事件都会被静默丢弃**，而 state 主题（自带闭合）一切正常。
992 项 ESP32 单测（当时）全绿也没发现：`aj_test.c` 只做 `has()` 子串断言和「首字符 `{`、末字符 `}`」检查，
多一个 `}` 仍然全过。**子串断言测不出结构错误** —— 这条教训比 bug 本身更值得写进论文。

修法：`write_payload()` 改为 `"}"`（信封的闭合括号归调用方 `app_json_event`/`app_json_event_raw`，
因为同一函数也被用来把 payload 文本存进 cache 记录，那里没有信封）；`aj_test.c` 增加 `json_braces_ok()`
逐字符扫描（跳过字符串字面量与转义，深度不得为负、末尾必须归零），aj_test 从 92 → 96 项。

> 这套测试**仍然不等于实机验收**：`sm_in_t` 里的雷达/高度/PIR 是构造出来的，不是 ADC 与 GPIO 的真实电平；
> 声光、看门狗、OLED 一行都没被执行到。它证明的是「软件链路对」，实机证明的是「接线与器件对」，两者不可互替。

### 3.14 真 broker + 真后端联调（`tools/e2e-firmware-live.mjs`）

软件在环只到「固件认为该发什么」。再往前一步：把这些载荷真的发到 Mosquitto、真的进 SQLite、再经 REST 读回来核对。

- 固件侧驱动 `test/test_e2e_live.c` → `build/test_e2e_live.exe`：用真实固件代码产出 7 条载荷并逐行打印 JSON
  （跌倒 → 同 payload 重发模拟 QoS1 重复 → 久滞 → 呼救 → 燃气 → state → 断网补传），参数 `-q` 静默、`-s N` 指定起始 event_id。
- Node 侧 `backend/tools/e2e-firmware-live.mjs`：以设备账号 `bath01-node` 发布，订阅 `elder/bath01/ack` 验证反向链路，
  再用 REST 逐条核对落库结果、去重、`offline_replayed`、state 快照，最后 `POST /api/events/:id/ack` 并等 1200 ms 看设备侧是否收到。

**实测 `ALLPASS=true`（18 条 PASS）**。这一步才发现上面的花括号 bug —— 因为只有真 `JSON.parse` 才会拒绝它。
## 四、构建

### 4.1 整机固件（CubeIDE headless）

CubeIDE 自带命令行构建，**不需要开 GUI**：

```powershell
# 注意：用 workdir 参数切目录，不要写 cd /d（bash 下会报 too many arguments）
& 'D:/STM32/STM32CubeIDE/STM32CubeIDE_1.19.0/STM32CubeIDE/stm32cubeidec.exe' `
    -nosplash -application org.eclipse.cdt.managedbuilder.core.headlessbuild `
    -data 'D:/Desktop/.EndStudy/STM32-code/workspace' `
    -build STM32_code/Debug
```

当前结果：**`0 errors, 0 warnings`**，`text 38640  data 96  bss 7344  dec 46080  hex b400`（ELF 1059284 B）。

> **16 字节的差异来自工具链版本，不是源码差异**（2026-10-24 实测确认）。本机装了两套：
> `com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.13.3.rel1...`（gcc 13.3.1）与
> `...14.3.rel1...`（gcc 14.3.1）。**CubeIDE headless 与 GUI 都默认用 14.3**；
> 而 `mingw32-make` 走 PATH 里排在前面的那套 —— 把 13.3 放前面就得到 `38624 / 46064 / b3f0`（ELF 1059580 B），
> 把 14.3 放前面就与 IDE 完全一致 `38640 / 46080 / b400`（ELF 1059284 B）。同一份源码、同一份 makefile，
> 连 `objects.list` 顺序都一样，差异只在 `libc_nano.a` 与 `memset` 之类的库内联。
>
> **所以本仓库的体积口径以 14.3 为准**（与 CubeIDE 一致）：`text 38640 / data 96 / bss 7344 / dec 46080 / hex b400`，ELF 1059284 B。
> 早前记录过的 `37720 / 45160`、`37744 / 45184 / b080`、`37728 / 45168 / b070` 来自**源码更早版本**，已作废；
> `38624 / 46064 / b3f0` 不是作废值，而是**同一份源码用 gcc 13.3 构建**的结果 —— 报数字时必须带上工具链版本，否则两个都对、看起来像互相矛盾。

`mingw32-make` 等价命令（bash，**把 14.3 放 PATH 最前才与 IDE 同数**）：

```bash
export PATH="/d/STM32/STM32CubeIDE/STM32CubeIDE_1.19.0/STM32CubeIDE/plugins/com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.14.3.rel1.win32_1.0.100.202602081740/tools/bin:/f/Mingw64/mingw64/bin:$PATH"
cd STM32-code/STM32_code/Debug && mingw32-make clean && mingw32-make all -j4
```

> ⚠️ **不要手工 `rm -rf` `Debug/Core` / `Debug/Drivers` / `Debug/Startup`**：这些目录里不只有 `.o`，
> 还有每个子目录的 `subdir.mk`（真正定义「哪个 `.c` → 哪个 `.o`」的编译规则）。删掉后顶层 `makefile` 的 `-include` 找不到这些规则，
> 被删子目录贡献的 `$(OBJS)` 项随之消失（全删就是空集），**make 手里不再有任何编译 `.o` 的命令**；
> 但链接目标仍然会执行 —— `STM32_code.elf` 这条规则还依赖 `objects.list` 与顶层 `makefile`，两者都还在，目标就算「过期可做」。
> 于是它直接跑 `arm-none-eabi-gcc -o STM32_code.elf @objects.list`，而 `objects.list` 里列的 42 个 `.o` 已经没有了：
> 全删 → 报 `cannot find ./Core/Src/adc.o` 之类；只删 `Core/Startup` → 报 `cannot find ./Core/Startup/startup_stm32f103c8tx.o`（2026-10-24 实测两种都复现）。
> 表面像「链接器坏了」，实际是**编译规则被删了、链接器只是诚实地抱怨缺输入**。
> 那时**只能用 CubeIDE headless 重新生成**（`-build` 或 `-cleanBuild` 都会重建 `Debug/` 下的整套 makefile）：
> `stm32cubeidec.exe -nosplash -application org.eclipse.cdt.managedbuilder.core.headlessbuild -data <workspace> -cleanBuild 'STM32_code/Debug'`。
>
> `mingw32-make clean` 本身是安全的（它按 `subdir.mk` 里的规则逐个删 `.o` 与 `.d`，不删 makefile 自己），
> 实测 `clean` → `all` 连跑通过、体积稳定 `38640 / 96 / 7344 / 46080 / b400`。

产物在 `STM32_code/Debug/`（`.elf` / `.map` / `.list`）。

### 4.2 主机单元测试

```powershell
powershell -ExecutionPolicy Bypass -File STM32-code/test/run_tests.ps1
```

自动找 `F:\Mingw64\mingw64\bin\gcc.exe`（找不到就退到 PATH 上的 gcc），
编译参数 `-std=c11 -Wall -Wextra -Werror -O1 -g -I Core\Inc`。

> **`run_tests.ps1` 必须保持 ASCII-only**：带中文注释的 `.ps1` 即使存成 UTF-8 with BOM，
> PowerShell 也可能按 GBK 解码并报 `ParserError: 字符串缺少终止符`。
> 另外**不能用行继续反引号**（`` ` ``）——写文件时会被模板字面量处理截断。参数一律写成 `@(...)` 数组 + 单行。

当前：`test_sl_frame` 59 项 + `test_fall_sm` 191 项 + `test_link_pending` 76 项 + `test_cross_link` 97 项 + `test_e2e_stack` 150 项 = **573 项全绿**。

脚本末尾还会构建 `build/test_e2e_live.exe`（WP10 真 broker 联调驱动）并跑一次 `-q` 自检。

---

## 五、运行时行为

### 5.1 `app_loop()` 十一步

主循环是**非阻塞**的，1 ms 节拍由 TIM2 中断推进（`board_take_tick()` 取一次令牌，没到点就直接 return）。
**任何地方都不许 `HAL_Delay`**——阻塞一次就等于把这 1 ms 节拍丢掉，确认窗口会漂。

| # | 步骤 | 做什么 |
|---|---|---|
| 1 | `sensors_poll` | ADC-DMA 快照、MQ 阈值回差、加热稳定期屏蔽 |
| 2 | `link_app_poll` | 解析 USART2 收到的字节、推进重发、判链路超时 |
| 3 | `voice_poll` | 取 SU-03T 事件，HELP/CANCEL/ANSWER 各发一帧 `0x04` |
| 4 | 组 `sm_in_t` | 雷达字段 / 退化判据 / PIR / TX2 / 取消（**语音 ∥ `0x11` ∥ PB8 按键，三者各自求值后合并**，不能放在 `\|\|` 右边短路）/ 应答 |
| 5 | `sm_step` | 状态机推进 |
| 6 | `alarm_step` | 声光模式 |
| 7 | 语音播报 | 呼救 / 询问 / 取消 / ESP32 下发的 announce（**取走式**：`link_app_take_announce()`，否则每 1 ms 重播一句） |
| 8 | 上报 | `0x10` / `0x13`，另 `report_pir`（变化即报，否则 10 s 心跳）、`report_mq`（变化即报，否则 30 s） |
| 9 | OLED | 填 `oled_view_t`，模块内部限速分页 |
| 10 | 日志泵 + 诊断 + 喂狗 | `log_poll()`；每 60 s 一行 `[stat]`（`logdrop`/`voxerr`/`olenerr` 等）；200 ms 翻转 PB9 |
| 11 | 状态灯 | 链路正常 1 Hz 心跳，断链 250 ms 快闪 |

### 5.2 有人判据的两条路径

**正规路径**：ESP32 每 1 s（边沿变化立即）转发 `0x01`，带 `present / is_fall / height_m`。
STM32 用这三个字段做判定，高度判据可用。

**退化路径**：只在两种场合生效——① ESP32 是旧固件、从未发过 `0x01`；
② 超过 `APP_RADAR_LOST_TIMEOUT_MS`(60 s) 没收到 `0x01`（`link_app_poll` 已把 `radar_valid` 清掉）。
此时只有 PIR 电平与 TX2 硬线可用，**没有高度信息**。
> 这个退化分支论文里要写明，不能假装高度判据一直有效。

### 5.3 链路失效的判定

| 现象 | 判据 | 后果 |
|---|---|---|
| 连续错帧 | `SL_FAIL_THRESHOLD`(5) 次 | `link_ok = false` |
| 静默 | 超过 `SL_LINK_SILENCE_MS`(5000) 没收到合法帧 | `link_ok = false` |
| 雷达数据过期 | 超过 `APP_RADAR_LOST_TIMEOUT_MS`(60 s) 没收到 `0x01` | 清 `radar_valid`，退化判据 |
| 半包 | 超过 `SL_FRAME_TIMEOUT_MS`(100) 没凑齐 | 丢帧 + 计数 |

---

## 六、当前完成度与缺口

| 项 | 状态 |
|---|---|
| WP3 本地闭环固件 | 代码完成，**缺实机验收**（LED/蜂鸣器/按键/PIR/MQ 逐项验证未做） |
| WP4 判定状态机 + 内部帧 | 代码完成 + 单测全绿，**缺与 ESP32 的对测** |
| 实机联调 | 未开始（本机无 USB 串口设备） |
| 长跑稳定性 | 未开始 |

**软件链已闭、硬件链未验（2026-10-24）**：

| 已验证 | 证据 |
|---|---|
| 双端编解码字节一致 | `test_cross_link` 97 项（含 LEN=0 帧真 bug 回归） |
| 判定 → 上报 → MQTT JSON 全链字段正确 | `test_e2e_stack` 150 项 |
| 真 broker + 真后端落库/去重/补传/ack | `backend/tools/e2e-firmware-live.mjs` → `ALLPASS=true` |

**已知待办**：

1. OLED I²C 地址需实物丝印确认（固件已用 0x3C→0x3D 自动探测规避，但 `硬件搭建说明书` 第 85 行仍标未闭环）；
2. `confirm_pir_max_ms` 默认 0 是否要放宽，等实测确认率数据；
3. `test/build/` 下的 `.exe` 是单测产物，重跑 `run_tests.ps1` 会重新生成；
4. **实机联调一步都还没做**：ADC 真实分压、PIR/TX2 电平、声光、看门狗复位、OLED、长跑 —— WP3/WP4 的验收勾选全部押在这里。

---

## 七、改动记录（谁改了什么、为什么）

> 规矩：**在这个目录里留下代码，就补一行「改了什么 + 为什么」**（见 [AGENTS.md](../AGENTS.md)）。
> 架构级决策的完整理由在 [issues/18-stm32.md](../issues/18-stm32.md) 的 `## Answer`，本节只记「什么时候动了哪一块、去哪看」。

| 日期 | 改了什么 | 为什么 | 细节在哪 |
|---|---|---|---|
| 2026-11-25 | 燃气报警**取消锁存**：sm_t 加 `gas_muted`；IDLE/OCCUPIED 两态取消语义从「凡 cancel_req 当拍压掉」改为「按一次锁存静音，气体散去（over 回落）自动复位」；test_fall_sm 补 3 断言（松开保持静音 / 散去解除 / 再越限重报） | 实机复测暴露缺陷：`cancel_req` 是**一拍事件**（按键消抖后只 true 一拍），旧实现松开按键下一拍即复响，用户体感「按键取消不了」。真实产品语义应为：按一次确认无危险即静音，直到气体散去 | 本行；fall_sm.c 注释；实机调试档案.md 案例 4 |
| 2026-11-25 | **燃气本地报警补实现**：`fall_sm.h` sm_in_t 加 `gas_over` 字段；`fall_sm.c` IDLE/OCCUPIED 两态加 gas_over→alarm_on 路径；`app.c` 主循环填充 `in.gas_over`；`test_fall_sm.c` 加 2 用例 | 打火机实验 SWD 实证功能缺口：mq2.over=1 置位但无声光——`report_mq` 只上云，`sm_in_t` 无 mq 字段（A3 §5 燃气=L3）。**实机验证通过**：PIR 挥手进 OCCUPIED 后燃气越限 → 红灯闪+蜂鸣响 | 本行；fall_sm.c 注释；实机调试档案.md 案例 4 |
| 2026-11-24 | `link_app.c` link_ok 终版判据：**只由 0x01 帧且高度合法（0.05–4.0 m）置位**，0x11 补 LEN=0 门；`selftest_outputs` 修复编译错误（buzz 未声明） | 绿灯假亮终案：TX(PA2)→悬空 RX(PA3) 自收回波（3s PIR 心跳 0x02 的畸变片段）偶发凑出合法帧，v2 时间门/v3 同 CMD 三发门/白名单全部被穿或被绕。**调试期间 build 脚本静默失败**（app.c 编辑引入 buzz 未声明编译错误，EXITCODE=1 被吞），v2–v4 三版固件实际没烧进板子——SWD 读到的全是 01:00 旧版行为。修编译错误后 v4 真正烧入：SWD 探针（.auto/probe_link.py 读 s_st@0x20000b04）确认 link_ok=0 恒定、绿灯灭。SWD 取证：cancels 曾被回波假 0x11 灌到 74（fall_sm 只在报警态消费 cancel_req，空转态假取消自然丢弃，无功能损害） | 本行；link_app.c 注释 v4；.auto/probe_link.py |
| 2026-11-24 | `link_app.c` link_ok 终版判据：**只由 0x01 帧且高度合法（0.05–4.0 m）置位**，0x11 补 LEN=0 门；`selftest_outputs` 修复编译错误（buzz 未声明） | 绿灯假亮终案：TX(PA2)→悬空 RX(PA3) 自收回波（3s PIR 心跳 0x02 的畸变片段）偶发凑出合法帧，v2 时间门/v3 同 CMD 三发门/白名单全部被穿或被绕。**调试期间 build 脚本静默失败**（app.c 编辑引入 buzz 未声明编译错误，EXITCODE=1 被吞），v2–v4 三版固件实际没烧进板子——SWD 读到的全是 01:00 旧版行为。修编译错误后 v4 真正烧入：SWD 探针（.auto/probe_link.py 读 s_st@0x20000b04）确认 link_ok=0 恒定、绿灯灭。SWD 取证：cancels 曾被回波假 0x11 灌到 74（fall_sm 只在报警态消费 cancel_req，空转态假取消自然丢弃，无功能损害） | 本行；link_app.c 注释 v4；.auto/probe_link.py |
| 2026-11-24 | **踩坑三条**（本次破案的经验，遇同类问题先查）：① headless build 静默失败——EXITCODE=1 被外层包装吞掉，ELF 时间戳不动，烧的永远是旧固件；**验证固件是否真烧进：比对 ELF LastWriteTime 与源文件编辑时间**。② 编译错误藏在编辑连带处（删 `bool buzz` 但 log_printf 还引用）——改一处要全文搜同函数内的引用。③ **SWD 内存探针 = 裸机调试终极武器**：`STM32_Programmer_CLI -r <符号地址> <len> out.bin` 读运行态变量，`.auto/probe_link.py` 每秒采样——不接串口也能看清固件内部状态（本次全靠它破案） | 本行 |
| 2026-11-24 | link_ok 判据 v3：同 CMD 帧在 **5 s 内连发 ≥3 次**才置 link_ok（s_last_cmd/s_last_cmd_ms/s_same_cmd_hits 三静态量；link_app_init 清零） | v2「两帧间隔 ≤3s」仍被穿过（实测 RESET 后绿灯还亮——假帧到达间隔 <3s，比预想密一个量级）。毛刺凑出的假帧 CMD 分布随机，同 CMD 三连发概率≈0；真链路 ESP32 每秒 1 帧 0x01，5 s 内必有三发，零误伤 | 本行；link_app.c 注释 v3 |
| 2026-11-24 | `link_app.c` `handle_frame()` 置 link_ok 加固：单帧即置 → 两帧间隔 ≤3 s 才置（v2） | 调试期 PA3 悬空收环境毛刺，偶发凑出通过 CRC 的假帧 → link_ok 被单帧污染（实测绿灯"灭几秒→亮"循环）。注：v1 初版判定写在本帧更新 last_rx_ms 之后（自己比自己恒真），已修正次序 | 本行；link_app.c 注释 |
| 2026-11-24 | `link_app.c` `handle_frame()` 置 link_ok 加固：单帧即置 → **两帧间隔 ≤3 s 才置**（判定用上一帧时刻，本帧写入在其后） | 调试期 PA3 悬空收环境毛刺，偶发凑出通过 CRC 的假帧 → link_ok 被单帧污染（实测绿灯"灭几秒→亮"循环，RESET 后复现）。假帧到达间隔 >3 s 被门拦住；真链路 ESP32 每秒 1 帧（间隔 1 s < 3 s）零影响。注：v1 初版判定写在本帧更新 last_rx_ms 之后（自己比自己，恒真），已修正次序 | 本行；link_app.c 注释 |
| 2026-11-24 | 蜂鸣自检 v5 固化：三连嘀 150ms/间隔 300ms；首声弱判为模块起振特性（万用表读数糊 = PB5 在快速翻转 = 三段脉冲都在出），接受现状 | 迭代 v2–v5 后收益递减，自检目的（链路活）已达成；真报警为 1Hz 持续方波，无此工况 | app.c 注释 v5 |
| 2026-11-23 | 蜂鸣自检 v4：三连嘀改 for 循环**三段等价**（各 false=响 120ms + true=停 80ms） | v3 的 true/false 混排让第三声驱动前静置不足 → 音弱（用户实测两强一弱）；等价三段音量一致 | 本行；app.c 注释 v4 |
| 2026-11-23 | 蜂鸣自检 v3：单声 150ms → 三连嘀；总阻塞 ≈3.5s | 单声偏弱（用户实测"很小声"）；阻塞总量 IWDG 未启动前，安全 | 本行；app.c 注释 v3 |
| 2026-11-23 | `selftest_outputs()` 蜂鸣发声补 `HAL_Delay(150)`（首版 µs 级脉冲太短，起振+人耳都捕捉不到——实测没响） | 低触发模块起振需 10–50 ms，µs 级拉低等于没响；150 ms 短嘀清晰可辨 | 本行；app.c 注释 v2 |
| 2026-11-23 | `app.c` `selftest_outputs()` 蜂鸣自检改为 `board_buzzer(false)`（拉低发声） | MH-FMD 低触发下，原 `buzzer(true)`（拉高）物理上是静音——自检验证不到蜂鸣链。改为 false = PB5 低 = 模块短鸣一声，上电即听诊：嘀→红 1.5s→绿 1.5s→安静 | 本行；app.c 注释 |
| 2026-11-23 | `app.c` 新增 `selftest_visual()`（红灯 1.5s → 绿灯 1.5s → 灭，app_init 内 HAL_Delay 阻塞 3s，IWDG 未启动安全）并挂进上电序列 | 静默态下 PA5/PA6 均为 0V（正常），无法裸眼区分「引脚好」与「引脚坏恰好静默」——换 LED 后仍不亮的争议需要一个主动输出判决。上电序列即引脚健康检查：哪只不亮且该路无电压即该路坏 | 本行；app.c 注释 |
| 2026-11-23 | `gpio.c` PB1（TX2 输入）NOPULL → **PULLDOWN** | 调试期 TX2 未接（11-13 接线时橙线拔下待重接），PB1 浮空电平漂移 → 假报警（红灯闪/常亮、蜂鸣反相响、用户观测"跟着红灯频率响"的错相即此）。TX2 真接上后为推挽驱动，40kΩ 下拉不影响电平 | 本行；A9 §2.2 |
| 2026-11-18 | `board.c` `board_buzzer()` 输出极性反转（on → GPIO_RESET）；无源码外的其它改动 | 实机蜂鸣器为 MH-FMD 模块，丝印「低电平触发」——旧固件「高=响」与之相反：实测上电常响、报警时响停与红灯错相。alarm 层不动，极性在板级驱动层反转；烧录验证已过，报警同相同步待接 PIR 后观察 | 本行 + A5 §1.1c（模块识别） |
| 2026-10-24 | 应用层从零落盘：`board`/`log`/`uart_tx`/`sensors`/`alarm`/`voice`/`sl_frame`/`link_pending`/`link_app`/`fall_sm`/`app` 十一个模块 + `app_config.h`/`board_pins.h` | `.ioc` 只生成 HAL 骨架，判定链、上报、声光、语音一行业务代码都没有 | §一 表格、§3.1–3.11 |
| 2026-10-24 | 补 `oled`（`Core/Src/oled.c` + `Core/Inc/oled.h`），接进 `app_init`/`app_loop` 第 9 步 | `硬件搭建说明书` §4.3/§4.4.1 承诺了状态显示，代码里没有这个文件；这是文档与实现唯一「整块缺失」的模块 | §3.8 |
| 2026-10-24 | 新增 `test/test_e2e_stack.c`（150 项）+ `test/test_e2e_live.c` + `test/esp_uplink_shim.c/.h`；`run_tests.ps1` 增加 E2E 段 | 前四套只证明「本模块对」，证明不了「两次转换之间字段没错位」。把两端真实源码编进同一个可执行文件，让跌倒从 `fall_sm` 一路走到 ESP32 的 MQTT JSON，才能在没有板子的情况下验证 WP10 的契约 | §3.13、`test/README.md` 五/六节 |
| 2026-10-24 | 联调脚本抓出并修掉 ESP32 `app_json.c` 的 `write_payload()` 多一个 `}` | 每条事件 payload 以 `}}` 结尾，信封拼出 `...}}}`，后端 `JSON.parse` 拒收 → **所有事件被静默丢弃**，而 state 正常。992 项 ESP32 单测（当时）全绿也没发现（只做子串断言）。已在 `aj_test.c` 加括号配平检查（96 项） | `test/README.md` 五节末注 |
| 2026-10-24 | `backend/tools/e2e-firmware-live.mjs` + `test_e2e_live.exe`：真 broker + 真后端联调 | 编译通过、单测全绿都还只是「我以为的协议」。只有真发到 Mosquitto、真进 SQLite、再经 REST 读回来，才能证明两份固件与后端三方契约一致 | `test/README.md` 六节 |
| 2026-10-24 | 修 4 个接线缺口：ADC DMA 缓冲 `uint32_t[3]`→`uint16_t[3]`、`voice_on_tx_complete()` 补进 USART3 完成回调、`announce_req` 改取走式、PB8 按键并入 `cancel_req` | 四个缺口**编译 0 warning、单测全绿（当时 423 项）**却功能没接上，只有靠「每个对外 API 是否有调用点」的 grep 审计才查得出来 | §3.9、§3.12 |
| 2026-10-24 | 澄清构建体积口径：本机两套 ARM GCC（13.3.1 / 14.3.1），**CubeIDE 用 14.3**，`mingw32-make` 用 PATH 最前的 | 同一份源码、同一份 makefile，13.3 得 `38624 / b3f0`（ELF 1059580 B）、14.3 得 `38640 / b400`（ELF 1059284 B）。差别只是 `libc_nano.a` 与 `memset` 之类的库内联。**不写工具链版本的体积数字没有意义**，两个都对却看着像互相矛盾 | §4.1 blockquote |
| 2026-10-24 | 纠正一条**我自己写错的**构建说明：原文说「`make clean` 之后再 `make all` 会失败」，实测恰好相反 | 实测 `mingw32-make clean` 会按各 `subdir.mk` 删干净 42 个 `.o`，紧接着 `all` 正常重建、体积不变（连跑多次一致）。真正会失败的是**手工 `rm -rf` `Debug/<子目录>`** —— 那些目录里放着 `subdir.mk` 本身；删掉后 make 仍会链接但不编译，报 `cannot find ...o`。已把 ⚠️ 段落改写成「别删 Debug 子目录」+「clean 安全」，并补两种实测报错样本 | §4.1 |
| 2026-10-24 | 12 个自建模块（`Core/Src` 12 个 .c + `Core/Inc/app_config.h`）补齐 doxygen 注释：文件头（职责 + 1 ms 主循环/中断运行上下文）、导出函数（参数/返回）、关键「为什么」行内注释；`link_app.c` default 分支注释改为如实描述「忽略未知命令」 | Lead 派的注释专项：README §三的设计决策（§3.3 整数毫秒、§3.5 同 SEQ 重发、§3.9 ADC/CNDTR、§3.10 IWDG 最后启动、§3.8 OLED 三件套、§3.12 接线缺口教训等）落到代码里，半年后改代码的人不必回翻 README 才敢动手。纯注释改动：573 项主机单测全绿、CubeIDE headless 0 err 0 warn、体积 text 38640 与基线一致 | 各模块文件头与函数注释；§3.3–3.12 |
| 2026-10-25 | PIR 心跳周期 10 s → 3 s：新增 `APP_LINK_PIR_HEARTBEAT_MS=3000`（app_config.h，注释写明依据），`app.c report_pir` 的字面量 `10000u` 改用该宏 | 双端审计 P1-1：平静时 STM32 唯一周期帧是 10 s PIR 心跳 > ESP32 `SL_LINK_SILENCE_MS=5000`，导致对端 link_stm32 每 10 s 假翻转、每次恢复还触发 0x01 force 补发放大抖动。3 s ≤ 阈值一半留双倍余量；变化仍立即上报，心跳只兜底。573 项单测全绿、0 err 0 warn、体积不变（text 38640 / dec 46080） | app_config.h、app.c `report_pir` |

---

## 八、相关资料

- [技术文档索引](../docs/README.md)
- [内部帧与 MQTT 主题表](../docs/通信协议_内部帧与MQTT主题表.md)（A1）
- [判定与报警时效口径](../docs/判定与报警时效口径.md)（A3）
- [接线图与连线表](../docs/接线图与连线表.md)（A9）
- [开工任务清单](../项目文档/开工任务清单.md)（WP3 / WP4）
- [ESP32 固件说明](../ESP32-code/README.md)（对端行为）