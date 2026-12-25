# ESP32 节点固件（elder-fall-node）

ESP32-S3 侧固件工程，基于 **ESP-IDF v6.1**（不使用 Arduino）。工程位于 [elder-fall-node](elder-fall-node)。

## 依据设计说明的职责

1. 经 UART 解析 LD6002C 毫米波雷达的 TinyFrame 上报（链路 A）
2. 经 UART 接收 STM32 的判定结果与状态（链路 B，内部帧 `0xEB90`）
3. 经 Wi-Fi 用 MQTT 上报事件与状态，含心跳与遗嘱（链路 C）
4. 断网时本地缓存事件，恢复后按 `event_id` 递增补传
5. 发布跌倒 / 久滞 / 求助 / 活动 / 环境事件，维持 `state` 保留主题

## 构建环境

本机 ESP-IDF 安装目录与官方默认布局不一致，**不要用 `export.ps1`**（会报 Python 虚拟环境找不到）。改用本目录的 [env.ps1](env.ps1)：

```powershell
# 在仓库根目录执行
. .\ESP32-code\env.ps1

cd .\ESP32-code\elder-fall-node
idf.py set-target esp32s3
idf.py build
idf.py -p COM<N> flash monitor
```

> `env.ps1` 必须保持 **UTF-8 with BOM** 编码。无 BOM 时 PowerShell 按 GBK 解码中文注释，会吞掉引号导致 ParserError。

## 版本约束

| 项 | 值 |
|---|---|
| ESP-IDF | v6.1（源码 `F:\.esp-idf\.espressif\v6.1\esp-idf`） |
| 工具链 | `esp-15.2.0_20251204`（v6.1 不接受 14.2.0） |
| CMake / Ninja | 4.0.3 / 1.12.1 |
| 编码 | `PYTHONUTF8=1`（控制台 GBK，不设会报 Unicode 错误） |

论文中应写明只使用 ESP-IDF v6.1 一套，不要在两套 IDF 之间来回切换。

## 代码结构

```
elder-fall-node/
├── main/
│   ├── main.c            入口：初始化两条 UART 链路，主循环跑配置序列、链路健康与 0x01 转发
│   │
│   ├── ld6002c_tf.h/.c   链路 A 雷达 TinyFrame 编解码（7 状态字节流状态机）
│   ├── radar_config.h/.c 雷达上电配置序列状态机（纯逻辑，可主机单测）
│   ├── radar_uart.h/.c   雷达 UART1 驱动（事件队列 + 接收任务 + TX2 输入）
│   │
│   ├── stm32_link.h/.c   链路 B 内部帧 0xEB90 编解码（CRC16/MODBUS + 重同步）
│   ├── stm32_app.h/.c    链路 B 业务层：0x01 雷达状态转发、0x12 确认应答、重发去重、链路健康
│   ├── stm32_uart.h/.c   链路 B UART2 驱动（事件队列 + 接收任务）
│   │
│   ├── app_time.h/.c     ISO 8601 时间格式化（含「时间不可信」占位串）
│   ├── app_json.h/.c     MQTT 事件信封 / state / LWT 载荷拼装（纯逻辑）
│   ├── cache_store.h/.c  断网缓存环形索引 + 记录编解码（纯逻辑，上限 500 条）
│   ├── cache_port_lfs.h/.c 缓存端口的 LittleFS 落盘实现（读/写/截断）
│   ├── event_id.h/.c     event_id 分配器（号段预占，单调递增且掉电保持）
│   ├── evid_nvs.h/.c     event_id 的 NVS 持久化端口
│   ├── wifi_mgr.h/.c     Wi-Fi STA 连接、事件驱动重连、指数退避
│   ├── sntp_time.h/.c    SNTP 校时（非阻塞，主循环只做轮询）
│   ├── mqtt_conn.h/.c    MQTT 连接层：LWT、QoS1、ack 订阅、30 s 心跳
│   └── uplink.h/.c       上行编排：在线直发 / 离线入缓存 / 恢复后按序补传
│
├── partitions.csv         4 MB Flash 四分区表（app 3008 KB + littlefs 1 MB）
├── sdkconfig.defaults     固定配置（目标芯片、Flash 尺寸、自定义分区表、1 kHz tick）
└── test/
    ├── tf_test.c         链路 A 编解码单测（109 项）
    ├── rcfg_test.c       雷达配置序列单测（90 项）
    ├── sl_test.c         链路 B 编解码单测（161 项）
    ├── sa_test.c         链路 B 业务层单测（80 项）
    ├── aj_test.c         链路 C 时间与 JSON 载荷单测（96 项）
    ├── cs_test.c         断网缓存单测（304 项）
    ├── ei_test.c         event_id 分配器单测（93 项）
    └── up_test.c         上行编排与补传单测（79 项）
```

## 雷达链路引脚（实施计划 §5.2 B 表）

| 信号 | ESP32-S3 引脚 | 说明 |
|---|---|---|
| 雷达 RX0（Pin8） | GPIO17（ESP32 TX） | 115200 8N1，3.3V 直连 |
| 雷达 TX0（Pin7） | GPIO18（ESP32 RX） | 无流控 |
| 雷达 TX2（Pin4） | GPIO4（ESP32 输入） | 跌倒高电平，串口丢帧时兜底 |
| 调试串口 | GPIO43 / GPIO44 | UART0 |

> 雷达 **P19（Pin3 / Boot1）必须接低电平**才能启动，这一条最容易漏。

## 上电配置序列

按 [雷达 TF 帧协议](../docs/通信协议_LD6002C_TF帧.md) 附录 A 执行：

```
0xFFFF 查版本 → 0x0E06 读回实际参数 → 0x0E04 安装高度 → 0x0E08 跌倒阈值
→ 0x0E0A 灵敏度 → 0x0E0C 报警区域 →（可选）0x010E 开 Userlog
```

每条设置请求都要等 1 字节回包且 `0x01`=成功才算写入生效；失败按「重发 3 次 → 记该项失败 → 继续下一项」处理，不会因单项失败卡死整个序列。版本或参数读不到（重试用尽）才整体判 `FAILED`，那说明雷达根本不在线。

**参数默认值取规格书 GUI 实测列，不取协议默认值**：安装高度 2.200 m、阈值 0.65 m、灵敏度 3、区域 4 项均 1.000。原因见协议文档 §6.7——模块出厂参数可能与协议标注的默认值不同，真实值仍以 `0x0E06` 读回为准。

## 链路 B 引脚（接线图与连线表）

| 信号 | ESP32-S3 | STM32 | 说明 |
|---|---|---|---|
| 内部帧 TX | GPIO15 | PA3（USART2_RX） | 115200 8N1 |
| 内部帧 RX | GPIO16 | PA2（USART2_TX） | 与雷达口分开的两个 UART |

## 链路 B 确认机制（这一条最容易理解反）

协议 §2.3 原文是「**发送方**等 `0x12` 确认，200 ms 未确认则重发，最多 3 次」。`0x10` 跌倒与 `0x13` 久滞的**发送方是 STM32**，所以：

- **等确认的是 STM32**，ESP32 是接收方
- ESP32 的职责是**收到即回 `0x12`**，并在接收任务里直接发（不等主循环 20 ms 节拍，否则容易超过 200 ms）
- STM32 没收到确认会用**相同 SEQ** 重发，ESP32 据此**去重**——同 SEQ 同 CMD 只上报一次事件，但仍然回确认（不回确认 STM32 会一直重发）

其余传感器状态类帧（`0x01`–`0x04`）丢一帧无妨，不走确认，避免重传风暴。

## 链路 B 的 0x01 雷达状态转发（谁把雷达数据交给 STM32）

`0x01` 是**唯一 ESP32 → STM32 的数据帧**（`0x11`/`0x14` 是命令帧）。为什么要 ESP32 转发、而不是让 STM32 自己读雷达：

- **只有 ESP32 同时面对两条链路**：雷达走 TinyFrame（链路 A），STM32 走内部帧（链路 B）。雷达的 TF 帧不能直接进 STM32——两条链路的帧头、校验、字段全不同。
- **STM32 的判定依赖这三个字段**：确认窗口的第二判据（`0x0E0E` 高度持续低于阈值）与久滞判定（`0x0F09` 持续有人）都要 `present / is_fall / height_m`；没有 `0x01` 时 STM32 只能退化为 TX2 单判据，误报率上升。
- **`source` 固定填 0（UART 解析结果）**：STM32 自己也能读 TX2 硬线，让两边各读各的硬线更有诊断价值，ESP32 不替它下「两者一致」的判断。

实现上有三个刻意的选择（`main.c` 的 `forward_radar_status()` 与 `stm32_app.c` 的 `sl_app_send_radar_status()`）：

1. **必须在主循环发，不能在 `radar_rx` 任务里发**。链路 B 的 `tx` 是**单槽**，与接收任务回 `0x12` 确认共用；在接收任务里插一帧 `0x01` 会把确认挤掉，而 STM32 只等 200 ms，那一下就会触发无谓重发。
2. **槽被占时返回 `false` 让调用方下个节拍再来**，绝不覆盖。因此 `sl_app_send_radar_status()` 的返回值是「这次有没有排上」，不是「参数对不对」。
3. **1 s 周期 + 边沿立刻发**。`is_human` / `is_fall` 变化时置 `volatile bool s_radar_dirty`，主循环看到就立刻转发一帧（不等周期）；链路刚从断到通时也会 `force` 补发一帧，避免 STM32 白等 1 s。周期定 `RADAR_FWD_PERIOD_MS = 1000`，因为 STM32 侧 60 s 无更新才判雷达失效，1 s 足够，而 `0x01` 只有 7 B 不占带宽。

`is_fall` 的锁存语义：收到 TF `0x0E02` 即锁存该值；收到 `0x0F09` 报「无人」时**一并清零**——人都走了就不可能还躺着，留着会让 STM32 的确认窗口一直挂着一个过期的跌倒置信。

## 主机侧单元测试

协议层与配置序列都是纯逻辑，可脱离硬件验证：

```powershell
cd .\ESP32-code\elder-fall-node
gcc -std=c11 -Wall -Wextra -Werror -O1 -o tf_test.exe test\tf_test.c main\ld6002c_tf.c -I main -lm
.\tf_test.exe

gcc -std=c11 -Wall -Wextra -Werror -O1 -o rcfg_test.exe test\rcfg_test.c main\radar_config.c main\ld6002c_tf.c -I main -lm
.\rcfg_test.exe
```

再跑链路 B 两套：

```powershell
gcc -std=c11 -Wall -Wextra -Werror -O1 -o sl_test.exe test\sl_test.c main\stm32_link.c -I main -lm
.\sl_test.exe

gcc -std=c11 -Wall -Wextra -Werror -O1 -o sa_test.exe test\sa_test.c main\stm32_app.c main\stm32_link.c -I main -lm
.\sa_test.exe
```

链路 C 四套（不需要 ESP-IDF 头文件，纯主机逻辑）：

```powershell
gcc -std=c11 -Wall -Wextra -Werror -O1 -o aj_test.exe test\aj_test.c main\app_time.c main\app_json.c main\stm32_app.c main\stm32_link.c -I main -lm
.\aj_test.exe

gcc -std=c11 -Wall -Wextra -Werror -O1 -o cs_test.exe test\cs_test.c main\cache_store.c -I main -lm
.\cs_test.exe

gcc -std=c11 -Wall -Wextra -Werror -O1 -o ei_test.exe test\ei_test.c main\event_id.c -I main -lm
.\ei_test.exe

# up_test 需要 -DUPLINK_HOST_TEST：把 ESP_LOGx 映射成 printf 并兜底 Kconfig 宏
gcc -std=c11 -Wall -Wextra -Werror -O1 -DUPLINK_HOST_TEST -o up_test.exe test\up_test.c main\uplink.c main\app_json.c main\app_time.c main\cache_store.c main\event_id.c -I main -lm
.\up_test.exe
```

当前 **TF 109 + 配置序列 90 + 链路 B 编解码 161 + 链路 B 业务层 80 + 时间/JSON 96 + 缓存 304 + event_id 93 + 上行 79 = 1012 项全部通过**（`-O0/-O2/-Os` 三档一致）。

TF 测试向量取自协议文档 §11 示例帧复算表，覆盖示例帧逐字节过状态机、清单①②③缺陷帧、LEN=0 收尾、编码一致性、小端 float、重同步、ID 规避 SOF、编解码回环、越界保护。

配置序列测试覆盖默认参数取值、回包解析、完整成功路径、共用 TYPE 不被主动上传混淆、失败重发与部分失败、超时重发、Userlog 收尾、产出帧可被真实解码器解出、真实抓包字节驱动。

## 配置约定

- `sdkconfig` 已被 `.gitignore` 忽略，固定配置写进 `sdkconfig.defaults`
- Wi-Fi 凭据与 MQTT 账号走 `menuconfig`，**不入库**
- **TLS 已实装**：`mqtt_conn.c` 按 URI 方案决定是否挂根证书 bundle —— `strncasecmp(uri, "mqtts://", 8) == 0` 时设 `cfg.broker.verification.crt_bundle_attach = esp_crt_bundle_attach`。
- 两档部署共用同一份固件，切换只改 `ELDER_MQTT_URI` 一个值：`mqtt://host:1883`（局域网明文）⇄ `mqtts://host:8883`（公网 TLS）。
- **用根证书 bundle，不钉单张服务器证书**：云端证书是 Let's Encrypt `shortlived` 6 天档、每 6 天续期，钉证书必然每 6 天失效一次；bundle 只要签发 CA 在信任列表里（ISRG Root X1 在），续期无需改固件。
- 需要 `CONFIG_MBEDTLS_CERTIFICATE_BUNDLE=y`（本工程已开）与 `main/CMakeLists.txt` 的 `REQUIRES ... mbedtls`（已加）。
- **不存在「静默不校验」**：`esp_tls_mbedtls.c` 在既无 `cacert_buf`、也无 `crt_bundle_attach`、也无 `use_global_ca_store` 时直接返回 `ESP_ERR_MBEDTLS_SSL_SETUP_FAILED`（日志 `No server verification option set in esp_tls_cfg_t structure`）；`CONFIG_ESP_TLS_INSECURE` 与 `CONFIG_ESP_TLS_SKIP_SERVER_CERT_VERIFY` 本工程都是 not set。
- 默认值现为 `mqtts://47.107.100.41:8883`（云端 mosquitto 已只开 8883/TLS，9001 明文已删，见 A1 §4.3.8）。

## 分区表与 Flash 容量

`partitions.csv` 按 **4 MB** 编排：

| 分区 | 类型/子类型 | 偏移 | 大小 |
|---|---|---|---|
| nvs | data/nvs | 0x9000 | 24 KB |
| phy_init | data/phy | 0xF000 | 4 KB |
| factory | app/factory | 0x10000 | 3008 KB |
| littlefs | data/littlefs | 0x300000 | 1024 KB |

**为什么按 4 MB 而不是 8 MB**：本机目前只有 COM1（通信端口），没有 USB 串口设备，无法 `flash_id` 实测容量；文档只写「ESP32-S3 DevKitC-1 或同类，待实物确认」。按 4 MB 配置时 N4 与 N8R8 都能正常启动（N8R8 只用前 4 MB）；若按 8 MB 配置而实物是 N4，启动阶段会报 Flash 尺寸不符并反复重启。实测容量后再放大。
**容量已实测（2026-11-04，hello_world 冒烟启动日志）**：flash 芯片 **Boya，真实 16 MB**（ROM 报 `Detected size(16384k)`；当时镜像头按 2 MB 封顶，警告行为准）。4 MB 配置在 16 MB 芯片上正常启动（只用前 4 MB），**维持不变**——是否放大（`CONFIG_ESPTOOLPY_FLASHSIZE_16MB` + 扩 littlefs 分区 + `erase-flash` 重烧）待 WP11 断网缓存容量评估后再定：1 MB littlefs ≈ 500 条事件上限，毕设实验周期内足够。

littlefs 给 1 MB 的依据：500 条 × 单条最大 538 B ≈ 263 KB，余量覆盖 littlefs 元数据、块对齐与磨损均衡。

ESP-IDF v6.1 内核里既没有 littlefs 也没有 mqtt，两者都走组件管理器（`main/idf_component.yml`）：`joltwallet/littlefs >= 1.14`（分区子类型 `0x83` 与新版 blockdev API 需 1.14+）、`espressif/mqtt ^1.0.0`。

## 链路 C 行为约定

- **Wi-Fi**：事件驱动不轮询。断开后指数退避重连（2 s → 60 s 封顶），`esp_wifi_set_ps(WIFI_PS_NONE)` 关省电——跌倒上报的时延比省电重要。
- **MQTT**：Clean Session 全程 true、Keep Alive 60 s、`network.disable_auto_reconnect=true`（重连自己管，指数退避 1 s → 30 s）。LWT 挂在 `elder/{device_id}/state`，载荷 `online:false, reason:"lwt"`，`ts` 写 1970 占位串——LWT 由 Broker 代发，设备自己已无机会决定时刻，编造时间违反 §6「时间不可信就明确标记」。
- **event_id**：一次预占 100 个号段写进 NVS，重启后从该上界继续。若每条事件都写 NVS，500 条缓存就是 500 次 Flash 擦写，长期运行写坏 NVS。代价是重启后跳号（如 42 → 200），可接受：协议只要求单调递增不要求连续，后端按 event_id 幂等去重。
- **补传限速**：两条缓存事件之间至少 200 ms（5 条/秒）。不限速就是 50 条/秒的 QoS1 发布，Broker 的 inflight 窗口会被瞬间塞满，反而拖慢补传并放大重传。
- **SNTP 非阻塞**：`esp_netif_sntp_sync_wait()` 会挂起最多一个超时周期，主循环一旦被卡住，state 心跳、补传节拍和事件出队都会推迟。所以 tick 里只做「轮询系统时间是否有效」+ 定期 `esp_netif_sntp_start()` 重新发起（非阻塞），SNTP 客户端本身由 lwIP 后台任务驱动并自动重试。
- **断网不阻塞传感器**：UART 接收任务只把事件投进 FreeRTOS 队列（深度 8），Flash 与 MQTT 操作全部在主循环里做，队列满则丢弃并记 `ESP_LOGE`。

## 当前完成度

| 链路 | 内容 | 状态 |
|---|---|---|
| A | 雷达 TF 编解码、上电配置序列、UART 驱动 | 完成，109 + 90 项单测 |
| B | 内部帧编解码、0x01 雷达状态转发、0x12 确认应答、重发去重、链路健康 | 完成，161 + 80 项单测 |
| C | Wi-Fi 重连、MQTT 七主题、SNTP 校时、event_id 掉电保持、LittleFS 断网缓存与补传、mqtts/TLS 根证书 bundle | 完成并已集成进 `main.c`，编译通过（`.bin` 0x1087A0，app 分区剩余 65%） |

**尚未完成**：实物联调（本机无 USB 串口设备，烧录与抓包待硬件到位）；MQTT 字段比对需用 MQTT 客户端抓包完成 WP7 验收。

## 改动记录（谁改了什么、为什么）

> 规矩：**在这个目录里留下代码，就在这一节留一行「改了什么 + 为什么」**。没有这行，下一个人（或半年后的自己）只会看到一段不知道来历的代码，既不敢删也不敢改。
> 架构级、跨目录的决策不放这里 —— 那些写进 `issues/` 已关闭工单的 `## Answer`（本仓库不另建 ADR，见 `AGENTS.md`）。STM32 侧的落地决策在 [issues/18-stm32.md](../issues/18-stm32.md)。

### 2026-11-13　跌倒阈值临时降档 0.65→0.60（实验验证用）

| 文件 | 改了什么 | 为什么 |
|---|---|---|
| `main/radar_config.c` | `rcfg_default_target()`：threshold 0.65→**0.60**（注释注明实验临时档，WP12 分档实验后再定稿）；其余四项不动 | A3 定案 0.65 下躺姿实测未触发（疑似衣物/垫子抬高真实离地），按用户指示降 0.6（=出厂默认）验证几何；0.5 留作下一档 |
| `test/rcfg_test.c` | [1] 阈值断言 0.65→0.6；回包 fixture（132/139/184/311 行）不动——它们测解析器 | 回归锁定 |

验证：rcfg_test 90 项全绿；`idf.py build` 通过。

### 2026-11-04　雷达下发目标参数改取 A3 §4 定案（高度随测试架实挂）

| 文件 | 改了什么 | 为什么 |
|---|---|---|
| `main/radar_config.c` | `rcfg_default_target()`：高度 2.2→**1.6**（当前测试架实际挂高，A3 §4「现场按实际挂高设定」）、灵敏度 3→**10**（A3 §4.1 定案默认）、区域 1.0×4→**1.5×4**（出厂起步，WP12 覆盖标定后更新）；阈值 0.65 不变（A3 §4 本就定 0.65，与出厂 0.6 的取舍以 A3 为准） | 旧值取自 A2 §6.7「规格书 GUI 截图实测」——那是别人家模组的调法。实机核对（A6 §2.7）查明本模组出厂 = 2.4/0.6/10/1.5×4、测试架挂高 1.6 m：若照旧下发，高度 2.2 对实际 1.6 会重演「离地高度被抬高 0.6 m → 跌倒永不触发」（A6 §2.7 几何教训），区域 1.0 m 也小于实际使用区。壁挂装配后高度须随顶装高度重设 |
| `test/rcfg_test.c` | [1] 默认目标断言与 [3] 的目标值断言同步（2.2→1.6、3→10、1.0→1.5）；两处解码 fixture（[2] 的 2.2/0.65/3/1.0、[3] 的 2.4/0.6/10/1.5）**保持不动**——它们测的是解析器与「不拿读回值当目标」，不是目标值本身 | 回归锁定新定案，防止未来改回 |

验证：8 套主机单测 109+90+161+92+96+304+93+79 = **1024 项全绿**；`idf.py build` 通过。

### 2026-10-25　P2 修复：0x10/0x13 去重单键改 4 槽 (seq,cmd) 环形表

| 文件 | 改了什么 | 为什么 |
|---|---|---|
| `main/stm32_app.h` / `main/stm32_app.c` | 去重状态从 `last_key_seq/last_key_cmd/have_last_key` 单键改为 `SL_DEDUP_SLOTS=4` 的 (seq,cmd) 环形表（dedup_seq/dedup_cmd/dedup_count/dedup_next）；命中任一槽判 dup（仍回 0x12），未命中上报并记入、表满淘汰最旧。tx 单槽、queue_ack、0x12 ACK 路径一行未动 | 双端对查 2026-10-24 P2：对端 STM32 待确认队列 `LINK_PENDING_MAX=4`（0x10 多 stage 与 0x13 可并发 pending），旧单键在「seq5 丢 ACK 重发期间 STM32 又发出 seq6/seq7，seq5 重发晚到」时被覆盖 → 误判新事件 → 云端重复上报且分配新 event_id（后端幂等救不了）、alarm_level 回退旧 stage。表深取 4 与对端 pending 窗口一致：窗口内任何一条的重发都能命中；比 4 更老的 SEQ 重发意味着对端重发已超限换路，由重发上限 3 次兜底 |
| `test/sa_test.c` | 新增 `[12] test_dedup_ring` 12 项断言：seq5 重发在 seq6(0x10)/seq7(0x13) 已处理后到达仍判 dup 且仍回确认；表满 4 条后最旧 key 淘汰、被淘汰 SEQ 重发按新事件处理、最新 SEQ 仍命中 | 回归锁定交错重发场景，防止未来重构退回单键 |

验证：8 套主机单测 109+90+161+**92**+96+304+93+79 = **1024 项全绿**（原 1012 基线 + 新增 12 项）；`idf.py build` **0 error 0 warning**。

### 2026-10-24　全模块注释补全（零逻辑改动）

| 文件 | 改了什么 | 为什么 |
|---|---|---|
| `main/` 12 个文件（ld6002c_tf.h、radar_config.h、radar_uart.c、stm32_link.h/.c、stm32_app.h/.c、stm32_uart.h/.c、app_json.c、wifi_mgr.c、uplink.c） | **只加/改注释，一行可执行逻辑未动**：文件头补「线程/任务上下文 + 对应 docs 文档」；关键位置补行内「为什么」——TX2 下拉防浮空、radar_rx 栈/优先级取值依据、stm32_rx 回吐帧与正常帧同权进回调（重发的 0x10 同样要回 0x12）、SL_ST_DATA 下标保护是防御式、queue_ack 无条件覆盖 vs send_radar_status check-then-write 的单槽竞态后果、去重单键 (seq,cmd) 与对端 pending 深度 4 的已知误判窗口（双端对查 P2）、uplink 补传限速由 main.c 200 ms 节拍控制、wifi/mqtt 的 tick 回绕安全比较等 | 双端对查后固件已定型，趁联调前把「为什么」固化进代码：半年后改固件的人不该靠重新踩坑才能发现 tx 单槽、0x12 的 200 ms 时限、重发去重这些反直觉约束。其余文件（main.c、mqtt_conn.c、sntp_time.c、cache_*、event_id、evid_nvs、app_time 等）逐个核查后确认注释已完整（README 设计决定均已落在对应代码位置并注明出处），未做改动 |

验证：8 套主机单测重跑 109+90+161+80+96+304+93+79 = **1012 项全绿**（与改动前一致）；`idf.py build` **0 error 0 warning**。

### 2026-10-24　修 `.gitignore` 的行尾注释（五条规则其实一条都没生效）

| 文件 | 改了什么 | 为什么 |
|---|---|---|
| `elder-fall-node/.gitignore` | 5 行「规则 + 行尾 `#` 说明」拆成「上一行注释 + 下一行规则」：`*.exe`、`flasher_args.json`、`*.workspace`、`*.suo`、`*.sln.docstates` | **git 的忽略语法不支持行尾注释**：`*.exe # For any host-side utilities…` 会被当成「文件名里含 `#` 的完整模式」，结果 `*.exe`、`flasher_args.json` 等**一条都没匹配上**。`git check-ignore -v` 对照实测：拆开前 `touch a.exe` 后 `check-ignore` 退出码 1（不忽略），拆开后 `a.exe / b.bin / c.elf / d.map / flasher_args.json / e.workspace` 全部命中。后果是 8 个 `*_test.exe` 与 `sdkconfig` 之外的构建产物会混进版本库 |

同批清理：删掉误落在 `ESP32-code/` 根目录的 `.build_log.txt`（301 KB，`idf.py build` 的 `Tee-Object` 输出，`.gitignore` 的 `*.log` 并未匹配 `.txt`）；8 个 `*_test.exe` 留在盘上，需要时按上面 `gcc` 命令几秒重建。

### 2026-10-24　MQTT 补上 TLS（`mqtts://` + 根证书 bundle）

| 文件 | 改了什么 | 为什么 |
|---|---|---|
| `main/mqtt_conn.c` | URI 以 `mqtts://` 开头时设 `cfg.broker.verification.crt_bundle_attach = esp_crt_bundle_attach`；兜底宏默认值 `mqtt://192.168.1.100:9001` → `mqtts://47.107.100.41:8883`；加 `#include <strings.h>`、`#include "esp_crt_bundle.h"` | 云端 mosquitto 早就只开 8883/TLS、9001 明文已删（A1 §4.3.8），而本文件只有一句「第二阶段在这里补证书」的注释、代码一行没写 —— 照原样烧板必然连不上。**注释里承诺的将来补，等于没做** |
| `main/CMakeLists.txt` | `REQUIRES` 追加 `mbedtls` | `esp_crt_bundle.h` 由 `mbedtls` 组件导出；不写就在链接期报 `undefined reference to esp_crt_bundle_attach` |
| `main/Kconfig.projbuild` | `ELDER_MQTT_URI` 默认值改 `mqtts://47.107.100.41:8883`，help 重写 | 默认值必须指向当前真实可用的部署；两档部署（局域网 `mqtt://host:1883` / 公网 `mqtts://host:8883`）共用同一份固件，切换只改这一个值 |
| `sdkconfig` | `CONFIG_ELDER_MQTT_URI` 同步改 | 该文件被 `.gitignore` 忽略，但本机要能直接 `idf.py build` 就得以它为准 |

**为什么用根证书 bundle 而不是钉一张服务器证书**：云端证书是 Let's Encrypt `shortlived` 6 天档、每 6 天续期（A1 §4.3.6），钉证书必然每 6 天失效一次；bundle 只要求签发 CA 在信任列表里（ISRG Root X1 在），续期无需改固件。前提是 `CONFIG_MBEDTLS_CERTIFICATE_BUNDLE=y`，本工程已开。

**不会静默不校验**：`esp_tls_mbedtls.c` 在既无 `cacert_buf`、无 `crt_bundle_attach`、无 `use_global_ca_store`、无 psk 四个分支全落空时，会打 `No server verification option set in esp_tls_cfg_t structure` 并返回 `ESP_ERR_MBEDTLS_SSL_SETUP_FAILED`（失败而不是降级）。`CONFIG_ESP_TLS_INSECURE` 与 `CONFIG_ESP_TLS_SKIP_SERVER_CERT_VERIFY` 本工程都是 not set。

验证：`idf.py build` 0 error 0 warning，`.bin` 0xF7280 → **0x1087A0**（app 分区剩 65%）；`xtensa-esp32s3-elf-nm build/elder-fall-node.elf | Select-String crt_bundle` 命中 `esp_crt_bundle_attach`、`x509_crt_bundle`、`s_crt_bundle`，证明 bundle 真链进去了而不是被 `-O2` 删掉。

### 2026-10-24　链路 B 增加 0x01 雷达状态转发

| 文件 | 改了什么 | 为什么 |
|---|---|---|
| `main/main.c` | 新增 `rt_t.radar_is_fall`、`volatile bool s_radar_dirty`、`RADAR_FWD_PERIOD_MS = 1000u`、`forward_radar_status()`；`on_radar_frame()` 在 TF `0x0E02` 锁存 `radar_is_fall` 并置 dirty，`0x0F09` 报无人时一并清零；主循环在 `link_ok` 上升沿 `force` 补发、之后每拍非强制转发 | 雷达数据此前只进 MQTT，**从没交给 STM32**。STM32 的确认窗口第二判据与久滞判定都要 `present / is_fall / height_m`，缺了只能退化成 TX2 单判据。转发必须在主循环，因为 `tx` 是单槽且与 `0x12` 确认共用（详见上一节） |
| `main/stm32_app.c` | 新增 `sl_app_send_radar_status(app, present, is_fall, height_m, source)`：槽被占返回 `false` 不覆盖；负载 `present / is_fall / f32 height_m(小端) / source` | 0x01 的编码要落在链路 B 自己的模块里，不能被 `main.c` 直接拼字节；不覆盖是为了不挤掉接收任务刚排的 `0x12` 确认（STM32 只等 200 ms） |
| `main/stm32_app.h` | 上述函数的声明与 doxygen（`@return false` = 待发槽被占，不是参数错） | 返回值语义反直觉，必须写在声明处，否则调用方会当成「参数非法」去改参数 |
| `main/mqtt_conn.c` | **只加注释、零逻辑改动**：`MQTT_EVENT_SUBSCRIBED` 分支注明 `granted` 只是 SUBACK 回执，Mosquitto 对越权订阅同样回 `granted qos1` 却不投递 | 防止后来者把「订阅成功」当鉴权通过的证据去写验收判据。实测记录在 [通信协议_内部帧与MQTT主题表 §4.3.3](../docs/通信协议_内部帧与MQTT主题表.md) |

同批次补的验证：`test/sa_test.c` 新增 `[11] 0x01 雷达状态转发`（16 项，含 f32 小端位模式、LEN 大端、自产帧解码回环、槽占不覆盖），`sa_test` 合计 80 项全绿；`idf.py build` 通过，`.bin` `0xF7280`（当时值；现为 `0x1087A0`，见下一条改动记录）。

### 2026-10-24　修掉 `app_json.c` 多一个花括号（所有事件被后端静默拒收）

| 文件 | 改了什么 | 为什么 |
|---|---|---|
| `main/app_json.c` | `write_payload()` 末尾 `"}}"` → `"}"` | 每条事件 payload 多一个右花括号，信封拼出 `..."payload":{...}}}`，后端 `JSON.parse` 整条拒收。**所有跌倒/久滞/呼救/活动/环境事件都会被静默丢弃**，而 state 主题（自带闭合）正常，看起来像「设备一切正常」。闭合括号本属调用方 `app_json_event`/`app_json_event_raw`，因为同一函数也被用来把 payload 文本写进 cache 记录，那里没有信封 |
| `test/aj_test.c` | 新增 `json_braces_ok()`（逐字符扫描、跳过字符串与 `\"` 转义、深度不得为负、末尾必须归零），插进 fall/stay/state/LWT 四个用例 | 原测试只做 `has()` 子串断言与「首 `{` 末 `}`」，**多一个 `}` 仍然全过**。子串断言测不出结构错误，必须补结构检查。aj_test 92 → 96 项 |

同一批：新增 `sa_test` 的 `[11] 0x01 雷达状态转发`（16 项，原 64 → 80 项）。

发现路径：`STM32-code/test/test_e2e_stack.c` 把整链编进同一个可执行文件后，把 payload 交给真 broker + 真后端（`backend/tools/e2e-firmware-live.mjs`），
后端 `JSON.parse` 拒收才暴露 —— 主机单测永远看不到这一步。

## 相关资料

- [技术文档索引](../docs/README.md)
- [雷达 TF 帧协议](../docs/通信协议_LD6002C_TF帧.md)
- [内部帧与 MQTT 主题表](../docs/通信协议_内部帧与MQTT主题表.md)
- [毕业设计实施计划](../项目文档/参考资料/毕业设计实施计划.md)