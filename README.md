# 基于毫米波雷达的非接触式跌倒监测系统（STM32 + ESP32 双 MCU）

> 本科毕业设计 · 独立开发 · 2026.10 – 至今

面向独居老人卫浴场景的非接触式跌倒 / 久滞监测系统。60GHz 毫米波雷达采集人体姿态数据，STM32 与 ESP32 双 MCU 协同：STM32 负责本地判定与声光报警，ESP32 负责联网与 MQTT 上云，家属可通过 App / 网页查看事件。

## 系统架构

```
┌──────────────┐   UART/TinyFrame   ┌──────────────┐        MQTT/TLS        ┌──────────────┐
│  60GHz 雷达  │ ─────────────────► │  STM32F103   │ ─────────────────────► │  ESP32-S3    │
│  (LD6002C)   │   姿态/高度/速度    │  判定内核     │       内部帧 + CRC16    │  上行网关    │
└──────────────┘                    └──────┬───────┘                        └──────┬───────┘
                                           │ 本地声光分级报警                        │ MQTT QoS1
                                           ▼                                      ▼
                                     蜂鸣器 / LED                         家属端 App / 网页
```

## 我做了什么

### STM32F103 端（判定内核）
- 跌倒**六态判定状态机** + 久滞**四级判定**，PIR 与雷达高度双重确认降误报
- 声光分级报警、按键与语音取消窗口
- 定义 STM32↔ESP32 内部帧格式，实现 **CRC16 编解码**
- 14 个功能模块分层解耦，主机侧可测

### ESP32-S3 端（上行网关）
- 基于 **ESP-IDF + FreeRTOS** 解析雷达 **TinyFrame** 协议（16 个通信模块）
- **7 条 MQTT 主题**上行（QoS1 + LWT 遗嘱 + KeepAlive）
- SNTP 校时；断网 **LittleFS 缓存**、event_id 掉电保持与按序补传
- TLS 连接 Broker（证书链校验）

### 验证
- 双端主机单元测试累计 **1000+ 项全部通过**
- 分层报警时效指标：本地 ≤300ms、局域网远程 ≤2s
- 「8 人 × 5 次」受控跌倒检测实验方案（Clopper-Pearson 单侧 95% 置信）

## 目录结构

```
STM32-code/          STM32 判定内核（STM32CubeIDE 工程）+ 主机侧单元测试
ESP32-code/          ESP32-S3 上行网关（ESP-IDF 工程）
docs/                协议与口径文档（唯一真源）
硬件规格书/          器件清单、供电方案、引脚分配
issues/              开发工单与决策记录（已关闭工单的 Answer 即架构决策）
实验数据/            实验记录
```

## 技术栈

`C` · `STM32F103 (HAL)` · `ESP32-S3 (ESP-IDF)` · `FreeRTOS` · `MQTT/EMQX` · `TLS` · `LittleFS` · `CRC16` · `TinyFrame`

## 编译

**STM32 端**：STM32CubeIDE 导入 `STM32-code/STM32_code/`，编译烧录（目标 STM32F103C8T6）。

**ESP32 端**：
```bash
cd ESP32-code/elder-fall-node
idf.py set-target esp32s3
idf.py build flash monitor
```
部署前把 `main/mqtt_conn.c` 里的 Broker 地址改为自己的（当前为示例占位）。

## 文档

技术事实的权威清单见 [docs/README.md](docs/README.md)。
