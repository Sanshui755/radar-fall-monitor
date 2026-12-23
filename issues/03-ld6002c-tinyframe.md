<!-- DSH-IDEMPOTENCY-KEY: deck-plan-wayfinder-fall-monitor-v1-child-tf-proto -->
<!-- parentKey: 00 -->
# 整理 LD6002C TinyFrame 协议要点与时延机制

## 进度

<!-- 做到哪一步了，在这里一行一行记 -->

Status: resolved
Type: task
Blocked by:
Labels: wayfinder:research

## Comments


### local — 2026-10-13T10:56:28.985Z
## Answer

**结论**：LD6002C 走 TinyFrame 协议，不是「定长帧头 + CRC16」。ESP32 侧必须改用 7 状态字节流状态机（SOF→ID→LEN→TYPE→HEAD_CKSUM→DATA×LEN→DATA_CKSUM）：头部 7 字节大端、DATA 小端、校验为异或取反；LEN=0 时无 DATA/DATA_CKSUM，整帧 8 字节；文档称总长 ≤1024 但未说明口径，缓冲按 1033 B 留。

**判定时延**：N = 30 × 灵敏度 帧，帧率 20 fps → T = 1.5 × 灵敏度 秒；默认灵敏度 10 → 15 s（规格书另给实测口径 15~20 s），可调 3~30 → 4.5~45 s。收到 0x0E02=1 时事件已发生十几秒，本地二次判定只会加时延。

**核心 TYPE**：只需监听两个主动上传帧——0x0E02（1 字节 is_fall）与 0x0E0E（4 字节 float32 高度）；可选 0x0F09（有人/无人）与 0x0A08（点云，需先开 Userlog）。其余 TYPE 为请求/应答或纯下发，且设置请求与应答共用同一 TYPE，解析器要靠「刚发过哪条请求」区分。

**新增核实（原资料没有）**：规格书 GUI 内嵌真实抓包帧证明 0x0E0E 是 float32 小端（0.413 m / 1.938 m），否定协议 17/22 表格写的「1byte Uint32」；协议 20/22 的五点云字段表（cluster_index,x,y,z,speed）才是可用解析表；协议文档存在 3 处自相矛盾与多处报文常量名复制粘贴错误；文档默认值（2.4/0.6/10/1.5）与 GUI 实测值（2.2/0.65/3/1.0）不同 → 必须用 0x0E06 读回，不可硬编码。TX2=Pin4=GPIO20，跌倒高电平、非跌倒低电平，可作串口丢帧时的硬线兜底。

**产出**：[通信协议_LD6002C_TF帧.md](docs/通信协议_LD6002C_TF帧.md)（527 行 / 38 KB），含 13 个 TYPE 码表、25 条示例帧校验复算表（可直接做解析器单元测试向量）、附录 A 最小接线与上电配置序列、附录 B 待实机确认清单；12 条「未核实」已单列。

**独立复核**：父会话用异或取反算法重算了文档引用的 4 条真实帧，头校验与数据校验全部通过，float32 小端解出 0.4136 m / 1.9380 m，与文档一致。

**中间产物**：.scratch/pdftext/{protocol,spec}.txt 与 .scratch/pdfimg/（PDF 内嵌位图逐页导出）。

**下游**：本结论分别由 04（STM32↔ESP32 内部帧与 MQTT 主题表）、05（判定与时效口径）、07（文档体系与唯一真源）三张票直接消费；无需新增票。


## Answer

