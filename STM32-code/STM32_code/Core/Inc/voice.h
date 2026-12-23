/**
  * voice.h —— SU-03T 离线语音模块（USART3，115200-8-N-1）
  *
  * SU-03T 的实际串口命令字在全仓资料里仍属待补（见 app_config.h 的说明）。
  * 本模块把协议封装成两个方向，接上模块后只需要改 app_config.h 的三个占位码，
  * 不必动调用方：
  *   接收：识别到词条 -> 产生 VOICE_EV_HELP / CANCEL / ANSWER 事件；
  *   发送：向模块发播报指令（把它当串口透传的语音播放器）。
  * 解析宽容：既接受裸 1 字节命令，也接受 0xA0 帧头 + 1 字节命令，
  * 这样换模块固件版本时不用改代码。
  */
#ifndef VOICE_H
#define VOICE_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    VOICE_EV_NONE = 0,
    VOICE_EV_HELP,   /**< 老人喊救命/帮我 */
    VOICE_EV_CANCEL, /**< 老人说取消/我没事 */
    VOICE_EV_ANSWER, /**< 回答我在/我没事 */
} voice_event_t;

void voice_init(void);

/** USART3 收到 1 字节时由中断回调调用。*/
void voice_on_rx_byte(uint8_t b);

/** 主循环里调用：解析接收缓冲。*/
void voice_poll(void);

/** 取一个事件（无事件返回 VOICE_EV_NONE）。多次调用可依次取完。*/
voice_event_t voice_take_event(void);

/** 让模块播报一句话。phrase_id 由 SU-03T 词条表定义。*/
bool voice_say(uint8_t phrase_id);

/** HAL_UART_TxCpltCallback 的 USART3 分支转发：释放发送器并推进下一段。
  * 少这一步 uart_tx 的 busy 永不归零，只有第一句话能播出去。*/
void voice_on_tx_complete(void);

/** 解析错误计数（帧头不对/未知命令字）。*/
uint32_t voice_errors(void);

#endif /* VOICE_H */
