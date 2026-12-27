#ifndef VOICE_H
#define VOICE_H

#include "main.h"

/* 语音模块通过 USART3 发送识别结果。返回 1 表示收到一个有效的 1~9。 */
void VoiceInit(void);
void Voice_RxCpltCallback(UART_HandleTypeDef *port);
void Voice_ErrorCallback(UART_HandleTypeDef *port);
int Voice_GetId(uint8_t *id);

#endif
