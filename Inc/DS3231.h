#ifndef DS3231_H
#define DS3231_H
#include "main.h"

/* 只在 OLED_Init 开启微秒计时后调用。返回 1 表示同步成功。 */
int DS3231_SyncToRtc(RTC_HandleTypeDef *rtc);
int DS3231_Save(const RTC_TimeTypeDef *timeToSave);
#endif