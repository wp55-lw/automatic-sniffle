#ifndef __OLED_H
#define __OLED_H

#include <stdint.h>

void OLED_Init(void);
void OLED_Clear(void);
/* 坐标从 1 开始，共 4 行 16 列。批量绘制需要成对调用 BeginUpdate 和 EndUpdate。 */
void OLED_Update(void);
void OLED_BeginUpdate(void);
void OLED_EndUpdate(void);
void OLED_ShowChar(uint8_t Line, uint8_t Column, char Char);
void OLED_ShowString(uint8_t Line, uint8_t Column, const char *String);
void OLED_ShowNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length);
void OLED_ShowHexNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length);

#endif
