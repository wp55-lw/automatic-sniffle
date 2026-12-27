#ifndef LAMP_STORE_H
#define LAMP_STORE_H
#include <stdint.h>

/* 这三个字段对应 Flash 记录的第 8、9、10 字节（从 0 开始）。
 * 不直接写整个结构体，避免编译器对齐方式改变存储格式。 */
enum LampMode { LAMP_OFF = 0, YELLOW = 1, WHITE = 2, BOTH = 3 };
typedef struct {
  uint8_t color;      // 0 关灯，1 黄，2 白，3 混合
  uint8_t percent;    // 0~100，关灯后仍保留
  uint8_t lastColor;  // ON 恢复的灯色，不能为 0
} LampSettings;

typedef enum { STORE_ERROR, STORE_READY, STORE_PENDING } StoreStatus;
StoreStatus StoreInit(LampSettings *lamp);
StoreStatus StoreUpdate(const LampSettings *lamp);
#endif