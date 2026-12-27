
/*
 * 智能台灯学习导读：先读文件末尾的 LampInit 和 LampTask，再按函数名回查每个步骤。
 * PA0 电位器，PA1 调时键，PA4 灯光键，PA2 黄灯，PA3 白灯。
 * PA7 接 DHT11，PB8/PB9 接 OLED，PA9 发到蓝牙 RX，PA10 接蓝牙 TX。
 * 首次启动默认关灯、亮度 100%，以后从 W25Q32/Q64 恢复上次保存的灯光状态。
 */
#include "main.h"
#include "Lamp.h"
#include "OLED.h"
#include <stdio.h>
#include <string.h>

/* 句柄仅在 main.c 定义一次，这里通过 extern 使用同一套硬件。 */
extern ADC_HandleTypeDef hadc1;
extern RTC_HandleTypeDef hrtc;
extern SPI_HandleTypeDef hspi2;
extern TIM_HandleTypeDef htim2;
extern UART_HandleTypeDef huart1;

enum {
  DEBOUNCE_MS = 25, LONG_PRESS_MS = 2000, SAMPLE_MS = 20,
  DHT_PERIOD_MS = 2100, COMMAND_GAP_MS = 60, SAVE_DELAY_MS = 2000
};

enum ClockMode { RUN_CLOCK, SET_HOUR, SET_MINUTE };
enum LampMode { LAMP_OFF, YELLOW, WHITE, BOTH };
static enum ClockMode mode = RUN_CLOCK;
static RTC_TimeTypeDef clockTime;
static unsigned light = LAMP_OFF;
static unsigned saved = YELLOW;  // 关灯时记住前一种灯色，ON 可直接恢复
static uint8_t brightness = 100;
static int dim;                     // 调光期间电位器只控制亮度
static int dirty = 1;               // 画面发生变化才刷新 OLED
static uint8_t temp, humidity;
static int sensor;                  // 0 等待首次采样，1 有效，-1 读取失败
static int anchor = -1, filtered, direction, streak;

/* 1. 两个按键分别记录电平。上拉输入按下为低，稳定 25 ms 后只触发一次。 */
typedef struct {
  GPIO_PinState last, stable;
  uint32_t changed;
} Button;

static int KeyPressed(Button *key, uint16_t mask, uint32_t now)
{
  GPIO_PinState pin = HAL_GPIO_ReadPin(GPIOA, mask);
  if (pin != key->last) {
    key->last = pin;
    key->changed = now;
  }
  if (pin == key->stable || now - key->changed < DEBOUNCE_MS) return 0;
  key->stable = pin;
  return pin == GPIO_PIN_RESET;
}

/* PA0 每次取 8 个采样的平均值。失败返回 -1，避免把故障当成旋钮归零。 */
static int ReadPot(void)
{
  uint32_t i, sum = 0;
  for (i = 0; i < 8; ++i) {
    if (HAL_ADC_Start(&hadc1) != HAL_OK ||
        HAL_ADC_PollForConversion(&hadc1, 5) != HAL_OK) {
      HAL_ADC_Stop(&hadc1);
      return -1;
    }
    sum += HAL_ADC_GetValue(&hadc1);
    HAL_ADC_Stop(&hadc1);
  }
  return (int)(sum / 8U);
}

/* 2. OLED_Init 已开启 DWT 计数器。等待电平最多 120 微秒，拔掉传感器也能继续运行。 */
static int DhtWait(uint32_t level, uint32_t cyclesPerUs)
{
  uint32_t start = DWT->CYCCNT;
  while ((GPIOA->IDR & GPIO_PIN_7) != level) {
    if (DWT->CYCCNT - start >= 120U * cyclesPerUs) return 0;
  }
  return 1;
}

static int DhtRead(void)
{
  GPIO_InitTypeDef pin = {0};
  uint8_t data[5] = {0};
  uint32_t i, start, us = SystemCoreClock / 1000000U;
  pin.Pin = GPIO_PIN_7;
  pin.Mode = GPIO_MODE_OUTPUT_OD;
  pin.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &pin);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_7, GPIO_PIN_RESET);
  /* 主机拉低至少 18 ms，再释放总线，由传感器发送 40 位数据。 */
  HAL_Delay(19);
  pin.Mode = GPIO_MODE_INPUT;
  pin.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &pin);
  if (!DhtWait(GPIO_PIN_7, us) || !DhtWait(0, us) ||
      !DhtWait(GPIO_PIN_7, us) || !DhtWait(0, us)) return 0;
  /* 高电平持续约 26 或 70 微秒，以 48 微秒区分 0 和 1。末字节用于校验。 */
  for (i = 0; i < 40; ++i) {
    if (!DhtWait(GPIO_PIN_7, us)) return 0;
    start = DWT->CYCCNT;
    if (!DhtWait(0, us)) return 0;
    data[i/8] = (uint8_t)((data[i/8] << 1) | ((DWT->CYCCNT - start) > 48U * us));
  }
  if ((uint8_t)(data[0]+data[1]+data[2]+data[3]) != data[4] ||
      data[0] > 100 || data[2] > 60 || (!data[0] && !data[2])) return 0;
  humidity = data[0];
  temp = data[2];
  return 1;
}

/* 3. CubeMX 已配置 TIM2。72 MHz / (71+1) / (999+1) = 1 kHz。 */
static void LightInit(void)
{
  if (HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3) != HAL_OK ||
      HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_4) != HAL_OK) Error_Handler();
}

static void ApplyLight(void)
{
  /* 模式 0/1/2/3 的低两位分别控制黄灯、白灯。100% 时比较值等于周期计数。 */
  uint32_t pulse = (__HAL_TIM_GET_AUTORELOAD(&htim2) + 1U) * brightness / 100U;
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, (light & YELLOW) ? pulse : 0U);
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, (light & WHITE) ? pulse : 0U);
}

/* 4. USART1 固定 38400。中断只入队，主循环取出并解析，避免在中断中刷屏。
 * 环形队列长度为 128，索引与 127 做按位与即可从末尾回到 0。 */
static uint8_t rxByte;
static volatile uint8_t rxQueue[128], head, tail, rxFault;
static volatile uint32_t lastByte;

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *port)
{
  if (port != &huart1) return;
  uint8_t next = (head + 1U) & 127U;
  lastByte = HAL_GetTick();
  if (next == tail) rxFault = 1;
  else {
    rxQueue[head] = rxByte;
    head = next;
  }
  HAL_UART_Receive_IT(port, &rxByte, 1);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *port)
{
  if (port != &huart1) return;
  rxFault = 1;
  lastByte = HAL_GetTick();
  HAL_UART_Receive_IT(port, &rxByte, 1);
}

/* 回车、换行或连续 60 ms 没有新字节表示指令结束。出错时丢弃残缺指令。 */
static int ReadCommand(char *cmd)
{
  static unsigned len;
  static int discard;
  if (rxFault) {
    rxFault = 0;
    tail = head;
    discard = 1;
    len = 0;
  }
  while (tail != head) {
    uint8_t ch = rxQueue[tail];
    tail = (tail + 1U) & 127U;
    if (ch == 13 || ch == 10) {
      if (discard) { discard = 0; len = 0; continue; }
      if (len) goto complete;
      continue;
    }
    if (ch < 33 || ch > 126 || len >= 7) discard = 1;
    if (!discard) cmd[len++] = (ch >= 'a' && ch <= 'z') ? ch - 32 : ch;
  }
  uint32_t stamp = lastByte;
  if (HAL_GetTick() - stamp < COMMAND_GAP_MS || tail != head) return 0;
  if (discard) { discard = 0; len = 0; }
  if (!len) return 0;
complete:
  cmd[len] = 0;
  len = 0;
  return 1;
}

/* 仅解析指令。返回 -1 表示格式错误，0 表示查询，1 表示已执行控制。 */
static int Remote(const char *cmd)
{
  if (!strcmp(cmd, "S")) return 0;
  if (!strcmp(cmd, "OFF")) light = LAMP_OFF;
  else if (!strcmp(cmd, "ON") || !strcmp(cmd, "Y") ||
           !strcmp(cmd, "W") || !strcmp(cmd, "M")) {
    if (cmd[0] == 'Y') light = YELLOW;
    else if (cmd[0] == 'W') light = WHITE;
    else if (cmd[0] == 'M') light = BOTH;
    else if (!light) light = saved;
    if (!brightness) brightness = 100;
  }
  else if (!strcmp(cmd,"+")) brightness = brightness >= 90 ? 100 : brightness + 10;
  else if (!strcmp(cmd,"-")) brightness = brightness <= 10 ? 0 : brightness - 10;
  else if (cmd[0] == 'B' && cmd[1]) {
    unsigned v = 0;
    for (unsigned i = 1; cmd[i]; ++i) {
      if (i > 3 || cmd[i] < '0' || cmd[i] > '9') return -1;
      v = v * 10 + cmd[i] - '0';
    }
    if (v > 100) return -1;
    brightness = (uint8_t)v;
  } else return -1;
  return 1;
}

/* 5. PA4 短按在松手时切灯，长按满两秒进入调光，松手不会再切灯。 */
static void UpdateButtons(uint32_t now)
{
  static Button clockKey = {GPIO_PIN_SET, GPIO_PIN_SET, 0};
  static Button lightKey = {GPIO_PIN_SET, GPIO_PIN_SET, 0};
  static uint32_t downAt;
  static int held, longPress;
  if (KeyPressed(&lightKey, GPIO_PIN_4, now)) {
    downAt = now;
    held = 1;
    longPress = 0;
  }
  if (held && !longPress && lightKey.stable == GPIO_PIN_RESET &&
      now - downAt >= LONG_PRESS_MS) {
    longPress = 1;
    if (mode == RUN_CLOCK && !dim) {
      dim = 1;
      if (!light) light = YELLOW;
      anchor = -1;
      direction = streak = 0;
      dirty = 1;
    }
  }
  if (held && lightKey.stable == GPIO_PIN_SET) {
    held = 0;
    if (!longPress) {
      if (dim) dim = 0;
      else light = (light + 1U) & 3U;
      dirty = 1;
    }
  }
  /* PA1 依次进入小时、分钟，第三次按下把秒清零并写回 RTC。 */
  if (KeyPressed(&clockKey, GPIO_PIN_1, now)) {
    dim = 0;

    if (mode == SET_MINUTE) {
      clockTime.Seconds = 0;
      if (HAL_RTC_SetTime(&hrtc, &clockTime, RTC_FORMAT_BIN) != HAL_OK) Error_Handler();
      mode = RUN_CLOCK;
    } else {
      ++mode;
      anchor = -1;
      direction = streak = 0;
    }
    dirty = 1;
  }
}

/* 6. 切换模式后先记住旋钮位置，防止瞬间覆盖原来的时间或亮度。 */
static void UpdatePot(void)
{
  int adc = ReadPot();
  if (adc < 0 || HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_1) == GPIO_PIN_RESET) {
    direction = streak = 0;
    anchor = -1;
    return;
  }
  if (anchor < 0) {
    anchor = filtered = adc;
    return;
  }

  /* 新采样权重 1/4。偏移超过 36 且连续三次方向一致，才认定旋钮移动。 */
  filtered = (3 * filtered + adc + 2) / 4;
  int delta = filtered - anchor;
  int sign = delta > 36 ? 1 : (delta < -36 ? -1 : 0);
  if (sign != direction) {
    direction = sign;
    streak = 0;
  }
  if (!direction || ++streak < 3) return;
  streak = 0;

  /* 12 位 ADC 共 4096 档，分别映射到 0~100、0~23 或 0~59。 */
  int steps = dim ? 101 : (mode == SET_HOUR ? 24 : 60);
  uint8_t *field = dim ? &brightness :
                   (mode == SET_HOUR ? &clockTime.Hours : &clockTime.Minutes);
  uint8_t value = (uint8_t)(filtered * steps / 4096);
  if (value != *field) {
    *field = value;
    anchor = filtered;
    dirty = 1;
  }
}

/* 调时时保留正在编辑的副本，避免 RTC 读取覆盖用户输入。 */
static void UpdateClockAndPot(uint32_t now)
{
  static uint32_t sampled;
  if (!dirty && now - sampled < SAMPLE_MS) return;
  sampled = now;
  if (mode == RUN_CLOCK) {
    RTC_TimeTypeDef current;
    if (HAL_RTC_GetTime(&hrtc, &current, RTC_FORMAT_BIN) != HAL_OK) Error_Handler();
    if (current.Seconds != clockTime.Seconds) dirty = 1;
    clockTime = current;
  }
  if (mode != RUN_CLOCK || dim) UpdatePot();
}

static void UpdateClimate(uint32_t now)
{
  static uint32_t lastRead;
  if (mode == RUN_CLOCK && now - lastRead >= DHT_PERIOD_MS) {
    lastRead = now;
    sensor = DhtRead() ? 1 : -1;
    dirty = 1;
  }
}

/* 7. 断电记忆：W25Q32/Q64 末尾两个 4 KB 扇区。每条记录 16 字节，不跨页。
 * 新记录校验成功后才替代旧记录。只擦除已识别、且不含最新记录的扇区。 */
static uint32_t storeBase;
#define SLOT_SIZE 16U
#define SECTOR_SLOTS 256U

static uint32_t sequence, changeTime;
static unsigned activeBank, used[2];
static uint32_t pendingState, storedState;
static int storageOK, waitingSave;
/* 第一行显示失败阶段和 3 字节 JEDEC ID。读取异常时禁止擦写。 */
static uint8_t flashID[3];
static const char *flashStage = "START";

/* 一次 SPI 事务只拉低一次 CS，命令、地址和返回数据共享这次片选。 */
static int FlashTransfer(uint8_t *tx, uint16_t n, uint8_t *rx, uint16_t count)
{
  HAL_GPIO_WritePin(FLASH_CS_GPIO_Port, FLASH_CS_Pin, GPIO_PIN_RESET);
  int ok = HAL_SPI_Transmit(&hspi2, tx, n, 20) == HAL_OK;
  if (ok && count) ok = HAL_SPI_Receive(&hspi2, rx, count, 20) == HAL_OK;
  HAL_GPIO_WritePin(FLASH_CS_GPIO_Port, FLASH_CS_Pin, GPIO_PIN_SET);
  return ok;
}

/* 状态寄存器 bit0 为忙标志，bit1 为写使能。超时后停止访问，其他功能继续。 */
static int FlashReady(uint32_t timeout)
{
  uint8_t op = 0x05, status;
  uint32_t start = HAL_GetTick();
  do {
    if (!FlashTransfer(&op, 1, &status, 1)) return 0;
    if (!(status & 1U)) return 1;
  } while (HAL_GetTick() - start < timeout);
  return 0;
}

/* 先发送 0x06 解锁本次写入。data 为空表示擦一个扇区，否则写一条记录。 */
static int FlashWrite(uint32_t address, const uint8_t *data)
{
  uint8_t enable = 0x06, op = 0x05, status;
  uint8_t cmd[4 + SLOT_SIZE] = {data ? 0x02 : 0x20, address >> 16, address >> 8, address};
  if (!FlashTransfer(&enable, 1, NULL, 0) ||
      !FlashTransfer(&op, 1, &status, 1) || !(status & 2U)) return 0;
  if (data) memcpy(cmd + 4, data, SLOT_SIZE);
  return FlashTransfer(cmd, data ? sizeof cmd : 4, NULL, 0) && FlashReady(data ? 20 : 800);
}

static int FlashRead(uint32_t address, uint8_t *buf, uint16_t size)
{
  uint8_t cmd[] = {0x03, address >> 16, address >> 8, address};
  return FlashTransfer(cmd, sizeof cmd, buf, size);
}

static uint32_t LampState(void)
{
  return light | ((uint32_t)brightness << 8) | (saved << 16);
}

/* 前 12 字节依次是格式标记、递增序号、灯色和亮度等，最后 4 字节存校验值。 */
static uint32_t RecordCheck(const uint8_t *buf)
{
  uint32_t check = 2166136261U;
  for (unsigned i = 0; i < 12; ++i) check = (check ^ buf[i]) * 16777619U;
  return check;
}

static int Blank(const uint8_t *buf, unsigned size)
{
  while (size--) if (*buf++ != 0xFF) return 0;
  return 1;
}

/* 先核对两次芯片 ID，再扫描两个扇区。序号最大且校验通过的记录才生效。 */
static int StorageInit(void)
{
  uint8_t op = 0x9F, page[256], second[3];
  int safe = 1;
  HAL_Delay(10);
  flashStage = "SPI";
  if (!FlashTransfer(&op, 1, flashID, 3)) return 0;
  if (!FlashReady(800)) {
    flashStage = "BUSY";
    return 0;
  }
  flashStage = "SPI";
  if (!FlashTransfer(&op, 1, flashID, 3) ||
      !FlashTransfer(&op, 1, second, 3)) return 0;
  flashStage = "UNSTABLE";
  if (memcmp(flashID, second, 3)) return 0;
  flashStage = "ID";
  if (flashID[0] != 0xEF || (flashID[1] != 0x40 && flashID[1] != 0x60) ||
      (flashID[2] != 0x16 && flashID[2] != 0x17)) return 0;
  /* 容量码表示字节数的二进制指数。末尾 8 KB 分别从 0x3FE000 或 0x7FE000 开始。 */
  storeBase = (1UL << flashID[2]) - 8192UL;
  flashStage = "READ";
  for (unsigned offset = 0; offset < 8192; offset += sizeof page) {
    if (!FlashRead(storeBase + offset, page, sizeof page)) return 0;
    for (unsigned i = 0; i < sizeof page; i += SLOT_SIZE) {
      uint8_t *r = page + i;
      if (Blank(r, SLOT_SIZE)) continue;
      unsigned bank = offset / 4096;
      used[bank] = ((offset + i) % 4096) / SLOT_SIZE + 1;
      uint32_t seq, check;
      memcpy(&seq, r + 4, 4);
      memcpy(&check, r + 12, 4);
      if (memcmp(r, "SZL1", 4) || !seq || check != RecordCheck(r) ||
          r[8] > BOTH || r[9] > 100 || r[10] < YELLOW || r[10] > BOTH) {
        safe = 0;  // 未知数据或残缺记录：保留旧记录，禁止后续擦写
        continue;
      }
      if (seq > sequence) {
        sequence = seq;
        activeBank = bank;
        light = r[8];
        brightness = r[9];
        saved = r[10];
      }
    }
  }
  storedState = pendingState = LampState();
  if (!safe) flashStage = "DATA";
  return safe;
}

static int StoreRecord(void)
{
  unsigned bank = activeBank;
  uint8_t buf[16] = {'S','Z','L','1'}, verify[16];
  uint32_t next = sequence + 1U;
  flashStage = "SEQ";
  if (!next) return 0;
  if (used[bank] == SECTOR_SLOTS) {
    flashStage = "ERASE";
    bank ^= 1U;  // 在 0 和 1 之间切换，旧扇区仍保留最近一次有效记录
    if (used[bank] && !FlashWrite(storeBase + bank * 4096U, NULL)) return 0;
    used[bank] = 0;
  }
  uint32_t address = storeBase + bank * 4096U + used[bank] * SLOT_SIZE;
  memcpy(buf + 4, &next, 4);
  buf[8] = light;
  buf[9] = brightness;
  buf[10] = saved;
  uint32_t check = RecordCheck(buf);
  memcpy(buf + 12, &check, 4);
  flashStage = "READ";
  if (!FlashRead(address, verify, sizeof verify)) return 0;
  flashStage = "OCCUPIED";
  if (!Blank(verify, sizeof verify)) return 0;
  flashStage = "WRITE";
  if (!FlashWrite(address, buf)) return 0;
  flashStage = "VERIFY";
  if (!FlashRead(address, verify, sizeof verify) || memcmp(buf, verify, sizeof verify)) return 0;
  activeBank = bank;
  ++used[bank];
  sequence = next;
  return 1;
}

/* 连续调光期间只改 RAM。停止操作两秒再写，回到原值时取消保存。 */
static void UpdateStorage(void)
{
  if (!storageOK) return;
  uint32_t state = LampState();
  if (state != pendingState) {
    pendingState = state;
    changeTime = HAL_GetTick();
    waitingSave = state != storedState;
    dirty = 1;
  }
  if (waitingSave && HAL_GetTick() - changeTime >= SAVE_DELAY_MS) {
    storageOK = StoreRecord();
    if (storageOK) storedState = state;
    waitingSave = 0;
    dirty = 1;
  }
}

/* 手机与按键共享灯光状态，查询 S 不退出调光。 */
static void UpdateBluetooth(void)
{

  /* ReadCommand 可能分多轮接收同一条指令，缓冲区必须跨轮保留。 */
  static char cmd[8];
  if (light) saved = light;
  if (ReadCommand(cmd)) {
    int result = Remote(cmd);
    char reply[32];
    const char *names[] = {"OFF","Y","W","M"};
    if (result > 0) {
      if (light) saved = light;
      dim = 0;
      dirty = 1;
    }
    if (result < 0) strcpy(reply, "ERR\r\n");
    else if (sensor == 1)
      snprintf(reply, sizeof reply, "%s %u%% %uC %uRH\r\n", names[light],
               (unsigned)brightness, (unsigned)temp, (unsigned)humidity);
    else snprintf(reply, sizeof reply, "%s %u%% DHT:--\r\n", names[light], (unsigned)brightness);
    HAL_UART_Transmit(&huart1, (uint8_t *)reply, (uint16_t)strlen(reply), 50);
  }
}

/* 8. OLED 坐标从 1 开始。先更新缓存，最后一次性提交，减少闪烁。 */
static void DrawScreen(void)
{
  static const char labels[4][17] = {
    "LIGHT: OFF      ", "YELLOW          ", "WHITE           ", "BOTH ON         "
  };
  OLED_BeginUpdate();
  if (!storageOK) {
    OLED_ShowString(1, 1, "                ");
    OLED_ShowString(1, 1, flashStage);
    for (unsigned i = 0; i < 3; ++i) OLED_ShowHexNum(1, 11 + i * 2, flashID[i], 2);
  } else {
    OLED_ShowString(1, 1, waitingSave ? "  STM32 CLOCK * " : "  STM32 CLOCK   ");
  }
  OLED_ShowNum(2, 5, clockTime.Hours, 2);
  OLED_ShowChar(2, 7, ':');
  OLED_ShowNum(2, 8, clockTime.Minutes, 2);
  OLED_ShowChar(2, 10, ':');
  OLED_ShowNum(2, 11, mode == RUN_CLOCK ? clockTime.Seconds : 0, 2);
  OLED_ShowString(4, 1, mode == SET_HOUR ? "HOUR   KEY>NEXT " :
                         mode == SET_MINUTE ? "MIN    KEY>SAVE " :
                         dim ? "SET LEVEL       " : labels[light]);
  if (mode == RUN_CLOCK && light) {
    OLED_ShowNum(4, 12, brightness, 3);
    if (brightness < 100) OLED_ShowChar(4, 12, ' ');
    if (brightness < 10) OLED_ShowChar(4, 13, ' ');
    OLED_ShowChar(4, 15, '%');
  }
  if (mode != RUN_CLOCK) {
    OLED_ShowString(3, 1, mode == SET_HOUR ? " TURN: HOURS    " : " TURN: MINUTES  ");
  } else {
    if (sensor == 1) {
      OLED_ShowString(3, 1, "T:  C   RH:   % ");
      OLED_ShowNum(3, 3, temp, 2);
      OLED_ShowNum(3, 12, humidity, 3);
      if (humidity < 100) OLED_ShowChar(3, 12, ' ');
    } else {
      OLED_ShowString(3, 1, sensor ? " DHT11 ERROR    " : " DHT11 WAIT     ");
    }
  }
  OLED_EndUpdate();
}

/* 初始化顺序很重要：先恢复参数，首次刷新才会显示上次保存的灯色。
 * Flash 故障只禁用保存，灯、时钟和蓝牙仍然可用。
 * OLED_Init 内部已清屏并启动 DWT 计数器，DHT11 也用它测量脉宽。 */
void LampInit(void)
{
  storageOK = StorageInit();
  LightInit();
  if (HAL_UART_Receive_IT(&huart1, &rxByte, 1) != HAL_OK) Error_Handler();
  OLED_Init();
  if (HAL_ADCEx_Calibration_Start(&hadc1) != HAL_OK) Error_Handler();
}

/* 主循环入口。先处理输入，再统一更新灯光和屏幕，避免两种控制方式互相覆盖。 */
void LampTask(void)
{
  /* 所有时间判断都用无符号时间差，毫秒计数回绕时仍然有效。 */
  uint32_t now = HAL_GetTick();
  UpdateButtons(now);
  UpdateClockAndPot(now);
  UpdateClimate(now);
  UpdateBluetooth();
  UpdateStorage();
  if (dirty) {
    dirty = 0;
    ApplyLight();
    DrawScreen();
  }
}

