#include "main.h"
#include "OLED.h"
#include "OLED_Font.h"
#include <string.h>

/* 默认接线：SCL -> PB8，SDA -> PB9，VCC -> 3.3V，GND -> GND。
 * 使用软件 I2C，无需在 CubeMX 中开启 I2C 外设。
 * PB8、PB9 必须留给 OLED，不能同时用于其他外设。
 */
#define OLED_SCL_PORT GPIOB
#define OLED_SCL_PIN  GPIO_PIN_8
#define OLED_SDA_PORT GPIOB
#define OLED_SDA_PIN  GPIO_PIN_9

/* 2 us minimum per GPIO phase; actual SCL stays below 400 kHz.
 * DWT 按当前系统时钟换算微秒。
 * Open-drain wiring must have suitable pull-ups for the chosen bus speed.
 */
#ifndef OLED_I2C_PHASE_US
#define OLED_I2C_PHASE_US 2U
#endif
static uint32_t oled_phase_cycles;
/* 一页对应 8 行像素，每页只发送发生变化的最小列到最大列。 */
static uint8_t oled_buffer[8][128];
static uint8_t oled_dirty_min[8];
static uint8_t oled_dirty_max[8];
static uint16_t oled_batch_depth;

static void OLED_I2C_Delay(void)
{
    uint32_t start = DWT->CYCCNT;
    while ((uint32_t)(DWT->CYCCNT - start) < oled_phase_cycles) { }
}

static void OLED_W_SCL(uint8_t value)
{
    OLED_SCL_PORT->BSRR = value ? OLED_SCL_PIN : ((uint32_t)OLED_SCL_PIN << 16U);
    OLED_I2C_Delay();
}

static void OLED_W_SDA(uint8_t value)
{
    OLED_SDA_PORT->BSRR = value ? OLED_SDA_PIN : ((uint32_t)OLED_SDA_PIN << 16U);
    OLED_I2C_Delay();
}

static void OLED_I2C_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    SystemCoreClockUpdate();
    oled_phase_cycles = ((SystemCoreClock / 1000000U) * OLED_I2C_PHASE_US);
    if (oled_phase_cycles == 0U) oled_phase_cycles = 1U;
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    __HAL_RCC_GPIOB_CLK_ENABLE();
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8 | GPIO_PIN_9, GPIO_PIN_SET);

    gpio.Pin = GPIO_PIN_8 | GPIO_PIN_9;
    gpio.Mode = GPIO_MODE_OUTPUT_OD;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &gpio);

    OLED_W_SCL(1);
    OLED_W_SDA(1);
}

/**
  * @brief  I2C开始
  * @param  无
  * @retval 无
  */
static void OLED_I2C_Start(void)
{
	OLED_W_SDA(1);
	OLED_W_SCL(1);
	OLED_W_SDA(0);
	OLED_W_SCL(0);
}

/**
  * @brief  I2C停止
  * @param  无
  * @retval 无
  */
static void OLED_I2C_Stop(void)
{
	OLED_W_SDA(0);
	OLED_W_SCL(1);
	OLED_W_SDA(1);
}

/**
  * @brief  I2C发送一个字节
  * @param  Byte 要发送的一个字节
  * @retval 无
  */
static void OLED_I2C_SendByte(uint8_t Byte)
{
	uint8_t i;
	for (i = 0; i < 8; i++)
	{
		OLED_W_SDA(!!(Byte & (0x80 >> i)));
		OLED_W_SCL(1);
		OLED_W_SCL(0);
	}
	OLED_W_SDA(1);  // 释放 SDA，允许 OLED 应答
	OLED_W_SCL(1);  // 第九个时钟，保持原驱动不检查应答的行为
	OLED_W_SCL(0);
}

/**
  * @brief  OLED写命令
  * @param  Command 要写入的命令
  * @retval 无
  */
static void OLED_WriteCommand(uint8_t Command)
{
	OLED_I2C_Start();
	OLED_I2C_SendByte(0x78);		//从机地址
	OLED_I2C_SendByte(0x00);		//写命令
	OLED_I2C_SendByte(Command); 
	OLED_I2C_Stop();
}

/**
  * @brief  OLED设置光标位置
  * @param  Y 以左上角为原点，向下方向的坐标，范围：0~7
  * @param  X 以左上角为原点，向右方向的坐标，范围：0~127
  * @retval 无
  */
static void OLED_SetCursor(uint8_t Y, uint8_t X)
{
    OLED_I2C_Start();
    OLED_I2C_SendByte(0x78);
    OLED_I2C_SendByte(0x00);
    OLED_I2C_SendByte(0xB0 | Y);
    OLED_I2C_SendByte(0x10 | (X >> 4));
    OLED_I2C_SendByte(X & 0x0F);
    OLED_I2C_Stop();
}

static void OLED_MarkDirty(uint8_t page, uint8_t x)
{
    if (x < oled_dirty_min[page]) oled_dirty_min[page] = x;
    if (x > oled_dirty_max[page]) oled_dirty_max[page] = x;
}

/* Call from the main loop only; not reentrant with interrupts. */
void OLED_Update(void)
{
    uint8_t page;
    uint16_t x;
    if (oled_batch_depth != 0U) return;
    for (page = 0; page < 8U; page++)
    {
        if (oled_dirty_min[page] >= 128U) continue;
        OLED_SetCursor(page, oled_dirty_min[page]);
        OLED_I2C_Start();
        OLED_I2C_SendByte(0x78);
        OLED_I2C_SendByte(0x40);
        for (x = oled_dirty_min[page]; x <= oled_dirty_max[page]; x++)
            OLED_I2C_SendByte(oled_buffer[page][x]);
        OLED_I2C_Stop();
        oled_dirty_min[page] = 128U;
        oled_dirty_max[page] = 0U;
    }
}

void OLED_BeginUpdate(void)
{
    oled_batch_depth++;
}

void OLED_EndUpdate(void)
{
    if (oled_batch_depth != 0U) oled_batch_depth--;
    OLED_Update();
}

/**
  * @brief  OLED清屏
  * @param  无
  * @retval 无
  */
void OLED_Clear(void)
{
    uint8_t page;
    memset(oled_buffer, 0, sizeof(oled_buffer));
    /* Force all pages out, including after power-up or a display reset. */
    for (page = 0; page < 8U; page++)
    {
        oled_dirty_min[page] = 0U;
        oled_dirty_max[page] = 127U;
    }
    OLED_Update();
}

/**
  * @brief  OLED显示一个字符
  * @param  Line 行位置，范围：1~4
  * @param  Column 列位置，范围：1~16
  * @param  Char 要显示的一个字符，范围：ASCII可见字符
  * @retval 无
  */
void OLED_ShowChar(uint8_t Line, uint8_t Column, char Char)
{
    uint8_t half, i, page, x, value;
    if (Line < 1U || Line > 4U || Column < 1U || Column > 16U) return;
    if ((uint8_t)Char < ' ' || (uint8_t)Char > '~') Char = '?';
    for (half = 0; half < 2U; half++)
    {
        page = (Line - 1U) * 2U + half;
        for (i = 0; i < 8U; i++)
        {
            x = (Column - 1U) * 8U + i;
            value = OLED_F8x16[(uint8_t)Char - ' '][half * 8U + i];
            if (oled_buffer[page][x] != value)
            {
                oled_buffer[page][x] = value;
                OLED_MarkDirty(page, x);
            }
        }
    }
    OLED_Update();
}

/**
  * @brief  OLED显示字符串
  * @param  Line 起始行位置，范围：1~4
  * @param  Column 起始列位置，范围：1~16
  * @param  String 要显示的字符串，范围：ASCII可见字符
  * @retval 无
  */
void OLED_ShowString(uint8_t Line, uint8_t Column, const char *String)
{
    if (String == 0 || Line < 1U || Line > 4U ||
        Column < 1U || Column > 16U) return;
    OLED_BeginUpdate();
    while (*String != '\0' && Column <= 16U)
        OLED_ShowChar(Line, Column++, *String++);
    OLED_EndUpdate();
}

/* 从个位向左填写，固定宽度自动补零。十进制和十六进制共用同一算法。 */
static void DrawNumber(uint8_t row, uint8_t col, uint32_t value, uint8_t width, uint8_t base)
{
    static const char digits[] = "0123456789ABCDEF";
    if (!col || col > 16 || width > 17 - col) return;
    OLED_BeginUpdate();
    while (width > 0) {
        --width;
        OLED_ShowChar(row, col + width, digits[value % base]);
        value /= base;
    }
    OLED_EndUpdate();
}

void OLED_ShowNum(uint8_t row, uint8_t col, uint32_t value, uint8_t width)
{
    DrawNumber(row, col, value, width, 10);
}

/* Flash 故障时用十六进制显示芯片 ID。 */
void OLED_ShowHexNum(uint8_t row, uint8_t col, uint32_t value, uint8_t width)
{
    DrawNumber(row, col, value, width, 16);
}

/**
  * @brief  OLED初始化
  * @param  无
  * @retval 无
  */
void OLED_Init(void)
{
	oled_batch_depth = 0U;
    HAL_Delay(100);  // 上电后等待 OLED 稳定
	
	OLED_I2C_Init();			//端口初始化
	
	OLED_WriteCommand(0xAE);	//关闭显示
	
	OLED_WriteCommand(0xD5);	//设置显示时钟分频比/振荡器频率
	OLED_WriteCommand(0x80);
	
	OLED_WriteCommand(0xA8);	//设置多路复用率
	OLED_WriteCommand(0x3F);
	
	OLED_WriteCommand(0xD3);	//设置显示偏移
	OLED_WriteCommand(0x00);
	
	OLED_WriteCommand(0x40);	//设置显示开始行
	
	OLED_WriteCommand(0xA1);	//设置左右方向，0xA1正常 0xA0左右反置
	
	OLED_WriteCommand(0xC8);	//设置上下方向，0xC8正常 0xC0上下反置

	OLED_WriteCommand(0xDA);	//设置COM引脚硬件配置
	OLED_WriteCommand(0x12);
	
	OLED_WriteCommand(0x81);	//设置对比度控制
	OLED_WriteCommand(0xCF);

	OLED_WriteCommand(0xD9);	//设置预充电周期
	OLED_WriteCommand(0xF1);

	OLED_WriteCommand(0xDB);	//设置VCOMH取消选择级别
	OLED_WriteCommand(0x30);

	OLED_WriteCommand(0xA4);	//设置整个显示打开/关闭

	OLED_WriteCommand(0xA6);	//设置正常/倒转显示

	OLED_WriteCommand(0x8D);	//设置充电泵
	OLED_WriteCommand(0x14);

	OLED_Clear();
	OLED_WriteCommand(0xAF);	//开启显示
		
	
}
