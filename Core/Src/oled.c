#include "oled.h"
#include "oledfont.h"

#define OLED_WIDTH 128
#define OLED_HEIGHT 64
#define OLED_PAGES (OLED_HEIGHT / 8)
#define OLED_SEGMENT_GAP 4 // 刷新时合并小间隔的最大像素数

#define OLED_CTRL_CMD 0x00  // 后续字节为命令
#define OLED_CTRL_DATA 0x40 // 后续字节为显存数据

static uint8_t OLED_GRAM[OLED_PAGES][OLED_WIDTH];     // 显存
static uint8_t OLED_GRAM_OLD[OLED_PAGES][OLED_WIDTH]; // 显存旧数据

// 向SSD1306发送一次传输，control为控制字节；仅在主循环中调用，使用静态缓冲以节省栈空间
static void OLED_Transmit(uint8_t control, const uint8_t *data, uint16_t size)
{
    static uint8_t buffer[OLED_WIDTH + 1]; // 显存刷新缓冲
    uint16_t i;

    if ((data == NULL) || (size == 0) || (size > OLED_WIDTH))
    {
        return;
    }

    buffer[0] = control;
    for (i = 0; i < size; i++)
    {
        buffer[i + 1] = data[i];
    }

    HAL_I2C_Master_Transmit(&I2C_OLED, OLED_ADDRESS, buffer, size + 1, HAL_MAX_DELAY);
}

// 发送命令
// 向SSD1306
static void OLED_CMD(uint8_t cmd)
{
    OLED_Transmit(OLED_CTRL_CMD, &cmd, 1);
}

// 发送数据
// 向SSD1306，数据前加0x40控制字节
static void OLED_Data(const uint8_t *data, uint16_t size)
{
    OLED_Transmit(OLED_CTRL_DATA, data, size);
}

// 写入单行数据
static void OLED_WR_Line(uint8_t start, uint8_t line, uint8_t end)
{
    OLED_CMD((uint8_t)(0xB0 + line));         // 设置页地址
    OLED_CMD((uint8_t)(0x10 | (start >> 4))); // 设置列地址高4位
    OLED_CMD((uint8_t)(start & 0x0F));        // 设置列地址低4位

    OLED_Data(&OLED_GRAM[line][start], (uint16_t)(end - start + 1U));
}

// 更新显存到OLED
void OLED_Refresh(void)
{
    uint8_t line, start, end, i;

    for (line = 0; line < OLED_PAGES; line++)
    {
        start = 0xFF;
        end = 0;

        for (i = 0; i < OLED_WIDTH; i++)
        {
            if (OLED_GRAM[line][i] != OLED_GRAM_OLD[line][i])
            {
                if (start == 0xFF) // 新段开始
                {
                    start = end = i;
                }
                else if ((uint8_t)(i - end) <= OLED_SEGMENT_GAP) // 段合并
                {
                    end = i;
                }
                else
                {
                    OLED_WR_Line(start, line, end);
                    start = end = i;
                }
                OLED_GRAM_OLD[line][i] = OLED_GRAM[line][i];
            }
        }
        if (start != 0xFF)
            OLED_WR_Line(start, line, end);
    }
}

// 清屏函数
void OLED_Clear(void)
{
    uint8_t line, i;

    for (line = 0; line < OLED_PAGES; line++)
    {
        for (i = 0; i < OLED_WIDTH; i++)
        {
            OLED_GRAM[line][i] = 0x00; // 清除所有数据
        }
    }
}

// 画点
// x:0~127
// y:0~63
void OLED_DrawPoint(uint8_t x, uint8_t y)
{
    if ((x >= OLED_WIDTH) || (y >= OLED_HEIGHT)) // 防溢出
    {
        return;
    }

    OLED_GRAM[y / 8][x] |= (uint8_t)(1 << (y % 8));
}

// 清除一个点
// x:0~127
// y:0~63
void OLED_ClearPoint(uint8_t x, uint8_t y)
{
    if ((x >= OLED_WIDTH) || (y >= OLED_HEIGHT)) // 防溢出
    {
        return;
    }

    OLED_GRAM[y / 8U][x] &= (uint8_t)~(1 << (y % 8));
}

// 画线
// x:0~128
// y:0~64
void OLED_DrawLine(uint8_t x1, uint8_t y1, uint8_t x2, uint8_t y2)
{
    uint8_t i, k, k1, k2;

    if (x1 == x2) // 画竖线
    {
        for (i = 0; i <= (y2 - y1); i++)
        {
            OLED_DrawPoint(x1, y1 + i);
        }
    }
    else if (y1 == y2) // 画横线
    {
        for (i = 0; i <= (x2 - x1); i++)
        {
            OLED_DrawPoint(x1 + i, y1);
        }
    }
    else // 画斜线
    {
        k1 = y2 - y1;
        k2 = x2 - x1;
        k = k1 * 10 / k2;
        for (i = 0; i <= (x2 - x1); i++)
        {
            OLED_DrawPoint(x1 + i, y1 + i * k / 10);
        }
    }
}

// 在指定位置显示一个字符,包括部分字符
// x:0~127
// y:0~63
// 取模方式 逐列式
void OLED_ShowChar(uint8_t x, uint8_t y, uint8_t chr)
{
    uint8_t i, m, temp, size2, chr1;
    uint8_t y0 = y;
    size2 = (16 / 8 + ((16 % 8) ? 1 : 0)) * (16 / 2); // 得到字体一个字符对应点阵集所占的字节数
    chr1 = chr - ' ';                                 // 计算偏移后的值
    for (i = 0; i < size2; i++)
    {
        temp = asc2[chr1][i];
        for (m = 0; m < 8; m++) // 写入数据
        {
            if (temp & 0x80)
                OLED_DrawPoint(x, y);
            else
                OLED_ClearPoint(x, y);
            temp <<= 1;
            y++;
            if ((y - y0) == 16)
            {
                y = y0;
                x++;
                break;
            }
        }
    }
}

// 显示字符串
// x,y:起点坐标
// *chr:字符串起始地址
void OLED_ShowString(uint8_t x, uint8_t y, uint8_t *chr)
{
    while (*chr >= ' ' && *chr <= '~' && *chr != '\0')
    {
        OLED_ShowChar(x, y, *chr);
        x += 8;
        chr++;
    }
}

// m^n
static uint32_t OLED_Pow(uint8_t m, uint8_t n)
{
    uint32_t result = 1;
    while (n--)
    {
        result *= m;
    }
    return result;
}

// 显示2个数字
// x,y :起点坐标
// len :数字的位数
void OLED_ShowNum(uint8_t x, uint8_t y, uint32_t num, uint8_t len)
{
    uint8_t t, temp;
    for (t = 0; t < len; t++)
    {
        temp = (num / OLED_Pow(10, len - t - 1)) % 10;
        if (temp == 0)
        {
            OLED_ShowChar(x + 8 * t, y, '0');
        }
        else
        {
            OLED_ShowChar(x + 8 * t, y, temp + '0');
        }
    }
}

// 显示汉字
// x,y:起点坐标
// num:汉字对应的序号
// 取模方式 列行式
void OLED_ShowChinese(uint8_t x, uint8_t y, uint8_t num)
{
    uint8_t i, m, n = 0, temp, chr1;
    uint8_t x0 = x, y0 = y;
    uint8_t size3 = 2;
    while (size3--)
    {
        chr1 = num * 2 + n;
        n++;
        for (i = 0; i < 16; i++)
        {
            temp = Hzk[chr1][i];

            for (m = 0; m < 8; m++)
            {
                if (temp & 0x01)
                    OLED_DrawPoint(x, y);
                else
                    OLED_ClearPoint(x, y);
                temp >>= 1;
                y++;
            }
            x++;
            if ((x - x0) == 16)
            {
                x = x0;
                y0 = y0 + 8;
            }
            y = y0;
        }
    }
}

void OLED_ClearBlock(uint8_t x1, uint8_t y1, uint8_t x2, uint8_t y2)
{
    uint8_t x, y;
    for (x = x1; x <= x2; x++)
    {
        for (y = y1; y <= y2; y++)
        {
            OLED_ClearPoint(x, y);
        }
    }
}

void OLED_Init(void)
{
    uint8_t line, i;

    OLED_CMD(0xAE); //--turn off oled panel
    OLED_CMD(0x00); //---set low column address
    OLED_CMD(0x10); //---set high column address
    OLED_CMD(0x40); //--set start line address  Set Mapping RAM Display Start Line (0x00~0x3F)
    OLED_CMD(0x81); //--set contrast control register
    OLED_CMD(0xCF); // Set SEG Output Current Brightness
    OLED_CMD(0xA1); //--Set SEG/Column Mapping  0xa0左右反置 0xa1正常
    OLED_CMD(0xC8); // Set COM/Row Scan Direction   0xc0上下反置 0xc8正常
    OLED_CMD(0xA6); //--set normal display
    OLED_CMD(0xA8); //--set multiplex ratio(1 to 64)
    OLED_CMD(0x3f); //--1/64 duty
    OLED_CMD(0xD3); //-set display offset	Shift Mapping RAM Counter (0x00~0x3F)
    OLED_CMD(0x00); //-not offset
    OLED_CMD(0xd5); //--set display clock divide ratio/oscillator frequency
    OLED_CMD(0x80); //--set divide ratio, Set Clock as 100 Frames/Sec
    OLED_CMD(0xD9); //--set pre-charge period
    OLED_CMD(0xF1); // Set Pre-Charge as 15 Clocks & Discharge as 1 Clock
    OLED_CMD(0xDA); //--set com pins hardware configuration
    OLED_CMD(0x12);
    OLED_CMD(0xDB); //--set vcom
    OLED_CMD(0x40); // Set VCOM Deselect Level
    OLED_CMD(0x20); //-Set Page Addressing Mode (0x00/0x01/0x02)
    OLED_CMD(0x02); //
    OLED_CMD(0x8D); //--set Charge Pump enable/disable
    OLED_CMD(0x14); //--set(0x10) disable
    OLED_CMD(0xA4); // Disable Entire Display On (0xa4/0xa5)
    OLED_CMD(0xA6); // Disable Inverse Display On (0xa6/a7)

    OLED_CMD(0xAF);

    OLED_Clear();
    for (line = 0; line < OLED_PAGES; line++)
    {
        for (i = 0; i < OLED_WIDTH; i++)
        {
            OLED_GRAM_OLD[line][i] = 0xFF; // 强制首次刷新全屏
        }
    }
}
