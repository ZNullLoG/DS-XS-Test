#include "oled.h"
#include "oledfont.h"

uint8_t OLED_GRAM[128][8];
uint8_t OLED_GRAM_OLD[128][8];

// 起始信号
void I2C_Start(void)
{
    OLED_SDIN_Set();
    OLED_SCLK_Set();

    OLED_SDIN_Clr();
    OLED_SCLK_Clr();
}

// 结束信号
void I2C_Stop(void)
{
    OLED_SCLK_Set();
    OLED_SDIN_Clr();
    OLED_SDIN_Set();
}

// 等待信号响应
void I2C_WaitAck(void) // 测数据信号的电平
{
    OLED_SCLK_Set();
    OLED_SCLK_Clr();
}

// 写入一个字节
void Send_Byte(uint8_t dat)
{
    uint8_t i;
    for (i = 0; i < 8; i++)
    {
        OLED_SCLK_Clr(); // 将时钟信号设置为低电平
        if (dat & 0x80)  // 将dat的8位从最高位依次写入
        {
            OLED_SDIN_Set();
        }
        else
        {
            OLED_SDIN_Clr();
        }
        OLED_SCLK_Set(); // 将时钟信号设置为高电平
        OLED_SCLK_Clr(); // 将时钟信号设置为低电平
        dat <<= 1;
    }
}

// 发送一个字节
// 向SSD1306写入一个字节。
// mode:数据/命令标志 0,表示命令;1,表示数据;
void OLED_WR_Byte(uint8_t dat, uint8_t mode)
{
    I2C_Start();

    Send_Byte(0x78);
    I2C_WaitAck();

    if (mode)
    {
        Send_Byte(0x40);
    }
    else
    {
        Send_Byte(0x00);
    }
    I2C_WaitAck();

    Send_Byte(dat);
    I2C_WaitAck();

    I2C_Stop();
}

// 写入单行数据
void OLED_WR_Line(uint8_t x1, uint8_t y, uint8_t x2)
{
    uint8_t k;

    OLED_WR_Byte(0xb0 + y, OLED_CMD); // 设置行起始地址
    OLED_WR_Byte(((x1 & 0xf0) >> 4) | 0x10, OLED_CMD);
    OLED_WR_Byte((x1 & 0x0f), OLED_CMD);

    for (k = x1; k <= x2; k++)
        OLED_WR_Byte(OLED_GRAM[k][y], OLED_DATA);
}

// 更新显存到OLED
void OLED_Refresh(void)
{
    uint8_t line, start, end, i;

    for (line = 0; line < 8; line++)
    {
        start = 0xFF;
        end = 0;

        for (i = 0; i < 128; i++)
        {
            if (OLED_GRAM[i][line] != OLED_GRAM_OLD[i][line])
            {
                if (start == 0xFF) // 新段开始
                {
                    start = end = i;
                }
                else if (i - end <= 4) // 段合并
                {
                    end = i;
                }
                else
                {
                    OLED_WR_Line(start, line, end);
                    start = end = i;
                }
                OLED_GRAM_OLD[i][line] = OLED_GRAM[i][line];
            }
        }
        if (start != 0xFF)
            OLED_WR_Line(start, line, end);
    }
}

// 清屏函数
void OLED_Clear(void)
{
    uint8_t i, n;
    for (i = 0; i < 8; i++)
    {
        for (n = 0; n < 128; n++)
        {
            OLED_GRAM[n][i] = 0; // 清除所有数据
        }
    }
}

// 画点
// x:0~127
// y:0~63
void OLED_DrawPoint(uint8_t x, uint8_t y)
{
    uint8_t i, m, n;

    if ((x >= 128) || (y >= 64)) // 防溢出
    {
        return;
    }

    i = y / 8;
    m = y % 8;
    n = 1 << m;

    OLED_GRAM[x][i] |= n;
}

// 清除一个点
// x:0~127
// y:0~63
void OLED_ClearPoint(uint8_t x, uint8_t y)
{
    uint8_t i, m, n;
    i = y / 8;
    m = y % 8;
    n = 1 << m;
    OLED_GRAM[x][i] = ~OLED_GRAM[x][i];
    OLED_GRAM[x][i] |= n;
    OLED_GRAM[x][i] = ~OLED_GRAM[x][i];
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
uint32_t OLED_Pow(uint8_t m, uint8_t n)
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

void OLED_Clear_BP(uint8_t x1, uint8_t y1, uint8_t x2, uint8_t y2)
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
    uint8_t i, n;

    OLED_WR_Byte(0xAE, OLED_CMD); //--turn off oled panel
    OLED_WR_Byte(0x00, OLED_CMD); //---set low column address
    OLED_WR_Byte(0x10, OLED_CMD); //---set high column address
    OLED_WR_Byte(0x40, OLED_CMD); //--set start line address  Set Mapping RAM Display Start Line (0x00~0x3F)
    OLED_WR_Byte(0x81, OLED_CMD); //--set contrast control register
    OLED_WR_Byte(0xCF, OLED_CMD); // Set SEG Output Current Brightness
    OLED_WR_Byte(0xA1, OLED_CMD); //--Set SEG/Column Mapping  0xa0左右反置 0xa1正常
    OLED_WR_Byte(0xC8, OLED_CMD); // Set COM/Row Scan Direction   0xc0上下反置 0xc8正常
    OLED_WR_Byte(0xA6, OLED_CMD); //--set normal display
    OLED_WR_Byte(0xA8, OLED_CMD); //--set multiplex ratio(1 to 64)
    OLED_WR_Byte(0x3f, OLED_CMD); //--1/64 duty
    OLED_WR_Byte(0xD3, OLED_CMD); //-set display offset	Shift Mapping RAM Counter (0x00~0x3F)
    OLED_WR_Byte(0x00, OLED_CMD); //-not offset
    OLED_WR_Byte(0xd5, OLED_CMD); //--set display clock divide ratio/oscillator frequency
    OLED_WR_Byte(0x80, OLED_CMD); //--set divide ratio, Set Clock as 100 Frames/Sec
    OLED_WR_Byte(0xD9, OLED_CMD); //--set pre-charge period
    OLED_WR_Byte(0xF1, OLED_CMD); // Set Pre-Charge as 15 Clocks & Discharge as 1 Clock
    OLED_WR_Byte(0xDA, OLED_CMD); //--set com pins hardware configuration
    OLED_WR_Byte(0x12, OLED_CMD);
    OLED_WR_Byte(0xDB, OLED_CMD); //--set vcom
    OLED_WR_Byte(0x40, OLED_CMD); // Set VCOM Deselect Level
    OLED_WR_Byte(0x20, OLED_CMD); //-Set Page Addressing Mode (0x00/0x01/0x02)
    OLED_WR_Byte(0x02, OLED_CMD); //
    OLED_WR_Byte(0x8D, OLED_CMD); //--set Charge Pump enable/disable
    OLED_WR_Byte(0x14, OLED_CMD); //--set(0x10) disable
    OLED_WR_Byte(0xA4, OLED_CMD); // Disable Entire Display On (0xa4/0xa5)
    OLED_WR_Byte(0xA6, OLED_CMD); // Disable Inverse Display On (0xa6/a7)

    OLED_WR_Byte(0xAF, OLED_CMD);

    OLED_Clear();
    for (i = 0; i < 8; i++)
    {
        for (n = 0; n < 128; n++)
        {
            OLED_GRAM_OLD[n][i] = 1; // 刷新所有数据
        }
    }
}
