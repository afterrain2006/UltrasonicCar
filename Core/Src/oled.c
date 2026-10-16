#include "oled.h"
#include "i2c.h"
#include <stdio.h>

#define OLED_WIDTH   128
#define OLED_PAGES   8
#define OLED_TIMEOUT 100

static uint16_t oled_addr = 0x3C << 1;

// 5x7 数字字库：0~9
static const uint8_t font_digits[10][5] = {
    {0x3E,0x51,0x49,0x45,0x3E},
    {0x00,0x42,0x7F,0x40,0x00},
    {0x42,0x61,0x51,0x49,0x46},
    {0x21,0x41,0x45,0x4B,0x31},
    {0x18,0x14,0x12,0x7F,0x10},
    {0x27,0x45,0x45,0x45,0x39},
    {0x3C,0x4A,0x49,0x49,0x30},
    {0x01,0x71,0x09,0x05,0x03},
    {0x36,0x49,0x49,0x49,0x36},
    {0x06,0x49,0x49,0x29,0x1E}
};

// 5x7 大写字母字库：A~Z
static const uint8_t font_letters[26][5] = {
    {0x7E,0x11,0x11,0x11,0x7E}, // A
    {0x7F,0x49,0x49,0x49,0x36}, // B
    {0x3E,0x41,0x41,0x41,0x22}, // C
    {0x7F,0x41,0x41,0x22,0x1C}, // D
    {0x7F,0x49,0x49,0x49,0x41}, // E
    {0x7F,0x09,0x09,0x09,0x01}, // F
    {0x3E,0x41,0x49,0x49,0x7A}, // G
    {0x7F,0x08,0x08,0x08,0x7F}, // H
    {0x00,0x41,0x7F,0x41,0x00}, // I
    {0x20,0x40,0x41,0x3F,0x01}, // J
    {0x7F,0x08,0x14,0x22,0x41}, // K
    {0x7F,0x40,0x40,0x40,0x40}, // L
    {0x7F,0x02,0x0C,0x02,0x7F}, // M
    {0x7F,0x04,0x08,0x10,0x7F}, // N
    {0x3E,0x41,0x41,0x41,0x3E}, // O
    {0x7F,0x09,0x09,0x09,0x06}, // P
    {0x3E,0x41,0x51,0x21,0x5E}, // Q
    {0x7F,0x09,0x19,0x29,0x46}, // R
    {0x46,0x49,0x49,0x49,0x31}, // S
    {0x01,0x01,0x7F,0x01,0x01}, // T
    {0x3F,0x40,0x40,0x40,0x3F}, // U
    {0x1F,0x20,0x40,0x20,0x1F}, // V
    {0x3F,0x40,0x38,0x40,0x3F}, // W
    {0x63,0x14,0x08,0x14,0x63}, // X
    {0x07,0x08,0x70,0x08,0x07}, // Y
    {0x61,0x51,0x49,0x45,0x43}  // Z
};

// 查询一个字符的点阵
static const uint8_t *OLED_GetGlyph(char c)
{
    static const uint8_t blank[5] = {0};
    static const uint8_t dot[5] = {0,0x60,0x60,0,0};
    static const uint8_t colon[5] = {0,0x36,0x36,0,0};
    static const uint8_t dash[5] = {0x08,0x08,0x08,0x08,0x08};

    if (c >= '0' && c <= '9')
        return font_digits[c - '0'];

    if (c >= 'a' && c <= 'z')
        c = c - 'a' + 'A';

    if (c >= 'A' && c <= 'Z')
        return font_letters[c - 'A'];

    if (c == '.') return dot;
    if (c == ':') return colon;
    if (c == '-') return dash;

    return blank;
}

HAL_StatusTypeDef OLED_Init(void)
{
    HAL_Delay(50);

    // 自动寻找 I2C 地址
    if (HAL_I2C_IsDeviceReady(
            &hi2c1, 0x3C << 1, 2, 50) == HAL_OK)
    {
        oled_addr = 0x3C << 1;
    }
    else if (HAL_I2C_IsDeviceReady(
                 &hi2c1, 0x3D << 1, 2, 50) == HAL_OK)
    {
        oled_addr = 0x3D << 1;
    }
    else
    {
        return HAL_ERROR;
    }

    // SSD1315 初始化命令
    uint8_t commands[] = {
        0x00,       // I2C 控制字节：后续为命令
        0xAE,       // 关闭显示
        0xD5,0x80,  // 显示时钟
        0xA8,0x3F,  // 64 行
        0xD3,0x00,  // 显示偏移
        0x40,       // 起始行
        0x8D,0x14,  // 启用内部电荷泵
        0x20,0x02,  // Page Addressing Mode
        0xA1,       // 列方向映射
        0xC8,       // 行扫描方向
        0xDA,0x12,  // COM 引脚配置
        0x81,0x7F,  // 对比度
        0xD9,0xF1,  // 预充电周期
        0xDB,0x20,  // VCOMH
        0xA4,       // 使用显示 RAM 内容
        0xA6,       // 正常显示
        0xAF        // 开启显示
    };

    HAL_StatusTypeDef status = HAL_I2C_Master_Transmit(
        &hi2c1,
        oled_addr,
        commands,
        sizeof(commands),
        OLED_TIMEOUT
    );

    if (status != HAL_OK)
        return status;

    return OLED_Clear();
}

HAL_StatusTypeDef OLED_WriteLine(uint8_t page,
                                 const char *text)
{
    if (page >= OLED_PAGES || text == NULL)
        return HAL_ERROR;

    // 设置当前页和起始列
    uint8_t cmd[] = {
        0x00,
        (uint8_t)(0xB0 | page),
        0x00,
        0x10
    };

    HAL_StatusTypeDef status = HAL_I2C_Master_Transmit(
        &hi2c1, oled_addr, cmd, sizeof(cmd),
        OLED_TIMEOUT
    );

    if (status != HAL_OK)
        return status;

    // 1字节控制信息 + 128字节显示数据
    uint8_t data[OLED_WIDTH + 1] = {0};
    data[0] = 0x40; // 后续字节为显示数据

    uint16_t x = 0;

    while (*text && x + 6 <= OLED_WIDTH)
    {
        const uint8_t *glyph = OLED_GetGlyph(*text++);

        for (uint8_t i = 0; i < 5; i++)
            data[1 + x++] = glyph[i];

        data[1 + x++] = 0; // 字符间隔
    }

    return HAL_I2C_Master_Transmit(
        &hi2c1,
        oled_addr,
        data,
        sizeof(data),
        OLED_TIMEOUT
    );
}

HAL_StatusTypeDef OLED_Clear(void)
{
    for (uint8_t page = 0; page < OLED_PAGES; page++)
    {
        HAL_StatusTypeDef status = OLED_WriteLine(page, "");
        if (status != HAL_OK)
            return status;
    }

    return HAL_OK;
}

HAL_StatusTypeDef OLED_ShowStatus(float distance_cm,
                                 const char *state)
{
    char line[32];

    HAL_StatusTypeDef status =
        OLED_WriteLine(0, "ULTRASONIC CAR");

    if (status != HAL_OK)
        return status;

    if (distance_cm < 0.0f || distance_cm > 999.9f)
    {
        status = OLED_WriteLine(2, "DIST: NO ECHO");
    }
    else
    {
        uint32_t d10 =
            (uint32_t)(distance_cm * 10.0f + 0.5f);

        snprintf(
            line, sizeof(line),
            "DIST:%lu.%lu CM",
            (unsigned long)(d10 / 10),
            (unsigned long)(d10 % 10)
        );

        status = OLED_WriteLine(2, line);
    }

    if (status != HAL_OK)
        return status;

    snprintf(line, sizeof(line),
             "STATE:%s", state ? state : "UNKNOWN");

    return OLED_WriteLine(4, line);
}