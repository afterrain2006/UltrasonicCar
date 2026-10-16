#ifndef APP_H
#define APP_H

#include <stdint.h>

// 小车的四种运行状态
typedef enum
{
    CAR_SEARCH,
    CAR_APPROACH,
    CAR_HOLD,
    CAR_RETREAT
} CarState;

void App_Init(void);

void App_Update(void);

#endif