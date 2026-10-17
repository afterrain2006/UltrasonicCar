#ifndef TEST_MAIN_H
#define TEST_MAIN_H

#include <stdint.h>

typedef struct
{
    uint32_t CR1, DIER, SR, CCER, CNT, CCR1, CCR2;
} TIM_TypeDef;

typedef struct
{
    TIM_TypeDef *Instance;
    uint32_t Channel;
    struct { uint32_t Prescaler; } Init;
} TIM_HandleTypeDef;

typedef struct { uint32_t APB1CLKDivider; } RCC_ClkInitTypeDef;
#define RCC_HCLK_DIV1 1U

typedef enum { HAL_OK, HAL_ERROR } HAL_StatusTypeDef;
typedef enum { GPIO_PIN_RESET, GPIO_PIN_SET } GPIO_PinState;

extern TIM_TypeDef test_tim2;
#define TIM2 (&test_tim2)
#define TIM_CHANNEL_1 0U
#define TIM_CHANNEL_2 4U
#define HAL_TIM_ACTIVE_CHANNEL_1 1U
#define HAL_TIM_ACTIVE_CHANNEL_2 2U
#define TIM_FLAG_CC1 (1U << 1)
#define TIM_FLAG_CC2 (1U << 2)
#define TIM_FLAG_CC1OF (1U << 9)
#define TIM_FLAG_CC2OF (1U << 10)
#define TIM_IT_CC1 TIM_FLAG_CC1
#define TIM_IT_CC2 TIM_FLAG_CC2
#define TIM_CCER_CC1E 1U
#define TIM_CCER_CC2E (1U << 4)
#define TRIG_GPIO_Port ((void *)0)
#define TRIG_Pin 32U
#define CLEAR_BIT(reg, bits) ((reg) &= ~(bits))
#define SET_BIT(reg, bits) ((reg) |= (bits))
#define __HAL_TIM_DISABLE_IT(h, bits) CLEAR_BIT((h)->Instance->DIER, bits)
#define __HAL_TIM_ENABLE_IT(h, bits) SET_BIT((h)->Instance->DIER, bits)
/* The real SR register is write-zero-to-clear. Model its resulting value. */
#define __HAL_TIM_CLEAR_FLAG(h, bits) CLEAR_BIT((h)->Instance->SR, bits)
#define __HAL_TIM_GET_COUNTER(h) Test_GetCounter(h)

uint32_t Test_GetCounter(TIM_HandleTypeDef *htim);
uint32_t HAL_GetTick(void);
void HAL_RCC_GetClockConfig(RCC_ClkInitTypeDef *clocks, uint32_t *latency);
uint32_t HAL_RCC_GetPCLK1Freq(void);
uint32_t __get_PRIMASK(void);
void __disable_irq(void);
void __set_PRIMASK(uint32_t value);
void Error_Handler(void);
HAL_StatusTypeDef HAL_TIM_IC_Start(TIM_HandleTypeDef *htim, uint32_t channel);
HAL_StatusTypeDef HAL_TIM_Base_Init(TIM_HandleTypeDef *htim);
uint32_t HAL_TIM_ReadCapturedValue(TIM_HandleTypeDef *htim, uint32_t channel);
void HAL_GPIO_WritePin(void *port, uint16_t pin, GPIO_PinState state);
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim);

#endif
