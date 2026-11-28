#ifndef SMARTCAR_TEST_MAIN_H
#define SMARTCAR_TEST_MAIN_H
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

typedef enum { HAL_OK, HAL_ERROR } HAL_StatusTypeDef;
typedef enum { GPIO_PIN_RESET, GPIO_PIN_SET } GPIO_PinState;
typedef struct { uint32_t levels, MODER; } GPIO_TypeDef;
extern GPIO_TypeDef mock_port_a, mock_port_b;
#define GPIOA (&mock_port_a)
#define GPIOB (&mock_port_b)
#define ADC_SINGLE_ENDED 0u
#define ADC_FLAG_EOC 1u
#define TIM_CHANNEL_1 0u
#define TIM_CHANNEL_2 4u
#define TIM_CHANNEL_3 8u
#define TIM_CHANNEL_4 12u
#define TIM_CHANNEL_ALL 60u
#define TIM_FLAG_CC1 (1u<<1)
#define TIM_FLAG_CC2 (1u<<2)
#define TIM_FLAG_CC3 (1u<<3)
#define TIM_FLAG_CC1OF (1u<<9)
#define TIM_FLAG_CC2OF (1u<<10)
#define TIM_IT_CC3 TIM_FLAG_CC3
#define TIM_CR1_UDIS (1u<<1)
#define TIM_EGR_UG 1u
#define HAL_TIM_ACTIVE_CHANNEL_1 1u
#define HAL_TIM_ACTIVE_CHANNEL_2 2u
#define HAL_TIM_ACTIVE_CHANNEL_3 4u

typedef struct { uint32_t CR1, EGR, SR, CNT, ARR, DIER, CCR[4]; } TIM_TypeDef;
typedef struct { TIM_TypeDef *Instance; unsigned Channel; } TIM_HandleTypeDef;
extern TIM_TypeDef mock_timer1, mock_timer2;
#define TIM1 (&mock_timer1)
#define TIM2 (&mock_timer2)
typedef struct { uint32_t value; bool ready; } ADC_HandleTypeDef;
typedef struct { int *Instance; } UART_HandleTypeDef;
extern int mock_usart2;
#define USART2 (&mock_usart2)

extern uint32_t mock_tick;
extern unsigned mock_triggers, mock_pwm_starts;
uint32_t HAL_GetTick(void);
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin);
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state);
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *timer, uint32_t channel);
HAL_StatusTypeDef HAL_TIM_Encoder_Start(TIM_HandleTypeDef *timer, uint32_t channel);
HAL_StatusTypeDef HAL_TIM_IC_Start_IT(TIM_HandleTypeDef *timer, uint32_t channel);
uint32_t HAL_TIM_ReadCapturedValue(TIM_HandleTypeDef *timer, uint32_t channel);
uint32_t Mock_TimerCounter(TIM_HandleTypeDef *timer);
void Mock_EchoPulse(uint32_t width_us);
void Mock_UartInput(const char *line);
const char *Mock_UartOutput(void);
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *timer);
void HAL_TIM_OC_DelayElapsedCallback(TIM_HandleTypeDef *timer);
HAL_StatusTypeDef HAL_ADCEx_Calibration_Start(ADC_HandleTypeDef *adc, uint32_t mode);
HAL_StatusTypeDef HAL_ADC_Start(ADC_HandleTypeDef *adc);
HAL_StatusTypeDef HAL_ADC_Stop(ADC_HandleTypeDef *adc);
uint32_t HAL_ADC_GetValue(ADC_HandleTypeDef *adc);
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *uart, uint8_t *data, uint16_t count);
HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *uart, uint8_t *data, uint16_t count);
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart);
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *uart);

#define __HAL_TIM_SET_COMPARE(h,c,v) ((h)->Instance->CCR[(c)/4] = (v))
#define __HAL_TIM_GET_AUTORELOAD(h) ((h)->Instance->ARR)
#define __HAL_TIM_GET_COUNTER(h) Mock_TimerCounter(h)
#define __HAL_TIM_CLEAR_FLAG(h,f) ((h)->Instance->SR &= ~(f))
#define __HAL_TIM_DISABLE_IT(h,f) ((h)->Instance->DIER &= ~(f))
#define __HAL_TIM_ENABLE_IT(h,f) ((h)->Instance->DIER |= (f))
#define __HAL_ADC_GET_FLAG(h,f) ((void)(f),(h)->ready)
#define __HAL_RCC_GPIOA_IS_CLK_ENABLED() true
#define __HAL_RCC_GPIOB_IS_CLK_ENABLED() true
#define GPIO_MODER_MODE8_Msk (3u<<16)
#define GPIO_MODER_MODE9_Msk (3u<<18)
#define GPIO_MODER_MODE10_Msk (3u<<20)
#define GPIO_MODER_MODE11_Msk (3u<<22)
static inline uint32_t __get_PRIMASK(void) { return 0; }
static inline void __disable_irq(void) { }
static inline void __set_PRIMASK(uint32_t initial) { (void)initial; }

#define MCU_ECHO_GPIO_Port GPIOA
#define MCU_ECHO_Pin (1u<<0)
#define L1_GPIO_Port GPIOA
#define L1_Pin (1u<<5)
#define L2_GPIO_Port GPIOB
#define L2_Pin (1u<<0)
#define L3_GPIO_Port GPIOB
#define L3_Pin (1u<<1)
#define L4_GPIO_Port GPIOB
#define L4_Pin (1u<<2)
#define R4_GPIO_Port GPIOB
#define R4_Pin (1u<<3)
#define R3_GPIO_Port GPIOB
#define R3_Pin (1u<<4)
#define R2_GPIO_Port GPIOB
#define R2_Pin (1u<<9)
#define R1_GPIO_Port GPIOA
#define R1_Pin (1u<<15)
#define RUN_EN_GPIO_Port GPIOB
#define RUN_EN_Pin (1u<<10)
#define PROBE_KEY_GPIO_Port GPIOB
#define PROBE_KEY_Pin (1u<<11)
#define MCU_TRIG_GPIO_Port GPIOB
#define MCU_TRIG_Pin (1u<<5)
#define MCU_BUZZ_GPIO_Port GPIOB
#define MCU_BUZZ_Pin (1u<<15)
#define LASER_EN_GPIO_Port GPIOB
#define LASER_EN_Pin (1u<<12)
#define MCU_RUN_GPIO_Port GPIOB
#define MCU_RUN_Pin (1u<<13)
#endif
