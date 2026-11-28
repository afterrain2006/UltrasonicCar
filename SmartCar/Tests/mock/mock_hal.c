/* 模拟 HAL 寄存器与回调，供桌面测试驱动。物理引脚及时钟仍由实物测量。 */
#include "main.h"
#include "tim.h"
#include "adc.h"
#include "usart.h"
#include <assert.h>
#include <string.h>

GPIO_TypeDef mock_port_a, mock_port_b;
TIM_TypeDef mock_timer1 = {.ARR=8499}, mock_timer2 = {.ARR=UINT32_MAX};
static TIM_TypeDef timer3 = {.ARR=65535}, timer4 = {.ARR=65535}, timer15 = {.ARR=19999};
TIM_HandleTypeDef htim1 = {.Instance=&mock_timer1}, htim2 = {.Instance=&mock_timer2};
TIM_HandleTypeDef htim3 = {.Instance=&timer3}, htim4 = {.Instance=&timer4}, htim15 = {.Instance=&timer15};
ADC_HandleTypeDef hadc2 = {.value=2048};
uint32_t mock_tick;
unsigned mock_triggers, mock_pwm_starts;
int mock_usart2;
UART_HandleTypeDef huart2 = {.Instance=USART2};
static uint8_t *uart_byte;
static char uart_output[16384];
static size_t uart_length;

uint32_t HAL_GetTick(void) { return mock_tick; }

GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin)
{
    return (port->levels & pin) != 0 ? GPIO_PIN_SET : GPIO_PIN_RESET;
}

void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state)
{
    if (state == GPIO_PIN_SET) {
        port->levels |= pin;
        if (port == MCU_TRIG_GPIO_Port && pin == MCU_TRIG_Pin) {
            ++mock_triggers;
        }
    } else {
        port->levels &= ~pin;
    }
}

HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *timer, uint32_t channel)
{
    (void)channel;
    mock_pwm_starts += timer->Instance == TIM1;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_TIM_Encoder_Start(TIM_HandleTypeDef *timer, uint32_t channel)
{
    (void)timer;
    (void)channel;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_TIM_IC_Start_IT(TIM_HandleTypeDef *timer, uint32_t channel)
{
    (void)timer;
    (void)channel;
    return HAL_OK;
}
uint32_t Mock_TimerCounter(TIM_HandleTypeDef *timer)
{
    if (timer->Instance == TIM2) {
        ++timer->Instance->CNT;
    }
    return timer->Instance->CNT;
}
uint32_t HAL_TIM_ReadCapturedValue(TIM_HandleTypeDef *timer, uint32_t channel)
{
    return timer->Instance->CCR[channel/4u];
}
void Mock_EchoPulse(uint32_t width_us)
{
    htim2.Instance->CCR[0] = htim2.Instance->CNT + 200u;
    htim2.Instance->CCR[1] = htim2.Instance->CCR[0] + width_us;
    htim2.Channel = HAL_TIM_ACTIVE_CHANNEL_1;
    HAL_TIM_IC_CaptureCallback(&htim2);
    htim2.Channel = HAL_TIM_ACTIVE_CHANNEL_2;
    HAL_TIM_IC_CaptureCallback(&htim2);
}
HAL_StatusTypeDef HAL_ADCEx_Calibration_Start(ADC_HandleTypeDef *adc, uint32_t mode)
{
    (void)adc;
    (void)mode;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_ADC_Start(ADC_HandleTypeDef *adc) { adc->ready=true; return HAL_OK; }
HAL_StatusTypeDef HAL_ADC_Stop(ADC_HandleTypeDef *adc) { adc->ready=false; return HAL_OK; }
uint32_t HAL_ADC_GetValue(ADC_HandleTypeDef *adc) { adc->ready=false; return adc->value; }
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *uart, uint8_t *data, uint16_t count)
{
    assert(uart->Instance==USART2 && count==1u);
    uart_byte = data;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *uart, uint8_t *data, uint16_t count)
{
    assert(uart_length+count < sizeof uart_output);
    memcpy(uart_output+uart_length,data,count);
    uart_length += count;
    uart_output[uart_length]=0;
    HAL_UART_TxCpltCallback(uart);
    return HAL_OK;
}
void Mock_UartInput(const char *line)
{
    for (; *line != 0; ++line) {
        *uart_byte = (uint8_t)*line;
        HAL_UART_RxCpltCallback(&huart2);
    }
}
const char *Mock_UartOutput(void) { return uart_output; }
