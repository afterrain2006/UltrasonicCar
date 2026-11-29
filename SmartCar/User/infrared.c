/*
 * 读取八路数字红外和 ADC2 的 TURN_CTL，解释黑线形状。此处不算电机命令。
 * app 触发采样，循迹读取结果。用 SWD 观察 raw、black、state 和 turn_mv。
 */
#include "infrared.h"
#include "main.h"
#include "adc.h"

static struct { GPIO_TypeDef *port; uint16_t pin; } const inputs[] = {
    {L1_GPIO_Port,L1_Pin}, {L2_GPIO_Port,L2_Pin}, {L3_GPIO_Port,L3_Pin}, {L4_GPIO_Port,L4_Pin},
    {R4_GPIO_Port,R4_Pin}, {R3_GPIO_Port,R3_Pin}, {R2_GPIO_Port,R2_Pin}, {R1_GPIO_Port,R1_Pin}
};
static const CarConfig *settings;
static IrReading reading = {.state = IR_FAULT};
static bool adc_ready, conversion_started;
static uint32_t last_sample_ms, adc_start_ms;

IrReading Infrared_Decode(uint8_t raw, const CarConfig *config)
{
    static const int weights[] = {-7,-5,-3,-1,1,3,5,7};
    IrReading result = {.raw = raw, .state = IR_FAULT};
    uint8_t seen = 0;
    int weight_sum = 0;
    unsigned count = 0, regions = 0;
    bool previous_black = false;
    for (unsigned i = 0; i < 8; ++i) {
        uint8_t physical = config->ir_order[i];
        if (physical >= 8 || (seen & (1u << physical)) != 0) {
            return result;
        }
        unsigned mask = 1u << physical;
        seen |= (uint8_t)mask;
        bool black = (raw & mask) == (config->ir_high_is_black & mask);
        if (black) {
            result.black |= (uint8_t)(1u << i);
            ++count;
            weight_sum += weights[i];
            if (!previous_black) {
                /* 相邻黑点属于同一区域。只有从白到黑才计入一个新区域。 */
                ++regions;
            }
        }
        previous_black = black;
    }
    if (count == 0) {
        result.state = IR_LOST;
    } else if (count == 8) {
        result.state = IR_ALL_BLACK;
    } else if (regions > 1) {
        result.state = IR_MULTIPLE;
    } else {
        result.state = IR_NORMAL;
        result.error = (float)weight_sum / (float)count;
    }
    return result;
}

void Infrared_Init(const CarConfig *config)
{
    settings = config;
    adc_ready = HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED) == HAL_OK;
}

/* 用 EOC 标志读取结果，采样不等待 ADC。旧结果只在本轮转换仍在正常进行时保留。 */
void Infrared_Update(uint32_t now_ms)
{
    if (conversion_started && __HAL_ADC_GET_FLAG(&hadc2, ADC_FLAG_EOC)) {
        /* 12 位 ADC 的满量程码值为 4095，按参考电压换算毫伏并取最接近的整数。 */
        uint32_t adc_counts = HAL_ADC_GetValue(&hadc2);
        reading.turn_mv = (uint16_t)((adc_counts * CAR_ADC_REFERENCE_MV + 2047u) / 4095u);
        reading.turn_valid = true;
        conversion_started = false;
    } else if (conversion_started && now_ms - adc_start_ms >= 2u) {
        (void)HAL_ADC_Stop(&hadc2);
        conversion_started = false;
        reading.turn_valid = false;
    }
    if (now_ms - last_sample_ms < IR_PERIOD_MS) {
        return;
    }
    last_sample_ms = now_ms;
    uint8_t raw = 0;
    for (unsigned i = 0; i < 8; ++i) {
        if (HAL_GPIO_ReadPin(inputs[i].port, inputs[i].pin) == GPIO_PIN_SET) {
            raw |= (uint8_t)(1u << i);
        }
    }
    IrReading digital = Infrared_Decode(raw, settings);
    digital.turn_mv = reading.turn_mv;
    digital.turn_valid = reading.turn_valid;
    reading = digital;
    if (adc_ready && !conversion_started) {
        conversion_started = HAL_ADC_Start(&hadc2) == HAL_OK;
        adc_start_ms = now_ms;
        if (!conversion_started) {
            reading.turn_valid = false;
        }
    }
}

const IrReading *Infrared_Read(void)
{
    return &reading;
}
