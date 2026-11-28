/*
 * USART2 文本终端、命令参数及遥测。不直接驱动电机或声光输出。
 * main 调用初始化和轮询，ISR 只收发字节。观察丢包计数和返回的错误原因。
 */
#include "debug.h"
#include "app.h"
#include "main.h"
#include "usart.h"
#include <ctype.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

static uint8_t rx_ring[CAR_UART_RX_CAPACITY], tx_ring[CAR_UART_TX_CAPACITY], rx_byte;
static volatile uint16_t rx_head, rx_tail, tx_tail, tx_inflight;
static uint16_t tx_head;
static volatile bool rx_overflow, user_abort;
static unsigned tx_dropped;
static char line[CAR_UART_LINE_SIZE];
static unsigned line_length;
static bool discard_line, streaming;
static uint32_t last_stream_ms, last_scan, last_transitions;

static uint16_t Advance(uint16_t index, unsigned length, unsigned size)
{
    return (uint16_t)((index + length) % size);
}

static void Queue(const char *format, ...)
{
    char message[256];
    va_list args;
    va_start(args,format);
    int length = vsnprintf(message,sizeof message,format,args);
    va_end(args);
    unsigned free_space = (tx_tail + CAR_UART_TX_CAPACITY - tx_head - 1u) % CAR_UART_TX_CAPACITY;
    if (length < 0 || (unsigned)length >= sizeof message || (unsigned)length > free_space) {
        ++tx_dropped;
        return;
    }
    for (int i = 0; i < length; ++i) {
        tx_ring[tx_head] = (uint8_t)message[i];
        tx_head = Advance(tx_head,1u,CAR_UART_TX_CAPACITY);
    }
}

static void StartTransmit(void)
{
    uint16_t tail = tx_tail;
    if (tx_inflight != 0u || tail == tx_head) {
        return;
    }
    tx_inflight = (uint16_t)(tx_head > tail ? (unsigned)tx_head-tail : CAR_UART_TX_CAPACITY-tail);
    if (HAL_UART_Transmit_IT(&huart2,&tx_ring[tail],tx_inflight) != HAL_OK) {
        tx_inflight = 0;
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart->Instance != USART2) {
        return;
    }
    uint16_t next = Advance(rx_head,1u,CAR_UART_RX_CAPACITY);
    if (rx_byte == 3u) {
        user_abort = true;
    } else if (next == rx_tail) {
        rx_overflow = true;
    } else {
        rx_ring[rx_head] = rx_byte;
        rx_head = next;
    }
    (void)HAL_UART_Receive_IT(uart,&rx_byte,1u);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart->Instance == USART2) {
        tx_tail = Advance(tx_tail,tx_inflight,CAR_UART_TX_CAPACITY);
        tx_inflight = 0;
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (uart->Instance == USART2) {
        rx_overflow = true;
        (void)HAL_UART_Receive_IT(uart,&rx_byte,1u);
    }
}

static bool ReadNumber(const char *word, float *value)
{
    float result = 0, place = 0.1f;
    unsigned digits = 0;
    bool decimal = false;
    float sign = *word == '-' ? -1.0f : 1.0f;
    if (*word == '-' || *word == '+') {
        ++word;
    }
    for (; *word != 0; ++word) {
        if (*word == '.' && !decimal) {
            decimal = true;
        } else if (*word < '0' || *word > '9' || ++digits > 9u) {
            return false;
        } else if (decimal) {
            result += (float)(*word-'0') * place;
            place *= 0.1f;
        } else {
            result = result * 10.0f + (float)(*word-'0');
        }
    }
    *value = result * sign;
    return digits != 0u;
}

static int Rounded(float value)
{
    return (int)lroundf(value);
}

static const char *Bits(uint8_t value)
{
    static char text[9];
    for (unsigned i = 0; i < 8; ++i) {
        text[i] = (value & (1u << i)) != 0 ? '1' : '0';
    }
    return text;
}

static void Status(void)
{
    const CarStatus *car = App_Status();
    const MotorStatus *motor = Motor_Read();
    Queue("OK state=%s reason=%s transitions=%lu mode=%s run_en=%u run_request=%u stopped=%u laser=%u debug_armed=%u\r\n",
          App_StateName(car->state),App_ReasonName(car->reason),(unsigned long)car->transitions,
          car->mode == DIGITAL_PD ? "DIGITAL_PD" : "ANALOG_DIRECT",
          car->hardware_start,motor->run_request,Motor_IsStopped(),car->optical_on,car->debug_armed);
}

static void Ir(void)
{
    const IrReading *ir = Infrared_Read();
    Queue("OK ir=%s raw=%u ir_state=%s error_x100=%d turn_mv=%u analog_valid=%u\r\n",
          Bits(ir->black),ir->raw,Infrared_StateName(ir->state),Rounded(ir->error*100),ir->turn_mv,ir->turn_valid);
}

static void Range(void)
{
    uint32_t now = HAL_GetTick();
    RangeReading range = Ultrasonic_Read(now);
    Queue("OK range=%s mm=%u us=%lu angle=%d seq=%lu age_ms=%lu\r\n",Ultrasonic_StateName(range.state),
          range.distance_mm,(unsigned long)range.pulse_us,range.angle_deg,
          (unsigned long)range.sequence,(unsigned long)(range.sequence != 0u ? now-range.updated_ms : 0u));
}

static void Encoder(void)
{
    const MotorStatus *motor = Motor_Read();
    Queue("OK left_count=%ld right_count=%ld left_mm_s=%d right_mm_s=%d x_mm=%d y_mm=%d heading_mrad=%d encoder_ok=%u\r\n",
          (long)motor->left_counts,(long)motor->right_counts,Rounded(motor->left_mm_s),Rounded(motor->right_mm_s),
          Rounded(motor->pose.x_mm),Rounded(motor->pose.y_mm),Rounded(motor->pose.heading_rad*1000),motor->encoder_ok);
}

static void Params(void)
{
    const CarConfig *conf = App_Config();
    Queue("OK kp_x100=%d kd_x10000=%d speed_pct=%d stop_mm=%u track_mm=%d counts_per_rev=%d analog_center_mv=%u analog_gain_x10000=%d ir_polarity=%u laser_offset_x10=%d\r\n",
          Rounded(conf->kp*100),Rounded(conf->kd*10000),Rounded(conf->speed_percent),conf->stop_distance_mm,
          Rounded(conf->track_mm),Rounded(conf->counts_per_revolution),conf->analog_center_mv,
          Rounded(conf->analog_duty_per_mv*10000),conf->ir_high_is_black,Rounded(conf->laser_offset_deg*10));
}

static void Model(const char *prefix)
{
    const Target *target = App_Target();
    Queue("%s valid=%u x_mm=%d y_mm=%d yaw_mrad=%d inliers=%u error_mm=%d\r\n",prefix,target->model_valid,
          Rounded(target->model.center.x_mm),Rounded(target->model.center.y_mm),Rounded(target->model.yaw_rad*1000),
          target->model.inliers,Rounded(target->model.error_mm));
}

static void TargetStatus(void)
{
    const Target *target = App_Target();
    Queue("OK phase=%s failure=%s face=%u visited=%u emitted=%u dry_run=%u samples=%u\r\n",
          Target_PhaseName(target->phase),Target_FailureName(target->failure),target->face,
          target->visited_mask,target->emitted_mask,target->dry_run,target->count);
}

static bool Same(const char *first, const char *second)
{
    return strcmp(first,second) == 0;
}

static void Reply(bool ok)
{
    Queue(ok ? "OK\r\n" : "ERR unsafe_state_or_out_of_range\r\n");
}

static void Dispatch(char *command)
{
    const char *words[4] = {"","","",""};
    unsigned count = 0;
    while (*command != 0 && count < 4u) {
        while (isspace((unsigned char)*command)) {
            ++command;
        }
        if (*command == 0) {
            break;
        }
        words[count++] = command;
        while (*command != 0 && !isspace((unsigned char)*command)) {
            ++command;
        }
        if (*command != 0) {
            *command++ = 0;
        }
    }

    if (count == 0u) {
        return;
    }
    if (Same(words[0],"stop")) {
        App_Stop();
        Queue("OK stop_latched\r\n");
        return;
    }
    const char *name = words[0], *argument = words[1];
    float first, second;
    if (count == 1u && Same(name,"help")) {
        Queue("OK help status ir range enc fault params stop; debug enter|exit; motor arm|disarm|L R; brake test; servo DEG; scan; set KEY VALUE; mode digital|analog; stream on|off; target status|scan|model|plan\r\n");
    } else if (count == 1u && Same(name,"status")) {
        Status();
    } else if (count == 1u && Same(name,"ir")) {
        Ir();
    } else if (count == 1u && Same(name,"range")) {
        Range();
    } else if (count == 1u && Same(name,"enc")) {
        Encoder();
    } else if (count == 1u && Same(name,"fault")) {
        Queue("OK state=%s reason=%s target=%s tx_dropped=%u\r\n",App_StateName(App_Status()->state),
              App_ReasonName(App_Status()->reason),Target_FailureName(App_Target()->failure),tx_dropped);
    } else if (count == 1u && Same(name,"params")) {
        Params();
    } else if (count == 2u && Same(name,"debug") && (Same(argument,"enter") || Same(argument,"exit"))) {
        Reply(Same(argument,"enter") ? App_DebugEnter() : App_DebugExit());
    } else if (count == 2u && Same(name,"motor") && (Same(argument,"arm") || Same(argument,"disarm"))) {
        Reply(App_DebugArm(Same(argument,"arm")));
    } else if (count == 3u && Same(name,"motor") && ReadNumber(argument,&first) && ReadNumber(words[2],&second)) {
        Reply(App_DebugMotor(first,second));
    } else if (count == 2u && Same(name,"brake") && Same(argument,"test")) {
        Reply(App_DebugBrake());
    } else if (count == 2u && Same(name,"servo") && ReadNumber(argument,&first) && first >= 20 && first <= 160) {
        Reply(App_DebugServo((int16_t)Rounded(first-90)));
    } else if ((count == 1u && Same(name,"scan")) ||
               (count == 2u && Same(name,"target") && Same(argument,"scan"))) {
        if (App_DebugScan()) {
            last_scan = 0;
            Reply(true);
        } else {
            Reply(false);
        }
    } else if (count == 2u && Same(name,"target") && Same(argument,"status")) {
        TargetStatus();
    } else if (count == 2u && Same(name,"target") && Same(argument,"model")) {
        Model("OK");
    } else if (count == 2u && Same(name,"target") && Same(argument,"plan")) {
        const Target *target = App_Target();
        Queue("OK route_count=%u index=%u\r\n",target->route.count,target->route_index);
        for (unsigned i = 0; i < target->route.count; ++i) {
            Point p = target->route.waypoint[i];
            Queue("PLAN i=%u x_mm=%d y_mm=%d\r\n",i,Rounded(p.x_mm),Rounded(p.y_mm));
        }
    } else if (count == 3u && Same(name,"set") && ReadNumber(words[2],&first)) {
        Reply(App_SetParameter(argument,first));
    } else if (count == 2u && Same(name,"mode") && (Same(argument,"digital") || Same(argument,"analog"))) {
        Reply(App_SetMode(Same(argument,"digital") ? DIGITAL_PD : ANALOG_DIRECT));
    } else if (count == 2u && Same(name,"stream") && (Same(argument,"on") || Same(argument,"off"))) {
        streaming = Same(argument,"on");
        Reply(true);
    } else {
        Queue("ERR syntax_or_unknown_command; help lists accepted commands\r\n");
    }
}

static void ReadCommands(void)
{
    if (user_abort || rx_overflow) {
        uint32_t mask = __get_PRIMASK();
        __disable_irq();
        bool abort = user_abort;
        bool overflow = rx_overflow;
        user_abort = rx_overflow = false;
        rx_tail = rx_head;
        __set_PRIMASK(mask);
        line_length = 0;
        discard_line = overflow && !abort;
        if (abort) {
            App_Stop();
            Queue("OK stop_latched\r\n");
        } else {
            Queue("ERR UART overflow or frame error; resend command\r\n");
        }
    }
    for (unsigned i = 0; i < CAR_UART_UPDATE_BUDGET && rx_tail != rx_head; ++i) {
        uint8_t byte = rx_ring[rx_tail];
        rx_tail = Advance(rx_tail,1u,CAR_UART_RX_CAPACITY);
        if (byte == '\r' || byte == '\n') {
            if (!discard_line && line_length != 0u) {
                line[line_length] = 0;
                Dispatch(line);
            }
            line_length = 0;
            discard_line = false;
        } else if (!discard_line) {
            if (line_length < sizeof line-1u && ((byte >= 32 && byte < 127) || byte == '\t')) {
                line[line_length++] = (char)byte;
            } else {
                line_length = 0;
                discard_line = true;
                Queue("ERR UART line too long or invalid character\r\n");
            }
        }
    }
}

static void Stream(uint32_t now)
{
    const Target *target = App_Target();
    const CarStatus *car = App_Status();
    if (target->sample_number != 0u && target->sample.sequence != last_scan) {
        RangeReading sample = target->sample;
        last_scan = sample.sequence;
        Queue("SCAN ms=%lu deg=%d mm=%u state=%s seq=%lu\r\n",(unsigned long)sample.updated_ms,
              sample.angle_deg,sample.distance_mm,Ultrasonic_StateName(sample.state),(unsigned long)sample.sequence);
    }
    if (!Car_Due(now,last_stream_ms,TELEMETRY_PERIOD_MS)) {
        return;
    }
    last_stream_ms = now;
    const IrReading *ir = Infrared_Read();
    const MotorStatus *motor = Motor_Read();
    RangeReading range = Ultrasonic_Read(now);
    Queue("TEL ms=%lu state=%s ir=%s err=%d lp=%d rp=%d lv=%d rv=%d range=%u range_state=%s run=%u laser=%u phase=%s\r\n",
          (unsigned long)now,App_StateName(car->state),Bits(ir->black),Rounded(ir->error*100),
          Rounded(motor->requested.left_percent*10),Rounded(motor->requested.right_percent*10),
          Rounded(motor->left_mm_s),Rounded(motor->right_mm_s),range.distance_mm,
          Ultrasonic_StateName(range.state),motor->run_request,car->optical_on,Target_PhaseName(target->phase));
    if (target->model_valid) {
        Model("MODEL");
    }
}

void Debug_Init(void)
{
    (void)HAL_UART_Receive_IT(&huart2,&rx_byte,1u);
    Queue("OK SmartCar G431 115200 8N1; help\r\n");
}

void Debug_Update(void)
{
    ReadCommands();
    const CarStatus *car = App_Status();
    if (car->transitions != last_transitions) {
        last_transitions = car->transitions;
        Queue("EVENT state=%s reason=%s ms=%lu\r\n",App_StateName(car->state),
              App_ReasonName(car->reason),(unsigned long)car->state_ms);
    }
    if (streaming) {
        Stream(HAL_GetTick());
    }
    StartTransmit();
}
