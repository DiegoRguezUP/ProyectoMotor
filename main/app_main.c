#include <stdio.h>
#include <math.h>
#include <inttypes.h>

#include "esp_attr.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/gpio.h"
#include "driver/uart.h"
#include "driver/ledc.h"
#include "esp_log.h"
#include "soc/gpio_struct.h"

#include "sine_lut.h"

#define TAG "MOTOR_UART"

// =====================================================
//                 CONFIG SPWM
// =====================================================
#define PWM_FREQ       20000.0f   // 20 kHz (interrupt/task rate)
#define OUT_FREQ       73.0f      // Hz base (tu valor actual)
#define DEAD_TIME      0.05f
#define RES_BITS       10
#define MAX_DUTY       ((1<<RES_BITS) - 1)
#define COMPENSATOR    1.50f
#define MAX_FREQ       100.0f

// Pines SPWM (salidas trifásicas)
#define GPIO_AH   33
#define GPIO_AL   19
#define GPIO_BH   25
#define GPIO_BL   18
#define GPIO_CH   26
#define GPIO_CL    5

// ================== Pins ==================
#define PIN_ENC_A      GPIO_NUM_4
#define PIN_ENC_B      GPIO_NUM_16
#define PIN_PWM        GPIO_NUM_13

// ================== UART ===================
#define UART_PORT      UART_NUM_0
#define UART_BAUD      115200

// ================== Encoder ===================
#define PULSES_PER_REV  199
#define SAMPLE_MS       10
#define ALPHA           0.1f

// ================== Scaling ===================
#define RPM_MAX         10000.0

// ================== Globals ===================
// SPWM phases
static float idxA = 0, idxB = 0, idxC = 0;
static float shift = 0;
static volatile long g_pulse_count = 0;
static volatile uint8_t old_AB = 0;
static const int8_t QEM[16] = {0,-1,1,0,1,0,0,-1,-1,0,0,1,0,1,-1,0};
static uint8_t  g_pwm_cmd  = 0;
static uint16_t g_rpm_ref  = 0;     // NEW: stores the reference received from Simulink

static portMUX_TYPE spinlock = portMUX_INITIALIZER_UNLOCKED;

// =====================================================
//                 HELPERS SPWM
// =====================================================

static inline float wrap(float x)
{
    int k = (int)(x + 0.5f);
    if (k >= LUT_SIZE) return x - LUT_SIZE;
    if (k < 0)         return x + LUT_SIZE;
    return x;
}

static inline float lutf(float phase)
{
    return ((float)sine_LUT[(int)(phase + 0.5f)]) / 100.0f;
}

static inline uint32_t duty_to_ticks(float d)
{
    if (d <= 0) return 0;
    if (d >= 1) return MAX_DUTY;
    return (uint32_t)(d * MAX_DUTY);
}

// ================== Encoder ISR ===================
static void IRAM_ATTR encoder_isr(void *arg)
{
    uint32_t gpio_in = GPIO.in;
    old_AB <<= 2;
    uint8_t state_A = (gpio_in >> PIN_ENC_A) & 1;
    uint8_t state_B = (gpio_in >> PIN_ENC_B) & 1;
    uint8_t new_AB = (state_A << 1) | state_B;
    old_AB |= new_AB;
    g_pulse_count += QEM[old_AB & 0x0F];
}

// ================== UART INIT ===================
static void uart_init(void)
{
    const uart_config_t cfg = {
        .baud_rate = UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
    };
    uart_param_config(UART_PORT, &cfg);
    uart_driver_install(UART_PORT, 256, 256, 0, NULL, 0);
}

// ================== SPWM INIT ===================
static void spwm_init(void)
{
    // -------- init LUT + fases --------
    init_sine_lut();

    idxA = 0;
    idxB = LUT_SIZE / 3.0f;
    idxC = 2 * LUT_SIZE / 3.0f;

    shift = (LUT_SIZE * OUT_FREQ * COMPENSATOR) / PWM_FREQ;

    // -------- LEDC timer SPWM --------
    ledc_timer_config_t tcfg = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .timer_num  = LEDC_TIMER_0,
        .duty_resolution = RES_BITS,
        .freq_hz = (int)PWM_FREQ,
        .clk_cfg = LEDC_AUTO_CLK
    };
    ESP_ERROR_CHECK( ledc_timer_config(&tcfg) );
    ESP_ERROR_CHECK( ledc_fade_func_install(0) );

    // -------- LEDC channels 0..5 --------
    int gpios[6] = {GPIO_AH, GPIO_AL, GPIO_BH, GPIO_BL, GPIO_CH, GPIO_CL};

    for (int i = 0; i < 6; i++) {
        ledc_channel_config_t cfg = {
            .gpio_num = gpios[i],
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel = i,
            .timer_sel = LEDC_TIMER_0,
            .duty = 0,
            .hpoint = 0,
            .flags.output_invert = 0
        };
        ESP_ERROR_CHECK(ledc_channel_config(&cfg));
    }
}

// ================== Encoder INIT ===================
static void encoder_init(void)
{
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << PIN_ENC_A) | (1ULL << PIN_ENC_B),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_ANYEDGE
    };
    gpio_config(&io_conf);

    old_AB = ((gpio_get_level(PIN_ENC_A) << 1) | gpio_get_level(PIN_ENC_B));

    gpio_install_isr_service(0);
    gpio_isr_handler_add(PIN_ENC_A, encoder_isr, NULL);
    gpio_isr_handler_add(PIN_ENC_B, encoder_isr, NULL);
}

// =====================================================
//          TASK 1: SPWM @ 20kHz
// =====================================================
void spwm_task(void *arg)
{
    float phase[6];
    float dutyf[6];
    uint32_t ticks[6];
    uint32_t ticks_dt[6];

    const float D = DEAD_TIME;
    const int64_t PERIOD_US = 50;

    int64_t next_time = esp_timer_get_time() + PERIOD_US;

    while (1)
    {
        int64_t now = esp_timer_get_time();
        int64_t remaining = next_time - now;

        if (remaining > 0) {
            // Espera SOLO lo necesario (bloquea core 1, no mata UART en core 0)
            esp_rom_delay_us((uint32_t)remaining);
        }

        // avanza la marca ideal (evita drift)
        next_time += PERIOD_US;

        // -------- actualizar fases --------
        idxA = wrap(idxA + shift);
        idxB = wrap(idxB + shift);
        idxC = wrap(idxC + shift);

        phase[0] = wrap(idxA);
        phase[1] = wrap(idxA + LUT_SIZE/2);
        phase[2] = wrap(idxB);
        phase[3] = wrap(idxB + LUT_SIZE/2);
        phase[4] = wrap(idxC);
        phase[5] = wrap(idxC + LUT_SIZE/2);

        for (int i = 0; i < 6; i++) {
            dutyf[i]   = lutf(phase[i]);
            ticks[i]   = duty_to_ticks(dutyf[i]);
            ticks_dt[i]= duty_to_ticks(dutyf[i] - D/2.0f);
        }

        ledc_set_duty_and_update(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, ticks_dt[0], 0);
        ledc_set_duty_and_update(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, ticks_dt[1], ticks[0]);

        ledc_set_duty_and_update(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_2, ticks_dt[2], 0);
        ledc_set_duty_and_update(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_3, ticks_dt[3], ticks[2]);

        ledc_set_duty_and_update(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_4, ticks_dt[4], 0);
        ledc_set_duty_and_update(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_5, ticks_dt[5], ticks[4]);
    }
}

// =====================================================
//          TASK 2: UART RX
// =====================================================
// Expect exactly 2x uint16 in this order: [rpm_ref, control_freq]
static void uart_rx_task(void *arg)
{
    uint16_t rx_buf[2];  // rx_buf[0]=rpm_ref, rx_buf[1]=pwm_raw
    while (1) {
        int len = uart_read_bytes(UART_PORT, (uint8_t *)rx_buf, sizeof(rx_buf), pdMS_TO_TICKS(20));
        if (len == sizeof(rx_buf)) {
            g_rpm_ref = rx_buf[0];         // first word = rpm_ref

            uint16_t raw_freq = rx_buf[1];  // second word = control_freq (0 - MAX_FREQ)
            double control_freq = (double)raw_freq;

            shift = (LUT_SIZE * control_freq * COMPENSATOR) / PWM_FREQ;
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

// =====================================================
//          TASK 3: UART TX
// =====================================================
/*
static void uart_tx_task(void *arg)
{
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(SAMPLE_MS));

        uint16_t tx_buf[2];

        //taskENTER_CRITICAL(&spinlock);
        tx_buf[0] = g_rpm_ref;  // rpm medida
        tx_buf[1] = g_rpm_ref;   // rpm referencia (eco)
        //taskEXIT_CRITICAL(&spinlock);

        // 4 bytes de una sola vez -> evita desalineación
        uart_write_bytes(UART_PORT, (const char *)tx_buf, sizeof(tx_buf));
    }
}
*/

static void uart_tx_task(void *arg)
{
    const double Ts = SAMPLE_MS / 1000.0;
    double rpm_filt = 0.0;

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(SAMPLE_MS));

        long pulses;
        taskENTER_CRITICAL(&spinlock);
        pulses = g_pulse_count;
        g_pulse_count = 0;
        taskEXIT_CRITICAL(&spinlock);

        double cycles = (double)pulses / 8.0;
        double revolutions = cycles / (double)PULSES_PER_REV;
        double rpm = fabs((revolutions / Ts) * 60.0);

        if (rpm > RPM_MAX) rpm = RPM_MAX;

        rpm_filt = (ALPHA * rpm) + ((1.0 - ALPHA) * rpm_filt);

        uint16_t rpm_val = (uint16_t)rpm_filt;
        uart_write_bytes(UART_PORT, (const char *)&rpm_val, sizeof(uint16_t));
        uart_write_bytes(UART_PORT, (const char *)&g_rpm_ref, sizeof(uint16_t)); // Just for debugging
    }
}
// ================== MAIN ===================
void app_main(void)
{
    esp_log_level_set("*", ESP_LOG_WARN);
    uart_init();
    encoder_init();
    spwm_init();

    xTaskCreatePinnedToCore(uart_rx_task, "uart_rx_task", 2048, NULL, 5, NULL, 0);
    xTaskCreatePinnedToCore(uart_tx_task, "uart_tx_task", 4096, NULL, 5, NULL, 0);
    xTaskCreatePinnedToCore(spwm_task,    "spwm_task",    4096, NULL, 5, NULL, 1);

}