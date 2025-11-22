#include <stdio.h>
#include <math.h>
#include <inttypes.h>
#include "esp_attr.h"
#include "driver/ledc.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sine_lut.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"


// =============================
//  DECLARACIÓN FUNCIÓN OCULTA
// =============================
esp_err_t ledc_set_duty_and_update(
    ledc_mode_t speed_mode,
    ledc_channel_t channel,
    uint32_t duty,
    uint32_t hpoint);

// =============================
//  CONFIG
// =============================
#define PWM_FREQ       20000.0f   // 20 kHz
#define OUT_FREQ       73.0f      // Hz
#define DEAD_TIME      0.05f
#define RES_BITS       10
#define MAX_DUTY       ((1<<RES_BITS) - 1)
#define COMPENSATOR    1.50f

// Pines
#define GPIO_AH   33
#define GPIO_AL   19
#define GPIO_BH   25
#define GPIO_BL   18
#define GPIO_CH   26
#define GPIO_CL    5

// Fases trifásicas
static float idxA = 0, idxB = 0, idxC = 0;
static float shift;


// ----------- WRAP -----------
static inline float wrap(float x)
{
    int k = (int)(x + 0.5f);
    if (k >= LUT_SIZE) return x - LUT_SIZE;
    if (k < 0)         return x + LUT_SIZE;
    return x;
}

// ----------- LUT NORMALIZADA -----------
static inline float lutf(float phase)
{
    return ((float)sine_LUT[(int)(phase + 0.5f)]) / 100.0f;
}

// ----------- DUTY → TICKS -----------
static inline uint32_t duty_to_ticks(float d)
{
    if (d <= 0) return 0;
    if (d >= 1) return MAX_DUTY;
    return (uint32_t)(d * MAX_DUTY);
}


// ==================================
//           TASK SPWM
// ==================================
void spwm_task(void *arg)
{
    // ===== Prealocar memoria fuera del while =====
    float phase[6];
    float dutyf[6];
    uint32_t ticks[6];
    uint32_t ticks_dt[6];

    const float D = DEAD_TIME;

    int64_t t0 = esp_timer_get_time();

    while (1)
    {
        //--------------------------------------------
        //   ACTUALIZAR FASES
        //--------------------------------------------
        idxA = wrap(idxA + shift);
        idxB = wrap(idxB + shift);
        idxC = wrap(idxC + shift);

        phase[0] = wrap(idxA);
        phase[1] = wrap(idxA + LUT_SIZE/2);
        phase[2] = wrap(idxB);
        phase[3] = wrap(idxB + LUT_SIZE/2);
        phase[4] = wrap(idxC);
        phase[5] = wrap(idxC + LUT_SIZE/2);

        //--------------------------------------------
        //   CONVERTIR A TICKS
        //--------------------------------------------
        for (int i = 0; i < 6; i++) {
            dutyf[i] = lutf(phase[i]);
            ticks[i]    = duty_to_ticks(dutyf[i]);
            ticks_dt[i] = duty_to_ticks(dutyf[i] - D/2.0f);
        }

        //--------------------------------------------
        //   ACTUALIZAR PWM
        //--------------------------------------------
        ledc_set_duty_and_update(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, ticks_dt[0], 0);
        ledc_set_duty_and_update(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, ticks_dt[1], ticks[0]);

        ledc_set_duty_and_update(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_2, ticks_dt[2], 0);
        ledc_set_duty_and_update(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_3, ticks_dt[3], ticks[2]);

        ledc_set_duty_and_update(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_4, ticks_dt[4], 0);
        ledc_set_duty_and_update(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_5, ticks_dt[5], ticks[4]);

        //--------------------------------------------
        //   CONTROL DE TIEMPO
        //--------------------------------------------
        int64_t t1 = esp_timer_get_time();
        int64_t elapsed = t1 - t0;
        int64_t remaining = 50 - elapsed;

        if (remaining > 0)
            esp_rom_delay_us(remaining);

        t0 = esp_timer_get_time();
    }
}


// =============================
//  MAIN
// =============================
void app_main(void)
{
    init_sine_lut();

    idxA = 0;
    idxB = LUT_SIZE / 3.0f;
    idxC = 2 * LUT_SIZE / 3.0f;

    shift = (LUT_SIZE * OUT_FREQ * COMPENSATOR) / PWM_FREQ;

    // TIMER LEDC
    ledc_timer_config_t tcfg = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .timer_num  = LEDC_TIMER_0,
        .duty_resolution = RES_BITS,
        .freq_hz = (int)PWM_FREQ,
        .clk_cfg = LEDC_AUTO_CLK
    };
    ESP_ERROR_CHECK( ledc_timer_config(&tcfg) );
    ESP_ERROR_CHECK( ledc_fade_func_install(0) );

    //printf("REAL LEDC FREQ = %u Hz\n", ledc_get_freq(LEDC_LOW_SPEED_MODE, LEDC_TIMER_0));

    // CANALES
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

    xTaskCreatePinnedToCore(spwm_task, "spwm", 4096, NULL, 5, NULL, 0);

    printf("SPWM trifásico corriendo.\n");
}
