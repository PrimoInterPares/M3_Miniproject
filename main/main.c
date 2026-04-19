#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <driver/ledc.h>
#include <esp_adc/adc_oneshot.h>
#include <esp_adc/adc_cali.h>
#include <esp_adc/adc_cali_scheme.h>
#include <esp_log.h>

#define ADC_CHANNEL         ADC_CHANNEL_8   
#define ADC_UNIT            ADC_UNIT_1
#define ADC_ATTEN           ADC_ATTEN_DB_12
#define ADC_BITWIDTH        ADC_BITWIDTH_12

#define SERVO_PIN           14
#define SERVO_FREQ          50
#define SERVO_PERIOD_US     (1000000 / SERVO_FREQ)
#define SERVO_RESOLUTION    LEDC_TIMER_12_BIT
#define SERVO_MAX_DUTY      ((1 << SERVO_RESOLUTION) - 1) 
#define SERVO_UNIT          LEDC_TIMER_0
#define SERVO_CHANNEL       LEDC_CHANNEL_0

#define SUPERLOOP_DELAY     50 
#define SMA_WINDOW_SIZE     10 

static const char *TAG = "Mini Project";

static const int SERVO_MIN_DEG = 10;
static const int SERVO_MAX_DEG = 170;

static const int SERVO_MIN_US = 500;
static const int SERVO_MAX_US = 2500;

static const int LIGHT_MIN_MV = 50;
static const int LIGHT_MAX_MV = 3000;

adc_oneshot_unit_handle_t adc_handle;
adc_cali_handle_t cali_handle;

static void ldr_init(void)
{
    adc_oneshot_unit_init_cfg_t unit_config = {
        .unit_id = ADC_UNIT,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_config, &adc_handle));

    adc_oneshot_chan_cfg_t channel_config = {
        .atten = ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc_handle, ADC_CHANNEL, &channel_config));

    adc_cali_curve_fitting_config_t cfg = {
        .unit_id = ADC_UNIT,
        .chan = ADC_CHANNEL,
        .atten = ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH,
    };
    ESP_ERROR_CHECK(adc_cali_create_scheme_curve_fitting(&cfg, &cali_handle));
    
    ESP_LOGI(TAG, "LDR ADC Initialized");
}

static void servo_init(void)
{
    ledc_timer_config_t timer_config = {
        .speed_mode       = LEDC_LOW_SPEED_MODE,
        .timer_num        = SERVO_UNIT,
        .duty_resolution  = SERVO_RESOLUTION,
        .freq_hz          = SERVO_FREQ,
        .clk_cfg          = LEDC_AUTO_CLK
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer_config));

    ledc_channel_config_t channel_config = {
        .speed_mode     = LEDC_LOW_SPEED_MODE,
        .channel        = SERVO_CHANNEL,
        .timer_sel      = SERVO_UNIT,
        .intr_type      = LEDC_INTR_DISABLE,
        .gpio_num       = SERVO_PIN,
        .duty           = 0
    };
    ESP_ERROR_CHECK(ledc_channel_config(&channel_config));
    
    ESP_LOGI(TAG, "Servo PWM Initialized");
}

static int val_clamp(int value, int val_min, int val_max)
{
    if (value < val_min) return val_min;
    if (value > val_max) return val_max;
    return value;
}

static int mad_map(int value, int in_min, int in_max, int out_min, int out_max)
{
    if (in_min == in_max) return out_max;
    value = val_clamp(value, in_min, in_max);
    return out_min + (value - in_min) * (out_max - out_min) / (in_max - in_min);
}

static int get_sma_filtered_mv(int new_mv)
{
    static int buffer[SMA_WINDOW_SIZE] = {0};
    static int index = 0;
    static long sum = 0;
    static bool filled = false;

    sum -= buffer[index];
    buffer[index] = new_mv;
    sum += new_mv;
    
    index++;
    if (index >= SMA_WINDOW_SIZE) {
        index = 0;
        filled = true;
    }

    return filled ? (sum / SMA_WINDOW_SIZE) : (sum / (index == 0 ? 1 : index));
}

static void servo_set_angle(int target_deg)
{
    target_deg = val_clamp(target_deg, SERVO_MIN_DEG, SERVO_MAX_DEG);
    
    int val_us = mad_map(target_deg, SERVO_MIN_DEG, SERVO_MAX_DEG, SERVO_MIN_US, SERVO_MAX_US);
    uint32_t duty = (val_us * SERVO_MAX_DUTY) / SERVO_PERIOD_US;

    ESP_ERROR_CHECK(ledc_set_duty(LEDC_LOW_SPEED_MODE, SERVO_CHANNEL, duty));
    ESP_ERROR_CHECK(ledc_update_duty(LEDC_LOW_SPEED_MODE, SERVO_CHANNEL));
}

void app_main(void)
{
    ldr_init();
    servo_init();

    int raw_adc;
    int raw_mv;

    while(1)
    {
        ESP_ERROR_CHECK(adc_oneshot_read(adc_handle, ADC_CHANNEL, &raw_adc));
        ESP_ERROR_CHECK(adc_cali_raw_to_voltage(cali_handle, raw_adc, &raw_mv));

        int filtered_mv = get_sma_filtered_mv(raw_mv);

        int target_angle = mad_map(filtered_mv, LIGHT_MIN_MV, LIGHT_MAX_MV, SERVO_MIN_DEG, SERVO_MAX_DEG);

        servo_set_angle(target_angle);

        ESP_LOGI(TAG, "ADC: %d | Raw mV: %d | Filtered mV: %d | Angle: %d",
                 raw_adc, raw_mv, filtered_mv, target_angle);

        vTaskDelay(pdMS_TO_TICKS(SUPERLOOP_DELAY));
    }
}