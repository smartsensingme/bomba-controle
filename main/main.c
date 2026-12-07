/**
 * @file main.c
 * @brief Malha de controle de nivel em tempo real (ESP32-S3-SUPERMINI / ESP-IDF v6.0).
 *
 * Fase 4: Malha fechada PI (embedded_pidr) e telemetria completa de 20 s no Core 0.
 */

#include <math.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/usb_serial_jtag.h"
#include "embedded_pidr.h"
#include "engine_driver.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_continuous.h"
#include "esp_attr.h"
#include "esp_chip_info.h"
#include "esp_clk_tree.h"
#include "esp_err.h"
#include "esp_idf_version.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "sdkconfig.h"
#include "soc/apb_saradc_struct.h"
#include "soc/soc_caps.h"

/* ============================================================================
 * PARAMETROS DE SINTONIA E CONFIGURACAO DA MALHA (EDITAR AQUI PARA SINTONIA)
 * ============================================================================ */

/* Ganhos do controlador PI (embedded_pidr) */
#define APP_CONTROL_KP                  50.0f   /* Ganho proporcional [%/V] */
#define APP_CONTROL_KI                  12.0f   /* Ganho integral [%/(V s)] */
#define APP_CONTROL_AW_TRACKING_S       1.0f    /* Tempo de tracking do anti-windup [s] */
#define APP_CONTROL_OUTPUT_MIN         -100.0f  /* Limite inferior da MV [%] */
#define APP_CONTROL_OUTPUT_MAX          100.0f  /* Limite superior da MV [%] */

/* Conversao linear do sensor de nivel: V_s = PAR_A * V_adc_s + PAR_B */
#define PAR_A                           1.0f
#define PAR_B                           0.0f

/* Conversao linear da referencia (potenciometro): V_ref = PAR_C * V_adc_ref + PAR_D */
#define PAR_C                           1.0f
#define PAR_D                           0.0f

/* Filtro passa-baixas IIR de 1a ordem aplicado apos a LUT de calibracao do ADC */
#define ADC_FILTER_FC_HZ                20.0f   /* Frequencia de corte [Hz] */

/* APB a 80 MHz / (199 + 0/1 + 1) / (2 * 100) = 2000 conversoes/s.
 * Ao mudar a taxa por frame, ajustar os divisores junto com APP_CONTROL_SAMPLE_RATE_HZ.
 * A taxa nominal serve para a validacao da API; os registradores definem a taxa final. */
#define APP_CONTROL_SAMPLE_RATE_HZ      1000.0f
#define ADC_NOMINAL_CONVERSION_HZ       20000U
#define ADC_CLOCK_SELECT_APB            2U
#define ADC_CLOCK_DIV_NUM               199U
#define ADC_CLOCK_DIV_A                 0U
#define ADC_CLOCK_DIV_B                 1U
#define ADC_TIMER_TARGET                100U
#define ADC_CHANNEL_COUNT               2U
#define ADC_FRAME_BYTES                 (ADC_CHANNEL_COUNT * SOC_ADC_DIGI_RESULT_BYTES)
#define ADC_POOL_FRAMES                 20U
#define ADC_LUT_SIZE                    (1U << SOC_ADC_DIGI_MAX_BITWIDTH)
#define ADC_ATTENUATION                 ADC_ATTEN_DB_12

/* Modo Demo (HIL: planta digital de 1a ordem -> LEDC 12 bits em GPIO7 -> RC -> GPIO1) */
#define DEMO_MODE                       1       /* 1 = ativo, 0 = planta real */

/* Parametros da planta digital de 1a ordem do Modo Demo */
#define DEMO_PLANT_TAU_S                5.0f    /* Constante de tempo tau [s] */
#define DEMO_PLANT_Y0_V                 1.5f    /* Ponto de equilibrio em u = 0 [V] */
#define DEMO_PLANT_GAIN_V_PER_PCT       0.015f  /* Ganho estatico K [V/%] */
#define DEMO_PLANT_Y_MIN_V              0.0f    /* Saturacao fisica inferior [V] */
#define DEMO_PLANT_Y_MAX_V              3.0f    /* Saturacao fisica superior [V] */
#define DEMO_PLANT_VDD_V                3.3f    /* Tensao de referencia do PWM [V] */
#define DEMO_PLANT_PWM_FREQ_HZ          19500U  /* Frequencia do PWM LEDC 12 bits [Hz] */

/* ============================================================================
 * MAPEAMENTO DE PINOS (ESP32-S3-SUPERMINI)
 * ============================================================================ */
#define PIN_ADC_LEVEL_GPIO              1       /* ADC1_CH0: Sensor de nivel (V_s) */
#define PIN_ADC_REF_GPIO                2       /* ADC1_CH1: Potenciometro (V_ref) */
#define ADC_LEVEL_CHANNEL               ADC_CHANNEL_0
#define ADC_REF_CHANNEL                 ADC_CHANNEL_1
#define PIN_ENGINE_RPWM_GPIO            CONFIG_ENGINE_PIN_RPWM   /* GPIO4: RPWM (+) */
#define PIN_ENGINE_LPWM_GPIO            CONFIG_ENGINE_PIN_LPWM   /* GPIO5: LPWM (-) */
#define PIN_ENGINE_ENABLE_GPIO          CONFIG_ENGINE_PIN_ENABLE /* GPIO6: R_EN + L_EN */
#define DEMO_PLANT_PWM_GPIO             7       /* LEDC PWM 12 bits (Modo Demo) */

/* Telemetria no Core 0 */
#define APP_TELEMETRY_PERIOD_MS         20000U  /* Cadencia dos relatorios [ms] */
#define OPEN_LOOP_STEP_PCT              50
#define OPEN_LOOP_STEP_DURATION_US      25000000LL
#define OPEN_LOOP_NO_REQUEST            101     /* Outside the signed percent range */
#define CLOSED_LOOP_REQUEST             102
#define DEMO_PLANT_PWM_MAX_DUTY          4095U

#if CONFIG_ENGINE_CURRENT_SENSE_ENABLE
#error "O ADC1 esta reservado a aquisicao da malha"
#endif

static const char *TAG = "bomba_ctrl";
static float adc_cali_lut[ADC_LUT_SIZE];
static TaskHandle_t telemetry_task_handle;
static QueueHandle_t step_reports;
static atomic_int open_loop_request = OPEN_LOOP_NO_REQUEST;
static pidr_model_t pi_model;
static pidr_controller_t pi_controller;
static struct engine_config engine = {
    .pin_fwd = PIN_ENGINE_RPWM_GPIO,
    .pin_rev = PIN_ENGINE_LPWM_GPIO,
    .pin_enable = PIN_ENGINE_ENABLE_GPIO,
    .pwm_freq_hz = CONFIG_ENGINE_PWM_FREQ_HZ,
    .direction_dead_time_us = CONFIG_ENGINE_DIRECTION_DEAD_TIME_US,
};
/* The overflow ISR and its reader run on Core 1. Only the ISR writes. */
static volatile uint32_t adc_pool_overflows;
static float adc_conversion_hz;

typedef struct {
    int64_t uptime_us;
    int64_t elapsed_us;
    uint32_t frames;
    uint32_t pi_frames;
    uint32_t sat_frames;
    uint32_t reversals;
    uint32_t max_pending;
    uint32_t backlog;
    uint32_t pool_overflow;
    uint32_t read_errors;
    /* Acumuladores sobre a janela de 20 s */
    float sum_v_adc_s;
    float sum_v_adc_ref;
    float sum_v_s;
    float v_s_first;
    float sum_v_s_dx;
    float sum_v_s_dx2;
    float v_s_min;
    float v_s_max;
    float sum_v_ref;
    float v_ref_min;
    float v_ref_max;
    float sum_err;
    float sum_err2;
    float err_max_abs;
    float sum_u;
    float u_min;
    float u_max;
    float sum_p;
    float sum_i;
    /* Valores instantaneos do ultimo frame valido da janela */
    float v_adc_s_inst;
    float v_adc_ref_inst;
    float v_s_inst;
    float v_ref_inst;
    float u_inst;
    float p_inst;
    float i_inst;
    bool pi_enabled;
} adc_report_t;

/* Core 1 owns the slot while empty. Core 0 owns it once published. */
static adc_report_t adc_report;
static atomic_bool adc_report_ready;

typedef struct {
    float command;
    bool pi_enabled;
    int64_t elapsed_us;
    float adc_level;
    float plant_level;
    uint32_t duty;
    esp_err_t fault;
    esp_err_t coast_error;
} step_report_t;

#if DEMO_MODE
static float plant_level = DEMO_PLANT_Y0_V;
static float plant_alpha;
static uint32_t plant_duty;

static uint32_t demo_voltage_to_duty(float volts)
{
    return (uint32_t)(volts * (DEMO_PLANT_PWM_MAX_DUTY / DEMO_PLANT_VDD_V) + 0.5f);
}

static void init_demo_plant(void)
{
    const ledc_timer_config_t timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_12_BIT,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = DEMO_PLANT_PWM_FREQ_HZ,
        .clk_cfg = LEDC_USE_APB_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer));
    plant_alpha = -expm1f(-1.0f / (APP_CONTROL_SAMPLE_RATE_HZ * DEMO_PLANT_TAU_S));
    plant_duty = demo_voltage_to_duty(plant_level);
    const ledc_channel_config_t channel = {
        .gpio_num = DEMO_PLANT_PWM_GPIO,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = LEDC_TIMER_0,
        .duty = plant_duty,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&channel));
    ESP_LOGI(TAG, "Demo GPIO%d: LEDC 12 bits, alvo=%u Hz real=%u Hz | y=%.3f V duty=%u/%u",
             DEMO_PLANT_PWM_GPIO, (unsigned)DEMO_PLANT_PWM_FREQ_HZ,
             (unsigned)ledc_get_freq(LEDC_LOW_SPEED_MODE, LEDC_TIMER_0),
             (double)plant_level, (unsigned)plant_duty, DEMO_PLANT_PWM_MAX_DUTY);
}

static esp_err_t update_demo_plant(float command)
{
    const float target = DEMO_PLANT_Y0_V + DEMO_PLANT_GAIN_V_PER_PCT * command;
    /* ZOH in incremental form, with alpha = 1 - exp(-Ts/tau). */
    plant_level += plant_alpha * (target - plant_level);
    plant_level = fminf(DEMO_PLANT_Y_MAX_V, fmaxf(DEMO_PLANT_Y_MIN_V, plant_level));
    const uint32_t duty = demo_voltage_to_duty(plant_level);
    if (duty == plant_duty) {
        return ESP_OK;
    }
    /* Only the control task writes this channel after initialization. */
    esp_err_t err = ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty);
    if (err == ESP_OK) {
        err = ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
    }
    if (err == ESP_OK) {
        plant_duty = duty;
    }
    return err;
}
#endif

static void publish_step_report(float command, bool pi_enabled, int64_t elapsed_us, float adc_level,
                                esp_err_t fault, esp_err_t coast_error)
{
    const step_report_t report = {
        .command = command,
        .pi_enabled = pi_enabled,
        .elapsed_us = elapsed_us,
        .adc_level = adc_level,
#if DEMO_MODE
        .plant_level = plant_level,
        .duty = plant_duty,
#endif
        .fault = fault,
        .coast_error = coast_error,
    };
    xQueueSend(step_reports, &report, 0);
}

static const char *pidr_path_name(pidr_exec_path_t path)
{
    switch (path) {
    case PIDR_PATH_P:
        return "PIDR_PATH_P";
    case PIDR_PATH_PI:
        return "PIDR_PATH_PI";
    case PIDR_PATH_PID:
        return "PIDR_PATH_PID";
    default:
        return "PIDR_PATH_OTHER";
    }
}

static void init_pi_controller(void)
{
    const pidr_config_t config = {
        .sample_rate_hz = APP_CONTROL_SAMPLE_RATE_HZ,
        .kp = APP_CONTROL_KP,
        .ki = APP_CONTROL_KI,
        .output_min = APP_CONTROL_OUTPUT_MIN,
        .output_max = APP_CONTROL_OUTPUT_MAX,
        .anti_windup_tracking_time_s = APP_CONTROL_AW_TRACKING_S,
        .timing_mode = PIDR_TIMING_FIXED,
    };
    ESP_ERROR_CHECK(pidr_prepare(&pi_model, &config, NULL) == PIDR_OK ? ESP_OK : ESP_FAIL);
    ESP_ERROR_CHECK(pidr_init(&pi_controller, &pi_model, NULL, NULL) == PIDR_OK ? ESP_OK : ESP_FAIL);
    const pidr_exec_path_t expected_path = (APP_CONTROL_KI > 0.0f) ? PIDR_PATH_PI : PIDR_PATH_P;
    ESP_ERROR_CHECK(pi_model.exec_path == expected_path ? ESP_OK : ESP_ERR_INVALID_STATE);
    ESP_ERROR_CHECK(pi_model.timing_mode == PIDR_TIMING_FIXED ? ESP_OK : ESP_ERR_INVALID_STATE);
    ESP_LOGI(TAG, "Controlador: %s | dt=%.3f ms | limites=[%.1f, %.1f]%% | anti-windup=%d (Tt=%.3f s)",
             pidr_path_name(pi_model.exec_path),
             (double)(pi_model.dt_s * 1000.0f),
             (double)pi_model.output_min,
             (double)pi_model.output_max,
             pi_model.aw_enabled,
             (double)pi_model.anti_windup_tracking_time_s);
}

static void init_adc_calibration_lut(void)
{
    adc_cali_handle_t calibration = NULL;
    esp_err_t (*delete_calibration)(adc_cali_handle_t) = NULL;
    const char *scheme = NULL;
    esp_err_t err = ESP_ERR_NOT_SUPPORTED;

#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    const adc_cali_curve_fitting_config_t curve_config = {
        .unit_id = ADC_UNIT_1,
        .chan = ADC_LEVEL_CHANNEL,
        .atten = ADC_ATTENUATION,
        .bitwidth = ADC_BITWIDTH_12,
    };
    err = adc_cali_create_scheme_curve_fitting(&curve_config, &calibration);
    if (err == ESP_OK) {
        scheme = "Curve Fitting";
        delete_calibration = adc_cali_delete_scheme_curve_fitting;
    }
#endif

#if ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
    if (err == ESP_ERR_NOT_SUPPORTED) {
        const adc_cali_line_fitting_config_t line_config = {
            .unit_id = ADC_UNIT_1,
            .atten = ADC_ATTENUATION,
            .bitwidth = ADC_BITWIDTH_12,
        };
        err = adc_cali_create_scheme_line_fitting(&line_config, &calibration);
        scheme = "Line Fitting";
        delete_calibration = adc_cali_delete_scheme_line_fitting;
    }
#endif

    ESP_ERROR_CHECK(err);
    for (int raw = 0; raw < (int)ADC_LUT_SIZE; ++raw) {
        int millivolts;
        ESP_ERROR_CHECK(adc_cali_raw_to_voltage(calibration, raw, &millivolts));
        adc_cali_lut[raw] = (float)millivolts * 0.001f;
    }
    ESP_ERROR_CHECK(delete_calibration(calibration));
    ESP_LOGI(TAG, "ADC1: calibracao %s", scheme);
}

static bool IRAM_ATTR adc_on_conv_done(adc_continuous_handle_t handle,
                                     const adc_continuous_evt_data_t *event, void *user_data)
{
    BaseType_t task_woken = pdFALSE;
    vTaskNotifyGiveFromISR((TaskHandle_t)user_data, &task_woken);
    return task_woken == pdTRUE;
}

static bool IRAM_ATTR adc_on_pool_overflow(adc_continuous_handle_t handle,
                                         const adc_continuous_evt_data_t *event, void *user_data)
{
    ++adc_pool_overflows;
    return false;
}

static adc_continuous_handle_t init_adc_continuous(void)
{
    adc_continuous_handle_t adc;
    const adc_continuous_handle_cfg_t dma_config = {
        .max_store_buf_size = ADC_POOL_FRAMES * ADC_FRAME_BYTES,
        .conv_frame_size = ADC_FRAME_BYTES,
    };
    ESP_ERROR_CHECK(adc_continuous_new_handle(&dma_config, &adc));

    adc_digi_pattern_config_t pattern[ADC_CHANNEL_COUNT] = {
        { .atten = ADC_ATTENUATION, .channel = ADC_LEVEL_CHANNEL,
          .unit = ADC_UNIT_1, .bit_width = SOC_ADC_DIGI_MAX_BITWIDTH },
        { .atten = ADC_ATTENUATION, .channel = ADC_REF_CHANNEL,
          .unit = ADC_UNIT_1, .bit_width = SOC_ADC_DIGI_MAX_BITWIDTH },
    };
    const adc_continuous_config_t config = {
        .pattern_num = ADC_CHANNEL_COUNT,
        .adc_pattern = pattern,
        .sample_freq_hz = ADC_NOMINAL_CONVERSION_HZ,
        .conv_mode = ADC_CONV_SINGLE_UNIT_1,
        .format = ADC_DIGI_OUTPUT_FORMAT_TYPE2,
    };
    ESP_ERROR_CHECK(adc_continuous_config(adc, &config));

    const adc_continuous_evt_cbs_t callbacks = {
        .on_conv_done = adc_on_conv_done,
        .on_pool_ovf = adc_on_pool_overflow,
    };
    ESP_ERROR_CHECK(adc_continuous_register_event_callbacks(
        adc, &callbacks, xTaskGetCurrentTaskHandle()));
    return adc;
}

static void adc_apply_target_frame_rate(void)
{
    APB_SARADC.apb_adc_clkm_conf.clk_sel = ADC_CLOCK_SELECT_APB;
    APB_SARADC.apb_adc_clkm_conf.clkm_div_num = ADC_CLOCK_DIV_NUM;
    APB_SARADC.apb_adc_clkm_conf.clkm_div_b = ADC_CLOCK_DIV_B;
    APB_SARADC.apb_adc_clkm_conf.clkm_div_a = ADC_CLOCK_DIV_A;
    APB_SARADC.ctrl2.timer_target = ADC_TIMER_TARGET;
}

static esp_err_t adc_get_configured_conversion_freq(float *conversion_hz)
{
    const uint32_t clk_sel = APB_SARADC.apb_adc_clkm_conf.clk_sel;
    const uint32_t div_num = APB_SARADC.apb_adc_clkm_conf.clkm_div_num;
    const uint32_t div_a = APB_SARADC.apb_adc_clkm_conf.clkm_div_a;
    const uint32_t div_b = APB_SARADC.apb_adc_clkm_conf.clkm_div_b;
    const uint32_t timer_target = APB_SARADC.ctrl2.timer_target;
    if (clk_sel != ADC_CLOCK_SELECT_APB || div_b == 0 || timer_target == 0) {
        return ESP_ERR_INVALID_STATE;
    }

    uint32_t source_hz;
    esp_err_t err = esp_clk_tree_src_get_freq_hz(ADC_DIGI_CLK_SRC_APB,
                                                ESP_CLK_TREE_SRC_FREQ_PRECISION_CACHED,
                                                &source_hz);
    if (err == ESP_OK) {
        const float divider = (float)div_num + (float)div_a / (float)div_b + 1.0f;
        *conversion_hz = (float)source_hz / (divider * 2.0f * (float)timer_target);
    }
    return err;
}

static inline bool adc_read_frame(adc_continuous_handle_t adc, float *level, float *ref)
{
    adc_digi_output_data_t samples[ADC_CHANNEL_COUNT];
    uint32_t collected = 0;
    while (collected < ADC_FRAME_BYTES) {
        uint32_t bytes = 0;
        /* The byte ring buffer can split one DMA frame at wrap-around. */
        if (adc_continuous_read(adc, (uint8_t *)samples + collected,
                                ADC_FRAME_BYTES - collected, &bytes, 0) != ESP_OK ||
            bytes == 0) {
            return false;
        }
        collected += bytes;
    }

    uint32_t channels_seen = 0;
    for (unsigned i = 0; i < ADC_CHANNEL_COUNT; ++i) {
        const adc_digi_output_data_t sample = samples[i];
        if (sample.type2.unit != ADC_UNIT_1) {
            return false;
        }
        const unsigned channel = sample.type2.channel;
        const float volts = adc_cali_lut[sample.type2.data & (ADC_LUT_SIZE - 1U)];
        if (channel == ADC_LEVEL_CHANNEL) {
            *level = volts;
        } else if (channel == ADC_REF_CHANNEL) {
            *ref = volts;
        } else {
            return false;
        }
        channels_seen |= 1U << channel;
    }
    return channels_seen == ((1U << ADC_LEVEL_CHANNEL) | (1U << ADC_REF_CHANNEL));
}

static void IRAM_ATTR control_loop_task(void *arg)
{
    /* Creating the handle here allocates the GDMA interrupt on Core 1. */
    adc_continuous_handle_t adc = init_adc_continuous();
    const float alpha = -expm1f(-6.28318530718f * ADC_FILTER_FC_HZ / APP_CONTROL_SAMPLE_RATE_HZ);
    float level_filtered = 0.0f;
    float ref_filtered = 0.0f;
    bool filter_initialized = false;
    adc_report_t window = {0};
    uint32_t overflow_start = adc_pool_overflows;
    const int64_t sample_times_us[] = {1000000, 5000000, 10000000, 20000000};
    float command = 0.0f;
    int8_t last_nonzero_sign = 0;
    int64_t step_start = 0;
    size_t step_sample = 0;
    bool pi_enabled = false;
    bool actuation_fault = false;

    ESP_ERROR_CHECK(adc_continuous_start(adc));
    adc_apply_target_frame_rate();
    int64_t window_start = esp_timer_get_time();
    ESP_ERROR_CHECK(adc_get_configured_conversion_freq(&adc_conversion_hz));
    ESP_ERROR_CHECK(adc_conversion_hz == ADC_CHANNEL_COUNT * APP_CONTROL_SAMPLE_RATE_HZ
                    ? ESP_OK : ESP_ERR_INVALID_STATE);
    xTaskNotifyGive(telemetry_task_handle);

    for (;;) {
        const uint32_t pending = ulTaskNotifyTake(pdFALSE, pdMS_TO_TICKS(100));
        float level = 0.0f;
        float ref = 0.0f;
        if (pending > window.max_pending) {
            window.max_pending = pending;
        }
        window.backlog += pending > 1;
        const bool frame_valid = pending != 0 && adc_read_frame(adc, &level, &ref);
        float v_s = 0.0f;
        float v_ref = 0.0f;
        if (!frame_valid) {
            ++window.read_errors;
        } else {
            if (!filter_initialized) {
                level_filtered = level;
                ref_filtered = ref;
                filter_initialized = true;
            } else {
                level_filtered += alpha * (level - level_filtered);
                ref_filtered += alpha * (ref - ref_filtered);
            }
            v_s = PAR_A * level_filtered + PAR_B;
            v_ref = PAR_C * ref_filtered + PAR_D;
            window.v_adc_s_inst = level_filtered;
            window.v_adc_ref_inst = ref_filtered;
            window.v_s_inst = v_s;
            window.v_ref_inst = v_ref;
        }

        const int64_t now = esp_timer_get_time();
        if (!actuation_fault) {
            int request = atomic_load_explicit(&open_loop_request, memory_order_relaxed);
            if (request != OPEN_LOOP_NO_REQUEST) {
                request = atomic_exchange_explicit(&open_loop_request, OPEN_LOOP_NO_REQUEST,
                                                   memory_order_relaxed);
            }
            const int64_t elapsed = now - step_start;
            if (!frame_valid || (!pi_enabled && command != 0.0f &&
                                 elapsed >= OPEN_LOOP_STEP_DURATION_US)) {
                request = 0;
            }
            esp_err_t err = ESP_OK;
            float next_command = command;
            const bool was_pi_enabled = pi_enabled;
            const bool manual_request = request != OPEN_LOOP_NO_REQUEST && request != CLOSED_LOOP_REQUEST;
            const bool manual_changed = manual_request && (pi_enabled || (float)request != command);
            if (request == CLOSED_LOOP_REQUEST && !pi_enabled) {
                pi_enabled = true;
                last_nonzero_sign = 0;
                err = pidr_reset(&pi_controller) == PIDR_OK ? ESP_OK : ESP_FAIL;
            } else if (manual_changed) {
                pi_enabled = false;
                next_command = (float)request;
                if (next_command == 0.0f) {
                    last_nonzero_sign = 0;
                } else {
                    step_start = now;
                    step_sample = 0;
                }
            }
            if (pi_enabled && err == ESP_OK) {
                if (pidr_update(&pi_controller, v_ref, v_s, &next_command) != PIDR_OK ||
                    !isfinite(next_command)) {
                    err = ESP_ERR_INVALID_RESPONSE;
                }
                /* A pulse shorter than one MCPWM tick is equivalent to zero duty. */
                if (fabsf(next_command) * (float)engine.period_cycles < 100.0f) {
                    next_command = 0.0f;
                }
            }
            if (err == ESP_OK && next_command != command) {
                err = engine_driver_set_speed(&engine, next_command);
                command = next_command;
            }
#if DEMO_MODE
            if (err == ESP_OK && frame_valid) {
                err = update_demo_plant(command);
            }
#endif
            if (err != ESP_OK) {
                const esp_err_t coast_error = engine_driver_coast(&engine);
                command = 0.0f;
                last_nonzero_sign = 0;
                pi_enabled = false;
                actuation_fault = true;
                publish_step_report(command, false, 0, level_filtered, err, coast_error);
            } else if (manual_changed || pi_enabled != was_pi_enabled) {
                const bool manual_stop = !was_pi_enabled && !pi_enabled && command == 0.0f;
                publish_step_report(command, pi_enabled, manual_stop ? elapsed : 0,
                                    level_filtered, ESP_OK, ESP_OK);
            } else if (!pi_enabled && command != 0.0f &&
                       step_sample < sizeof(sample_times_us) / sizeof(sample_times_us[0]) &&
                       elapsed >= sample_times_us[step_sample]) {
                ++step_sample;
                publish_step_report(command, false, elapsed, level_filtered, ESP_OK, ESP_OK);
            }
        }

        if (frame_valid) {
            const float err_v = v_ref - v_s;
            const float abs_err = fabsf(err_v);
            if (window.frames == 0) {
                window.v_s_first = v_s;
                window.v_s_min = v_s;
                window.v_s_max = v_s;
                window.v_ref_min = v_ref;
                window.v_ref_max = v_ref;
                window.err_max_abs = abs_err;
                window.u_min = command;
                window.u_max = command;
            } else {
                if (v_s < window.v_s_min) {
                    window.v_s_min = v_s;
                }
                if (v_s > window.v_s_max) {
                    window.v_s_max = v_s;
                }
                if (v_ref < window.v_ref_min) {
                    window.v_ref_min = v_ref;
                }
                if (v_ref > window.v_ref_max) {
                    window.v_ref_max = v_ref;
                }
                if (abs_err > window.err_max_abs) {
                    window.err_max_abs = abs_err;
                }
                if (command < window.u_min) {
                    window.u_min = command;
                }
                if (command > window.u_max) {
                    window.u_max = command;
                }
            }
            const float dx = v_s - window.v_s_first;
            window.sum_v_adc_s += level_filtered;
            window.sum_v_adc_ref += ref_filtered;
            window.sum_v_s += v_s;
            window.sum_v_s_dx += dx;
            window.sum_v_s_dx2 += dx * dx;
            window.sum_v_ref += v_ref;
            window.sum_err += err_v;
            window.sum_err2 += err_v * err_v;
            window.sum_u += command;
            window.u_inst = command;
            if (pi_enabled) {
                const float p_term = pi_controller.diagnostics.proportional;
                const float i_term = pi_controller.diagnostics.integral;
                window.sum_p += p_term;
                window.sum_i += i_term;
                window.p_inst = p_term;
                window.i_inst = i_term;
                ++window.pi_frames;
                if (pi_controller.diagnostics.saturated ||
                    fabsf(command) >= APP_CONTROL_OUTPUT_MAX) {
                    ++window.sat_frames;
                }
            } else if (fabsf(command) >= APP_CONTROL_OUTPUT_MAX) {
                ++window.sat_frames;
            }
            const int8_t sign = (command > 0.0f) ? 1 : (command < 0.0f ? -1 : 0);
            if (sign != 0) {
                if (last_nonzero_sign != 0 && sign != last_nonzero_sign) {
                    ++window.reversals;
                }
                last_nonzero_sign = sign;
            }
            ++window.frames;
        }

        if (now - window_start >= APP_TELEMETRY_PERIOD_MS * 1000LL &&
            !atomic_load_explicit(&adc_report_ready, memory_order_acquire)) {
            const uint32_t overflows = adc_pool_overflows;
            window.uptime_us = now;
            window.pool_overflow = overflows - overflow_start;
            window.elapsed_us = now - window_start;
            window.pi_enabled = pi_enabled;
            adc_report = window;
            atomic_store_explicit(&adc_report_ready, true, memory_order_release);
            window = (adc_report_t){0};
            window_start = now;
            overflow_start = overflows;
            xTaskNotifyGive(telemetry_task_handle);
        }
    }
}

static void log_bridge_pins(void)
{
    const gpio_num_t pins[] = {PIN_ENGINE_RPWM_GPIO, PIN_ENGINE_LPWM_GPIO, PIN_ENGINE_ENABLE_GPIO};
    unsigned levels[3] = {0};
    /* Read pad levels over five periods of the 20 kHz bridge PWM. */
    const int64_t end = esp_timer_get_time() + 250;
    do {
        for (size_t i = 0; i < sizeof(pins) / sizeof(pins[0]); ++i) {
            levels[i] |= 1U << gpio_get_level(pins[i]);
        }
    } while (esp_timer_get_time() < end);
    const char *const level_names[] = {"?", "0", "1", "PWM"};
    ESP_LOGI(TAG, "Ponte H (GPIO): RPWM=%s LPWM=%s ENABLE=%s",
             level_names[levels[0]], level_names[levels[1]], level_names[levels[2]]);
}

static void adc_telemetry_task(void *arg)
{
    usb_serial_jtag_driver_config_t usb_config = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&usb_config));

    ulTaskNotifyTake(pdFALSE, portMAX_DELAY);
    ESP_LOGI(TAG, "ADC1 (APB_SARADC): %.3f Hz/conversao | %.3f Hz/frame",
             (double)adc_conversion_hz, (double)adc_conversion_hz / ADC_CHANNEL_COUNT);
    log_bridge_pins();
    ESP_LOGI(TAG, "USB: c ativa PI | 0 seleciona COAST | + e - aplicam +/- %d%% por %d s",
             OPEN_LOOP_STEP_PCT, (int)(OPEN_LOOP_STEP_DURATION_US / 1000000));

    for (;;) {
        ulTaskNotifyTake(pdFALSE, pdMS_TO_TICKS(20));
        char keys[32];
        const int received = usb_serial_jtag_read_bytes(keys, sizeof(keys), 0);
        for (int i = 0; i < received; ++i) {
            if (keys[i] == 'c') {
                atomic_store_explicit(&open_loop_request, CLOSED_LOOP_REQUEST, memory_order_relaxed);
            } else if (keys[i] == '+' || keys[i] == '-' || keys[i] == '0') {
                const int request = keys[i] == '+' ? OPEN_LOOP_STEP_PCT :
                                    keys[i] == '-' ? -OPEN_LOOP_STEP_PCT : 0;
                atomic_store_explicit(&open_loop_request, request, memory_order_relaxed);
            }
        }

        step_report_t step;
        while (xQueueReceive(step_reports, &step, 0) == pdPASS) {
            if (step.fault != ESP_OK) {
                ESP_LOGE(TAG, "Falha na atuacao: %s | COAST: %s",
                         esp_err_to_name(step.fault), esp_err_to_name(step.coast_error));
                continue;
            }
            if (step.pi_enabled) {
                ESP_LOGI(TAG, "Malha fechada ativa | u=%+.3f%%", (double)step.command);
                log_bridge_pins();
                continue;
            }
            const double elapsed_s = (double)step.elapsed_us / 1000000.0;
#if DEMO_MODE
            ESP_LOGI(TAG, "Degrau u=%+.0f%% t=%.3f s | V_adc_s=%.3f V | y=%.3f V duty=%u/%u",
                     (double)step.command, elapsed_s, (double)step.adc_level,
                     (double)step.plant_level, (unsigned)step.duty, DEMO_PLANT_PWM_MAX_DUTY);
#else
            ESP_LOGI(TAG, "Degrau u=%+.0f%% t=%.3f s | V_adc_s=%.3f V",
                     (double)step.command, elapsed_s, (double)step.adc_level);
#endif
            if (step.elapsed_us == 0 || step.command == 0.0f) {
                log_bridge_pins();
            }
        }

        if (!atomic_load_explicit(&adc_report_ready, memory_order_acquire)) {
            continue;
        }
        const adc_report_t report = adc_report;
        atomic_store_explicit(&adc_report_ready, false, memory_order_release);
        const double seconds = (double)report.elapsed_us / 1000000.0;
        const double uptime_s = (double)report.uptime_us / 1000000.0;
        const char *mode_str = report.pi_enabled
            ? (APP_CONTROL_KI > 0.0f ? "FECHADA(PI)" : "FECHADA(P)")
            : (report.u_inst == 0.0f ? "COAST" : "ABERTA");
        ESP_LOGI(TAG, "=== Relatorio 20s | uptime=%.3f s | modo=%s | Kp=%.4f Ki=%.4f ===",
                 uptime_s, mode_str, (double)APP_CONTROL_KP, (double)APP_CONTROL_KI);
        ESP_LOGI(TAG, "DMA (janela %.3f s): frames=%u (%.3f Hz) | max_pending=%u backlog=%u pool_overflow=%u read_errors=%u",
                 seconds, (unsigned)report.frames, report.frames / seconds,
                 (unsigned)report.max_pending, (unsigned)report.backlog,
                 (unsigned)report.pool_overflow, (unsigned)report.read_errors);
        if (report.frames != 0) {
            const double inv_n = 1.0 / (double)report.frames;
            const double v_adc_ref_mean = (double)report.sum_v_adc_ref * inv_n;
            const double v_adc_s_mean = (double)report.sum_v_adc_s * inv_n;
            const double v_ref_mean = (double)report.sum_v_ref * inv_n;
            const double v_s_mean = (double)report.sum_v_s * inv_n;
            const double dx_mean = (double)report.sum_v_s_dx * inv_n;
            const double v_s_var = (double)report.sum_v_s_dx2 * inv_n - dx_mean * dx_mean;
            const double v_s_std = sqrt(v_s_var > 0.0 ? v_s_var : 0.0);
            const double v_s_pp = (double)report.v_s_max - (double)report.v_s_min;
            const double err_mean = (double)report.sum_err * inv_n;
            const double err_rms = sqrt((double)report.sum_err2 * inv_n);
            const double u_mean = (double)report.sum_u * inv_n;
            const double sat_pct = 100.0 * (double)report.sat_frames * inv_n;

            ESP_LOGI(TAG, "V_ref (janela): med=%.3f V [%.3f, %.3f] | V_adc_ref_med=%.3f V | inst=%.3f V",
                     v_ref_mean, (double)report.v_ref_min, (double)report.v_ref_max,
                     v_adc_ref_mean, (double)report.v_ref_inst);
            ESP_LOGI(TAG, "V_s   (janela): med=%.3f V [%.3f, %.3f] dp=%.3f V pp=%.3f V | V_adc_s_med=%.3f V | inst=%.3f V",
                     v_s_mean, (double)report.v_s_min, (double)report.v_s_max,
                     v_s_std, v_s_pp, v_adc_s_mean, (double)report.v_s_inst);
            ESP_LOGI(TAG, "Erro  (janela): med=%+.3f V rms=%.3f V max_abs=%.3f V | inst=%+.3f V",
                     err_mean, err_rms, (double)report.err_max_abs,
                     (double)(report.v_ref_inst - report.v_s_inst));
            ESP_LOGI(TAG, "u     (janela): med=%+.3f%% [%+.3f, %+.3f]%% sat=%.2f%% rev=%u | inst=%+.3f%%",
                     u_mean, (double)report.u_min, (double)report.u_max,
                     sat_pct, (unsigned)report.reversals, (double)report.u_inst);
            if (report.pi_frames != 0) {
                const double inv_pi = 1.0 / (double)report.pi_frames;
                ESP_LOGI(TAG, "PI    (janela %u frames): P_med=%+.3f%% I_med=%+.3f%% | inst: P=%+.3f%% I=%+.3f%%",
                         (unsigned)report.pi_frames,
                         (double)report.sum_p * inv_pi,
                         (double)report.sum_i * inv_pi,
                         (double)report.p_inst,
                         (double)report.i_inst);
            }
        }
    }
}

void app_main(void)
{
    ESP_ERROR_CHECK(engine_driver_init(&engine) == 0 ? ESP_OK : ESP_FAIL);
    ESP_ERROR_CHECK(gpio_input_enable(PIN_ENGINE_RPWM_GPIO));
    ESP_ERROR_CHECK(gpio_input_enable(PIN_ENGINE_LPWM_GPIO));
    ESP_ERROR_CHECK(gpio_input_enable(PIN_ENGINE_ENABLE_GPIO));

    esp_chip_info_t chip_info;
    esp_chip_info(&chip_info);

    ESP_LOGI(TAG, "============================================================");
    ESP_LOGI(TAG, "  bomba-controle | Fase 4: PI e telemetria 20 s (partida em COAST)");
    ESP_LOGI(TAG, "============================================================");
    ESP_LOGI(TAG, "ESP-IDF: %s | Cores: %d | CPU: %d MHz",
             esp_get_idf_version(),
             chip_info.cores,
             CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ);
    ESP_LOGI(TAG, "Controle: fs=%.1f Hz | Kp=%.4f | Ki=%.4f | Tt=%.3f s | fc_iir=%.1f Hz",
             (double)APP_CONTROL_SAMPLE_RATE_HZ,
             (double)APP_CONTROL_KP,
             (double)APP_CONTROL_KI,
             (double)APP_CONTROL_AW_TRACKING_S,
             (double)ADC_FILTER_FC_HZ);
    ESP_LOGI(TAG, "Escalas : PAR_A=%.4f PAR_B=%.4f | PAR_C=%.4f PAR_D=%.4f",
             (double)PAR_A, (double)PAR_B, (double)PAR_C, (double)PAR_D);
    ESP_LOGI(TAG, "Pinos   : Vs=GPIO%d | Vref=GPIO%d | RPWM=GPIO%d | LPWM=GPIO%d | EN=GPIO%d | DemoPWM=GPIO%d",
             PIN_ADC_LEVEL_GPIO,
             PIN_ADC_REF_GPIO,
             PIN_ENGINE_RPWM_GPIO,
             PIN_ENGINE_LPWM_GPIO,
             PIN_ENGINE_ENABLE_GPIO,
             DEMO_PLANT_PWM_GPIO);
#ifdef CONFIG_EMBEDDED_PIDR_IN_IRAM
    const int pidr_iram = 1;
#else
    const int pidr_iram = 0;
#endif
#ifdef CONFIG_ENGINE_CACHE_SAFE_CONTROL
    const int engine_cache_safe = 1;
#else
    const int engine_cache_safe = 0;
#endif
#ifdef CONFIG_ENGINE_CURRENT_SENSE_ENABLE
    const int engine_current_sense = 1;
#else
    const int engine_current_sense = 0;
#endif
    ESP_LOGI(TAG, "Modo    : DEMO_MODE=%d | IRAM(pidr=%d, engine_cache_safe=%d) | CurrentSense=%d",
             DEMO_MODE,
             pidr_iram,
             engine_cache_safe,
             engine_current_sense);
#if DEMO_MODE
    init_demo_plant();
#endif
    init_adc_calibration_lut();
    init_pi_controller();
    step_reports = xQueueCreate(8, sizeof(step_report_t));
    ESP_ERROR_CHECK(step_reports != NULL ? ESP_OK : ESP_ERR_NO_MEM);
    ESP_ERROR_CHECK(xTaskCreatePinnedToCore(adc_telemetry_task, "adc_telemetry",
                                          4096, NULL, 1, &telemetry_task_handle, 0) == pdPASS
                    ? ESP_OK : ESP_ERR_NO_MEM);
    ESP_ERROR_CHECK(xTaskCreatePinnedToCore(control_loop_task, "control_loop",
                                          4096, NULL, configMAX_PRIORITIES - 1, NULL, 1) == pdPASS
                    ? ESP_OK : ESP_ERR_NO_MEM);
}
