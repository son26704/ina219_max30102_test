#include <stdio.h>
#include <stdint.h>
#include <inttypes.h>
#include <stdbool.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/i2c.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"

#define TAG "SYS_DEMO"

// =========================
// I2C CONFIG
// =========================
#define I2C_MASTER_NUM I2C_NUM_0
#define I2C_MASTER_SDA_IO 8
#define I2C_MASTER_SCL_IO 9
#define I2C_MASTER_FREQ_HZ 400000
#define I2C_MASTER_TIMEOUT_MS 1000

// =========================
// INA219
// =========================
#define INA219_I2C_ADDR 0x40
#define INA219_REG_CONFIG 0x00
#define INA219_REG_SHUNT_V 0x01
#define INA219_REG_BUS_V 0x02
#define INA219_REG_POWER 0x03
#define INA219_REG_CURRENT 0x04
#define INA219_REG_CALIBRATION 0x05

#define INA219_RSHUNT_OHM 0.1f
#define INA219_CURRENT_LSB_A 0.0001f
#define INA219_CAL_VALUE 0x1000
#define INA219_CONFIG_VALUE 0x399F
#define INA219_READ_RETRIES 3U
#define INA219_RETRY_DELAY_MS 2U

// =========================
// MAX30102
// =========================
#define MAX30102_I2C_ADDR 0x57

#define REG_INTR_ENABLE_1 0x02
#define REG_INTR_ENABLE_2 0x03
#define REG_FIFO_WR_PTR 0x04
#define REG_OVF_COUNTER 0x05
#define REG_FIFO_RD_PTR 0x06
#define REG_FIFO_DATA 0x07
#define REG_FIFO_CONFIG 0x08
#define REG_MODE_CONFIG 0x09
#define REG_SPO2_CONFIG 0x0A
#define REG_LED1_PA 0x0C
#define REG_LED2_PA 0x0D
#define REG_PART_ID 0xFF

typedef struct
{
    uint8_t fifo_config;
    uint8_t spo2_config;
    uint8_t led1_pa;
    uint8_t led2_pa;
    uint8_t mode_config;
    uint16_t sample_rate_hz;
    uint8_t profile_id;
    const char *name;
} max30102_profile_t;

static const max30102_profile_t PROFILE_100SPS_MED = {
    .fifo_config = 0x00,
    .spo2_config = 0x27,
    .led1_pa = 0x24,
    .led2_pa = 0x24,
    .mode_config = 0x03,
    .sample_rate_hz = 100,
    .profile_id = 0,
    .name = "100sps_med",
};

static const max30102_profile_t PROFILE_50SPS_LOW = {
    .fifo_config = 0x00,
    .spo2_config = 0x25,
    .led1_pa = 0x0C,
    .led2_pa = 0x0C,
    .mode_config = 0x03,
    .sample_rate_hz = 50,
    .profile_id = 1,
    .name = "50sps_low",
};

static const max30102_profile_t PROFILE_50SPS_MED = {
    .fifo_config = 0x00,
    .spo2_config = 0x25,
    .led1_pa = 0x18,
    .led2_pa = 0x18,
    .mode_config = 0x03,
    .sample_rate_hz = 50,
    .profile_id = 2,
    .name = "50sps_med",
};

#define RUN_MODE_FIXED 0
#define RUN_MODE_ADAPTIVE 1
#define RUN_MODE RUN_MODE_ADAPTIVE

#define ACTIVE_PROFILE_INDEX 2 // fixed mode only: 0=100sps_med, 1=50sps_low, 2=50sps_med

#define ADAPTIVE_PROFILE_NORMAL_IDX 2 // 50sps_med
#define ADAPTIVE_PROFILE_HIGH_IDX 0   // 100sps_med

#define SCHED_WINDOW_SEC 4U
#define SCHED_WINDOW_MAX_SAMPLES 512U
#define SCHED_STD_MIN 250.0f
#define SCHED_PTP_MIN 1000.0f
#define SCHED_PTP_MAX 120000.0f
#define SCHED_AC_MIN 0.40f
#define SCHED_AC_HARD 0.30f
#define SCHED_AC_EASY 0.45f
#define SCHED_DIFF_HARD 0.70f
#define SCHED_DIFF_EASY 0.55f
#define SCHED_GOOD_WINDOWS_TO_DOWN 1U
#define SCHED_COOLDOWN_WINDOWS 2U
#define SCHED_HR_BPM_MIN 40U
#define SCHED_HR_BPM_MAX 180U
#define SCHED_HP_TAU_SEC 0.8f

static const max30102_profile_t *const PROFILE_TABLE[] = {
    &PROFILE_100SPS_MED,
    &PROFILE_50SPS_LOW,
    &PROFILE_50SPS_MED,
};

static const size_t PROFILE_TABLE_SIZE = sizeof(PROFILE_TABLE) / sizeof(PROFILE_TABLE[0]);

typedef enum
{
    SCHED_STATE_NORMAL = 0,
    SCHED_STATE_HIGH = 1,
} scheduler_state_t;

typedef struct
{
    scheduler_state_t state;
    float current_fs_hz;
    uint32_t window_samples_target;
    uint32_t sample_count;
    float ir_buf[SCHED_WINDOW_MAX_SAMPLES];
    float ir_sum;
    float ir_sum_sq;
    uint32_t ir_min;
    uint32_t ir_max;
    uint32_t good_windows;
    uint32_t cooldown_windows;
    uint8_t last_quality_pass;
    float last_ac_best;
    float last_difficulty_proxy;
} scheduler_ctx_t;

static scheduler_ctx_t g_scheduler;

static esp_err_t max30102_write_reg(uint8_t reg, uint8_t value);
static esp_err_t max30102_read_reg(uint8_t reg, uint8_t *value);
static esp_err_t max30102_read_multi(uint8_t reg, uint8_t *buf, size_t len);
static esp_err_t max30102_reset(void);
static esp_err_t max30102_apply_profile(const max30102_profile_t *profile);
static void max30102_dump_profile_regs(const char *name);

static const max30102_profile_t *profile_for_state(scheduler_state_t state)
{
    if (state == SCHED_STATE_HIGH)
    {
        return PROFILE_TABLE[ADAPTIVE_PROFILE_HIGH_IDX];
    }
    return PROFILE_TABLE[ADAPTIVE_PROFILE_NORMAL_IDX];
}

static scheduler_state_t state_from_profile(const max30102_profile_t *profile)
{
    if (profile == &PROFILE_100SPS_MED)
    {
        return SCHED_STATE_HIGH;
    }
    return SCHED_STATE_NORMAL;
}

static void scheduler_reset_window(scheduler_ctx_t *ctx)
{
    ctx->sample_count = 0;
    ctx->ir_sum = 0.0f;
    ctx->ir_sum_sq = 0.0f;
    ctx->ir_min = UINT32_MAX;
    ctx->ir_max = 0U;
}

static void scheduler_update_window_target(scheduler_ctx_t *ctx, const max30102_profile_t *profile)
{
    float fs = (profile != NULL && profile->sample_rate_hz > 0U) ? (float)profile->sample_rate_hz : 50.0f;
    uint32_t target = (uint32_t)(fs * (float)SCHED_WINDOW_SEC);

    if (target < 100U)
    {
        target = 100U;
    }
    if (target > SCHED_WINDOW_MAX_SAMPLES)
    {
        target = SCHED_WINDOW_MAX_SAMPLES;
    }

    ctx->current_fs_hz = fs;
    ctx->window_samples_target = target;
}

static void scheduler_init(scheduler_ctx_t *ctx, scheduler_state_t initial_state, const max30102_profile_t *initial_profile)
{
    ctx->state = initial_state;
    ctx->good_windows = 0;
    ctx->cooldown_windows = 0;
    ctx->last_quality_pass = 1;
    ctx->last_ac_best = 0.0f;
    ctx->last_difficulty_proxy = 0.5f;
    scheduler_update_window_target(ctx, initial_profile);
    scheduler_reset_window(ctx);
}

static void scheduler_push_sample(scheduler_ctx_t *ctx, uint32_t ir)
{
    float ir_f = (float)ir;
    if (ctx->sample_count < SCHED_WINDOW_MAX_SAMPLES)
    {
        ctx->ir_buf[ctx->sample_count] = ir_f;
        ctx->sample_count++;
    }
    ctx->ir_sum += ir_f;
    ctx->ir_sum_sq += ir_f * ir_f;
    if (ir < ctx->ir_min)
    {
        ctx->ir_min = ir;
    }
    if (ir > ctx->ir_max)
    {
        ctx->ir_max = ir;
    }
}

static bool scheduler_window_ready(const scheduler_ctx_t *ctx)
{
    return ctx->sample_count >= ctx->window_samples_target;
}

static float clamp_unit(float v)
{
    if (v < 0.0f)
    {
        return 0.0f;
    }
    if (v > 1.0f)
    {
        return 1.0f;
    }
    return v;
}

static float scheduler_compute_ac_best(const float *x, uint32_t n, float fs_hz)
{
    if (x == NULL || n < 32U || fs_hz < 1.0f)
    {
        return 0.0f;
    }

    float mean = 0.0f;
    for (uint32_t i = 0; i < n; i++)
    {
        mean += x[i];
    }
    mean /= (float)n;

    float denom = 0.0f;
    for (uint32_t i = 0; i < n; i++)
    {
        float d = x[i] - mean;
        denom += d * d;
    }
    if (denom < 1e-6f)
    {
        return 0.0f;
    }

    uint32_t lag_min = (uint32_t)(fs_hz * 60.0f / (float)SCHED_HR_BPM_MAX);
    uint32_t lag_max = (uint32_t)(fs_hz * 60.0f / (float)SCHED_HR_BPM_MIN);

    if (lag_min < 1U)
    {
        lag_min = 1U;
    }
    if (lag_max >= n)
    {
        lag_max = n - 1U;
    }
    if (lag_max <= lag_min)
    {
        return 0.0f;
    }

    float best = 0.0f;
    for (uint32_t lag = lag_min; lag <= lag_max; lag++)
    {
        float numer = 0.0f;
        uint32_t limit = n - lag;
        for (uint32_t i = 0; i < limit; i++)
        {
            numer += (x[i] - mean) * (x[i + lag] - mean);
        }
        float ac = numer / denom;
        if (ac > best)
        {
            best = ac;
        }
    }

    return clamp_unit(best);
}

static void scheduler_highpass_ema(const float *x, float *y, uint32_t n, float fs_hz)
{
    if (x == NULL || y == NULL || n == 0U)
    {
        return;
    }

    float fs = (fs_hz > 1.0f) ? fs_hz : 50.0f;
    float dt = 1.0f / fs;
    float alpha = dt / (SCHED_HP_TAU_SEC + dt);
    if (alpha < 0.001f)
    {
        alpha = 0.001f;
    }
    if (alpha > 1.0f)
    {
        alpha = 1.0f;
    }

    float lp = x[0];
    for (uint32_t i = 0; i < n; i++)
    {
        lp += alpha * (x[i] - lp);
        y[i] = x[i] - lp;
    }
}

static void scheduler_compute_window_metrics(scheduler_ctx_t *ctx, uint8_t *quality_pass, float *difficulty_proxy)
{
    if (ctx->sample_count == 0U)
    {
        *quality_pass = 0U;
        *difficulty_proxy = 1.0f;
        ctx->last_quality_pass = *quality_pass;
        ctx->last_ac_best = 0.0f;
        ctx->last_difficulty_proxy = *difficulty_proxy;
        return;
    }

    float hp_buf[SCHED_WINDOW_MAX_SAMPLES];
    scheduler_highpass_ema(ctx->ir_buf, hp_buf, ctx->sample_count, ctx->current_fs_hz);

    float hp_sum = 0.0f;
    float hp_sum_sq = 0.0f;
    float hp_min = hp_buf[0];
    float hp_max = hp_buf[0];
    for (uint32_t i = 0; i < ctx->sample_count; i++)
    {
        float v = hp_buf[i];
        hp_sum += v;
        hp_sum_sq += v * v;
        if (v < hp_min)
        {
            hp_min = v;
        }
        if (v > hp_max)
        {
            hp_max = v;
        }
    }

    float n = (float)ctx->sample_count;
    float mean = hp_sum / n;
    float var = (hp_sum_sq / n) - (mean * mean);
    if (var < 0.0f)
    {
        var = 0.0f;
    }
    float std = sqrtf(var);
    float ptp = hp_max - hp_min;
    float ac_best = scheduler_compute_ac_best(hp_buf, ctx->sample_count, ctx->current_fs_hz);

    bool amplitude_ok = (std >= SCHED_STD_MIN) && (ptp >= SCHED_PTP_MIN) && (ptp <= SCHED_PTP_MAX);
    bool periodic_ok = (ac_best >= SCHED_AC_MIN);

    *quality_pass = (amplitude_ok && periodic_ok) ? 1U : 0U;

    if (amplitude_ok)
    {
        *difficulty_proxy = clamp_unit(1.0f - ac_best);
    }
    else
    {
        *difficulty_proxy = 1.0f;
    }

    ctx->last_quality_pass = *quality_pass;
    ctx->last_ac_best = ac_best;
    ctx->last_difficulty_proxy = *difficulty_proxy;
}

static bool scheduler_maybe_switch(
    scheduler_ctx_t *ctx,
    uint8_t quality_pass,
    float ac_best,
    float difficulty_proxy,
    const max30102_profile_t **active_profile,
    size_t *active_profile_idx)
{
    bool switched = false;

    if (ctx->cooldown_windows > 0)
    {
        ctx->cooldown_windows--;
        return false;
    }

    if (ctx->state == SCHED_STATE_NORMAL)
    {
        if (quality_pass == 0U || ac_best <= SCHED_AC_HARD || difficulty_proxy >= SCHED_DIFF_HARD)
        {
            ctx->state = SCHED_STATE_HIGH;
            ctx->good_windows = 0;
            switched = true;
        }
    }
    else
    {
        if (quality_pass == 1U && ac_best >= SCHED_AC_EASY && difficulty_proxy <= SCHED_DIFF_EASY)
        {
            ctx->good_windows++;
            if (ctx->good_windows >= SCHED_GOOD_WINDOWS_TO_DOWN)
            {
                ctx->state = SCHED_STATE_NORMAL;
                ctx->good_windows = 0;
                switched = true;
            }
        }
        else
        {
            ctx->good_windows = 0;
        }
    }

    if (switched)
    {
        const max30102_profile_t *target = profile_for_state(ctx->state);
        if (max30102_apply_profile(target) == ESP_OK)
        {
            for (size_t i = 0; i < PROFILE_TABLE_SIZE; i++)
            {
                if (PROFILE_TABLE[i] == target)
                {
                    *active_profile_idx = i;
                    break;
                }
            }
            *active_profile = target;
            scheduler_update_window_target(ctx, target);
            ctx->cooldown_windows = SCHED_COOLDOWN_WINDOWS;
            ESP_LOGI(TAG,
                     "Scheduler switch -> state=%u profile=%s q=%u ac=%.3f diff=%.3f win=%u",
                     (unsigned int)ctx->state,
                     target->name,
                     (unsigned int)quality_pass,
                     (double)ac_best,
                     (double)difficulty_proxy);
        }
        else
        {
            ESP_LOGE(TAG, "Scheduler switch failed");
            switched = false;
        }
    }

    return switched;
}

static esp_err_t i2c_master_init(void)
{
    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_MASTER_FREQ_HZ,
        .clk_flags = 0,
    };

    ESP_ERROR_CHECK(i2c_param_config(I2C_MASTER_NUM, &conf));
    return i2c_driver_install(I2C_MASTER_NUM, conf.mode, 0, 0, 0);
}

// =========================
// INA219 low-level
// =========================
static esp_err_t ina219_write_reg16(uint8_t reg, uint16_t value)
{
    uint8_t data[3];
    data[0] = reg;
    data[1] = (value >> 8) & 0xFF;
    data[2] = value & 0xFF;

    return i2c_master_write_to_device(
        I2C_MASTER_NUM,
        INA219_I2C_ADDR,
        data,
        sizeof(data),
        pdMS_TO_TICKS(I2C_MASTER_TIMEOUT_MS));
}

static esp_err_t ina219_read_reg16(uint8_t reg, uint16_t *value)
{
    uint8_t buf[2];
    esp_err_t err = i2c_master_write_read_device(
        I2C_MASTER_NUM,
        INA219_I2C_ADDR,
        &reg,
        1,
        buf,
        2,
        pdMS_TO_TICKS(I2C_MASTER_TIMEOUT_MS));
    if (err != ESP_OK)
        return err;

    *value = ((uint16_t)buf[0] << 8) | buf[1];
    return ESP_OK;
}

static esp_err_t ina219_read_reg16_retry(uint8_t reg, uint16_t *value)
{
    esp_err_t err = ESP_FAIL;
    for (uint32_t attempt = 0; attempt < INA219_READ_RETRIES; attempt++)
    {
        err = ina219_read_reg16(reg, value);
        if (err == ESP_OK)
        {
            return ESP_OK;
        }
        if (attempt + 1U < INA219_READ_RETRIES)
        {
            vTaskDelay(pdMS_TO_TICKS(INA219_RETRY_DELAY_MS));
        }
    }
    return err;
}

static esp_err_t ina219_init(void)
{
    ESP_ERROR_CHECK(ina219_write_reg16(INA219_REG_CONFIG, INA219_CONFIG_VALUE));
    ESP_ERROR_CHECK(ina219_write_reg16(INA219_REG_CALIBRATION, INA219_CAL_VALUE));
    return ESP_OK;
}

static esp_err_t ina219_read_all(float *bus_v, float *shunt_mv,
                                 float *current_ma_reg, float *power_mw_reg,
                                 float *current_ma_manual, float *power_mw_manual)
{
    if (bus_v == NULL || shunt_mv == NULL || current_ma_reg == NULL || power_mw_reg == NULL ||
        current_ma_manual == NULL || power_mw_manual == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    uint16_t raw_bus = 0, raw_power = 0;
    int16_t raw_shunt = 0, raw_current = 0;
    esp_err_t err = ESP_OK;

    {
        uint16_t raw;
        err = ina219_read_reg16_retry(INA219_REG_BUS_V, &raw);
        if (err != ESP_OK)
        {
            return err;
        }
        raw_bus = raw;
        uint16_t bus_raw = raw >> 3;
        *bus_v = bus_raw * 0.004f;
    }

    {
        uint16_t raw_u16;
        err = ina219_read_reg16_retry(INA219_REG_SHUNT_V, &raw_u16);
        if (err != ESP_OK)
        {
            return err;
        }
        raw_shunt = (int16_t)raw_u16;
        *shunt_mv = raw_shunt * 0.01f;
    }

    {
        uint16_t raw_u16;
        err = ina219_read_reg16_retry(INA219_REG_CURRENT, &raw_u16);
        if (err != ESP_OK)
        {
            return err;
        }
        raw_current = (int16_t)raw_u16;
        *current_ma_reg = raw_current * (INA219_CURRENT_LSB_A * 1000.0f);
    }

    {
        uint16_t raw_u16;
        err = ina219_read_reg16_retry(INA219_REG_POWER, &raw_u16);
        if (err != ESP_OK)
        {
            return err;
        }
        raw_power = raw_u16;
        *power_mw_reg = raw_power * 2.0f;
    }

    *current_ma_manual = (*shunt_mv) / INA219_RSHUNT_OHM; // mV / ohm = mA
    *power_mw_manual = (*bus_v) * (*current_ma_manual);   // V * mA = mW

    return ESP_OK;
}

// =========================
// MAX30102 low-level
// =========================
static esp_err_t max30102_write_reg(uint8_t reg, uint8_t value)
{
    uint8_t data[2] = {reg, value};
    return i2c_master_write_to_device(
        I2C_MASTER_NUM,
        MAX30102_I2C_ADDR,
        data,
        sizeof(data),
        pdMS_TO_TICKS(I2C_MASTER_TIMEOUT_MS));
}

static esp_err_t max30102_read_reg(uint8_t reg, uint8_t *value)
{
    return i2c_master_write_read_device(
        I2C_MASTER_NUM,
        MAX30102_I2C_ADDR,
        &reg,
        1,
        value,
        1,
        pdMS_TO_TICKS(I2C_MASTER_TIMEOUT_MS));
}

static esp_err_t max30102_read_multi(uint8_t reg, uint8_t *buf, size_t len)
{
    return i2c_master_write_read_device(
        I2C_MASTER_NUM,
        MAX30102_I2C_ADDR,
        &reg,
        1,
        buf,
        len,
        pdMS_TO_TICKS(I2C_MASTER_TIMEOUT_MS));
}

static esp_err_t max30102_reset(void)
{
    ESP_ERROR_CHECK(max30102_write_reg(REG_MODE_CONFIG, 0x40));
    vTaskDelay(pdMS_TO_TICKS(100));
    return ESP_OK;
}

static esp_err_t max30102_apply_profile(const max30102_profile_t *profile)
{
    if (profile == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    ESP_ERROR_CHECK(max30102_reset());

    ESP_ERROR_CHECK(max30102_write_reg(REG_INTR_ENABLE_1, 0x00));
    ESP_ERROR_CHECK(max30102_write_reg(REG_INTR_ENABLE_2, 0x00));

    ESP_ERROR_CHECK(max30102_write_reg(REG_FIFO_WR_PTR, 0x00));
    ESP_ERROR_CHECK(max30102_write_reg(REG_OVF_COUNTER, 0x00));
    ESP_ERROR_CHECK(max30102_write_reg(REG_FIFO_RD_PTR, 0x00));

    ESP_ERROR_CHECK(max30102_write_reg(REG_FIFO_CONFIG, profile->fifo_config));
    ESP_ERROR_CHECK(max30102_write_reg(REG_SPO2_CONFIG, profile->spo2_config));
    ESP_ERROR_CHECK(max30102_write_reg(REG_LED1_PA, profile->led1_pa));
    ESP_ERROR_CHECK(max30102_write_reg(REG_LED2_PA, profile->led2_pa));
    ESP_ERROR_CHECK(max30102_write_reg(REG_MODE_CONFIG, profile->mode_config));

    max30102_dump_profile_regs(profile->name);

    return ESP_OK;
}

static void max30102_dump_profile_regs(const char *name)
{
    uint8_t fifo_cfg = 0;
    uint8_t spo2_cfg = 0;
    uint8_t led1 = 0;
    uint8_t led2 = 0;
    uint8_t mode = 0;

    if (max30102_read_reg(REG_FIFO_CONFIG, &fifo_cfg) != ESP_OK)
    {
        return;
    }
    if (max30102_read_reg(REG_SPO2_CONFIG, &spo2_cfg) != ESP_OK)
    {
        return;
    }
    if (max30102_read_reg(REG_LED1_PA, &led1) != ESP_OK)
    {
        return;
    }
    if (max30102_read_reg(REG_LED2_PA, &led2) != ESP_OK)
    {
        return;
    }
    if (max30102_read_reg(REG_MODE_CONFIG, &mode) != ESP_OK)
    {
        return;
    }

    ESP_LOGI(TAG,
             "[%s] FIFO=0x%02X SPO2=0x%02X LED1=0x%02X LED2=0x%02X MODE=0x%02X",
             (name != NULL) ? name : "profile",
             fifo_cfg,
             spo2_cfg,
             led1,
             led2,
             mode);
}

static uint32_t millis_now(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000ULL);
}

static void log_csv_header(void)
{
    printf("timestamp_ms,state_id,profile_id,quality_pass,difficulty_proxy,red,ir,bus_v,current_ma,power_mw\n");
}

static bool max30102_data_available(void)
{
    uint8_t wr_ptr = 0, rd_ptr = 0;
    if (max30102_read_reg(REG_FIFO_WR_PTR, &wr_ptr) != ESP_OK)
        return false;
    if (max30102_read_reg(REG_FIFO_RD_PTR, &rd_ptr) != ESP_OK)
        return false;
    return (wr_ptr != rd_ptr);
}

static esp_err_t max30102_read_sample(uint32_t *red, uint32_t *ir)
{
    uint8_t raw[6];
    ESP_ERROR_CHECK(max30102_read_multi(REG_FIFO_DATA, raw, 6));

    uint32_t red_raw = ((uint32_t)raw[0] << 16) |
                       ((uint32_t)raw[1] << 8) |
                       ((uint32_t)raw[2]);

    uint32_t ir_raw = ((uint32_t)raw[3] << 16) |
                      ((uint32_t)raw[4] << 8) |
                      ((uint32_t)raw[5]);

    red_raw &= 0x03FFFF;
    ir_raw &= 0x03FFFF;

    *red = red_raw;
    *ir = ir_raw;
    return ESP_OK;
}

void app_main(void)
{
    ESP_LOGI(TAG, "==== MAX30102 RAW LOGGER START ====");

    ESP_ERROR_CHECK(i2c_master_init());

    // Check INA219
    uint16_t ina_cfg = 0;
    ESP_ERROR_CHECK(ina219_read_reg16(INA219_REG_CONFIG, &ina_cfg));
    ESP_LOGI(TAG, "INA219 found, CONFIG(before)=0x%04X", ina_cfg);
    ESP_ERROR_CHECK(ina219_init());

    // Check MAX30102
    uint8_t part_id = 0;
    ESP_ERROR_CHECK(max30102_read_reg(REG_PART_ID, &part_id));
    ESP_LOGI(TAG, "MAX30102 PART_ID=0x%02X", part_id);

    size_t active_profile_idx = 0U;
#if RUN_MODE == RUN_MODE_ADAPTIVE
    active_profile_idx = ADAPTIVE_PROFILE_NORMAL_IDX;
#else
    active_profile_idx = (ACTIVE_PROFILE_INDEX < PROFILE_TABLE_SIZE) ? ACTIVE_PROFILE_INDEX : 0U;
#endif

    const max30102_profile_t *active_profile = PROFILE_TABLE[active_profile_idx];
    ESP_ERROR_CHECK(max30102_apply_profile(active_profile));
    ESP_LOGI(TAG, "MAX30102 profile applied: %s", active_profile->name);

#if RUN_MODE == RUN_MODE_ADAPTIVE
    ESP_LOGI(TAG,
             "Adaptive scheduler mode (2-state: normal=%s, high=%s)",
             PROFILE_TABLE[ADAPTIVE_PROFILE_NORMAL_IDX]->name,
             PROFILE_TABLE[ADAPTIVE_PROFILE_HIGH_IDX]->name);
#else
    ESP_LOGI(TAG, "Fixed profile mode (ACTIVE_PROFILE_INDEX=%u)", (unsigned int)active_profile_idx);
#endif

    log_csv_header();

    float last_bus_v = 0.0f;
    float last_i_man = 0.0f;
    float last_p_man = 0.0f;
    uint32_t last_ina_read_ms = 0;

    scheduler_init(&g_scheduler, state_from_profile(active_profile), active_profile);

    while (1)
    {
        uint32_t now_ms = millis_now();

        if ((now_ms - last_ina_read_ms) >= 100U)
        {
            float shunt_mv = 0.0f;
            float i_reg = 0.0f;
            float p_reg = 0.0f;
            last_ina_read_ms = now_ms;

            esp_err_t ina_err = ina219_read_all(&last_bus_v, &shunt_mv, &i_reg, &p_reg, &last_i_man, &last_p_man);
            if (ina_err != ESP_OK)
            {
                ESP_LOGW(TAG, "INA219 read failed: %s", esp_err_to_name(ina_err));
            }
        }

        while (max30102_data_available())
        {
            uint32_t red = 0;
            uint32_t ir = 0;
            if (max30102_read_sample(&red, &ir) != ESP_OK)
            {
                break;
            }

#if RUN_MODE == RUN_MODE_ADAPTIVE
            scheduler_push_sample(&g_scheduler, ir);
            if (scheduler_window_ready(&g_scheduler))
            {
                uint8_t quality_pass = 0U;
                float difficulty_proxy = 1.0f;
                scheduler_compute_window_metrics(&g_scheduler, &quality_pass, &difficulty_proxy);
                scheduler_maybe_switch(&g_scheduler,
                                       quality_pass,
                                       g_scheduler.last_ac_best,
                                       difficulty_proxy,
                                       &active_profile,
                                       &active_profile_idx);
                scheduler_reset_window(&g_scheduler);
            }
#endif

            uint32_t ts = millis_now();
            uint8_t state_id = (uint8_t)g_scheduler.state;
            uint8_t quality_pass_log = g_scheduler.last_quality_pass;
            float difficulty_proxy_log = g_scheduler.last_difficulty_proxy;

            printf("%" PRIu32 ",%u,%u,%u,%.3f,%" PRIu32 ",%" PRIu32 ",%.3f,%.3f,%.3f\n",
                   ts,
                   state_id,
                   active_profile->profile_id,
                   quality_pass_log,
                   (double)difficulty_proxy_log,
                   red,
                   ir,
                   last_bus_v,
                   last_i_man,
                   last_p_man);
        }

        vTaskDelay(pdMS_TO_TICKS(1));
    }
}