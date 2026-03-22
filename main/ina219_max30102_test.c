#include <stdio.h>
#include <stdint.h>
#include <inttypes.h>
#include <stdbool.h>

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
    uint8_t profile_id;
    const char *name;
} max30102_profile_t;

static const max30102_profile_t PROFILE_100SPS_MED = {
    .fifo_config = 0x50,
    .spo2_config = 0x27,
    .led1_pa = 0x24,
    .led2_pa = 0x24,
    .mode_config = 0x03,
    .profile_id = 0,
    .name = "100sps_med",
};

static const max30102_profile_t PROFILE_25SPS_LOW = {
    .fifo_config = 0x30,
    .spo2_config = 0x23,
    .led1_pa = 0x0C,
    .led2_pa = 0x0C,
    .mode_config = 0x03,
    .profile_id = 1,
    .name = "25sps_low",
};

static const max30102_profile_t PROFILE_50SPS_MED = {
    .fifo_config = 0x50,
    .spo2_config = 0x25,
    .led1_pa = 0x18,
    .led2_pa = 0x18,
    .mode_config = 0x03,
    .profile_id = 2,
    .name = "50sps_med",
};

#define ACTIVE_PROFILE_INDEX 2 // 0=100sps_med, 1=25sps_low, 2=50sps_med

static const max30102_profile_t *const PROFILE_TABLE[] = {
    &PROFILE_100SPS_MED,
    &PROFILE_25SPS_LOW,
    &PROFILE_50SPS_MED,
};

static const size_t PROFILE_TABLE_SIZE = sizeof(PROFILE_TABLE) / sizeof(PROFILE_TABLE[0]);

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
    uint16_t raw_bus = 0, raw_power = 0;
    int16_t raw_shunt = 0, raw_current = 0;

    // bus voltage
    {
        uint16_t raw;
        ESP_ERROR_CHECK(ina219_read_reg16(INA219_REG_BUS_V, &raw));
        raw_bus = raw;
        uint16_t bus_raw = raw >> 3;
        *bus_v = bus_raw * 0.004f;
    }

    // shunt voltage
    {
        uint16_t raw_u16;
        ESP_ERROR_CHECK(ina219_read_reg16(INA219_REG_SHUNT_V, &raw_u16));
        raw_shunt = (int16_t)raw_u16;
        *shunt_mv = raw_shunt * 0.01f;
    }

    // current register
    {
        uint16_t raw_u16;
        ESP_ERROR_CHECK(ina219_read_reg16(INA219_REG_CURRENT, &raw_u16));
        raw_current = (int16_t)raw_u16;
        *current_ma_reg = raw_current * (INA219_CURRENT_LSB_A * 1000.0f);
    }

    // power register
    {
        uint16_t raw_u16;
        ESP_ERROR_CHECK(ina219_read_reg16(INA219_REG_POWER, &raw_u16));
        raw_power = raw_u16;
        *power_mw_reg = raw_power * 2.0f;
    }

    // manual calculation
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

    return ESP_OK;
}

static uint32_t millis_now(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000ULL);
}

static void log_csv_header(void)
{
    printf("timestamp_ms,profile_id,red,ir,bus_v,current_ma,power_mw\n");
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

    size_t active_profile_idx = (ACTIVE_PROFILE_INDEX < PROFILE_TABLE_SIZE) ? ACTIVE_PROFILE_INDEX : 0U;
    const max30102_profile_t *active_profile = PROFILE_TABLE[active_profile_idx];
    ESP_ERROR_CHECK(max30102_apply_profile(active_profile));
    ESP_LOGI(TAG, "MAX30102 profile applied: %s", active_profile->name);
    ESP_LOGI(TAG, "Fixed profile mode (ACTIVE_PROFILE_INDEX=%u)", (unsigned int)active_profile_idx);

    log_csv_header();

    float last_bus_v = 0.0f;
    float last_i_man = 0.0f;
    float last_p_man = 0.0f;
    uint32_t last_ina_read_ms = 0;

    while (1)
    {
        uint32_t now_ms = millis_now();

        if ((now_ms - last_ina_read_ms) >= 100U)
        {
            float shunt_mv = 0.0f;
            float i_reg = 0.0f;
            float p_reg = 0.0f;

            if (ina219_read_all(&last_bus_v, &shunt_mv, &i_reg, &p_reg, &last_i_man, &last_p_man) == ESP_OK)
            {
                last_ina_read_ms = now_ms;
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

            uint32_t ts = millis_now();
            printf("%" PRIu32 ",%u,%" PRIu32 ",%" PRIu32 ",%.3f,%.3f,%.3f\n",
                   ts,
                   active_profile->profile_id,
                   red,
                   ir,
                   last_bus_v,
                   last_i_man,
                   last_p_man);
        }

        vTaskDelay(pdMS_TO_TICKS(1));
    }
}