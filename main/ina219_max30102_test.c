#include <stdio.h>
#include <stdint.h>
#include <inttypes.h>
#include <stdbool.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/i2c.h"
#include "esp_err.h"
#include "esp_log.h"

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

    // bus
    {
        uint16_t raw;
        ESP_ERROR_CHECK(ina219_read_reg16(INA219_REG_BUS_V, &raw));
        raw_bus = raw;
        uint16_t bus_raw = raw >> 3;
        *bus_v = bus_raw * 0.004f;
    }

    // shunt
    {
        uint16_t raw_u16;
        ESP_ERROR_CHECK(ina219_read_reg16(INA219_REG_SHUNT_V, &raw_u16));
        raw_shunt = (int16_t)raw_u16;
        *shunt_mv = raw_shunt * 0.01f;
    }

    // current reg
    {
        uint16_t raw_u16;
        ESP_ERROR_CHECK(ina219_read_reg16(INA219_REG_CURRENT, &raw_u16));
        raw_current = (int16_t)raw_u16;
        *current_ma_reg = raw_current * (INA219_CURRENT_LSB_A * 1000.0f);
    }

    // power reg
    {
        uint16_t raw_u16;
        ESP_ERROR_CHECK(ina219_read_reg16(INA219_REG_POWER, &raw_u16));
        raw_power = raw_u16;
        *power_mw_reg = raw_power * 2.0f;
    }

    // manual
    *current_ma_manual = (*shunt_mv) / INA219_RSHUNT_OHM;
    *power_mw_manual = (*bus_v) * (*current_ma_manual);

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

static esp_err_t max30102_init_default(void)
{
    ESP_ERROR_CHECK(max30102_reset());

    ESP_ERROR_CHECK(max30102_write_reg(REG_INTR_ENABLE_1, 0x00));
    ESP_ERROR_CHECK(max30102_write_reg(REG_INTR_ENABLE_2, 0x00));

    ESP_ERROR_CHECK(max30102_write_reg(REG_FIFO_WR_PTR, 0x00));
    ESP_ERROR_CHECK(max30102_write_reg(REG_OVF_COUNTER, 0x00));
    ESP_ERROR_CHECK(max30102_write_reg(REG_FIFO_RD_PTR, 0x00));

    // averaging = 4, rollover enable
    ESP_ERROR_CHECK(max30102_write_reg(REG_FIFO_CONFIG, 0x50));

    // ADC range=4096nA, sample rate=100sps, pulse width=411us(18-bit)
    ESP_ERROR_CHECK(max30102_write_reg(REG_SPO2_CONFIG, 0x27));

    // medium LED current
    ESP_ERROR_CHECK(max30102_write_reg(REG_LED1_PA, 0x24));
    ESP_ERROR_CHECK(max30102_write_reg(REG_LED2_PA, 0x24));

    // SpO2 mode: RED + IR
    ESP_ERROR_CHECK(max30102_write_reg(REG_MODE_CONFIG, 0x03));

    return ESP_OK;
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
    ESP_LOGI(TAG, "==== INA219 + MAX30102 demo start ====");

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

    // Measure power before MAX30102 active
    float bus_v, shunt_mv, current_ma_reg, power_mw_reg, current_ma_manual, power_mw_manual;
    ESP_ERROR_CHECK(ina219_read_all(&bus_v, &shunt_mv, &current_ma_reg, &power_mw_reg,
                                    &current_ma_manual, &power_mw_manual));
    ESP_LOGI(TAG, "Before MAX init: BUS=%.3fV SHUNT=%.3fmV I_MAN=%.3fmA P_MAN=%.3fmW",
             bus_v, shunt_mv, current_ma_manual, power_mw_manual);

    // Init MAX30102 (this should increase power consumption)
    ESP_ERROR_CHECK(max30102_init_default());
    ESP_LOGI(TAG, "MAX30102 init done");

    uint32_t latest_red = 0;
    uint32_t latest_ir = 0;
    int print_count = 0;

    while (1)
    {
        if (max30102_data_available())
        {
            uint32_t r_temp = 0, i_temp = 0;
            if (max30102_read_sample(&r_temp, &i_temp) == ESP_OK)
            {
                latest_red = r_temp;
                latest_ir = i_temp;
            }
        }

        print_count++;
        if (print_count >= 50)
        {
            print_count = 0;

            float bus_v, shunt_mv, i_reg, p_reg, i_man, p_man;

            ina219_read_all(&bus_v, &shunt_mv, &i_reg, &p_reg, &i_man, &p_man);

            printf("BUS=%.3fV, SHUNT=%.3fmV, I_REG=%.3fmA, P_REG=%.3fmW, "
                   "I_MAN=%.3fmA, P_MAN=%.3fmW, RED=%" PRIu32 ", IR=%" PRIu32 "\n",
                   bus_v, shunt_mv, i_reg, p_reg, i_man, p_man,
                   latest_red, latest_ir);
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}