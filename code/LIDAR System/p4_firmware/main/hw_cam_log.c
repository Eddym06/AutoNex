#include "hw_cam_log.h"

#include <string.h>

#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "wro_config.h"

static const char *TAG = "camara";

static i2c_master_dev_handle_t s_dev;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static camera_table_t s_last;
static uint64_t s_last_us;
static volatile uint32_t s_tables, s_bytes, s_errors;

/* El S3 (esclavo) entrega bloques de 64 bytes: [largo, datos...]. */
static void rx_task(void *arg)
{
    (void)arg;
    static camera_table_decoder_t dec;
    static camera_table_t table;
    uint8_t buf[64];
    camera_table_decoder_reset(&dec);
    for (;;) {
        if (i2c_master_receive(s_dev, buf, sizeof(buf), 30) == ESP_OK) {
            const uint8_t len = buf[0];
            if (len > 0 && len < sizeof(buf)) {
                s_bytes += len;
                if (camera_table_decoder_feed(&dec, buf + 1, len, (uint64_t)esp_timer_get_time(), &table)) {
                    portENTER_CRITICAL(&s_mux);
                    s_last = table;
                    s_last_us = (uint64_t)esp_timer_get_time();
                    portEXIT_CRITICAL(&s_mux);
                    ++s_tables;
                }
            }
            vTaskDelay(pdMS_TO_TICKS(5));
        } else {
            ++s_errors;
            vTaskDelay(pdMS_TO_TICKS(100));     /* sin S3: no insistir a toda velocidad */
        }
    }
}

void hw_cam_log_init(void)
{
    const i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_NUM_1,
        .sda_io_num = CONFIG_WRO_CAM_I2C_SDA_GPIO,
        .scl_io_num = CONFIG_WRO_CAM_I2C_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t bus = NULL;
    const i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = CONFIG_WRO_CAM_I2C_ADDR,
        .scl_speed_hz = 400000,
    };
    if (i2c_new_master_bus(&bus_cfg, &bus) != ESP_OK || i2c_master_bus_add_device(bus, &dev_cfg, &s_dev) != ESP_OK) {
        ESP_LOGE(TAG, "bus I2C de la camara no disponible");
        return;
    }
    ESP_LOGI(TAG, "S3 por I2C (SDA %d, SCL %d, 0x%02X): %s", CONFIG_WRO_CAM_I2C_SDA_GPIO, CONFIG_WRO_CAM_I2C_SCL_GPIO,
             CONFIG_WRO_CAM_I2C_ADDR, i2c_master_probe(bus, CONFIG_WRO_CAM_I2C_ADDR, 50) == ESP_OK ? "responde" : "NO responde");
    xTaskCreatePinnedToCore(rx_task, "cam_log", 4096, NULL, 2, NULL, 1);
}

uint32_t hw_cam_log_last(camera_table_t *out)
{
    portENTER_CRITICAL(&s_mux);
    const uint64_t at = s_last_us;
    if (out) *out = s_last;
    portEXIT_CRITICAL(&s_mux);
    return at ? (uint32_t)(((uint64_t)esp_timer_get_time() - at) / 1000u) : UINT32_MAX;
}

void hw_cam_log_stats(uint32_t *tables, uint32_t *bytes, uint32_t *errors)
{
    *tables = s_tables;
    *bytes = s_bytes;
    *errors = s_errors;
}
