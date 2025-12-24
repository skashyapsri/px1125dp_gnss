/**
 * @file main.c
 * @brief ESP32 Example for PX1125DP GNSS Library
 * 
 * This example demonstrates:
 * - Basic initialization
 * - Callback-based data handling
 * - Background processing task
 * - Position, IMU, and barometer data access
 * 
 * Hardware connections (24-pin module):
 * - ESP32 GPIO17 (TX) -> PX1125DP RXD (Pin 21)
 * - ESP32 GPIO16 (RX) -> PX1125DP TXD (Pin 20)
 * - ESP32 GPIO4 (optional) -> PX1125DP 1PPS (Pin 3)
 * - ESP32 3.3V -> PX1125DP VCC (Pin 23)
 * - ESP32 GND -> PX1125DP GND (Pin 10/12/13/24)
 * - Optional: V_BCKP (Pin 22) for fast startup & DR calibration retention
 * - Optional: ODOMETER (Pin 4) and DIRECTION (Pin 15) for ADR mode
 */

#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

#include "px1125dp.h"
#include "platform/px1125dp_hal.h"

/*******************************************************************************
 * Configuration
 ******************************************************************************/
#define GPS_UART_NUM        UART_NUM_1
#define GPS_TX_PIN          17
#define GPS_RX_PIN          16
#define GPS_PPS_PIN         4
#define GPS_BAUD_RATE       115200

#define PRINT_INTERVAL_MS   1000

static const char *TAG = "GPS_EXAMPLE";

/*******************************************************************************
 * Global Variables
 ******************************************************************************/
static px1125dp_handle_t gps_handle;

/*******************************************************************************
 * Callbacks
 ******************************************************************************/

static void on_gga(const px1125dp_gga_t *data, void *user_data) {
    (void)user_data;
    
    if (data->valid) {
        ESP_LOGI(TAG, "GGA: Lat=%.6f, Lon=%.6f, Alt=%.1fm, Sats=%d, HDOP=%.1f",
                 data->latitude.degrees,
                 data->longitude.degrees,
                 data->altitude,
                 data->satellites_used,
                 data->hdop);
    }
}

static void on_rmc(const px1125dp_rmc_t *data, void *user_data) {
    (void)user_data;
    
    if (data->valid) {
        ESP_LOGI(TAG, "RMC: Speed=%.1f km/h, Course=%.1f°, Date=%02d/%02d/%04d %02d:%02d:%02d",
                 data->speed_kmh,
                 data->course,
                 data->date.day, data->date.month, data->date.year,
                 data->time.hour, data->time.minute, data->time.second);
    }
}

static void on_attitude(const px1125dp_psti060_t *data, void *user_data) {
    (void)user_data;
    
    if (data->valid) {
        ESP_LOGI(TAG, "Attitude: Roll=%.1f°, Pitch=%.1f°, Heading=%.1f°",
                 data->roll, data->pitch, data->heading);
    }
}

static void on_imu(const px1125dp_psti071_t *data, void *user_data) {
    (void)user_data;
    
    if (data->valid) {
        ESP_LOGD(TAG, "IMU: Gyro=[%.2f, %.2f, %.2f] deg/s, Accel=[%.2f, %.2f, %.2f] m/s²",
                 data->gyro_x, data->gyro_y, data->gyro_z,
                 data->accel_x, data->accel_y, data->accel_z);
    }
}

static void on_baro(const px1125dp_psti068_t *data, void *user_data) {
    (void)user_data;
    
    if (data->valid) {
        ESP_LOGI(TAG, "Baro: Pressure=%.1f hPa, RefP=%.1f hPa, Alt=%.1fm (raw=%.1fm)",
                 data->pressure, data->ref_pressure, data->altitude, data->raw_altitude);
    }
}

static void on_dr_status(const px1125dp_psti20_t *data, void *user_data) {
    (void)user_data;
    
    ESP_LOGI(TAG, "DR Status: DR_Cal=%d, Gyro_Cal=%d, Sensor=%d, PosMode=%c, Backward=%d",
             data->dr_calibrated,
             data->gyro_calibrated,
             data->sensor_available,
             data->pos_mode,
             data->moving_backward);
    ESP_LOGI(TAG, "  GyroZ=%.2f deg/s, OdomScale=%.2f, Dist=%.2fm",
             data->z_rotation_rate,
             data->odom_scale,
             data->distance_per_sec);
}

/*******************************************************************************
 * Status Print Task
 ******************************************************************************/

static void status_print_task(void *param) {
    px1125dp_handle_t *handle = (px1125dp_handle_t *)param;
    
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(PRINT_INTERVAL_MS));
        
        const px1125dp_data_t *data = px1125dp_get_data(handle);
        
        ESP_LOGI(TAG, "=== GPS Status ===");
        ESP_LOGI(TAG, "Fix: %s", data->has_fix ? "YES" : "NO");
        ESP_LOGI(TAG, "Messages parsed: %lu, Errors: %lu, Checksum errors: %lu",
                 data->messages_parsed, data->parse_errors, data->checksum_errors);
        
        if (data->has_fix) {
            ESP_LOGI(TAG, "Position: %.6f, %.6f, Alt: %.1fm",
                     data->latitude, data->longitude, data->altitude);
            ESP_LOGI(TAG, "Speed: %.1f km/h, Heading: %.1f°",
                     data->speed_kmh, data->heading);
        }
        
        /* Print PPS count */
        ESP_LOGI(TAG, "PPS count: %lu", px1125dp_esp32_get_pps_count());
    }
}

/*******************************************************************************
 * Configuration Task
 ******************************************************************************/

static void configure_module(px1125dp_handle_t *handle) {
    ESP_LOGI(TAG, "Configuring PX1125DP...");
    
    /* Wait for module to be ready */
    vTaskDelay(pdMS_TO_TICKS(1000));
    
    /* Enable DR mode (ODR - odometer-less) */
    px1125dp_set_dr_mode(handle, 2);
    vTaskDelay(pdMS_TO_TICKS(100));
    
    /* Set navigation update rate to 10 Hz */
    px1125dp_set_update_rate(handle, 10);
    vTaskDelay(pdMS_TO_TICKS(100));
    
    /* Configure NMEA output rates */
    px1125dp_set_nmea_rate(handle, 1, 1, 1, 5, 5, 1);
    vTaskDelay(pdMS_TO_TICKS(100));
    
    /* Enable PSTI messages */
    px1125dp_set_psti_output(handle, 20, true);   /* DR status */
    px1125dp_set_psti_output(handle, 60, true);   /* Attitude */
    px1125dp_set_psti_output(handle, 68, true);   /* Barometer */
    px1125dp_set_psti_output(handle, 71, true);   /* Combined IMU */
    vTaskDelay(pdMS_TO_TICKS(100));
    
    /* Save configuration */
    px1125dp_save_config(handle);
    
    ESP_LOGI(TAG, "Configuration complete");
}

/*******************************************************************************
 * Main
 ******************************************************************************/

void app_main(void) {
    ESP_LOGI(TAG, "PX1125DP GNSS Example");
    ESP_LOGI(TAG, "Library version: %d.%d.%d",
             PX1125DP_VERSION_MAJOR, PX1125DP_VERSION_MINOR, PX1125DP_VERSION_PATCH);
    
    /* Get default configuration */
    px1125dp_esp32_config_t config;
    px1125dp_esp32_get_default_config(&config);
    
    /* Customize configuration */
    config.uart_num = GPS_UART_NUM;
    config.tx_pin = GPS_TX_PIN;
    config.rx_pin = GPS_RX_PIN;
    config.baud_rate = GPS_BAUD_RATE;
    config.rx_buffer_size = 2048;
    config.enable_pps = true;
    config.pps_pin = GPS_PPS_PIN;
    
    /* Initialize */
    px1125dp_err_t err = px1125dp_esp32_init(&gps_handle, &config);
    if (err != PX1125DP_OK) {
        ESP_LOGE(TAG, "Failed to initialize: %d", err);
        return;
    }
    
    /* Register callbacks */
    px1125dp_callbacks_t callbacks = {
        .on_gga = on_gga,
        .on_rmc = on_rmc,
        .on_attitude = on_attitude,
        .on_imu = on_imu,
        .on_baro = on_baro,
        .on_dr_status = on_dr_status,
        .user_data = NULL,
    };
    px1125dp_set_callbacks(&gps_handle, &callbacks);
    
    /* Start background processing task */
    err = px1125dp_esp32_start_task(&gps_handle, "gps_task", 4096, 5);
    if (err != PX1125DP_OK) {
        ESP_LOGE(TAG, "Failed to start task: %d", err);
        return;
    }
    
    /* Configure the module */
    configure_module(&gps_handle);
    
    /* Create status print task */
    xTaskCreate(status_print_task, "status_task", 4096, &gps_handle, 3, NULL);
    
    ESP_LOGI(TAG, "Running...");
}
