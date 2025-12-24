/**
 * @file px1125dp_esp32.c
 * @brief ESP32 Platform Implementation for PX1125DP
 * 
 * This implementation uses ESP-IDF UART driver with FreeRTOS support.
 * Compatible with ESP32, ESP32-S2, ESP32-S3, ESP32-C3
 */

#if defined(ESP_PLATFORM) || defined(ESP32)

#include "../px1125dp_hal.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include <string.h>

/*******************************************************************************
 * Logging
 ******************************************************************************/
static const char *TAG = "PX1125DP";

/*******************************************************************************
 * Internal State
 ******************************************************************************/
typedef struct {
    int uart_num;
    SemaphoreHandle_t mutex;
    TaskHandle_t task_handle;
    bool task_running;
    int pps_pin;
    volatile uint32_t pps_count;
    volatile uint64_t last_pps_time_us;
} px1125dp_esp32_ctx_t;

static px1125dp_esp32_ctx_t esp32_ctx = {0};

/*******************************************************************************
 * HAL Function Implementations
 ******************************************************************************/

static int esp32_uart_init(uint32_t baud_rate) {
    /* UART is already initialized in px1125dp_esp32_init */
    (void)baud_rate;
    return 0;
}

static int esp32_uart_write(const uint8_t *data, size_t len) {
    return uart_write_bytes(esp32_ctx.uart_num, (const char *)data, len);
}

static int esp32_uart_read(uint8_t *data, size_t max_len) {
    return uart_read_bytes(esp32_ctx.uart_num, data, max_len, 0);
}

static int esp32_uart_available(void) {
    size_t available = 0;
    uart_get_buffered_data_len(esp32_ctx.uart_num, &available);
    return (int)available;
}

static void esp32_uart_flush(void) {
    uart_flush(esp32_ctx.uart_num);
}

static uint32_t esp32_get_time_ms(void) {
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static void esp32_delay_ms(uint32_t ms) {
    vTaskDelay(pdMS_TO_TICKS(ms));
}

static void esp32_mutex_lock(void) {
    if (esp32_ctx.mutex) {
        xSemaphoreTake(esp32_ctx.mutex, portMAX_DELAY);
    }
}

static void esp32_mutex_unlock(void) {
    if (esp32_ctx.mutex) {
        xSemaphoreGive(esp32_ctx.mutex);
    }
}

/*******************************************************************************
 * PPS Interrupt Handler
 ******************************************************************************/

static void IRAM_ATTR pps_isr_handler(void *arg) {
    esp32_ctx.pps_count++;
    esp32_ctx.last_pps_time_us = esp_timer_get_time();
}

/*******************************************************************************
 * Background Processing Task
 ******************************************************************************/

static void px1125dp_task(void *param) {
    px1125dp_handle_t *handle = (px1125dp_handle_t *)param;
    
    ESP_LOGI(TAG, "Processing task started");
    esp32_ctx.task_running = true;
    
    while (esp32_ctx.task_running) {
        int processed = px1125dp_process(handle);
        
        if (processed == 0) {
            /* No data, yield to other tasks */
            vTaskDelay(pdMS_TO_TICKS(1));
        }
    }
    
    ESP_LOGI(TAG, "Processing task stopped");
    esp32_ctx.task_handle = NULL;
    vTaskDelete(NULL);
}

/*******************************************************************************
 * Public Functions
 ******************************************************************************/

void px1125dp_esp32_get_default_config(px1125dp_esp32_config_t *config) {
    if (!config) return;
    
    config->uart_num = UART_NUM_1;
    config->tx_pin = GPIO_NUM_17;
    config->rx_pin = GPIO_NUM_16;
    config->baud_rate = 115200;
    config->rx_buffer_size = 1024;
    config->tx_buffer_size = 256;
    config->enable_pps = false;
    config->pps_pin = -1;
}

px1125dp_err_t px1125dp_esp32_init(px1125dp_handle_t *handle, 
                                    const px1125dp_esp32_config_t *config) {
    if (!handle || !config) {
        return PX1125DP_ERR_NULL_PTR;
    }
    
    /* Store UART number */
    esp32_ctx.uart_num = config->uart_num;
    esp32_ctx.task_running = false;
    esp32_ctx.task_handle = NULL;
    
    /* Configure UART */
    uart_config_t uart_config = {
        .baud_rate = (int)config->baud_rate,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    
    esp_err_t err;
    
    err = uart_driver_install(config->uart_num, 
                               config->rx_buffer_size, 
                               config->tx_buffer_size, 
                               0, NULL, 0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to install UART driver: %s", esp_err_to_name(err));
        return PX1125DP_ERR_HAL;
    }
    
    err = uart_param_config(config->uart_num, &uart_config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure UART: %s", esp_err_to_name(err));
        uart_driver_delete(config->uart_num);
        return PX1125DP_ERR_HAL;
    }
    
    err = uart_set_pin(config->uart_num, 
                        config->tx_pin, 
                        config->rx_pin, 
                        UART_PIN_NO_CHANGE, 
                        UART_PIN_NO_CHANGE);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to set UART pins: %s", esp_err_to_name(err));
        uart_driver_delete(config->uart_num);
        return PX1125DP_ERR_HAL;
    }
    
    /* Create mutex for thread safety */
    esp32_ctx.mutex = xSemaphoreCreateMutex();
    if (!esp32_ctx.mutex) {
        ESP_LOGE(TAG, "Failed to create mutex");
        uart_driver_delete(config->uart_num);
        return PX1125DP_ERR_HAL;
    }
    
    /* Configure PPS interrupt if enabled */
    if (config->enable_pps && config->pps_pin >= 0) {
        esp32_ctx.pps_pin = config->pps_pin;
        esp32_ctx.pps_count = 0;
        
        gpio_config_t pps_config = {
            .pin_bit_mask = (1ULL << config->pps_pin),
            .mode = GPIO_MODE_INPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_ENABLE,
            .intr_type = GPIO_INTR_POSEDGE,
        };
        gpio_config(&pps_config);
        gpio_install_isr_service(0);
        gpio_isr_handler_add(config->pps_pin, pps_isr_handler, NULL);
        
        ESP_LOGI(TAG, "PPS enabled on GPIO %d", config->pps_pin);
    }
    
    /* Setup HAL */
    px1125dp_hal_t hal = {
        .uart_init = esp32_uart_init,
        .uart_write = esp32_uart_write,
        .uart_read = esp32_uart_read,
        .uart_available = esp32_uart_available,
        .uart_flush = esp32_uart_flush,
        .get_time_ms = esp32_get_time_ms,
        .delay_ms = esp32_delay_ms,
        .mutex_lock = esp32_mutex_lock,
        .mutex_unlock = esp32_mutex_unlock,
    };
    
    px1125dp_err_t result = px1125dp_init(handle, &hal);
    if (result != PX1125DP_OK) {
        vSemaphoreDelete(esp32_ctx.mutex);
        uart_driver_delete(config->uart_num);
        return result;
    }
    
    ESP_LOGI(TAG, "Initialized on UART%d (TX:%d, RX:%d, %lu baud)",
             config->uart_num, config->tx_pin, config->rx_pin, config->baud_rate);
    
    return PX1125DP_OK;
}

void px1125dp_esp32_deinit(px1125dp_handle_t *handle) {
    /* Stop task if running */
    px1125dp_esp32_stop_task(handle);
    
    /* Cleanup */
    if (esp32_ctx.mutex) {
        vSemaphoreDelete(esp32_ctx.mutex);
        esp32_ctx.mutex = NULL;
    }
    
    uart_driver_delete(esp32_ctx.uart_num);
    
    /* Deinit core */
    px1125dp_deinit(handle);
    
    ESP_LOGI(TAG, "Deinitialized");
}

px1125dp_err_t px1125dp_esp32_start_task(px1125dp_handle_t *handle,
                                          const char *task_name,
                                          uint32_t stack_size,
                                          uint8_t priority) {
    if (!handle) {
        return PX1125DP_ERR_NULL_PTR;
    }
    
    if (esp32_ctx.task_handle) {
        ESP_LOGW(TAG, "Task already running");
        return PX1125DP_OK;
    }
    
    const char *name = task_name ? task_name : "px1125dp_task";
    uint32_t stack = stack_size > 0 ? stack_size : 4096;
    
    BaseType_t result = xTaskCreate(px1125dp_task, name, stack, handle, 
                                     priority, &esp32_ctx.task_handle);
    if (result != pdPASS) {
        ESP_LOGE(TAG, "Failed to create task");
        return PX1125DP_ERR_HAL;
    }
    
    return PX1125DP_OK;
}

void px1125dp_esp32_stop_task(px1125dp_handle_t *handle) {
    (void)handle;
    
    if (esp32_ctx.task_running) {
        esp32_ctx.task_running = false;
        
        /* Wait for task to exit */
        while (esp32_ctx.task_handle) {
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }
}

/*******************************************************************************
 * ESP32-Specific Utility Functions
 ******************************************************************************/

/**
 * @brief Get PPS count since initialization
 */
uint32_t px1125dp_esp32_get_pps_count(void) {
    return esp32_ctx.pps_count;
}

/**
 * @brief Get timestamp of last PPS pulse (microseconds)
 */
uint64_t px1125dp_esp32_get_last_pps_time(void) {
    return esp32_ctx.last_pps_time_us;
}

/**
 * @brief Set UART baud rate at runtime
 */
px1125dp_err_t px1125dp_esp32_set_baud_rate(uint32_t baud_rate) {
    esp_err_t err = uart_set_baudrate(esp32_ctx.uart_num, baud_rate);
    return (err == ESP_OK) ? PX1125DP_OK : PX1125DP_ERR_HAL;
}

#endif /* ESP_PLATFORM || ESP32 */
