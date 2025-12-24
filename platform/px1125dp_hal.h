/**
 * @file px1125dp_hal.h
 * @brief Platform Abstraction Layer Header for PX1125DP
 */

#ifndef PX1125DP_HAL_H
#define PX1125DP_HAL_H

#include "../core/px1125dp.h"

#ifdef __cplusplus
extern "C" {
#endif

/*******************************************************************************
 * Platform Detection
 ******************************************************************************/

#if defined(ESP_PLATFORM) || defined(ESP32)
    #define PX1125DP_PLATFORM_ESP32
#elif defined(STM32F0) || defined(STM32F1) || defined(STM32F2) || defined(STM32F3) || \
      defined(STM32F4) || defined(STM32F7) || defined(STM32H7) || defined(STM32L0) || \
      defined(STM32L1) || defined(STM32L4) || defined(STM32G0) || defined(STM32G4)
    #define PX1125DP_PLATFORM_STM32
#endif

/*******************************************************************************
 * Platform Configuration
 ******************************************************************************/

/** ESP32 Configuration */
typedef struct {
    int uart_num;           /**< UART peripheral number (0, 1, 2) */
    int tx_pin;             /**< TX GPIO pin */
    int rx_pin;             /**< RX GPIO pin */
    uint32_t baud_rate;     /**< Baud rate (default: 115200) */
    int rx_buffer_size;     /**< RX ring buffer size (default: 1024) */
    int tx_buffer_size;     /**< TX ring buffer size (default: 256) */
    bool enable_pps;        /**< Enable PPS interrupt */
    int pps_pin;            /**< PPS GPIO pin (if enabled) */
} px1125dp_esp32_config_t;

/** STM32 Configuration */
typedef struct {
    void *huart;            /**< Pointer to UART_HandleTypeDef */
    uint32_t baud_rate;     /**< Baud rate (default: 115200) */
    bool use_dma;           /**< Use DMA for UART reception */
    bool use_it;            /**< Use interrupt-based reception */
    uint8_t *dma_buffer;    /**< DMA buffer (if use_dma=true) */
    uint16_t dma_buffer_size; /**< DMA buffer size */
    bool enable_pps;        /**< Enable PPS interrupt */
    void *pps_gpio;         /**< PPS GPIO port (if enabled) */
    uint16_t pps_pin;       /**< PPS GPIO pin (if enabled) */
} px1125dp_stm32_config_t;

/*******************************************************************************
 * Platform-Specific Initialization
 ******************************************************************************/

#ifdef PX1125DP_PLATFORM_ESP32

/**
 * @brief Initialize PX1125DP with ESP32 HAL
 * @param handle Pointer to handle structure
 * @param config ESP32-specific configuration
 * @return PX1125DP_OK on success
 */
px1125dp_err_t px1125dp_esp32_init(px1125dp_handle_t *handle, 
                                    const px1125dp_esp32_config_t *config);

/**
 * @brief Get default ESP32 configuration
 * @param config Pointer to config structure to fill
 */
void px1125dp_esp32_get_default_config(px1125dp_esp32_config_t *config);

/**
 * @brief De-initialize ESP32 HAL
 * @param handle Pointer to handle structure
 */
void px1125dp_esp32_deinit(px1125dp_handle_t *handle);

/**
 * @brief Create FreeRTOS task for continuous processing
 * @param handle Pointer to handle structure
 * @param task_name Task name
 * @param stack_size Stack size in bytes
 * @param priority Task priority
 * @return PX1125DP_OK on success
 */
px1125dp_err_t px1125dp_esp32_start_task(px1125dp_handle_t *handle,
                                          const char *task_name,
                                          uint32_t stack_size,
                                          uint8_t priority);

/**
 * @brief Stop processing task
 * @param handle Pointer to handle structure
 */
void px1125dp_esp32_stop_task(px1125dp_handle_t *handle);

#endif /* PX1125DP_PLATFORM_ESP32 */

#ifdef PX1125DP_PLATFORM_STM32

/**
 * @brief Initialize PX1125DP with STM32 HAL
 * @param handle Pointer to handle structure
 * @param config STM32-specific configuration
 * @return PX1125DP_OK on success
 */
px1125dp_err_t px1125dp_stm32_init(px1125dp_handle_t *handle,
                                    const px1125dp_stm32_config_t *config);

/**
 * @brief Get default STM32 configuration
 * @param config Pointer to config structure to fill
 */
void px1125dp_stm32_get_default_config(px1125dp_stm32_config_t *config);

/**
 * @brief De-initialize STM32 HAL
 * @param handle Pointer to handle structure
 */
void px1125dp_stm32_deinit(px1125dp_handle_t *handle);

/**
 * @brief Process received data (call from UART IRQ or DMA callback)
 * @param handle Pointer to handle structure
 * @param data Received data buffer
 * @param len Number of bytes received
 * @return Number of messages parsed
 */
int px1125dp_stm32_rx_callback(px1125dp_handle_t *handle, 
                                const uint8_t *data, uint16_t len);

/**
 * @brief Start DMA circular reception
 * @param handle Pointer to handle structure
 * @return PX1125DP_OK on success
 */
px1125dp_err_t px1125dp_stm32_start_dma(px1125dp_handle_t *handle);

/**
 * @brief Process DMA buffer (call from HAL_UART_RxCpltCallback or idle line interrupt)
 * @param handle Pointer to handle structure
 * @return Number of messages parsed
 */
int px1125dp_stm32_process_dma(px1125dp_handle_t *handle);

#endif /* PX1125DP_PLATFORM_STM32 */

/*******************************************************************************
 * Generic HAL Creation Helpers
 ******************************************************************************/

/**
 * @brief Create HAL structure with null implementations
 * @param hal Pointer to HAL structure to fill
 */
void px1125dp_hal_init_null(px1125dp_hal_t *hal);

/**
 * @brief Set HAL UART functions
 * @param hal Pointer to HAL structure
 * @param init UART initialization function
 * @param write UART write function
 * @param read UART read function
 * @param available UART data available function
 * @param flush UART flush function
 */
void px1125dp_hal_set_uart(px1125dp_hal_t *hal,
                           int (*init)(uint32_t baud_rate),
                           int (*write)(const uint8_t *data, size_t len),
                           int (*read)(uint8_t *data, size_t max_len),
                           int (*available)(void),
                           void (*flush)(void));

/**
 * @brief Set HAL timing functions
 * @param hal Pointer to HAL structure
 * @param get_time_ms Function to get system time in milliseconds
 * @param delay_ms Function to delay in milliseconds
 */
void px1125dp_hal_set_timing(px1125dp_hal_t *hal,
                             uint32_t (*get_time_ms)(void),
                             void (*delay_ms)(uint32_t ms));

/**
 * @brief Set HAL mutex functions (for thread safety)
 * @param hal Pointer to HAL structure
 * @param lock Mutex lock function
 * @param unlock Mutex unlock function
 */
void px1125dp_hal_set_mutex(px1125dp_hal_t *hal,
                            void (*lock)(void),
                            void (*unlock)(void));

#ifdef __cplusplus
}
#endif

#endif /* PX1125DP_HAL_H */
