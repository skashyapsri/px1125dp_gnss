/**
 * @file main.c
 * @brief STM32 Example for PX1125DP GNSS Library
 * 
 * This example demonstrates:
 * - Initialization with STM32 HAL
 * - DMA-based UART reception
 * - IDLE line interrupt for efficient processing
 * - Polling and callback-based data access
 * 
 * Tested on: STM32F4, STM32L4, STM32G4
 * 
 * Hardware connections (24-pin module):
 * - USART1_TX (PA9)  -> PX1125DP RXD (Pin 21)
 * - USART1_RX (PA10) -> PX1125DP TXD (Pin 20)
 * - Optional: PA0 -> PX1125DP 1PPS (Pin 3)
 * - 3.3V -> PX1125DP VCC (Pin 23)
 * - GND -> PX1125DP GND (Pin 10/12/13/24)
 * - Optional: V_BCKP (Pin 22) for fast startup & DR calibration retention
 * 
 * CubeMX Configuration:
 * 1. Enable USART1 with DMA RX (circular mode)
 * 2. Set baud rate to 115200
 * 3. Enable USART1 global interrupt
 * 4. Enable DMA1 Stream5 (or appropriate stream for your MCU)
 */

/* Includes */
#include "main.h"
#include "px1125dp.h"
#include "platform/px1125dp_hal.h"
#include <stdio.h>
#include <string.h>

/*******************************************************************************
 * Configuration
 ******************************************************************************/
#define DMA_BUFFER_SIZE     512
#define PRINT_INTERVAL_MS   1000

/*******************************************************************************
 * External HAL Handles (from CubeMX generated code)
 ******************************************************************************/
extern UART_HandleTypeDef huart1;  /* GPS UART */
extern UART_HandleTypeDef huart2;  /* Debug UART (optional) */

/*******************************************************************************
 * Global Variables
 ******************************************************************************/
static px1125dp_handle_t gps_handle;
static uint8_t dma_rx_buffer[DMA_BUFFER_SIZE];
static uint32_t last_print_time = 0;

/* Callback flags */
static volatile bool new_position = false;
static volatile bool new_attitude = false;

/*******************************************************************************
 * Debug Print (redirect printf to UART2)
 ******************************************************************************/
#ifdef __GNUC__
int _write(int file, char *ptr, int len) {
    HAL_UART_Transmit(&huart2, (uint8_t *)ptr, len, HAL_MAX_DELAY);
    return len;
}
#endif

/*******************************************************************************
 * Callbacks
 ******************************************************************************/

static void on_gga(const px1125dp_gga_t *data, void *user_data) {
    (void)user_data;
    
    if (data->valid) {
        new_position = true;
        printf("GGA: %.6f, %.6f, %.1fm, %d sats\r\n",
               data->latitude.degrees,
               data->longitude.degrees,
               data->altitude,
               data->satellites_used);
    }
}

static void on_rmc(const px1125dp_rmc_t *data, void *user_data) {
    (void)user_data;
    
    if (data->valid) {
        printf("RMC: %.1f km/h, %.1f deg\r\n",
               data->speed_kmh, data->course);
    }
}

static void on_attitude(const px1125dp_psti060_t *data, void *user_data) {
    (void)user_data;
    
    if (data->valid) {
        new_attitude = true;
        printf("ATT: R=%.1f, P=%.1f, H=%.1f\r\n",
               data->roll, data->pitch, data->heading);
    }
}

static void on_dr_status(const px1125dp_psti20_t *data, void *user_data) {
    (void)user_data;
    
    printf("DR: dr_cal=%d, gyro_cal=%d, sensor=%d, pos=%c\r\n",
           data->dr_calibrated,
           data->gyro_calibrated,
           data->sensor_available,
           data->pos_mode);
}

/*******************************************************************************
 * UART Callbacks (called from IRQ handlers)
 ******************************************************************************/

/**
 * @brief UART IDLE line interrupt callback
 * Add this check to USARTx_IRQHandler:
 * 
 * void USART1_IRQHandler(void)
 * {
 *     if (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_IDLE)) {
 *         px1125dp_stm32_uart_idle_callback(&huart1);
 *     }
 *     HAL_UART_IRQHandler(&huart1);
 * }
 */

/* DMA complete callback */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART1) {
        px1125dp_stm32_uart_rx_complete_callback(huart);
    }
}

/* DMA half complete callback */
void HAL_UART_RxHalfCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART1) {
        px1125dp_stm32_uart_rx_half_callback(huart);
    }
}

/* Error callback */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART1) {
        /* Clear errors and restart DMA */
        __HAL_UART_CLEAR_FLAG(huart, UART_FLAG_ORE | UART_FLAG_NE | 
                              UART_FLAG_FE | UART_FLAG_PE);
        px1125dp_stm32_start_dma(&gps_handle);
    }
}

/*******************************************************************************
 * Module Configuration
 ******************************************************************************/

static void configure_module(void) {
    printf("Configuring PX1125DP...\r\n");
    
    HAL_Delay(1000);
    
    /* Enable DR mode (ODR) */
    px1125dp_set_dr_mode(&gps_handle, 2);
    HAL_Delay(100);
    
    /* Set 10 Hz update rate */
    px1125dp_set_update_rate(&gps_handle, 10);
    HAL_Delay(100);
    
    /* Configure NMEA rates */
    px1125dp_set_nmea_rate(&gps_handle, 1, 1, 1, 5, 5, 1);
    HAL_Delay(100);
    
    /* Enable PSTI messages */
    px1125dp_set_psti_output(&gps_handle, 20, true);
    px1125dp_set_psti_output(&gps_handle, 60, true);
    px1125dp_set_psti_output(&gps_handle, 68, true);
    px1125dp_set_psti_output(&gps_handle, 71, true);
    HAL_Delay(100);
    
    /* Save to flash */
    px1125dp_save_config(&gps_handle);
    
    printf("Configuration complete\r\n");
}

/*******************************************************************************
 * Status Print
 ******************************************************************************/

static void print_status(void) {
    const px1125dp_data_t *data = px1125dp_get_data(&gps_handle);
    
    printf("\r\n=== GPS Status ===\r\n");
    printf("Fix: %s\r\n", data->has_fix ? "YES" : "NO");
    printf("Messages: %lu, Errors: %lu\r\n", 
           data->messages_parsed, data->parse_errors);
    
    if (data->has_fix) {
        printf("Position: %.6f, %.6f\r\n", 
               data->latitude, data->longitude);
        printf("Alt: %.1f m, Speed: %.1f km/h\r\n",
               data->altitude, data->speed_kmh);
    }
    
    /* DR status */
    if (data->dr_status.valid) {
        printf("DR: cal=%d, gyro_cal=%d, pos_mode=%c\r\n",
               data->dr_status.dr_calibrated,
               data->dr_status.gyro_calibrated,
               data->dr_status.pos_mode);
    }
    
    /* IMU data */
    if (data->imu.valid) {
        printf("Gyro: [%.2f, %.2f, %.2f] deg/s\r\n",
               data->imu.gyro_x, data->imu.gyro_y, data->imu.gyro_z);
        printf("Accel: [%.2f, %.2f, %.2f] m/s2\r\n",
               data->imu.accel_x, data->imu.accel_y, data->imu.accel_z);
    }
    
    /* Barometer */
    if (data->baro.valid) {
        printf("Baro: %.1f hPa, Alt=%.1f m\r\n",
               data->baro.pressure, data->baro.altitude);
    }
    
    /* Temperature */
    if (data->temperature.valid) {
        printf("Temp: %.1f C (sensor=%c)\r\n",
               data->temperature.temperature, data->temperature.sensor_type);
    }
    
    printf("==================\r\n");
}

/*******************************************************************************
 * Initialization
 ******************************************************************************/

static px1125dp_err_t gps_init(void) {
    printf("Initializing PX1125DP...\r\n");
    
    /* Get default config */
    px1125dp_stm32_config_t config;
    px1125dp_stm32_get_default_config(&config);
    
    /* Customize */
    config.huart = &huart1;
    config.baud_rate = 115200;
    config.use_dma = true;
    config.dma_buffer = dma_rx_buffer;
    config.dma_buffer_size = DMA_BUFFER_SIZE;
    
    /* Initialize */
    px1125dp_err_t err = px1125dp_stm32_init(&gps_handle, &config);
    if (err != PX1125DP_OK) {
        printf("Init failed: %d\r\n", err);
        return err;
    }
    
    /* Register callbacks */
    px1125dp_callbacks_t callbacks = {
        .on_gga = on_gga,
        .on_rmc = on_rmc,
        .on_attitude = on_attitude,
        .on_dr_status = on_dr_status,
        .user_data = NULL,
    };
    px1125dp_set_callbacks(&gps_handle, &callbacks);
    
    /* Start DMA reception */
    err = px1125dp_stm32_start_dma(&gps_handle);
    if (err != PX1125DP_OK) {
        printf("DMA start failed: %d\r\n", err);
        return err;
    }
    
    printf("Initialization complete\r\n");
    return PX1125DP_OK;
}

/*******************************************************************************
 * Main
 ******************************************************************************/

int main(void) {
    /* HAL initialization (generated by CubeMX) */
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_DMA_Init();
    MX_USART1_UART_Init();
    MX_USART2_UART_Init();  /* Debug UART */
    
    printf("\r\n\r\n");
    printf("=================================\r\n");
    printf("PX1125DP GNSS Example - STM32\r\n");
    printf("Library v%d.%d.%d\r\n",
           PX1125DP_VERSION_MAJOR, PX1125DP_VERSION_MINOR, PX1125DP_VERSION_PATCH);
    printf("=================================\r\n\r\n");
    
    /* Initialize GPS */
    if (gps_init() != PX1125DP_OK) {
        printf("GPS initialization failed!\r\n");
        while (1) {
            HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
            HAL_Delay(100);
        }
    }
    
    /* Configure module */
    configure_module();
    
    printf("Running main loop...\r\n\r\n");
    
    /* Main loop */
    while (1) {
        /* Process any pending GPS data (called from main loop for polling mode) */
        /* Note: In DMA mode, data is processed in callbacks automatically */
        px1125dp_stm32_process_dma(&gps_handle);
        
        /* Periodic status print */
        uint32_t now = HAL_GetTick();
        if (now - last_print_time >= PRINT_INTERVAL_MS) {
            last_print_time = now;
            print_status();
            
            /* Toggle LED to show we're running */
            HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
        }
        
        /* Check for new data flags */
        if (new_position) {
            new_position = false;
            /* Application-specific position handling */
        }
        
        if (new_attitude) {
            new_attitude = false;
            /* Application-specific attitude handling */
        }
        
        /* Small delay to prevent busy-waiting */
        HAL_Delay(1);
    }
}

/*******************************************************************************
 * Alternative: Polling Mode Example
 * Use this if DMA is not available or desired
 ******************************************************************************/

#if 0  /* Disabled - for reference only */

static px1125dp_err_t gps_init_polling(void) {
    px1125dp_stm32_config_t config;
    px1125dp_stm32_get_default_config(&config);
    
    config.huart = &huart1;
    config.use_dma = false;
    config.use_it = false;  /* Pure polling */
    
    return px1125dp_stm32_init(&gps_handle, &config);
}

/* Main loop for polling mode */
void main_polling(void) {
    while (1) {
        /* Must call process frequently */
        px1125dp_process(&gps_handle);
        
        /* Your application code */
        
        /* Small delay */
        HAL_Delay(1);
    }
}

#endif

/*******************************************************************************
 * Alternative: Interrupt Mode Example
 * Lower CPU usage than polling, no DMA needed
 ******************************************************************************/

#if 0  /* Disabled - for reference only */

static px1125dp_err_t gps_init_interrupt(void) {
    px1125dp_stm32_config_t config;
    px1125dp_stm32_get_default_config(&config);
    
    config.huart = &huart1;
    config.use_dma = false;
    config.use_it = true;  /* Interrupt mode */
    
    return px1125dp_stm32_init(&gps_handle, &config);
}

/* Data is processed automatically in HAL_UART_RxCpltCallback */
/* Main loop just needs to handle application logic */

#endif
