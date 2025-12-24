/**
 * @file px1125dp_stm32.c
 * @brief STM32 Platform Implementation for PX1125DP
 * 
 * This implementation uses STM32 HAL drivers with support for:
 * - Polling mode
 * - Interrupt mode (IT)
 * - DMA mode with circular buffer
 * - IDLE line detection
 * 
 * Compatible with STM32F0, F1, F2, F3, F4, F7, H7, L0, L1, L4, G0, G4 series
 */

#if defined(STM32F0) || defined(STM32F1) || defined(STM32F2) || defined(STM32F3) || \
    defined(STM32F4) || defined(STM32F7) || defined(STM32H7) || defined(STM32L0) || \
    defined(STM32L1) || defined(STM32L4) || defined(STM32G0) || defined(STM32G4) || \
    defined(USE_HAL_DRIVER)

#include "../px1125dp_hal.h"

/* Include appropriate STM32 HAL header based on series */
#if defined(STM32F0)
    #include "stm32f0xx_hal.h"
#elif defined(STM32F1)
    #include "stm32f1xx_hal.h"
#elif defined(STM32F2)
    #include "stm32f2xx_hal.h"
#elif defined(STM32F3)
    #include "stm32f3xx_hal.h"
#elif defined(STM32F4)
    #include "stm32f4xx_hal.h"
#elif defined(STM32F7)
    #include "stm32f7xx_hal.h"
#elif defined(STM32H7)
    #include "stm32h7xx_hal.h"
#elif defined(STM32L0)
    #include "stm32l0xx_hal.h"
#elif defined(STM32L1)
    #include "stm32l1xx_hal.h"
#elif defined(STM32L4)
    #include "stm32l4xx_hal.h"
#elif defined(STM32G0)
    #include "stm32g0xx_hal.h"
#elif defined(STM32G4)
    #include "stm32g4xx_hal.h"
#else
    /* Generic HAL header - define your own */
    #include "stm32_hal.h"
#endif

#include <string.h>

/*******************************************************************************
 * Internal State
 ******************************************************************************/
typedef struct {
    UART_HandleTypeDef *huart;
    bool use_dma;
    bool use_it;
    uint8_t *dma_buffer;
    uint16_t dma_buffer_size;
    uint16_t dma_read_pos;
    volatile uint32_t pps_timestamp;
    volatile uint32_t pps_count;
    uint8_t rx_byte;
    bool rx_ready;
} px1125dp_stm32_ctx_t;

static px1125dp_stm32_ctx_t stm32_ctx = {0};

/* Global handle pointer for callbacks */
static px1125dp_handle_t *g_handle = NULL;

/*******************************************************************************
 * HAL Function Implementations
 ******************************************************************************/

static int stm32_uart_init(uint32_t baud_rate) {
    if (!stm32_ctx.huart) return -1;
    
    /* If baud rate needs to be changed */
    if (baud_rate != stm32_ctx.huart->Init.BaudRate) {
        stm32_ctx.huart->Init.BaudRate = baud_rate;
        if (HAL_UART_Init(stm32_ctx.huart) != HAL_OK) {
            return -1;
        }
    }
    return 0;
}

static int stm32_uart_write(const uint8_t *data, size_t len) {
    if (!stm32_ctx.huart || !data) return -1;
    
    HAL_StatusTypeDef status = HAL_UART_Transmit(stm32_ctx.huart, 
                                                  (uint8_t *)data, 
                                                  (uint16_t)len, 
                                                  HAL_MAX_DELAY);
    return (status == HAL_OK) ? (int)len : -1;
}

static int stm32_uart_read(uint8_t *data, size_t max_len) {
    if (!stm32_ctx.huart || !data) return -1;
    
    /* For DMA mode, data is read via dma_process */
    if (stm32_ctx.use_dma) {
        return 0;
    }
    
    /* For IT mode, return any pending byte */
    if (stm32_ctx.use_it) {
        if (stm32_ctx.rx_ready) {
            data[0] = stm32_ctx.rx_byte;
            stm32_ctx.rx_ready = false;
            return 1;
        }
        return 0;
    }
    
    /* Polling mode - try to receive with short timeout */
    uint8_t byte;
    HAL_StatusTypeDef status = HAL_UART_Receive(stm32_ctx.huart, &byte, 1, 1);
    if (status == HAL_OK) {
        data[0] = byte;
        return 1;
    }
    
    return 0;
}

static int stm32_uart_available(void) {
    if (stm32_ctx.use_dma && stm32_ctx.dma_buffer) {
        /* Calculate available bytes in circular DMA buffer */
        uint16_t write_pos = stm32_ctx.dma_buffer_size - 
                             __HAL_DMA_GET_COUNTER(stm32_ctx.huart->hdmarx);
        
        if (write_pos >= stm32_ctx.dma_read_pos) {
            return write_pos - stm32_ctx.dma_read_pos;
        } else {
            return stm32_ctx.dma_buffer_size - stm32_ctx.dma_read_pos + write_pos;
        }
    }
    
    if (stm32_ctx.use_it) {
        return stm32_ctx.rx_ready ? 1 : 0;
    }
    
    /* Polling mode - no way to check without reading */
    return 0;
}

static void stm32_uart_flush(void) {
    if (stm32_ctx.huart) {
        /* Clear any pending errors */
        __HAL_UART_CLEAR_FLAG(stm32_ctx.huart, UART_FLAG_ORE | UART_FLAG_NE | 
                              UART_FLAG_FE | UART_FLAG_PE);
        
        if (stm32_ctx.use_dma) {
            stm32_ctx.dma_read_pos = stm32_ctx.dma_buffer_size - 
                                     __HAL_DMA_GET_COUNTER(stm32_ctx.huart->hdmarx);
        }
        
        stm32_ctx.rx_ready = false;
    }
}

static uint32_t stm32_get_time_ms(void) {
    return HAL_GetTick();
}

static void stm32_delay_ms(uint32_t ms) {
    HAL_Delay(ms);
}

/*******************************************************************************
 * Public Functions
 ******************************************************************************/

void px1125dp_stm32_get_default_config(px1125dp_stm32_config_t *config) {
    if (!config) return;
    
    memset(config, 0, sizeof(px1125dp_stm32_config_t));
    config->baud_rate = 115200;
    config->use_dma = false;
    config->use_it = false;
    config->dma_buffer_size = 512;
    config->enable_pps = false;
}

px1125dp_err_t px1125dp_stm32_init(px1125dp_handle_t *handle,
                                    const px1125dp_stm32_config_t *config) {
    if (!handle || !config || !config->huart) {
        return PX1125DP_ERR_NULL_PTR;
    }
    
    /* Store configuration */
    stm32_ctx.huart = (UART_HandleTypeDef *)config->huart;
    stm32_ctx.use_dma = config->use_dma;
    stm32_ctx.use_it = config->use_it;
    stm32_ctx.dma_buffer = config->dma_buffer;
    stm32_ctx.dma_buffer_size = config->dma_buffer_size;
    stm32_ctx.dma_read_pos = 0;
    stm32_ctx.rx_ready = false;
    stm32_ctx.pps_count = 0;
    
    /* Store global handle for callbacks */
    g_handle = handle;
    
    /* Validate DMA configuration */
    if (config->use_dma) {
        if (!config->dma_buffer || config->dma_buffer_size == 0) {
            return PX1125DP_ERR_INVALID_PARAM;
        }
        
        /* Check if DMA is properly configured */
        if (!stm32_ctx.huart->hdmarx) {
            return PX1125DP_ERR_HAL;
        }
    }
    
    /* Configure baud rate if needed */
    if (config->baud_rate > 0 && config->baud_rate != stm32_ctx.huart->Init.BaudRate) {
        stm32_ctx.huart->Init.BaudRate = config->baud_rate;
        if (HAL_UART_Init(stm32_ctx.huart) != HAL_OK) {
            return PX1125DP_ERR_HAL;
        }
    }
    
    /* Setup HAL */
    px1125dp_hal_t hal = {
        .uart_init = stm32_uart_init,
        .uart_write = stm32_uart_write,
        .uart_read = stm32_uart_read,
        .uart_available = stm32_uart_available,
        .uart_flush = stm32_uart_flush,
        .get_time_ms = stm32_get_time_ms,
        .delay_ms = stm32_delay_ms,
        .mutex_lock = NULL,
        .mutex_unlock = NULL,
    };
    
    px1125dp_err_t result = px1125dp_init(handle, &hal);
    if (result != PX1125DP_OK) {
        return result;
    }
    
    /* Start IT reception if enabled */
    if (config->use_it && !config->use_dma) {
        HAL_UART_Receive_IT(stm32_ctx.huart, &stm32_ctx.rx_byte, 1);
    }
    
    return PX1125DP_OK;
}

void px1125dp_stm32_deinit(px1125dp_handle_t *handle) {
    /* Stop DMA if running */
    if (stm32_ctx.use_dma && stm32_ctx.huart) {
        HAL_UART_DMAStop(stm32_ctx.huart);
    }
    
    /* Stop IT if enabled */
    if (stm32_ctx.use_it && stm32_ctx.huart) {
        HAL_UART_AbortReceive(stm32_ctx.huart);
    }
    
    /* Clear context */
    memset(&stm32_ctx, 0, sizeof(stm32_ctx));
    g_handle = NULL;
    
    /* Deinit core */
    px1125dp_deinit(handle);
}

px1125dp_err_t px1125dp_stm32_start_dma(px1125dp_handle_t *handle) {
    (void)handle;
    
    if (!stm32_ctx.use_dma || !stm32_ctx.huart || !stm32_ctx.dma_buffer) {
        return PX1125DP_ERR_NOT_READY;
    }
    
    /* Enable IDLE line detection interrupt */
    __HAL_UART_ENABLE_IT(stm32_ctx.huart, UART_IT_IDLE);
    
    /* Start circular DMA reception */
    HAL_StatusTypeDef status = HAL_UART_Receive_DMA(stm32_ctx.huart, 
                                                     stm32_ctx.dma_buffer, 
                                                     stm32_ctx.dma_buffer_size);
    
    /* Enable circular mode (if supported by DMA configuration) */
    if (status == HAL_OK) {
        stm32_ctx.dma_read_pos = 0;
        return PX1125DP_OK;
    }
    
    return PX1125DP_ERR_HAL;
}

int px1125dp_stm32_process_dma(px1125dp_handle_t *handle) {
    if (!handle || !stm32_ctx.use_dma || !stm32_ctx.dma_buffer) {
        return 0;
    }
    
    int messages = 0;
    
    /* Calculate current write position */
    uint16_t write_pos = stm32_ctx.dma_buffer_size - 
                         __HAL_DMA_GET_COUNTER(stm32_ctx.huart->hdmarx);
    
    /* Process any new data */
    while (stm32_ctx.dma_read_pos != write_pos) {
        uint8_t byte = stm32_ctx.dma_buffer[stm32_ctx.dma_read_pos];
        
        if (px1125dp_feed_byte(handle, byte) == PX1125DP_OK) {
            messages++;
        }
        
        stm32_ctx.dma_read_pos++;
        if (stm32_ctx.dma_read_pos >= stm32_ctx.dma_buffer_size) {
            stm32_ctx.dma_read_pos = 0;
        }
    }
    
    return messages;
}

int px1125dp_stm32_rx_callback(px1125dp_handle_t *handle, 
                                const uint8_t *data, uint16_t len) {
    if (!handle || !data || len == 0) {
        return 0;
    }
    
    return px1125dp_feed_buffer(handle, data, len);
}

/*******************************************************************************
 * HAL Callbacks (User must call these from UART IRQ handlers)
 ******************************************************************************/

/**
 * @brief Call from HAL_UART_RxCpltCallback
 */
void px1125dp_stm32_uart_rx_complete_callback(UART_HandleTypeDef *huart) {
    if (huart != stm32_ctx.huart) return;
    
    if (stm32_ctx.use_it && !stm32_ctx.use_dma) {
        /* Single byte IT mode */
        stm32_ctx.rx_ready = true;
        
        /* Feed byte directly if handle available */
        if (g_handle) {
            px1125dp_feed_byte(g_handle, stm32_ctx.rx_byte);
        }
        
        /* Restart reception */
        HAL_UART_Receive_IT(stm32_ctx.huart, &stm32_ctx.rx_byte, 1);
    }
    
    if (stm32_ctx.use_dma) {
        /* DMA half/complete callback - process buffer */
        if (g_handle) {
            px1125dp_stm32_process_dma(g_handle);
        }
    }
}

/**
 * @brief Call from HAL_UART_RxHalfCpltCallback (DMA mode)
 */
void px1125dp_stm32_uart_rx_half_callback(UART_HandleTypeDef *huart) {
    if (huart != stm32_ctx.huart || !stm32_ctx.use_dma) return;
    
    /* Process first half of buffer */
    if (g_handle) {
        px1125dp_stm32_process_dma(g_handle);
    }
}

/**
 * @brief Call from USART IRQ handler for IDLE line detection
 */
void px1125dp_stm32_uart_idle_callback(UART_HandleTypeDef *huart) {
    if (huart != stm32_ctx.huart) return;
    
    /* Clear IDLE flag */
#if defined(STM32F0) || defined(STM32F3) || defined(STM32F7) || \
    defined(STM32L0) || defined(STM32L4) || defined(STM32G0) || defined(STM32G4)
    __HAL_UART_CLEAR_IDLEFLAG(huart);
#else
    /* F1, F2, F4 - read SR then DR to clear */
    __HAL_UART_CLEAR_IDLEFLAG(huart);
#endif
    
    /* Process any pending DMA data */
    if (stm32_ctx.use_dma && g_handle) {
        px1125dp_stm32_process_dma(g_handle);
    }
}

/**
 * @brief Call from EXTI callback for PPS pin
 */
void px1125dp_stm32_pps_callback(void) {
    stm32_ctx.pps_timestamp = HAL_GetTick();
    stm32_ctx.pps_count++;
}

/*******************************************************************************
 * STM32-Specific Utility Functions
 ******************************************************************************/

/**
 * @brief Get PPS count since initialization
 */
uint32_t px1125dp_stm32_get_pps_count(void) {
    return stm32_ctx.pps_count;
}

/**
 * @brief Get timestamp of last PPS pulse (milliseconds)
 */
uint32_t px1125dp_stm32_get_last_pps_time(void) {
    return stm32_ctx.pps_timestamp;
}

/**
 * @brief Get UART handle
 */
UART_HandleTypeDef* px1125dp_stm32_get_uart_handle(void) {
    return stm32_ctx.huart;
}

#endif /* STM32 HAL Driver */
