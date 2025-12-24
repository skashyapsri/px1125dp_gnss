# PX1125DP-02 GNSS Dead Reckoning Library

Portable C library for the NavSpark PX1125DP-02 L1/L5 sub-meter GNSS Dead Reckoning receiver module.

## Features

- **Full NMEA-0183 v4.1 Parsing**: GGA, GLL, GSA, GSV, RMC, VTG, ZDA
- **Proprietary PSTI Messages**: DR status, position, accuracy, attitude, IMU, barometer, odometer
- **SkyTraq Binary Protocol**: Configuration commands for rates, modes, baud rate, etc.
- **Platform Abstraction Layer**: Clean HAL for easy porting
- **ESP32 & STM32 Support**: Ready-to-use implementations with examples
- **Thread-Safe**: Mutex support for RTOS environments
- **Utility Functions**: Distance, bearing, coordinate conversion

## Directory Structure

```
px1125dp_gnss/
├── core/
│   ├── px1125dp.h          # Main API header
│   └── px1125dp.c          # Core parser implementation
├── platform/
│   ├── px1125dp_hal.h      # HAL abstraction header
│   ├── esp32/
│   │   └── px1125dp_esp32.c    # ESP32 ESP-IDF implementation
│   └── stm32/
│       └── px1125dp_stm32.c    # STM32 HAL implementation
├── examples/
│   ├── esp32/
│   │   └── main.c          # ESP32 example
│   └── stm32/
│       └── main.c          # STM32 example
└── README.md
```

## Quick Start

### ESP32 (ESP-IDF)

```c
#include "px1125dp.h"
#include "platform/esp32/px1125dp_esp32.c"

static px1125dp_t gnss;
static px1125dp_esp32_config_t esp_cfg = {
    .uart_num = UART_NUM_1,
    .tx_pin = 17,
    .rx_pin = 16,
    .pps_pin = 4,
    .baud_rate = 115200
};

void position_callback(const px1125dp_gga_t *gga, void *ctx) {
    printf("Position: %.6f, %.6f Alt: %.1fm\n", 
           gga->latitude_deg, gga->longitude_deg, gga->altitude);
}

void app_main(void) {
    px1125dp_init(&gnss);
    px1125dp_register_callback(&gnss, PX1125DP_CB_GGA, position_callback, NULL);
    px1125dp_esp32_init(&gnss, &esp_cfg);
    px1125dp_esp32_start_task(&gnss, "gnss", 4096, 5);
}
```

### STM32 (HAL)

```c
#include "px1125dp.h"
#include "platform/stm32/px1125dp_stm32.c"

static px1125dp_t gnss;
static px1125dp_stm32_config_t stm_cfg = {
    .huart = &huart2,
    .mode = PX1125DP_STM32_MODE_DMA,
    .pps_port = GPIOA,
    .pps_pin = GPIO_PIN_0
};

int main(void) {
    HAL_Init();
    SystemClock_Config();
    MX_USART2_UART_Init();
    
    px1125dp_init(&gnss);
    px1125dp_stm32_init(&gnss, &stm_cfg);
    px1125dp_stm32_start_rx(&gnss);
    
    while (1) {
        px1125dp_stm32_process(&gnss);
        // Use gnss.data for latest values
    }
}
```

## API Reference

### Initialization

```c
void px1125dp_init(px1125dp_t *dev);                    // Initialize device
void px1125dp_set_hal(px1125dp_t *dev, px1125dp_hal_t *hal);  // Set platform HAL
```

### Data Processing

```c
int px1125dp_process(px1125dp_t *dev);                  // Process available data
int px1125dp_parse_byte(px1125dp_t *dev, uint8_t byte); // Parse single byte
int px1125dp_parse_buffer(px1125dp_t *dev, const uint8_t *buf, size_t len);
```

### Position & Navigation

```c
bool px1125dp_get_position(px1125dp_t *dev, double *lat, double *lon, float *alt);
bool px1125dp_get_velocity(px1125dp_t *dev, float *speed_kmh, float *course);
bool px1125dp_has_fix(px1125dp_t *dev);
px1125dp_fix_t px1125dp_get_fix_quality(px1125dp_t *dev);
```

### Dead Reckoning Data

```c
/* Get DR calibration and navigation status (PSTI,20) */
bool px1125dp_is_dr_calibrated(px1125dp_t *dev);
bool px1125dp_is_gyro_calibrated(px1125dp_t *dev);
char px1125dp_get_pos_mode(px1125dp_t *dev);  /* A=GPS, N=invalid, E=DR */

/* Get attitude (PSTI,060) */
bool px1125dp_get_attitude(px1125dp_t *dev, float *roll, float *pitch, float *heading);

/* Get IMU data (PSTI,063/065/071) */
bool px1125dp_get_gyro(px1125dp_t *dev, float *x, float *y, float *z);
bool px1125dp_get_accel(px1125dp_t *dev, float *x, float *y, float *z);

/* Get barometer (PSTI,068) */
bool px1125dp_get_barometer(px1125dp_t *dev, float *pressure, float *altitude);

/* Get temperature (PSTI,070) */
bool px1125dp_get_temperature(px1125dp_t *dev, float *temp, char *sensor_type);

/* Get odometer (PSTI,067) */
bool px1125dp_get_odometer(px1125dp_t *dev, uint16_t *pulses, float *distance);
```

### Callbacks

Register callbacks for real-time message notifications:

```c
typedef enum {
    PX1125DP_CB_GGA,        // Position fix
    PX1125DP_CB_RMC,        // Recommended minimum
    PX1125DP_CB_VTG,        // Course over ground
    PX1125DP_CB_GSA,        // DOP and satellites
    PX1125DP_CB_GSV,        // Satellites in view
    PX1125DP_CB_GLL,        // Geographic position
    PX1125DP_CB_ZDA,        // Time and date
    PX1125DP_CB_PSTI_020,   // DR navigation status
    PX1125DP_CB_PSTI_060,   // Attitude (roll/pitch/heading)
    PX1125DP_CB_PSTI_063,   // Gyroscope with bias
    PX1125DP_CB_PSTI_065,   // Accelerometer with bias
    PX1125DP_CB_PSTI_067,   // Odometer
    PX1125DP_CB_PSTI_068,   // Barometer
    PX1125DP_CB_PSTI_070,   // Temperature
    PX1125DP_CB_PSTI_071,   // Combined IMU (raw MEMS)
    PX1125DP_CB_MAX
} px1125dp_callback_type_t;

void px1125dp_register_callback(px1125dp_t *dev, px1125dp_callback_type_t type,
                                 void (*cb)(const void*, void*), void *user_data);
```

### Configuration Commands

**Note:** Binary protocol command IDs are based on generic SkyTraq protocol. The PX1125DP-02 datasheet does not document binary commands. These may need verification against actual hardware or SkyTraq protocol specification.

```c
int px1125dp_cmd_reset(px1125dp_t *dev, px1125dp_reset_t type);
int px1125dp_cmd_set_nmea_rate(px1125dp_t *dev, px1125dp_nmea_msg_t msg, uint8_t rate);
int px1125dp_cmd_set_update_rate(px1125dp_t *dev, uint8_t rate_hz);
int px1125dp_cmd_set_baud_rate(px1125dp_t *dev, uint32_t baud);
int px1125dp_cmd_enable_psti(px1125dp_t *dev, uint8_t psti_id, bool enable);
int px1125dp_cmd_set_dr_mode(px1125dp_t *dev, px1125dp_dr_mode_t mode);
int px1125dp_cmd_save_config(px1125dp_t *dev);
int px1125dp_cmd_query_version(px1125dp_t *dev);
```

### Utility Functions

```c
double px1125dp_nmea_to_degrees(double nmea_coord, char hemisphere);
float px1125dp_knots_to_kmh(float knots);
float px1125dp_knots_to_ms(float knots);
double px1125dp_distance_m(double lat1, double lon1, double lat2, double lon2);
double px1125dp_bearing_deg(double lat1, double lon1, double lat2, double lon2);
uint8_t px1125dp_calc_nmea_checksum(const char *sentence);
bool px1125dp_verify_nmea_checksum(const char *sentence);
```

## Data Structures

### Aggregated Data

Access all latest data through `dev->data`:

```c
typedef struct {
    px1125dp_gga_t gga;           // Position fix data
    px1125dp_rmc_t rmc;           // Recommended minimum
    px1125dp_vtg_t vtg;           // Course/speed
    px1125dp_gsa_t gsa[6];        // DOP per constellation
    px1125dp_gsv_t gsv;           // Satellites in view
    px1125dp_gll_t gll;           // Geographic position
    px1125dp_zda_t zda;           // Date/time
    
    /* PSTI Messages (per datasheet) */
    px1125dp_psti20_t dr_status;  // PSTI,20 - DR navigation status
    px1125dp_psti060_t attitude;  // PSTI,060 - Attitude (roll/pitch/heading)
    px1125dp_psti063_t gyro;      // PSTI,063 - Gyroscope with bias
    px1125dp_psti065_t accel;     // PSTI,065 - Accelerometer with bias
    px1125dp_psti067_t odometer;  // PSTI,067 - Odometer data
    px1125dp_psti068_t baro;      // PSTI,068 - Barometer data
    px1125dp_psti070_t temperature; // PSTI,070 - Temperature data
    px1125dp_psti071_t imu;       // PSTI,071 - Raw MEMS sensor data
} px1125dp_data_t;
```

### PSTI Message Structures

```c
/* PSTI,20 - DR Navigation Status */
typedef struct {
    bool dr_calibrated;       // DR calibration complete
    bool gyro_calibrated;     // Gyro calibration complete
    bool sensor_available;    // Sensor input available
    uint16_t odom_pulse_count;// Odometer pulse count (ADR mode)
    char pos_mode;            // 'A'=GPS, 'N'=invalid, 'E'=DR
    bool moving_backward;     // Vehicle moving backward
    float z_rotation_rate;    // Z-axis rotation (deg/sec)
    float odom_scale;         // Odometer scale (cm/pulse or 100)
    float distance_per_sec;   // Distance moved per second (m)
    bool valid;
} px1125dp_psti20_t;

/* PSTI,060 - Attitude */
typedef struct {
    bool att_valid;           // Attitude validity
    float roll, pitch, heading; // Angles in degrees
    bool valid;
} px1125dp_psti060_t;

/* PSTI,063 - Gyroscope with Bias */
typedef struct {
    float gyro_x, gyro_y, gyro_z;   // Angular rates (deg/s)
    float bias_x, bias_y, bias_z;   // Bias values (deg/s)
    bool calibrated;
    bool valid;
} px1125dp_psti063_t;

/* PSTI,065 - Accelerometer with Bias */
typedef struct {
    float accel_x, accel_y, accel_z; // Accelerations (m/s²)
    float bias_x, bias_y, bias_z;    // Bias values (m/s²)
    bool calibrated;
    bool valid;
} px1125dp_psti065_t;

/* PSTI,067 - Odometer */
typedef struct {
    uint16_t pulse_count;     // Current pulse count
    bool moving_backward;     // Direction
    float scale_factor;       // m/pulse
    float distance;           // Distance traveled (m)
    bool calibrated;
    bool valid;
} px1125dp_psti067_t;

/* PSTI,068 - Barometer */
typedef struct {
    float pressure;           // Pressure (hPa/mbar)
    float ref_pressure;       // Reference pressure
    float raw_altitude;       // Raw altitude (m)
    float altitude;           // Ellipsoid height (m)
    bool calibrated;
    bool valid;
} px1125dp_psti068_t;

/* PSTI,070 - Temperature */
typedef struct {
    char sensor_type;         // 'A','B','G','I','T'
    float temperature;        // Temperature (°C)
    bool valid;
} px1125dp_psti070_t;

/* PSTI,071 - Raw MEMS Sensor Data */
typedef struct {
    uint16_t week_number;     // GPS week
    double tow;               // Time of week (seconds)
    float gyro_x, gyro_y, gyro_z;   // Gyro (deg/s)
    float accel_x, accel_y, accel_z; // Accel (m/s²)
    bool valid;
} px1125dp_psti071_t;
```

## Platform HAL

Implement the HAL for custom platforms:

```c
typedef struct {
    // UART
    int (*uart_init)(void *ctx, uint32_t baud);
    int (*uart_write)(void *ctx, const uint8_t *data, size_t len);
    int (*uart_read)(void *ctx, uint8_t *data, size_t len);
    int (*uart_available)(void *ctx);
    void (*uart_flush)(void *ctx);
    
    // Timing
    uint32_t (*get_time_ms)(void *ctx);
    void (*delay_ms)(void *ctx, uint32_t ms);
    
    // Thread safety (optional)
    void (*mutex_lock)(void *ctx);
    void (*mutex_unlock)(void *ctx);
    
    void *ctx;  // Platform context
} px1125dp_hal_t;
```

## ESP32 Platform

### Configuration Options

```c
typedef struct {
    uart_port_t uart_num;     // UART_NUM_0, 1, or 2
    int tx_pin;               // GPIO for TX
    int rx_pin;               // GPIO for RX
    int pps_pin;              // GPIO for PPS (-1 to disable)
    uint32_t baud_rate;       // Default 115200
    size_t rx_buffer_size;    // Default 1024
    size_t tx_buffer_size;    // Default 256
} px1125dp_esp32_config_t;
```

### Functions

```c
int px1125dp_esp32_init(px1125dp_t *dev, px1125dp_esp32_config_t *cfg);
void px1125dp_esp32_deinit(px1125dp_t *dev);
int px1125dp_esp32_start_task(px1125dp_t *dev, const char *name, 
                               uint32_t stack, int priority);
void px1125dp_esp32_stop_task(px1125dp_t *dev);
uint32_t px1125dp_esp32_get_pps_count(px1125dp_t *dev);
```

## STM32 Platform

### Operation Modes

- **Polling**: Simple blocking reads, good for bare-metal
- **Interrupt**: Non-blocking with HAL IT functions
- **DMA**: Efficient circular buffer with IDLE line detection

### Configuration

```c
typedef struct {
    UART_HandleTypeDef *huart;      // UART handle from CubeMX
    px1125dp_stm32_mode_t mode;     // POLLING, IT, or DMA
    GPIO_TypeDef *pps_port;         // PPS GPIO port (NULL to disable)
    uint16_t pps_pin;               // PPS GPIO pin
} px1125dp_stm32_config_t;
```

### Functions

```c
int px1125dp_stm32_init(px1125dp_t *dev, px1125dp_stm32_config_t *cfg);
void px1125dp_stm32_deinit(px1125dp_t *dev);
int px1125dp_stm32_start_rx(px1125dp_t *dev);
void px1125dp_stm32_stop_rx(px1125dp_t *dev);
void px1125dp_stm32_process(px1125dp_t *dev);       // Call in main loop
void px1125dp_stm32_uart_irq(px1125dp_t *dev);      // Call from UART IRQ
void px1125dp_stm32_idle_irq(px1125dp_t *dev);      // Call on IDLE line
void px1125dp_stm32_pps_irq(px1125dp_t *dev);       // Call from EXTI IRQ
uint32_t px1125dp_stm32_get_pps_count(px1125dp_t *dev);
```

### DMA Setup (CubeMX)

1. Enable USART with DMA RX in circular mode
2. Enable USART global interrupt
3. In `stm32xxxx_it.c`, add IDLE detection:

```c
void USART2_IRQHandler(void) {
    if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_IDLE)) {
        __HAL_UART_CLEAR_IDLEFLAG(&huart2);
        px1125dp_stm32_idle_irq(&gnss);
    }
    HAL_UART_IRQHandler(&huart2);
}
```

## Hardware Connection

| Pin | Name | Function | Notes |
|-----|------|----------|-------|
| 3 | 1PPS | Pulse per second | Rising edge on 3D fix, 100ms pulse |
| 4 | ODOMETER | Wheel tick input | For ADR mode, <4kHz |
| 10,12,13,24 | GND | Ground | |
| 11 | RF_IN | Antenna | 3.3V bias for active antenna |
| 15 | DIRECTION | Forward/Reverse | LOW=forward, HIGH=reverse (ADR) |
| 20 | TXD | UART TX | 115200 8N1 default, 3.3V LVTTL |
| 21 | RXD | UART RX | 3.3V LVTTL |
| 22 | V_BCKP | Backup supply | 1.3-3.6V, keeps RTC/SRAM/DR cal |
| 23 | VCC | Main power | 3.3V ±10%, 115mA acq / 100mA track |

## DR Modes

### ADR (Automotive Dead Reckoning)
Requires wheel odometer connected to PIN4/PIN15. Best accuracy for vehicles.

```c
px1125dp_cmd_set_dr_mode(&gnss, PX1125DP_DR_MODE_ADR);
```

### ODR (Odometer-less Dead Reckoning)
Uses GNSS + IMU fusion only. No additional hardware needed.

```c
px1125dp_cmd_set_dr_mode(&gnss, PX1125DP_DR_MODE_ODR);
```

## Example: Complete Navigation Logger

```c
#include "px1125dp.h"

static px1125dp_t gnss;

void on_position(const px1125dp_gga_t *gga, void *ctx) {
    if (gga->fix_quality > 0) {
        printf("[GNSS] %.6f, %.6f, Alt=%.1fm, Sats=%d\n",
               gga->latitude.degrees, gga->longitude.degrees,
               gga->altitude, gga->satellites_used);
    }
}

void on_dr_status(const px1125dp_psti20_t *dr, void *ctx) {
    printf("[DR] cal=%d, gyro_cal=%d, pos_mode=%c, rot=%.2f deg/s\n",
           dr->dr_calibrated, dr->gyro_calibrated,
           dr->pos_mode, dr->z_rotation_rate);
}

void on_attitude(const px1125dp_psti060_t *att, void *ctx) {
    printf("[ATT] Roll=%.1f, Pitch=%.1f, Heading=%.1f\n",
           att->roll, att->pitch, att->heading);
}

void on_baro(const px1125dp_psti068_t *baro, void *ctx) {
    printf("[BARO] P=%.2f hPa, Alt=%.1f m\n",
           baro->pressure, baro->altitude);
}

void init_gnss(void) {
    px1125dp_init(&gnss);
    
    // Register callbacks
    px1125dp_register_callback(&gnss, PX1125DP_CB_GGA, on_position, NULL);
    px1125dp_register_callback(&gnss, PX1125DP_CB_PSTI_020, on_dr_status, NULL);
    px1125dp_register_callback(&gnss, PX1125DP_CB_PSTI_060, on_attitude, NULL);
    px1125dp_register_callback(&gnss, PX1125DP_CB_PSTI_068, on_baro, NULL);
    
    // Initialize platform (ESP32 example)
    // px1125dp_esp32_init(&gnss, &esp_cfg);
    
    // Configure module
    px1125dp_cmd_set_update_rate(&gnss, 10);  // 10 Hz
    px1125dp_cmd_enable_psti(&gnss, 20, true);  // DR status
    px1125dp_cmd_enable_psti(&gnss, 60, true);  // Attitude
    px1125dp_cmd_enable_psti(&gnss, 68, true);  // Barometer
    px1125dp_cmd_set_dr_mode(&gnss, PX1125DP_DR_MODE_ODR);
    px1125dp_cmd_save_config(&gnss);
}
```

## License

MIT License - See source files for details.

## Module Specifications

- **Channels**: 230 (PHOENIX engine)
- **Constellations**: GPS/QZSS L1/L5, Galileo E1/E5a, BeiDou B1I/B2a, SBAS L1
- **Position Accuracy**: <1m CEP (sub-meter)
- **Velocity Accuracy**: 0.1 m/s
- **Time Accuracy**: 10 ns
- **Update Rate**: 1 / 2 / 4 / 8 / 10 / 20 Hz
- **Startup**: 1s hot, 28s warm, 29s cold (open sky)
- **Sensitivity**: -147dBm cold, -158dBm reacq, -162dBm tracking
- **DR Accuracy**: Continuous positioning in tunnels/garages
- **IMU**: 3-axis gyroscope + 3-axis accelerometer
- **Barometer**: Integrated pressure sensor for altitude
- **Interface**: UART 115200-921600 baud, 3.3V LVTTL
- **Power**: 3.3V ±10%, 115mA acquisition, 100mA tracking
- **Operating Temp**: -40°C to +85°C
- **Dimensions**: 16.0 x 12.2 x 2.9 mm
