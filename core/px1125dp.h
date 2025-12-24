/**
 * @file px1125dp.h
 * @brief PX1125DP-02 GNSS Dead Reckoning Module Library
 * @version 1.0.0
 * 
 * Portable C library for SkyTraq PX1125DP-02 L1/L5 GNSS DR receiver
 * Supports NMEA-0183 v4.1 and proprietary PSTI messages
 */

#ifndef PX1125DP_H
#define PX1125DP_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/*******************************************************************************
 * Version
 ******************************************************************************/
#define PX1125DP_VERSION_MAJOR  1
#define PX1125DP_VERSION_MINOR  0
#define PX1125DP_VERSION_PATCH  0

/*******************************************************************************
 * Configuration
 ******************************************************************************/
#ifndef PX1125DP_MAX_SATELLITES
#define PX1125DP_MAX_SATELLITES     32
#endif

#ifndef PX1125DP_RX_BUFFER_SIZE
#define PX1125DP_RX_BUFFER_SIZE     512
#endif

#ifndef PX1125DP_TX_BUFFER_SIZE
#define PX1125DP_TX_BUFFER_SIZE     256
#endif

/*******************************************************************************
 * Error Codes
 ******************************************************************************/
typedef enum {
    PX1125DP_OK = 0,
    PX1125DP_ERR_NULL_PTR,
    PX1125DP_ERR_INVALID_PARAM,
    PX1125DP_ERR_BUFFER_FULL,
    PX1125DP_ERR_CHECKSUM,
    PX1125DP_ERR_PARSE,
    PX1125DP_ERR_TIMEOUT,
    PX1125DP_ERR_NOT_READY,
    PX1125DP_ERR_HAL
} px1125dp_err_t;

/*******************************************************************************
 * Enumerations
 ******************************************************************************/

/** GPS Fix Quality (GGA field) */
typedef enum {
    PX1125DP_FIX_INVALID = 0,
    PX1125DP_FIX_GPS = 1,
    PX1125DP_FIX_DGPS = 2,
    PX1125DP_FIX_PPS = 3,
    PX1125DP_FIX_RTK_FIXED = 4,
    PX1125DP_FIX_RTK_FLOAT = 5,
    PX1125DP_FIX_ESTIMATED = 6,
    PX1125DP_FIX_MANUAL = 7,
    PX1125DP_FIX_SIMULATION = 8
} px1125dp_fix_quality_t;

/** Position Mode (RMC/GLL field) */
typedef enum {
    PX1125DP_MODE_AUTONOMOUS = 'A',
    PX1125DP_MODE_DIFFERENTIAL = 'D',
    PX1125DP_MODE_ESTIMATED = 'E',
    PX1125DP_MODE_MANUAL = 'M',
    PX1125DP_MODE_SIMULATOR = 'S',
    PX1125DP_MODE_NOT_VALID = 'N'
} px1125dp_pos_mode_t;

/** Dead Reckoning Navigation Mode */
typedef enum {
    PX1125DP_NAV_NO_FIX = 0,
    PX1125DP_NAV_2D_FIX = 1,
    PX1125DP_NAV_3D_FIX = 2,
    PX1125DP_NAV_3D_DR = 3,
    PX1125DP_NAV_PURE_DR = 4
} px1125dp_nav_mode_t;

/** DR Calibration State */
typedef enum {
    PX1125DP_CAL_UNCALIBRATED = 0,
    PX1125DP_CAL_CALIBRATING = 1,
    PX1125DP_CAL_CALIBRATED = 2
} px1125dp_cal_state_t;

/** Binary Protocol Message Classes */
typedef enum {
    PX1125DP_MSG_CLASS_INPUT = 0x00,
    PX1125DP_MSG_CLASS_OUTPUT = 0x01
} px1125dp_msg_class_t;

/** System Type for GSA/GSV */
typedef enum {
    PX1125DP_SYS_GPS = 0,
    PX1125DP_SYS_GLONASS = 1,
    PX1125DP_SYS_GALILEO = 2,
    PX1125DP_SYS_BEIDOU = 3,
    PX1125DP_SYS_QZSS = 4,
    PX1125DP_SYS_SBAS = 5
} px1125dp_gnss_system_t;

/*******************************************************************************
 * Data Structures - NMEA Messages
 ******************************************************************************/

/** Time structure */
typedef struct {
    uint8_t hour;
    uint8_t minute;
    uint8_t second;
    uint16_t millisecond;
    bool valid;
} px1125dp_time_t;

/** Date structure */
typedef struct {
    uint8_t day;
    uint8_t month;
    uint16_t year;
    bool valid;
} px1125dp_date_t;

/** Geographic coordinate */
typedef struct {
    double degrees;         /**< Decimal degrees (negative for S/W) */
    double raw_value;       /**< Raw NMEA value (ddmm.mmmm) */
    char hemisphere;        /**< N/S or E/W */
    bool valid;
} px1125dp_coord_t;

/** GGA - Global Positioning System Fix Data */
typedef struct {
    px1125dp_time_t time;
    px1125dp_coord_t latitude;
    px1125dp_coord_t longitude;
    px1125dp_fix_quality_t fix_quality;
    uint8_t satellites_used;
    float hdop;
    float altitude;             /**< Altitude above mean sea level (m) */
    float geoid_separation;     /**< Geoid separation (m) */
    float dgps_age;             /**< Age of DGPS data (s) */
    uint16_t dgps_station_id;
    bool valid;
} px1125dp_gga_t;

/** GLL - Geographic Position */
typedef struct {
    px1125dp_coord_t latitude;
    px1125dp_coord_t longitude;
    px1125dp_time_t time;
    char status;                /**< A=valid, V=invalid */
    px1125dp_pos_mode_t mode;
    bool valid;
} px1125dp_gll_t;

/** Satellite info for GSA/GSV */
typedef struct {
    uint8_t prn;
    uint8_t elevation;          /**< Elevation (degrees) */
    uint16_t azimuth;           /**< Azimuth (degrees) */
    uint8_t snr;                /**< Signal-to-noise ratio (dB-Hz) */
    px1125dp_gnss_system_t system;
    bool tracked;
} px1125dp_satellite_t;

/** GSA - GNSS DOP and Active Satellites */
typedef struct {
    char mode_selection;        /**< A=auto, M=manual */
    uint8_t fix_type;           /**< 1=no fix, 2=2D, 3=3D */
    uint8_t satellite_prns[12]; /**< PRNs of satellites used */
    uint8_t satellites_used;
    float pdop;
    float hdop;
    float vdop;
    px1125dp_gnss_system_t system_id;
    bool valid;
} px1125dp_gsa_t;

/** GSV - GNSS Satellites in View */
typedef struct {
    uint8_t total_messages;
    uint8_t message_number;
    uint8_t satellites_in_view;
    px1125dp_satellite_t satellites[PX1125DP_MAX_SATELLITES];
    uint8_t satellite_count;
    px1125dp_gnss_system_t system_id;
    bool valid;
} px1125dp_gsv_t;

/** RMC - Recommended Minimum Navigation Information */
typedef struct {
    px1125dp_time_t time;
    char status;                /**< A=valid, V=warning */
    px1125dp_coord_t latitude;
    px1125dp_coord_t longitude;
    float speed_knots;          /**< Speed over ground (knots) */
    float speed_kmh;            /**< Speed over ground (km/h) */
    float course;               /**< Course over ground (degrees) */
    px1125dp_date_t date;
    float magnetic_variation;
    char mag_var_direction;     /**< E/W */
    px1125dp_pos_mode_t mode;
    bool valid;
} px1125dp_rmc_t;

/** VTG - Course Over Ground and Ground Speed */
typedef struct {
    float course_true;          /**< Course over ground (true, degrees) */
    float course_magnetic;      /**< Course over ground (magnetic, degrees) */
    float speed_knots;          /**< Speed over ground (knots) */
    float speed_kmh;            /**< Speed over ground (km/h) */
    px1125dp_pos_mode_t mode;
    bool valid;
} px1125dp_vtg_t;

/** ZDA - Time and Date */
typedef struct {
    px1125dp_time_t time;
    px1125dp_date_t date;
    int8_t local_zone_hours;    /**< Local zone hours (-13 to +13) */
    uint8_t local_zone_minutes; /**< Local zone minutes (0-59) */
    bool valid;
} px1125dp_zda_t;

/*******************************************************************************
 * Data Structures - PSTI Proprietary Messages
 * Reference: PX1125DP-02 Datasheet
 ******************************************************************************/

/** PSTI,20 - DR Navigation Status 
 * Example: $PSTI,20,1,1,1,32,A,0,1,821.95,20.73,-13.45,6.63*40
 */
typedef struct {
    bool dr_calibrated;         /**< DR calibration status (1=calibrated) */
    bool gyro_calibrated;       /**< Gyro calibration status (1=calibrated) */
    bool sensor_available;      /**< Sensor input available (1=available) */
    uint16_t odom_pulse_count;  /**< ADR: pulse count, ODR: 0 */
    char pos_mode;              /**< A=GPS fix, N=invalid, E=DR mode */
    bool moving_backward;       /**< 1=backward, 0=forward (ADR only) */
    bool antenna_available;     /**< Antenna detection (reserved) */
    float gyro_bias_raw;        /**< Z-axis gyro bias (0.002V units) */
    float odom_scale;           /**< ADR: cm/pulse, ODR: 100 */
    float z_rotation_rate;      /**< Z-axis rotation rate (deg/sec) */
    float distance_per_sec;     /**< ADR: distance moved (m), ODR: 0 */
    bool valid;
} px1125dp_psti20_t;

/** PSTI,060 - Attitude Data (Roll, Pitch, Heading)
 * Example: $PSTI,060,1,V,1.3,-3.2,76.3,,,,,,,,*7F
 */
typedef struct {
    bool att_valid;             /**< Attitude validity (1=valid) */
    char vehicle_frame;         /**< 'V' for vehicle frame */
    float roll;                 /**< Roll angle (degrees, -180 to +180) */
    float pitch;                /**< Pitch angle (degrees, -90 to +90) */
    float heading;              /**< Heading (degrees, 0 to 360) */
    bool valid;
} px1125dp_psti060_t;

/** PSTI,063 - Gyroscope Data with Bias
 * Example: $PSTI,063,G,-0.84,0.05,1.93,C,-0.83,0.06,1.90*04
 */
typedef struct {
    float gyro_x;               /**< Average gyro X (deg/s) */
    float gyro_y;               /**< Average gyro Y (deg/s) */
    float gyro_z;               /**< Average gyro Z (deg/s) */
    bool calibrated;            /**< C=calibrated, N=not calibrated */
    float bias_x;               /**< Gyro bias X (deg/s) */
    float bias_y;               /**< Gyro bias Y (deg/s) */
    float bias_z;               /**< Gyro bias Z (deg/s) */
    bool valid;
} px1125dp_psti063_t;

/** PSTI,065 - Accelerometer Data with Bias
 * Example: $PSTI,065,A,-1.09,-1.02,10.22,C,-0.78,0.04,0.43*18
 */
typedef struct {
    float accel_x;              /**< Average accel X (m/s²) */
    float accel_y;              /**< Average accel Y (m/s²) */
    float accel_z;              /**< Average accel Z (m/s²) */
    bool calibrated;            /**< C=calibrated, N=not calibrated */
    float bias_x;               /**< Accel bias X (m/s²) */
    float bias_y;               /**< Accel bias Y (m/s²) */
    float bias_z;               /**< Accel bias Z (m/s²) */
    bool valid;
} px1125dp_psti065_t;

/** PSTI,067 - Odometer Data
 * Example: $PSTI,067,O,240,0,C,0.03,6.64*0E
 */
typedef struct {
    uint16_t pulse_count;       /**< Odometer pulse count */
    bool moving_backward;       /**< 1=backward, 0=forward */
    bool calibrated;            /**< C=calibrated, N=not calibrated */
    float scale_factor;         /**< Odometer scaling factor (m/pulse) */
    float distance;             /**< Distance traveled (m) */
    bool valid;
} px1125dp_psti067_t;

/** PSTI,068 - Barometer Data
 * Example: $PSTI,068,B,1007.31,1013.25,C,49.56,-1.05*1A
 */
typedef struct {
    float pressure;             /**< Pressure (hPa/mbar) */
    float ref_pressure;         /**< Reference pressure (hPa/mbar) */
    bool calibrated;            /**< C=calibrated, N=not calibrated */
    float raw_altitude;         /**< Raw altitude (m) */
    float altitude;             /**< Ellipsoid height (m) */
    bool valid;
} px1125dp_psti068_t;

/** PSTI,070 - Temperature Data
 * Example: $PSTI,070,T,B,27.2*26
 */
typedef struct {
    char sensor_type;           /**< A=accel, B=baro, G=gyro, I=IMU, T=standalone */
    float temperature;          /**< Temperature (°C) */
    bool valid;
} px1125dp_psti070_t;

/** PSTI,071 - Raw MEMS Sensor Data
 * Example: $PSTI,071,1988,217364.500,G,-0.01,-0.00,0.00,A,0.76,-1.43,-10.01*12
 */
typedef struct {
    uint16_t week_number;       /**< GPS week number */
    double tow;                 /**< Time of week (seconds) */
    float gyro_x;               /**< Average gyro X (deg/s) */
    float gyro_y;               /**< Average gyro Y (deg/s) */
    float gyro_z;               /**< Average gyro Z (deg/s) */
    float accel_x;              /**< Average accel X (m/s²) */
    float accel_y;              /**< Average accel Y (m/s²) */
    float accel_z;              /**< Average accel Z (m/s²) */
    bool valid;
} px1125dp_psti071_t;

/*******************************************************************************
 * Aggregated Data Structure
 ******************************************************************************/

/** Complete GNSS data state */
typedef struct {
    /* Standard NMEA */
    px1125dp_gga_t gga;
    px1125dp_gll_t gll;
    px1125dp_gsa_t gsa[6];      /**< One per constellation */
    px1125dp_gsv_t gsv;
    px1125dp_rmc_t rmc;
    px1125dp_vtg_t vtg;
    px1125dp_zda_t zda;
    
    /* Proprietary PSTI (per PX1125DP-02 datasheet) */
    px1125dp_psti20_t dr_status;     /**< PSTI,20 - DR navigation status */
    px1125dp_psti060_t attitude;     /**< PSTI,060 - Attitude */
    px1125dp_psti063_t gyro;         /**< PSTI,063 - Gyroscope data */
    px1125dp_psti065_t accel;        /**< PSTI,065 - Accelerometer data */
    px1125dp_psti067_t odometer;     /**< PSTI,067 - Odometer data */
    px1125dp_psti068_t baro;         /**< PSTI,068 - Barometer data */
    px1125dp_psti070_t temperature;  /**< PSTI,070 - Temperature data */
    px1125dp_psti071_t imu;          /**< PSTI,071 - Raw MEMS data */
    
    /* Computed values */
    double latitude;            /**< Latest latitude (decimal degrees) */
    double longitude;           /**< Latest longitude (decimal degrees) */
    float altitude;             /**< Latest altitude (m) */
    float speed_kmh;            /**< Latest speed (km/h) */
    float heading;              /**< Latest heading (degrees) */
    bool has_fix;               /**< True if valid fix */
    uint32_t fix_timestamp_ms;  /**< Timestamp of last fix */
    
    /* Statistics */
    uint32_t messages_parsed;
    uint32_t parse_errors;
    uint32_t checksum_errors;
} px1125dp_data_t;

/*******************************************************************************
 * Callback Types
 ******************************************************************************/

typedef void (*px1125dp_gga_cb_t)(const px1125dp_gga_t *data, void *user_data);
typedef void (*px1125dp_rmc_cb_t)(const px1125dp_rmc_t *data, void *user_data);
typedef void (*px1125dp_vtg_cb_t)(const px1125dp_vtg_t *data, void *user_data);
typedef void (*px1125dp_gsa_cb_t)(const px1125dp_gsa_t *data, void *user_data);
typedef void (*px1125dp_gsv_cb_t)(const px1125dp_gsv_t *data, void *user_data);
typedef void (*px1125dp_zda_cb_t)(const px1125dp_zda_t *data, void *user_data);
typedef void (*px1125dp_attitude_cb_t)(const px1125dp_psti060_t *data, void *user_data);
typedef void (*px1125dp_imu_cb_t)(const px1125dp_psti071_t *data, void *user_data);
typedef void (*px1125dp_baro_cb_t)(const px1125dp_psti068_t *data, void *user_data);
typedef void (*px1125dp_dr_status_cb_t)(const px1125dp_psti20_t *data, void *user_data);
typedef void (*px1125dp_any_cb_t)(const char *sentence, void *user_data);

/** Callback collection */
typedef struct {
    px1125dp_gga_cb_t on_gga;
    px1125dp_rmc_cb_t on_rmc;
    px1125dp_vtg_cb_t on_vtg;
    px1125dp_gsa_cb_t on_gsa;
    px1125dp_gsv_cb_t on_gsv;
    px1125dp_zda_cb_t on_zda;
    px1125dp_attitude_cb_t on_attitude;
    px1125dp_imu_cb_t on_imu;
    px1125dp_baro_cb_t on_baro;
    px1125dp_dr_status_cb_t on_dr_status;
    px1125dp_any_cb_t on_any;
    void *user_data;
} px1125dp_callbacks_t;

/*******************************************************************************
 * Platform Abstraction Layer (HAL)
 ******************************************************************************/

/** HAL function pointers */
typedef struct {
    /** Initialize UART (returns 0 on success) */
    int (*uart_init)(uint32_t baud_rate);
    
    /** Write bytes to UART (returns bytes written, -1 on error) */
    int (*uart_write)(const uint8_t *data, size_t len);
    
    /** Read bytes from UART (returns bytes read, -1 on error) */
    int (*uart_read)(uint8_t *data, size_t max_len);
    
    /** Check if UART has data available (returns number of bytes) */
    int (*uart_available)(void);
    
    /** Flush UART buffers */
    void (*uart_flush)(void);
    
    /** Get system time in milliseconds */
    uint32_t (*get_time_ms)(void);
    
    /** Delay in milliseconds */
    void (*delay_ms)(uint32_t ms);
    
    /** Optional: mutex lock for thread safety */
    void (*mutex_lock)(void);
    void (*mutex_unlock)(void);
} px1125dp_hal_t;

/*******************************************************************************
 * Device Handle
 ******************************************************************************/

typedef struct {
    /* HAL */
    px1125dp_hal_t hal;
    bool hal_initialized;
    
    /* Receive buffer */
    char rx_buffer[PX1125DP_RX_BUFFER_SIZE];
    uint16_t rx_index;
    bool rx_overflow;
    
    /* Parsed data */
    px1125dp_data_t data;
    
    /* Callbacks */
    px1125dp_callbacks_t callbacks;
    
    /* Configuration */
    bool use_mutex;
    uint32_t timeout_ms;
} px1125dp_handle_t;

/*******************************************************************************
 * Core API Functions
 ******************************************************************************/

/**
 * @brief Initialize PX1125DP handle with HAL functions
 * @param handle Pointer to handle structure
 * @param hal Pointer to HAL function pointers
 * @return PX1125DP_OK on success
 */
px1125dp_err_t px1125dp_init(px1125dp_handle_t *handle, const px1125dp_hal_t *hal);

/**
 * @brief De-initialize and cleanup
 * @param handle Pointer to handle structure
 */
void px1125dp_deinit(px1125dp_handle_t *handle);

/**
 * @brief Process incoming data (call in main loop or from ISR)
 * @param handle Pointer to handle structure
 * @return Number of complete messages processed
 */
int px1125dp_process(px1125dp_handle_t *handle);

/**
 * @brief Feed raw byte to parser (for manual byte-by-byte feeding)
 * @param handle Pointer to handle structure
 * @param byte Input byte
 * @return PX1125DP_OK if sentence complete and parsed
 */
px1125dp_err_t px1125dp_feed_byte(px1125dp_handle_t *handle, uint8_t byte);

/**
 * @brief Feed buffer to parser
 * @param handle Pointer to handle structure
 * @param data Input buffer
 * @param len Buffer length
 * @return Number of messages parsed
 */
int px1125dp_feed_buffer(px1125dp_handle_t *handle, const uint8_t *data, size_t len);

/**
 * @brief Parse single NMEA sentence
 * @param handle Pointer to handle structure
 * @param sentence Null-terminated NMEA sentence
 * @return PX1125DP_OK on success
 */
px1125dp_err_t px1125dp_parse_sentence(px1125dp_handle_t *handle, const char *sentence);

/**
 * @brief Get pointer to current data
 * @param handle Pointer to handle structure
 * @return Pointer to data structure (read-only)
 */
const px1125dp_data_t* px1125dp_get_data(const px1125dp_handle_t *handle);

/**
 * @brief Check if valid fix is available
 * @param handle Pointer to handle structure
 * @return true if valid fix available
 */
bool px1125dp_has_fix(const px1125dp_handle_t *handle);

/**
 * @brief Get current position
 * @param handle Pointer to handle structure
 * @param lat Output latitude (decimal degrees)
 * @param lon Output longitude (decimal degrees)
 * @param alt Output altitude (meters, can be NULL)
 * @return PX1125DP_OK if valid position available
 */
px1125dp_err_t px1125dp_get_position(const px1125dp_handle_t *handle, 
                                      double *lat, double *lon, float *alt);

/**
 * @brief Get current velocity
 * @param handle Pointer to handle structure
 * @param speed_kmh Output speed in km/h
 * @param heading Output heading in degrees (can be NULL)
 * @return PX1125DP_OK if valid velocity available
 */
px1125dp_err_t px1125dp_get_velocity(const px1125dp_handle_t *handle,
                                      float *speed_kmh, float *heading);

/**
 * @brief Get IMU data
 * @param handle Pointer to handle structure
 * @param gyro Output gyroscope data (deg/s, x/y/z array)
 * @param accel Output accelerometer data (m/s², x/y/z array)
 * @return PX1125DP_OK if valid IMU data available
 */
px1125dp_err_t px1125dp_get_imu(const px1125dp_handle_t *handle,
                                 float gyro[3], float accel[3]);

/**
 * @brief Get attitude (roll, pitch, heading)
 * @param handle Pointer to handle structure
 * @param roll Output roll angle (degrees)
 * @param pitch Output pitch angle (degrees)
 * @param heading Output heading (degrees)
 * @return PX1125DP_OK if valid attitude available
 */
px1125dp_err_t px1125dp_get_attitude(const px1125dp_handle_t *handle,
                                      float *roll, float *pitch, float *heading);

/**
 * @brief Get barometer data
 * @param handle Pointer to handle structure
 * @param pressure Output pressure (Pa)
 * @param temperature Output temperature (°C, can be NULL)
 * @param altitude Output barometric altitude (m, can be NULL)
 * @return PX1125DP_OK if valid baro data available
 */
px1125dp_err_t px1125dp_get_baro(const px1125dp_handle_t *handle,
                                  float *pressure, float *temperature, float *altitude);

/*******************************************************************************
 * Callback Registration
 ******************************************************************************/

/**
 * @brief Register all callbacks at once
 * @param handle Pointer to handle structure
 * @param callbacks Pointer to callback structure
 */
void px1125dp_set_callbacks(px1125dp_handle_t *handle, const px1125dp_callbacks_t *callbacks);

/**
 * @brief Register GGA callback
 */
void px1125dp_on_gga(px1125dp_handle_t *handle, px1125dp_gga_cb_t cb, void *user_data);

/**
 * @brief Register RMC callback
 */
void px1125dp_on_rmc(px1125dp_handle_t *handle, px1125dp_rmc_cb_t cb, void *user_data);

/**
 * @brief Register attitude callback
 */
void px1125dp_on_attitude(px1125dp_handle_t *handle, px1125dp_attitude_cb_t cb, void *user_data);

/**
 * @brief Register IMU callback
 */
void px1125dp_on_imu(px1125dp_handle_t *handle, px1125dp_imu_cb_t cb, void *user_data);

/**
 * @brief Register barometer callback
 */
void px1125dp_on_baro(px1125dp_handle_t *handle, px1125dp_baro_cb_t cb, void *user_data);

/**
 * @brief Register DR status callback
 */
void px1125dp_on_dr_status(px1125dp_handle_t *handle, px1125dp_dr_status_cb_t cb, void *user_data);

/*******************************************************************************
 * Configuration Commands (Binary Protocol)
 ******************************************************************************/

/**
 * @brief Send software reset command
 * @param handle Pointer to handle structure
 * @param reset_type 0=hot, 1=warm, 2=cold
 * @return PX1125DP_OK on success
 */
px1125dp_err_t px1125dp_reset(px1125dp_handle_t *handle, uint8_t reset_type);

/**
 * @brief Set NMEA message output rate
 * @param handle Pointer to handle structure
 * @param gga_rate GGA output rate (0=off, 1-255)
 * @param rmc_rate RMC output rate
 * @param vtg_rate VTG output rate
 * @param gsa_rate GSA output rate
 * @param gsv_rate GSV output rate
 * @param zda_rate ZDA output rate
 * @return PX1125DP_OK on success
 */
px1125dp_err_t px1125dp_set_nmea_rate(px1125dp_handle_t *handle,
                                       uint8_t gga_rate, uint8_t rmc_rate,
                                       uint8_t vtg_rate, uint8_t gsa_rate,
                                       uint8_t gsv_rate, uint8_t zda_rate);

/**
 * @brief Set navigation update rate
 * @param handle Pointer to handle structure
 * @param rate_hz Update rate in Hz (1, 2, 4, 5, 8, 10, 20, 25, 50)
 * @return PX1125DP_OK on success
 */
px1125dp_err_t px1125dp_set_update_rate(px1125dp_handle_t *handle, uint8_t rate_hz);

/**
 * @brief Set baud rate
 * @param handle Pointer to handle structure
 * @param baud_rate New baud rate (4800, 9600, 19200, 38400, 57600, 115200, 230400)
 * @return PX1125DP_OK on success
 */
px1125dp_err_t px1125dp_set_baud_rate(px1125dp_handle_t *handle, uint32_t baud_rate);

/**
 * @brief Enable/disable PSTI messages
 * @param handle Pointer to handle structure
 * @param psti_id PSTI message ID (20, 30, 32, 60, 63, 65, 68, 70, 71)
 * @param enable true to enable, false to disable
 * @return PX1125DP_OK on success
 */
px1125dp_err_t px1125dp_set_psti_output(px1125dp_handle_t *handle, uint8_t psti_id, bool enable);

/**
 * @brief Enable DR mode
 * @param handle Pointer to handle structure
 * @param mode 0=disable, 1=ADR (with odometer), 2=ODR (odometer-less)
 * @return PX1125DP_OK on success
 */
px1125dp_err_t px1125dp_set_dr_mode(px1125dp_handle_t *handle, uint8_t mode);

/**
 * @brief Save current configuration to flash
 * @param handle Pointer to handle structure
 * @return PX1125DP_OK on success
 */
px1125dp_err_t px1125dp_save_config(px1125dp_handle_t *handle);

/**
 * @brief Query firmware version
 * @param handle Pointer to handle structure
 * @param version Output buffer (min 32 bytes)
 * @param max_len Buffer size
 * @return PX1125DP_OK on success
 */
px1125dp_err_t px1125dp_get_version(px1125dp_handle_t *handle, char *version, size_t max_len);

/*******************************************************************************
 * Utility Functions
 ******************************************************************************/

/**
 * @brief Calculate NMEA checksum
 * @param sentence NMEA sentence (without $ and *XX)
 * @return Calculated checksum
 */
uint8_t px1125dp_nmea_checksum(const char *sentence);

/**
 * @brief Verify NMEA checksum
 * @param sentence Complete NMEA sentence with $ and *XX
 * @return true if checksum valid
 */
bool px1125dp_verify_checksum(const char *sentence);

/**
 * @brief Convert NMEA coordinates to decimal degrees
 * @param nmea_coord NMEA coordinate value (ddmm.mmmm or dddmm.mmmm)
 * @param hemisphere 'N', 'S', 'E', or 'W'
 * @return Decimal degrees (negative for S/W)
 */
double px1125dp_nmea_to_degrees(double nmea_coord, char hemisphere);

/**
 * @brief Convert knots to km/h
 */
float px1125dp_knots_to_kmh(float knots);

/**
 * @brief Convert knots to m/s
 */
float px1125dp_knots_to_ms(float knots);

/**
 * @brief Calculate distance between two coordinates (Haversine)
 * @param lat1 First latitude (decimal degrees)
 * @param lon1 First longitude (decimal degrees)
 * @param lat2 Second latitude (decimal degrees)
 * @param lon2 Second longitude (decimal degrees)
 * @return Distance in meters
 */
double px1125dp_distance(double lat1, double lon1, double lat2, double lon2);

/**
 * @brief Calculate bearing between two coordinates
 * @return Bearing in degrees (0-360)
 */
double px1125dp_bearing(double lat1, double lon1, double lat2, double lon2);

#ifdef __cplusplus
}
#endif

#endif /* PX1125DP_H */
