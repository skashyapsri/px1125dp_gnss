/**
 * @file px1125dp.c
 * @brief PX1125DP-02 GNSS Library Implementation
 */

#include "px1125dp.h"
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <math.h>
#include <ctype.h>

/*******************************************************************************
 * Constants
 ******************************************************************************/
#define NMEA_START_CHAR     '$'
#define NMEA_END_CHAR       '\n'
#define NMEA_CHECKSUM_CHAR  '*'
#define NMEA_FIELD_SEP      ','

#define KNOTS_TO_KMH        1.852f
#define KNOTS_TO_MS         0.514444f
#define EARTH_RADIUS_M      6371000.0
#define DEG_TO_RAD          0.017453292519943295
#define RAD_TO_DEG          57.29577951308232

/*******************************************************************************
 * Binary Protocol Constants
 ******************************************************************************/
#define BIN_SYNC1           0xA0
#define BIN_SYNC2           0xA1
#define BIN_END1            0x0D
#define BIN_END2            0x0A

/* Message IDs */
#define MSG_SYSTEM_RESTART      0x01
#define MSG_QUERY_SW_VERSION    0x02
#define MSG_SET_SERIAL_PORT     0x05
#define MSG_CFG_NMEA_OUTPUT     0x08
#define MSG_CFG_NAV_RATE        0x0E
#define MSG_CFG_PSTI_OUTPUT     0x10
#define MSG_CFG_DR_MODE         0x5A
#define MSG_SAVE_CONFIG         0x53

/*******************************************************************************
 * Internal Function Prototypes
 ******************************************************************************/
static void lock(px1125dp_handle_t *handle);
static void unlock(px1125dp_handle_t *handle);
static px1125dp_err_t process_sentence(px1125dp_handle_t *handle, const char *sentence);
static px1125dp_err_t parse_gga(px1125dp_handle_t *handle, const char *sentence);
static px1125dp_err_t parse_gll(px1125dp_handle_t *handle, const char *sentence);
static px1125dp_err_t parse_gsa(px1125dp_handle_t *handle, const char *sentence);
static px1125dp_err_t parse_gsv(px1125dp_handle_t *handle, const char *sentence);
static px1125dp_err_t parse_rmc(px1125dp_handle_t *handle, const char *sentence);
static px1125dp_err_t parse_vtg(px1125dp_handle_t *handle, const char *sentence);
static px1125dp_err_t parse_zda(px1125dp_handle_t *handle, const char *sentence);
static px1125dp_err_t parse_psti(px1125dp_handle_t *handle, const char *sentence);
static px1125dp_err_t parse_psti20(px1125dp_handle_t *handle, const char *sentence);
static px1125dp_err_t parse_psti060(px1125dp_handle_t *handle, const char *sentence);
static px1125dp_err_t parse_psti063(px1125dp_handle_t *handle, const char *sentence);
static px1125dp_err_t parse_psti065(px1125dp_handle_t *handle, const char *sentence);
static px1125dp_err_t parse_psti067(px1125dp_handle_t *handle, const char *sentence);
static px1125dp_err_t parse_psti068(px1125dp_handle_t *handle, const char *sentence);
static px1125dp_err_t parse_psti070(px1125dp_handle_t *handle, const char *sentence);
static px1125dp_err_t parse_psti071(px1125dp_handle_t *handle, const char *sentence);

static const char* get_field(const char *sentence, int field_num, char *buf, size_t buf_size);
static bool parse_time(const char *field, px1125dp_time_t *time);
static bool parse_date(const char *field, px1125dp_date_t *date);
static bool parse_coord(const char *value, const char *hemisphere, px1125dp_coord_t *coord);
static float parse_float(const char *field);
static int parse_int(const char *field);
static px1125dp_err_t send_binary_msg(px1125dp_handle_t *handle, uint8_t msg_id, 
                                       const uint8_t *payload, uint16_t len);

/*******************************************************************************
 * Initialization
 ******************************************************************************/

px1125dp_err_t px1125dp_init(px1125dp_handle_t *handle, const px1125dp_hal_t *hal) {
    if (!handle || !hal) {
        return PX1125DP_ERR_NULL_PTR;
    }
    
    /* Clear handle */
    memset(handle, 0, sizeof(px1125dp_handle_t));
    
    /* Copy HAL */
    memcpy(&handle->hal, hal, sizeof(px1125dp_hal_t));
    
    /* Validate minimum HAL requirements */
    if (!handle->hal.uart_read || !handle->hal.uart_write) {
        return PX1125DP_ERR_INVALID_PARAM;
    }
    
    /* Set defaults */
    handle->timeout_ms = 1000;
    handle->use_mutex = (hal->mutex_lock != NULL && hal->mutex_unlock != NULL);
    
    /* Initialize UART if function provided */
    if (handle->hal.uart_init) {
        if (handle->hal.uart_init(115200) != 0) {
            return PX1125DP_ERR_HAL;
        }
    }
    
    handle->hal_initialized = true;
    return PX1125DP_OK;
}

void px1125dp_deinit(px1125dp_handle_t *handle) {
    if (handle) {
        memset(handle, 0, sizeof(px1125dp_handle_t));
    }
}

/*******************************************************************************
 * Thread Safety
 ******************************************************************************/

static void lock(px1125dp_handle_t *handle) {
    if (handle->use_mutex && handle->hal.mutex_lock) {
        handle->hal.mutex_lock();
    }
}

static void unlock(px1125dp_handle_t *handle) {
    if (handle->use_mutex && handle->hal.mutex_unlock) {
        handle->hal.mutex_unlock();
    }
}

/*******************************************************************************
 * Data Processing
 ******************************************************************************/

int px1125dp_process(px1125dp_handle_t *handle) {
    if (!handle || !handle->hal_initialized) {
        return 0;
    }
    
    int available = 0;
    if (handle->hal.uart_available) {
        available = handle->hal.uart_available();
    } else {
        available = PX1125DP_RX_BUFFER_SIZE;
    }
    
    if (available <= 0) {
        return 0;
    }
    
    uint8_t temp_buf[64];
    int to_read = (available > (int)sizeof(temp_buf)) ? (int)sizeof(temp_buf) : available;
    int bytes_read = handle->hal.uart_read(temp_buf, to_read);
    
    if (bytes_read > 0) {
        return px1125dp_feed_buffer(handle, temp_buf, bytes_read);
    }
    
    return 0;
}

px1125dp_err_t px1125dp_feed_byte(px1125dp_handle_t *handle, uint8_t byte) {
    if (!handle) {
        return PX1125DP_ERR_NULL_PTR;
    }
    
    /* Handle start of sentence */
    if (byte == NMEA_START_CHAR) {
        handle->rx_index = 0;
        handle->rx_overflow = false;
    }
    
    /* Store byte */
    if (handle->rx_index < PX1125DP_RX_BUFFER_SIZE - 1) {
        handle->rx_buffer[handle->rx_index++] = (char)byte;
    } else {
        handle->rx_overflow = true;
    }
    
    /* Check for end of sentence */
    if (byte == NMEA_END_CHAR) {
        if (!handle->rx_overflow && handle->rx_index > 0) {
            handle->rx_buffer[handle->rx_index] = '\0';
            
            /* Remove trailing CR/LF */
            while (handle->rx_index > 0 && 
                   (handle->rx_buffer[handle->rx_index-1] == '\r' ||
                    handle->rx_buffer[handle->rx_index-1] == '\n')) {
                handle->rx_buffer[--handle->rx_index] = '\0';
            }
            
            px1125dp_err_t result = px1125dp_parse_sentence(handle, handle->rx_buffer);
            handle->rx_index = 0;
            return result;
        }
        handle->rx_index = 0;
        handle->rx_overflow = false;
    }
    
    return PX1125DP_ERR_NOT_READY;
}

int px1125dp_feed_buffer(px1125dp_handle_t *handle, const uint8_t *data, size_t len) {
    if (!handle || !data) {
        return 0;
    }
    
    int messages = 0;
    for (size_t i = 0; i < len; i++) {
        if (px1125dp_feed_byte(handle, data[i]) == PX1125DP_OK) {
            messages++;
        }
    }
    return messages;
}

px1125dp_err_t px1125dp_parse_sentence(px1125dp_handle_t *handle, const char *sentence) {
    if (!handle || !sentence) {
        return PX1125DP_ERR_NULL_PTR;
    }
    
    /* Skip leading $ if present */
    const char *p = sentence;
    if (*p == '$') p++;
    
    /* Verify checksum */
    if (!px1125dp_verify_checksum(sentence)) {
        handle->data.checksum_errors++;
        return PX1125DP_ERR_CHECKSUM;
    }
    
    /* Call any-message callback */
    if (handle->callbacks.on_any) {
        handle->callbacks.on_any(sentence, handle->callbacks.user_data);
    }
    
    lock(handle);
    px1125dp_err_t result = process_sentence(handle, p);
    unlock(handle);
    
    if (result == PX1125DP_OK) {
        handle->data.messages_parsed++;
    } else {
        handle->data.parse_errors++;
    }
    
    return result;
}

static px1125dp_err_t process_sentence(px1125dp_handle_t *handle, const char *sentence) {
    /* Identify message type */
    if (strncmp(sentence, "GPGGA", 5) == 0 || strncmp(sentence, "GNGGA", 5) == 0) {
        return parse_gga(handle, sentence);
    }
    else if (strncmp(sentence, "GPGLL", 5) == 0 || strncmp(sentence, "GNGLL", 5) == 0) {
        return parse_gll(handle, sentence);
    }
    else if (strncmp(sentence, "GPGSA", 5) == 0 || strncmp(sentence, "GNGSA", 5) == 0 ||
             strncmp(sentence, "BDGSA", 5) == 0 || strncmp(sentence, "GAGSA", 5) == 0) {
        return parse_gsa(handle, sentence);
    }
    else if (strncmp(sentence, "GPGSV", 5) == 0 || strncmp(sentence, "GLGSV", 5) == 0 ||
             strncmp(sentence, "BDGSV", 5) == 0 || strncmp(sentence, "GAGSV", 5) == 0) {
        return parse_gsv(handle, sentence);
    }
    else if (strncmp(sentence, "GPRMC", 5) == 0 || strncmp(sentence, "GNRMC", 5) == 0) {
        return parse_rmc(handle, sentence);
    }
    else if (strncmp(sentence, "GPVTG", 5) == 0 || strncmp(sentence, "GNVTG", 5) == 0) {
        return parse_vtg(handle, sentence);
    }
    else if (strncmp(sentence, "GPZDA", 5) == 0 || strncmp(sentence, "GNZDA", 5) == 0) {
        return parse_zda(handle, sentence);
    }
    else if (strncmp(sentence, "PSTI", 4) == 0) {
        return parse_psti(handle, sentence);
    }
    
    return PX1125DP_OK;  /* Unknown message - ignore */
}

/*******************************************************************************
 * Field Parsing Helpers
 ******************************************************************************/

static const char* get_field(const char *sentence, int field_num, char *buf, size_t buf_size) {
    if (!sentence || !buf || buf_size == 0) return NULL;
    
    const char *p = sentence;
    int field = 0;
    
    /* Skip to message type (after first comma) */
    while (*p && *p != ',') p++;
    if (*p == ',') {
        p++;
        field = 1;
    }
    
    /* Find requested field */
    while (*p && field < field_num) {
        if (*p == ',') field++;
        p++;
    }
    
    if (field != field_num) {
        buf[0] = '\0';
        return buf;
    }
    
    /* Copy field content */
    size_t i = 0;
    while (*p && *p != ',' && *p != '*' && i < buf_size - 1) {
        buf[i++] = *p++;
    }
    buf[i] = '\0';
    
    return buf;
}

static bool parse_time(const char *field, px1125dp_time_t *time) {
    if (!field || !time || strlen(field) < 6) {
        time->valid = false;
        return false;
    }
    
    char temp[3] = {0};
    
    temp[0] = field[0]; temp[1] = field[1];
    time->hour = (uint8_t)atoi(temp);
    
    temp[0] = field[2]; temp[1] = field[3];
    time->minute = (uint8_t)atoi(temp);
    
    temp[0] = field[4]; temp[1] = field[5];
    time->second = (uint8_t)atoi(temp);
    
    /* Parse milliseconds if present */
    time->millisecond = 0;
    if (field[6] == '.') {
        const char *ms = &field[7];
        int ms_val = 0;
        int digits = 0;
        while (*ms && isdigit((unsigned char)*ms) && digits < 3) {
            ms_val = ms_val * 10 + (*ms - '0');
            ms++;
            digits++;
        }
        /* Normalize to milliseconds */
        while (digits < 3) {
            ms_val *= 10;
            digits++;
        }
        time->millisecond = (uint16_t)ms_val;
    }
    
    time->valid = true;
    return true;
}

static bool parse_date(const char *field, px1125dp_date_t *date) {
    if (!field || !date || strlen(field) < 6) {
        date->valid = false;
        return false;
    }
    
    char temp[3] = {0};
    
    temp[0] = field[0]; temp[1] = field[1];
    date->day = (uint8_t)atoi(temp);
    
    temp[0] = field[2]; temp[1] = field[3];
    date->month = (uint8_t)atoi(temp);
    
    temp[0] = field[4]; temp[1] = field[5];
    int year = atoi(temp);
    date->year = (year < 80) ? (2000 + year) : (1900 + year);
    
    date->valid = true;
    return true;
}

static bool parse_coord(const char *value, const char *hemisphere, px1125dp_coord_t *coord) {
    if (!value || !hemisphere || !coord || strlen(value) == 0 || strlen(hemisphere) == 0) {
        coord->valid = false;
        return false;
    }
    
    coord->raw_value = atof(value);
    coord->hemisphere = hemisphere[0];
    coord->degrees = px1125dp_nmea_to_degrees(coord->raw_value, coord->hemisphere);
    coord->valid = true;
    return true;
}

static float parse_float(const char *field) {
    if (!field || strlen(field) == 0) return 0.0f;
    return (float)atof(field);
}

static int parse_int(const char *field) {
    if (!field || strlen(field) == 0) return 0;
    return atoi(field);
}

/*******************************************************************************
 * NMEA Message Parsers
 ******************************************************************************/

static px1125dp_err_t parse_gga(px1125dp_handle_t *handle, const char *sentence) {
    px1125dp_gga_t *gga = &handle->data.gga;
    char buf[32];
    
    parse_time(get_field(sentence, 1, buf, sizeof(buf)), &gga->time);
    parse_coord(get_field(sentence, 2, buf, sizeof(buf)), 
                get_field(sentence, 3, buf, sizeof(buf)), &gga->latitude);
    
    char lat_hem[4], lon_val[20], lon_hem[4];
    get_field(sentence, 3, lat_hem, sizeof(lat_hem));
    get_field(sentence, 4, lon_val, sizeof(lon_val));
    get_field(sentence, 5, lon_hem, sizeof(lon_hem));
    parse_coord(lon_val, lon_hem, &gga->longitude);
    
    gga->fix_quality = (px1125dp_fix_quality_t)parse_int(get_field(sentence, 6, buf, sizeof(buf)));
    gga->satellites_used = (uint8_t)parse_int(get_field(sentence, 7, buf, sizeof(buf)));
    gga->hdop = parse_float(get_field(sentence, 8, buf, sizeof(buf)));
    gga->altitude = parse_float(get_field(sentence, 9, buf, sizeof(buf)));
    gga->geoid_separation = parse_float(get_field(sentence, 11, buf, sizeof(buf)));
    gga->dgps_age = parse_float(get_field(sentence, 13, buf, sizeof(buf)));
    gga->dgps_station_id = (uint16_t)parse_int(get_field(sentence, 14, buf, sizeof(buf)));
    
    gga->valid = (gga->fix_quality > 0 && gga->latitude.valid && gga->longitude.valid);
    
    /* Update aggregated data */
    if (gga->valid) {
        handle->data.latitude = gga->latitude.degrees;
        handle->data.longitude = gga->longitude.degrees;
        handle->data.altitude = gga->altitude;
        handle->data.has_fix = true;
        if (handle->hal.get_time_ms) {
            handle->data.fix_timestamp_ms = handle->hal.get_time_ms();
        }
    }
    
    /* Callback */
    if (handle->callbacks.on_gga) {
        handle->callbacks.on_gga(gga, handle->callbacks.user_data);
    }
    
    return PX1125DP_OK;
}

static px1125dp_err_t parse_gll(px1125dp_handle_t *handle, const char *sentence) {
    px1125dp_gll_t *gll = &handle->data.gll;
    char buf[32];
    
    char lat_val[20], lat_hem[4], lon_val[20], lon_hem[4];
    get_field(sentence, 1, lat_val, sizeof(lat_val));
    get_field(sentence, 2, lat_hem, sizeof(lat_hem));
    get_field(sentence, 3, lon_val, sizeof(lon_val));
    get_field(sentence, 4, lon_hem, sizeof(lon_hem));
    
    parse_coord(lat_val, lat_hem, &gll->latitude);
    parse_coord(lon_val, lon_hem, &gll->longitude);
    parse_time(get_field(sentence, 5, buf, sizeof(buf)), &gll->time);
    
    get_field(sentence, 6, buf, sizeof(buf));
    gll->status = buf[0];
    
    get_field(sentence, 7, buf, sizeof(buf));
    gll->mode = (px1125dp_pos_mode_t)buf[0];
    
    gll->valid = (gll->status == 'A');
    
    return PX1125DP_OK;
}

static px1125dp_err_t parse_gsa(px1125dp_handle_t *handle, const char *sentence) {
    px1125dp_gsa_t gsa;
    char buf[32];
    
    memset(&gsa, 0, sizeof(gsa));
    
    get_field(sentence, 1, buf, sizeof(buf));
    gsa.mode_selection = buf[0];
    
    gsa.fix_type = (uint8_t)parse_int(get_field(sentence, 2, buf, sizeof(buf)));
    
    /* Parse satellite PRNs (fields 3-14) */
    gsa.satellites_used = 0;
    for (int i = 0; i < 12; i++) {
        int prn = parse_int(get_field(sentence, 3 + i, buf, sizeof(buf)));
        if (prn > 0) {
            gsa.satellite_prns[gsa.satellites_used++] = (uint8_t)prn;
        }
    }
    
    gsa.pdop = parse_float(get_field(sentence, 15, buf, sizeof(buf)));
    gsa.hdop = parse_float(get_field(sentence, 16, buf, sizeof(buf)));
    gsa.vdop = parse_float(get_field(sentence, 17, buf, sizeof(buf)));
    
    /* Determine system from sentence prefix */
    if (strncmp(sentence, "GP", 2) == 0) gsa.system_id = PX1125DP_SYS_GPS;
    else if (strncmp(sentence, "GL", 2) == 0) gsa.system_id = PX1125DP_SYS_GLONASS;
    else if (strncmp(sentence, "GA", 2) == 0) gsa.system_id = PX1125DP_SYS_GALILEO;
    else if (strncmp(sentence, "BD", 2) == 0) gsa.system_id = PX1125DP_SYS_BEIDOU;
    
    gsa.valid = true;
    
    /* Store in appropriate slot */
    if (gsa.system_id < 6) {
        handle->data.gsa[gsa.system_id] = gsa;
    }
    
    /* Callback */
    if (handle->callbacks.on_gsa) {
        handle->callbacks.on_gsa(&gsa, handle->callbacks.user_data);
    }
    
    return PX1125DP_OK;
}

static px1125dp_err_t parse_gsv(px1125dp_handle_t *handle, const char *sentence) {
    px1125dp_gsv_t *gsv = &handle->data.gsv;
    char buf[32];
    
    gsv->total_messages = (uint8_t)parse_int(get_field(sentence, 1, buf, sizeof(buf)));
    gsv->message_number = (uint8_t)parse_int(get_field(sentence, 2, buf, sizeof(buf)));
    gsv->satellites_in_view = (uint8_t)parse_int(get_field(sentence, 3, buf, sizeof(buf)));
    
    /* Determine system from sentence prefix */
    if (strncmp(sentence, "GP", 2) == 0) gsv->system_id = PX1125DP_SYS_GPS;
    else if (strncmp(sentence, "GL", 2) == 0) gsv->system_id = PX1125DP_SYS_GLONASS;
    else if (strncmp(sentence, "GA", 2) == 0) gsv->system_id = PX1125DP_SYS_GALILEO;
    else if (strncmp(sentence, "BD", 2) == 0) gsv->system_id = PX1125DP_SYS_BEIDOU;
    
    /* Parse up to 4 satellites per message */
    if (gsv->message_number == 1) {
        gsv->satellite_count = 0;
    }
    
    for (int i = 0; i < 4 && gsv->satellite_count < PX1125DP_MAX_SATELLITES; i++) {
        int base_field = 4 + (i * 4);
        
        int prn = parse_int(get_field(sentence, base_field, buf, sizeof(buf)));
        if (prn == 0) continue;
        
        px1125dp_satellite_t *sat = &gsv->satellites[gsv->satellite_count];
        sat->prn = (uint8_t)prn;
        sat->elevation = (uint8_t)parse_int(get_field(sentence, base_field + 1, buf, sizeof(buf)));
        sat->azimuth = (uint16_t)parse_int(get_field(sentence, base_field + 2, buf, sizeof(buf)));
        sat->snr = (uint8_t)parse_int(get_field(sentence, base_field + 3, buf, sizeof(buf)));
        sat->system = gsv->system_id;
        sat->tracked = (sat->snr > 0);
        
        gsv->satellite_count++;
    }
    
    gsv->valid = true;
    
    /* Callback on last message */
    if (gsv->message_number == gsv->total_messages && handle->callbacks.on_gsv) {
        handle->callbacks.on_gsv(gsv, handle->callbacks.user_data);
    }
    
    return PX1125DP_OK;
}

static px1125dp_err_t parse_rmc(px1125dp_handle_t *handle, const char *sentence) {
    px1125dp_rmc_t *rmc = &handle->data.rmc;
    char buf[32];
    
    parse_time(get_field(sentence, 1, buf, sizeof(buf)), &rmc->time);
    
    get_field(sentence, 2, buf, sizeof(buf));
    rmc->status = buf[0];
    
    char lat_val[20], lat_hem[4], lon_val[20], lon_hem[4];
    get_field(sentence, 3, lat_val, sizeof(lat_val));
    get_field(sentence, 4, lat_hem, sizeof(lat_hem));
    get_field(sentence, 5, lon_val, sizeof(lon_val));
    get_field(sentence, 6, lon_hem, sizeof(lon_hem));
    
    parse_coord(lat_val, lat_hem, &rmc->latitude);
    parse_coord(lon_val, lon_hem, &rmc->longitude);
    
    rmc->speed_knots = parse_float(get_field(sentence, 7, buf, sizeof(buf)));
    rmc->speed_kmh = rmc->speed_knots * KNOTS_TO_KMH;
    rmc->course = parse_float(get_field(sentence, 8, buf, sizeof(buf)));
    
    parse_date(get_field(sentence, 9, buf, sizeof(buf)), &rmc->date);
    
    rmc->magnetic_variation = parse_float(get_field(sentence, 10, buf, sizeof(buf)));
    get_field(sentence, 11, buf, sizeof(buf));
    rmc->mag_var_direction = buf[0];
    
    get_field(sentence, 12, buf, sizeof(buf));
    rmc->mode = (px1125dp_pos_mode_t)buf[0];
    
    rmc->valid = (rmc->status == 'A');
    
    /* Update aggregated data */
    if (rmc->valid) {
        handle->data.latitude = rmc->latitude.degrees;
        handle->data.longitude = rmc->longitude.degrees;
        handle->data.speed_kmh = rmc->speed_kmh;
        handle->data.heading = rmc->course;
        handle->data.has_fix = true;
        if (handle->hal.get_time_ms) {
            handle->data.fix_timestamp_ms = handle->hal.get_time_ms();
        }
    }
    
    /* Callback */
    if (handle->callbacks.on_rmc) {
        handle->callbacks.on_rmc(rmc, handle->callbacks.user_data);
    }
    
    return PX1125DP_OK;
}

static px1125dp_err_t parse_vtg(px1125dp_handle_t *handle, const char *sentence) {
    px1125dp_vtg_t *vtg = &handle->data.vtg;
    char buf[32];
    
    vtg->course_true = parse_float(get_field(sentence, 1, buf, sizeof(buf)));
    vtg->course_magnetic = parse_float(get_field(sentence, 3, buf, sizeof(buf)));
    vtg->speed_knots = parse_float(get_field(sentence, 5, buf, sizeof(buf)));
    vtg->speed_kmh = parse_float(get_field(sentence, 7, buf, sizeof(buf)));
    
    get_field(sentence, 9, buf, sizeof(buf));
    vtg->mode = (px1125dp_pos_mode_t)buf[0];
    
    vtg->valid = (vtg->mode != PX1125DP_MODE_NOT_VALID);
    
    /* Callback */
    if (handle->callbacks.on_vtg) {
        handle->callbacks.on_vtg(vtg, handle->callbacks.user_data);
    }
    
    return PX1125DP_OK;
}

static px1125dp_err_t parse_zda(px1125dp_handle_t *handle, const char *sentence) {
    px1125dp_zda_t *zda = &handle->data.zda;
    char buf[32];
    
    parse_time(get_field(sentence, 1, buf, sizeof(buf)), &zda->time);
    
    zda->date.day = (uint8_t)parse_int(get_field(sentence, 2, buf, sizeof(buf)));
    zda->date.month = (uint8_t)parse_int(get_field(sentence, 3, buf, sizeof(buf)));
    zda->date.year = (uint16_t)parse_int(get_field(sentence, 4, buf, sizeof(buf)));
    zda->date.valid = (zda->date.day > 0 && zda->date.month > 0 && zda->date.year > 0);
    
    zda->local_zone_hours = (int8_t)parse_int(get_field(sentence, 5, buf, sizeof(buf)));
    zda->local_zone_minutes = (uint8_t)parse_int(get_field(sentence, 6, buf, sizeof(buf)));
    
    zda->valid = (zda->time.valid && zda->date.valid);
    
    /* Callback */
    if (handle->callbacks.on_zda) {
        handle->callbacks.on_zda(zda, handle->callbacks.user_data);
    }
    
    return PX1125DP_OK;
}

/*******************************************************************************
 * PSTI Message Parsers - Per PX1125DP-02 Datasheet
 ******************************************************************************/

static px1125dp_err_t parse_psti(px1125dp_handle_t *handle, const char *sentence) {
    char buf[32];
    get_field(sentence, 1, buf, sizeof(buf));
    int psti_id = parse_int(buf);
    
    switch (psti_id) {
        case 20:  return parse_psti20(handle, sentence);
        case 60:  return parse_psti060(handle, sentence);
        case 63:  return parse_psti063(handle, sentence);
        case 65:  return parse_psti065(handle, sentence);
        case 67:  return parse_psti067(handle, sentence);
        case 68:  return parse_psti068(handle, sentence);
        case 70:  return parse_psti070(handle, sentence);
        case 71:  return parse_psti071(handle, sentence);
        default:  return PX1125DP_OK;
    }
}

/**
 * Parse PSTI,20 - DR Navigation Status
 * Example: $PSTI,20,1,1,1,32,A,0,1,821.95,20.73,-13.45,6.63*40
 */
static px1125dp_err_t parse_psti20(px1125dp_handle_t *handle, const char *sentence) {
    px1125dp_psti20_t *dr = &handle->data.dr_status;
    char buf[32];
    
    /* Field 2: DR calibration status (1=calibrated, 0=not) */
    dr->dr_calibrated = (parse_int(get_field(sentence, 2, buf, sizeof(buf))) != 0);
    /* Field 3: Gyro calibration status */
    dr->gyro_calibrated = (parse_int(get_field(sentence, 3, buf, sizeof(buf))) != 0);
    /* Field 4: Sensor input available */
    dr->sensor_available = (parse_int(get_field(sentence, 4, buf, sizeof(buf))) != 0);
    /* Field 5: Odometer pulse count (ADR) or 0 (ODR) */
    dr->odom_pulse_count = (uint16_t)parse_int(get_field(sentence, 5, buf, sizeof(buf)));
    /* Field 6: Position mode (A=GPS fix, N=invalid, E=DR) */
    get_field(sentence, 6, buf, sizeof(buf));
    dr->pos_mode = buf[0];
    /* Field 7: Backward status (1=backward, 0=forward) */
    dr->moving_backward = (parse_int(get_field(sentence, 7, buf, sizeof(buf))) != 0);
    /* Field 8: Antenna detection */
    dr->antenna_available = (parse_int(get_field(sentence, 8, buf, sizeof(buf))) != 0);
    /* Field 9: Z-axis gyro bias (0.002V units) */
    dr->gyro_bias_raw = parse_float(get_field(sentence, 9, buf, sizeof(buf)));
    /* Field 10: Odometer scaling (cm/pulse for ADR, 100 for ODR) */
    dr->odom_scale = parse_float(get_field(sentence, 10, buf, sizeof(buf)));
    /* Field 11: Z-axis rotation rate (deg/sec) */
    dr->z_rotation_rate = parse_float(get_field(sentence, 11, buf, sizeof(buf)));
    /* Field 12: Distance moved per second (m for ADR, 0 for ODR) */
    dr->distance_per_sec = parse_float(get_field(sentence, 12, buf, sizeof(buf)));
    
    dr->valid = true;
    
    /* Callback */
    if (handle->callbacks.on_dr_status) {
        handle->callbacks.on_dr_status(dr, handle->callbacks.user_data);
    }
    
    return PX1125DP_OK;
}

/**
 * Parse PSTI,060 - Attitude Data
 * Example: $PSTI,060,1,V,1.3,-3.2,76.3,,,,,,,,*7F
 */
static px1125dp_err_t parse_psti060(px1125dp_handle_t *handle, const char *sentence) {
    px1125dp_psti060_t *att = &handle->data.attitude;
    char buf[32];
    
    /* Field 2: Attitude status (1=valid) */
    att->att_valid = (parse_int(get_field(sentence, 2, buf, sizeof(buf))) != 0);
    /* Field 3: Vehicle frame ('V') */
    get_field(sentence, 3, buf, sizeof(buf));
    att->vehicle_frame = buf[0];
    /* Field 4: Roll (-180 to +180) */
    att->roll = parse_float(get_field(sentence, 4, buf, sizeof(buf)));
    /* Field 5: Pitch (-90 to +90) */
    att->pitch = parse_float(get_field(sentence, 5, buf, sizeof(buf)));
    /* Field 6: Heading (0 to 360) */
    att->heading = parse_float(get_field(sentence, 6, buf, sizeof(buf)));
    
    att->valid = true;
    handle->data.heading = att->heading;
    
    /* Callback */
    if (handle->callbacks.on_attitude) {
        handle->callbacks.on_attitude(att, handle->callbacks.user_data);
    }
    
    return PX1125DP_OK;
}

/**
 * Parse PSTI,063 - Gyroscope Data with Bias
 * Example: $PSTI,063,G,-0.84,0.05,1.93,C,-0.83,0.06,1.90*04
 */
static px1125dp_err_t parse_psti063(px1125dp_handle_t *handle, const char *sentence) {
    px1125dp_psti063_t *gyro = &handle->data.gyro;
    char buf[32];
    
    /* Field 2: Sensor type 'G' (skip) */
    /* Field 3-5: Average gyro X,Y,Z (deg/s) */
    gyro->gyro_x = parse_float(get_field(sentence, 3, buf, sizeof(buf)));
    gyro->gyro_y = parse_float(get_field(sentence, 4, buf, sizeof(buf)));
    gyro->gyro_z = parse_float(get_field(sentence, 5, buf, sizeof(buf)));
    /* Field 6: Calibration indicator (C=calibrated, N=not) */
    get_field(sentence, 6, buf, sizeof(buf));
    gyro->calibrated = (buf[0] == 'C');
    /* Field 7-9: Gyro bias X,Y,Z (deg/s) */
    gyro->bias_x = parse_float(get_field(sentence, 7, buf, sizeof(buf)));
    gyro->bias_y = parse_float(get_field(sentence, 8, buf, sizeof(buf)));
    gyro->bias_z = parse_float(get_field(sentence, 9, buf, sizeof(buf)));
    
    gyro->valid = true;
    
    return PX1125DP_OK;
}

/**
 * Parse PSTI,065 - Accelerometer Data with Bias
 * Example: $PSTI,065,A,-1.09,-1.02,10.22,C,-0.78,0.04,0.43*18
 */
static px1125dp_err_t parse_psti065(px1125dp_handle_t *handle, const char *sentence) {
    px1125dp_psti065_t *accel = &handle->data.accel;
    char buf[32];
    
    /* Field 2: Sensor type 'A' (skip) */
    /* Field 3-5: Average accel X,Y,Z (m/s²) */
    accel->accel_x = parse_float(get_field(sentence, 3, buf, sizeof(buf)));
    accel->accel_y = parse_float(get_field(sentence, 4, buf, sizeof(buf)));
    accel->accel_z = parse_float(get_field(sentence, 5, buf, sizeof(buf)));
    /* Field 6: Calibration indicator (C=calibrated, N=not) */
    get_field(sentence, 6, buf, sizeof(buf));
    accel->calibrated = (buf[0] == 'C');
    /* Field 7-9: Accel bias X,Y,Z (m/s²) */
    accel->bias_x = parse_float(get_field(sentence, 7, buf, sizeof(buf)));
    accel->bias_y = parse_float(get_field(sentence, 8, buf, sizeof(buf)));
    accel->bias_z = parse_float(get_field(sentence, 9, buf, sizeof(buf)));
    
    accel->valid = true;
    
    return PX1125DP_OK;
}

/**
 * Parse PSTI,067 - Odometer Data
 * Example: $PSTI,067,O,240,0,C,0.03,6.64*0E
 */
static px1125dp_err_t parse_psti067(px1125dp_handle_t *handle, const char *sentence) {
    px1125dp_psti067_t *odo = &handle->data.odometer;
    char buf[32];
    
    /* Field 2: Sensor type 'O' (skip) */
    /* Field 3: Pulse count */
    odo->pulse_count = (uint16_t)parse_int(get_field(sentence, 3, buf, sizeof(buf)));
    /* Field 4: Backward status (1=backward, 0=forward) */
    odo->moving_backward = (parse_int(get_field(sentence, 4, buf, sizeof(buf))) != 0);
    /* Field 5: Calibration indicator (C=calibrated, N=not) */
    get_field(sentence, 5, buf, sizeof(buf));
    odo->calibrated = (buf[0] == 'C');
    /* Field 6: Scaling factor (m/pulse) */
    odo->scale_factor = parse_float(get_field(sentence, 6, buf, sizeof(buf)));
    /* Field 7: Distance (m) */
    odo->distance = parse_float(get_field(sentence, 7, buf, sizeof(buf)));
    
    odo->valid = true;
    
    return PX1125DP_OK;
}

/**
 * Parse PSTI,068 - Barometer Data
 * Example: $PSTI,068,B,1007.31,1013.25,C,49.56,-1.05*1A
 */
static px1125dp_err_t parse_psti068(px1125dp_handle_t *handle, const char *sentence) {
    px1125dp_psti068_t *baro = &handle->data.baro;
    char buf[32];
    
    /* Field 2: Sensor type 'B' (skip) */
    /* Field 3: Pressure (hPa/mbar) */
    baro->pressure = parse_float(get_field(sentence, 3, buf, sizeof(buf)));
    /* Field 4: Reference pressure (hPa/mbar) */
    baro->ref_pressure = parse_float(get_field(sentence, 4, buf, sizeof(buf)));
    /* Field 5: Calibration indicator (C=calibrated, N=not) */
    get_field(sentence, 5, buf, sizeof(buf));
    baro->calibrated = (buf[0] == 'C');
    /* Field 6: Raw altitude (m) */
    baro->raw_altitude = parse_float(get_field(sentence, 6, buf, sizeof(buf)));
    /* Field 7: Altitude/ellipsoid height (m) */
    baro->altitude = parse_float(get_field(sentence, 7, buf, sizeof(buf)));
    
    baro->valid = true;
    
    /* Callback */
    if (handle->callbacks.on_baro) {
        handle->callbacks.on_baro(baro, handle->callbacks.user_data);
    }
    
    return PX1125DP_OK;
}

/**
 * Parse PSTI,070 - Temperature Data
 * Example: $PSTI,070,T,B,27.2*26
 */
static px1125dp_err_t parse_psti070(px1125dp_handle_t *handle, const char *sentence) {
    px1125dp_psti070_t *temp = &handle->data.temperature;
    char buf[32];
    
    /* Field 2: 'T' for temperature (skip) */
    /* Field 3: Sensor type (A=accel, B=baro, G=gyro, I=IMU, T=standalone) */
    get_field(sentence, 3, buf, sizeof(buf));
    temp->sensor_type = buf[0];
    /* Field 4: Temperature (°C) */
    temp->temperature = parse_float(get_field(sentence, 4, buf, sizeof(buf)));
    
    temp->valid = true;
    
    return PX1125DP_OK;
}

/**
 * Parse PSTI,071 - Raw MEMS Sensor Data
 * Example: $PSTI,071,1988,217364.500,G,-0.01,-0.00,0.00,A,0.76,-1.43,-10.01*12
 */
static px1125dp_err_t parse_psti071(px1125dp_handle_t *handle, const char *sentence) {
    px1125dp_psti071_t *imu = &handle->data.imu;
    char buf[32];
    
    /* Field 2: Week number */
    imu->week_number = (uint16_t)parse_int(get_field(sentence, 2, buf, sizeof(buf)));
    /* Field 3: Time of week (seconds) */
    imu->tow = atof(get_field(sentence, 3, buf, sizeof(buf)));
    /* Field 4: 'G' for gyro (skip) */
    /* Field 5-7: Gyro X,Y,Z (deg/s) */
    imu->gyro_x = parse_float(get_field(sentence, 5, buf, sizeof(buf)));
    imu->gyro_y = parse_float(get_field(sentence, 6, buf, sizeof(buf)));
    imu->gyro_z = parse_float(get_field(sentence, 7, buf, sizeof(buf)));
    /* Field 8: 'A' for accelerometer (skip) */
    /* Field 9-11: Accel X,Y,Z (m/s²) */
    imu->accel_x = parse_float(get_field(sentence, 9, buf, sizeof(buf)));
    imu->accel_y = parse_float(get_field(sentence, 10, buf, sizeof(buf)));
    imu->accel_z = parse_float(get_field(sentence, 11, buf, sizeof(buf)));
    
    imu->valid = true;
    
    /* Callback */
    if (handle->callbacks.on_imu) {
        handle->callbacks.on_imu(imu, handle->callbacks.user_data);
    }
    
    return PX1125DP_OK;
}

/*******************************************************************************
 * Data Access Functions
 ******************************************************************************/

const px1125dp_data_t* px1125dp_get_data(const px1125dp_handle_t *handle) {
    if (!handle) return NULL;
    return &handle->data;
}

bool px1125dp_has_fix(const px1125dp_handle_t *handle) {
    if (!handle) return false;
    return handle->data.has_fix;
}

px1125dp_err_t px1125dp_get_position(const px1125dp_handle_t *handle, 
                                      double *lat, double *lon, float *alt) {
    if (!handle || !lat || !lon) return PX1125DP_ERR_NULL_PTR;
    if (!handle->data.has_fix) return PX1125DP_ERR_NOT_READY;
    
    *lat = handle->data.latitude;
    *lon = handle->data.longitude;
    if (alt) *alt = handle->data.altitude;
    
    return PX1125DP_OK;
}

px1125dp_err_t px1125dp_get_velocity(const px1125dp_handle_t *handle,
                                      float *speed_kmh, float *heading) {
    if (!handle || !speed_kmh) return PX1125DP_ERR_NULL_PTR;
    if (!handle->data.rmc.valid && !handle->data.vtg.valid) return PX1125DP_ERR_NOT_READY;
    
    *speed_kmh = handle->data.speed_kmh;
    if (heading) *heading = handle->data.heading;
    
    return PX1125DP_OK;
}

px1125dp_err_t px1125dp_get_imu(const px1125dp_handle_t *handle,
                                 float gyro[3], float accel[3]) {
    if (!handle) return PX1125DP_ERR_NULL_PTR;
    
    if (handle->data.imu.valid) {
        if (gyro) {
            gyro[0] = handle->data.imu.gyro_x;
            gyro[1] = handle->data.imu.gyro_y;
            gyro[2] = handle->data.imu.gyro_z;
        }
        if (accel) {
            accel[0] = handle->data.imu.accel_x;
            accel[1] = handle->data.imu.accel_y;
            accel[2] = handle->data.imu.accel_z;
        }
        return PX1125DP_OK;
    }
    
    if (handle->data.gyro.valid && handle->data.accel.valid) {
        if (gyro) {
            gyro[0] = handle->data.gyro.gyro_x;
            gyro[1] = handle->data.gyro.gyro_y;
            gyro[2] = handle->data.gyro.gyro_z;
        }
        if (accel) {
            accel[0] = handle->data.accel.accel_x;
            accel[1] = handle->data.accel.accel_y;
            accel[2] = handle->data.accel.accel_z;
        }
        return PX1125DP_OK;
    }
    
    return PX1125DP_ERR_NOT_READY;
}

px1125dp_err_t px1125dp_get_attitude(const px1125dp_handle_t *handle,
                                      float *roll, float *pitch, float *heading) {
    if (!handle) return PX1125DP_ERR_NULL_PTR;
    if (!handle->data.attitude.valid) return PX1125DP_ERR_NOT_READY;
    
    if (roll) *roll = handle->data.attitude.roll;
    if (pitch) *pitch = handle->data.attitude.pitch;
    if (heading) *heading = handle->data.attitude.heading;
    
    return PX1125DP_OK;
}

px1125dp_err_t px1125dp_get_baro(const px1125dp_handle_t *handle,
                                  float *pressure, float *temperature, float *altitude) {
    if (!handle || !pressure) return PX1125DP_ERR_NULL_PTR;
    if (!handle->data.baro.valid) return PX1125DP_ERR_NOT_READY;
    
    *pressure = handle->data.baro.pressure;
    /* Temperature is in PSTI,070, return from temperature structure if valid */
    if (temperature) {
        if (handle->data.temperature.valid) {
            *temperature = handle->data.temperature.temperature;
        } else {
            *temperature = 0.0f;
        }
    }
    if (altitude) *altitude = handle->data.baro.altitude;
    
    return PX1125DP_OK;
}

/*******************************************************************************
 * Callback Registration
 ******************************************************************************/

void px1125dp_set_callbacks(px1125dp_handle_t *handle, const px1125dp_callbacks_t *callbacks) {
    if (!handle || !callbacks) return;
    memcpy(&handle->callbacks, callbacks, sizeof(px1125dp_callbacks_t));
}

void px1125dp_on_gga(px1125dp_handle_t *handle, px1125dp_gga_cb_t cb, void *user_data) {
    if (!handle) return;
    handle->callbacks.on_gga = cb;
    handle->callbacks.user_data = user_data;
}

void px1125dp_on_rmc(px1125dp_handle_t *handle, px1125dp_rmc_cb_t cb, void *user_data) {
    if (!handle) return;
    handle->callbacks.on_rmc = cb;
    handle->callbacks.user_data = user_data;
}

void px1125dp_on_attitude(px1125dp_handle_t *handle, px1125dp_attitude_cb_t cb, void *user_data) {
    if (!handle) return;
    handle->callbacks.on_attitude = cb;
    handle->callbacks.user_data = user_data;
}

void px1125dp_on_imu(px1125dp_handle_t *handle, px1125dp_imu_cb_t cb, void *user_data) {
    if (!handle) return;
    handle->callbacks.on_imu = cb;
    handle->callbacks.user_data = user_data;
}

void px1125dp_on_baro(px1125dp_handle_t *handle, px1125dp_baro_cb_t cb, void *user_data) {
    if (!handle) return;
    handle->callbacks.on_baro = cb;
    handle->callbacks.user_data = user_data;
}

void px1125dp_on_dr_status(px1125dp_handle_t *handle, px1125dp_dr_status_cb_t cb, void *user_data) {
    if (!handle) return;
    handle->callbacks.on_dr_status = cb;
    handle->callbacks.user_data = user_data;
}

/*******************************************************************************
 * Binary Protocol Commands
 ******************************************************************************/

static px1125dp_err_t send_binary_msg(px1125dp_handle_t *handle, uint8_t msg_id, 
                                       const uint8_t *payload, uint16_t len) {
    if (!handle || !handle->hal_initialized) return PX1125DP_ERR_NOT_READY;
    
    uint8_t header[4];
    header[0] = BIN_SYNC1;
    header[1] = BIN_SYNC2;
    header[2] = (uint8_t)((len + 1) >> 8);
    header[3] = (uint8_t)(len + 1);
    
    /* Calculate checksum (XOR of msg_id and payload) */
    uint8_t checksum = msg_id;
    for (uint16_t i = 0; i < len; i++) {
        checksum ^= payload[i];
    }
    
    uint8_t footer[3];
    footer[0] = checksum;
    footer[1] = BIN_END1;
    footer[2] = BIN_END2;
    
    /* Send message */
    if (handle->hal.uart_write(header, 4) != 4) return PX1125DP_ERR_HAL;
    if (handle->hal.uart_write(&msg_id, 1) != 1) return PX1125DP_ERR_HAL;
    if (len > 0 && payload) {
        if (handle->hal.uart_write(payload, len) != (int)len) return PX1125DP_ERR_HAL;
    }
    if (handle->hal.uart_write(footer, 3) != 3) return PX1125DP_ERR_HAL;
    
    return PX1125DP_OK;
}

px1125dp_err_t px1125dp_reset(px1125dp_handle_t *handle, uint8_t reset_type) {
    uint8_t payload[14] = {0};
    payload[0] = reset_type;  /* Start mode: 0=hot, 1=warm, 2=cold */
    return send_binary_msg(handle, MSG_SYSTEM_RESTART, payload, sizeof(payload));
}

px1125dp_err_t px1125dp_set_nmea_rate(px1125dp_handle_t *handle,
                                       uint8_t gga_rate, uint8_t rmc_rate,
                                       uint8_t vtg_rate, uint8_t gsa_rate,
                                       uint8_t gsv_rate, uint8_t zda_rate) {
    uint8_t payload[8];
    payload[0] = gga_rate;
    payload[1] = gsa_rate;
    payload[2] = gsv_rate;
    payload[3] = 0;          /* GLL disabled */
    payload[4] = rmc_rate;
    payload[5] = vtg_rate;
    payload[6] = zda_rate;
    payload[7] = 0;          /* Attributes */
    return send_binary_msg(handle, MSG_CFG_NMEA_OUTPUT, payload, sizeof(payload));
}

px1125dp_err_t px1125dp_set_update_rate(px1125dp_handle_t *handle, uint8_t rate_hz) {
    uint8_t payload[2];
    payload[0] = rate_hz;
    payload[1] = 0;  /* Attributes */
    return send_binary_msg(handle, MSG_CFG_NAV_RATE, payload, sizeof(payload));
}

px1125dp_err_t px1125dp_set_baud_rate(px1125dp_handle_t *handle, uint32_t baud_rate) {
    uint8_t baud_idx;
    switch (baud_rate) {
        case 4800:   baud_idx = 0; break;
        case 9600:   baud_idx = 1; break;
        case 19200:  baud_idx = 2; break;
        case 38400:  baud_idx = 3; break;
        case 57600:  baud_idx = 4; break;
        case 115200: baud_idx = 5; break;
        case 230400: baud_idx = 6; break;
        default:     return PX1125DP_ERR_INVALID_PARAM;
    }
    
    uint8_t payload[3];
    payload[0] = 0;          /* COM port 0 */
    payload[1] = baud_idx;
    payload[2] = 0;          /* Attributes */
    return send_binary_msg(handle, MSG_SET_SERIAL_PORT, payload, sizeof(payload));
}

px1125dp_err_t px1125dp_set_psti_output(px1125dp_handle_t *handle, uint8_t psti_id, bool enable) {
    uint8_t payload[3];
    payload[0] = psti_id;
    payload[1] = enable ? 1 : 0;
    payload[2] = 0;  /* Attributes */
    return send_binary_msg(handle, MSG_CFG_PSTI_OUTPUT, payload, sizeof(payload));
}

px1125dp_err_t px1125dp_set_dr_mode(px1125dp_handle_t *handle, uint8_t mode) {
    uint8_t payload[2];
    payload[0] = mode;  /* 0=disable, 1=ADR, 2=ODR */
    payload[1] = 0;     /* Attributes */
    return send_binary_msg(handle, MSG_CFG_DR_MODE, payload, sizeof(payload));
}

px1125dp_err_t px1125dp_save_config(px1125dp_handle_t *handle) {
    uint8_t payload[1] = {0};  /* Attributes */
    return send_binary_msg(handle, MSG_SAVE_CONFIG, payload, sizeof(payload));
}

px1125dp_err_t px1125dp_get_version(px1125dp_handle_t *handle, char *version, size_t max_len) {
    if (!handle || !version || max_len < 8) return PX1125DP_ERR_INVALID_PARAM;
    
    /* Send query */
    px1125dp_err_t err = send_binary_msg(handle, MSG_QUERY_SW_VERSION, NULL, 0);
    if (err != PX1125DP_OK) return err;
    
    /* Note: Response parsing would require binary protocol response handler */
    /* For now, return placeholder */
    snprintf(version, max_len, "Unknown");
    return PX1125DP_OK;
}

/*******************************************************************************
 * Utility Functions
 ******************************************************************************/

uint8_t px1125dp_nmea_checksum(const char *sentence) {
    uint8_t checksum = 0;
    const char *p = sentence;
    
    /* Skip $ if present */
    if (*p == '$') p++;
    
    /* XOR all characters until * or end */
    while (*p && *p != '*') {
        checksum ^= (uint8_t)*p++;
    }
    
    return checksum;
}

bool px1125dp_verify_checksum(const char *sentence) {
    if (!sentence) return false;
    
    /* Find checksum marker */
    const char *star = strchr(sentence, '*');
    if (!star || strlen(star) < 3) return false;
    
    /* Parse expected checksum */
    char hex[3] = {star[1], star[2], '\0'};
    uint8_t expected = (uint8_t)strtol(hex, NULL, 16);
    
    /* Calculate actual checksum */
    uint8_t actual = px1125dp_nmea_checksum(sentence);
    
    return (actual == expected);
}

double px1125dp_nmea_to_degrees(double nmea_coord, char hemisphere) {
    /* NMEA format: ddmm.mmmm (lat) or dddmm.mmmm (lon) */
    int degrees = (int)(nmea_coord / 100);
    double minutes = nmea_coord - (degrees * 100);
    double decimal = degrees + (minutes / 60.0);
    
    if (hemisphere == 'S' || hemisphere == 'W') {
        decimal = -decimal;
    }
    
    return decimal;
}

float px1125dp_knots_to_kmh(float knots) {
    return knots * KNOTS_TO_KMH;
}

float px1125dp_knots_to_ms(float knots) {
    return knots * KNOTS_TO_MS;
}

double px1125dp_distance(double lat1, double lon1, double lat2, double lon2) {
    double dlat = (lat2 - lat1) * DEG_TO_RAD;
    double dlon = (lon2 - lon1) * DEG_TO_RAD;
    
    double a = sin(dlat / 2) * sin(dlat / 2) +
               cos(lat1 * DEG_TO_RAD) * cos(lat2 * DEG_TO_RAD) *
               sin(dlon / 2) * sin(dlon / 2);
    double c = 2 * atan2(sqrt(a), sqrt(1 - a));
    
    return EARTH_RADIUS_M * c;
}

double px1125dp_bearing(double lat1, double lon1, double lat2, double lon2) {
    double dlon = (lon2 - lon1) * DEG_TO_RAD;
    double lat1_rad = lat1 * DEG_TO_RAD;
    double lat2_rad = lat2 * DEG_TO_RAD;
    
    double y = sin(dlon) * cos(lat2_rad);
    double x = cos(lat1_rad) * sin(lat2_rad) -
               sin(lat1_rad) * cos(lat2_rad) * cos(dlon);
    
    double bearing = atan2(y, x) * RAD_TO_DEG;
    return fmod(bearing + 360.0, 360.0);
}
