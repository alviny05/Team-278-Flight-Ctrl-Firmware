/*
 * glider_app.c
 *
 * MPU-6050 IMU, UBX-NAV-PVT GPS parser, IST8310 magnetometer,
 * bench mission state machine, and terminal CLI for NUCLEO-G491RE.
 *
 * Hardware:
 *   USART1 (230400 baud, 8N1): u-blox NEO-M9N GPS receiver (PA10 = RX, PA9 = TX)
 *   USART2 (115200 baud, 8N1): ST-LINK Virtual COM Port terminal
 *   I2C1   (PB8 SCL / PB9 SDA): MPU-6050 IMU (0x68) + IST8310 magnetometer (0x0E)
 */

#include "glider_app.h"
#include "main.h"

#include <math.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* CubeMX-generated peripheral handles. */
extern I2C_HandleTypeDef  hi2c1;
extern UART_HandleTypeDef huart1; /* GPS */
extern UART_HandleTypeDef huart2; /* ST-LINK terminal */

/* Hardware and timing. */
#define MPU_ADDRESS                 (0x68U << 1)
#define IST8310_ADDR                (0x0EU << 1)
#define IST8310_REG_WHOAMI          0x00U
#define IST8310_WHOAMI_VAL          0x10U
#define IST8310_REG_DATA            0x03U
#define IST8310_REG_CNTL1           0x0AU
#define IST8310_MODE_SINGLE         0x01U

#define GPS_EXPECTED_BAUD           230400U
#define IMU_PERIOD_MS               20U
#define MAG_POLL_INTERVAL_MS        500U
#define TELEMETRY_PERIOD_MS         1000U
#define GPS_TIMEOUT_MS              5000U
#define UBX_PACKET_TIMEOUT_MS       200U
#define I2C_TIMEOUT_MS              10U

/* UBX protocol constants. */
#define UBX_SYNC1                   0xB5U
#define UBX_SYNC2                   0x62U
#define UBX_CLASS_NAV               0x01U
#define UBX_ID_NAV_PVT              0x07U
#define UBX_NAV_PVT_PAYLOAD_LEN     92U
#define UBX_MAX_PAYLOAD_SIZE        256U

/* UBX-NAV-PVT flag bitmasks. */
#define UBX_VALID_DATE_MASK         0x01U
#define UBX_VALID_TIME_MASK         0x02U
#define UBX_FLAGS_GNSS_FIX_OK_MASK  0x01U

/* Bench mission parameters. */
#define TARGET_DEPTH_CM             500
#define SURFACE_DEPTH_CM            30
#define GLIDE_DURATION_MS           15000U

#define RX_BUFFER_SIZE              1024U
#define RAD_TO_DEG                  57.2957795f

/* Set to 1 to print full UBX-NAV-PVT details on every received packet. */
#define GPS_PRINT_NAV_PVT           0

typedef enum {
    MISSION_SURFACE,
    MISSION_DIVE,
    MISSION_GLIDE,
    MISSION_ASCEND,
    MISSION_ABORT
} MissionState;

typedef enum {
    UBX_STATE_SYNC1 = 0,
    UBX_STATE_SYNC2,
    UBX_STATE_CLASS,
    UBX_STATE_ID,
    UBX_STATE_LEN1,
    UBX_STATE_LEN2,
    UBX_STATE_PAYLOAD,
    UBX_STATE_CK_A,
    UBX_STATE_CK_B
} UbxParserState_t;

typedef struct {
    UbxParserState_t state;
    uint8_t          msg_class;
    uint8_t          msg_id;
    uint16_t         payload_len;
    uint16_t         payload_idx;
    uint8_t          ck_a;
    uint8_t          ck_b;
    uint8_t          rx_ck_a;
    uint32_t         last_byte_ms;
    uint8_t          payload[UBX_MAX_PAYLOAD_SIZE];
} UbxParser_t;

typedef struct {
    volatile uint16_t head;
    volatile uint16_t tail;
    volatile uint32_t dropped;
    uint8_t           data[RX_BUFFER_SIZE];
} RxBuffer;

typedef struct {
    bool     initialized;
    bool     healthy;
    bool     attitude_initialized;
    float    roll_deg;
    float    pitch_deg;
    float    gyro_bias_x;
    float    gyro_bias_y;
    float    gyro_bias_z;
    uint32_t last_sample_ms;
} ImuState;

typedef struct {
    bool    initialized;
    bool    healthy;
    int16_t mx;
    int16_t my;
    int16_t mz;
    float   heading_deg;
} MagState;

static RxBuffer gps_rx;
static RxBuffer terminal_rx;

static uint8_t gps_rx_byte;
static uint8_t terminal_rx_byte;

static volatile bool gps_restart_required;
static volatile bool terminal_restart_required;

/* UART diagnostics. */
static volatile uint32_t gps_rearm_failures;
static volatile uint32_t terminal_bytes_received;

static UbxParser_t       ubx_parser;
static Glider_NavPvt_t   latest_nav;
static Glider_GpsStats_t gps_stats;

static ImuState imu;
static MagState mag;

static MissionState mission = MISSION_SURFACE;
static uint32_t     mission_enter_ms;
static int32_t      simulated_depth_cm;

static uint32_t last_imu_ms;
static uint32_t last_mag_ms;
static uint32_t last_telemetry_ms;

static char   terminal_line[64];
static size_t terminal_line_length;
static bool   terminal_line_overflow;


/* ============================================================
 * Terminal output & fixed-point formatting
 * No floating-point printf formatting required.
 * ============================================================ */

static void Terminal_Print(const char *format, ...)
{
    char buffer[320];

    va_list args;
    va_start(args, format);
    int count = vsnprintf(buffer, sizeof(buffer), format, args);
    va_end(args);

    if (count <= 0) {
        return;
    }

    size_t length = (size_t)count;
    if (length >= sizeof(buffer)) {
        length = sizeof(buffer) - 1U;
    }

    (void)HAL_UART_Transmit(
        &huart2,
        (uint8_t *)buffer,
        (uint16_t)length,
        100U
    );
}

static void Format_SignedScaled(
    char *output,
    size_t capacity,
    int32_t value,
    uint32_t scale,
    unsigned decimals)
{
    bool negative = (value < 0);
    uint32_t magnitude = negative ? (uint32_t)(-(int64_t)value) : (uint32_t)value;

    (void)snprintf(
        output,
        capacity,
        "%s%lu.%0*lu",
        negative ? "-" : "",
        (unsigned long)(magnitude / scale),
        (int)decimals,
        (unsigned long)(magnitude % scale)
    );
}

static void Format_UnsignedScaled(
    char *output,
    size_t capacity,
    uint32_t value,
    uint32_t scale,
    unsigned decimals)
{
    (void)snprintf(
        output,
        capacity,
        "%lu.%0*lu",
        (unsigned long)(value / scale),
        (int)decimals,
        (unsigned long)(value % scale)
    );
}

static const char *FixType_ToString(uint8_t fix_type)
{
    switch (fix_type) {
        case 0U: return "NO_FIX";
        case 1U: return "DEAD_RECKONING";
        case 2U: return "2D_FIX";
        case 3U: return "3D_FIX";
        case 4U: return "GNSS+DR";
        case 5U: return "TIME_ONLY";
        default: return "UNKNOWN";
    }
}


/* ============================================================
 * Byte-order read helpers
 * ============================================================ */

static int16_t Read_I16_BE(const uint8_t *p)
{
    return (int16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

static uint16_t Read_U16_LE(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t Read_U32_LE(const uint8_t *p)
{
    return ((uint32_t)p[0]) |
           ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static int32_t Read_I32_LE(const uint8_t *p)
{
    return (int32_t)Read_U32_LE(p);
}


/* ============================================================
 * UART receive buffers
 * ISR produces bytes; main loop consumes them.
 * ============================================================ */

static void Rx_Push(RxBuffer *buffer, uint8_t byte)
{
    uint16_t next = (uint16_t)((buffer->head + 1U) % RX_BUFFER_SIZE);

    if (next == buffer->tail) {
        buffer->dropped++;
        return;
    }

    buffer->data[buffer->head] = byte;
    buffer->head = next;
}

static bool Rx_Pop(RxBuffer *buffer, uint8_t *byte)
{
    if (buffer->tail == buffer->head) {
        return false;
    }

    *byte = buffer->data[buffer->tail];
    buffer->tail = (uint16_t)((buffer->tail + 1U) % RX_BUFFER_SIZE);
    return true;
}

static void UBX_ResetParser(void);

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart1) {
        Rx_Push(&gps_rx, gps_rx_byte);

        if (HAL_UART_Receive_IT(&huart1, &gps_rx_byte, 1U) != HAL_OK) {
            gps_rearm_failures++;
            gps_restart_required = true;
        }
    } else if (huart == &huart2) {
        terminal_bytes_received++;
        Rx_Push(&terminal_rx, terminal_rx_byte);

        if (HAL_UART_Receive_IT(&huart2, &terminal_rx_byte, 1U) != HAL_OK) {
            terminal_restart_required = true;
        }
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart1) {
        gps_stats.uart_hal_errors++;
        gps_stats.last_hal_error = HAL_UART_GetError(huart);
        gps_restart_required = true;
    } else if (huart == &huart2) {
        terminal_restart_required = true;
    }
}

static void UART_Recover(void)
{
    if (gps_restart_required) {
        gps_restart_required = false;

        __HAL_UART_CLEAR_OREFLAG(&huart1);
        __HAL_UART_CLEAR_FEFLAG(&huart1);
        __HAL_UART_CLEAR_NEFLAG(&huart1);
        (void)HAL_UART_AbortReceive(&huart1);

        gps_rx.tail = gps_rx.head;
        UBX_ResetParser();

        if (HAL_UART_Receive_IT(&huart1, &gps_rx_byte, 1U) != HAL_OK) {
            gps_rearm_failures++;
            gps_restart_required = true;
        }
    }

    if (terminal_restart_required) {
        terminal_restart_required = false;

        (void)HAL_UART_AbortReceive(&huart2);

        terminal_rx.tail = terminal_rx.head;
        terminal_line_length = 0U;
        terminal_line_overflow = false;

        if (HAL_UART_Receive_IT(&huart2, &terminal_rx_byte, 1U) != HAL_OK) {
            terminal_restart_required = true;
        }
    }
}


/* ============================================================
 * MPU-6050 IMU (I2C1 @ 0x68)
 * ============================================================ */

static bool MPU_Write(uint8_t reg, uint8_t value)
{
    HAL_StatusTypeDef status = HAL_I2C_Mem_Write(
        &hi2c1,
        MPU_ADDRESS,
        reg,
        I2C_MEMADD_SIZE_8BIT,
        &value,
        1U,
        30U
    );

    if (status != HAL_OK) {
        Terminal_Print(
            "MPU write failed: reg=0x%02X status=%d error=0x%08lX\r\n",
            (unsigned)reg,
            (int)status,
            (unsigned long)HAL_I2C_GetError(&hi2c1)
        );
    }

    return status == HAL_OK;
}

static bool MPU_Read(uint8_t reg, uint8_t *data, uint16_t length)
{
    return HAL_I2C_Mem_Read(
        &hi2c1,
        MPU_ADDRESS,
        reg,
        I2C_MEMADD_SIZE_8BIT,
        data,
        length,
        30U
    ) == HAL_OK;
}

static bool MPU_ReadSample(
    float *ax, float *ay, float *az,
    float *gx, float *gy, float *gz)
{
    uint8_t data[14];

    if (!MPU_Read(0x3BU, data, sizeof(data))) {
        return false;
    }

    /* Accelerometer: +/-2 g; Gyroscope: +/-250 deg/s. */
    *ax = Read_I16_BE(&data[0])  / 16384.0f;
    *ay = Read_I16_BE(&data[2])  / 16384.0f;
    *az = Read_I16_BE(&data[4])  / 16384.0f;

    *gx = Read_I16_BE(&data[8])  / 131.0f;
    *gy = Read_I16_BE(&data[10]) / 131.0f;
    *gz = Read_I16_BE(&data[12]) / 131.0f;

    return true;
}

static bool MPU_Init(void)
{
    uint8_t identity = 0U;

    HAL_StatusTypeDef status = HAL_I2C_Mem_Read(
        &hi2c1,
        MPU_ADDRESS,
        0x75U,
        I2C_MEMADD_SIZE_8BIT,
        &identity,
        1U,
        100U
    );

    Terminal_Print(
        "MPU WHO_AM_I: status=%d error=0x%08lX value=0x%02X\r\n",
        (int)status,
        (unsigned long)HAL_I2C_GetError(&hi2c1),
        (unsigned)identity
    );

    if (status != HAL_OK || identity != 0x68U) {
        return false;
    }

    if (!MPU_Write(0x6BU, 0x80U)) return false; /* Reset */
    HAL_Delay(100U);

    if (!MPU_Write(0x6BU, 0x01U)) return false; /* Wake, gyro PLL */
    HAL_Delay(100U);

    if (!MPU_Write(0x6CU, 0x00U)) return false; /* Enable axes */
    if (!MPU_Write(0x1AU, 0x03U)) return false; /* DLPF */
    if (!MPU_Write(0x19U, 0x04U)) return false; /* 200 Hz */
    if (!MPU_Write(0x1BU, 0x00U)) return false; /* Gyro +/-250 dps */
    if (!MPU_Write(0x1CU, 0x00U)) return false; /* Accel +/-2 g */
    if (!MPU_Write(0x38U, 0x00U)) return false; /* Interrupts off */

    Terminal_Print("Keep MPU stationary: gyro calibration...\r\n");

    float sum_x = 0.0f;
    float sum_y = 0.0f;
    float sum_z = 0.0f;

    for (unsigned i = 0U; i < 300U; i++) {
        float ax, ay, az, gx, gy, gz;

        if (!MPU_ReadSample(&ax, &ay, &az, &gx, &gy, &gz)) {
            Terminal_Print("MPU calibration read failed.\r\n");
            return false;
        }

        sum_x += gx;
        sum_y += gy;
        sum_z += gz;

        HAL_Delay(5U);
    }

    imu.gyro_bias_x = sum_x / 300.0f;
    imu.gyro_bias_y = sum_y / 300.0f;
    imu.gyro_bias_z = sum_z / 300.0f;

    return true;
}

static void MPU_Update(uint32_t now)
{
    float ax, ay, az, gx, gy, gz;

    if (!MPU_ReadSample(&ax, &ay, &az, &gx, &gy, &gz)) {
        imu.healthy = false;
        return;
    }

    imu.healthy = true;

    gx -= imu.gyro_bias_x;
    gy -= imu.gyro_bias_y;
    gz -= imu.gyro_bias_z;

    float accel_roll  = atan2f(ay, az) * RAD_TO_DEG;
    float accel_pitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;

    float dt = (float)(now - imu.last_sample_ms) / 1000.0f;
    imu.last_sample_ms = now;

    if (!imu.attitude_initialized || dt > 0.2f) {
        imu.roll_deg = accel_roll;
        imu.pitch_deg = accel_pitch;
        imu.attitude_initialized = true;
        return;
    }

    float alpha = 0.5f / (0.5f + dt);

    imu.roll_deg  = alpha * (imu.roll_deg  + gx * dt) + (1.0f - alpha) * accel_roll;
    imu.pitch_deg = alpha * (imu.pitch_deg + gy * dt) + (1.0f - alpha) * accel_pitch;

    (void)gz;
}


/* ============================================================
 * IST8310 Magnetometer (I2C1 @ 0x0E)
 * ============================================================ */

static void IST8310_Trigger(void)
{
    uint8_t cmd = IST8310_MODE_SINGLE;
    (void)HAL_I2C_Mem_Write(
        &hi2c1,
        IST8310_ADDR,
        IST8310_REG_CNTL1,
        I2C_MEMADD_SIZE_8BIT,
        &cmd,
        1U,
        I2C_TIMEOUT_MS
    );
}

static bool Mag_Init(void)
{
    uint8_t whoami = 0U;

    HAL_StatusTypeDef status = HAL_I2C_Mem_Read(
        &hi2c1,
        IST8310_ADDR,
        IST8310_REG_WHOAMI,
        I2C_MEMADD_SIZE_8BIT,
        &whoami,
        1U,
        I2C_TIMEOUT_MS
    );

    if (status == HAL_OK && whoami == IST8310_WHOAMI_VAL) {
        IST8310_Trigger();
        Terminal_Print("MAG: IST8310 ready (0x0E)\r\n");
        return true;
    }

    Terminal_Print("MAG: IST8310 not responding at 0x0E\r\n");
    return false;
}

static void Mag_Update(void)
{
    if (!mag.initialized) {
        return;
    }

    uint8_t raw[6] = {0};
    HAL_StatusTypeDef status = HAL_I2C_Mem_Read(
        &hi2c1,
        IST8310_ADDR,
        IST8310_REG_DATA,
        I2C_MEMADD_SIZE_8BIT,
        raw,
        sizeof(raw),
        I2C_TIMEOUT_MS
    );

    /* Trigger next single measurement. */
    IST8310_Trigger();

    if (status != HAL_OK) {
        mag.healthy = false;
        return;
    }

    mag.healthy = true;
    mag.mx = (int16_t)Read_U16_LE(&raw[0]);
    mag.my = (int16_t)Read_U16_LE(&raw[2]);
    mag.mz = (int16_t)Read_U16_LE(&raw[4]);

    float heading = atan2f((float)mag.my, (float)mag.mx) * RAD_TO_DEG;
    if (heading < 0.0f) {
        heading += 360.0f;
    }

    mag.heading_deg = heading;
}


/* ============================================================
 * UBX-NAV-PVT GPS Parser (USART1 @ 230400)
 * ============================================================ */

static void GPS_PrintNavPvt(const Glider_NavPvt_t *nav)
{
    char lat_str[20], lon_str[20], alt_str[16];
    char hacc_str[16], vacc_str[16];
    char veln_str[16], vele_str[16], veld_str[16], gspd_str[16], sacc_str[16];
    char head_str[16], hacc_deg_str[16], pdop_str[12];

    Format_SignedScaled(lat_str, sizeof(lat_str), nav->lat, 10000000U, 7U);
    Format_SignedScaled(lon_str, sizeof(lon_str), nav->lon, 10000000U, 7U);
    Format_SignedScaled(alt_str, sizeof(alt_str), nav->hMSL, 1000U, 3U);

    Format_UnsignedScaled(hacc_str, sizeof(hacc_str), nav->hAcc, 1000U, 3U);
    Format_UnsignedScaled(vacc_str, sizeof(vacc_str), nav->vAcc, 1000U, 3U);

    Format_SignedScaled(veln_str, sizeof(veln_str), nav->velN, 1000U, 3U);
    Format_SignedScaled(vele_str, sizeof(vele_str), nav->velE, 1000U, 3U);
    Format_SignedScaled(veld_str, sizeof(veld_str), nav->velD, 1000U, 3U);
    Format_SignedScaled(gspd_str, sizeof(gspd_str), nav->gSpeed, 1000U, 3U);
    Format_UnsignedScaled(sacc_str, sizeof(sacc_str), nav->sAcc, 1000U, 3U);

    Format_SignedScaled(head_str, sizeof(head_str), nav->headMot, 100000U, 5U);
    Format_UnsignedScaled(hacc_deg_str, sizeof(hacc_deg_str), nav->headAcc, 100000U, 5U);
    Format_UnsignedScaled(pdop_str, sizeof(pdop_str), (uint32_t)nav->pDOP, 100U, 2U);

    bool utc_ok = ((nav->valid_flags & (UBX_VALID_DATE_MASK | UBX_VALID_TIME_MASK)) ==
                   (UBX_VALID_DATE_MASK | UBX_VALID_TIME_MASK));

    Terminal_Print(
        "\r\n[NAV-PVT] %04u-%02u-%02u %02u:%02u:%02u UTC (%s) | %s | Fix=%s (%u) gnssFixOK=%u SV=%u pDOP=%s\r\n",
        (unsigned)nav->year, (unsigned)nav->month, (unsigned)nav->day,
        (unsigned)nav->hour, (unsigned)nav->min, (unsigned)nav->sec,
        utc_ok ? "TIME_OK" : "TIME_UNCONFIRMED",
        nav->position_valid ? "VALID FIX" : "NO VALID FIX",
        FixType_ToString(nav->fixType), (unsigned)nav->fixType,
        nav->gnss_fix_ok ? 1U : 0U, (unsigned)nav->numSV, pdop_str
    );

    Terminal_Print(
        "  Pos: lat=%s deg, lon=%s deg, altMSL=%s m | Acc: hAcc=%s m, vAcc=%s m\r\n",
        lat_str, lon_str, alt_str, hacc_str, vacc_str
    );

    Terminal_Print(
        "  Vel: N=%s E=%s D=%s m/s | gSpeed=%s m/s (sAcc=%s) | headMot=%s deg (headAcc=%s)\r\n",
        veln_str, vele_str, veld_str, gspd_str, sacc_str, head_str, hacc_deg_str
    );
}

static void UBX_DecodeNavPvt(const uint8_t *p)
{
    Glider_NavPvt_t nav;
    memset(&nav, 0, sizeof(nav));

    nav.has_data    = true;
    nav.rx_tick_ms  = HAL_GetTick();

    nav.iTOW        = Read_U32_LE(&p[0]);
    nav.year        = Read_U16_LE(&p[4]);
    nav.month       = p[6];
    nav.day         = p[7];
    nav.hour        = p[8];
    nav.min         = p[9];
    nav.sec         = p[10];
    nav.valid_flags = p[11];
    nav.tAcc        = Read_U32_LE(&p[12]);
    nav.nano        = Read_I32_LE(&p[16]);

    nav.fixType     = p[20];
    nav.flags       = p[21];
    nav.flags2      = p[22];
    nav.gnss_fix_ok = ((nav.flags & UBX_FLAGS_GNSS_FIX_OK_MASK) != 0U);
    nav.numSV       = p[23];

    bool positional_fix = (nav.fixType == 2U) || (nav.fixType == 3U) || (nav.fixType == 4U);
    nav.position_valid  = nav.gnss_fix_ok && positional_fix;

    nav.lon         = Read_I32_LE(&p[24]);
    nav.lat         = Read_I32_LE(&p[28]);
    nav.height      = Read_I32_LE(&p[32]);
    nav.hMSL        = Read_I32_LE(&p[36]);
    nav.hAcc        = Read_U32_LE(&p[40]);
    nav.vAcc        = Read_U32_LE(&p[44]);

    nav.velN        = Read_I32_LE(&p[48]);
    nav.velE        = Read_I32_LE(&p[52]);
    nav.velD        = Read_I32_LE(&p[56]);
    nav.gSpeed      = Read_I32_LE(&p[60]);
    nav.headMot     = Read_I32_LE(&p[64]);
    nav.sAcc        = Read_U32_LE(&p[68]);
    nav.headAcc     = Read_U32_LE(&p[72]);
    nav.pDOP        = Read_U16_LE(&p[76]);

    latest_nav = nav;
    gps_stats.ubx_nav_pvt_packets++;

#if GPS_PRINT_NAV_PVT
    GPS_PrintNavPvt(&latest_nav);
#endif
}

static void UBX_ResetParser(void)
{
    ubx_parser.state       = UBX_STATE_SYNC1;
    ubx_parser.msg_class   = 0U;
    ubx_parser.msg_id      = 0U;
    ubx_parser.payload_len = 0U;
    ubx_parser.payload_idx = 0U;
    ubx_parser.ck_a        = 0U;
    ubx_parser.ck_b        = 0U;
    ubx_parser.rx_ck_a     = 0U;
}

static void UBX_ChecksumUpdate(uint8_t byte)
{
    ubx_parser.ck_a = (uint8_t)(ubx_parser.ck_a + byte);
    ubx_parser.ck_b = (uint8_t)(ubx_parser.ck_b + ubx_parser.ck_a);
}

static void UBX_HandleValidPacket(void)
{
    gps_stats.ubx_valid_packets++;

    if ((ubx_parser.msg_class == UBX_CLASS_NAV) &&
        (ubx_parser.msg_id == UBX_ID_NAV_PVT)) {
        if (ubx_parser.payload_len == UBX_NAV_PVT_PAYLOAD_LEN) {
            UBX_DecodeNavPvt(ubx_parser.payload);
        } else {
            gps_stats.ubx_rejected_packets++;
        }
    }
}

static void UBX_ConsumeByte(uint8_t byte, uint32_t now_ms)
{
    gps_stats.uart_bytes++;
    ubx_parser.last_byte_ms = now_ms;

    switch (ubx_parser.state) {
        case UBX_STATE_SYNC1:
            if (byte == UBX_SYNC1) {
                ubx_parser.state = UBX_STATE_SYNC2;
            }
            break;

        case UBX_STATE_SYNC2:
            if (byte == UBX_SYNC2) {
                ubx_parser.ck_a = 0U;
                ubx_parser.ck_b = 0U;
                ubx_parser.state = UBX_STATE_CLASS;
            } else if (byte == UBX_SYNC1) {
                ubx_parser.state = UBX_STATE_SYNC2;
            } else {
                ubx_parser.state = UBX_STATE_SYNC1;
            }
            break;

        case UBX_STATE_CLASS:
            ubx_parser.msg_class = byte;
            UBX_ChecksumUpdate(byte);
            ubx_parser.state = UBX_STATE_ID;
            break;

        case UBX_STATE_ID:
            ubx_parser.msg_id = byte;
            UBX_ChecksumUpdate(byte);
            ubx_parser.state = UBX_STATE_LEN1;
            break;

        case UBX_STATE_LEN1:
            ubx_parser.payload_len = (uint16_t)byte;
            UBX_ChecksumUpdate(byte);
            ubx_parser.state = UBX_STATE_LEN2;
            break;

        case UBX_STATE_LEN2:
            ubx_parser.payload_len |= (uint16_t)((uint16_t)byte << 8);
            UBX_ChecksumUpdate(byte);

            if (ubx_parser.payload_len > UBX_MAX_PAYLOAD_SIZE) {
                gps_stats.ubx_rejected_packets++;
                UBX_ResetParser();
            } else if (ubx_parser.payload_len == 0U) {
                ubx_parser.state = UBX_STATE_CK_A;
            } else {
                ubx_parser.payload_idx = 0U;
                ubx_parser.state = UBX_STATE_PAYLOAD;
            }
            break;

        case UBX_STATE_PAYLOAD:
            ubx_parser.payload[ubx_parser.payload_idx++] = byte;
            UBX_ChecksumUpdate(byte);

            if (ubx_parser.payload_idx >= ubx_parser.payload_len) {
                ubx_parser.state = UBX_STATE_CK_A;
            }
            break;

        case UBX_STATE_CK_A:
            ubx_parser.rx_ck_a = byte;
            ubx_parser.state = UBX_STATE_CK_B;
            break;

        case UBX_STATE_CK_B:
            if ((ubx_parser.rx_ck_a == ubx_parser.ck_a) &&
                (byte == ubx_parser.ck_b)) {
                UBX_HandleValidPacket();
            } else {
                gps_stats.ubx_checksum_errors++;
            }
            UBX_ResetParser();
            break;

        default:
            UBX_ResetParser();
            break;
    }
}

static bool GPS_HasFreshFix(uint32_t now)
{
    return latest_nav.has_data &&
           latest_nav.position_valid &&
           ((now - latest_nav.rx_tick_ms) < GPS_TIMEOUT_MS);
}

static void GPS_Service(uint32_t now)
{
    uint8_t byte;

    while (Rx_Pop(&gps_rx, &byte)) {
        UBX_ConsumeByte(byte, now);
    }

    if ((ubx_parser.state != UBX_STATE_SYNC1) &&
        ((now - ubx_parser.last_byte_ms) >= UBX_PACKET_TIMEOUT_MS)) {
        gps_stats.ubx_packet_timeouts++;
        UBX_ResetParser();
    }
}


/* ============================================================
 * Mission state machine
 * Simulated depth only; no physical actuator output.
 * ============================================================ */

static const char *Mission_Name(void)
{
    switch (mission) {
        case MISSION_SURFACE: return "SURFACE";
        case MISSION_DIVE:    return "DIVE";
        case MISSION_GLIDE:   return "GLIDE";
        case MISSION_ASCEND:  return "ASCEND";
        case MISSION_ABORT:   return "ABORT";
        default:              return "UNKNOWN";
    }
}

static void Mission_Set(MissionState next)
{
    if (mission == next) {
        return;
    }

    mission = next;
    mission_enter_ms = HAL_GetTick();

    Terminal_Print("STATE -> %s\r\n", Mission_Name());
}

static void Mission_Update(uint32_t now)
{
    bool active =
        (mission == MISSION_DIVE) ||
        (mission == MISSION_GLIDE) ||
        (mission == MISSION_ASCEND);

    if (active && !imu.healthy) {
        Terminal_Print("IMU fault: bench abort latched.\r\n");
        Mission_Set(MISSION_ABORT);
        return;
    }

    switch (mission) {
        case MISSION_DIVE:
            if (simulated_depth_cm >= TARGET_DEPTH_CM) {
                Mission_Set(MISSION_GLIDE);
            }
            break;

        case MISSION_GLIDE:
            if (now - mission_enter_ms >= GLIDE_DURATION_MS) {
                Mission_Set(MISSION_ASCEND);
            }
            break;

        case MISSION_ASCEND:
            if (simulated_depth_cm <= SURFACE_DEPTH_CM) {
                Mission_Set(MISSION_SURFACE);
            }
            break;

        case MISSION_SURFACE:
        case MISSION_ABORT:
        default:
            break;
    }
}


/* ============================================================
 * Terminal commands and telemetry
 * ============================================================ */

static void Print_Status(void)
{
    char depth[16];
    char roll[16];
    char pitch[16];
    char hdg[16];
    char latitude[20];
    char longitude[20];

    Format_SignedScaled(depth, sizeof(depth), simulated_depth_cm, 100U, 2U);
    Format_SignedScaled(roll,  sizeof(roll),  (int32_t)(imu.roll_deg  * 10.0f), 10U, 1U);
    Format_SignedScaled(pitch, sizeof(pitch), (int32_t)(imu.pitch_deg * 10.0f), 10U, 1U);
    Format_UnsignedScaled(hdg, sizeof(hdg),   (uint32_t)(mag.heading_deg * 10.0f), 10U, 1U);
    Format_SignedScaled(latitude,  sizeof(latitude),  latest_nav.lat, 10000000U, 7U);
    Format_SignedScaled(longitude, sizeof(longitude), latest_nav.lon, 10000000U, 7U);

    uint32_t now = HAL_GetTick();

    Terminal_Print(
        "state=%s depth=%sm imu=%s roll=%s pitch=%s "
        "mag=%s hdg=%s (%d,%d,%d) "
        "gps=%s(%s,SV=%u) lat=%s lon=%s\r\n",
        Mission_Name(),
        depth,
        imu.healthy ? "OK" : "FAIL",
        roll,
        pitch,
        mag.healthy ? "OK" : "FAIL",
        hdg,
        (int)mag.mx, (int)mag.my, (int)mag.mz,
        GPS_HasFreshFix(now) ? "FIX" : "NO_FIX",
        FixType_ToString(latest_nav.fixType),
        (unsigned)latest_nav.numSV,
        latitude,
        longitude
    );

    Terminal_Print(
        "GPS STATS: bytes=%lu ubx_ok=%lu nav_pvt=%lu ck_err=%lu "
        "rej=%lu pkt_to=%lu uart_err=%lu last_err=0x%08lX "
        "rearm=%lu drop=%lu/%lu\r\n",
        (unsigned long)gps_stats.uart_bytes,
        (unsigned long)gps_stats.ubx_valid_packets,
        (unsigned long)gps_stats.ubx_nav_pvt_packets,
        (unsigned long)gps_stats.ubx_checksum_errors,
        (unsigned long)gps_stats.ubx_rejected_packets,
        (unsigned long)gps_stats.ubx_packet_timeouts,
        (unsigned long)gps_stats.uart_hal_errors,
        (unsigned long)gps_stats.last_hal_error,
        (unsigned long)gps_rearm_failures,
        (unsigned long)gps_rx.dropped,
        (unsigned long)terminal_rx.dropped
    );
}

static void Print_Help(void)
{
    Terminal_Print(
        "\r\nCommands:\r\n"
        "help       Show commands\r\n"
        "status     Show telemetry\r\n"
        "gps        Print full latest UBX-NAV-PVT packet\r\n"
        "start      Start cycle; healthy IMU + fresh GPS required\r\n"
        "depth N    Simulated depth in meters, 0..100\r\n"
        "abort      Latch bench abort\r\n"
        "reset      Reset mission at simulated surface\r\n"
    );
}

static void Terminal_Command(char *command)
{
    if (strcmp(command, "help") == 0) {
        Print_Help();
    } else if (strcmp(command, "status") == 0) {
        Print_Status();
    } else if (strcmp(command, "gps") == 0) {
        if (latest_nav.has_data) {
            GPS_PrintNavPvt(&latest_nav);
        } else {
            Terminal_Print("No UBX-NAV-PVT packet received yet.\r\n");
        }
    } else if (strcmp(command, "start") == 0) {
        if (mission != MISSION_SURFACE ||
            simulated_depth_cm > SURFACE_DEPTH_CM) {
            Terminal_Print("Denied: vessel must be at surface.\r\n");
        } else if (!imu.healthy) {
            Terminal_Print("Denied: IMU is not healthy.\r\n");
        } else if (!GPS_HasFreshFix(HAL_GetTick())) {
            Terminal_Print("Denied: fresh GPS fix required.\r\n");
        } else {
            Mission_Set(MISSION_DIVE);
        }
    } else if (strcmp(command, "abort") == 0) {
        Mission_Set(MISSION_ABORT);
        Terminal_Print("Abort latched. No physical actuator output.\r\n");
    } else if (strcmp(command, "reset") == 0) {
        if (simulated_depth_cm > SURFACE_DEPTH_CM) {
            Terminal_Print("Denied: set depth to surface first.\r\n");
        } else {
            Mission_Set(MISSION_SURFACE);
            Terminal_Print("Mission reset.\r\n");
        }
    } else if (strncmp(command, "depth ", 6U) == 0) {
        const char *argument = command + 6;
        char *end;
        float meters = strtof(argument, &end);

        if (end == argument) {
            Terminal_Print("Invalid depth.\r\n");
            return;
        }

        while (*end == ' ' || *end == '\t') {
            end++;
        }

        if (*end != '\0' || !isfinite(meters) ||
            meters < 0.0f || meters > 100.0f) {
            Terminal_Print("Use depth 0..100 meters.\r\n");
            return;
        }

        simulated_depth_cm = (int32_t)(meters * 100.0f + 0.5f);
        Terminal_Print("Simulated depth updated.\r\n");
    } else {
        Terminal_Print("Unknown command. Type help.\r\n");
    }
}

static void Terminal_Service(void)
{
    uint8_t byte;

    while (Rx_Pop(&terminal_rx, &byte)) {
        if (byte == '\r' || byte == '\n') {
            if (terminal_line_overflow) {
                Terminal_Print("Command too long; discarded.\r\n");
            } else if (terminal_line_length > 0U) {
                terminal_line[terminal_line_length] = '\0';
                Terminal_Command(terminal_line);
            }

            terminal_line_length = 0U;
            terminal_line_overflow = false;
        } else if (byte == '\b' || byte == 127U) {
            if (!terminal_line_overflow && terminal_line_length > 0U) {
                terminal_line_length--;
            }
        } else if (byte >= 32U && byte <= 126U && !terminal_line_overflow) {
            if (terminal_line_length < sizeof(terminal_line) - 1U) {
                terminal_line[terminal_line_length++] = (char)byte;
            } else {
                terminal_line_overflow = true;
            }
        }
    }
}


/* ============================================================
 * Startup diagnostics
 * ============================================================ */

static void I2C_Scan(void)
{
    unsigned found = 0U;

    Terminal_Print("Scanning I2C1...\r\n");

    for (uint16_t address = 0x08U; address <= 0x77U; address++) {
        HAL_StatusTypeDef status = HAL_I2C_IsDeviceReady(
            &hi2c1,
            (uint16_t)(address << 1),
            2U,
            10U
        );

        if (status == HAL_OK) {
            Terminal_Print("I2C device at 0x%02X\r\n", (unsigned)address);
            found++;
        }
    }

    Terminal_Print("Scan complete: %u device(s).\r\n", found);
}


/* ============================================================
 * Public application interface
 * ============================================================ */

void Glider_Init(void)
{
    memset(&gps_stats, 0, sizeof(gps_stats));
    memset(&latest_nav, 0, sizeof(latest_nav));
    memset(&imu, 0, sizeof(imu));
    memset(&mag, 0, sizeof(mag));
    UBX_ResetParser();

    Terminal_Print(
        "\r\n"
        "Glider bench: NUCLEO-G491RE\r\n"
        "MPU-6050 (0x68) + IST8310 (0x0E) + NEO-M9N (UBX-NAV-PVT)\r\n"
        "SIMULATED DEPTH / NO ACTUATORS\r\n"
    );

    if (huart1.Init.BaudRate != GPS_EXPECTED_BAUD) {
        Terminal_Print(
            "WARNING: USART1 configured for %lu baud; expected %lu.\r\n",
            (unsigned long)huart1.Init.BaudRate,
            (unsigned long)GPS_EXPECTED_BAUD
        );
    }

    HAL_Delay(100U);

    Terminal_Print(
        "I2C idle: SCL=%u SDA=%u BUSY=%u\r\n",
        (unsigned)HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_8),
        (unsigned)HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_9),
        (unsigned)(__HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_BUSY) != RESET)
    );

    I2C_Scan();

    /* Initialize I2C sensors before enabling UART interrupts. */
    imu.initialized = MPU_Init();
    imu.healthy = imu.initialized;
    Terminal_Print(
        "MPU-6050 initialization: %s\r\n",
        imu.initialized ? "OK" : "FAILED"
    );

    mag.initialized = Mag_Init();
    mag.healthy = mag.initialized;

    HAL_StatusTypeDef gps_status =
        HAL_UART_Receive_IT(&huart1, &gps_rx_byte, 1U);

    HAL_StatusTypeDef terminal_status =
        HAL_UART_Receive_IT(&huart2, &terminal_rx_byte, 1U);

    gps_restart_required = (gps_status != HAL_OK);
    terminal_restart_required = (terminal_status != HAL_OK);

    Terminal_Print(
        "UART receive setup: GPS=%d terminal=%d\r\n",
        (int)gps_status,
        (int)terminal_status
    );

    uint32_t now = HAL_GetTick();

    mission_enter_ms  = now;
    last_imu_ms       = now;
    last_mag_ms       = now;
    last_telemetry_ms = now;

    Print_Help();
}

void Glider_Task(void)
{
    UART_Recover();

    uint32_t now = HAL_GetTick();
    GPS_Service(now);

    if (imu.initialized && ((now - last_imu_ms) >= IMU_PERIOD_MS)) {
        last_imu_ms = now;
        MPU_Update(now);
    }

    if (mag.initialized && ((now - last_mag_ms) >= MAG_POLL_INTERVAL_MS)) {
        last_mag_ms = now;
        Mag_Update();
    }

    Terminal_Service();

    now = HAL_GetTick();
    Mission_Update(now);

    if ((now - last_telemetry_ms) >= TELEMETRY_PERIOD_MS) {
        last_telemetry_ms = now;
        Print_Status();
    }
}

bool Glider_GetLatestNavPvt(Glider_NavPvt_t *out_nav)
{
    if ((out_nav == NULL) || !latest_nav.has_data) {
        return false;
    }

    *out_nav = latest_nav;
    return true;
}

void Glider_GetGpsStats(Glider_GpsStats_t *out_stats)
{
    if (out_stats == NULL) {
        return;
    }

    *out_stats = gps_stats;
}
