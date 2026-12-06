#ifndef GLIDER_APP_H
#define GLIDER_APP_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    bool     has_data;          /* True after at least one valid NAV-PVT packet */
    bool     position_valid;    /* True only if gnssFixOK && positional fixType */
    uint32_t rx_tick_ms;        /* HAL_GetTick() when this packet was decoded */

    uint32_t iTOW;              /* GPS time of week (ms) */
    uint16_t year;              /* UTC year */
    uint8_t  month;             /* UTC month (1..12) */
    uint8_t  day;               /* UTC day (1..31) */
    uint8_t  hour;              /* UTC hour (0..23) */
    uint8_t  min;               /* UTC minute (0..59) */
    uint8_t  sec;               /* UTC second (0..60) */
    uint8_t  valid_flags;       /* UBX valid bitfield (date/time/resolved/mag) */
    uint32_t tAcc;              /* Time accuracy estimate (ns) */
    int32_t  nano;              /* Fraction of second (ns) */

    uint8_t  fixType;           /* 0=NoFix, 1=DR, 2=2D, 3=3D, 4=GNSS+DR, 5=Time */
    uint8_t  flags;             /* Fix status flags (bit 0 = gnssFixOK) */
    uint8_t  flags2;            /* Additional flags */
    bool     gnss_fix_ok;       /* Extracted from flags bit 0 */
    uint8_t  numSV;             /* Number of satellites used in nav solution */

    int32_t  lon;               /* Longitude (deg * 1e-7) */
    int32_t  lat;               /* Latitude (deg * 1e-7) */
    int32_t  height;            /* Height above ellipsoid (mm) */
    int32_t  hMSL;              /* Height above mean sea level (mm) */
    uint32_t hAcc;              /* Horizontal accuracy estimate (mm) */
    uint32_t vAcc;              /* Vertical accuracy estimate (mm) */

    int32_t  velN;              /* NED north velocity (mm/s) */
    int32_t  velE;              /* NED east velocity (mm/s) */
    int32_t  velD;              /* NED down velocity (mm/s) */
    int32_t  gSpeed;            /* Ground speed 2-D (mm/s) */
    int32_t  headMot;           /* Heading of motion 2-D (deg * 1e-5) */
    uint32_t sAcc;              /* Speed accuracy estimate (mm/s) */
    uint32_t headAcc;           /* Heading accuracy estimate (deg * 1e-5) */
    uint16_t pDOP;              /* Position DOP (scaled by 0.01) */
} Glider_NavPvt_t;

typedef struct {
    uint32_t uart_bytes;
    uint32_t uart_hal_errors;
    uint32_t uart_timeouts;
    uint32_t last_hal_error;
    uint32_t ubx_valid_packets;
    uint32_t ubx_nav_pvt_packets;
    uint32_t ubx_checksum_errors;
    uint32_t ubx_rejected_packets;
    uint32_t ubx_packet_timeouts;
} Glider_GpsStats_t;

void Glider_Init(void);
void Glider_Task(void);

bool Glider_GetLatestNavPvt(Glider_NavPvt_t *out_nav);
void Glider_GetGpsStats(Glider_GpsStats_t *out_stats);

#ifdef __cplusplus
}
#endif

#endif /* GLIDER_APP_H */
