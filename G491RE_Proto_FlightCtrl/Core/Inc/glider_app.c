/*
 * glider_app.c
 *
 * Standalone NEO-M8N UART diagnostic for:
 *   MCU:    NUCLEO-G491RE
 *   GPS:    u-blox NEO-M8N breakout
 *   GPS RX: USART1 / PA10
 *   GPS TX: USART1 / PA9 (not required for this receive-only test)
 *   Console: USART2 / ST-LINK VCP, 115200 8N1
 *
 * Replace the existing project file:
 *   Core/Inc/glider_app.c
 *
 * This diagnostic deliberately uses BLOCKING/POLLING UART reception instead
 * of the original one-byte interrupt/rearm path. It does not initialize or
 * use the MPU-6050, mission state machine, or GPS parser.
 */

#include "glider_app.h"
#include "main.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdarg.h>
#include <string.h>

extern UART_HandleTypeDef huart1; /* GPS: USART1 */
extern UART_HandleTypeDef huart2; /* Console: USART2 */

#define GPS_RX_TIMEOUT_MS       25U
#define GPS_LINE_BUFFER_SIZE    160U
#define REPORT_INTERVAL_MS      1000U

static uint32_t gps_bytes;
static uint32_t gps_hal_errors;
static uint32_t gps_timeouts;
static uint32_t gps_nonprintable;
static uint32_t gps_lines;
static uint32_t gps_overlong_lines;

static uint32_t last_error_code;
static uint32_t last_isr;
static uint32_t last_cr1;
static uint32_t last_cr3;
static uint32_t last_brr;

static uint32_t last_report_ms;
static char line_buffer[GPS_LINE_BUFFER_SIZE];
static uint16_t line_length;
static bool line_overflow;

/* Console output uses the existing ST-LINK virtual COM port on USART2. */
static void Console_Write(const char *text)
{
    if (text == NULL) {
        return;
    }

    HAL_UART_Transmit(
        &huart2,
        (uint8_t *)text,
        (uint16_t)strlen(text),
        200U
    );
}

static void Console_Printf(const char *format, ...)
{
    char buffer[256];

    va_list args;
    va_start(args, format);
    int n = vsnprintf(buffer, sizeof(buffer), format, args);
    va_end(args);

    if (n <= 0) {
        return;
    }

    if ((size_t)n >= sizeof(buffer)) {
        n = (int)sizeof(buffer) - 1;
    }

    HAL_UART_Transmit(
        &huart2,
        (uint8_t *)buffer,
        (uint16_t)n,
        200U
    );
}

static void GPS_PrintLine(void)
{
    if (line_length == 0U && !line_overflow) {
        return;
    }

    line_buffer[line_length] = '\0';

    if (line_overflow) {
        Console_Printf("GPS LINE (truncated): %s\r\n", line_buffer);
        gps_overlong_lines++;
    } else {
        Console_Printf("GPS NMEA: %s\r\n", line_buffer);
    }

    gps_lines++;
    line_length = 0U;
    line_overflow = false;
}

static void GPS_ConsumeByte(uint8_t byte)
{
    gps_bytes++;

    if (byte == '\r') {
        /* NMEA uses CR/LF. Wait for LF before printing. */
        return;
    }

    if (byte == '\n') {
        GPS_PrintLine();
        return;
    }

    if (byte < 0x20U || byte > 0x7EU) {
        gps_nonprintable++;
        /* Preserve byte position while making corruption visible. */
        byte = '.';
    }

    if (!line_overflow) {
        if (line_length < (GPS_LINE_BUFFER_SIZE - 1U)) {
            line_buffer[line_length++] = (char)byte;
        } else {
            line_overflow = true;
        }
    }
}

static void GPS_Report(void)
{
    Console_Printf(
        "\r\nGPS STATS: bytes=%lu lines=%lu errors=%lu "
        "timeouts=%lu nonprint=%lu long_lines=%lu\r\n",
        (unsigned long)gps_bytes,
        (unsigned long)gps_lines,
        (unsigned long)gps_hal_errors,
        (unsigned long)gps_timeouts,
        (unsigned long)gps_nonprintable,
        (unsigned long)gps_overlong_lines
    );

    Console_Printf(
        "GPS UART: baud=%lu BRR=0x%08lX "
        "ISR=0x%08lX CR1=0x%08lX CR3=0x%08lX\r\n",
        (unsigned long)huart1.Init.BaudRate,
        (unsigned long)last_brr,
        (unsigned long)last_isr,
        (unsigned long)last_cr1,
        (unsigned long)last_cr3
    );

    line_buffer[line_length] = '\0';
    Console_Printf("GPS PARTIAL: %s\r\n", line_buffer);

    Console_Printf(
        "GPS LAST ERROR: HAL=0x%08lX\r\n\r\n",
        (unsigned long)last_error_code
    );
}

void Glider_Init(void)
{
    gps_bytes = 0U;
    gps_hal_errors = 0U;
    gps_timeouts = 0U;
    gps_nonprintable = 0U;
    gps_lines = 0U;
    gps_overlong_lines = 0U;

    last_error_code = 0U;
    last_isr = 0U;
    last_cr1 = 0U;
    last_cr3 = 0U;
    last_brr = 0U;

    last_report_ms = HAL_GetTick();
    line_length = 0U;
    line_overflow = false;

    Console_Write("\r\n========================================\r\n");
    Console_Write("NEO-M8N UART POLLING TEST\r\n");
    Console_Write("NUCLEO-G491RE / USART1 RX = PA10\r\n");
    Console_Write("GPS expected UART: 9600 baud, 8N1\r\n");
    Console_Write("Console: USART2, 115200 baud\r\n");
    Console_Write("No GPS interrupt receive is started.\r\n");
    Console_Write("Connect GPS TXD -> PA10 and common GND.\r\n");
    Console_Write("Leave GPS RXD, SCL and SDA disconnected.\r\n");
    Console_Write("Waiting for incoming bytes...\r\n");
    Console_Write("========================================\r\n");

    if (huart1.Init.BaudRate != 9600U) {
        Console_Printf(
            "WARNING: USART1 configured for %lu baud, expected 9600.\r\n",
            (unsigned long)huart1.Init.BaudRate
        );
    }

    Console_Printf(
        "USART1 initial registers: BRR=0x%08lX CR1=0x%08lX CR3=0x%08lX\r\n",
        (unsigned long)huart1.Instance->BRR,
        (unsigned long)huart1.Instance->CR1,
        (unsigned long)huart1.Instance->CR3
    );
}

void Glider_Task(void)
{
    uint8_t byte = 0U;

    /*
     * Poll for one byte. A short timeout lets us periodically print
     * diagnostics even when the GPS is silent. No HAL RxCplt/Error callbacks
     * are needed for this test.
     */
    HAL_StatusTypeDef status =
        HAL_UART_Receive(&huart1, &byte, 1U, GPS_RX_TIMEOUT_MS);

    if (status == HAL_OK) {
        GPS_ConsumeByte(byte);
    } else if (status == HAL_TIMEOUT) {
        gps_timeouts++;
    } else {
        gps_hal_errors++;
        last_error_code = HAL_UART_GetError(&huart1);
        last_isr = huart1.Instance->ISR;
        last_cr1 = huart1.Instance->CR1;
        last_cr3 = huart1.Instance->CR3;
        last_brr = huart1.Instance->BRR;

        /*
         * HAL's blocking receive path should clear/handle UART error flags.
         * Abort the receive state defensively before the next polling attempt.
         */
        (void)HAL_UART_AbortReceive(&huart1);

        Console_Printf(
            "GPS HAL ERROR: status=%d error=0x%08lX "
            "ISR=0x%08lX BRR=0x%08lX\r\n",
            (int)status,
            (unsigned long)last_error_code,
            (unsigned long)last_isr,
            (unsigned long)last_brr
        );
    }

    uint32_t now = HAL_GetTick();
    if ((now - last_report_ms) >= REPORT_INTERVAL_MS) {
        last_report_ms = now;

        /* Snapshot current registers, even if no HAL error occurred. */
        last_isr = huart1.Instance->ISR;
        last_cr1 = huart1.Instance->CR1;
        last_cr3 = huart1.Instance->CR3;
        last_brr = huart1.Instance->BRR;

        GPS_Report();
    }
}
