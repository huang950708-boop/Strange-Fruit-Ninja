/**
  ******************************************************************************
  * @file           : wifi_task.c
  * @brief          : Wi-Fi, TCP and haptic command handling
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */

#include "app_tasks.h"
#include "wifi.h"
#include "es_wifi_io.h"
#include "secrets.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <math.h>
#include <string.h>

#define GAME_TCP_PORT           8002U
#define GAME_WIFI_SOCKET        0U
#define GAME_EVENT_MAX_AGE_MS   750U
#define WIFI_ATT_PERIOD_MS      10U    /* Start at <=50 Hz if setting 20U; try 10 after testing. */
#define WIFI_HEARTBEAT_MS       500U   /* Probe the socket even if IMU stops. */
#define WIFI_SEND_TIMEOUT_MS    150U   /* Socket timeout, NOT a SPI watchdog. */
#define WIFI_RETRY_MS           1000U
#define WIFI_AP_RETRY_LIMIT     3U
#define WIFI_STATS_MS           1000U

static const uint8_t game_server_ip[4] = GAME_SERVER_IP;

/* The ES_WIFI driver owns its SPI handle and the data-ready interrupt. */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == GPIO_PIN_1) {
        SPI_WIFI_ISR();
    }
}

/* No floating-point printf, large automatic buffers, or per-packet UART logs. */
typedef struct {
    char data[256];
    size_t len;
} TxBuffer;

static TxBuffer tx;
static TxBuffer log_buffer;

static void Log(const char *message)
{
    (void)HAL_UART_Transmit(&huart1, (uint8_t *)message,
                            (uint16_t)strlen(message), 100U);
}

static void SleepMs(uint32_t ms)
{
    uint32_t ticks = (uint32_t)(((uint64_t)ms * osKernelGetTickFreq() + 999U) / 1000U);
    (void)osDelay(ticks ? ticks : 1U);
}

static bool AppendChar(TxBuffer *b, char c)
{
    if (b->len >= sizeof(b->data) - 1U) {
        return false;
    }
    b->data[b->len++] = c;
    b->data[b->len] = '\0';
    return true;
}

static bool AppendText(TxBuffer *b, const char *s)
{
    while (*s != '\0') {
        if (!AppendChar(b, *s++)) {
            return false;
        }
    }
    return true;
}

static bool AppendUInt(TxBuffer *b, uint32_t value, unsigned int min_digits)
{
    char digits[10];
    unsigned int n = 0U;
    do {
        digits[n++] = (char)('0' + value % 10U);
        value /= 10U;
    } while (value != 0U);
    while (n < min_digits && n < sizeof(digits)) {
        digits[n++] = '0';
    }
    while (n != 0U) {
        if (!AppendChar(b, digits[--n])) {
            return false;
        }
    }
    return true;
}

/* Four decimal places, same CSV protocol as before. No _printf_float needed.
 * The generous magnitude bound keeps float-to-uint32 conversion safe.
 * Values outside it or non-finite values are invalid, not silently clamped. */
static bool AppendFixed4(TxBuffer *b, float value)
{
    if (!isfinite(value) || fabsf(value) > 10000.0f) {
        return false;
    }
    uint32_t scaled = (uint32_t)(fabsf(value) * 10000.0f + 0.5f);
    return (!(value < 0.0f) || AppendChar(b, '-')) &&
           AppendUInt(b, scaled / 10000U, 1U) &&
           AppendChar(b, '.') &&
           AppendUInt(b, scaled % 10000U, 4U);
}

static bool AppendAttitude(TxBuffer *b, const GameAttitude *a)
{
    const size_t start = b->len;
    float qnorm2 = a->x*a->x + a->y*a->y + a->z*a->z + a->w*a->w;
    if (!(qnorm2 >= 0.25f && qnorm2 <= 2.25f)) {
        return false;
    }
    bool ok = AppendText(b, "# ATT,") &&
              AppendUInt(b, a->time_ms, 1U) &&
              AppendChar(b, ',') && AppendFixed4(b, a->x) &&
              AppendChar(b, ',') && AppendFixed4(b, a->y) &&
              AppendChar(b, ',') && AppendFixed4(b, a->z) &&
              AppendChar(b, ',') && AppendFixed4(b, a->w) &&
              AppendChar(b, ',') && AppendFixed4(b, a->ax) &&
              AppendChar(b, ',') && AppendFixed4(b, a->ay) &&
              AppendChar(b, ',') && AppendFixed4(b, a->az) &&
              AppendChar(b, '\n');
    if (!ok) {
        b->len = start;
        b->data[start] = '\0';
    }
    return ok;
}

static bool AppendEvent(TxBuffer *b, const GameEvent *e, uint32_t now)
{
    if (e->value == NULL || (uint32_t)(now - e->time_ms) > GAME_EVENT_MAX_AGE_MS) {
        return false;
    }
    const size_t start = b->len;
    bool ok = false;
    if (strcmp(e->value, "SPACE") == 0 || strcmp(e->value, "ESC") == 0) {
        ok = AppendText(b, "# BTN,") && AppendText(b, e->value) &&
             AppendChar(b, '\n');
    }
    if (!ok) {
        b->len = start;
        b->data[start] = '\0';
    }
    return ok;
}

typedef struct {
    uint32_t queue_att;
    uint32_t sent_att;
    uint32_t invalid_att;
    uint32_t sent_events;
    uint32_t ping;
    uint32_t max_send_ms;
} WiFiStats;

static void LogStats(const WiFiStats *stats)
{
    log_buffer.len = 0U;
    (void)(AppendText(&log_buffer, "[TCP] /interval queue=") &&
           AppendUInt(&log_buffer, stats->queue_att, 1U) &&
           AppendText(&log_buffer, " att=") &&
           AppendUInt(&log_buffer, stats->sent_att, 1U) &&
           AppendText(&log_buffer, " invalid=") &&
           AppendUInt(&log_buffer, stats->invalid_att, 1U) &&
           AppendText(&log_buffer, " btn=") &&
           AppendUInt(&log_buffer, stats->sent_events, 1U) &&
           AppendText(&log_buffer, " ping=") &&
           AppendUInt(&log_buffer, stats->ping, 1U) &&
           AppendText(&log_buffer, " max_send_ms=") &&
           AppendUInt(&log_buffer, stats->max_send_ms, 1U) &&
           AppendText(&log_buffer, "\r\n"));
    Log(log_buffer.data);
}

static bool SendBuffer(TxBuffer *b, WiFiStats *stats)
{
    /* The board uses a 16-bit SPI bus. A harmless blank line ensures
       an even payload length. The Python receiver ignores empty lines. */
    if ((b->len & 1U) != 0U && !AppendChar(b, '\n')) {
        return false;
    }
    uint16_t sent = 0U;
    uint32_t start = HAL_GetTick();
    WIFI_Status_t status = WIFI_SendData(GAME_WIFI_SOCKET, (uint8_t *)b->data,
                                        (uint16_t)b->len, &sent,
                                        WIFI_SEND_TIMEOUT_MS);
    uint32_t elapsed = HAL_GetTick() - start;
    if (elapsed > stats->max_send_ms) {
        stats->max_send_ms = elapsed;
    }
    if (status == WIFI_STATUS_OK && sent == (uint16_t)b->len) {
        return true;
    }

    log_buffer.len = 0U;
    (void)(AppendText(&log_buffer, "[TCP] Send failed status=") &&
           AppendUInt(&log_buffer, (uint32_t)status, 1U) &&
           AppendText(&log_buffer, " sent=") &&
           AppendUInt(&log_buffer, sent, 1U) &&
           AppendText(&log_buffer, "/") &&
           AppendUInt(&log_buffer, (uint32_t)b->len, 1U) &&
           AppendText(&log_buffer, " elapsed_ms=") &&
           AppendUInt(&log_buffer, elapsed, 1U) &&
           AppendText(&log_buffer, "\r\n"));
    Log(log_buffer.data);
    return false;
}

static void RunOnline(void)
{
    /* GestureTask publishes only while ONLINE. Clear both before changing
       the stage so the new TCP connection starts with fresh data. */
    (void)osMessageQueueReset(game_events);
    (void)osMessageQueueReset(game_attitude);
    game_wifi_stage = GAME_WIFI_ONLINE;
    Log("[TCP] Connected to server\r\n[Game] Online\r\n");

    uint32_t now = HAL_GetTick();
    uint32_t last_att_poll = now - WIFI_ATT_PERIOD_MS;
    uint32_t last_send = now - WIFI_HEARTBEAT_MS;
    uint32_t last_stats = now;
    WiFiStats stats = {0};
    bool first_send = true;
    bool first_att = true;

    for (;;) {
        now = HAL_GetTick();
        tx.len = 0U;
        bool event_ready = false;
        bool att_ready = false;
        bool ping_ready = false;
        GameEvent event;
        GameAttitude attitude;

        if (osMessageQueueGet(game_events, &event, NULL, 0U) == osOK) {
            event_ready = AppendEvent(&tx, &event, now);
        }
        if ((uint32_t)(now - last_att_poll) >= WIFI_ATT_PERIOD_MS) {
            last_att_poll = now;
            if (osMessageQueueGet(game_attitude, &attitude, NULL, 0U) == osOK) {
                ++stats.queue_att;
                att_ready = AppendAttitude(&tx, &attitude);
                if (!att_ready) {
                    ++stats.invalid_att;
                }
            }
        }

        /* No simulated attitude: if the queue is empty or invalid, use an
           ignored control line to detect a remote socket closure instead. */
        if (tx.len == 0U &&
            (uint32_t)(now - last_send) >= WIFI_HEARTBEAT_MS) {
            ping_ready = AppendText(&tx, "# PING\n");
        }

        /* At most one expensive ES-WIFI send per loop, combining an event
           and the latest attitude when both are ready. */
        if (tx.len != 0U) {
            if (first_send) {
                Log("[TCP] Sending first packet...\r\n");
                first_send = false;
            }
            if (!SendBuffer(&tx, &stats)) {
                game_wifi_stage = GAME_WIFI_SEND_ERROR;
                return;
            }
            last_send = HAL_GetTick();
            stats.sent_att += att_ready ? 1U : 0U;
            stats.sent_events += event_ready ? 1U : 0U;
            stats.ping += ping_ready ? 1U : 0U;

            if (att_ready && first_att) {
                Log("[TCP] First valid ATT sent (payload follows):\r\n");
                (void)HAL_UART_Transmit(&huart1, (uint8_t *)tx.data,
                                        (uint16_t)tx.len, 100U);
                first_att = false;
            }
        }

        now = HAL_GetTick();
        if ((uint32_t)(now - last_stats) >= WIFI_STATS_MS) {
            LogStats(&stats);
            stats = (WiFiStats){0};
            last_stats = now;
        }
        /* Haptic receive is intentionally disabled at this stage. */
        SleepMs(2U);
    }
}

static void InitWiFi(void)
{
    game_wifi_stage = GAME_WIFI_INIT;
    while (WIFI_Init() != WIFI_STATUS_OK) {
        Log("[WiFi] Init failed; retrying\r\n");
        /* Avoid leaking driver mutexes/semaphores on repeated full init. */
        (void)SPI_WIFI_DeInit();
        SleepMs(WIFI_RETRY_MS);
    }
    Log("[WiFi] Init success\r\n");
}

static void RecoverModule(void)
{
    game_wifi_stage = GAME_WIFI_INIT;
    Log("[WiFi] Resetting Wi-Fi module\r\n");
    /* Hardware reset via the standard B-L475E-IOT01A SPI driver.
       Normally reuse the existing driver synchronization objects. */
    if (SPI_WIFI_ResetModule() != 0) {
        Log("[WiFi] Module reset failed; reinitializing driver\r\n");
        (void)SPI_WIFI_DeInit();
        InitWiFi();
    }
    SleepMs(WIFI_RETRY_MS);
}

void WiFi_TaskRun(void *argument)
{
    (void)argument;
    if (game_events == NULL || game_attitude == NULL) {
        game_wifi_stage = GAME_WIFI_QUEUE_ERROR;
        Log("[WiFi] Missing game queue\r\n");
        osThreadExit();
        return;
    }
    if (GAME_WIFI_SSID[0] == '\0') {
        game_wifi_stage = GAME_WIFI_UNCONFIGURED;
        Log("[WiFi] SSID not configured\r\n");
        osThreadExit();
        return;
    }
    InitWiFi();

    bool ap_joined = false;
    unsigned int join_failures = 0U;
    unsigned int tcp_failures = 0U;

    for (;;) {
        if (!ap_joined) {
            game_wifi_stage = GAME_WIFI_JOIN;
            Log("[WiFi] Connecting to AP...\r\n");
            if (WIFI_Connect(GAME_WIFI_SSID, GAME_WIFI_PASSWORD,
                             WIFI_ECN_WPA2_PSK) != WIFI_STATUS_OK) {
                Log("[WiFi] AP connection failed\r\n");
                if (++join_failures >= WIFI_AP_RETRY_LIMIT) {
                    join_failures = 0U;
                    RecoverModule();
                }
                SleepMs(WIFI_RETRY_MS);
                continue;
            }
            ap_joined = true;
            join_failures = 0U;
            tcp_failures = 0U;
            Log("[WiFi] Connected to AP\r\n");
        }

        game_wifi_stage = GAME_WIFI_TCP_CONNECT;
        Log("[TCP] Connecting to server...\r\n");
        if (WIFI_OpenClientConnection(GAME_WIFI_SOCKET, WIFI_TCP_PROTOCOL,
                                      "game", game_server_ip, GAME_TCP_PORT,
                                      0U) != WIFI_STATUS_OK) {
            Log("[TCP] Server unavailable; retrying\r\n");
            /* Failed opens can leave a partially established socket. */
            (void)WIFI_CloseClientConnection(GAME_WIFI_SOCKET);
            if (++tcp_failures >= WIFI_AP_RETRY_LIMIT) {
                Log("[WiFi] Rejoining AP after repeated TCP failures\r\n");
                ap_joined = false;
                tcp_failures = 0U;
                if (WIFI_Disconnect() != WIFI_STATUS_OK) {
                    RecoverModule();
                }
            }
            SleepMs(WIFI_RETRY_MS);
            continue;
        }

        tcp_failures = 0U;
        RunOnline();

        /* The stage is no longer ONLINE, so new button events are
           not retained for a future game session. */
        game_wifi_stage = GAME_WIFI_SEND_ERROR;
        Log("[TCP] Link lost; closing socket\r\n");
        if (WIFI_CloseClientConnection(GAME_WIFI_SOCKET) != WIFI_STATUS_OK) {
            /* A failed close can leave the module's socket unusable. */
            Log("[TCP] Close failed\r\n");
            ap_joined = false;
            RecoverModule();
        }
        Log("[TCP] Retrying connection\r\n");
        SleepMs(WIFI_RETRY_MS);
    }
}
