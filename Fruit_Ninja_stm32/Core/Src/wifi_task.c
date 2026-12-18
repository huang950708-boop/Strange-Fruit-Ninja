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
#include <stdio.h>

/* TCP receiver settings. Use the computer's LAN IPv4 address. */
#define GAME_TCP_PORT        8002U
#define GAME_WIFI_SOCKET     0U
#define GAME_EVENT_MAX_AGE_MS  750U

static const uint8_t game_server_ip[4] = GAME_SERVER_IP;

/* The ES_WIFI driver enables these IRQs and owns its own SPI handle. */

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == GPIO_PIN_1)
    {
        SPI_WIFI_ISR();
    }
}

static void HandleHapticCommand(uint8_t cmd)
{
    /* '1' = Fruit, '2' = Combo, '3' = Bomb */
    if (cmd == '1' || cmd == '2' || cmd == '3') {
        HAL_GPIO_TogglePin(LED2_GPIO_Port, LED2_Pin);
        /* TODO: Trigger your non-blocking PWM haptic state machine here */
    }
}

void WiFi_TaskRun(void *argument)
{

  #define WIFI_LOG(msg) HAL_UART_Transmit(&huart1, (uint8_t *)(msg), sizeof(msg) - 1U, 100U)

  (void)argument;
  const uint32_t retry_ticks = 2U * osKernelGetTickFreq();

  if (game_events == NULL || GAME_WIFI_SSID[0] == '\0') {
    game_wifi_stage = game_events == NULL ? GAME_WIFI_QUEUE_ERROR : GAME_WIFI_UNCONFIGURED;
    osThreadExit();
    return;
  }

  game_wifi_stage = GAME_WIFI_INIT;
  while (WIFI_Init() != WIFI_STATUS_OK) {
    osDelay(retry_ticks);
  }
  WIFI_LOG("[WiFi] Init success\r\n");

  for (;;) {
    game_wifi_stage = GAME_WIFI_JOIN;
    WIFI_LOG("[WiFi] Connecting to AP...\r\n");

    if (WIFI_Connect(GAME_WIFI_SSID, GAME_WIFI_PASSWORD, WIFI_ECN_WPA2_PSK)
        != WIFI_STATUS_OK) {

      WIFI_LOG("[WiFi] Connection failed\r\n");
      osDelay(retry_ticks);
      continue;
    }

    WIFI_LOG("[WiFi] Connected to AP\r\n");

    game_wifi_stage = GAME_WIFI_TCP_CONNECT;
    WIFI_LOG("[TCP] Connecting to server...\r\n");

    if (WIFI_OpenClientConnection(GAME_WIFI_SOCKET, WIFI_TCP_PROTOCOL, "game",
                                  game_server_ip, GAME_TCP_PORT, 0U) != WIFI_STATUS_OK) {
      WIFI_Disconnect();
      osDelay(retry_ticks);
      continue;
    }

    /* Discard pending swing/button events from the old connection. */
    osMessageQueueReset(game_events);
    game_wifi_stage = GAME_WIFI_ONLINE;

    WIFI_LOG("[TCP] Connected to server\r\n");
    WIFI_LOG("[Game] Online\r\n");
    for (;;)
        {
            GameEvent event;
            GameAttitude attitude;
            char message[128];
            uint16_t sent;
            int length;
            bool did_work = false;

            /* 1. Send discrete swing/button event without waiting on the queue. */
            if (osMessageQueueGet(game_events, &event, NULL, 0U) == osOK) {
                did_work = true;
                if (HAL_GetTick() - event.time_ms <= GAME_EVENT_MAX_AGE_MS) {
                    length = 0;
                    switch (event.type) {
                    case GAME_EVENT_SWING:
                        length = snprintf(message, sizeof(message),
                                          "# SWING,%lu,%s\n",
                                          (unsigned long)event.time_ms, event.value);
                        break;
                    case GAME_EVENT_BUTTON:
                        length = snprintf(message, sizeof(message),
                                          "# BTN,%s\n", event.value);
                        break;
                    default:
                        break;
                    }
                    if (length > 0 && length < (int)sizeof(message)) {
                        sent = 0U;
                        if (WIFI_SendData(GAME_WIFI_SOCKET, (uint8_t *)message,
                                          (uint16_t)length, &sent, 500U) != WIFI_STATUS_OK ||
                            sent != (uint16_t)length) {
                            game_wifi_stage = GAME_WIFI_SEND_ERROR;
                            break;
                        }
                    }
                }
            }

            /* 2. Send latest relative attitude, slash flag, and linear acceleration. */
            if (osMessageQueueGet(game_attitude, &attitude, NULL, 0U) == osOK) {
                did_work = true;
                length = snprintf(message, sizeof(message),
                                  "# ATT,%lu,%.4f,%.4f,%.4f,%.4f,%u,%.4f,%.4f,%.4f\n",
                                  (unsigned long)attitude.time_ms,
                                  attitude.x, attitude.y, attitude.z, attitude.w,
                                  (unsigned int)attitude.is_slashing,
                                  attitude.ax, attitude.ay, attitude.az);
                if (length > 0 && length < (int)sizeof(message)) {
                    sent = 0U;
                    if (WIFI_SendData(GAME_WIFI_SOCKET, (uint8_t *)message,
                                      (uint16_t)length, &sent, 500U) != WIFI_STATUS_OK ||
                        sent != (uint16_t)length) {
                        game_wifi_stage = GAME_WIFI_SEND_ERROR;
                        break;
                    }
                }
            }

            /* 3. Poll for 1-byte haptic command from game.py (short timeout) */
/*            uint8_t rx_buf[8];
            uint16_t recvd = 0U;
            if (WIFI_ReceiveData(GAME_WIFI_SOCKET, rx_buf, sizeof(rx_buf),
                                 &recvd, 5U) == WIFI_STATUS_OK && recvd > 0U) {
                for (uint16_t i = 0; i < recvd; ++i) {
                    HandleHapticCommand(rx_buf[i]);
                }
            }
*/
            if (!did_work) {
                osDelay(2U);
            }
        }


    WIFI_CloseClientConnection(GAME_WIFI_SOCKET);
    WIFI_Disconnect();
    osDelay(retry_ticks);
  }
}
