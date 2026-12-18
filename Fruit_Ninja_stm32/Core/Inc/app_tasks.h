/**
  ******************************************************************************
  * @file           : app_tasks.h
  * @brief          : Shared application task interfaces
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


#ifndef APP_TASKS_H
#define APP_TASKS_H

#include "main.h"
#include "cmsis_os.h"
#include <stdint.h>

/* Application configuration shared by main.c and imu_task.c. */
#define IMU_STANDALONE 0

/* Quaternion in x, y, z, w order. */
typedef struct {
    float x, y, z, w;
} OrientationQuaternion;

typedef struct {
    uint32_t time_ms;
    float dt;

    // Quaternion: x, y, z, w
    float qx;
    float qy;
    float qz;
    float qw;

    // Gyroscope: degree/second
    float gyro_dps[3];

    // MotionFX linear acceleration
    float linear_acceleration[3];

} IMUSample;

/* Discrete game events sent through the shared game_events queue. */
typedef enum {
    GAME_EVENT_SWING,
    GAME_EVENT_BUTTON
} GameEventType;

typedef struct {
    uint32_t time_ms;
    GameEventType type;
    const char *value;  /* String literal: direction or button name. */
} GameEvent;

typedef struct {
    uint32_t time_ms;
    float x;
    float y;
    float z;
    float w;
    uint8_t is_slashing;
    /* MotionFX linear acceleration, in its native output frame/units. */
    float ax;
    float ay;
    float az;
} GameAttitude;

typedef enum {
    GAME_WIFI_UNCONFIGURED,
    GAME_WIFI_QUEUE_ERROR,
    GAME_WIFI_INIT,
    GAME_WIFI_JOIN,
    GAME_WIFI_TCP_CONNECT,
    GAME_WIFI_ONLINE,
    GAME_WIFI_SEND_ERROR
} GameWifiStage;

/* Shared queues and status: defined exactly once in main.c. */
extern osMessageQueueId_t imu_sample_queue;
extern osMessageQueueId_t game_events;
extern osMessageQueueId_t game_attitude;

extern volatile GameWifiStage game_wifi_stage;
extern volatile uint32_t game_wifi_dropped_events;

/* HAL peripheral handles initialized by main.c. */
extern I2C_HandleTypeDef hi2c2;
extern UART_HandleTypeDef huart1;

/* Called by the CubeMX-generated StartTask... functions. */
void IMU_TaskRun(void *argument);
void Gesture_TaskRun(void *argument);
void WiFi_TaskRun(void *argument);

#endif /* APP_TASKS_H */
