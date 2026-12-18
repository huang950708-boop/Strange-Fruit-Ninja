/**
  ******************************************************************************
  * @file           : gesture_task.c
  * @brief          : Reference calibration and swing detection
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
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>

/* Swing tuning. Linear acceleration is in g, with gravity removed by MotionFX. */
#define SWING_GYRO_START_DPS       200.0f
#define SWING_GYRO_STOP_DPS         60.0f
#define SWING_LINEAR_START_G         0.85f
#define SWING_LINEAR_STOP_G          0.25f
#define SWING_START_SAMPLES          7U
#define SWING_STOP_SAMPLES           10U
#define SWING_MIN_ACTIVE_MS         100U
#define SWING_TIMEOUT_MS           700U
#define SWING_COOLDOWN_MS          300U
#define SWING_MAX_SAMPLE_GAP_MS     40U
#define SWING_LINEAR_FILTER_MS      20.0f
#define SWING_LINEAR_LAUNCH_MS      80U
#define SWING_MIN_LAUNCH_G_S         0.040f
#define SWING_MIN_TIP_SWEEP          0.30f

static OrientationQuaternion RelativeOrientation(OrientationQuaternion reference,
                                                 OrientationQuaternion current)
{
    /* Conjugate(reference) * current, for unit quaternions. */
    return (OrientationQuaternion){
        .x = reference.w * current.x - reference.x * current.w
             - reference.y * current.z + reference.z * current.y,
        .y = reference.w * current.y + reference.x * current.z
             - reference.y * current.w - reference.z * current.x,
        .z = reference.w * current.z - reference.x * current.y
             + reference.y * current.x - reference.z * current.w,
        .w = reference.w * current.w + reference.x * current.x
             + reference.y * current.y + reference.z * current.z
    };
}

typedef enum {
    SWING_WAITING,
    SWING_ACTIVE,
    SWING_COOLDOWN
} SwingPhase;

typedef struct {
    SwingPhase phase;
    unsigned int fast_samples, quiet_samples;
    uint32_t start_ms, last_active_ms, cooldown_ms;
    float start_left, start_up;
    float peak_left, peak_up, peak_distance_squared;
    float launch_left, launch_up;
} SwingDetector;

static const char *UpdateSwing(SwingDetector *swing, OrientationQuaternion q,
                               float speed_squared, float linear_left,
                               float linear_up, uint32_t sample_ms, uint32_t now_ms)
{
    float linear_squared = linear_left * linear_left + linear_up * linear_up;
    bool fast = speed_squared >= SWING_GYRO_START_DPS * SWING_GYRO_START_DPS ||
                linear_squared >= SWING_LINEAR_START_G * SWING_LINEAR_START_G;
    bool quiet = speed_squared < SWING_GYRO_STOP_DPS * SWING_GYRO_STOP_DPS &&
                 linear_squared < SWING_LINEAR_STOP_G * SWING_LINEAR_STOP_G;

    if (swing->phase == SWING_COOLDOWN) {
        if (now_ms - swing->cooldown_ms >= SWING_COOLDOWN_MS && quiet) {
            *swing = (SwingDetector){0};
        }
        return NULL;
    }

    /* The blade follows board +X. In the calibrated frame +Y is left and +Z is up. */
    float left = 2.0f * (q.x * q.y + q.w * q.z);
    float up = 2.0f * (q.x * q.z - q.w * q.y);

    if (swing->phase == SWING_WAITING) {
        if (!fast) {
            swing->fast_samples = 0U;
            return NULL;
        }
        if (swing->fast_samples++ == 0U) {
            swing->start_ms = now_ms;
            swing->start_left = left;
            swing->start_up = up;
            swing->peak_distance_squared = 0.0f;
            swing->launch_left = 0.0f;
            swing->launch_up = 0.0f;
        }
        if (swing->fast_samples == SWING_START_SAMPLES) {
            swing->phase = SWING_ACTIVE;
        }
    }

    float delta_left = left - swing->start_left;
    float delta_up = up - swing->start_up;
    float distance_squared = delta_left * delta_left + delta_up * delta_up;
    if (distance_squared > swing->peak_distance_squared) {
        swing->peak_distance_squared = distance_squared;
        swing->peak_left = delta_left;
        swing->peak_up = delta_up;
    }

    /* Integrate the launch only, so braking late in the swing cannot cancel it. */
    if (now_ms - swing->start_ms < SWING_LINEAR_LAUNCH_MS) {
        float sample_seconds = 0.001f * sample_ms;
        swing->launch_left += linear_left * sample_seconds;
        swing->launch_up += linear_up * sample_seconds;
    }

    if (!quiet) {
        swing->last_active_ms = now_ms;
        swing->quiet_samples = 0U;
    } else {
        ++swing->quiet_samples;
    }

    if (swing->phase != SWING_ACTIVE) {
        return NULL;
    }

    bool timed_out = now_ms - swing->start_ms >= SWING_TIMEOUT_MS;
    if (!timed_out && swing->quiet_samples < SWING_STOP_SAMPLES) {
        return NULL;
    }
    swing->phase = SWING_COOLDOWN;
    swing->cooldown_ms = now_ms;

    if (timed_out || swing->last_active_ms - swing->start_ms < SWING_MIN_ACTIVE_MS) {
        return NULL;
    }

    float direction_left = swing->peak_left;
    float direction_up = swing->peak_up;
    if (swing->peak_distance_squared < SWING_MIN_TIP_SWEEP * SWING_MIN_TIP_SWEEP) {
        direction_left = swing->launch_left;
        direction_up = swing->launch_up;
        float launch_squared = direction_left * direction_left + direction_up * direction_up;
        if (launch_squared < SWING_MIN_LAUNCH_G_S * SWING_MIN_LAUNCH_G_S) {
            return NULL;
        }
    }

    if (fabsf(direction_left) > fabsf(direction_up)) {
        return direction_left > 0.0f ? "LEFT" : "RIGHT";
    }
    return direction_up > 0.0f ? "UP" : "DOWN";
}

/* Non-blocking publication; WiFiTask is the only task that sends TCP data. */
static void QueueGameEvent(GameEventType type, uint32_t time_ms, const char *value)
{
    if (game_events == NULL || game_wifi_stage != GAME_WIFI_ONLINE) {
        return;
    }

    GameEvent event = {
        .time_ms = time_ms,
        .type = type,
        .value = value
    };

    if (osMessageQueuePut(game_events, &event, 0U, 0U) != osOK) {
        ++game_wifi_dropped_events;
    }
}

void Gesture_TaskRun(void *argument)
{
    (void)argument;

    if (imu_sample_queue == NULL) {
        osThreadExit();
    }

    /* 1. Gesture state initialization */

    OrientationQuaternion reference = {0};
    bool reference_valid = false;

    SwingDetector swing = {0};

    uint32_t last_swing_sample_ms = 0U;

    float filtered_linear_left = 0.0f;
    float filtered_linear_up = 0.0f;

    bool button_candidate = false;
    bool button_pressed = false;

    uint32_t button_changed_ms = HAL_GetTick();

    uint32_t att_divider = 0U;

    char line[64];

  /* Infinite loop */
  for(;;)
  {
	  /* 2. Wait for IMU data */
       IMUSample sample;

       if (osMessageQueueGet(
               imu_sample_queue,
               &sample,
               NULL,
               osWaitForever
           ) != osOK) {
           continue;
       }

       const uint32_t now_ms = sample.time_ms;
       OrientationQuaternion current = {
           .x = sample.qx,
           .y = sample.qy,
           .z = sample.qz,
           .w = sample.qw
       };
       /* 3. Button debouncing; initial reference is captured only once. */

       bool button_sample =
           HAL_GPIO_ReadPin(
               BUTTON_EXTI13_GPIO_Port,
               BUTTON_EXTI13_Pin
           ) == GPIO_PIN_RESET;

       const bool capture_reference = !reference_valid;

       if (button_sample != button_candidate) {
           button_candidate = button_sample;
           button_changed_ms = now_ms;
       }

       if (button_candidate != button_pressed &&
           now_ms - button_changed_ms >= 30U) {
           button_pressed = button_candidate;

           /* USER button is a game input only; the PC decides its purpose. */
           if (button_pressed) {
               QueueGameEvent(GAME_EVENT_BUTTON, now_ms, "SPACE");
           }
       }

       if (capture_reference) {
           reference = current;
           reference_valid = true;
       }

       /* 4. Calculate relative orientation */

       OrientationQuaternion q = RelativeOrientation(reference, current);

       uint32_t swing_sample_ms = now_ms - last_swing_sample_ms;

       if (capture_reference ||
           swing_sample_ms > SWING_MAX_SAMPLE_GAP_MS) {
           swing = (SwingDetector){
               .phase = SWING_COOLDOWN,
               .cooldown_ms = now_ms
           };

           filtered_linear_left = 0.0f;
           filtered_linear_up = 0.0f;
           swing_sample_ms = 0U;
       }

       last_swing_sample_ms = now_ms;

       /* 5. Transform linear acceleration */

       const float *acc = sample.linear_acceleration;
       float left =
           2.0f * (q.x * q.y + q.w * q.z) * acc[0]
           + (1.0f - 2.0f * (q.x * q.x + q.z * q.z)) * acc[1]
           + 2.0f * (q.y * q.z - q.w * q.x) * acc[2];

       float up =
           2.0f * (q.x * q.z - q.w * q.y) * acc[0]
           + 2.0f * (q.y * q.z + q.w * q.x) * acc[1]
           + (1.0f - 2.0f * (q.x * q.x + q.y * q.y)) * acc[2];

       /* 6. Low-pass filtering */
       if (isfinite(left) && isfinite(up)) {

           float alpha =
               (float)swing_sample_ms /
               (SWING_LINEAR_FILTER_MS + swing_sample_ms);

           filtered_linear_left +=
               alpha * (left - filtered_linear_left);

           filtered_linear_up +=
               alpha * (up - filtered_linear_up);

       } else {

           filtered_linear_left = 0.0f;
           filtered_linear_up = 0.0f;
       }

       /* 7. Calculate angular velocity magnitude */

       float speed_squared =
           sample.gyro_dps[0] * sample.gyro_dps[0] +
           sample.gyro_dps[1] * sample.gyro_dps[1] +
           sample.gyro_dps[2] * sample.gyro_dps[2];

       /* 8. Swing detection */

       const char *direction = UpdateSwing(
           &swing,
           q,
           speed_squared,
           filtered_linear_left,
           filtered_linear_up,
           swing_sample_ms,
           now_ms
       );

       /* 9. Send completed swing event */

       if (direction != NULL) {
           QueueGameEvent(GAME_EVENT_SWING, now_ms, direction);

           /* UART debug output */
           int event_length = snprintf(
               line,
               sizeof line,
               "# SWING,%lu,%s\r\n",
               (unsigned long)now_ms,
               direction
           );

           if (event_length > 0 &&
               (size_t)event_length < sizeof line) {
               HAL_UART_Transmit(
                   &huart1,
                   (uint8_t *)line,
                   (uint16_t)event_length,
                   6U
               );
           }
       }

       /* 10. Send continuous attitude to WiFiTask */

       if (++att_divider >= 2U) {

           att_divider = 0U;
           if (game_attitude != NULL &&
               game_wifi_stage == GAME_WIFI_ONLINE) {

               uint8_t slashing_now =
                   (swing.phase == SWING_ACTIVE ||
                    speed_squared >=
                    (SWING_GYRO_START_DPS *
                     SWING_GYRO_START_DPS)) ? 1U : 0U;

               GameAttitude attitude = {
                   .time_ms = now_ms,
                   .x = q.x,
                   .y = q.y,
                   .z = q.z,
                   .w = q.w,
                   .is_slashing = slashing_now,
                   .ax = sample.linear_acceleration[0],
                   .ay = sample.linear_acceleration[1],
                   .az = sample.linear_acceleration[2]
               };

               GameAttitude old_attitude;

               /* Keep only the latest attitude */
               (void)osMessageQueueGet(
                   game_attitude,
                   &old_attitude,
                   NULL,
                   0U
               );

               (void)osMessageQueuePut(
                   game_attitude,
                   &attitude,
                   0U,
                   0U
               );
           }
      }
  }
}
