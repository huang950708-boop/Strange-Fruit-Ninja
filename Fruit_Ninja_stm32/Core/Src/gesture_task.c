/**
  ******************************************************************************
  * @file           : gesture_task.c
  * @brief          : Reference calibration, button input and attitude publication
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
#include <stdbool.h>
#include <stddef.h>

/* External 3-pin button modules on Arduino D2 (PD14) and D3 (PB0).
 * These defaults assume the module signal is HIGH while pressed.
 * Change either level to GPIO_PIN_RESET if that module is active-low.
 */
#define BUTTON_SPACE_ACTIVE_LEVEL    GPIO_PIN_SET
#define BUTTON_ESC_ACTIVE_LEVEL      GPIO_PIN_SET
#define BUTTON_DEBOUNCE_MS           30U

typedef struct {
    bool candidate_pressed;
    bool stable_pressed;
    uint32_t candidate_since_ms;
} ButtonDebouncer;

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

/* Non-blocking publication; WiFiTask is the only task that sends TCP data. */
static void QueueButtonEvent(uint32_t time_ms, const char *value)
{
    if (game_events == NULL || game_wifi_stage != GAME_WIFI_ONLINE) {
        return;
    }

    GameEvent event = {
        .time_ms = time_ms,
        .value = value
    };

    if (osMessageQueuePut(game_events, &event, 0U, 0U) != osOK) {
        ++game_wifi_dropped_events;
    }
}

/* Read and debounce one external button. Publish only on a stable press edge. */
static void UpdateButton(ButtonDebouncer *button,
                         GPIO_TypeDef *port,
                         uint16_t pin,
                         GPIO_PinState active_level,
                         uint32_t now_ms,
                         const char *event_value)
{
    const bool sampled_pressed =
        (HAL_GPIO_ReadPin(port, pin) == active_level);

    if (sampled_pressed != button->candidate_pressed) {
        button->candidate_pressed = sampled_pressed;
        button->candidate_since_ms = now_ms;
    }

    if (button->candidate_pressed != button->stable_pressed &&
        (now_ms - button->candidate_since_ms) >= BUTTON_DEBOUNCE_MS) {
        button->stable_pressed = button->candidate_pressed;

        /* Send only on press; release is intentionally ignored. */
        if (button->stable_pressed) {
            QueueButtonEvent(now_ms, event_value);
        }
    }
}

static ButtonDebouncer InitButtonDebouncer(GPIO_TypeDef *port,
                                            uint16_t pin,
                                            GPIO_PinState active_level,
                                            uint32_t now_ms)
{
    const bool initially_pressed =
        (HAL_GPIO_ReadPin(port, pin) == active_level);

    return (ButtonDebouncer){
        .candidate_pressed = initially_pressed,
        .stable_pressed = initially_pressed,
        .candidate_since_ms = now_ms
    };
}

void Gesture_TaskRun(void *argument)
{
    (void)argument;

    if (imu_sample_queue == NULL) {
        osThreadExit();
        return;
    }

    OrientationQuaternion reference = {0};
    bool reference_valid = false;

    /* D2=SPACE, D3=ESC. The on-board USER button remains unused. */
    const uint32_t button_init_ms = HAL_GetTick();
    ButtonDebouncer space_button = InitButtonDebouncer(
        BTN_SPACE_GPIO_Port, BTN_SPACE_Pin,
        BUTTON_SPACE_ACTIVE_LEVEL, button_init_ms);
    ButtonDebouncer esc_button = InitButtonDebouncer(
        BTN_ESC_GPIO_Port, BTN_ESC_Pin,
        BUTTON_ESC_ACTIVE_LEVEL, button_init_ms);

    uint32_t att_divider = 0U;

    for (;;) {
        IMUSample sample;
        if (osMessageQueueGet(imu_sample_queue, &sample, NULL, osWaitForever) != osOK) {
            continue;
        }

        const uint32_t now_ms = sample.time_ms;

        /* Independent debounce and press-edge events. */
        UpdateButton(&space_button, BTN_SPACE_GPIO_Port, BTN_SPACE_Pin,
                     BUTTON_SPACE_ACTIVE_LEVEL, now_ms, "SPACE");
        UpdateButton(&esc_button, BTN_ESC_GPIO_Port, BTN_ESC_Pin,
                     BUTTON_ESC_ACTIVE_LEVEL, now_ms, "ESC");

        /* Capture the startup reference once; PC-side recentering is separate. */
        const OrientationQuaternion current = {
            .x = sample.qx,
            .y = sample.qy,
            .z = sample.qz,
            .w = sample.qw
        };

        if (!reference_valid) {
            reference = current;
            reference_valid = true;
        }

        /* Preserve the existing one-in-two publication rate.
           Only the PC decides how the motion affects the game. */
        if (++att_divider >= 2U) {
            att_divider = 0U;
            if (game_attitude == NULL || game_wifi_stage != GAME_WIFI_ONLINE) {
                continue;
            }

            const OrientationQuaternion q = RelativeOrientation(reference, current);
            const GameAttitude attitude = {
                .time_ms = now_ms,
                .x = q.x,
                .y = q.y,
                .z = q.z,
                .w = q.w,
                .ax = sample.linear_acceleration[0],
                .ay = sample.linear_acceleration[1],
                .az = sample.linear_acceleration[2]
            };

            /* Single-entry queue: keep only the newest attitude. */
            GameAttitude old_attitude;
            (void)osMessageQueueGet(game_attitude, &old_attitude, NULL, 0U);
            (void)osMessageQueuePut(game_attitude, &attitude, 0U, 0U);
        }
    }
}
