/**
  ******************************************************************************
  * @file           : imu_task.c
  * @brief          : IMU sampling and MotionFX sensor fusion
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
#include "motion_fx.h"
#include <math.h>
#include <stddef.h>

/* 板上兩顆感測器的 7-bit 位址，左移一位後傳給 STM32 HAL。 */
#define LSM6DSL_ADDR (0x6AU << 1)
#define LIS3MDL_ADDR (0x1EU << 1)
#define SENSOR_I2C_TIMEOUT_MS 10U

static unsigned int RawSensors_Init(void)
{
    uint8_t id = 0;
    uint8_t ctrl3 = 0x44;  /* BDU + register address auto-increment */
    uint8_t accel_config = 0x5C;  /* 208 Hz, +/-8 g */
    uint8_t gyro_config  = 0x5C;  /* 208 Hz, +/-2000 dps */

    if (HAL_I2C_Mem_Read(&hi2c2, LSM6DSL_ADDR, 0x0F,
                         I2C_MEMADD_SIZE_8BIT, &id, 1,
                         SENSOR_I2C_TIMEOUT_MS) != HAL_OK) {
        return 1;
    }
    if (id != 0x6A) {
        return 2;
    }

    if (HAL_I2C_Mem_Write(&hi2c2, LSM6DSL_ADDR, 0x12,
                          I2C_MEMADD_SIZE_8BIT, &ctrl3, 1,
                          SENSOR_I2C_TIMEOUT_MS) != HAL_OK) {
        return 3;
    }
    if (HAL_I2C_Mem_Write(&hi2c2, LSM6DSL_ADDR, 0x10,
                          I2C_MEMADD_SIZE_8BIT, &accel_config, 1,
                          SENSOR_I2C_TIMEOUT_MS) != HAL_OK) {
        return 4;
    }
    if (HAL_I2C_Mem_Write(&hi2c2, LSM6DSL_ADDR, 0x11,
                          I2C_MEMADD_SIZE_8BIT, &gyro_config, 1,
                          SENSOR_I2C_TIMEOUT_MS) != HAL_OK) {
        return 5;
    }

    return 0;
}

static int16_t ReadSigned16LE(const uint8_t bytes[2])
{
    return (int16_t)((uint16_t)bytes[0] | ((uint16_t)bytes[1] << 8));
}

_Alignas(8) static uint8_t motionfx_state[4096];

static void Orientation_Init(void)
{
    __HAL_RCC_CRC_CLK_ENABLE();

    if (MotionFX_GetStateSize() > sizeof motionfx_state) {
        Error_Handler();
    }

    MotionFX_initialize(motionfx_state);

    MFX_knobs_t knobs;
    MotionFX_getKnobs(motionfx_state, &knobs);

    /* Treat the native LSM6DSL axes as X=north, Y=west, Z=up at setup. */
    knobs.acc_orientation[0] = 'n';
    knobs.acc_orientation[1] = 'w';
    knobs.acc_orientation[2] = 'u';
    knobs.acc_orientation[3] = '\0';

    knobs.gyro_orientation[0] = 'n';
    knobs.gyro_orientation[1] = 'w';
    knobs.gyro_orientation[2] = 'u';
    knobs.gyro_orientation[3] = '\0';

    knobs.output_type = MFX_ENGINE_OUTPUT_ENU;
    knobs.modx = 1;
    MotionFX_setKnobs(motionfx_state, &knobs);

    MotionFX_enable_9X(motionfx_state, MFX_ENGINE_DISABLE);
    MotionFX_enable_6X(motionfx_state, MFX_ENGINE_ENABLE);
}

void IMU_TaskRun(void *argument)
{
  (void)argument;
  const unsigned int init_error = RawSensors_Init();

      if (init_error != 0U) {
          char message[] = "LSM6DSL init failed: step 0\r\n";
          message[sizeof message - 4U] = (char)('0' + init_error);

          HAL_UART_Transmit(
              &huart1,
              (uint8_t *)message,
              sizeof message - 1U,
              20U
          );

          if (IMU_STANDALONE) {return;}

          osThreadExit();
      }

      Orientation_Init();

      if (!IMU_STANDALONE && imu_sample_queue == NULL) {
          osThreadExit();
      }

      /* 2. Sampling configuration: 100 Hz */
      const uint32_t tick_hz =
          IMU_STANDALONE ? 1000U : osKernelGetTickFreq();

      const uint32_t period_ticks = tick_hz / 200U;

      uint8_t imu[12];

      MFX_input_t input = {0};
      MFX_output_t output = {0};

      const uint32_t startup_delay = tick_hz / 10U;

      if (IMU_STANDALONE) {
          HAL_Delay(100U);
      } else {
          osDelay(startup_delay);
      }

      uint32_t next = IMU_STANDALONE
          ? HAL_GetTick()
          : osKernelGetTickCount();

      uint32_t previous_ms = HAL_GetTick();



      for (;;) {

          /* 3. Maintain 100 Hz sampling rate */
          next += period_ticks;

          if (IMU_STANDALONE) {

              while ((int32_t)(HAL_GetTick() - next) < 0) {
                  __WFI();
              }

              uint32_t late_ms = HAL_GetTick() - next;
              next += (late_ms / period_ticks) * period_ticks;

          }
          else if (osDelayUntil(next) != osOK) {
              next = osKernelGetTickCount();
              continue;
          }

          /* 4. Read raw IMU data */
          if (HAL_I2C_Mem_Read(
                  &hi2c2,
                  LSM6DSL_ADDR,
                  0x22,
                  I2C_MEMADD_SIZE_8BIT,
                  imu,
                  sizeof imu,
                  SENSOR_I2C_TIMEOUT_MS
              ) != HAL_OK) {
              continue;
          }

          const uint32_t now_ms = HAL_GetTick();

          float dt = (now_ms - previous_ms) * 0.001f;
          previous_ms = now_ms;

          /* 5. Convert raw data into physical units */
          for (unsigned int axis = 0; axis < 3U; ++axis) {
              input.gyro[axis] = ReadSigned16LE(&imu[2U * axis]) * 0.070f;
              input.acc[axis] = ReadSigned16LE(&imu[6U + 2U * axis]) * 0.000244f;
          }

          /* 6. MotionFX Sensor Fusion */
          MotionFX_propagate(
              motionfx_state,
              &output,
              &input,
              &dt
          );

          MotionFX_update(
              motionfx_state,
              &output,
              &input,
              &dt,
              NULL
          );

          /* 7. Extract quaternion */
          OrientationQuaternion current = {
              output.quaternion[0],
              output.quaternion[1],
              output.quaternion[2],
              output.quaternion[3]
          };

          /* 8. Normalize quaternion */
          float norm2 =
              current.x * current.x +
              current.y * current.y +
              current.z * current.z +
              current.w * current.w;

          if (!(norm2 > 0.5f && norm2 < 1.5f)) {
              continue;
          }

          float scale = 1.0f / sqrtf(norm2);
          current.x *= scale;
          current.y *= scale;
          current.z *= scale;
          current.w *= scale;

          /* 9. Send processed data to GestureTask */
          if (!IMU_STANDALONE) {
        	  IMUSample sample = {
        	      .time_ms = now_ms,
        	      .dt = dt,

        	      .qx = current.x,
        	      .qy = current.y,
        	      .qz = current.z,
        	      .qw = current.w
        	  };

              for (unsigned int axis = 0; axis < 3U; ++axis) {
                  sample.gyro_dps[axis] = input.gyro[axis];
                  sample.linear_acceleration[axis] = output.linear_acceleration[axis];
              }

              if (osMessageQueuePut(
                      imu_sample_queue,
                      &sample,
                      0U,
                      0U
                  ) != osOK) {

                  /* Queue full: drop this sample */
              }
          }
        /* 印出每個時間、偵測到的資訊
        if (length > 0 && (size_t)length < sizeof line) {
            HAL_UART_Transmit(&huart1, (uint8_t *)line, (uint16_t)length, 6U);
        }*/
    }
}
