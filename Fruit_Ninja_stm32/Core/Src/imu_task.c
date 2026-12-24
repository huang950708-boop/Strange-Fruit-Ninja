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
#include <stdbool.h>
#include <string.h>

/* 板上兩顆感測器的 7-bit 位址，左移一位後傳給 STM32 HAL。 */
#define LSM6DSL_ADDR (0x6AU << 1)
#define LIS3MDL_ADDR (0x1EU << 1)
#define SENSOR_I2C_TIMEOUT_MS 10U

/* Keep the board still at power-up. Do not average genuine swing motion. */
#define GYRO_CAL_STILL_MS       2000U
#define GYRO_CAL_TIMEOUT_MS     10000U
#define GYRO_CAL_MIN_SAMPLES    200U
#define GYRO_CAL_MAX_RATE_DPS   6.0f
#define GYRO_CAL_RATE_DELTA_DPS 0.8f
#define GYRO_CAL_ACCEL_DELTA_G  0.05f

typedef struct {
    uint32_t start_ms;
    unsigned int count;
    float gyro_ref[3];
    float acc_ref[3];
    float sum[3];
} GyroBootCalibration;

static float NormSquared3(const float a[3])
{
    return a[0] * a[0] + a[1] * a[1] + a[2] * a[2];
}

static bool GyroCalSample(GyroBootCalibration *cal, const MFX_input_t *input,
                          uint32_t now_ms, float bias[3])
{
    const float acc_norm2 = NormSquared3(input->acc);
    if (!(acc_norm2 >= 0.81f && acc_norm2 <= 1.21f) ||
        !(NormSquared3(input->gyro) <=
          GYRO_CAL_MAX_RATE_DPS * GYRO_CAL_MAX_RATE_DPS)) {
        cal->count = 0U;
        return false;
    }

    if (cal->count != 0U) {
        float dg[3], da[3];
        for (unsigned int i = 0; i < 3U; ++i) {
            dg[i] = input->gyro[i] - cal->gyro_ref[i];
            da[i] = input->acc[i] - cal->acc_ref[i];
        }
        if (NormSquared3(dg) > GYRO_CAL_RATE_DELTA_DPS * GYRO_CAL_RATE_DELTA_DPS ||
            NormSquared3(da) > GYRO_CAL_ACCEL_DELTA_G * GYRO_CAL_ACCEL_DELTA_G) {
            cal->count = 0U;
        }
    }

    if (cal->count == 0U) {
        cal->start_ms = now_ms;
        for (unsigned int i = 0; i < 3U; ++i) {
            cal->gyro_ref[i] = input->gyro[i];
            cal->acc_ref[i] = input->acc[i];
            cal->sum[i] = 0.0f;
        }
    }

    for (unsigned int i = 0; i < 3U; ++i) {
        cal->sum[i] += input->gyro[i];
    }
    ++cal->count;

    if ((uint32_t)(now_ms - cal->start_ms) < GYRO_CAL_STILL_MS ||
        cal->count < GYRO_CAL_MIN_SAMPLES) {
        return false;
    }
    for (unsigned int i = 0; i < 3U; ++i) {
        bias[i] = cal->sum[i] / (float)cal->count;
    }
    return true;
}

static void ImuLog(const char *message)
{
    (void)HAL_UART_Transmit(&huart1, (uint8_t *)message,
                            (uint16_t)strlen(message), 100U);
}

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

/*
 * Hybrid heading stabilization. MotionFX remains in 6X mode for low-latency
 * motion. A calibrated magnetometer only corrects slow world-Z (yaw) drift.
 * All magnetic values are in microtesla, angles in radians.
 */
#define MAG_POLL_MS                 20U
#define MAG_I2C_TIMEOUT_MS           3U
#define MAG_CAL_SAMPLES             40U
#define MAG_CAL_MIN_INTERVAL_MS     50U
#define MAG_CAL_WINDOW_MS        60000U
#define MAG_CAL_MIN_QDOT         0.99452f /* 12 degrees between poses */
#define MAG_CAL_MAX_RATE_DPS       180.0f
#define MAG_FIT_MAX_RMS_RATIO        0.15f
#define MAG_FIT_MIN_MARGIN           0.07f
#define MAG_MIN_FIELD_UT            15.0f
#define MAG_MAX_FIELD_UT           100.0f
#define MAG_MIN_HORIZONTAL_UT        8.0f
#define MAG_FIELD_REL_TOL            0.25f
#define MAG_INCLINATION_TOL          0.20f
#define MAG_CORR_MAX_RATE_DPS       90.0f
#define MAG_CORR_TAU_S               2.0f
#define MAG_CORR_LIMIT_RAD_S         0.0436332f /* 2.5 degrees/sec */
#define MAG_MAX_INNOVATION_RAD       0.7853982f /* 45 degrees */
#define MAG_MAX_ERROR_STEP_RAD       0.1396263f /* 8 degrees */
#define MAG_CONFIRM_SAMPLES           4U
#define MAG_PI                       3.14159265358979323846f

typedef struct {
    OrientationQuaternion q;
    float raw[3];
} MagCalSample;

typedef struct {
    MagCalSample sample[MAG_CAL_SAMPLES];
    unsigned int count;
    uint32_t cal_start_ms, last_capture_ms;
    unsigned int candidate;
    float normal[6][6];
    float best_score, next_score;
    int map[3];
    float bias[3];
    float field_norm, inclination;
    bool calibrated, heading_ready;
    float ref_heading, yaw_offset, last_error;
    unsigned int valid_run;
    uint32_t previous_mag_ms;
} MagYawState;

static MagYawState mag_yaw;

static float WrapAngle(float a)
{
    while (a > MAG_PI) a -= 2.0f * MAG_PI;
    while (a < -MAG_PI) a += 2.0f * MAG_PI;
    return a;
}

static float ClampF(float x, float lo, float hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

static void RotationMatrix(const OrientationQuaternion *q, float r[3][3])
{
    const float x=q->x, y=q->y, z=q->z, w=q->w;
    r[0][0] = 1.0f - 2.0f*(y*y + z*z);
    r[0][1] = 2.0f*(x*y - w*z);
    r[0][2] = 2.0f*(x*z + w*y);
    r[1][0] = 2.0f*(x*y + w*z);
    r[1][1] = 1.0f - 2.0f*(x*x + z*z);
    r[1][2] = 2.0f*(y*z - w*x);
    r[2][0] = 2.0f*(x*z - w*y);
    r[2][1] = 2.0f*(y*z + w*x);
    r[2][2] = 1.0f - 2.0f*(x*x + y*y);
}

static void RotateVector(const float r[3][3], const float v[3], float out[3])
{
    for (unsigned int i=0; i<3U; ++i)
        out[i]=r[i][0]*v[0]+r[i][1]*v[1]+r[i][2]*v[2];
}

/* There are 24 proper signed permutations. A global sign inversion of the
 * field is immaterial because the reference is relative, not magnetic north.
 * Find the mounting axes instead of assuming the sensors have identical axes.
 */
static void CandidateMap(unsigned int index, int map[3])
{
    static const int perm[6][3] = {
        {1,2,3}, {1,3,2}, {2,1,3}, {2,3,1}, {3,1,2}, {3,2,1}
    };
    static const int parity[6] = {1,-1,-1,1,1,-1};
    const unsigned int p=index/4U, bits=index%4U;
    const int sign0=(bits & 1U) ? -1 : 1;
    const int sign1=(bits & 2U) ? -1 : 1;
    map[0]=sign0*perm[p][0];
    map[1]=sign1*perm[p][1];
    map[2]=parity[p]*sign0*sign1*perm[p][2];
}

static void MapMag(const int map[3], const float raw[3], float body[3])
{
    for (unsigned int i=0; i<3U; ++i) {
        const int a=map[i];
        body[i]=a>0 ? raw[a-1] : -raw[-a-1];
    }
}

/* Least-squares model: R_i * mapped_m_i = h + R_i * b.
 * h is the constant world magnetic field, b the body-frame hard-iron offset.
 * The same 6x6 normal matrix can be used for all mounting candidates.
 */
static void PrepareMagFit(MagYawState *s)
{
    memset(s->normal,0,sizeof s->normal);
    for (unsigned int k=0; k<3U; ++k) {
        s->normal[k][k]=(float)s->count;
        s->normal[k+3U][k+3U]=(float)s->count;
    }
    for (unsigned int n=0; n<s->count; ++n) {
        float r[3][3];
        RotationMatrix(&s->sample[n].q,r);
        for (unsigned int i=0; i<3U; ++i)
            for (unsigned int j=0; j<3U; ++j) {
                s->normal[i][j+3U]+=r[i][j];
                s->normal[j+3U][i]+=r[i][j];
            }
    }
    s->candidate=0U;
    s->best_score=1000.0f;
    s->next_score=1000.0f;
}

static bool SolveMagFit(const float normal[6][6], const float rhs[6],
                        float solution[6])
{
    float a[6][7];
    for (unsigned int i=0;i<6U;++i) {
        for (unsigned int j=0;j<6U;++j) a[i][j]=normal[i][j];
        a[i][6]=rhs[i];
    }
    for (unsigned int k=0;k<6U;++k) {
        unsigned int pivot=k;
        for (unsigned int i=k+1U;i<6U;++i)
            if (fabsf(a[i][k])>fabsf(a[pivot][k])) pivot=i;
        /* Reject poorly excited calibration (e.g. turns about one axis). */
        if (fabsf(a[pivot][k]) < normal[0][0]*0.035f) return false;
        if (pivot!=k)
            for (unsigned int j=k;j<7U;++j) {
                float t=a[k][j]; a[k][j]=a[pivot][j]; a[pivot][j]=t;
            }
        float diag=a[k][k];
        for (unsigned int j=k;j<7U;++j) a[k][j]/=diag;
        for (unsigned int i=0;i<6U;++i) {
            if (i==k) continue;
            float factor=a[i][k];
            for (unsigned int j=k;j<7U;++j) a[i][j]-=factor*a[k][j];
        }
    }
    for (unsigned int i=0;i<6U;++i) solution[i]=a[i][6];
    return true;
}

static void FitOneCandidate(MagYawState *s)
{
    int map[3];
    float rhs[6]={0}, fit[6], residual=0.0f;
    CandidateMap(s->candidate,map);
    for (unsigned int n=0;n<s->count;++n) {
        float r[3][3], body[3], world[3];
        RotationMatrix(&s->sample[n].q,r);
        MapMag(map,s->sample[n].raw,body);
        RotateVector(r,body,world);
        for (unsigned int i=0;i<3U;++i) {
            rhs[i]+=world[i];
            rhs[i+3U]+=body[i]; /* R_i^T * (R_i * body) */
        }
    }
    if (!SolveMagFit(s->normal,rhs,fit)) return;
    const float norm=sqrtf(NormSquared3(fit));
    const float horizontal=hypotf(fit[0],fit[1]);
    if (!(norm>=MAG_MIN_FIELD_UT && norm<=MAG_MAX_FIELD_UT &&
          horizontal>=MAG_MIN_HORIZONTAL_UT &&
          NormSquared3(&fit[3])<=200.0f*200.0f)) return;
    for (unsigned int n=0;n<s->count;++n) {
        float r[3][3], body[3], world[3];
        RotationMatrix(&s->sample[n].q,r);
        MapMag(map,s->sample[n].raw,body);
        for (unsigned int i=0;i<3U;++i) body[i]-=fit[i+3U];
        RotateVector(r,body,world);
        for (unsigned int i=0;i<3U;++i) {
            float d=world[i]-fit[i];
            residual+=d*d;
        }
    }
    const float score=sqrtf(residual/(float)s->count)/norm;
    if (score<s->best_score) {
        s->next_score=s->best_score;
        s->best_score=score;
        memcpy(s->map,map,sizeof map);
        memcpy(s->bias,&fit[3],sizeof s->bias);
        s->field_norm=norm;
        s->inclination=fit[2]/norm;
    } else if (score<s->next_score) {
        s->next_score=score;
    }
}

static bool MagFitAccepted(const MagYawState *s)
{
    return s->best_score<MAG_FIT_MAX_RMS_RATIO &&
           s->next_score-s->best_score>MAG_FIT_MIN_MARGIN;
}

static bool CaptureMagPose(MagYawState *s, const OrientationQuaternion *q,
                           const float raw[3], uint32_t now_ms)
{
    if (s->count && (uint32_t)(now_ms-s->last_capture_ms)<MAG_CAL_MIN_INTERVAL_MS)
        return false;
    for (unsigned int i=0;i<s->count;++i) {
        const OrientationQuaternion *p=&s->sample[i].q;
        float dot=q->x*p->x+q->y*p->y+q->z*p->z+q->w*p->w;
        if (fabsf(dot)>MAG_CAL_MIN_QDOT) return false;
    }
    if (!s->count) s->cal_start_ms=now_ms;
    s->sample[s->count].q=*q;
    memcpy(s->sample[s->count].raw,raw,sizeof s->sample[0].raw);
    s->last_capture_ms=now_ms;
    ++s->count;
    return true;
}

/* Returns true only for a trusted, non-violent magnetic update.
 * Never move the screen's center, never snap orientation, and never feed a
 * distorted magnetic observation into the fast 6X MotionFX state.
 */
static bool MagHeadingUpdate(MagYawState *s, const OrientationQuaternion *q,
                             const float raw[3], const MFX_input_t *input,
                             uint32_t now_ms)
{
    float elapsed=(uint32_t)(now_ms-s->previous_mag_ms)*0.001f;
    s->previous_mag_ms=now_ms;
    elapsed=ClampF(elapsed,0.0f,0.05f);

    const float a2=NormSquared3(input->acc);
    if (!(a2>=0.81f && a2<=1.21f &&
          NormSquared3(input->gyro)<=MAG_CORR_MAX_RATE_DPS*MAG_CORR_MAX_RATE_DPS)) {
        s->valid_run=0U;
        return false;
    }
    float r[3][3], body[3], world[3];
    MapMag(s->map,raw,body);
    for (unsigned int i=0;i<3U;++i) body[i]-=s->bias[i];
    const float norm=sqrtf(NormSquared3(body));
    if (!(norm>=s->field_norm*(1.0f-MAG_FIELD_REL_TOL) &&
          norm<=s->field_norm*(1.0f+MAG_FIELD_REL_TOL))) {
        s->valid_run=0U;
        return false;
    }
    RotationMatrix(q,r);
    RotateVector(r,body,world);
    if (!(hypotf(world[0],world[1])>=MAG_MIN_HORIZONTAL_UT &&
          fabsf(world[2]/norm-s->inclination)<=MAG_INCLINATION_TOL)) {
        s->valid_run=0U;
        return false;
    }
    const float heading=atan2f(world[1],world[0]);

    if (!s->heading_ready) {
        /* Require several consistent readings before latching. */
        if (s->valid_run && fabsf(WrapAngle(heading-s->last_error))>
                            MAG_MAX_ERROR_STEP_RAD) s->valid_run=0U;
        s->last_error=heading;
        if (++s->valid_run<MAG_CONFIRM_SAMPLES) return false;
        s->ref_heading=WrapAngle(heading+s->yaw_offset);
        s->heading_ready=true;
        s->valid_run=0U;
        return true; /* latching the reference does not change output */
    }
    const float error=WrapAngle(s->ref_heading-heading-s->yaw_offset);
    if (fabsf(error)>MAG_MAX_INNOVATION_RAD) {
        s->valid_run=0U;
        return false;
    }
    if (s->valid_run && fabsf(WrapAngle(error-s->last_error))>
                        MAG_MAX_ERROR_STEP_RAD) s->valid_run=0U;
    s->last_error=error;
    if (s->valid_run<MAG_CONFIRM_SAMPLES) ++s->valid_run;
    if (s->valid_run<MAG_CONFIRM_SAMPLES) return false;
    const float rate=ClampF(error/MAG_CORR_TAU_S,
                           -MAG_CORR_LIMIT_RAD_S,MAG_CORR_LIMIT_RAD_S);
    s->yaw_offset=WrapAngle(s->yaw_offset+rate*elapsed);
    return true;
}

/* Left quaternion multiplication by a rotation about world +Z. The result
 * retains 6X roll/pitch and barrel-roll independence used by the Python game.
 */
static OrientationQuaternion ApplyYawOffset(OrientationQuaternion q, float yaw)
{
    const float c=cosf(0.5f*yaw), z=sinf(0.5f*yaw);
    OrientationQuaternion result={
        c*q.x-z*q.y, c*q.y+z*q.x, c*q.z+z*q.w, c*q.w-z*q.z
    };
    return result;
}

static bool LIS3MDL_Write(uint8_t reg, uint8_t value)
{
    return HAL_I2C_Mem_Write(&hi2c2,LIS3MDL_ADDR,reg,I2C_MEMADD_SIZE_8BIT,
                            &value,1U,MAG_I2C_TIMEOUT_MS)==HAL_OK;
}

static bool LIS3MDL_Init(void)
{
    uint8_t id=0U;
    if (HAL_I2C_Mem_Read(&hi2c2,LIS3MDL_ADDR,0x0FU,I2C_MEMADD_SIZE_8BIT,
                         &id,1U,MAG_I2C_TIMEOUT_MS)!=HAL_OK || id!=0x3DU)
        return false;
    return LIS3MDL_Write(0x22U,0x03U) && /* power down while configuring */
           LIS3MDL_Write(0x20U,0x7CU) && /* XY ultra-high performance, 80 Hz */
           LIS3MDL_Write(0x21U,0x00U) && /* +/-4 gauss */
           LIS3MDL_Write(0x23U,0x0CU) && /* Z ultra-high performance */
           LIS3MDL_Write(0x24U,0x40U) && /* block data update */
           LIS3MDL_Write(0x22U,0x00U);   /* continuous conversion */
}

static bool LIS3MDL_Read(float raw[3])
{
    uint8_t status, bytes[6];
    if (HAL_I2C_Mem_Read(&hi2c2,LIS3MDL_ADDR,0x27U,I2C_MEMADD_SIZE_8BIT,
                         &status,1U,MAG_I2C_TIMEOUT_MS)!=HAL_OK ||
        !(status&0x08U))
        return false;
    if (HAL_I2C_Mem_Read(&hi2c2,LIS3MDL_ADDR,0x28U|0x80U,I2C_MEMADD_SIZE_8BIT,
                         bytes,sizeof bytes,MAG_I2C_TIMEOUT_MS)!=HAL_OK)
        return false;
    for (unsigned int i=0;i<3U;++i) {
        int16_t x=ReadSigned16LE(&bytes[2U*i]);
        if (x<=-32760 || x>=32760) return false;
        raw[i]=0.014f*(float)x; /* BSP: 0.14 mGauss/LSB = 0.014 uT/LSB */
    }
    return true;
}

static void MagObserve(MagYawState *s, const OrientationQuaternion *q,
                       const float raw[3], const MFX_input_t *input,
                       uint32_t now_ms)
{
    if (s->calibrated) {
        bool had_reference=s->heading_ready;
        (void)MagHeadingUpdate(s,q,raw,input,now_ms);
        if (!had_reference && s->heading_ready)
            ImuLog("[MAG] Heading correction active; aim at screen and recenter\r\n");
        return;
    }

    if (s->count==MAG_CAL_SAMPLES) {
        /* One candidate per magnetometer sample, not 24 in one IMU period. */
        FitOneCandidate(s);
        ++s->candidate;
        if (s->candidate==24U) {
            if (MagFitAccepted(s)) {
                s->calibrated=true;
                s->valid_run=0U;
                ImuLog("[MAG] Calibration accepted; hold controller still\r\n");
            } else {
                s->count=0U;
                ImuLog("[MAG] Poor calibration; rotate around all three axes again\r\n");
            }
        }
        return;
    }

    if (s->count && (uint32_t)(now_ms-s->cal_start_ms)>MAG_CAL_WINDOW_MS) {
        s->count=0U;
        ImuLog("[MAG] Calibration timed out; rotate around all three axes again\r\n");
    }
    const float a2=NormSquared3(input->acc);
    if (!(a2>=0.75f && a2<=1.30f &&
          NormSquared3(input->gyro)<=MAG_CAL_MAX_RATE_DPS*MAG_CAL_MAX_RATE_DPS))
        return;
    if (!CaptureMagPose(s,q,raw,now_ms)) return;
    if (s->count==10U) ImuLog("[MAG] Calibration 10/40\r\n");
    if (s->count==20U) ImuLog("[MAG] Calibration 20/40\r\n");
    if (s->count==30U) ImuLog("[MAG] Calibration 30/40\r\n");
    if (s->count==MAG_CAL_SAMPLES) {
        PrepareMagFit(s);
        ImuLog("[MAG] Evaluating calibration\r\n");
    }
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
    /* Learn the residual zero-rate bias only when stationary.
       The library sees already boot-bias-corrected gyro samples. */
    knobs.LMode = 1;
    knobs.start_automatic_gbias_calculation = 0;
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

      const bool mag_available=LIS3MDL_Init();
      memset(&mag_yaw,0,sizeof mag_yaw);
      ImuLog(mag_available ? "[MAG] LIS3MDL detected\r\n" :
                             "[MAG] Not available; using 6X only\r\n");
      Orientation_Init();

      if (!IMU_STANDALONE && imu_sample_queue == NULL) {
          osThreadExit();
      }

      /* 2. Sampling configuration: 200 Hz */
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
      const uint32_t calibration_begin_ms = previous_ms;
      GyroBootCalibration calibration = {0};
      float gyro_boot_bias[3] = {0.0f, 0.0f, 0.0f};
      bool bias_ready = false;
      uint32_t last_mag_poll_ms = previous_ms;
      uint32_t last_mag_good_ms = previous_ms;
      bool mag_unavailable_reported = false;

      ImuLog("[IMU] Gyro calibration: keep still for 2 seconds\r\n");

      for (;;) {

          /* 3. Maintain 200 Hz sampling rate */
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
              if (!bias_ready) {
                  calibration.count = 0U;
              }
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

          if (!bias_ready) {
              if (GyroCalSample(&calibration, &input, now_ms, gyro_boot_bias)) {
                  bias_ready = true;
                  ImuLog("[IMU] Gyro calibration complete\r\n");
              } else if ((uint32_t)(now_ms - calibration_begin_ms) >=
                         GYRO_CAL_TIMEOUT_MS) {
                  bias_ready = true;
                  ImuLog("[IMU] Gyro calibration timeout; using MotionFX static learning\r\n");
              }
              /* Publish no attitude until boot calibration is complete.
                 The next normal sample has a fresh integration interval. */
              if (bias_ready && mag_available) {
                  ImuLog("[MAG] Slowly rotate controller around all three axes\r\n");
                  last_mag_good_ms=HAL_GetTick();
              }
              previous_ms = HAL_GetTick();
              continue;
          }

          for (unsigned int axis = 0; axis < 3U; ++axis) {
              input.gyro[axis] -= gyro_boot_bias[axis];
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

          /* Low-bandwidth magnetic yaw correction. Keep the 6X state intact. */
          if (mag_available && (uint32_t)(now_ms-last_mag_poll_ms)>=MAG_POLL_MS) {
              last_mag_poll_ms=now_ms;
              float magnetic_raw[3];
              if (LIS3MDL_Read(magnetic_raw)) {
                  last_mag_good_ms=now_ms;
                  if (mag_unavailable_reported) {
                      ImuLog("[MAG] Samples restored\r\n");
                      mag_unavailable_reported=false;
                  }
                  MagObserve(&mag_yaw,&current,magnetic_raw,&input,now_ms);
              } else {
                  mag_yaw.valid_run=0U;
                  if (!mag_unavailable_reported &&
                      (uint32_t)(now_ms-last_mag_good_ms)>2000U) {
                      ImuLog("[MAG] No fresh samples; holding yaw correction\r\n");
                      mag_unavailable_reported=true;
                  }
              }
          }
          if (mag_yaw.heading_ready) {
              current=ApplyYawOffset(current,mag_yaw.yaw_offset);
          }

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
