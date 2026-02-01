/*
 * sensor_fusion.c
 *
 * Created on : Jan 8, 2026
 * Author     : Habibie
 *
 * Description:
 * Sensor fusion module using Madgwick AHRS algorithm.
 * Combines IMU (accelerometer + gyroscope) and magnetometer data
 * to estimate roll, pitch, and yaw angles.
 */

#include "sensor_fusion.h"
#include <math.h>

MadgwickAHRS* madgwick = NULL;

/* ======================= Gyroscope Bias ======================= */
static float gyro_bias_x = 0.0f;
static float gyro_bias_y = 0.0f;
static float gyro_bias_z = 0.0f;

/* ======================= Magnetometer Offset ======================= */
static MLX90393_Offset_t mag_offset;

/* ======================= Initialization ======================= */
/* Initialize sensors, perform calibration, and create Madgwick object */
uint8_t fusion_init(void)
{
    /* Initialize ICM-42688 IMU */
    if (icm_init() != 0) {
        return 1;
    }

    /* Initialize MLX90393 magnetometer */
    MLX_Init(&hspi1);

    /* Magnetometer calibration (mode defined in mlx90393_V2.h) */
#if MLX_CALIBRATION_MODE == 0
    MLX_Calibration_Init();
    uint32_t calib_start = HAL_GetTick();
    MLX_StartMeasurement();

    while ((HAL_GetTick() - calib_start) < CALIBRATION_DURATION_MS + 1000) {
        MLX90393_Data_t mag_data;
        if (MLX_ReadData(&mag_data)) {
            MLX_Calibration_Update(&mag_data);
            MLX_StartMeasurement();
        }
        HAL_Delay(10);
    }

    MLX_Calibration_GetOffset(&mag_offset);
#else
    MLX90393_Offset_t temp_offset = {
        .x_offset = MLX_OFFSET_X,
        .y_offset = MLX_OFFSET_Y,
        .z_offset = MLX_OFFSET_Z
    };

    MLX_SetCalibrationOffset(&temp_offset);
    mag_offset = temp_offset;  /* Keep a local copy of the applied offset */
#endif

    /* Estimate gyroscope bias by averaging stationary samples */
    ICM_RawData_t raw;
    ICM_Data_t imu;
    float sum_x = 0.0f, sum_y = 0.0f, sum_z = 0.0f;
    const int samples = 200;

    for (int i = 0; i < samples; i++) {
        icm_read_raw_data(&raw);
        icm_convert_data(&raw, &imu);
        sum_x += imu.gyro_x_dps;
        sum_y += imu.gyro_y_dps;
        sum_z += imu.gyro_z_dps;
        HAL_Delay(5);
    }

    gyro_bias_x = sum_x / samples;
    gyro_bias_y = sum_y / samples;
    gyro_bias_z = sum_z / samples;

    /* Create Madgwick AHRS instance */
    madgwick = create_madgwick_ahrs(FUSION_SAMPLE_RATE);
    if (madgwick == NULL) {
        return 2;
    }

    return 0; /* Initialization successful */
}

/* ======================= Fusion Update ======================= */
/* Update sensor fusion, called at 1 / FUSION_SAMPLE_RATE interval */
void fusion_update(void)
{
    if (madgwick == NULL) return;

    ICM_RawData_t raw_imu;
    ICM_Data_t imu_data;
    MLX90393_Data_t mag_data;

    /* Read IMU data */
    icm_read_raw_data(&raw_imu);
    icm_convert_data(&raw_imu, &imu_data);

    /* Gyroscope data (converted to rad/s and bias-compensated) */
    float gx = -(imu_data.gyro_x_dps - gyro_bias_x) * (M_PI / 180.0f);
    float gy =  (imu_data.gyro_y_dps - gyro_bias_y) * (M_PI / 180.0f);
    float gz =  (imu_data.gyro_z_dps - gyro_bias_z) * (M_PI / 180.0f);

    /* Accelerometer data (in g) */
    float ax = -imu_data.accel_x_g;
    float ay =  imu_data.accel_y_g;
    float az =  imu_data.accel_z_g;

    /* Start magnetometer measurement (non-blocking) */
    MLX_StartMeasurement();

    /* Wait for magnetometer data ready (poll INT pin) */
    uint32_t timeout = HAL_GetTick() + 20; /* Maximum wait time: 20 ms */
    while (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_2) == GPIO_PIN_RESET) {
        if (HAL_GetTick() > timeout) {
            /* Fallback to IMU-only update */
            madgwick_ahrs_update_imu(madgwick, gx, gy, gz, ax, ay, az);
            return;
        }
    }

    /* Read magnetometer data */
    if (MLX_ReadData(&mag_data)) {
        /* Apply hard-iron offset compensation */
        float mx = mag_data.x_ut - mag_offset.x_offset;
        float my = mag_data.y_ut - mag_offset.y_offset;
        float mz = mag_data.z_ut - mag_offset.z_offset;

        /* Madgwick filter performs internal normalization */
        madgwick_ahrs_update(madgwick, gx, gy, gz, ax, ay, az, mx, my, mz);
    } else {
        /* Fallback to IMU-only update */
        madgwick_ahrs_update_imu(madgwick, gx, gy, gz, ax, ay, az);
    }
}

/* ======================= Yaw Handling ======================= */
/* Unwrap yaw angle to maintain continuity */
static float unwrap_yaw(float yaw)
{
    if (yaw < 30.0f) {
        return yaw + 360.0f;
    }
    return yaw;
}

/* Apply piecewise correction to yaw angle */
float yaw_piecewise_correct(float yaw_raw)
{
    float yaw = unwrap_yaw(yaw_raw);
    float yaw_corr;

    if (yaw >= 27.0f && yaw < 86.0f) {
        /* West (270°) → South (180°) */
        yaw_corr = 270.0f + (yaw - 27.0f) * (180.0f - 270.0f) / (86.0f - 27.0f);
    }
    else if (yaw >= 86.0f && yaw < 145.0f) {
        /* South (180°) → East (90°) */
        yaw_corr = 180.0f + (yaw - 86.0f) * (90.0f - 180.0f) / (145.0f - 86.0f);
    }
    else if (yaw >= 145.0f && yaw < 245.0f) {
        /* East (90°) → North (0°) */
        yaw_corr = 90.0f + (yaw - 145.0f) * (0.0f - 90.0f) / (245.0f - 145.0f);
    }
    else {
        /* North (0°) → West (360° → 270°) */
        yaw_corr = 0.0f + (yaw - 245.0f) * (360.0f - 0.0f) / (605.0f - 245.0f);
    }

    /* Final normalization */
    if (yaw_corr >= 360.0f) yaw_corr -= 360.0f;
    if (yaw_corr < 0.0f) yaw_corr += 360.0f;

    return yaw_corr;
}

/* ======================= Output ======================= */
/* Retrieve Euler angles in degrees */
void fusion_get_angles(float* roll, float* pitch, float* yaw_deg)
{
    if (madgwick == NULL) {
        *roll = *pitch = *yaw_deg = 0.0f;
        return;
    }

    *roll    = madgwick->roll  * (180.0f / M_PI);
    *pitch   = madgwick->pitch * (180.0f / M_PI);
    *yaw_deg = madgwick->yaw   * (180.0f / M_PI);

    *yaw_deg = yaw_piecewise_correct(*yaw_deg);

    /* Normalize yaw angle to range 0–360 degrees */
    if (*yaw_deg < 0.0f) {
        *yaw_deg += 360.0f;
    } else if (*yaw_deg >= 360.0f) {
        *yaw_deg -= 360.0f;
    }
}
