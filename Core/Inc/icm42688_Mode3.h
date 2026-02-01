/*
 * IMU_ICM_42688.h
 *
 * Created on : Nov 3, 2025
 * Author     : Habibie
 *
 * Description:
 * Header file for ICM-42688-P IMU driver (SPI Mode 3).
 * Provides register definitions, data structures, and public APIs.
 */

#ifndef INC_ICM42688_MODE3_H_
#define INC_ICM42688_MODE3_H_

#include "main.h"
#include <stdint.h>

/* ======================= Register Map ======================= */
#define ICM_REG_DEVICE_CONFIG     0x11

#define ICM_REG_ACCEL_DATA_X1     0x1F
#define ICM_REG_ACCEL_DATA_X0     0x20
#define ICM_REG_ACCEL_DATA_Y1     0x21
#define ICM_REG_ACCEL_DATA_Y0     0x22
#define ICM_REG_ACCEL_DATA_Z1     0x23
#define ICM_REG_ACCEL_DATA_Z0     0x24

#define ICM_REG_GYRO_DATA_X1      0x25
#define ICM_REG_GYRO_DATA_X0      0x26
#define ICM_REG_GYRO_DATA_Y1      0x27
#define ICM_REG_GYRO_DATA_Y0      0x28
#define ICM_REG_GYRO_DATA_Z1      0x29
#define ICM_REG_GYRO_DATA_Z0      0x2A

#define ICM_REG_PWR_MGMT0         0x4E
#define ICM_REG_GYRO_CONFIG0      0x4F
#define ICM_REG_ACCEL_CONFIG0     0x50
#define ICM_REG_WHO_AM_I          0x75
#define ICM_REG_REG_BANK_SEL      0x76

/* ======================= WHO_AM_I ======================= */
#define ICM_WHO_AM_I_VALUE        0x47

/* ======================= Data Structures ======================= */

/**
 * @brief Structure to store raw 16-bit accelerometer and gyroscope data
 */
typedef struct
{
    int16_t accel_x_raw;
    int16_t accel_y_raw;
    int16_t accel_z_raw;
    int16_t gyro_x_raw;
    int16_t gyro_y_raw;
    int16_t gyro_z_raw;
} ICM_RawData_t;

/**
 * @brief Structure to store converted physical values
 *        Accelerometer in g
 *        Gyroscope in degrees per second (dps)
 */
typedef struct
{
    float accel_x_g;
    float accel_y_g;
    float accel_z_g;
    float gyro_x_dps;
    float gyro_y_dps;
    float gyro_z_dps;
} ICM_Data_t;

/* ======================= Public APIs ======================= */

/**
 * @brief Initialize ICM-42688-P sensor
 * @return 0 if initialization is successful, non-zero otherwise
 */
uint8_t icm_init(void);

/**
 * @brief Read raw 6-axis sensor data (accelerometer + gyroscope)
 * @param raw_data Pointer to raw data structure
 */
void icm_read_raw_data(ICM_RawData_t *raw_data);

/**
 * @brief Convert raw sensor data to physical units (g and dps)
 * @param raw_data Pointer to raw sensor data
 * @param data     Pointer to converted data structure
 */
void icm_convert_data(ICM_RawData_t *raw_data, ICM_Data_t *data);

#endif /* INC_ICM42688_MODE3_H_ */
