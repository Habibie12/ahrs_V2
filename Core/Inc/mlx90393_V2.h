/*
 * mlx90393_V2.h
 *
 * Created on : Dec 2, 2025
 * Author     : Habibie
 *
 * Description:
 * Header file for MLX90393 magnetometer driver.
 * Provides configuration macros, data structures, and public APIs.
 */

#ifndef INC_MLX90393_V2_H_
#define INC_MLX90393_V2_H_

#include "main.h"

/* ======================= Magnetometer Calibration Mode ======================= */
/*
 * 0 = Recalibrate on every power-up
 * 1 = Use predefined offsets (hardcoded from previous calibration)
 */
#define MLX_CALIBRATION_MODE   0

/* ======================= Hardcoded Calibration Offsets ======================= */
#define MLX_OFFSET_X   (-152.775009f)
#define MLX_OFFSET_Y    (307.350006f)
#define MLX_OFFSET_Z    (147.740997f)

/* ======================= Command Set ======================= */
#define CMD_SB   0x10 /* Start Burst Mode */
#define CMD_SM   0x30 /* Start Single Measurement Mode */
#define CMD_RM   0x40 /* Read Measurement */
#define CMD_EX   0x80 /* Exit Mode */
#define CMD_RT   0xF0 /* Reset */

/* ======================= Sensitivity Factors ======================= */
/*
 * Based on datasheet (page 32)
 * Default configuration:
 *   GAIN_SEL = 0x7
 *   RES_XYZ  = 0x00  (datasheet page 30)
 */
#define SENSITIVITY_XY  0.150f
#define SENSITIVITY_Z   0.242f

/* ======================= Axis Bit Masks ======================= */
#define MLX_AXIS_X      0x02
#define MLX_AXIS_Y      0x04
#define MLX_AXIS_Z      0x08
#define MLX_ALL_AXIS    (MLX_AXIS_X | MLX_AXIS_Y | MLX_AXIS_Z)

/* ======================= Calibration Parameters ======================= */
/* Calibration duration in milliseconds */
#define CALIBRATION_DURATION_MS   25000

/* ======================= Data Structures ======================= */

/**
 * @brief Magnetometer data structure
 *        Magnetic field values are expressed in microtesla (µT)
 */
typedef struct {
    float x_ut;     /* X-axis magnetic field (µT) */
    float y_ut;     /* Y-axis magnetic field (µT) */
    float z_ut;     /* Z-axis magnetic field (µT) */
    uint8_t status; /* Sensor status register */
} MLX90393_Data_t;

/**
 * @brief Magnetometer offset structure
 */
typedef struct {
    float x_offset;
    float y_offset;
    float z_offset;
} MLX90393_Offset_t;

/* ======================= Public API ======================= */

/* Sensor initialization */
void MLX_Init(SPI_HandleTypeDef *hspi);

/* Start magnetometer measurement */
void MLX_StartMeasurement(void);

/* Read magnetometer data */
uint8_t MLX_ReadData(MLX90393_Data_t *pData);

/* ======================= Calibration Functions ======================= */

/* Initialize calibration process */
void MLX_Calibration_Init(void);

/* Update calibration using new sensor data */
uint8_t MLX_Calibration_Update(MLX90393_Data_t *pData);

/* Retrieve calculated calibration offsets */
void MLX_Calibration_GetOffset(MLX90393_Offset_t *pOffset);

/* ======================= Compensation and Heading ======================= */

/* Apply calibration offsets to raw magnetometer data */
void MLX_ApplyOffset(MLX90393_Data_t *pData, MLX90393_Offset_t *pOffset);

/* Calculate heading angle from compensated X and Y data */
float MLX_CalculateHeading(float x_compensated, float y_compensated);

/* Set calibration offsets manually */
void MLX_SetCalibrationOffset(MLX90393_Offset_t *pOffset);

#ifdef __cplusplus
extern "C" {
#endif

/* ======================= Debug Variables ======================= */
extern MLX90393_Data_t mlx_debug_data_raw;        /* Raw sensor data */
extern MLX90393_Data_t mlx_debug_data_comp;       /* Offset-compensated data */
extern MLX90393_Offset_t mlx_debug_offset;        /* Applied calibration offsets */
extern MLX90393_Data_t mlx_debug_data_filtered;   /* Filtered sensor data */
extern float mlx_debug_heading;                   /* Computed heading angle */

#ifdef __cplusplus
}
#endif

#endif /* INC_MLX90393_V2_H_ */
