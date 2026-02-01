/*
 * mlx90393_V2.c
 *
 * Created on : Dec 2, 2025
 * Author     : Habibie
 *
 * Description:
 * Source file for MLX90393 magnetometer driver.
 * Implements SPI communication, calibration, compensation, and heading calculation.
 */

#include <mlx90393_V2.h>
#include <math.h>

static SPI_HandleTypeDef *mlx_hspi;

/* ======================= Debug Variables ======================= */
MLX90393_Data_t mlx_debug_data_raw;
MLX90393_Data_t mlx_debug_data_comp;
MLX90393_Offset_t mlx_debug_offset;
MLX90393_Data_t mlx_debug_data_filtered;
float mlx_debug_heading = 0.0f;

/* ======================= Chip Select Control ======================= */
/* Chip Select macros (PG7) - Active Low */
#define MLX_CS_LOW()   HAL_GPIO_WritePin(GPIOG, GPIO_PIN_7, GPIO_PIN_RESET)
#define MLX_CS_HIGH()  HAL_GPIO_WritePin(GPIOG, GPIO_PIN_7, GPIO_PIN_SET)

/* ======================= Calibration State ======================= */
/* Internal structure to store calibration parameters */
static struct {
    uint8_t is_calibrated;
    uint32_t start_time;
    float x_min, x_max;
    float y_min, y_max;
    float z_min, z_max;
    MLX90393_Offset_t offset;
} calib_data;

/* ======================= Initialization ======================= */

void MLX_Init(SPI_HandleTypeDef *hspi)
{
    mlx_hspi = hspi;
    MLX_CS_HIGH();

    /* Send EXIT (EX) command to reset sensor state */
    uint8_t cmd = CMD_EX;
    uint8_t status;

    /* SPI communication */
    MLX_CS_LOW();
    HAL_SPI_TransmitReceive(mlx_hspi, &cmd, &status, 1, 100);
    MLX_CS_HIGH();

    HAL_Delay(5);
}

/* ======================= Measurement Control ======================= */

void MLX_StartMeasurement(void)
{
    uint8_t cmd = CMD_SM | MLX_ALL_AXIS;
    uint8_t status;

    /* SPI communication */
    MLX_CS_LOW();
    HAL_SPI_TransmitReceive(mlx_hspi, &cmd, &status, 1, 100);
    MLX_CS_HIGH();
}

/* ======================= Data Acquisition ======================= */

uint8_t MLX_ReadData(MLX90393_Data_t *pData)
{
    /* Check INT pin (PB2); LOW indicates measurement is not ready */
    if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_2) == GPIO_PIN_RESET) {
        return 0;
    }

    /* Measurement is ready, proceed with data read */
    uint8_t tx_buffer[1] = { CMD_RM | MLX_ALL_AXIS };
    uint8_t rx_buffer[7] = {0}; /* Buffer: status + X + Y + Z */

    MLX_CS_LOW();
    /* Send read command */
    HAL_SPI_Transmit(mlx_hspi, tx_buffer, 1, 100);
    /* Receive measurement data (7 bytes) */
    HAL_SPI_Receive(mlx_hspi, rx_buffer, 7, 100);
    MLX_CS_HIGH();

    /* Parse communication status */
    pData->status = rx_buffer[0];

    /* Extract raw axis data */
    int16_t raw_x = (int16_t)((rx_buffer[1] << 8) | rx_buffer[2]);
    int16_t raw_y = (int16_t)((rx_buffer[3] << 8) | rx_buffer[4]);
    int16_t raw_z = (int16_t)((rx_buffer[5] << 8) | rx_buffer[6]);

    /* Convert raw values to microtesla (µT) */
    pData->x_ut = (float)raw_x * SENSITIVITY_XY;
    pData->y_ut = (float)raw_y * SENSITIVITY_XY;
    pData->z_ut = (float)raw_z * SENSITIVITY_Z;

    return 1; /* Read successful */
}

/* ======================= Calibration ======================= */

void MLX_Calibration_Init(void)
{
    calib_data.is_calibrated = 0;
    calib_data.start_time = HAL_GetTick();

    calib_data.x_min =  1e6f;
    calib_data.x_max = -1e6f;
    calib_data.y_min =  1e6f;
    calib_data.y_max = -1e6f;
    calib_data.z_min =  1e6f;
    calib_data.z_max = -1e6f;

    calib_data.offset.x_offset = 0.0f;
    calib_data.offset.y_offset = 0.0f;
    calib_data.offset.z_offset = 0.0f;
}

uint8_t MLX_Calibration_Update(MLX90393_Data_t *pData)
{
    /* If calibration is already completed, return success */
    if (calib_data.is_calibrated) {
        return 1;
    }

    /* Update min/max values for each axis */
    if (pData->x_ut < calib_data.x_min) calib_data.x_min = pData->x_ut;
    if (pData->x_ut > calib_data.x_max) calib_data.x_max = pData->x_ut;

    if (pData->y_ut < calib_data.y_min) calib_data.y_min = pData->y_ut;
    if (pData->y_ut > calib_data.y_max) calib_data.y_max = pData->y_ut;

    if (pData->z_ut < calib_data.z_min) calib_data.z_min = pData->z_ut;
    if (pData->z_ut > calib_data.z_max) calib_data.z_max = pData->z_ut;

    /* Check if calibration duration has elapsed */
    if ((HAL_GetTick() - calib_data.start_time) >= CALIBRATION_DURATION_MS) {
        /* Compute hard-iron offsets */
        calib_data.offset.x_offset = (calib_data.x_max + calib_data.x_min) / 2.0f;
        calib_data.offset.y_offset = (calib_data.y_max + calib_data.y_min) / 2.0f;
        calib_data.offset.z_offset = (calib_data.z_max + calib_data.z_min) / 2.0f;

        calib_data.is_calibrated = 1;
        return 1; /* Calibration completed */
    }

    return 0; /* Calibration in progress */
}

void MLX_Calibration_GetOffset(MLX90393_Offset_t *pOffset)
{
    pOffset->x_offset = calib_data.offset.x_offset;
    pOffset->y_offset = calib_data.offset.y_offset;
    pOffset->z_offset = calib_data.offset.z_offset;
}

/* ======================= Compensation ======================= */

void MLX_ApplyOffset(MLX90393_Data_t *pData, MLX90393_Offset_t *pOffset)
{
    pData->x_ut -= pOffset->x_offset;
    pData->y_ut -= pOffset->y_offset;
    pData->z_ut -= pOffset->z_offset;
}

/* ======================= Heading Calculation ======================= */

float MLX_CalculateHeading(float x_compensated, float y_compensated)
{
    /* Compute heading using atan2 (result in radians, range -π to π) */
    float heading_rad = atan2f(y_compensated, x_compensated);

    /* Convert radians to degrees */
    float heading_deg = heading_rad * (180.0f / M_PI);

    /* Normalize angle to range 0–360 degrees */
    if (heading_deg < 0.0f) {
        heading_deg += 360.0f;
    }

    return heading_deg;
}

/* ======================= Manual Offset Configuration ======================= */

void MLX_SetCalibrationOffset(MLX90393_Offset_t *pOffset)
{
    calib_data.offset = *pOffset;
    calib_data.is_calibrated = 1;
}
