/*
 * icm42688p.c
 * Driver implementation for ICM-42688-P IMU
 */

#include <icm42688_Mode3.h>

extern SPI_HandleTypeDef hspi1;

#define IMU_CS_PORT     IMU_CS_GPIO_Port
#define IMU_CS_PIN      IMU_CS_Pin

/* ======================= SPI Communication ======================= */

static void icm_cs_low(void)
{
    /* Assert chip select (active low) */
    HAL_GPIO_WritePin(IMU_CS_PORT, IMU_CS_PIN, GPIO_PIN_RESET);
}

static void icm_cs_high(void)
{
    /* Deassert chip select */
    HAL_GPIO_WritePin(IMU_CS_PORT, IMU_CS_PIN, GPIO_PIN_SET);
}

/* Write a single byte to an ICM register via SPI */
static void icm_spi_write(uint8_t reg, uint8_t data)
{
    uint8_t tx_buffer[2];

    /* MSB = 0 indicates write operation */
    tx_buffer[0] = reg & 0x7F;
    tx_buffer[1] = data; /* Data to be written into the register */

    icm_cs_low();
    HAL_SPI_Transmit(&hspi1, tx_buffer, 2, HAL_MAX_DELAY);
    icm_cs_high();
}

/* Read multiple bytes from an ICM register via SPI */
static void icm_spi_read(uint8_t reg, uint8_t *pData, uint16_t len)
{
    uint8_t tx_buffer;

    /* MSB = 1 indicates read operation */
    tx_buffer = reg | 0x80;

    icm_cs_low();
    HAL_SPI_Transmit(&hspi1, &tx_buffer, 1, HAL_MAX_DELAY);
    HAL_SPI_Receive(&hspi1, pData, len, HAL_MAX_DELAY);
    icm_cs_high();
}

static uint8_t icm_spi_read_byte(uint8_t reg)
{
    uint8_t data;

    /* Read a single byte from the specified register */
    icm_spi_read(reg, &data, 1);

    return data;
}

/* ======================= Public Function Implementation ======================= */

static float accel_sensitivity = 0.0f;
static float gyro_sensitivity  = 0.0f;

uint8_t icm_init(void)
{
    uint8_t who_am_i; /* Used to verify SPI communication and device identity */

    icm_cs_high();
    HAL_Delay(10);

    /* Select User Bank 0 */
    icm_spi_write(ICM_REG_REG_BANK_SEL, 0x00);

    /* Read and verify WHO_AM_I register */
    who_am_i = icm_spi_read_byte(ICM_REG_WHO_AM_I);
    if (who_am_i != ICM_WHO_AM_I_VALUE)
    {
        return 1; /* Initialization failed */
    }

    /* Perform device soft reset */
    icm_spi_write(ICM_REG_DEVICE_CONFIG, 0x01);
    HAL_Delay(10);

    /* Re-select Bank 0 (reset may change active bank) */
    icm_spi_write(ICM_REG_REG_BANK_SEL, 0x00);

    /* Configure accelerometer: ODR = 1 kHz, FSR = ±16 g */
    icm_spi_write(ICM_REG_ACCEL_CONFIG0, 0x06);
    accel_sensitivity = 2048.0f;

    /* Configure gyroscope: ODR = 1 kHz, FSR = ±2000 dps */
    icm_spi_write(ICM_REG_GYRO_CONFIG0, 0x06);
    gyro_sensitivity = 16.4f;

    /* Enable accelerometer and gyroscope in Low Noise (LN) mode */
    icm_spi_write(ICM_REG_PWR_MGMT0, 0x0F);

    HAL_Delay(50);

    return 0; /* Initialization successful */
}

/* ======================= Data Processing ======================= */

void icm_read_raw_data(ICM_RawData_t *raw_data)
{
    uint8_t rx_buffer[12];

    /* Read 12 bytes of sensor data (6 bytes accel + 6 bytes gyro) */
    icm_spi_read(ICM_REG_ACCEL_DATA_X1, rx_buffer, 12);

    /* Unpack accelerometer data */
    raw_data->accel_x_raw = (int16_t)((rx_buffer[0] << 8) | rx_buffer[1]);
    raw_data->accel_y_raw = (int16_t)((rx_buffer[2] << 8) | rx_buffer[3]);
    raw_data->accel_z_raw = (int16_t)((rx_buffer[4] << 8) | rx_buffer[5]);

    /* Unpack gyroscope data */
    raw_data->gyro_x_raw  = (int16_t)((rx_buffer[6]  << 8) | rx_buffer[7]);
    raw_data->gyro_y_raw  = (int16_t)((rx_buffer[8]  << 8) | rx_buffer[9]);
    raw_data->gyro_z_raw  = (int16_t)((rx_buffer[10] << 8) | rx_buffer[11]);
}

/* Convert raw sensor data into physical units (g and dps) */
void icm_convert_data(ICM_RawData_t *raw_data, ICM_Data_t *data)
{
    data->accel_x_g = (float)raw_data->accel_x_raw / accel_sensitivity;
    data->accel_y_g = (float)raw_data->accel_y_raw / accel_sensitivity;
    data->accel_z_g = (float)raw_data->accel_z_raw / accel_sensitivity;

    data->gyro_x_dps = (float)raw_data->gyro_x_raw / gyro_sensitivity;
    data->gyro_y_dps = (float)raw_data->gyro_y_raw / gyro_sensitivity;
    data->gyro_z_dps = (float)raw_data->gyro_z_raw / gyro_sensitivity;
}
