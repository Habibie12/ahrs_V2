/*
 * sensor_fusion.h
 *
 *  Created on: Jan 8, 2026
 *      Author: Habibie
 */

#ifndef INC_SENSOR_FUSION_H_
#define INC_SENSOR_FUSION_H_

#include "main.h"
#include "icm42688_Mode3.h"
#include "mlx90393_V2.h"
#include "madgwick_ahrs.h"

#define FUSION_SAMPLE_RATE 100.0f  // Hz, sesuaikan dengan timer

// Global Madgwick workspace
extern MadgwickAHRS* madgwick;
extern SPI_HandleTypeDef hspi1;

// Functions
uint8_t fusion_init(void);
void fusion_update(void);
void fusion_get_angles(float* roll, float* pitch, float* yaw_deg);

#endif /* INC_SENSOR_FUSION_H_ */
