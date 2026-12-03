/**
 * @file    bsp_loadcell.h
 * @brief   Board Support Package SPI 24-bit Load Cell ADC driver.
 *
 * Reads 24-bit signed strain-gauge counts over SPI2 (Mode 0, 4-byte frame:
 * [Status, B23..16, B15..8, B7..0]), maintains tare offset and scale factor,
 * and converts raw ADC counts into milligrams or Q16.16 grams.
 */

#ifndef BSP_LOADCELL_H
#define BSP_LOADCELL_H

#include <stdint.h>
#include "bsp.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BSP_LOADCELL_DEFAULT_COUNTS_PER_GRAM    (1000)

/**
 * @brief  Initialize SPI2 pins, CS/DRDY GPIOs, and default calibration.
 * @retval BSP_OK on success, BSP_ERR_HAL on SPI init failure.
 */
bsp_status_t BSP_LoadCell_Init(void);

/**
 * @brief  Perform one 4-byte SPI transaction and return signed 24-bit raw counts.
 */
bsp_status_t BSP_LoadCell_ReadRaw(int32_t *out_raw_counts);

/**
 * @brief  Sample and average `num_samples` readings to set the zero tare offset.
 */
bsp_status_t BSP_LoadCell_Tare(uint8_t num_samples);

/**
 * @brief  Configure load cell scale factor (ADC counts per gram, must be > 0).
 */
bsp_status_t BSP_LoadCell_SetCalibration(int32_t counts_per_gram);

/**
 * @brief  Read tare-compensated weight in milligrams (e.g., 100000 = 100.000 g).
 */
bsp_status_t BSP_LoadCell_ReadMilligrams(int32_t *out_mg);

/**
 * @brief  Read tare-compensated weight in Q16.16 grams (65536 = 1.0 g).
 */
bsp_status_t BSP_LoadCell_ReadGramsQ16(int32_t *out_grams_q16);

/**
 * @brief  Return currently stored tare offset in raw ADC counts.
 */
int32_t BSP_LoadCell_GetTareOffset(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_LOADCELL_H */
