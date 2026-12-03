/**
 * @file    bsp_loadcell.c
 * @brief   SPI2 24-bit load cell ADC driver implementation via ST HAL.
 */

#include "bsp_loadcell.h"
#include "bsp_board_pinout.h"
#include "stm32f4xx_hal.h"

#define BSP_LC_SPI_TIMEOUT_MS   (50U)
#define BSP_LC_CMD_READ_SAMPLE  (0x01U)
#define BSP_LC_STATUS_BUSY_MASK (0x80U)

static SPI_HandleTypeDef s_lc_spi;
static bool s_lc_ready = false;
static int32_t s_tare_offset = 0;
static int32_t s_counts_per_gram = BSP_LOADCELL_DEFAULT_COUNTS_PER_GRAM;

static void cs_assert(void)
{
    HAL_GPIO_WritePin(BSP_LC_CS_PORT, BSP_LC_CS_PIN, GPIO_PIN_RESET);
}

static void cs_release(void)
{
    HAL_GPIO_WritePin(BSP_LC_CS_PORT, BSP_LC_CS_PIN, GPIO_PIN_SET);
}

bsp_status_t BSP_LoadCell_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    BSP_LC_SCK_CLK_ENABLE();
    BSP_LC_MISO_CLK_ENABLE();
    BSP_LC_MOSI_CLK_ENABLE();
    BSP_LC_CS_CLK_ENABLE();
    BSP_LC_DRDY_CLK_ENABLE();
    BSP_LC_SPI_CLK_ENABLE();

    /* CS idle HIGH */
    HAL_GPIO_WritePin(BSP_LC_CS_PORT, BSP_LC_CS_PIN, GPIO_PIN_SET);
    gpio.Pin   = BSP_LC_CS_PIN;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(BSP_LC_CS_PORT, &gpio);

    /* DRDY input (active LOW) */
    gpio.Pin  = BSP_LC_DRDY_PIN;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLDOWN;
    HAL_GPIO_Init(BSP_LC_DRDY_PORT, &gpio);

    /* SPI2 SCK, MISO, MOSI (AF5) */
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_NOPULL;
    gpio.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;

    gpio.Pin       = BSP_LC_SCK_PIN;
    gpio.Alternate = BSP_LC_SCK_AF;
    HAL_GPIO_Init(BSP_LC_SCK_PORT, &gpio);

    gpio.Pin       = BSP_LC_MISO_PIN;
    gpio.Alternate = BSP_LC_MISO_AF;
    HAL_GPIO_Init(BSP_LC_MISO_PORT, &gpio);

    gpio.Pin       = BSP_LC_MOSI_PIN;
    gpio.Alternate = BSP_LC_MOSI_AF;
    HAL_GPIO_Init(BSP_LC_MOSI_PORT, &gpio);

    s_lc_spi.Instance               = BSP_LC_SPI;
    s_lc_spi.Init.Mode              = SPI_MODE_MASTER;
    s_lc_spi.Init.Direction         = SPI_DIRECTION_2LINES;
    s_lc_spi.Init.DataSize          = SPI_DATASIZE_8BIT;
    s_lc_spi.Init.CLKPolarity       = SPI_POLARITY_LOW;
    s_lc_spi.Init.CLKPhase          = SPI_PHASE_1EDGE;
    s_lc_spi.Init.NSS               = SPI_NSS_SOFT;
    s_lc_spi.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16;
    s_lc_spi.Init.FirstBit          = SPI_FIRSTBIT_MSB;
    s_lc_spi.Init.TIMode            = SPI_TIMODE_DISABLE;
    s_lc_spi.Init.CRCCalculation    = SPI_CRCCALCULATION_DISABLE;
    s_lc_spi.Init.CRCPolynomial     = 10U;

    if (HAL_SPI_Init(&s_lc_spi) != HAL_OK) {
        s_lc_ready = false;
        return BSP_ERR_HAL;
    }

    s_tare_offset     = 0;
    s_counts_per_gram = BSP_LOADCELL_DEFAULT_COUNTS_PER_GRAM;
    s_lc_ready        = true;

    return BSP_OK;
}

bsp_status_t BSP_LoadCell_ReadRaw(int32_t *out_raw_counts)
{
    if (!s_lc_ready) {
        return BSP_ERR_NOT_INIT;
    }
    if (out_raw_counts == NULL) {
        return BSP_ERR_PARAM;
    }

    uint8_t tx_buf[4] = { BSP_LC_CMD_READ_SAMPLE, 0x00U, 0x00U, 0x00U };
    uint8_t rx_buf[4] = { 0U, 0U, 0U, 0U };

    cs_assert();
    HAL_StatusTypeDef hal_st = HAL_SPI_TransmitReceive(&s_lc_spi,
                                                       tx_buf,
                                                       rx_buf,
                                                       4U,
                                                       BSP_LC_SPI_TIMEOUT_MS);
    cs_release();

    if (hal_st == HAL_TIMEOUT) {
        return BSP_ERR_TIMEOUT;
    }
    if (hal_st != HAL_OK) {
        return BSP_ERR_HAL;
    }

    if ((rx_buf[0] & BSP_LC_STATUS_BUSY_MASK) != 0U) {
        return BSP_ERR_TIMEOUT;
    }

    uint32_t u24 = ((uint32_t)rx_buf[1] << 16) |
                   ((uint32_t)rx_buf[2] << 8)  |
                   ((uint32_t)rx_buf[3]);

    if ((u24 & 0x00800000U) != 0U) {
        u24 |= 0xFF000000U;
    }

    *out_raw_counts = (int32_t)u24;
    return BSP_OK;
}

bsp_status_t BSP_LoadCell_Tare(uint8_t num_samples)
{
    if (!s_lc_ready) {
        return BSP_ERR_NOT_INIT;
    }
    if (num_samples == 0U) {
        return BSP_ERR_PARAM;
    }

    int64_t sum = 0;
    for (uint8_t i = 0U; i < num_samples; i++) {
        int32_t sample = 0;
        bsp_status_t st = BSP_LoadCell_ReadRaw(&sample);
        if (st != BSP_OK) {
            return st;
        }
        sum += (int64_t)sample;
    }

    s_tare_offset = (int32_t)(sum / (int64_t)num_samples);
    return BSP_OK;
}

bsp_status_t BSP_LoadCell_SetCalibration(int32_t counts_per_gram)
{
    if (counts_per_gram <= 0) {
        return BSP_ERR_PARAM;
    }
    s_counts_per_gram = counts_per_gram;
    return BSP_OK;
}

bsp_status_t BSP_LoadCell_ReadMilligrams(int32_t *out_mg)
{
    int32_t raw = 0;
    if (out_mg == NULL) {
        return BSP_ERR_PARAM;
    }

    bsp_status_t st = BSP_LoadCell_ReadRaw(&raw);
    if (st != BSP_OK) {
        return st;
    }

    int64_t net_counts = (int64_t)raw - (int64_t)s_tare_offset;
    *out_mg = (int32_t)((net_counts * 1000LL) / (int64_t)s_counts_per_gram);
    return BSP_OK;
}

bsp_status_t BSP_LoadCell_ReadGramsQ16(int32_t *out_grams_q16)
{
    int32_t raw = 0;
    if (out_grams_q16 == NULL) {
        return BSP_ERR_PARAM;
    }

    bsp_status_t st = BSP_LoadCell_ReadRaw(&raw);
    if (st != BSP_OK) {
        return st;
    }

    int64_t net_counts = (int64_t)raw - (int64_t)s_tare_offset;
    *out_grams_q16 = (int32_t)((net_counts << 16) / (int64_t)s_counts_per_gram);
    return BSP_OK;
}

int32_t BSP_LoadCell_GetTareOffset(void)
{
    return s_tare_offset;
}
