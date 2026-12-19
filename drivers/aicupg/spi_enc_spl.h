/* SPDX-License-Identifier: GPL-2.0+ */
#ifndef D213_SPI_ENC_SPL_H
#define D213_SPI_ENC_SPL_H
#define AIC_SPIENC_USER_TWEAK 0
#define AIC_SPIENC_HW_TWEAK 1
#define AIC_SPIENC_BYPASS_DISABLE 0
#define AIC_SPIENC_BYPASS_ENABLE 1
void spi_enc_tweak_select(long sel);
void spi_enc_set_bypass(long status);
#endif
