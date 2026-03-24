// SPDX-License-Identifier: (GPL-2.0+ OR MIT)
/*
 * Copyright (c) 2019 Amlogic, Inc. All rights reserved.
 */

#include <common.h>
#include <malloc.h>
#include <spi.h>
#include <asm/amlogic/arch/gpio.h>
#include <fdtdec.h>
#include <amlogic/media/vout/lcd/aml_lcd.h>
#include <amlogic/media/vout/lcd/bl_ldim.h>
#include "../../lcd_common.h"
#include "ldim_drv.h"
#include "ldim_dev_drv.h"

#define NORMAL_MSG      (0 << 7)
#define BROADCAST_MSG   BIT(7)
#define BLOCK_DATA      (0 << 6)
#define SINGLE_DATA     BIT(6)
#define RGB_CLASS_NAME "rgb"

#define VSYNC_INFO_FREQUENT        300

struct rgb_conf_s {
	unsigned short header;
	unsigned short cmd[3];
	unsigned short glb_bl;
	unsigned short ave[3];
	unsigned short max[3];
	unsigned short min[3];
	unsigned short test_duty[3];
	unsigned short checksum[3];
	unsigned short iset[3];
};

static struct rgb_conf_s rgb_conf = {
	.header = 0x0a55,
	.cmd = {0, 0, 0},
	.glb_bl = 0,
	.ave = {0, 0, 0},
	.max = {0, 0, 0},
	.min = {0, 0, 0},
	.test_duty = {819, 819, 819},//{0xfed, 0xfed, 0xfed},
	.checksum = {0xffff, 0xffff, 0xffff},
	//.iset = {205, 172, 131},//{277, 191, 127},//{205, 172, 131},//{197, 162, 135}
	.iset = {41, 54, 28},
};

struct rgb_s {
	struct spi_slave *spi[3];
	unsigned char pkt_type;
	unsigned char spi_dev_num;
	unsigned int dev_on_flag;
	unsigned short vsync_cnt;
	unsigned int rbuf_size;
	unsigned int tbuf_size;
	unsigned char header_cnt;
	unsigned char *header_data;
	unsigned char extend_cnt;
	unsigned char *extend_data;
	unsigned char adim_width;
	unsigned char pdim_width;
	unsigned short adim;	/*1byte 0x4d 30%duty */
	unsigned short pdim;	/*1byte 0xff */
	int *idim; /*current setting for each zone*/
	unsigned char datawidth;	/*0:8bit, 1:12bit, 2:16bit */
	unsigned char ext_len;
	unsigned char bl_pwm_en;	/*0:default uboot have pwm, 1: uboot without pwm*/
	unsigned int apl;
	unsigned int ch_size;
	unsigned int zone_num;
	unsigned char *rbuf[3];
	unsigned char *tbuf[3];
	unsigned char test_flag;
};

struct rgb_s *rgb;

static int rgb_hw_init_on(struct ldim_dev_driver_s *dev_drv)
{
	if (!dev_drv) {
		LDIMERR("%s: dev_drv is null\n", __func__);
		return -1;
	}

	LDIMPR("%s\n", __func__);

	/* step 1: system power_on */
	ldim_gpio_set(dev_drv, dev_drv->en_gpio, dev_drv->en_gpio_on);

	/* step 2: delay for internal logic stable */
	mdelay(dev_drv->hw_on_delay); // default 500ms

	/* step 3: Generate external VSYNC to VSYNC/PWM pin */
	ldim_set_duty_pwm(&dev_drv->ldim_pwm_config);
	ldim_set_duty_pwm(&dev_drv->analog_pwm_config);
	dev_drv->pinmux_ctrl(dev_drv, 1);

	return 0;
}

static int rgb_hw_init_off(struct ldim_dev_driver_s *dev_drv)
{
	ldim_gpio_set(dev_drv, dev_drv->en_gpio, dev_drv->en_gpio_off);
	dev_drv->pinmux_ctrl(dev_drv, 0);
	ldim_pwm_off(&dev_drv->ldim_pwm_config);
	ldim_pwm_off(&dev_drv->analog_pwm_config);

	return 0;
}

static inline void ldim_data_mapping(unsigned short *duty_buf,
				     unsigned int max, unsigned int min,
				     unsigned int zone_num)
{
	unsigned int i, j, k;
	unsigned char header_cnt = 0;
	unsigned short checksum = 0;
	unsigned char *rbuf = rgb->rbuf[0];
	unsigned char *tbuf = rgb->tbuf[0];

	/*limit max duty for boost*/
	rgb->test_flag = 1;

	zone_num = rgb->zone_num / 2;

	/*for 1rt spi*/
	j = 0;
	for (i = 0; i < zone_num; i++) {
		if (rgb->test_flag) {
			rbuf[j + 1] = rgb_conf.test_duty[0] & 0xff;
			rbuf[j] = (rgb_conf.test_duty[0] >> 8) & 0xff;
			rbuf[j + 3] = rgb_conf.test_duty[1] & 0xff;
			rbuf[j + 2] = (rgb_conf.test_duty[1] >> 8) & 0xff;
			rbuf[j + 5] = rgb_conf.test_duty[2] & 0xff;
			rbuf[j + 4] = (rgb_conf.test_duty[2] >> 8) & 0xff;

		} else {
			rbuf[j + 1] = duty_buf[i] & 0xff;
			rbuf[j] = (duty_buf[i] >> 8) & 0xff;
			rbuf[j + 3] = duty_buf[i + rgb->zone_num] & 0xff;
			rbuf[j + 2] = (duty_buf[i + rgb->zone_num] >> 8) & 0xff;
			rbuf[j + 5] = duty_buf[i + 2 * rgb->zone_num] & 0xff;
			rbuf[j + 4] = (duty_buf[i + 2 * rgb->zone_num] >> 8) & 0xff;
		}
		j += 6;
	}

	k = zone_num * 3 * 2;

	header_cnt = 14 * 2;
	tbuf[0] = rgb_conf.header >> 8;
	tbuf[1] = rgb_conf.header & 0xff;
	tbuf[2] = (rgb_conf.cmd[0] >> 8) & 0xff;
	tbuf[3] = rgb_conf.cmd[0] & 0xff;
	tbuf[4] = (rgb_conf.cmd[1] >> 8) & 0xff;
	tbuf[5] = rgb_conf.cmd[1] & 0xff;
	tbuf[6] = (rgb_conf.cmd[2] >> 8) & 0xff;
	tbuf[7] = rgb_conf.cmd[2] & 0xff;
	tbuf[8] = (rgb_conf.glb_bl >> 8) & 0xff;
	tbuf[9] = rgb_conf.glb_bl & 0xff;
	tbuf[10] = (rgb_conf.ave[0] >> 8) & 0xff;
	tbuf[11] = rgb_conf.ave[0] & 0xff;
	tbuf[12] = (rgb_conf.ave[1] >> 8) & 0xff;
	tbuf[13] = rgb_conf.ave[1] & 0xff;
	tbuf[14] = (rgb_conf.ave[2] >> 8) & 0xff;
	tbuf[15] = rgb_conf.ave[2] & 0xff;
	tbuf[16] = (rgb_conf.max[0] >> 8) & 0xff;
	tbuf[17] = rgb_conf.max[0] & 0xff;
	tbuf[18] = (rgb_conf.max[1] >> 8) & 0xff;
	tbuf[19] = rgb_conf.max[1] & 0xff;
	tbuf[20] = (rgb_conf.max[2] >> 8) & 0xff;
	tbuf[21] = rgb_conf.max[2] & 0xff;
	tbuf[22] = (rgb_conf.min[0] >> 8) & 0xff;
	tbuf[23] = rgb_conf.min[0] & 0xff;
	tbuf[24] = (rgb_conf.min[1] >> 8) & 0xff;
	tbuf[25] = rgb_conf.min[1] & 0xff;
	tbuf[26] = (rgb_conf.min[2] >> 8) & 0xff;
	tbuf[27] = rgb_conf.min[2] & 0xff;

	for (i = 0; i < k; i++)
		tbuf[i + header_cnt] = rbuf[i];

	k = zone_num * 3 + 14;
	j = 0;
	for (i = 0; i < k; i++) {
		checksum ^= (tbuf[j + 1] + (tbuf[j] << 8));
		j += 2;
	}

	if (rgb_conf.checksum[0] != 0xffff)
		checksum = rgb_conf.checksum[0];

	k = (zone_num * 3 + 14) * 2;
	tbuf[k + 1] = checksum;
	tbuf[k] = checksum >> 8;

	/*for 2nd spi*/
	/* here For reference only, need to be set according to the actual device spec!!!*/
	if (rgb->spi_dev_num < 2)
		return;
	rbuf = rgb->rbuf[1];
	tbuf = rgb->tbuf[1];

	header_cnt = 0;
	checksum = 0;
	j = 0;
	for (i = 0; i < zone_num; i++) {
		if (rgb->test_flag) {
			rbuf[j + 1] = rgb_conf.test_duty[0] & 0xff;
			rbuf[j] = (rgb_conf.test_duty[0] >> 8) & 0xff;
			rbuf[j + 3] = rgb_conf.test_duty[1] & 0xff;
			rbuf[j + 2] = (rgb_conf.test_duty[1] >> 8) & 0xff;
			rbuf[j + 5] = rgb_conf.test_duty[2] & 0xff;
			rbuf[j + 4] = (rgb_conf.test_duty[2] >> 8) & 0xff;

		} else {
			rbuf[j + 1] = duty_buf[i + zone_num] & 0xff;
			rbuf[j] = (duty_buf[i + zone_num] >> 8) & 0xff;
			rbuf[j + 3] = duty_buf[i + zone_num + rgb->zone_num] & 0xff;
			rbuf[j + 2] = (duty_buf[i + zone_num + rgb->zone_num] >> 8) & 0xff;
			rbuf[j + 5] = duty_buf[i + zone_num + 2 * rgb->zone_num] & 0xff;
			rbuf[j + 4] = (duty_buf[i + zone_num + 2 * rgb->zone_num] >> 8) & 0xff;
		}
		j += 6;
	}

	k = zone_num * 3 * 2;

	header_cnt = 14 * 2;
	tbuf[0] = rgb_conf.header >> 8;
	tbuf[1] = rgb_conf.header & 0xff;
	tbuf[2] = (rgb_conf.cmd[0] >> 8) & 0xff;
	tbuf[3] = rgb_conf.cmd[0] & 0xff;
	tbuf[4] = (rgb_conf.cmd[1] >> 8) & 0xff;
	tbuf[5] = rgb_conf.cmd[1] & 0xff;
	tbuf[6] = (rgb_conf.cmd[2] >> 8) & 0xff;
	tbuf[7] = rgb_conf.cmd[2] & 0xff;
	tbuf[8] = (rgb_conf.glb_bl >> 8) & 0xff;
	tbuf[9] = rgb_conf.glb_bl & 0xff;
	tbuf[10] = (rgb_conf.ave[0] >> 8) & 0xff;
	tbuf[11] = rgb_conf.ave[0] & 0xff;
	tbuf[12] = (rgb_conf.ave[1] >> 8) & 0xff;
	tbuf[13] = rgb_conf.ave[1] & 0xff;
	tbuf[14] = (rgb_conf.ave[2] >> 8) & 0xff;
	tbuf[15] = rgb_conf.ave[2] & 0xff;
	tbuf[16] = (rgb_conf.max[0] >> 8) & 0xff;
	tbuf[17] = rgb_conf.max[0] & 0xff;
	tbuf[18] = (rgb_conf.max[1] >> 8) & 0xff;
	tbuf[19] = rgb_conf.max[1] & 0xff;
	tbuf[20] = (rgb_conf.max[2] >> 8) & 0xff;
	tbuf[21] = rgb_conf.max[2] & 0xff;
	tbuf[22] = (rgb_conf.min[0] >> 8) & 0xff;
	tbuf[23] = rgb_conf.min[0] & 0xff;
	tbuf[24] = (rgb_conf.min[1] >> 8) & 0xff;
	tbuf[25] = rgb_conf.min[1] & 0xff;
	tbuf[26] = (rgb_conf.min[2] >> 8) & 0xff;
	tbuf[27] = rgb_conf.min[2] & 0xff;

	for (i = 0; i < k; i++)
		tbuf[i + header_cnt] = rbuf[i];

	k = zone_num * 3 + 14;
	j = 0;
	for (i = 0; i < k; i++) {
		checksum ^= (tbuf[j + 1] + (tbuf[j] << 8));
		j += 2;
	}

	if (rgb_conf.checksum[0] != 0xffff)
		checksum = rgb_conf.checksum[0];

	k = (zone_num * 3 + 14) * 2;
	tbuf[k + 1] = checksum;
	tbuf[k] = checksum >> 8;

}

static int rgb_smr(struct aml_ldim_driver_s *ldim_drv, unsigned short *buf,
		      unsigned int len)
{
	struct ldim_dev_driver_s *dev_drv = ldim_drv->dev_drv;
	int ret = 0;
	int j = 0;

	if (!rgb)
		return -1;

	if (rgb->vsync_cnt++ >= VSYNC_INFO_FREQUENT)
		rgb->vsync_cnt = 0;

	if (rgb->dev_on_flag == 0) {
		if (rgb->vsync_cnt == 0)
			LDIMPR("%s: on_flag=%d\n", __func__, rgb->dev_on_flag);
		return 0;
	}

	if (!rgb->tbuf[0]) {
		if (rgb->vsync_cnt == 0)
			LDIMERR("%s: tbuf is null\n", __func__);
		return -1;
	}

	if (rgb->pkt_type == 0) {
		ldim_data_mapping(buf, dev_drv->dim_max, dev_drv->dim_min,
				  dev_drv->zone_num);

		for (j = 0; j < rgb->spi_dev_num; j++)
			ret = ldim_spi_write(rgb->spi[j], rgb->tbuf[j], rgb->tbuf_size);
	}

	return ret;
}

static int rgb_power_on(struct aml_ldim_driver_s *ldim_drv)
{
	if (!rgb)
		return -1;

	if (rgb->dev_on_flag) {
		LDIMPR("%s: rgb is already on, exit\n", __func__);
		return 0;
	}

	rgb_hw_init_on(ldim_drv->dev_drv);
	rgb->dev_on_flag = 1;
	rgb->vsync_cnt = 0;

	LDIMPR("%s: ok\n", __func__);
	return 0;
}

static int rgb_power_off(struct aml_ldim_driver_s *ldim_drv)
{
	if (!rgb)
		return -1;

	rgb->dev_on_flag = 0;
	rgb_hw_init_off(ldim_drv->dev_drv);

	LDIMPR("%s: ok\n", __func__);
	return 0;
}

static int rgb_ldim_dev_update(struct ldim_dev_driver_s *dev_drv)
{
	dev_drv->power_on = rgb_power_on;
	dev_drv->power_off = rgb_power_off;
	dev_drv->dev_smr = rgb_smr;

	dev_drv->reg_write = NULL;
	dev_drv->reg_read = NULL;
	return 0;
}

int ldim_dev_rgb_probe(struct aml_ldim_driver_s *ldim_drv)
{
	struct ldim_dev_driver_s *dev_drv = ldim_drv->dev_drv;
	int i;

	if (!dev_drv) {
		LDIMERR("%s: dev_drv is null\n", __func__);
		return -1;
	}

	rgb = (struct rgb_s *)malloc(sizeof(struct rgb_s));
	if (!rgb) {
		LDIMERR("rgb malloc error\n");
		return -1;
	}
	memset(rgb, 0, sizeof(struct rgb_s));

	rgb->tbuf_size = 0;
	rgb->rbuf_size = 0;
	rgb->spi_dev_num = dev_drv->spi_info.spi_dev_num;
	rgb->dev_on_flag = 0;
	rgb->vsync_cnt = 0;
	rgb->zone_num = dev_drv->bl_row * dev_drv->bl_col;

	rgb->header_cnt = dev_drv->header_cnt;
	rgb->header_data = dev_drv->header_data;
	rgb->extend_cnt = dev_drv->extend_cnt;
	rgb->extend_data = dev_drv->extend_data;
	rgb->adim_width = dev_drv->adim_width;
	rgb->pdim_width = dev_drv->pdim_width;
	rgb->adim = dev_drv->adim;
	rgb->pdim = dev_drv->pdim;
	rgb->ext_len = rgb->header_cnt + rgb->extend_cnt;
	rgb->datawidth = rgb->adim_width + rgb->pdim_width;

	if (rgb->pkt_type == 0) {//640 rgb 2lane
		rgb->ext_len = 30;//(14 + 1) * 2
		rgb->tbuf_size = rgb->zone_num * 3;//half size

		/*packet length*/
		rgb->tbuf_size += rgb->ext_len;
		rgb->rbuf_size = rgb->tbuf_size;
	}

	LDIMPR("%s: rgb zone_num=%d,header_cnt=%d, extend_cnt=%d,\n"
		"adim_width=%d, pdim_width=%d, tbuf_size=%d\n",
		__func__, rgb->zone_num, rgb->header_cnt, rgb->extend_cnt,
		rgb->adim_width, rgb->pdim_width, rgb->tbuf_size);

	/* here For reference only, need to be set according to the actual device spec!!!*/
	for (i = 0; i < rgb->spi_dev_num; i++) {
		rgb->spi[i] = dev_drv->spi_info.spi[i];

		rgb->rbuf[i] = (unsigned char *)malloc(rgb->rbuf_size);
		if (!rgb->rbuf[i])
			goto ldim_dev_rgb_probe_err1;
		memset(rgb->rbuf[i], 0, rgb->rbuf_size);

		rgb->tbuf[i] = (unsigned char *)malloc(rgb->tbuf_size);
		if (!rgb->tbuf[i])
			goto ldim_dev_rgb_probe_err1;
		memset(rgb->tbuf[i], 0, rgb->tbuf_size);
	}

	rgb_ldim_dev_update(dev_drv);

	LDIMPR("%s ok\n", __func__);
	return 0;

ldim_dev_rgb_probe_err1:
	for (i = 0; i < rgb->spi_dev_num; i++) {
		free(rgb->tbuf[i]);
		free(rgb->rbuf[i]);
	}
	rgb->tbuf_size = 0;
	rgb->rbuf_size = 0;

	free(rgb);
	rgb = NULL;
	return -1;
}

int ldim_dev_rgb_remove(struct aml_ldim_driver_s *ldim_drv)
{
	if (!rgb)
		return 0;

	free(rgb->rbuf);
	rgb->rbuf_size = 0;
	free(rgb->tbuf);
	rgb->tbuf_size = 0;
	free(rgb);
	rgb = NULL;

	return 0;
}
