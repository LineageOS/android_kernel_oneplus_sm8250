/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright (c) 2017-2018, The Linux Foundation. All rights reserved.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 and
 * only version 2 as published by the Free Software Foundation.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 */

#ifndef _CAM_CCI_CTRL_INTERFACE_H_
#define _CAM_CCI_CTRL_INTERFACE_H_

#include <linux/types.h>

/*
 * Non-camera CCI clients (the VL53L1 time-of-flight sensor in
 * drivers/input/misc/vl53L1) select this path instead of the I2C
 * adapter.  It only exists where the OnePlus camera additions are built,
 * since only those targets wire such a client to the camera CCI bus;
 * elsewhere the client keeps using its own I2C adapter.
 */
#ifdef CONFIG_ONEPLUS_CAMERA
#define USE_CAMERA_CCI
#endif

enum camera_cci_operations {
	CAMERA_CCI_INIT,
	CAMERA_CCI_RELEASE,
	CAMERA_CCI_READ,
	CAMERA_CCI_WRITE,
};

/**
 * struct camera_cci_transfer - one operation on the shared CCI controller
 *
 * @cmd   : operation from enum camera_cci_operations
 * @addr  : register address, for READ and WRITE
 * @data  : buffer read into or written from, for READ and WRITE
 * @count : number of bytes in @data
 */
struct camera_cci_transfer {
	int cmd;
	uint16_t addr;
	uint8_t *data;
	uint16_t count;
};

int32_t cam_cci_control_interface(void *control);

#endif /* _CAM_CCI_CTRL_INTERFACE_H_ */
