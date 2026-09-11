// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2017-2020, The Linux Foundation. All rights reserved.
 * Copyright (c) 2022-2023 Qualcomm Innovation Center, Inc. All rights reserved.
 */

#include <linux/module.h>
#include <linux/firmware.h>
#include <linux/dma-contiguous.h>
#include <cam_sensor_cmn_header.h>
#include "cam_ois_core.h"
#include "cam_ois_soc.h"
#include "cam_sensor_util.h"
#include "cam_debug_util.h"
#include "cam_res_mgr_api.h"
#include "cam_common_util.h"
#include "cam_packet_util.h"
#include "cam_trace_marker.h"

#ifdef CONFIG_ONEPLUS_CAMERA
#include <linux/kthread.h>

#include "onsemi_fw/fw_download_interface.h"
#endif

#ifdef CONFIG_ONEPLUS_CAMERA
static int cam_ois_power_up(struct cam_ois_ctrl_t *o_ctrl);
static int cam_ois_power_down(struct cam_ois_ctrl_t *o_ctrl);
static int cam_ois_power_down_locked(struct cam_ois_ctrl_t *o_ctrl);

/* Granularity at which the deferred power down checks for cancellation. */
#define OIS_POWER_DOWN_POLL_MS		50

/*
 * The camera HAL opens and closes the OIS subdevice around every still
 * capture.  Powering the controller down as soon as it closes means the
 * firmware is downloaded again for the next capture, which takes long
 * enough to be visible as shutter lag, so the power down is deferred and
 * abandoned if the subdevice is reopened inside the window.
 */
static int cam_ois_power_down_thread(void *arg)
{
	struct cam_ois_ctrl_t *o_ctrl = arg;
	struct cam_ois_soc_private *soc_private = o_ctrl->soc_info.soc_private;
	struct cam_sensor_power_ctrl_t *power_info = &soc_private->power_info;
	int rc = 0;
	int i;

	mutex_lock(&o_ctrl->ois_power_down_mutex);
	o_ctrl->ois_power_down_thread_state =
		CAM_OIS_POWER_DOWN_THREAD_RUNNING;
	mutex_unlock(&o_ctrl->ois_power_down_mutex);

	for (i = 0; i < OIS_POWER_DOWN_DELAY / OIS_POWER_DOWN_POLL_MS; i++) {
		msleep(OIS_POWER_DOWN_POLL_MS);

		mutex_lock(&o_ctrl->ois_power_down_mutex);
		if (o_ctrl->ois_power_down_thread_exit) {
			mutex_unlock(&o_ctrl->ois_power_down_mutex);
			break;
		}
		mutex_unlock(&o_ctrl->ois_power_down_mutex);
	}

	mutex_lock(&o_ctrl->ois_power_down_mutex);
	if (o_ctrl->ois_power_down_thread_exit ||
		o_ctrl->ois_power_state != CAM_OIS_POWER_ON) {
		CAM_DBG(CAM_OIS, "ois type=%d, power down abandoned",
			o_ctrl->ois_type);
		goto out;
	}

	rc = cam_ois_power_down(o_ctrl);
	if (rc) {
		CAM_ERR(CAM_OIS, "ois type=%d, power down failed: %d",
			o_ctrl->ois_type, rc);
		goto out;
	}

	kfree(power_info->power_setting);
	kfree(power_info->power_down_setting);
	power_info->power_setting = NULL;
	power_info->power_down_setting = NULL;
	power_info->power_setting_size = 0;
	power_info->power_down_setting_size = 0;

	if (o_ctrl->cam_ois_download_fw_in_advance) {
		mutex_lock(&o_ctrl->do_ioctl_ois);
		o_ctrl->ois_downloadfw_thread = NULL;
		o_ctrl->ois_download_fw_done = CAM_OIS_FW_NOT_DOWNLOAD;
		o_ctrl->ois_fd_have_close_state = CAM_OIS_IS_CLOSE;
		mutex_unlock(&o_ctrl->do_ioctl_ois);
	}

	o_ctrl->ois_power_state = CAM_OIS_POWER_OFF;
out:
	o_ctrl->ois_power_down_thread_state =
		CAM_OIS_POWER_DOWN_THREAD_STOPPED;
	mutex_unlock(&o_ctrl->ois_power_down_mutex);

	return rc;
}

/*
 * False once the subdevice has begun closing.  The controller stays
 * powered for a while past the close, so an ioctl that races it has to
 * be ignored rather than acted on.  Only the deferred download keeps the
 * controller alive across a close, so this is always true otherwise.
 */
static bool cam_ois_node_is_open(struct cam_ois_ctrl_t *o_ctrl)
{
	bool open;

	if (!o_ctrl->cam_ois_download_fw_in_advance)
		return true;

	mutex_lock(&o_ctrl->do_ioctl_ois);
	open = o_ctrl->ois_fd_have_close_state == CAM_OIS_IS_OPEN;
	mutex_unlock(&o_ctrl->do_ioctl_ois);

	return open;
}

/* Start the deferred power down, unless one is already pending. */
static void cam_ois_schedule_power_down(struct cam_ois_ctrl_t *o_ctrl)
{
	mutex_lock(&o_ctrl->ois_power_down_mutex);
	if (o_ctrl->ois_power_state == CAM_OIS_POWER_ON &&
		o_ctrl->ois_power_down_thread_state ==
			CAM_OIS_POWER_DOWN_THREAD_STOPPED) {
		struct task_struct *thread;

		o_ctrl->ois_power_down_thread_exit = false;
		thread = kthread_run(cam_ois_power_down_thread, o_ctrl,
				     "ois_power_down_thread");
		if (IS_ERR(thread)) {
			CAM_ERR(CAM_OIS,
				"failed to start the OIS power down: %ld",
				PTR_ERR(thread));
			mutex_unlock(&o_ctrl->ois_power_down_mutex);
			/* Nothing else will do it; power down now instead. */
			cam_ois_power_down_locked(o_ctrl);
			return;
		}
	} else {
		CAM_DBG(CAM_OIS,
			"ois type=%d, power state %d thread state %d",
			o_ctrl->ois_type, o_ctrl->ois_power_state,
			o_ctrl->ois_power_down_thread_state);
	}
	mutex_unlock(&o_ctrl->ois_power_down_mutex);
}

/* Power the controller down now, and record that it is down. */
static int cam_ois_power_down_locked(struct cam_ois_ctrl_t *o_ctrl)
{
	int rc;

	mutex_lock(&o_ctrl->ois_power_down_mutex);
	rc = cam_ois_power_down(o_ctrl);
	if (rc)
		CAM_ERR(CAM_OIS, "ois type=%d, power down failed: %d",
			o_ctrl->ois_type, rc);
	else
		o_ctrl->ois_power_state = CAM_OIS_POWER_OFF;
	mutex_unlock(&o_ctrl->ois_power_down_mutex);

	return rc;
}

/* Power the controller up, cancelling any deferred power down. */
static int cam_ois_power_up_locked(struct cam_ois_ctrl_t *o_ctrl)
{
	int rc = 0;

	mutex_lock(&o_ctrl->ois_power_down_mutex);
	o_ctrl->ois_power_down_thread_exit = true;
	if (o_ctrl->ois_power_state == CAM_OIS_POWER_OFF) {
		rc = cam_ois_power_up(o_ctrl);
		if (!rc)
			o_ctrl->ois_power_state = CAM_OIS_POWER_ON;
		else
			CAM_ERR(CAM_OIS, "ois type=%d, power up failed: %d",
				o_ctrl->ois_type, rc);
	}
	mutex_unlock(&o_ctrl->ois_power_down_mutex);

	return rc;
}
#else
static inline bool cam_ois_node_is_open(struct cam_ois_ctrl_t *o_ctrl)
{
	return true;
}
#endif /* CONFIG_ONEPLUS_CAMERA */

#ifdef CONFIG_ONEPLUS_CAMERA
/*
 * The OnSemi controllers need their digital and I/O rails as well as the
 * actuator rail, and the controller only answers once the digital rail
 * has settled.  The Qualcomm default drives VAF alone.
 */
static const struct cam_sensor_power_setting cam_ois_default_power_up[] = {
	{ .seq_type = SENSOR_VIO,  .seq_val = CAM_VIO,  .config_val = 1, },
	{ .seq_type = SENSOR_VAF,  .seq_val = CAM_VAF,  .config_val = 1, },
	{ .seq_type = SENSOR_VDIG, .seq_val = CAM_VDIG, .config_val = 1,
	  .delay = 10, },
};

static const struct cam_sensor_power_setting cam_ois_default_power_down[] = {
	{ .seq_type = SENSOR_VDIG, .seq_val = CAM_VDIG, .config_val = 0, },
	{ .seq_type = SENSOR_VIO,  .seq_val = CAM_VIO,  .config_val = 0, },
	{ .seq_type = SENSOR_VAF,  .seq_val = CAM_VAF,  .config_val = 0, },
};
#else
static const struct cam_sensor_power_setting cam_ois_default_power_up[] = {
	{ .seq_type = SENSOR_VAF, .seq_val = CAM_VAF, .config_val = 1,
	  .delay = 2, },
};

static const struct cam_sensor_power_setting cam_ois_default_power_down[] = {
	{ .seq_type = SENSOR_VAF, .seq_val = CAM_VAF, .config_val = 0, },
};
#endif

int32_t cam_ois_construct_default_power_setting(
	struct cam_sensor_power_ctrl_t *power_info)
{
	int rc = 0;

	power_info->power_setting =
		kmemdup(cam_ois_default_power_up,
			sizeof(cam_ois_default_power_up), GFP_KERNEL);
	if (!power_info->power_setting)
		return -ENOMEM;
	power_info->power_setting_size =
		ARRAY_SIZE(cam_ois_default_power_up);

	power_info->power_down_setting =
		kmemdup(cam_ois_default_power_down,
			sizeof(cam_ois_default_power_down), GFP_KERNEL);
	if (!power_info->power_down_setting) {
		rc = -ENOMEM;
		goto free_power_settings;
	}
	power_info->power_down_setting_size =
		ARRAY_SIZE(cam_ois_default_power_down);

	return rc;

free_power_settings:
	kfree(power_info->power_setting);
	power_info->power_setting = NULL;
	power_info->power_setting_size = 0;
	return rc;
}


/**
 * cam_ois_get_dev_handle - get device handle
 * @o_ctrl:     ctrl structure
 * @arg:        Camera control command argument
 *
 * Returns success or failure
 */
static int cam_ois_get_dev_handle(struct cam_ois_ctrl_t *o_ctrl,
	void *arg)
{
	struct cam_sensor_acquire_dev    ois_acq_dev;
	struct cam_create_dev_hdl        bridge_params;
	struct cam_control              *cmd = (struct cam_control *)arg;

	if (o_ctrl->bridge_intf.device_hdl != -1) {
		CAM_ERR(CAM_OIS, "Device is already acquired");
		return -EFAULT;
	}
	if (copy_from_user(&ois_acq_dev, u64_to_user_ptr(cmd->handle),
		sizeof(ois_acq_dev)))
		return -EFAULT;

	bridge_params.session_hdl = ois_acq_dev.session_handle;
	bridge_params.ops = &o_ctrl->bridge_intf.ops;
	bridge_params.v4l2_sub_dev_flag = 0;
	bridge_params.media_entity_flag = 0;
	bridge_params.priv = o_ctrl;

	ois_acq_dev.device_handle =
		cam_create_device_hdl(&bridge_params);
	if (ois_acq_dev.device_handle <= 0) {
		CAM_ERR(CAM_OIS, "Can not create device handle");
		return -EFAULT;
	}
	o_ctrl->bridge_intf.device_hdl = ois_acq_dev.device_handle;
	o_ctrl->bridge_intf.session_hdl = ois_acq_dev.session_handle;

	CAM_DBG(CAM_OIS, "Device Handle: %d", ois_acq_dev.device_handle);
	if (copy_to_user(u64_to_user_ptr(cmd->handle), &ois_acq_dev,
		sizeof(struct cam_sensor_acquire_dev))) {
		CAM_ERR(CAM_OIS, "ACQUIRE_DEV: copy to user failed");
		return -EFAULT;
	}
	return 0;
}

static int cam_ois_power_up(struct cam_ois_ctrl_t *o_ctrl)
{
	int                             rc = 0;
	struct cam_hw_soc_info          *soc_info =
		&o_ctrl->soc_info;
	struct cam_ois_soc_private *soc_private;
	struct cam_sensor_power_ctrl_t  *power_info;

	soc_private =
		(struct cam_ois_soc_private *)o_ctrl->soc_info.soc_private;
	power_info = &soc_private->power_info;

	if ((power_info->power_setting == NULL) &&
		(power_info->power_down_setting == NULL)) {
		CAM_INFO(CAM_OIS,
			"Using default power settings");
		rc = cam_ois_construct_default_power_setting(power_info);
		if (rc < 0) {
			CAM_ERR(CAM_OIS,
				"Construct default ois power setting failed.");
			return rc;
		}
	}

	/* Parse and fill vreg params for power up settings */
	rc = msm_camera_fill_vreg_params(
		soc_info,
		power_info->power_setting,
		power_info->power_setting_size);
	if (rc) {
		CAM_ERR(CAM_OIS,
			"failed to fill vreg params for power up rc:%d", rc);
		return rc;
	}

	/* Parse and fill vreg params for power down settings*/
	rc = msm_camera_fill_vreg_params(
		soc_info,
		power_info->power_down_setting,
		power_info->power_down_setting_size);
	if (rc) {
		CAM_ERR(CAM_OIS,
			"failed to fill vreg params for power down rc:%d", rc);
		return rc;
	}

	power_info->dev = soc_info->dev;

	rc = cam_sensor_core_power_up(power_info, soc_info);
	if (rc) {
		CAM_ERR(CAM_OIS, "failed in ois power up rc %d", rc);
		return rc;
	}

	rc = camera_io_init(&o_ctrl->io_master_info);
	if (rc)
		CAM_ERR(CAM_OIS, "cci_init failed: rc: %d", rc);

#ifdef CONFIG_ONEPLUS_CAMERA
	InitOIS(o_ctrl);
#endif

	return rc;
}

/**
 * cam_ois_power_down - power down OIS device
 * @o_ctrl:     ctrl structure
 *
 * Returns success or failure
 */
static int cam_ois_power_down(struct cam_ois_ctrl_t *o_ctrl)
{
	int32_t                         rc = 0;
	struct cam_sensor_power_ctrl_t  *power_info;
	struct cam_hw_soc_info          *soc_info =
		&o_ctrl->soc_info;
	struct cam_ois_soc_private *soc_private;

	if (!o_ctrl) {
		CAM_ERR(CAM_OIS, "failed: o_ctrl %pK", o_ctrl);
		return -EINVAL;
	}

	soc_private =
		(struct cam_ois_soc_private *)o_ctrl->soc_info.soc_private;
	power_info = &soc_private->power_info;
	soc_info = &o_ctrl->soc_info;

	if (!power_info) {
		CAM_ERR(CAM_OIS, "failed: power_info %pK", power_info);
		return -EINVAL;
	}

#ifdef CONFIG_ONEPLUS_CAMERA
	DeinitOIS(o_ctrl);
#endif

	rc = cam_sensor_util_power_down(power_info, soc_info);
	if (rc) {
		CAM_ERR(CAM_OIS, "power down the core is failed:%d", rc);
		return rc;
	}

	camera_io_release(&o_ctrl->io_master_info);

	return rc;
}

static int cam_ois_apply_settings(struct cam_ois_ctrl_t *o_ctrl,
	struct i2c_settings_array *i2c_set)
{
	struct i2c_settings_list *i2c_list;
	int32_t rc = 0;
	uint32_t i, size;

	if (o_ctrl == NULL || i2c_set == NULL) {
		CAM_ERR(CAM_OIS, "Invalid Args");
		return -EINVAL;
	}

	if (i2c_set->is_settings_valid != 1) {
		CAM_ERR(CAM_OIS, " Invalid settings");
		return -EINVAL;
	}

	list_for_each_entry(i2c_list,
		&(i2c_set->list_head), list) {
		if (i2c_list->op_code ==  CAM_SENSOR_I2C_WRITE_RANDOM) {
			rc = camera_io_dev_write(&(o_ctrl->io_master_info),
				&(i2c_list->i2c_settings), false);
			if (rc < 0) {
				CAM_ERR(CAM_OIS,
					"Failed in Applying i2c wrt settings");
				return rc;
			}
		} else if (i2c_list->op_code == CAM_SENSOR_I2C_POLL) {
			size = i2c_list->i2c_settings.size;
			for (i = 0; i < size; i++) {
				rc = camera_io_dev_poll(
				&(o_ctrl->io_master_info),
				i2c_list->i2c_settings.reg_setting[i].reg_addr,
				i2c_list->i2c_settings.reg_setting[i].reg_data,
				i2c_list->i2c_settings.reg_setting[i].data_mask,
				i2c_list->i2c_settings.addr_type,
				i2c_list->i2c_settings.data_type,
				i2c_list->i2c_settings.reg_setting[i].delay);
				if (rc < 0) {
					CAM_ERR(CAM_OIS,
						"i2c poll apply setting Fail");
					return rc;
				}
			}
		}
	}

	return rc;
}

static int cam_ois_slaveInfo_pkt_parser(struct cam_ois_ctrl_t *o_ctrl,
	uint32_t *cmd_buf, size_t len)
{
	int32_t rc = 0;
	struct cam_cmd_ois_info *ois_info;

	if (!o_ctrl || !cmd_buf || len < sizeof(struct cam_cmd_ois_info)) {
		CAM_ERR(CAM_OIS, "Invalid Args");
		return -EINVAL;
	}

	ois_info = (struct cam_cmd_ois_info *)cmd_buf;
	if (o_ctrl->io_master_info.master_type == CCI_MASTER) {
		o_ctrl->io_master_info.cci_client->i2c_freq_mode =
			ois_info->i2c_freq_mode;
		o_ctrl->io_master_info.cci_client->sid =
			ois_info->slave_addr >> 1;
		o_ctrl->ois_fw_flag = ois_info->ois_fw_flag;
		o_ctrl->is_ois_calib = ois_info->is_ois_calib;
		memcpy(o_ctrl->ois_name, ois_info->ois_name, OIS_NAME_LEN);
		o_ctrl->ois_name[OIS_NAME_LEN - 1] = '\0';
		o_ctrl->io_master_info.cci_client->retries = 3;
		o_ctrl->io_master_info.cci_client->id_map = 0;
		memcpy(&(o_ctrl->opcode), &(ois_info->opcode),
			sizeof(struct cam_ois_opcode));
		CAM_DBG(CAM_OIS, "Slave addr: 0x%x Freq Mode: %d",
			ois_info->slave_addr, ois_info->i2c_freq_mode);
	} else if (o_ctrl->io_master_info.master_type == I2C_MASTER) {
		o_ctrl->io_master_info.client->addr = ois_info->slave_addr;
		CAM_DBG(CAM_OIS, "Slave addr: 0x%x", ois_info->slave_addr);
	} else {
		CAM_ERR(CAM_OIS, "Invalid Master type : %d",
			o_ctrl->io_master_info.master_type);
		rc = -EINVAL;
	}

	return rc;
}

static int cam_ois_fw_download(struct cam_ois_ctrl_t *o_ctrl)
{
	uint16_t                           total_bytes = 0;
	uint8_t                           *ptr = NULL;
	int32_t                            rc = 0, cnt;
	uint32_t                           fw_size;
	const struct firmware             *fw = NULL;
	const char                        *fw_name_prog = NULL;
	const char                        *fw_name_coeff = NULL;
	char                               name_prog[32] = {0};
	char                               name_coeff[32] = {0};
	struct device                     *dev = &(o_ctrl->pdev->dev);
	struct cam_sensor_i2c_reg_setting  i2c_reg_setting;
	struct page                       *page = NULL;

	if (!o_ctrl) {
		CAM_ERR(CAM_OIS, "Invalid Args");
		return -EINVAL;
	}

	snprintf(name_coeff, 32, "%s.coeff", o_ctrl->ois_name);

	snprintf(name_prog, 32, "%s.prog", o_ctrl->ois_name);

	/* cast pointer as const pointer*/
	fw_name_prog = name_prog;
	fw_name_coeff = name_coeff;

	/* Load FW */
	rc = request_firmware(&fw, fw_name_prog, dev);
	if (rc) {
		CAM_ERR(CAM_OIS, "Failed to locate %s", fw_name_prog);
		return rc;
	}

	total_bytes = fw->size;
	i2c_reg_setting.addr_type = CAMERA_SENSOR_I2C_TYPE_BYTE;
	i2c_reg_setting.data_type = CAMERA_SENSOR_I2C_TYPE_BYTE;
	i2c_reg_setting.size = total_bytes;
	i2c_reg_setting.delay = 0;
	fw_size = PAGE_ALIGN(sizeof(struct cam_sensor_i2c_reg_array) *
		total_bytes) >> PAGE_SHIFT;
	page = cma_alloc(dev_get_cma_area((o_ctrl->soc_info.dev)),
		fw_size, 0, GFP_KERNEL);
	if (!page) {
		CAM_ERR(CAM_OIS, "Failed in allocating i2c_array");
		release_firmware(fw);
		return -ENOMEM;
	}

	i2c_reg_setting.reg_setting = (struct cam_sensor_i2c_reg_array *) (
		page_address(page));

	for (cnt = 0, ptr = (uint8_t *)fw->data; cnt < total_bytes;
		cnt++, ptr++) {
		i2c_reg_setting.reg_setting[cnt].reg_addr =
			o_ctrl->opcode.prog;
		i2c_reg_setting.reg_setting[cnt].reg_data = *ptr;
		i2c_reg_setting.reg_setting[cnt].delay = 0;
		i2c_reg_setting.reg_setting[cnt].data_mask = 0;
	}

	rc = camera_io_dev_write_continuous(&(o_ctrl->io_master_info),
		&i2c_reg_setting, 1, false);
	if (rc < 0) {
		CAM_ERR(CAM_OIS, "OIS FW download failed %d", rc);
		goto release_firmware;
	}
	cma_release(dev_get_cma_area((o_ctrl->soc_info.dev)),
		page, fw_size);
	page = NULL;
	fw_size = 0;
	release_firmware(fw);

	rc = request_firmware(&fw, fw_name_coeff, dev);
	if (rc) {
		CAM_ERR(CAM_OIS, "Failed to locate %s", fw_name_coeff);
		return rc;
	}

	total_bytes = fw->size;
	i2c_reg_setting.addr_type = CAMERA_SENSOR_I2C_TYPE_BYTE;
	i2c_reg_setting.data_type = CAMERA_SENSOR_I2C_TYPE_BYTE;
	i2c_reg_setting.size = total_bytes;
	i2c_reg_setting.delay = 0;
	fw_size = PAGE_ALIGN(sizeof(struct cam_sensor_i2c_reg_array) *
		total_bytes) >> PAGE_SHIFT;
	page = cma_alloc(dev_get_cma_area((o_ctrl->soc_info.dev)),
		fw_size, 0, GFP_KERNEL);
	if (!page) {
		CAM_ERR(CAM_OIS, "Failed in allocating i2c_array");
		release_firmware(fw);
		return -ENOMEM;
	}

	i2c_reg_setting.reg_setting = (struct cam_sensor_i2c_reg_array *) (
		page_address(page));

	for (cnt = 0, ptr = (uint8_t *)fw->data; cnt < total_bytes;
		cnt++, ptr++) {
		i2c_reg_setting.reg_setting[cnt].reg_addr =
			o_ctrl->opcode.coeff;
		i2c_reg_setting.reg_setting[cnt].reg_data = *ptr;
		i2c_reg_setting.reg_setting[cnt].delay = 0;
		i2c_reg_setting.reg_setting[cnt].data_mask = 0;
	}

	rc = camera_io_dev_write_continuous(&(o_ctrl->io_master_info),
		&i2c_reg_setting, 1, false);
	if (rc < 0)
		CAM_ERR(CAM_OIS, "OIS FW download failed %d", rc);

release_firmware:
	cma_release(dev_get_cma_area((o_ctrl->soc_info.dev)),
		page, fw_size);
	release_firmware(fw);

	return rc;
}

#ifdef CONFIG_ONEPLUS_CAMERA
/*
 * The OnSemi controllers do not run from the firmware image
 * cam_ois_fw_download() sends; they are programmed by the vendor
 * download sequence, which picks its image from the module and actuator
 * vendors the acquire packet reports.
 */
static int cam_ois_download_firmware(struct cam_ois_ctrl_t *o_ctrl)
{
	int rc;

	if (!strstr(o_ctrl->ois_name, "lc898"))
		return cam_ois_fw_download(o_ctrl);

	o_ctrl->ois_module_vendor = (o_ctrl->opcode.pheripheral & 0xFF00) >> 8;
	o_ctrl->ois_actuator_vendor = o_ctrl->opcode.pheripheral & 0xFF;

	if (!o_ctrl->cam_ois_download_fw_in_advance)
		return DownloadFW(o_ctrl);

	/*
	 * The download may already have been done by the thread the
	 * factory-test power up starts, in which case the controller is
	 * ready and downloading again would only cost a second of shutter
	 * lag.
	 */
	mutex_lock(&o_ctrl->do_ioctl_ois);
	if (o_ctrl->ois_download_fw_done == CAM_OIS_FW_DOWNLOAD_DONE) {
		mutex_unlock(&o_ctrl->do_ioctl_ois);
		CAM_DBG(CAM_OIS, "OIS firmware already downloaded");
		return 0;
	}

	rc = DownloadFW(o_ctrl);
	o_ctrl->ois_download_fw_done = rc ? CAM_OIS_FW_NOT_DOWNLOAD :
					    CAM_OIS_FW_DOWNLOAD_DONE;
	mutex_unlock(&o_ctrl->do_ioctl_ois);

	return rc;
}
#else
static int cam_ois_download_firmware(struct cam_ois_ctrl_t *o_ctrl)
{
	return cam_ois_fw_download(o_ctrl);
}
#endif


/**
 * cam_ois_pkt_parse - Parse csl packet
 * @o_ctrl:     ctrl structure
 * @arg:        Camera control command argument
 *
 * Returns success or failure
 */
static int cam_ois_pkt_parse(struct cam_ois_ctrl_t *o_ctrl, void *arg)
{
	int32_t                         rc = 0;
	int32_t                         i = 0;
	uint32_t                        total_cmd_buf_in_bytes = 0;
	struct common_header           *cmm_hdr = NULL;
	uintptr_t                       generic_ptr;
	struct cam_control             *ioctl_ctrl = NULL;
	struct cam_config_dev_cmd       dev_config;
	struct i2c_settings_array      *i2c_reg_settings = NULL;
	struct cam_cmd_buf_desc        *cmd_desc = NULL;
	uintptr_t                       generic_pkt_addr;
	size_t                          pkt_len;
	size_t                          remain_len = 0;
	struct cam_packet              *csl_packet = NULL;
	size_t                          len_of_buff = 0;
	uint32_t                       *offset = NULL, *cmd_buf;
	struct cam_ois_soc_private     *soc_private =
		(struct cam_ois_soc_private *)o_ctrl->soc_info.soc_private;
	struct cam_sensor_power_ctrl_t  *power_info = &soc_private->power_info;

	ioctl_ctrl = (struct cam_control *)arg;
	if (copy_from_user(&dev_config,
		u64_to_user_ptr(ioctl_ctrl->handle),
		sizeof(dev_config)))
		return -EFAULT;
	rc = cam_mem_get_cpu_buf(dev_config.packet_handle,
		&generic_pkt_addr, &pkt_len);
	if (rc) {
		CAM_ERR(CAM_OIS,
			"error in converting command Handle Error: %d", rc);
		return rc;
	}

	remain_len = pkt_len;
	if ((sizeof(struct cam_packet) > pkt_len) ||
		((size_t)dev_config.offset >= pkt_len -
		sizeof(struct cam_packet))) {
		CAM_ERR(CAM_OIS,
			"Inval cam_packet strut size: %zu, len_of_buff: %zu",
			 sizeof(struct cam_packet), pkt_len);
		cam_mem_put_cpu_buf(dev_config.packet_handle);
		return -EINVAL;
	}

	remain_len -= (size_t)dev_config.offset;
	csl_packet = (struct cam_packet *)
		(generic_pkt_addr + (uint32_t)dev_config.offset);

	if (cam_packet_util_validate_packet(csl_packet,
		remain_len)) {
		CAM_ERR(CAM_OIS, "Invalid packet params");
		cam_mem_put_cpu_buf(dev_config.packet_handle);
		return -EINVAL;
	}


	switch (csl_packet->header.op_code & 0xFFFFFF) {
	case CAM_OIS_PACKET_OPCODE_INIT:
		offset = (uint32_t *)&csl_packet->payload;
		offset += (csl_packet->cmd_buf_offset / sizeof(uint32_t));
		cmd_desc = (struct cam_cmd_buf_desc *)(offset);

		/* Loop through multiple command buffers */
		for (i = 0; i < csl_packet->num_cmd_buf; i++) {
			total_cmd_buf_in_bytes = cmd_desc[i].length;
			if (!total_cmd_buf_in_bytes)
				continue;

			rc = cam_mem_get_cpu_buf(cmd_desc[i].mem_handle,
				&generic_ptr, &len_of_buff);
			if (rc < 0) {
				CAM_ERR(CAM_OIS, "Failed to get cpu buf : 0x%x",
					cmd_desc[i].mem_handle);
				cam_mem_put_cpu_buf(dev_config.packet_handle);
				return rc;
			}
			cmd_buf = (uint32_t *)generic_ptr;
			if (!cmd_buf) {
				CAM_ERR(CAM_OIS, "invalid cmd buf");
				cam_mem_put_cpu_buf(cmd_desc[i].mem_handle);
				cam_mem_put_cpu_buf(dev_config.packet_handle);
				return -EINVAL;
			}

			if ((len_of_buff < sizeof(struct common_header)) ||
				(cmd_desc[i].offset > (len_of_buff -
				sizeof(struct common_header)))) {
				CAM_ERR(CAM_OIS,
					"Invalid length for sensor cmd");
				cam_mem_put_cpu_buf(cmd_desc[i].mem_handle);
				cam_mem_put_cpu_buf(dev_config.packet_handle);
				return -EINVAL;
			}
			remain_len = len_of_buff - cmd_desc[i].offset;
			cmd_buf += cmd_desc[i].offset / sizeof(uint32_t);
			cmm_hdr = (struct common_header *)cmd_buf;

			switch (cmm_hdr->cmd_type) {
			case CAMERA_SENSOR_CMD_TYPE_I2C_INFO:
				rc = cam_ois_slaveInfo_pkt_parser(
					o_ctrl, cmd_buf, remain_len);
				if (rc < 0) {
					CAM_ERR(CAM_OIS,
					"Failed in parsing slave info");
					cam_mem_put_cpu_buf(
						cmd_desc[i].mem_handle);
					cam_mem_put_cpu_buf(
						dev_config.packet_handle);
					return rc;
				}
				break;
			case CAMERA_SENSOR_CMD_TYPE_PWR_UP:
			case CAMERA_SENSOR_CMD_TYPE_PWR_DOWN:
				CAM_DBG(CAM_OIS,
					"Received power settings buffer");
#ifdef CONFIG_ONEPLUS_CAMERA
				/*
				 * A deferred power down still owns the
				 * current sequence; replacing it now would
				 * free the settings that thread is about to
				 * apply.
				 */
				mutex_lock(&o_ctrl->ois_power_down_mutex);
				if (o_ctrl->ois_power_state != CAM_OIS_POWER_OFF) {
					mutex_unlock(&o_ctrl->ois_power_down_mutex);
					break;
				}
#endif
				rc = cam_sensor_update_power_settings(
					cmd_buf,
					total_cmd_buf_in_bytes,
					power_info, remain_len);
#ifdef CONFIG_ONEPLUS_CAMERA
				mutex_unlock(&o_ctrl->ois_power_down_mutex);
#endif
				if (rc) {
					CAM_ERR(CAM_OIS,
					"Failed: parse power settings");
					cam_mem_put_cpu_buf(
						cmd_desc[i].mem_handle);
					cam_mem_put_cpu_buf(
						dev_config.packet_handle);
					return rc;
				}
				break;
			default:
			if (o_ctrl->i2c_init_data.is_settings_valid == 0) {
				CAM_DBG(CAM_OIS,
				"Received init settings");
				i2c_reg_settings =
					&(o_ctrl->i2c_init_data);
				i2c_reg_settings->is_settings_valid = 1;
				i2c_reg_settings->request_id = 0;
				rc = cam_sensor_i2c_command_parser(
					&o_ctrl->io_master_info,
					i2c_reg_settings,
					&cmd_desc[i], 1, NULL);
				if (rc < 0) {
					CAM_ERR(CAM_OIS,
					"init parsing failed: %d", rc);
					cam_mem_put_cpu_buf(
						cmd_desc[i].mem_handle);
					cam_mem_put_cpu_buf(
						dev_config.packet_handle);
					return rc;
				}
			} else if ((o_ctrl->is_ois_calib != 0) &&
				(o_ctrl->i2c_calib_data.is_settings_valid ==
				0)) {
				CAM_DBG(CAM_OIS,
					"Received calib settings");
				i2c_reg_settings = &(o_ctrl->i2c_calib_data);
				i2c_reg_settings->is_settings_valid = 1;
				i2c_reg_settings->request_id = 0;
				rc = cam_sensor_i2c_command_parser(
					&o_ctrl->io_master_info,
					i2c_reg_settings,
					&cmd_desc[i], 1, NULL);
				if (rc < 0) {
					CAM_ERR(CAM_OIS,
						"Calib parsing failed: %d", rc);
					cam_mem_put_cpu_buf(
						cmd_desc[i].mem_handle);
					cam_mem_put_cpu_buf(
						dev_config.packet_handle);
					return rc;
				}
			}
			break;
			}
			cam_mem_put_cpu_buf(cmd_desc[i].mem_handle);
		}

		if (o_ctrl->cam_ois_state != CAM_OIS_CONFIG) {
#ifdef CONFIG_ONEPLUS_CAMERA
			rc = cam_ois_power_up_locked(o_ctrl);
#else
			rc = cam_ois_power_up(o_ctrl);
#endif
			if (rc) {
				CAM_ERR(CAM_OIS, " OIS Power up failed");
				cam_mem_put_cpu_buf(dev_config.packet_handle);
				return rc;
			}
			o_ctrl->cam_ois_state = CAM_OIS_CONFIG;
		}

		if (o_ctrl->ois_fw_flag) {
			CAM_TRACE_BEGIN("%d_%d_%s Download FW", o_ctrl->cci_num,
					o_ctrl->cci_i2c_master,
					o_ctrl->ois_name);
			rc = cam_ois_download_firmware(o_ctrl);
			CAM_TRACE_END();
			if (rc) {
				CAM_ERR(CAM_OIS, "Failed OIS FW Download");
				goto pwr_dwn;
			}
		}

		rc = cam_ois_apply_settings(o_ctrl, &o_ctrl->i2c_init_data);
		if ((rc == -EAGAIN) &&
			(o_ctrl->io_master_info.master_type == CCI_MASTER)) {
			CAM_WARN(CAM_OIS,
				"CCI HW is restting: Reapplying INIT settings");
			usleep_range(CAM_SENSOR_CCI_RESET_DELAY_US,
					CAM_SENSOR_CCI_RESET_DELAY_MAX_US);
			rc = cam_ois_apply_settings(o_ctrl,
				&o_ctrl->i2c_init_data);
		}
		if (rc < 0) {
			CAM_ERR(CAM_OIS,
				"Cannot apply Init settings: rc = %d",
				rc);
			goto pwr_dwn;
		}

		if (o_ctrl->is_ois_calib) {
			rc = cam_ois_apply_settings(o_ctrl,
				&o_ctrl->i2c_calib_data);
			if (rc) {
				CAM_ERR(CAM_OIS, "Cannot apply calib data");
				goto pwr_dwn;
			}
		}

		rc = delete_request(&o_ctrl->i2c_init_data);
		if (rc < 0) {
			CAM_WARN(CAM_OIS,
				"Fail deleting Init data: rc: %d", rc);
			rc = 0;
		}
		rc = delete_request(&o_ctrl->i2c_calib_data);
		if (rc < 0) {
			CAM_WARN(CAM_OIS,
				"Fail deleting Calibration data: rc: %d", rc);
			rc = 0;
		}
		break;
	case CAM_OIS_PACKET_OPCODE_OIS_CONTROL:
		if (o_ctrl->cam_ois_state < CAM_OIS_CONFIG) {
			rc = -EINVAL;
			CAM_WARN(CAM_OIS,
				"Not in right state to control OIS: %d",
				o_ctrl->cam_ois_state);
			cam_mem_put_cpu_buf(dev_config.packet_handle);
			return rc;
		}
		offset = (uint32_t *)&csl_packet->payload;
		offset += (csl_packet->cmd_buf_offset / sizeof(uint32_t));
		cmd_desc = (struct cam_cmd_buf_desc *)(offset);
		i2c_reg_settings = &(o_ctrl->i2c_mode_data);
		i2c_reg_settings->is_settings_valid = 1;
		i2c_reg_settings->request_id = 0;
		rc = cam_sensor_i2c_command_parser(&o_ctrl->io_master_info,
			i2c_reg_settings,
			cmd_desc, 1, NULL);
		if (rc < 0) {
			CAM_ERR(CAM_OIS, "OIS pkt parsing failed: %d", rc);
			cam_mem_put_cpu_buf(dev_config.packet_handle);
			return rc;
		}

#ifdef CONFIG_ONEPLUS_CAMERA
		if (!IsOISReady(o_ctrl))
			CAM_WARN(CAM_OIS,
				"OIS is not ready, mode settings may fail");

		o_ctrl->ois_poll_thread_control_cmd = CAM_OIS_START_POLL_THREAD;
		OISControl(o_ctrl);
#endif

		rc = cam_ois_apply_settings(o_ctrl, i2c_reg_settings);
		if (rc < 0) {
			CAM_ERR(CAM_OIS, "Cannot apply mode settings");
			cam_mem_put_cpu_buf(dev_config.packet_handle);
			return rc;
		}

		rc = delete_request(i2c_reg_settings);
		if (rc < 0) {
			CAM_ERR(CAM_OIS,
				"Fail deleting Mode data: rc: %d", rc);
			cam_mem_put_cpu_buf(dev_config.packet_handle);
			return rc;
		}
		break;
	case CAM_OIS_PACKET_OPCODE_READ: {
		struct cam_buf_io_cfg *io_cfg;
		struct i2c_settings_array i2c_read_settings;

		if (o_ctrl->cam_ois_state < CAM_OIS_CONFIG) {
			rc = -EINVAL;
			CAM_WARN(CAM_OIS,
				"Not in right state to read OIS: %d",
				o_ctrl->cam_ois_state);
			cam_mem_put_cpu_buf(dev_config.packet_handle);
			return rc;
		}
		CAM_DBG(CAM_OIS, "number of I/O configs: %d:",
			csl_packet->num_io_configs);
		if (csl_packet->num_io_configs == 0) {
			CAM_ERR(CAM_OIS, "No I/O configs to process");
			rc = -EINVAL;
			cam_mem_put_cpu_buf(dev_config.packet_handle);
			return rc;
		}

		INIT_LIST_HEAD(&(i2c_read_settings.list_head));

		io_cfg = (struct cam_buf_io_cfg *) ((uint8_t *)
			&csl_packet->payload +
			csl_packet->io_configs_offset);

		if (io_cfg == NULL) {
			CAM_ERR(CAM_OIS, "I/O config is invalid(NULL)");
			rc = -EINVAL;
			cam_mem_put_cpu_buf(dev_config.packet_handle);
			return rc;
		}

		offset = (uint32_t *)&csl_packet->payload;
		offset += (csl_packet->cmd_buf_offset / sizeof(uint32_t));
		cmd_desc = (struct cam_cmd_buf_desc *)(offset);
		i2c_read_settings.is_settings_valid = 1;
		i2c_read_settings.request_id = 0;
		rc = cam_sensor_i2c_command_parser(&o_ctrl->io_master_info,
			&i2c_read_settings,
			cmd_desc, 1, io_cfg);
		if (rc < 0) {
			CAM_ERR(CAM_OIS, "OIS read pkt parsing failed: %d", rc);
			cam_mem_put_cpu_buf(dev_config.packet_handle);
			return rc;
		}

		rc = cam_sensor_i2c_read_data(
			&i2c_read_settings,
			&o_ctrl->io_master_info);
		if (rc < 0) {
			CAM_ERR(CAM_OIS, "cannot read data rc: %d", rc);
			delete_request(&i2c_read_settings);
			cam_mem_put_cpu_buf(dev_config.packet_handle);
			return rc;
		}

		rc = delete_request(&i2c_read_settings);
		if (rc < 0) {
			CAM_ERR(CAM_OIS,
				"Failed in deleting the read settings");
			cam_mem_put_cpu_buf(dev_config.packet_handle);
			return rc;
		}
		break;
	}
	default:
		CAM_ERR(CAM_OIS, "Invalid Opcode: %d",
			(csl_packet->header.op_code & 0xFFFFFF));
		cam_mem_put_cpu_buf(dev_config.packet_handle);
		return -EINVAL;
	}

	if (!rc) {
		cam_mem_put_cpu_buf(dev_config.packet_handle);
		return rc;
	}
pwr_dwn:
	cam_mem_put_cpu_buf(dev_config.packet_handle);
#ifdef CONFIG_ONEPLUS_CAMERA
	/*
	 * Every other transition records the power state, and the deferred
	 * power down and the next power up both key off it; powering down
	 * behind its back would leave the controller off but marked on.
	 */
	cam_ois_power_down_locked(o_ctrl);
#else
	cam_ois_power_down(o_ctrl);
#endif
	return rc;
}

#ifdef CONFIG_ONEPLUS_CAMERA
/* The controller answers here until an acquire packet describes it. */
#define CAM_OIS_DEFAULT_SLAVE_ADDR	0x7c
#define CAM_OIS_DEFAULT_RETRIES		3

static int cam_ois_download_fw_thread(void *arg)
{
	struct cam_ois_ctrl_t *o_ctrl = arg;
	int rc = 0;

	mutex_lock(&o_ctrl->ois_mutex);
	o_ctrl->io_master_info.cci_client->sid =
		CAM_OIS_DEFAULT_SLAVE_ADDR >> 1;
	o_ctrl->io_master_info.cci_client->i2c_freq_mode = I2C_FAST_PLUS_MODE;
	o_ctrl->io_master_info.cci_client->retries = CAM_OIS_DEFAULT_RETRIES;
	o_ctrl->io_master_info.cci_client->id_map = 0;

	if (o_ctrl->cam_ois_state != CAM_OIS_CONFIG) {
		rc = cam_ois_power_up_locked(o_ctrl);
		if (rc) {
			mutex_unlock(&o_ctrl->ois_mutex);
			return rc;
		}
		o_ctrl->cam_ois_state = CAM_OIS_CONFIG;
	}
	mutex_unlock(&o_ctrl->ois_mutex);

	return cam_ois_download_firmware(o_ctrl);
}

/*
 * Download the firmware before the camera HAL asks for it, so that the
 * first still capture of a session does not wait for it.  If the
 * controller is still powered from a previous capture there is nothing
 * to do beyond cancelling the deferred power down.
 */
int cam_ois_start_fw_download(struct cam_ois_ctrl_t *o_ctrl)
{
	int rc;

	mutex_lock(&o_ctrl->ois_power_down_mutex);
	if (o_ctrl->ois_power_state == CAM_OIS_POWER_ON) {
		o_ctrl->ois_power_down_thread_exit = true;
		mutex_unlock(&o_ctrl->ois_power_down_mutex);
		CAM_DBG(CAM_OIS, "OIS is already powered, keeping it up");
		return 0;
	}

	if (o_ctrl->ois_downloadfw_thread) {
		mutex_unlock(&o_ctrl->ois_power_down_mutex);
		CAM_DBG(CAM_OIS, "OIS firmware download is already running");
		return 0;
	}

	/*
	 * Spawned under the same lock as the test above: two callers that
	 * both saw the controller powered off would otherwise both start a
	 * download, and the second would overwrite the first's thread.
	 */
	o_ctrl->ois_downloadfw_thread =
		kthread_run(cam_ois_download_fw_thread, o_ctrl, "%s",
			    o_ctrl->ois_name);
	if (IS_ERR(o_ctrl->ois_downloadfw_thread)) {
		rc = PTR_ERR(o_ctrl->ois_downloadfw_thread);
		o_ctrl->ois_downloadfw_thread = NULL;
		mutex_unlock(&o_ctrl->ois_power_down_mutex);
		CAM_ERR(CAM_OIS, "failed to start firmware download: %d", rc);
		return rc;
	}
	mutex_unlock(&o_ctrl->ois_power_down_mutex);

	mutex_lock(&o_ctrl->do_ioctl_ois);
	o_ctrl->ois_fd_have_close_state = CAM_OIS_IS_OPEN;
	mutex_unlock(&o_ctrl->do_ioctl_ois);

	return 0;
}

/*
 * Stop a deferred power down and make sure the controller is off, for a
 * caller that is about to free o_ctrl.
 */
void cam_ois_flush_power_down(struct cam_ois_ctrl_t *o_ctrl)
{
	mutex_lock(&o_ctrl->ois_power_down_mutex);
	o_ctrl->ois_power_down_thread_exit = true;
	mutex_unlock(&o_ctrl->ois_power_down_mutex);

	while (READ_ONCE(o_ctrl->ois_power_down_thread_state) !=
		CAM_OIS_POWER_DOWN_THREAD_STOPPED)
		msleep(OIS_POWER_DOWN_POLL_MS);

	if (o_ctrl->ois_power_state == CAM_OIS_POWER_ON)
		cam_ois_power_down_locked(o_ctrl);
}
#endif /* CONFIG_ONEPLUS_CAMERA */

void cam_ois_shutdown(struct cam_ois_ctrl_t *o_ctrl)
{
	int rc = 0;
#ifndef CONFIG_ONEPLUS_CAMERA
	struct cam_ois_soc_private *soc_private =
		(struct cam_ois_soc_private *)o_ctrl->soc_info.soc_private;
	struct cam_sensor_power_ctrl_t *power_info = &soc_private->power_info;
#endif

#ifdef CONFIG_ONEPLUS_CAMERA
	o_ctrl->ois_poll_thread_control_cmd = CAM_OIS_STOP_POLL_THREAD;
	OISControl(o_ctrl);
#endif

	if (o_ctrl->cam_ois_state == CAM_OIS_INIT)
		return;

	if (o_ctrl->cam_ois_state >= CAM_OIS_CONFIG) {
#ifdef CONFIG_ONEPLUS_CAMERA
		cam_ois_schedule_power_down(o_ctrl);
#else
		rc = cam_ois_power_down(o_ctrl);
		if (rc < 0)
			CAM_ERR(CAM_OIS, "OIS Power down failed");
#endif
		o_ctrl->cam_ois_state = CAM_OIS_ACQUIRE;
	}

	if (o_ctrl->cam_ois_state >= CAM_OIS_ACQUIRE) {
		rc = cam_destroy_device_hdl(o_ctrl->bridge_intf.device_hdl);
		if (rc < 0)
			CAM_ERR(CAM_OIS, "destroying the device hdl");
		o_ctrl->bridge_intf.device_hdl = -1;
		o_ctrl->bridge_intf.link_hdl = -1;
		o_ctrl->bridge_intf.session_hdl = -1;
	}

	if (o_ctrl->i2c_mode_data.is_settings_valid == 1)
		delete_request(&o_ctrl->i2c_mode_data);

	if (o_ctrl->i2c_calib_data.is_settings_valid == 1)
		delete_request(&o_ctrl->i2c_calib_data);

	if (o_ctrl->i2c_init_data.is_settings_valid == 1)
		delete_request(&o_ctrl->i2c_init_data);

#ifndef CONFIG_ONEPLUS_CAMERA
	/* The deferred power down owns these until it has run. */
	kfree(power_info->power_setting);
	kfree(power_info->power_down_setting);
	power_info->power_setting = NULL;
	power_info->power_down_setting = NULL;
	power_info->power_down_setting_size = 0;
	power_info->power_setting_size = 0;
#endif

	o_ctrl->cam_ois_state = CAM_OIS_INIT;
}

/**
 * cam_ois_driver_cmd - Handle ois cmds
 * @e_ctrl:     ctrl structure
 * @arg:        Camera control command argument
 *
 * Returns success or failure
 */
int cam_ois_driver_cmd(struct cam_ois_ctrl_t *o_ctrl, void *arg)
{
	int                              rc = 0;
	struct cam_ois_query_cap_t       ois_cap = {0};
	struct cam_control              *cmd = (struct cam_control *)arg;
#ifndef CONFIG_ONEPLUS_CAMERA
	struct cam_ois_soc_private      *soc_private = NULL;
	struct cam_sensor_power_ctrl_t  *power_info = NULL;
#endif

	if (!o_ctrl || !cmd) {
		CAM_ERR(CAM_OIS, "Invalid arguments");
		return -EINVAL;
	}

	if (cmd->handle_type != CAM_HANDLE_USER_POINTER) {
		CAM_ERR(CAM_OIS, "Invalid handle type: %d",
			cmd->handle_type);
		return -EINVAL;
	}

#ifndef CONFIG_ONEPLUS_CAMERA
	soc_private =
		(struct cam_ois_soc_private *)o_ctrl->soc_info.soc_private;
	power_info = &soc_private->power_info;
#endif

	mutex_lock(&(o_ctrl->ois_mutex));
	switch (cmd->op_code) {
	case CAM_QUERY_CAP:
		ois_cap.slot_info = o_ctrl->soc_info.index;

		if (copy_to_user(u64_to_user_ptr(cmd->handle),
			&ois_cap,
			sizeof(struct cam_ois_query_cap_t))) {
			CAM_ERR(CAM_OIS, "Failed Copy to User");
			rc = -EFAULT;
			goto release_mutex;
		}
		CAM_DBG(CAM_OIS, "ois_cap: ID: %d", ois_cap.slot_info);
		break;
	case CAM_ACQUIRE_DEV:
#ifdef CONFIG_ONEPLUS_CAMERA
		if (o_ctrl->cam_ois_download_fw_in_advance) {
			mutex_lock(&o_ctrl->ois_power_down_mutex);
			if (o_ctrl->ois_power_state == CAM_OIS_POWER_ON)
				o_ctrl->ois_power_down_thread_exit = true;
			mutex_unlock(&o_ctrl->ois_power_down_mutex);

			mutex_lock(&o_ctrl->do_ioctl_ois);
			o_ctrl->ois_fd_have_close_state = CAM_OIS_IS_OPEN;
			mutex_unlock(&o_ctrl->do_ioctl_ois);
		}
#endif
		rc = cam_ois_get_dev_handle(o_ctrl, arg);
		if (rc) {
			CAM_ERR(CAM_OIS, "Failed to acquire dev");
			goto release_mutex;
		}

		o_ctrl->cam_ois_state = CAM_OIS_ACQUIRE;
		break;
	case CAM_START_DEV:
		if (o_ctrl->cam_ois_state != CAM_OIS_CONFIG) {
			rc = -EINVAL;
			CAM_WARN(CAM_OIS,
			"Not in right state for start : %d",
			o_ctrl->cam_ois_state);
			goto release_mutex;
		}
		o_ctrl->cam_ois_state = CAM_OIS_START;
		break;
	case CAM_CONFIG_DEV:
		if (!cam_ois_node_is_open(o_ctrl)) {
			CAM_DBG(CAM_OIS, "OIS subdevice is closing");
			break;
		}

		rc = cam_ois_pkt_parse(o_ctrl, arg);
		if (rc) {
			CAM_ERR(CAM_OIS, "Failed in ois pkt Parsing");
			goto release_mutex;
		}
		break;
	case CAM_RELEASE_DEV:
		if (!cam_ois_node_is_open(o_ctrl)) {
			CAM_DBG(CAM_OIS, "OIS subdevice is already released");
			goto release_mutex;
		}

		if (o_ctrl->cam_ois_state == CAM_OIS_START) {
			rc = -EINVAL;
			CAM_WARN(CAM_OIS,
				"Cant release ois: in start state");
			goto release_mutex;
		}

		if (o_ctrl->cam_ois_state == CAM_OIS_CONFIG) {
#ifdef CONFIG_ONEPLUS_CAMERA
			o_ctrl->ois_poll_thread_control_cmd =
				CAM_OIS_STOP_POLL_THREAD;
			OISControl(o_ctrl);
			cam_ois_schedule_power_down(o_ctrl);
#else
			rc = cam_ois_power_down(o_ctrl);
			if (rc < 0) {
				CAM_ERR(CAM_OIS, "OIS Power down failed");
				goto release_mutex;
			}
#endif
		}

		if (o_ctrl->bridge_intf.device_hdl == -1) {
			CAM_ERR(CAM_OIS, "link hdl: %d device hdl: %d",
				o_ctrl->bridge_intf.device_hdl,
				o_ctrl->bridge_intf.link_hdl);
			rc = -EINVAL;
			goto release_mutex;
		}
		rc = cam_destroy_device_hdl(o_ctrl->bridge_intf.device_hdl);
		if (rc < 0)
			CAM_ERR(CAM_OIS, "destroying the device hdl");
		o_ctrl->bridge_intf.device_hdl = -1;
		o_ctrl->bridge_intf.link_hdl = -1;
		o_ctrl->bridge_intf.session_hdl = -1;
		o_ctrl->cam_ois_state = CAM_OIS_INIT;

#ifndef CONFIG_ONEPLUS_CAMERA
		/* The deferred power down owns these until it has run. */
		kfree(power_info->power_setting);
		kfree(power_info->power_down_setting);
		power_info->power_setting = NULL;
		power_info->power_down_setting = NULL;
		power_info->power_down_setting_size = 0;
		power_info->power_setting_size = 0;
#endif

		if (o_ctrl->i2c_mode_data.is_settings_valid == 1)
			delete_request(&o_ctrl->i2c_mode_data);

		if (o_ctrl->i2c_calib_data.is_settings_valid == 1)
			delete_request(&o_ctrl->i2c_calib_data);

		if (o_ctrl->i2c_init_data.is_settings_valid == 1)
			delete_request(&o_ctrl->i2c_init_data);

		break;
	case CAM_STOP_DEV:
		if (!cam_ois_node_is_open(o_ctrl)) {
			CAM_DBG(CAM_OIS, "OIS subdevice is already stopped");
			break;
		}

		if (o_ctrl->cam_ois_state != CAM_OIS_START) {
			rc = -EINVAL;
			CAM_WARN(CAM_OIS,
			"Not in right state for stop : %d",
			o_ctrl->cam_ois_state);
		}
		o_ctrl->cam_ois_state = CAM_OIS_CONFIG;
		break;
#ifdef CONFIG_ONEPLUS_CAMERA
	case CAM_GET_OIS_EIS_HALL:
		if (o_ctrl->cam_ois_state != CAM_OIS_START &&
			o_ctrl->cam_ois_state != CAM_OIS_CONFIG) {
			CAM_DBG(CAM_OIS, "OIS in wrong state %d",
				o_ctrl->cam_ois_state);
			break;
		}

		switch (cmd->reserved) {
		case GET_HALL_DATA_VERSION_V2:
			ReadOISHALLDataV2(o_ctrl, u64_to_user_ptr(cmd->handle));
			break;
		case GET_HALL_DATA_VERSION_V3:
			ReadOISHALLDataV3(o_ctrl, u64_to_user_ptr(cmd->handle));
			break;
		default:
			ReadOISHALLData(o_ctrl, u64_to_user_ptr(cmd->handle));
			break;
		}
		break;
#endif
	default:
		CAM_ERR(CAM_OIS, "invalid opcode");
		goto release_mutex;
	}
release_mutex:
	mutex_unlock(&(o_ctrl->ois_mutex));
	return rc;
}
