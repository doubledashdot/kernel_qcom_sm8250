// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2022-2024 Qualcomm Innovation Center, Inc. All rights reserved.
 */

#include <linux/pm_runtime.h>

#include "iris_core.h"
#include "iris_ctrls.h"
#include "iris_firmware.h"
#include "iris_instance.h"
#include "iris_state.h"
#include "iris_vpu_common.h"

bool iris_core_deinit(struct iris_core *core, bool only_on_error)
{
	struct iris_inst *inst;
	int ret;

	guard(mutex)(&core->init_lock);

	/* A failed boot may already have unwound before recovery runs. */
	if (only_on_error && READ_ONCE(core->state) != IRIS_CORE_ERROR)
		return false;

	ret = pm_runtime_resume_and_get(core->dev);

	mutex_lock(&core->lock);
	if (core->state != IRIS_CORE_DEINIT) {
		core->state = IRIS_CORE_DEINIT;
		iris_fw_unload(core);
		mutex_unlock(&core->lock);

		if (!ret)
			iris_vpu_power_off(core);

		mutex_lock(&core->lock);
		iris_hfi_queues_deinit(core);
		list_for_each_entry(inst, &core->instances, list) {
			inst->fw_reset = true;
			complete_all(&inst->completion);
			complete_all(&inst->flush_completion);
		}
	}
	mutex_unlock(&core->lock);

	if (!ret)
		pm_runtime_put_sync(core->dev);

	return true;
}

/**
 * iris_core_trigger_sys_error() - mark core/instances errored and schedule recovery
 * @core: iris core context to recover
 * @inst: session that timed out, or NULL for a firmware system error
 */
void iris_core_trigger_sys_error(struct iris_core *core, struct iris_inst *inst)
{
	struct iris_inst *instance;

	mutex_lock(&core->lock);
	if (core->state != IRIS_CORE_INIT || (inst && inst->fw_reset)) {
		mutex_unlock(&core->lock);
		return;
	}
	core->state = IRIS_CORE_ERROR;
	list_for_each_entry(instance, &core->instances, list)
		iris_inst_change_state(instance, IRIS_INST_ERROR);
	mutex_unlock(&core->lock);

	schedule_delayed_work(&core->sys_error_handler, msecs_to_jiffies(10));
}

static int iris_wait_for_system_response(struct iris_core *core)
{
	int ret;

	ret = wait_for_completion_timeout(&core->core_init_done,
					  msecs_to_jiffies(HW_RESPONSE_TIMEOUT_VALUE));
	if (!ret)
		return -ETIMEDOUT;

	return READ_ONCE(core->state) == IRIS_CORE_INIT ? 0 : -EIO;
}

int iris_core_init(struct iris_core *core)
{
	const struct vpu_ops *vpu_ops = core->iris_platform_data->vpu_ops;
	int ret;

	guard(mutex)(&core->init_lock);

	mutex_lock(&core->lock);
	if (core->state == IRIS_CORE_INIT) {
		ret = 0;
		goto exit;
	} else if (core->state == IRIS_CORE_ERROR) {
		ret = -EIO;
		goto exit;
	}

	reinit_completion(&core->core_init_done);
	core->state = IRIS_CORE_INIT;

	ret = iris_hfi_queues_init(core);
	if (ret)
		goto error;

	ret = iris_vpu_power_on(core);
	if (ret)
		goto error_queue_deinit;

	ret = iris_fw_load(core);
	if (ret)
		goto error_power_off;

	ret = iris_vpu_boot_firmware(core);
	if (ret)
		goto error_unload_fw;

	ret = iris_vpu_switch_to_hwmode(core);
	if (ret)
		goto error_unload_fw;

	if (vpu_ops->disable_arp)
		vpu_ops->disable_arp(core);

	core->iris_firmware_data->init_hfi_ops(core);
	iris_session_init_caps(core);

	ret = iris_hfi_core_init(core);
	if (ret)
		goto error_unload_fw;

	mutex_unlock(&core->lock);

	ret = iris_wait_for_system_response(core);
	if (!ret)
		return 0;

	mutex_lock(&core->lock);
error_unload_fw:
	iris_fw_unload(core);
error_power_off:
	core->state = IRIS_CORE_DEINIT;
	/* The IRQ thread needs core->lock while power-off waits for it. */
	mutex_unlock(&core->lock);
	iris_vpu_power_off(core);
	mutex_lock(&core->lock);
error_queue_deinit:
	iris_hfi_queues_deinit(core);
error:
	core->state = IRIS_CORE_DEINIT;
exit:
	mutex_unlock(&core->lock);

	return ret;
}
