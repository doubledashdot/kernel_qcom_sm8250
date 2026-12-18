/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef PCIE_QCOM_DRV_H
#define PCIE_QCOM_DRV_H

#if IS_BUILTIN(CONFIG_RPMSG)
bool qcom_drv_connected(void);
int qcom_drv_command(bool enable);
#else
static inline bool qcom_drv_connected(void) { return false; }
static inline int qcom_drv_command(bool enable) { return -ENODEV; }
#endif
#endif
