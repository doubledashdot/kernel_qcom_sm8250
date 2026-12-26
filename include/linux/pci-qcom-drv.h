/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef LINUX_PCI_QCOM_DRV_H
#define LINUX_PCI_QCOM_DRV_H

#include <linux/kconfig.h>
#include <linux/types.h>

struct pci_dev;

#if IS_ENABLED(CONFIG_PCIE_QCOM)
bool qcom_pcie_drv_arm(struct pci_dev *pdev);
void qcom_pcie_m3_arm(struct pci_dev *pdev);
bool qcom_pcie_drv_disarm(struct pci_dev *pdev, bool failed);
#else
static inline void qcom_pcie_m3_arm(struct pci_dev *pdev) { }
static inline bool qcom_pcie_drv_arm(struct pci_dev *pdev) { return false; }
static inline bool qcom_pcie_drv_disarm(struct pci_dev *pdev, bool failed) { return false; }
#endif
#endif
