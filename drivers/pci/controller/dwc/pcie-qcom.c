// SPDX-License-Identifier: GPL-2.0
/*
 * Qualcomm PCIe root complex driver
 *
 * Copyright (c) 2014-2015, The Linux Foundation. All rights reserved.
 * Copyright 2015 Linaro Limited.
 *
 * Author: Stanimir Varbanov <svarbanov@mm-sol.com>
 */

#include <linux/clk.h>
#include <linux/crc8.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/interconnect.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/limits.h>
#include <linux/init.h>
#include <linux/moduleparam.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_pci.h>
#include <linux/pci.h>
#include <linux/pci-ecam.h>
#include <linux/pci-pwrctrl.h>
#include <linux/pci-qcom-drv.h>
#include <linux/suspend.h>
#include <linux/pm_opp.h>
#include <linux/pm_runtime.h>
#include <linux/platform_device.h>
#include <linux/phy/pcie.h>
#include <linux/phy/phy.h>
#include <linux/regulator/consumer.h>
#include <linux/reset.h>
#include <linux/slab.h>
#include <linux/soc/qcom/qcom_aoss.h>
#include <linux/types.h>
#include <linux/units.h>

#include "../../pci.h"
#include "../pci-host-common.h"
#include "pcie-designware.h"
#include "pcie-qcom-common.h"
#include "pcie-qcom-drv.h"

/* PARF registers */
#define PARF_CLKREQ_OVERRIDE			0x2b0
#define PARF_SYS_CTRL				0x00
#define PARF_PM_CTRL				0x20
#define PARF_PM_STTS				0x24
#define PARF_PM_STTS_L23_READY			BIT(5)
#define PARF_PCS_DEEMPH				0x34
#define PARF_PCS_SWING				0x38
#define PARF_PHY_CTRL				0x40
#define PARF_PHY_REFCLK				0x4c
#define PARF_CONFIG_BITS			0x50
#define PARF_DBI_BASE_ADDR			0x168
#define PARF_SLV_ADDR_SPACE_SIZE		0x16c
#define PARF_MHI_CLOCK_RESET_CTRL		0x174
#define PARF_AXI_MSTR_WR_ADDR_HALT		0x178
#define PARF_AXI_MSTR_WR_ADDR_HALT_V2		0x1a8
#define PARF_Q2A_FLUSH				0x1ac
#define PARF_LTSSM				0x1b0
#define PARF_INT_ALL_STATUS			0x224
#define PARF_INT_ALL_CLEAR			0x228
#define PARF_INT_ALL_MASK			0x22c
#define PARF_STATUS				0x230
#define PARF_SID_OFFSET				0x234
#define PARF_BDF_TRANSLATE_CFG			0x24c
#define PARF_DBI_BASE_ADDR_V2			0x350
#define PARF_DBI_BASE_ADDR_V2_HI		0x354
#define PARF_SLV_ADDR_SPACE_SIZE_V2		0x358
#define PARF_SLV_ADDR_SPACE_SIZE_V2_HI		0x35c
#define PARF_NO_SNOOP_OVERRIDE			0x3d4
#define PARF_ATU_BASE_ADDR			0x634
#define PARF_ATU_BASE_ADDR_HI			0x638
#define PARF_DEVICE_TYPE			0x1000
#define PARF_BDF_TO_SID_TABLE_N			0x2000
#define PARF_BDF_TO_SID_CFG			0x2c00

/*
 * Outbound blocker range registers. The blocked range has a write pair
 * (WR_BASE/WR_LIMIT) and a read pair (RD_BASE/RD_LIMIT); each address is
 * split into a low (32-bit) and a HI (upper 32-bit) register.
 */
#define PARF_BLOCK_SLV_AXI_WR_BASE		0x360
#define PARF_BLOCK_SLV_AXI_WR_BASE_HI		0x364
#define PARF_BLOCK_SLV_AXI_WR_LIMIT		0x368
#define PARF_BLOCK_SLV_AXI_WR_LIMIT_HI		0x36c
#define PARF_BLOCK_SLV_AXI_RD_BASE		0x370
#define PARF_BLOCK_SLV_AXI_RD_BASE_HI		0x374
#define PARF_BLOCK_SLV_AXI_RD_LIMIT		0x378
#define PARF_BLOCK_SLV_AXI_RD_LIMIT_HI		0x37c

#define PARF_ECAM_BASE				0x380
#define PARF_ECAM_BASE_HI			0x384

/* ELBI registers */
#define ELBI_SYS_CTRL				0x04
#define ELBI_SYS_STTS				0x08

/* DBI registers */
#define AXI_MSTR_RESP_COMP_CTRL0		0x818
#define AXI_MSTR_RESP_COMP_CTRL1		0x81c

/* MHI registers */
#define PARF_DEBUG_CNT_PM_LINKST_IN_L2		0xc04
#define PARF_DEBUG_CNT_PM_LINKST_IN_L1		0xc0c
#define PARF_DEBUG_CNT_PM_LINKST_IN_L0S		0xc10
#define PARF_DEBUG_CNT_AUX_CLK_IN_L1SUB_L1	0xc84
#define PARF_DEBUG_CNT_AUX_CLK_IN_L1SUB_L2	0xc88

/* PARF_SYS_CTRL register fields */
#define MAC_PHY_POWERDOWN_IN_P2_D_MUX_EN	BIT(29)
#define OUTBOUND_BLOCKER_EN			BIT(26)
#define MST_WAKEUP_EN				BIT(13)
#define SLV_WAKEUP_EN				BIT(12)
#define MSTR_ACLK_CGC_DIS			BIT(10)
#define SLV_ACLK_CGC_DIS			BIT(9)
#define CORE_CLK_CGC_DIS			BIT(6)
#define AUX_PWR_DET				BIT(4)
#define L23_CLK_RMV_DIS				BIT(2)
#define L1_CLK_RMV_DIS				BIT(1)

/* PARF_PM_CTRL register fields */
#define REQ_NOT_ENTR_L1				BIT(5)

/* PARF_PCS_DEEMPH register fields */
#define PCS_DEEMPH_TX_DEEMPH_GEN1(x)		FIELD_PREP(GENMASK(21, 16), x)
#define PCS_DEEMPH_TX_DEEMPH_GEN2_3_5DB(x)	FIELD_PREP(GENMASK(13, 8), x)
#define PCS_DEEMPH_TX_DEEMPH_GEN2_6DB(x)	FIELD_PREP(GENMASK(5, 0), x)

/* PARF_PCS_SWING register fields */
#define PCS_SWING_TX_SWING_FULL(x)		FIELD_PREP(GENMASK(14, 8), x)
#define PCS_SWING_TX_SWING_LOW(x)		FIELD_PREP(GENMASK(6, 0), x)

/* PARF_PHY_CTRL register fields */
#define PHY_CTRL_PHY_TX0_TERM_OFFSET_MASK	GENMASK(20, 16)
#define PHY_CTRL_PHY_TX0_TERM_OFFSET(x)		FIELD_PREP(PHY_CTRL_PHY_TX0_TERM_OFFSET_MASK, x)
#define PHY_TEST_PWR_DOWN			BIT(0)

/* PARF_PHY_REFCLK register fields */
#define PHY_REFCLK_SSP_EN			BIT(16)
#define PHY_REFCLK_USE_PAD			BIT(12)

/* PARF_CONFIG_BITS register fields */
#define PHY_RX0_EQ(x)				FIELD_PREP(GENMASK(26, 24), x)

/* PARF_SLV_ADDR_SPACE_SIZE register value */
#define SLV_ADDR_SPACE_SZ			0x80000000

/* PARF_MHI_CLOCK_RESET_CTRL register fields */
#define AHB_CLK_EN				BIT(0)
#define MSTR_AXI_CLK_EN				BIT(1)
#define BYPASS					BIT(4)

/* PARF_AXI_MSTR_WR_ADDR_HALT register fields */
#define EN					BIT(31)

/* PARF_LTSSM register fields */
#define LTSSM_EN				BIT(8)
#define PARF_LTSSM_STATE_MASK			GENMASK(5, 0)
#define SW_CLEAR_FLUSH_MODE			BIT(10)
#define FLUSH_MODE				BIT(11)

/* PARF_INT_ALL_{STATUS/CLEAR/MASK} register fields */
#define INT_ALL_LINK_DOWN			1
#define PARF_INT_ALL_LINK_DOWN			BIT(INT_ALL_LINK_DOWN)
#define PARF_INT_MSI_DEV_0_7			GENMASK(30, 23)

/* PARF_NO_SNOOP_OVERRIDE register fields */
#define WR_NO_SNOOP_OVERRIDE_EN			BIT(1)
#define RD_NO_SNOOP_OVERRIDE_EN			BIT(3)

/* PARF_DEVICE_TYPE register fields */
#define DEVICE_TYPE_RC				0x4

/* PARF_BDF_TO_SID_CFG fields */
#define BDF_TO_SID_BYPASS			BIT(0)

/* PARF_STATUS fields */
#define FLUSH_COMPLETED				BIT(8)

/* ELBI_SYS_CTRL register fields */
#define ELBI_SYS_CTRL_LT_ENABLE			BIT(0)
#define ELBI_SYS_CTRL_PME_TURNOFF_MSG		BIT(4)

/* ELBI_SYS_STTS register fields */
#define ELBI_SYS_STTS_LTSSM_STATE_MASK		GENMASK(17, 12)

/* AXI_MSTR_RESP_COMP_CTRL0 register fields */
#define CFG_REMOTE_RD_REQ_BRIDGE_SIZE_2K	0x4
#define CFG_REMOTE_RD_REQ_BRIDGE_SIZE_4K	0x5

/* AXI_MSTR_RESP_COMP_CTRL1 register fields */
#define CFG_BRIDGE_SB_INIT			BIT(0)

/* PCI_EXP_SLTCAP register fields */
#define PCIE_CAP_SLOT_POWER_LIMIT_VAL		FIELD_PREP(PCI_EXP_SLTCAP_SPLV, 250)
#define PCIE_CAP_SLOT_POWER_LIMIT_SCALE		FIELD_PREP(PCI_EXP_SLTCAP_SPLS, 1)
#define PCIE_CAP_SLOT_VAL			(PCI_EXP_SLTCAP_ABP | \
						PCI_EXP_SLTCAP_PCP | \
						PCI_EXP_SLTCAP_MRLSP | \
						PCI_EXP_SLTCAP_AIP | \
						PCI_EXP_SLTCAP_PIP | \
						PCI_EXP_SLTCAP_HPS | \
						PCI_EXP_SLTCAP_EIP | \
						PCIE_CAP_SLOT_POWER_LIMIT_VAL | \
						PCIE_CAP_SLOT_POWER_LIMIT_SCALE)

#define PERST_DELAY_US				1000
#define FLUSH_TIMEOUT_US			100

#define QCOM_PCIE_CRC8_POLYNOMIAL		(BIT(2) | BIT(1) | BIT(0))

#define QCOM_PCIE_LINK_SPEED_TO_BW(speed) \
		Mbps_to_icc(PCIE_SPEED2MBS_ENC(pcie_get_link_speed(speed)))

struct qcom_pcie_resources_1_0_0 {
	struct clk_bulk_data *clks;
	int num_clks;
	struct reset_control *core;
	struct regulator *vdda;
};

#define QCOM_PCIE_2_1_0_MAX_RESETS		6
#define QCOM_PCIE_2_1_0_MAX_SUPPLY		3
struct qcom_pcie_resources_2_1_0 {
	struct clk_bulk_data *clks;
	int num_clks;
	struct reset_control_bulk_data resets[QCOM_PCIE_2_1_0_MAX_RESETS];
	int num_resets;
	struct regulator_bulk_data supplies[QCOM_PCIE_2_1_0_MAX_SUPPLY];
};

#define QCOM_PCIE_2_3_2_MAX_SUPPLY		2
struct qcom_pcie_resources_2_3_2 {
	struct clk_bulk_data *clks;
	int num_clks;
	struct regulator_bulk_data supplies[QCOM_PCIE_2_3_2_MAX_SUPPLY];
};

#define QCOM_PCIE_2_3_3_MAX_RESETS		7
struct qcom_pcie_resources_2_3_3 {
	struct clk_bulk_data *clks;
	int num_clks;
	struct reset_control_bulk_data rst[QCOM_PCIE_2_3_3_MAX_RESETS];
};

#define QCOM_PCIE_2_4_0_MAX_RESETS		12
struct qcom_pcie_resources_2_4_0 {
	struct clk_bulk_data *clks;
	int num_clks;
	struct reset_control_bulk_data resets[QCOM_PCIE_2_4_0_MAX_RESETS];
	int num_resets;
};

#define QCOM_PCIE_2_7_0_MAX_SUPPLIES		2
struct qcom_pcie_resources_2_7_0 {
	struct clk_bulk_data *clks;
	int num_clks;
	struct regulator_bulk_data supplies[QCOM_PCIE_2_7_0_MAX_SUPPLIES];
	struct reset_control *rst;
};

struct qcom_pcie_resources_2_9_0 {
	struct clk_bulk_data *clks;
	int num_clks;
	struct reset_control *rst;
};

union qcom_pcie_resources {
	struct qcom_pcie_resources_1_0_0 v1_0_0;
	struct qcom_pcie_resources_2_1_0 v2_1_0;
	struct qcom_pcie_resources_2_3_2 v2_3_2;
	struct qcom_pcie_resources_2_3_3 v2_3_3;
	struct qcom_pcie_resources_2_4_0 v2_4_0;
	struct qcom_pcie_resources_2_7_0 v2_7_0;
	struct qcom_pcie_resources_2_9_0 v2_9_0;
};

struct qcom_pcie;

struct qcom_pcie_ops {
	int (*get_resources)(struct qcom_pcie *pcie);
	int (*init)(struct qcom_pcie *pcie);
	int (*post_init)(struct qcom_pcie *pcie);
	void (*host_post_init)(struct qcom_pcie *pcie);
	void (*deinit)(struct qcom_pcie *pcie);
	void (*ltssm_enable)(struct qcom_pcie *pcie);
	int (*config_sid)(struct qcom_pcie *pcie);
	enum dw_pcie_ltssm (*get_ltssm)(struct qcom_pcie *pcie);
};

 /**
  * struct qcom_pcie_cfg - Per SoC config struct
  * @ops: qcom PCIe ops structure
  * @override_no_snoop: Override NO_SNOOP attribute in TLP to enable cache
  * snooping
  * @firmware_managed: Set if the Root Complex is firmware managed
  */
struct qcom_pcie_cfg {
	const struct qcom_pcie_ops *ops;
	bool override_no_snoop;
	bool firmware_managed;
	bool no_l0s;
};

struct qcom_pcie_perst {
	struct list_head list;
	struct gpio_desc *desc;
};

struct qcom_pcie_port {
	struct list_head list;
	struct phy *phy;
	u32 l1ss_t_power_on;
	struct list_head perst;
};

struct qcom_pcie {
	struct dw_pcie *pci;
	void __iomem *parf;			/* DT parf */
	void __iomem *mhi;
	union qcom_pcie_resources res;
	struct icc_path *icc_mem;
	struct icc_path *icc_cpu;
	const struct qcom_pcie_cfg *cfg;
	struct dentry *debugfs;
	struct list_head ports;
	struct gpio_desc *reset;
	int global_irq;
	bool modem_reset;
	struct pci_dev *drv_ep;
	struct pci_dev *m3_ep;
	unsigned int m3_failures;
	u32 m3_irq_mask;
	enum pci_bus_speed drv_speed;
	u16 drv_tls;
	bool drv_owned;
	bool drv_reclaim_failed;
	bool drv_failed;
	bool drv_clks_off;
	bool drv_phy_retained;
	bool hold_l0;
	bool restore_l1;
	bool quick_resume;
	u16 suspend_lnksta;
	struct qmp *qmp;
	bool cx_held;
	bool use_pm_opp;
	struct mutex reset_lock;
};

#define to_qcom_pcie(x)		dev_get_drvdata((x)->dev)
static int qcom_pcie_reset_root_port(struct pci_host_bridge *bridge,
				  struct pci_dev *pdev);

static void __qcom_pcie_perst_assert(struct qcom_pcie *pcie, bool assert)
{
	struct qcom_pcie_perst *perst;
	struct qcom_pcie_port *port;
	int val = assert ? 1 : 0;

	list_for_each_entry(port, &pcie->ports, list) {
		list_for_each_entry(perst, &port->perst, list)
			gpiod_set_value_cansleep(perst->desc, val);
	}

	usleep_range(PERST_DELAY_US, PERST_DELAY_US + 500);
}

static void qcom_pcie_perst_assert(struct qcom_pcie *pcie)
{
	__qcom_pcie_perst_assert(pcie, true);
}

/* Whether the controller resumes with an endpoint that never lost its power. */
static bool qcom_pcie_quick_resume(struct qcom_pcie *pcie)
{
	struct dw_pcie *pci = pcie->pci;

	return pcie->quick_resume && pci->suspended && pci->pp.skip_pwrctrl_off;
}

static void qcom_pcie_perst_deassert(struct qcom_pcie *pcie)
{
	/*
	 * Ensure that PERST# has been asserted for at least 100 ms after the
	 * endpoint got its power. If it never lost it, only the 100 us for the
	 * reference clock apply, which asserting PERST# has waited for.
	 */
	if (!qcom_pcie_quick_resume(pcie))
		msleep(PCIE_T_PVPERL_MS);
	__qcom_pcie_perst_assert(pcie, false);
}

/*
 * A warm AP reboot or a crash of the modem can leave it in Polling even
 * after PERST#. Only use this before enumeration or once the link is
 * lost, never on resume of a live endpoint. The normal DesignWare link
 * wait follows this retry.
 */
static void qcom_pcie_retry_modem(struct qcom_pcie *pcie)
{
	struct dw_pcie *pci = pcie->pci;
	struct reset_control *rst;
	struct device_node *port;
	u32 val, state;
	bool up;
	int ret;

	if (!pcie->modem_reset || !pcie->cfg->ops->ltssm_enable)
		return;

	ret = read_poll_timeout(dw_pcie_link_up, up, up, 10000, 1000000, false, pci);
	if (!ret)
		return;

	val = readl(pcie->parf + PARF_LTSSM);
	state = FIELD_GET(PARF_LTSSM_STATE_MASK, val);
	if (state != DW_PCIE_LTSSM_POLL_ACTIVE &&
	    state != DW_PCIE_LTSSM_POLL_COMPLIANCE)
		return;

	/* A missing reset provider must not block normal enumeration. */
	port = of_get_child_by_name(pci->dev->of_node, "pcie");
	if (!port)
		return;
	rst = of_reset_control_get_exclusive(port, "modem");
	of_node_put(port);
	if (IS_ERR(rst)) {
		dev_warn(pci->dev, "SDX55 reset unavailable: %pe\n", rst);
		return;
	}

	dev_warn(pci->dev, "SDX55 stuck in Polling (%#x), retrying with PMX55 reset\n", val);
	writel(val & ~LTSSM_EN, pcie->parf + PARF_LTSSM);
	qcom_pcie_perst_assert(pcie);
	ret = reset_control_reset(rst);
	reset_control_put(rst);
	if (ret)
		dev_err(pci->dev, "SDX55 warm reset failed: %d\n", ret);
	else
		msleep(150);

	qcom_pcie_perst_deassert(pcie);
	pcie->cfg->ops->ltssm_enable(pcie);
}

static int qcom_pcie_start_link(struct dw_pcie *pci)
{
	struct qcom_pcie *pcie = to_qcom_pcie(pci);

	qcom_pcie_common_set_equalization(pci);

	if (pcie_get_link_speed(pci->max_link_speed) == PCIE_SPEED_16_0GT)
		qcom_pcie_common_set_16gt_lane_margining(pci);

	/* Enable Link Training state machine */
	if (pcie->cfg->ops->ltssm_enable)
		pcie->cfg->ops->ltssm_enable(pcie);

	if (!pci->pp.bridge->bus)
		qcom_pcie_retry_modem(pcie);

	return 0;
}

static void qcom_pcie_clear_aspm_l0s(struct dw_pcie *pci)
{
	struct qcom_pcie *pcie = to_qcom_pcie(pci);
	u16 offset;
	u32 val;

	if (!pcie->cfg->no_l0s)
		return;

	offset = dw_pcie_find_capability(pci, PCI_CAP_ID_EXP);

	dw_pcie_dbi_ro_wr_en(pci);

	val = readl(pci->dbi_base + offset + PCI_EXP_LNKCAP);
	val &= ~PCI_EXP_LNKCAP_ASPM_L0S;
	writel(val, pci->dbi_base + offset + PCI_EXP_LNKCAP);

	dw_pcie_dbi_ro_wr_dis(pci);
}

static bool qcom_pcie_r8q_fixed_wifi(struct dw_pcie *pci)
{
	struct device_node *np = pci->dev->of_node;
	struct device_node *port, *wifi;
	bool fixed;

	if (!of_machine_is_compatible("samsung,r8q"))
		return false;

	port = of_pci_find_child_device(np, PCI_DEVFN(0, 0));
	if (!port)
		return false;

	wifi = of_pci_find_child_device(port, PCI_DEVFN(0, 0));
	fixed = of_device_is_compatible(wifi, "pci17cb,1101");
	of_node_put(wifi);
	of_node_put(port);

	return fixed;
}

static void qcom_pcie_set_slot_cap(struct dw_pcie *pci)
{
	bool fixed_wifi = qcom_pcie_r8q_fixed_wifi(pci);
	u16 offset = dw_pcie_find_capability(pci, PCI_CAP_ID_EXP);
	u32 val;

	dw_pcie_dbi_ro_wr_en(pci);

	/*
	 * Qcom PCIe Root Ports do not support generating command completion
	 * notifications for the Hot-Plug commands. So set the NCCS field to
	 * avoid waiting for the completions.
	 */
	val = readl(pci->dbi_base + offset + PCI_EXP_SLTCAP);
	val |= PCI_EXP_SLTCAP_NCCS;

	/*
	 * Qcom PCIe Root Ports do not support Attention Button, so clear
	 * Attention Button Present in Slot Capabilities.
	 */
	val &= ~PCI_EXP_SLTCAP_ABP;

	/*
	 * The soldered QCA6390 has no hotplug slot. Advertising one
	 * prevents the PCI core from putting the port into D3 without
	 * native hotplug handling, keeping the PHY on during suspend.
	 */
	if (fixed_wifi)
		val &= ~(PCI_EXP_SLTCAP_HPC | PCI_EXP_SLTCAP_HPS);

	writel(val, pci->dbi_base + offset + PCI_EXP_SLTCAP);

	dw_pcie_dbi_ro_wr_dis(pci);
}

static void qcom_pcie_configure_dbi_base(struct qcom_pcie *pcie)
{
	struct dw_pcie *pci = pcie->pci;

	if (pci->dbi_phys_addr) {
		/*
		 * PARF_DBI_BASE_ADDR register is in CPU domain and require to
		 * be programmed with CPU physical address.
		 */
		writel(lower_32_bits(pci->dbi_phys_addr), pcie->parf +
							PARF_DBI_BASE_ADDR);
		writel(SLV_ADDR_SPACE_SZ, pcie->parf +
						PARF_SLV_ADDR_SPACE_SIZE);
	}
}

static void qcom_pcie_configure_dbi_atu_base(struct qcom_pcie *pcie)
{
	struct dw_pcie *pci = pcie->pci;

	if (pci->dbi_phys_addr) {
		/*
		 * PARF_DBI_BASE_ADDR_V2 and PARF_ATU_BASE_ADDR registers are
		 * in CPU domain and require to be programmed with CPU
		 * physical addresses.
		 */
		writel(lower_32_bits(pci->dbi_phys_addr), pcie->parf +
							PARF_DBI_BASE_ADDR_V2);
		writel(upper_32_bits(pci->dbi_phys_addr), pcie->parf +
						PARF_DBI_BASE_ADDR_V2_HI);

		if (pci->atu_phys_addr) {
			writel(lower_32_bits(pci->atu_phys_addr), pcie->parf +
							PARF_ATU_BASE_ADDR);
			writel(upper_32_bits(pci->atu_phys_addr), pcie->parf +
							PARF_ATU_BASE_ADDR_HI);
		}

		writel(0x0, pcie->parf + PARF_SLV_ADDR_SPACE_SIZE_V2);
		writel(SLV_ADDR_SPACE_SZ, pcie->parf +
					PARF_SLV_ADDR_SPACE_SIZE_V2_HI);
	}
}

static void qcom_pcie_init_outbound_blocker(struct qcom_pcie *pcie)
{
	struct dw_pcie *pci = pcie->pci;

	/* ECAM base must match the DBI base address */
	writel(lower_32_bits(pci->dbi_phys_addr), pcie->parf + PARF_ECAM_BASE);
	writel(upper_32_bits(pci->dbi_phys_addr), pcie->parf + PARF_ECAM_BASE_HI);

	writel(0, pcie->parf + PARF_BLOCK_SLV_AXI_WR_BASE);
	writel(0, pcie->parf + PARF_BLOCK_SLV_AXI_WR_BASE_HI);
	writel(U32_MAX, pcie->parf + PARF_BLOCK_SLV_AXI_WR_LIMIT);
	writel(U32_MAX, pcie->parf + PARF_BLOCK_SLV_AXI_WR_LIMIT_HI);

	writel(0, pcie->parf + PARF_BLOCK_SLV_AXI_RD_BASE);
	writel(0, pcie->parf + PARF_BLOCK_SLV_AXI_RD_BASE_HI);
	writel(U32_MAX, pcie->parf + PARF_BLOCK_SLV_AXI_RD_LIMIT);
	writel(U32_MAX, pcie->parf + PARF_BLOCK_SLV_AXI_RD_LIMIT_HI);
}

static void qcom_pcie_2_1_0_ltssm_enable(struct qcom_pcie *pcie)
{
	struct dw_pcie *pci = pcie->pci;
	u32 val;

	if (!pci->elbi_base) {
		dev_err(pci->dev, "ELBI is not present\n");
		return;
	}
	/* enable link training */
	val = readl(pci->elbi_base + ELBI_SYS_CTRL);
	val |= ELBI_SYS_CTRL_LT_ENABLE;
	writel(val, pci->elbi_base + ELBI_SYS_CTRL);
}

static enum dw_pcie_ltssm qcom_pcie_2_1_0_get_ltssm(struct qcom_pcie *pcie)
{
	struct dw_pcie *pci = pcie->pci;
	u32 val;

	val = readl(pci->elbi_base + ELBI_SYS_STTS);
	return (enum dw_pcie_ltssm)FIELD_GET(ELBI_SYS_STTS_LTSSM_STATE_MASK, val);
}

static int qcom_pcie_get_resources_2_1_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_1_0 *res = &pcie->res.v2_1_0;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	bool is_apq = of_device_is_compatible(dev->of_node, "qcom,pcie-apq8064");
	int ret;

	res->supplies[0].supply = "vdda";
	res->supplies[1].supply = "vdda_phy";
	res->supplies[2].supply = "vdda_refclk";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(res->supplies),
				      res->supplies);
	if (ret)
		return ret;

	res->num_clks = devm_clk_bulk_get_all(dev, &res->clks);
	if (res->num_clks < 0) {
		dev_err(dev, "Failed to get clocks\n");
		return res->num_clks;
	}

	res->resets[0].id = "pci";
	res->resets[1].id = "axi";
	res->resets[2].id = "ahb";
	res->resets[3].id = "por";
	res->resets[4].id = "phy";
	res->resets[5].id = "ext";

	/* ext is optional on APQ8016 */
	res->num_resets = is_apq ? 5 : 6;
	ret = devm_reset_control_bulk_get_exclusive(dev, res->num_resets, res->resets);
	if (ret < 0)
		return ret;

	return 0;
}

static void qcom_pcie_deinit_2_1_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_1_0 *res = &pcie->res.v2_1_0;

	clk_bulk_disable_unprepare(res->num_clks, res->clks);
	reset_control_bulk_assert(res->num_resets, res->resets);

	writel(1, pcie->parf + PARF_PHY_CTRL);

	regulator_bulk_disable(ARRAY_SIZE(res->supplies), res->supplies);
}

static int qcom_pcie_init_2_1_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_1_0 *res = &pcie->res.v2_1_0;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	int ret;

	/* reset the PCIe interface as uboot can leave it undefined state */
	ret = reset_control_bulk_assert(res->num_resets, res->resets);
	if (ret < 0) {
		dev_err(dev, "cannot assert resets\n");
		return ret;
	}

	ret = regulator_bulk_enable(ARRAY_SIZE(res->supplies), res->supplies);
	if (ret < 0) {
		dev_err(dev, "cannot enable regulators\n");
		return ret;
	}

	ret = reset_control_bulk_deassert(res->num_resets, res->resets);
	if (ret < 0) {
		dev_err(dev, "cannot deassert resets\n");
		regulator_bulk_disable(ARRAY_SIZE(res->supplies), res->supplies);
		return ret;
	}

	return 0;
}

static int qcom_pcie_post_init_2_1_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_1_0 *res = &pcie->res.v2_1_0;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	struct device_node *node = dev->of_node;
	u32 val;
	int ret;

	/* Force PHY out of lowest power state */
	val = readl(pcie->parf + PARF_PHY_CTRL);
	val &= ~PHY_TEST_PWR_DOWN;
	writel(val, pcie->parf + PARF_PHY_CTRL);

	ret = clk_bulk_prepare_enable(res->num_clks, res->clks);
	if (ret)
		return ret;

	if (of_device_is_compatible(node, "qcom,pcie-ipq8064") ||
	    of_device_is_compatible(node, "qcom,pcie-ipq8064-v2")) {
		writel(PCS_DEEMPH_TX_DEEMPH_GEN1(24) |
			       PCS_DEEMPH_TX_DEEMPH_GEN2_3_5DB(24) |
			       PCS_DEEMPH_TX_DEEMPH_GEN2_6DB(34),
		       pcie->parf + PARF_PCS_DEEMPH);
		writel(PCS_SWING_TX_SWING_FULL(120) |
			       PCS_SWING_TX_SWING_LOW(120),
		       pcie->parf + PARF_PCS_SWING);
		writel(PHY_RX0_EQ(4), pcie->parf + PARF_CONFIG_BITS);
	}

	if (of_device_is_compatible(node, "qcom,pcie-ipq8064")) {
		/* set TX termination offset */
		val = readl(pcie->parf + PARF_PHY_CTRL);
		val &= ~PHY_CTRL_PHY_TX0_TERM_OFFSET_MASK;
		val |= PHY_CTRL_PHY_TX0_TERM_OFFSET(7);
		writel(val, pcie->parf + PARF_PHY_CTRL);
	}

	/* enable external reference clock */
	val = readl(pcie->parf + PARF_PHY_REFCLK);
	/* USE_PAD is required only for ipq806x */
	if (!of_device_is_compatible(node, "qcom,pcie-apq8064"))
		val &= ~PHY_REFCLK_USE_PAD;
	val |= PHY_REFCLK_SSP_EN;
	writel(val, pcie->parf + PARF_PHY_REFCLK);

	/* wait for clock acquisition */
	usleep_range(1000, 1500);

	/* Set the Max TLP size to 2K, instead of using default of 4K */
	writel(CFG_REMOTE_RD_REQ_BRIDGE_SIZE_2K,
	       pci->dbi_base + AXI_MSTR_RESP_COMP_CTRL0);
	writel(CFG_BRIDGE_SB_INIT,
	       pci->dbi_base + AXI_MSTR_RESP_COMP_CTRL1);

	qcom_pcie_set_slot_cap(pcie->pci);

	return 0;
}

static int qcom_pcie_get_resources_1_0_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_1_0_0 *res = &pcie->res.v1_0_0;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;

	res->vdda = devm_regulator_get(dev, "vdda");
	if (IS_ERR(res->vdda))
		return PTR_ERR(res->vdda);

	res->num_clks = devm_clk_bulk_get_all(dev, &res->clks);
	if (res->num_clks < 0) {
		dev_err(dev, "Failed to get clocks\n");
		return res->num_clks;
	}

	res->core = devm_reset_control_get_exclusive(dev, "core");
	return PTR_ERR_OR_ZERO(res->core);
}

static void qcom_pcie_deinit_1_0_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_1_0_0 *res = &pcie->res.v1_0_0;

	reset_control_assert(res->core);
	clk_bulk_disable_unprepare(res->num_clks, res->clks);
	regulator_disable(res->vdda);
}

static int qcom_pcie_init_1_0_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_1_0_0 *res = &pcie->res.v1_0_0;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	int ret;

	ret = reset_control_deassert(res->core);
	if (ret) {
		dev_err(dev, "cannot deassert core reset\n");
		return ret;
	}

	ret = clk_bulk_prepare_enable(res->num_clks, res->clks);
	if (ret) {
		dev_err(dev, "cannot prepare/enable clocks\n");
		goto err_assert_reset;
	}

	ret = regulator_enable(res->vdda);
	if (ret) {
		dev_err(dev, "cannot enable vdda regulator\n");
		goto err_disable_clks;
	}

	return 0;

err_disable_clks:
	clk_bulk_disable_unprepare(res->num_clks, res->clks);
err_assert_reset:
	reset_control_assert(res->core);

	return ret;
}

static int qcom_pcie_post_init_1_0_0(struct qcom_pcie *pcie)
{
	qcom_pcie_configure_dbi_base(pcie);

	if (IS_ENABLED(CONFIG_PCI_MSI)) {
		u32 val = readl(pcie->parf + PARF_AXI_MSTR_WR_ADDR_HALT);

		val |= EN;
		writel(val, pcie->parf + PARF_AXI_MSTR_WR_ADDR_HALT);
	}

	qcom_pcie_set_slot_cap(pcie->pci);

	return 0;
}

static void qcom_pcie_2_3_2_ltssm_enable(struct qcom_pcie *pcie)
{
	u32 val;

	/* enable link training */
	val = readl(pcie->parf + PARF_LTSSM);
	val |= LTSSM_EN;
	writel(val, pcie->parf + PARF_LTSSM);
}

static int qcom_pcie_get_resources_2_3_2(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_3_2 *res = &pcie->res.v2_3_2;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	int ret;

	res->supplies[0].supply = "vdda";
	res->supplies[1].supply = "vddpe-3v3";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(res->supplies),
				      res->supplies);
	if (ret)
		return ret;

	res->num_clks = devm_clk_bulk_get_all(dev, &res->clks);
	if (res->num_clks < 0) {
		dev_err(dev, "Failed to get clocks\n");
		return res->num_clks;
	}

	return 0;
}

static void qcom_pcie_deinit_2_3_2(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_3_2 *res = &pcie->res.v2_3_2;
	u32 val;

	/* Force PHY to lowest power state*/
	val = readl(pcie->parf + PARF_PHY_CTRL);
	val |= PHY_TEST_PWR_DOWN;
	writel(val, pcie->parf + PARF_PHY_CTRL);

	clk_bulk_disable_unprepare(res->num_clks, res->clks);
	regulator_bulk_disable(ARRAY_SIZE(res->supplies), res->supplies);
}

static int qcom_pcie_init_2_3_2(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_3_2 *res = &pcie->res.v2_3_2;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(res->supplies), res->supplies);
	if (ret < 0) {
		dev_err(dev, "cannot enable regulators\n");
		return ret;
	}

	ret = clk_bulk_prepare_enable(res->num_clks, res->clks);
	if (ret) {
		dev_err(dev, "cannot prepare/enable clocks\n");
		regulator_bulk_disable(ARRAY_SIZE(res->supplies), res->supplies);
		return ret;
	}

	return 0;
}

static int qcom_pcie_post_init_2_3_2(struct qcom_pcie *pcie)
{
	u32 val;

	/* Force PHY out of lowest power state */
	val = readl(pcie->parf + PARF_PHY_CTRL);
	val &= ~PHY_TEST_PWR_DOWN;
	writel(val, pcie->parf + PARF_PHY_CTRL);

	qcom_pcie_configure_dbi_base(pcie);

	/* MAC PHY_POWERDOWN MUX DISABLE  */
	val = readl(pcie->parf + PARF_SYS_CTRL);
	val &= ~MAC_PHY_POWERDOWN_IN_P2_D_MUX_EN;
	writel(val, pcie->parf + PARF_SYS_CTRL);

	val = readl(pcie->parf + PARF_MHI_CLOCK_RESET_CTRL);
	val |= BYPASS;
	writel(val, pcie->parf + PARF_MHI_CLOCK_RESET_CTRL);

	val = readl(pcie->parf + PARF_AXI_MSTR_WR_ADDR_HALT_V2);
	val |= EN;
	writel(val, pcie->parf + PARF_AXI_MSTR_WR_ADDR_HALT_V2);

	qcom_pcie_set_slot_cap(pcie->pci);

	return 0;
}

static int qcom_pcie_get_resources_2_4_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_4_0 *res = &pcie->res.v2_4_0;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	bool is_ipq = of_device_is_compatible(dev->of_node, "qcom,pcie-ipq4019");
	int ret;

	res->num_clks = devm_clk_bulk_get_all(dev, &res->clks);
	if (res->num_clks < 0) {
		dev_err(dev, "Failed to get clocks\n");
		return res->num_clks;
	}

	res->resets[0].id = "axi_m";
	res->resets[1].id = "axi_s";
	res->resets[2].id = "axi_m_sticky";
	res->resets[3].id = "pipe_sticky";
	res->resets[4].id = "pwr";
	res->resets[5].id = "ahb";
	res->resets[6].id = "pipe";
	res->resets[7].id = "axi_m_vmid";
	res->resets[8].id = "axi_s_xpu";
	res->resets[9].id = "parf";
	res->resets[10].id = "phy";
	res->resets[11].id = "phy_ahb";

	res->num_resets = is_ipq ? 12 : 6;

	ret = devm_reset_control_bulk_get_exclusive(dev, res->num_resets, res->resets);
	if (ret < 0)
		return ret;

	return 0;
}

static void qcom_pcie_deinit_2_4_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_4_0 *res = &pcie->res.v2_4_0;
	u32 val;

	/* Force PHY to lowest power state*/
	val = readl(pcie->parf + PARF_PHY_CTRL);
	val |= PHY_TEST_PWR_DOWN;
	writel(val, pcie->parf + PARF_PHY_CTRL);

	reset_control_bulk_assert(res->num_resets, res->resets);
	clk_bulk_disable_unprepare(res->num_clks, res->clks);
}

static int qcom_pcie_init_2_4_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_4_0 *res = &pcie->res.v2_4_0;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	int ret;

	ret = reset_control_bulk_assert(res->num_resets, res->resets);
	if (ret < 0) {
		dev_err(dev, "cannot assert resets\n");
		return ret;
	}

	usleep_range(10000, 12000);

	ret = reset_control_bulk_deassert(res->num_resets, res->resets);
	if (ret < 0) {
		dev_err(dev, "cannot deassert resets\n");
		return ret;
	}

	usleep_range(10000, 12000);

	ret = clk_bulk_prepare_enable(res->num_clks, res->clks);
	if (ret) {
		reset_control_bulk_assert(res->num_resets, res->resets);
		return ret;
	}

	return 0;
}

static int qcom_pcie_get_resources_2_3_3(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_3_3 *res = &pcie->res.v2_3_3;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	int ret;

	res->num_clks = devm_clk_bulk_get_all(dev, &res->clks);
	if (res->num_clks < 0) {
		dev_err(dev, "Failed to get clocks\n");
		return res->num_clks;
	}

	res->rst[0].id = "axi_m";
	res->rst[1].id = "axi_s";
	res->rst[2].id = "pipe";
	res->rst[3].id = "axi_m_sticky";
	res->rst[4].id = "sticky";
	res->rst[5].id = "ahb";
	res->rst[6].id = "sleep";

	ret = devm_reset_control_bulk_get_exclusive(dev, ARRAY_SIZE(res->rst), res->rst);
	if (ret < 0)
		return ret;

	return 0;
}

static void qcom_pcie_deinit_2_3_3(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_3_3 *res = &pcie->res.v2_3_3;
	u32 val;

	/* Force PHY to lowest power state */
	val = readl(pcie->parf + PARF_PHY_CTRL);
	val |= PHY_TEST_PWR_DOWN;
	writel(val, pcie->parf + PARF_PHY_CTRL);

	clk_bulk_disable_unprepare(res->num_clks, res->clks);
}

static int qcom_pcie_init_2_3_3(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_3_3 *res = &pcie->res.v2_3_3;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	int ret;

	ret = reset_control_bulk_assert(ARRAY_SIZE(res->rst), res->rst);
	if (ret < 0) {
		dev_err(dev, "cannot assert resets\n");
		return ret;
	}

	usleep_range(2000, 2500);

	ret = reset_control_bulk_deassert(ARRAY_SIZE(res->rst), res->rst);
	if (ret < 0) {
		dev_err(dev, "cannot deassert resets\n");
		return ret;
	}

	/*
	 * Don't have a way to see if the reset has completed.
	 * Wait for some time.
	 */
	usleep_range(2000, 2500);

	ret = clk_bulk_prepare_enable(res->num_clks, res->clks);
	if (ret) {
		dev_err(dev, "cannot prepare/enable clocks\n");
		goto err_assert_resets;
	}

	return 0;

err_assert_resets:
	/*
	 * Not checking for failure, will anyway return
	 * the original failure in 'ret'.
	 */
	reset_control_bulk_assert(ARRAY_SIZE(res->rst), res->rst);

	return ret;
}

static int qcom_pcie_post_init_2_3_3(struct qcom_pcie *pcie)
{
	struct dw_pcie *pci = pcie->pci;
	u16 offset = dw_pcie_find_capability(pci, PCI_CAP_ID_EXP);
	u32 val;

	/* Force PHY out of lowest power state */
	val = readl(pcie->parf + PARF_PHY_CTRL);
	val &= ~PHY_TEST_PWR_DOWN;
	writel(val, pcie->parf + PARF_PHY_CTRL);

	qcom_pcie_configure_dbi_atu_base(pcie);

	writel(MST_WAKEUP_EN | SLV_WAKEUP_EN | MSTR_ACLK_CGC_DIS
		| SLV_ACLK_CGC_DIS | CORE_CLK_CGC_DIS |
		AUX_PWR_DET | L23_CLK_RMV_DIS | L1_CLK_RMV_DIS,
		pcie->parf + PARF_SYS_CTRL);
	writel(0, pcie->parf + PARF_Q2A_FLUSH);

	writel(PCI_COMMAND_MASTER, pci->dbi_base + PCI_COMMAND);

	dw_pcie_dbi_ro_wr_en(pci);

	writel(PCIE_CAP_SLOT_VAL, pci->dbi_base + offset + PCI_EXP_SLTCAP);

	val = readl(pci->dbi_base + offset + PCI_EXP_LNKCAP);
	val &= ~PCI_EXP_LNKCAP_ASPMS;
	writel(val, pci->dbi_base + offset + PCI_EXP_LNKCAP);

	writel(PCI_EXP_DEVCTL2_COMP_TMOUT_DIS, pci->dbi_base + offset +
		PCI_EXP_DEVCTL2);

	dw_pcie_dbi_ro_wr_dis(pci);

	qcom_pcie_init_outbound_blocker(pcie);

	return 0;
}

static int qcom_pcie_get_resources_2_7_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_7_0 *res = &pcie->res.v2_7_0;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	int ret;

	res->rst = devm_reset_control_array_get_exclusive(dev);
	if (IS_ERR(res->rst))
		return PTR_ERR(res->rst);

	res->supplies[0].supply = "vdda";
	res->supplies[1].supply = "vddpe-3v3";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(res->supplies),
				      res->supplies);
	if (ret)
		return ret;

	res->num_clks = devm_clk_bulk_get_all(dev, &res->clks);
	if (res->num_clks < 0) {
		dev_err(dev, "Failed to get clocks\n");
		return res->num_clks;
	}

	return 0;
}

static int qcom_pcie_init_2_7_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_7_0 *res = &pcie->res.v2_7_0;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	u32 val;
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(res->supplies), res->supplies);
	if (ret < 0) {
		dev_err(dev, "cannot enable regulators\n");
		return ret;
	}

	ret = clk_bulk_prepare_enable(res->num_clks, res->clks);
	if (ret < 0)
		goto err_disable_regulators;

	ret = reset_control_assert(res->rst);
	if (ret) {
		dev_err(dev, "reset assert failed (%d)\n", ret);
		goto err_disable_clocks;
	}

	usleep_range(1000, 1500);

	ret = reset_control_deassert(res->rst);
	if (ret) {
		dev_err(dev, "reset deassert failed (%d)\n", ret);
		goto err_disable_clocks;
	}

	/* Wait for reset to complete, required on SM8450 */
	usleep_range(1000, 1500);

	/* configure PCIe to RC mode */
	writel(DEVICE_TYPE_RC, pcie->parf + PARF_DEVICE_TYPE);

	/* Force PHY out of lowest power state */
	val = readl(pcie->parf + PARF_PHY_CTRL);
	val &= ~PHY_TEST_PWR_DOWN;
	writel(val, pcie->parf + PARF_PHY_CTRL);

	qcom_pcie_configure_dbi_atu_base(pcie);

	/* MAC PHY_POWERDOWN MUX DISABLE  */
	val = readl(pcie->parf + PARF_SYS_CTRL);
	val &= ~MAC_PHY_POWERDOWN_IN_P2_D_MUX_EN;
	writel(val, pcie->parf + PARF_SYS_CTRL);

	val = readl(pcie->parf + PARF_MHI_CLOCK_RESET_CTRL);
	val |= BYPASS;
	writel(val, pcie->parf + PARF_MHI_CLOCK_RESET_CTRL);

	/* Enable L1 and L1SS */
	val = readl(pcie->parf + PARF_PM_CTRL);
	val &= ~REQ_NOT_ENTR_L1;
	writel(val, pcie->parf + PARF_PM_CTRL);

	pci->l1ss_support = true;

	val = readl(pcie->parf + PARF_AXI_MSTR_WR_ADDR_HALT_V2);
	val |= EN;
	writel(val, pcie->parf + PARF_AXI_MSTR_WR_ADDR_HALT_V2);

	return 0;
err_disable_clocks:
	clk_bulk_disable_unprepare(res->num_clks, res->clks);
err_disable_regulators:
	regulator_bulk_disable(ARRAY_SIZE(res->supplies), res->supplies);

	return ret;
}

static int qcom_pcie_post_init_2_7_0(struct qcom_pcie *pcie)
{
	const struct qcom_pcie_cfg *pcie_cfg = pcie->cfg;

	if (pcie_cfg->override_no_snoop)
		writel(WR_NO_SNOOP_OVERRIDE_EN | RD_NO_SNOOP_OVERRIDE_EN,
				pcie->parf + PARF_NO_SNOOP_OVERRIDE);

	qcom_pcie_set_slot_cap(pcie->pci);

	qcom_pcie_init_outbound_blocker(pcie);

	return 0;
}

static int qcom_pcie_enable_aspm(struct pci_dev *pdev, void *userdata)
{
	/*
	 * Downstream devices need to be in D0 state before enabling PCI PM
	 * substates.
	 */
	pci_set_power_state_locked(pdev, PCI_D0);
	pci_enable_link_state_locked(pdev, PCIE_LINK_STATE_ALL);

	return 0;
}

static void qcom_pcie_host_post_init_2_7_0(struct qcom_pcie *pcie)
{
	struct dw_pcie_rp *pp = &pcie->pci->pp;

	pci_walk_bus(pp->bridge->bus, qcom_pcie_enable_aspm, NULL);
}

static void qcom_pcie_deinit_2_7_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_7_0 *res = &pcie->res.v2_7_0;
	u32 val;

	/* Force PHY to lowest power state */
	val = readl(pcie->parf + PARF_PHY_CTRL);
	val |= PHY_TEST_PWR_DOWN;
	writel(val, pcie->parf + PARF_PHY_CTRL);

	clk_bulk_disable_unprepare(res->num_clks, res->clks);

	regulator_bulk_disable(ARRAY_SIZE(res->supplies), res->supplies);
}

static int qcom_pcie_config_sid_1_9_0(struct qcom_pcie *pcie)
{
	void __iomem *bdf_to_sid_base = pcie->parf + PARF_BDF_TO_SID_TABLE_N;
	struct device *dev = pcie->pci->dev;
	struct device_node *iommu_np;
	u8 qcom_pcie_crc8_table[CRC8_TABLE_SIZE];
	const __be32 *map;
	u32 iommu_cells, entry_cells, phandle, smmu_sid_base;
	int i, nr_cells, nr_map, size = 0;
	u32 val;

	map = of_get_property(dev->of_node, "iommu-map", &size);
	if (!map || !size)
		return 0;

	if (size % sizeof(*map)) {
		dev_err(dev, "Malformed iommu-map property\n");
		return -EINVAL;
	}
	nr_cells = size / sizeof(*map);

	/*
	 * Each iommu-map entry is: rid-base (1 cell), phandle (1 cell),
	 * IOMMU specifier (#iommu-cells cells), length (1 cell). Read
	 * #iommu-cells from the IOMMU provider referenced by the first
	 * entry to compute the per-entry stride.
	 */
	phandle = be32_to_cpu(map[1]);
	iommu_np = of_find_node_by_phandle(phandle);
	if (!iommu_np) {
		dev_err(dev, "Failed to find IOMMU node in iommu-map\n");
		return -ENODEV;
	}

	if (of_property_read_u32(iommu_np, "#iommu-cells", &iommu_cells))
		iommu_cells = 1;
	of_node_put(iommu_np);

	entry_cells = 3 + iommu_cells;

	/*
	 * Retain backward compatibility with DTs that describe iommu-map
	 * with 4-cell entries against an IOMMU declaring #iommu-cells = 2,
	 * matching the fallback in drivers/of/base.c::of_check_bad_map().
	 */
	if (iommu_cells == 2 && !(nr_cells % 4)) {
		bool legacy = true;

		for (i = 0; i < nr_cells; i += 4) {
			if (be32_to_cpu(map[i + 1]) != phandle ||
			    be32_to_cpu(map[i + 3]) != 1) {
				legacy = false;
				break;
			}
		}

		if (legacy) {
			dev_warn_once(dev, "iommu-map has 1-cell entries with #iommu-cells=2, using 1-cell\n");
			entry_cells = 4;
		}
	}

	if (nr_cells % entry_cells) {
		dev_err(dev, "Malformed iommu-map property\n");
		return -EINVAL;
	}
	nr_map = nr_cells / entry_cells;

	/* Enable BDF to SID translation by disabling bypass mode (default) */
	val = readl(pcie->parf + PARF_BDF_TO_SID_CFG);
	val &= ~BDF_TO_SID_BYPASS;
	writel(val, pcie->parf + PARF_BDF_TO_SID_CFG);

	crc8_populate_msb(qcom_pcie_crc8_table, QCOM_PCIE_CRC8_POLYNOMIAL);

	/* Registers need to be zero out first */
	memset_io(bdf_to_sid_base, 0, CRC8_TABLE_SIZE * sizeof(u32));

	/* Extract the SMMU SID base from the first entry of iommu-map */
	smmu_sid_base = be32_to_cpu(map[2]);

	/* Look for an available entry to hold the mapping */
	for (i = 0; i < nr_map; i++) {
		u32 bdf = be32_to_cpu(map[i * entry_cells]);
		u32 sid = be32_to_cpu(map[i * entry_cells + 2]);
		__be16 bdf_be = cpu_to_be16(bdf);
		u8 hash;

		hash = crc8(qcom_pcie_crc8_table, (u8 *)&bdf_be, sizeof(bdf_be), 0);

		val = readl(bdf_to_sid_base + hash * sizeof(u32));

		/* If the register is already populated, look for next available entry */
		while (val) {
			u8 current_hash = hash++;
			u8 next_mask = 0xff;

			/* If NEXT field is NULL then update it with next hash */
			if (!(val & next_mask)) {
				val |= (u32)hash;
				writel(val, bdf_to_sid_base + current_hash * sizeof(u32));
			}

			val = readl(bdf_to_sid_base + hash * sizeof(u32));
		}

		/* BDF [31:16] | SID [15:8] | NEXT [7:0] */
		val = bdf << 16 | (sid - smmu_sid_base) << 8 | 0;
		writel(val, bdf_to_sid_base + hash * sizeof(u32));
	}

	return 0;
}

static int qcom_pcie_get_resources_2_9_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_9_0 *res = &pcie->res.v2_9_0;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;

	res->num_clks = devm_clk_bulk_get_all(dev, &res->clks);
	if (res->num_clks < 0) {
		dev_err(dev, "Failed to get clocks\n");
		return res->num_clks;
	}

	res->rst = devm_reset_control_array_get_exclusive(dev);
	if (IS_ERR(res->rst))
		return PTR_ERR(res->rst);

	return 0;
}

static void qcom_pcie_deinit_2_9_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_9_0 *res = &pcie->res.v2_9_0;
	u32 val;

	/* Force PHY to lowest power state */
	val = readl(pcie->parf + PARF_PHY_CTRL);
	val |= PHY_TEST_PWR_DOWN;
	writel(val, pcie->parf + PARF_PHY_CTRL);

	clk_bulk_disable_unprepare(res->num_clks, res->clks);
}

static int qcom_pcie_init_2_9_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_9_0 *res = &pcie->res.v2_9_0;
	struct device *dev = pcie->pci->dev;
	int ret;

	ret = reset_control_assert(res->rst);
	if (ret) {
		dev_err(dev, "reset assert failed (%d)\n", ret);
		return ret;
	}

	/*
	 * Delay periods before and after reset deassert are working values
	 * from downstream Codeaurora kernel
	 */
	usleep_range(2000, 2500);

	ret = reset_control_deassert(res->rst);
	if (ret) {
		dev_err(dev, "reset deassert failed (%d)\n", ret);
		return ret;
	}

	usleep_range(2000, 2500);

	return clk_bulk_prepare_enable(res->num_clks, res->clks);
}

static int qcom_pcie_post_init_2_9_0(struct qcom_pcie *pcie)
{
	struct dw_pcie *pci = pcie->pci;
	u16 offset = dw_pcie_find_capability(pci, PCI_CAP_ID_EXP);
	u32 val;
	int i;

	/* Force PHY out of lowest power state */
	val = readl(pcie->parf + PARF_PHY_CTRL);
	val &= ~PHY_TEST_PWR_DOWN;
	writel(val, pcie->parf + PARF_PHY_CTRL);

	qcom_pcie_configure_dbi_atu_base(pcie);

	writel(DEVICE_TYPE_RC, pcie->parf + PARF_DEVICE_TYPE);
	writel(BYPASS | MSTR_AXI_CLK_EN | AHB_CLK_EN,
		pcie->parf + PARF_MHI_CLOCK_RESET_CTRL);
	writel(GEN3_CTRL_RXEQ_RGRDLESS_RXTS |
		GEN3_CTRL_GEN3_ZRXDC_NONCOMPL,
		pci->dbi_base + GEN3_CTRL);

	writel(MST_WAKEUP_EN | SLV_WAKEUP_EN | MSTR_ACLK_CGC_DIS |
		SLV_ACLK_CGC_DIS | CORE_CLK_CGC_DIS |
		AUX_PWR_DET | L23_CLK_RMV_DIS | L1_CLK_RMV_DIS,
		pcie->parf + PARF_SYS_CTRL);

	writel(0, pcie->parf + PARF_Q2A_FLUSH);

	dw_pcie_dbi_ro_wr_en(pci);

	writel(PCIE_CAP_SLOT_VAL, pci->dbi_base + offset + PCI_EXP_SLTCAP);

	val = readl(pci->dbi_base + offset + PCI_EXP_LNKCAP);
	val &= ~PCI_EXP_LNKCAP_ASPMS;
	writel(val, pci->dbi_base + offset + PCI_EXP_LNKCAP);

	writel(PCI_EXP_DEVCTL2_COMP_TMOUT_DIS, pci->dbi_base + offset +
			PCI_EXP_DEVCTL2);

	dw_pcie_dbi_ro_wr_dis(pci);

	for (i = 0; i < 256; i++)
		writel(0, pcie->parf + PARF_BDF_TO_SID_TABLE_N + (4 * i));

	qcom_pcie_init_outbound_blocker(pcie);

	return 0;
}

static bool qcom_pcie_link_up(struct dw_pcie *pci)
{
	u16 offset = dw_pcie_find_capability(pci, PCI_CAP_ID_EXP);
	u16 val = readw(pci->dbi_base + offset + PCI_EXP_LNKSTA);

	return val & PCI_EXP_LNKSTA_DLLLA;
}

static enum dw_pcie_ltssm qcom_pcie_get_ltssm(struct dw_pcie *pci)
{
	struct qcom_pcie *pcie = to_qcom_pcie(pci);
	u32 val;

	if (pcie->cfg->ops->get_ltssm)
		return pcie->cfg->ops->get_ltssm(pcie);

	val = readl(pcie->parf + PARF_LTSSM);

	return (enum dw_pcie_ltssm)FIELD_GET(PARF_LTSSM_STATE_MASK, val);
}

static void qcom_pcie_phy_power_off(struct qcom_pcie *pcie)
{
	struct qcom_pcie_port *port;

	list_for_each_entry(port, &pcie->ports, list)
		phy_power_off(port->phy);
}

static int qcom_pcie_phy_power_on(struct qcom_pcie *pcie)
{
	struct qcom_pcie_port *port;
	int ret;

	list_for_each_entry(port, &pcie->ports, list) {
		ret = phy_set_mode_ext(port->phy, PHY_MODE_PCIE, PHY_MODE_PCIE_RC);
		if (ret)
			return ret;

		ret = phy_power_on(port->phy);
		if (ret) {
			qcom_pcie_phy_power_off(pcie);
			return ret;
		}
	}

	return 0;
}

static void qcom_pcie_configure_ports(struct qcom_pcie *pcie)
{
	struct qcom_pcie_port *port;

	list_for_each_entry(port, &pcie->ports, list)
		dw_pcie_program_t_power_on(pcie->pci, port->l1ss_t_power_on);
}

static void qcom_pcie_enable_outbound_blocker(struct qcom_pcie *pcie)
{
	u32 sys_ctrl;

	sys_ctrl = readl(pcie->parf + PARF_SYS_CTRL);
	sys_ctrl |= OUTBOUND_BLOCKER_EN;
	writel(sys_ctrl, pcie->parf + PARF_SYS_CTRL);

	/* Flush the write so the blocker is enabled before this function returns */
	readl(pcie->parf + PARF_SYS_CTRL);
}

static int qcom_pcie_host_init(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct qcom_pcie *pcie = to_qcom_pcie(pci);
	int ret;

	qcom_pcie_perst_assert(pcie);

	ret = pcie->cfg->ops->init(pcie);
	if (ret)
		return ret;

	ret = qcom_pcie_phy_power_on(pcie);
	if (ret)
		goto err_deinit;

	if (!pci->suspended) {
		ret = pci_pwrctrl_create_devices(pci->dev);
		if (ret)
			goto err_disable_phy;
	}

	if (!pp->skip_pwrctrl_off) {
		ret = pci_pwrctrl_power_on_devices(pci->dev);
		if (ret)
			goto err_pwrctrl_destroy;
	}

	if (pcie->cfg->ops->post_init) {
		ret = pcie->cfg->ops->post_init(pcie);
		if (ret)
			goto err_pwrctrl_power_off;
	}

	qcom_pcie_clear_aspm_l0s(pcie->pci);
	dw_pcie_remove_capability(pcie->pci, PCI_CAP_ID_MSIX);
	dw_pcie_remove_ext_capability(pcie->pci, PCI_EXT_CAP_ID_DPC);

	qcom_pcie_configure_ports(pcie);

	qcom_pcie_perst_deassert(pcie);

	if (pcie->cfg->ops->config_sid) {
		ret = pcie->cfg->ops->config_sid(pcie);
		if (ret)
			goto err_assert_reset;
	}

	pp->bridge->reset_root_port = qcom_pcie_reset_root_port;

	if (pcie->global_irq)
		writel_relaxed(PARF_INT_ALL_LINK_DOWN | PARF_INT_MSI_DEV_0_7,
			       pcie->parf + PARF_INT_ALL_MASK);

	return 0;

err_assert_reset:
	qcom_pcie_perst_assert(pcie);
err_pwrctrl_power_off:
	if (!pp->skip_pwrctrl_off)
		pci_pwrctrl_power_off_devices(pci->dev);
err_pwrctrl_destroy:
	if (ret != -EPROBE_DEFER && !pci->suspended)
		pci_pwrctrl_destroy_devices(pci->dev);
err_disable_phy:
	qcom_pcie_phy_power_off(pcie);
err_deinit:
	pcie->cfg->ops->deinit(pcie);

	return ret;
}

static void qcom_pcie_host_deinit(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct qcom_pcie *pcie = to_qcom_pcie(pci);

	qcom_pcie_perst_assert(pcie);

	if (pcie->global_irq) {
		writel_relaxed(0, pcie->parf + PARF_INT_ALL_MASK);
		writel(~0, pcie->parf + PARF_INT_ALL_CLEAR);
	}

	if (!pci->pp.skip_pwrctrl_off) {
		/*
		 * No need to destroy pwrctrl devices as this function only
		 * gets called during system suspend as of now.
		 */
		pci_pwrctrl_power_off_devices(pci->dev);
	}

	qcom_pcie_phy_power_off(pcie);
	pcie->cfg->ops->deinit(pcie);
}

static void qcom_pcie_host_post_init(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct qcom_pcie *pcie = to_qcom_pcie(pci);

	/*
	 * During system suspend, the Qcom RC driver may turn off the
	 * analog circuitry of PHY and remove controller votes to save
	 * power. If the link is in L1SS and the endpoint asserts CLKREQ#
	 * to exit L1SS, the time required to wake the system and restore
	 * the PHY/REFCLK may exceed the L1SS exit timing (L10_REFCLK_ON +
	 * T_COMMONMODE), resulting in Link Down (LDn) and a reset of the
	 * endpoint. Set this flag to indicate this limitation to client
	 * drivers so that they can avoid relying on device state being
	 * preserved during system suspend.
	 */
	pp->bridge->broken_l1ss_resume = true;

	if (pcie->cfg->ops->host_post_init)
		pcie->cfg->ops->host_post_init(pcie);
}

static void qcom_pcie_host_pme_turn_off(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);

	writel(ELBI_SYS_CTRL_PME_TURNOFF_MSG, pci->elbi_base + ELBI_SYS_CTRL);
}

static const struct dw_pcie_host_ops qcom_pcie_dw_ops = {
	.init		= qcom_pcie_host_init,
	.deinit		= qcom_pcie_host_deinit,
	.post_init	= qcom_pcie_host_post_init,
	.pme_turn_off	= qcom_pcie_host_pme_turn_off,
};

/* Qcom IP rev.: 2.1.0	Synopsys IP rev.: 4.01a */
static const struct qcom_pcie_ops ops_2_1_0 = {
	.get_resources = qcom_pcie_get_resources_2_1_0,
	.init = qcom_pcie_init_2_1_0,
	.post_init = qcom_pcie_post_init_2_1_0,
	.deinit = qcom_pcie_deinit_2_1_0,
	.ltssm_enable = qcom_pcie_2_1_0_ltssm_enable,
	.get_ltssm = qcom_pcie_2_1_0_get_ltssm,
};

/* Qcom IP rev.: 1.0.0	Synopsys IP rev.: 4.11a */
static const struct qcom_pcie_ops ops_1_0_0 = {
	.get_resources = qcom_pcie_get_resources_1_0_0,
	.init = qcom_pcie_init_1_0_0,
	.post_init = qcom_pcie_post_init_1_0_0,
	.deinit = qcom_pcie_deinit_1_0_0,
	.ltssm_enable = qcom_pcie_2_1_0_ltssm_enable,
	.get_ltssm = qcom_pcie_2_1_0_get_ltssm,
};

/* Qcom IP rev.: 2.3.2	Synopsys IP rev.: 4.21a */
static const struct qcom_pcie_ops ops_2_3_2 = {
	.get_resources = qcom_pcie_get_resources_2_3_2,
	.init = qcom_pcie_init_2_3_2,
	.post_init = qcom_pcie_post_init_2_3_2,
	.deinit = qcom_pcie_deinit_2_3_2,
	.ltssm_enable = qcom_pcie_2_3_2_ltssm_enable,
};

/* Qcom IP rev.: 2.4.0	Synopsys IP rev.: 4.20a */
static const struct qcom_pcie_ops ops_2_4_0 = {
	.get_resources = qcom_pcie_get_resources_2_4_0,
	.init = qcom_pcie_init_2_4_0,
	.post_init = qcom_pcie_post_init_2_3_2,
	.deinit = qcom_pcie_deinit_2_4_0,
	.ltssm_enable = qcom_pcie_2_3_2_ltssm_enable,
};

/* Qcom IP rev.: 2.3.3	Synopsys IP rev.: 4.30a */
static const struct qcom_pcie_ops ops_2_3_3 = {
	.get_resources = qcom_pcie_get_resources_2_3_3,
	.init = qcom_pcie_init_2_3_3,
	.post_init = qcom_pcie_post_init_2_3_3,
	.deinit = qcom_pcie_deinit_2_3_3,
	.ltssm_enable = qcom_pcie_2_3_2_ltssm_enable,
};

/* Qcom IP rev.: 2.7.0	Synopsys IP rev.: 4.30a */
static const struct qcom_pcie_ops ops_2_7_0 = {
	.get_resources = qcom_pcie_get_resources_2_7_0,
	.init = qcom_pcie_init_2_7_0,
	.post_init = qcom_pcie_post_init_2_7_0,
	.deinit = qcom_pcie_deinit_2_7_0,
	.ltssm_enable = qcom_pcie_2_3_2_ltssm_enable,
};

/* Qcom IP rev.: 1.9.0 */
static const struct qcom_pcie_ops ops_1_9_0 = {
	.get_resources = qcom_pcie_get_resources_2_7_0,
	.init = qcom_pcie_init_2_7_0,
	.post_init = qcom_pcie_post_init_2_7_0,
	.host_post_init = qcom_pcie_host_post_init_2_7_0,
	.deinit = qcom_pcie_deinit_2_7_0,
	.ltssm_enable = qcom_pcie_2_3_2_ltssm_enable,
	.config_sid = qcom_pcie_config_sid_1_9_0,
};

/* Qcom IP rev.: 1.21.0  Synopsys IP rev.: 5.60a */
static const struct qcom_pcie_ops ops_1_21_0 = {
	.get_resources = qcom_pcie_get_resources_2_7_0,
	.init = qcom_pcie_init_2_7_0,
	.post_init = qcom_pcie_post_init_2_7_0,
	.host_post_init = qcom_pcie_host_post_init_2_7_0,
	.deinit = qcom_pcie_deinit_2_7_0,
	.ltssm_enable = qcom_pcie_2_3_2_ltssm_enable,
};

/* Qcom IP rev.: 2.9.0  Synopsys IP rev.: 5.00a */
static const struct qcom_pcie_ops ops_2_9_0 = {
	.get_resources = qcom_pcie_get_resources_2_9_0,
	.init = qcom_pcie_init_2_9_0,
	.post_init = qcom_pcie_post_init_2_9_0,
	.deinit = qcom_pcie_deinit_2_9_0,
	.ltssm_enable = qcom_pcie_2_3_2_ltssm_enable,
};

static const struct qcom_pcie_cfg cfg_1_0_0 = {
	.ops = &ops_1_0_0,
};

static const struct qcom_pcie_cfg cfg_1_9_0 = {
	.ops = &ops_1_9_0,
};

static const struct qcom_pcie_cfg cfg_1_34_0 = {
	.ops = &ops_1_9_0,
	.override_no_snoop = true,
	.no_l0s = true,
};

static const struct qcom_pcie_cfg cfg_2_1_0 = {
	.ops = &ops_2_1_0,
};

static const struct qcom_pcie_cfg cfg_2_3_2 = {
	.ops = &ops_2_3_2,
	.no_l0s = true,
};

static const struct qcom_pcie_cfg cfg_2_3_3 = {
	.ops = &ops_2_3_3,
};

static const struct qcom_pcie_cfg cfg_2_4_0 = {
	.ops = &ops_2_4_0,
};

static const struct qcom_pcie_cfg cfg_2_7_0 = {
	.ops = &ops_2_7_0,
};

static const struct qcom_pcie_cfg cfg_2_9_0 = {
	.ops = &ops_2_9_0,
};

static const struct qcom_pcie_cfg cfg_sc8280xp = {
	.ops = &ops_1_21_0,
	.no_l0s = true,
};

static const struct qcom_pcie_cfg cfg_fw_managed = {
	.firmware_managed = true,
};

static const struct dw_pcie_ops dw_pcie_ops = {
	.link_up = qcom_pcie_link_up,
	.start_link = qcom_pcie_start_link,
	.get_ltssm = qcom_pcie_get_ltssm,
};

static int qcom_pcie_icc_init(struct qcom_pcie *pcie)
{
	struct dw_pcie *pci = pcie->pci;
	int ret;

	pcie->icc_mem = devm_of_icc_get(pci->dev, "pcie-mem");
	if (IS_ERR(pcie->icc_mem))
		return PTR_ERR(pcie->icc_mem);

	pcie->icc_cpu = devm_of_icc_get(pci->dev, "cpu-pcie");
	if (IS_ERR(pcie->icc_cpu))
		return PTR_ERR(pcie->icc_cpu);
	/*
	 * Some Qualcomm platforms require interconnect bandwidth constraints
	 * to be set before enabling interconnect clocks.
	 *
	 * Set an initial peak bandwidth corresponding to single-lane Gen 1
	 * for the pcie-mem path.
	 */
	ret = icc_set_bw(pcie->icc_mem, 0, QCOM_PCIE_LINK_SPEED_TO_BW(1));
	if (ret) {
		dev_err(pci->dev, "Failed to set bandwidth for PCIe-MEM interconnect path: %d\n",
			ret);
		return ret;
	}

	/*
	 * Since the CPU-PCIe path is only used for activities like register
	 * access of the host controller and endpoint Config/BAR space access,
	 * HW team has recommended to use a minimal bandwidth of 1KBps just to
	 * keep the path active.
	 */
	ret = icc_set_bw(pcie->icc_cpu, 0, kBps_to_icc(1));
	if (ret) {
		dev_err(pci->dev, "Failed to set bandwidth for CPU-PCIe interconnect path: %d\n",
			ret);
		icc_set_bw(pcie->icc_mem, 0, 0);
		return ret;
	}

	return 0;
}

static void qcom_pcie_icc_opp_update(struct qcom_pcie *pcie)
{
	u32 offset, status, width, speed;
	struct dw_pcie *pci = pcie->pci;
	struct dev_pm_opp_key key = {};
	unsigned long freq_kbps;
	struct dev_pm_opp *opp;
	int ret, freq_mbps;

	offset = dw_pcie_find_capability(pci, PCI_CAP_ID_EXP);
	status = readw(pci->dbi_base + offset + PCI_EXP_LNKSTA);

	/* Only update constraints if link is up. */
	if (!(status & PCI_EXP_LNKSTA_DLLLA))
		return;

	speed = FIELD_GET(PCI_EXP_LNKSTA_CLS, status);
	width = FIELD_GET(PCI_EXP_LNKSTA_NLW, status);

	if (pcie->icc_mem) {
		ret = icc_set_bw(pcie->icc_mem, 0,
				 width * QCOM_PCIE_LINK_SPEED_TO_BW(speed));
		if (ret) {
			dev_err(pci->dev, "Failed to set bandwidth for PCIe-MEM interconnect path: %d\n",
				ret);
		}
	} else if (pcie->use_pm_opp) {
		freq_mbps = pcie_dev_speed_mbps(pcie_get_link_speed(speed));
		if (freq_mbps < 0)
			return;

		freq_kbps = freq_mbps * KILO;
		opp = dev_pm_opp_find_level_exact(pci->dev, speed);
		if (IS_ERR(opp)) {
			 /* opp-level is not defined use only frequency */
			opp = dev_pm_opp_find_freq_exact(pci->dev, freq_kbps * width,
							 true);
		} else {
			/* put opp-level OPP */
			dev_pm_opp_put(opp);

			key.freq = freq_kbps * width;
			key.level = speed;
			key.bw = 0;
			opp = dev_pm_opp_find_key_exact(pci->dev, &key, true);
		}
		if (!IS_ERR(opp)) {
			ret = dev_pm_opp_set_opp(pci->dev, opp);
			if (ret)
				dev_err(pci->dev, "Failed to set OPP for freq (%lu): %d\n",
					freq_kbps * width, ret);
			dev_pm_opp_put(opp);
		}
	}
}

static int qcom_pcie_set_max_opp(struct device *dev)
{
	unsigned long max_freq = ULONG_MAX;
	struct dev_pm_opp *opp;
	int ret;

	opp = dev_pm_opp_find_freq_floor(dev, &max_freq);
	if (IS_ERR(opp))
		return PTR_ERR(opp);

	ret = dev_pm_opp_set_opp(dev, opp);
	dev_pm_opp_put(opp);

	return ret;
}

/*
 * Qcom PCIe controllers only support one Root Port per controller instance. So
 * this function ignores the 'pci_dev' associated with the Root Port and just
 * resets the host bridge, which in turn resets the Root Port also.
 */
static int qcom_pcie_reset_root_port(struct pci_host_bridge *bridge,
				  struct pci_dev *pdev)
{
	struct device *dev = bridge->dev.parent;
	struct qcom_pcie *pcie = dev_get_drvdata(dev);
	struct dw_pcie *pci = pcie->pci;
	struct dw_pcie_rp *pp = &pci->pp;
	u32 val;
	int ret;

	guard(mutex)(&pcie->reset_lock);

	/* Wait for the pending transactions to be completed */
	ret = readl_relaxed_poll_timeout(pcie->parf + PARF_STATUS, val,
					 val & FLUSH_COMPLETED, 10,
					 FLUSH_TIMEOUT_US);
	if (ret) {
		dev_err(dev, "Flush completion failed: %d\n", ret);
		return ret;
	}

	/* Clear the FLUSH_MODE to allow the core to be reset */
	val = readl(pcie->parf + PARF_LTSSM);
	val |= SW_CLEAR_FLUSH_MODE;
	writel(val, pcie->parf + PARF_LTSSM);

	/* Wait for the FLUSH_MODE to clear */
	ret = readl_relaxed_poll_timeout(pcie->parf + PARF_LTSSM, val,
					 !(val & FLUSH_MODE), 10,
					 FLUSH_TIMEOUT_US);
	if (ret) {
		dev_err(dev, "Flush mode clear failed: %d\n", ret);
		return ret;
	}

	qcom_pcie_host_deinit(pp);

	ret = qcom_pcie_host_init(pp);
	if (ret) {
		dev_err(dev, "Host init failed\n");
		return ret;
	}

	ret = dw_pcie_setup_rc(pp);
	if (ret)
		return ret;

	qcom_pcie_start_link(pci);
	qcom_pcie_retry_modem(pcie);

	ret = dw_pcie_wait_for_link(pci);
	/* This linkdown might have been a hot-unplug */
	if (ret == -ENODEV)
		ret = 0;
	if (ret)
		return ret;

	dev_dbg(dev, "Root Port reset completed\n");

	return 0;
}

static int qcom_pcie_link_transition_count(struct seq_file *s, void *data)
{
	struct qcom_pcie *pcie = (struct qcom_pcie *)dev_get_drvdata(s->private);

	seq_printf(s, "L0s transition count: %u\n",
		   readl_relaxed(pcie->mhi + PARF_DEBUG_CNT_PM_LINKST_IN_L0S));

	seq_printf(s, "L1 transition count: %u\n",
		   readl_relaxed(pcie->mhi + PARF_DEBUG_CNT_PM_LINKST_IN_L1));

	seq_printf(s, "L1.1 transition count: %u\n",
		   readl_relaxed(pcie->mhi + PARF_DEBUG_CNT_AUX_CLK_IN_L1SUB_L1));

	seq_printf(s, "L1.2 transition count: %u\n",
		   readl_relaxed(pcie->mhi + PARF_DEBUG_CNT_AUX_CLK_IN_L1SUB_L2));

	seq_printf(s, "L2 transition count: %u\n",
		   readl_relaxed(pcie->mhi + PARF_DEBUG_CNT_PM_LINKST_IN_L2));

	return 0;
}

static void qcom_pcie_init_debugfs(struct qcom_pcie *pcie)
{
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	char *name;

	name = devm_kasprintf(dev, GFP_KERNEL, "%pOFP", dev->of_node);
	if (!name)
		return;

	pcie->debugfs = debugfs_create_dir(name, NULL);
	debugfs_create_devm_seqfile(dev, "link_transition_count", pcie->debugfs,
				    qcom_pcie_link_transition_count);
}

static irqreturn_t qcom_pcie_global_irq_thread(int irq, void *data)
{
	struct qcom_pcie *pcie = data;
	struct dw_pcie_rp *pp = &pcie->pci->pp;
	struct device *dev = pcie->pci->dev;
	struct pci_dev *port;
	unsigned long status = readl_relaxed(pcie->parf + PARF_INT_ALL_STATUS);

	writel_relaxed(status, pcie->parf + PARF_INT_ALL_CLEAR);

	if (test_and_clear_bit(INT_ALL_LINK_DOWN, &status)) {
		if (pcie->cfg == &cfg_1_9_0 && of_machine_is_compatible("samsung,r8q") &&
		    pci_domain_nr(pp->bridge->bus) == 2)
			dev_warn_ratelimited(dev, "PCIe2 link down: LTSSM %#x, hold L0 %d, DRV %d\n",
					     readl(pcie->parf + PARF_LTSSM),
					     READ_ONCE(pcie->hold_l0), READ_ONCE(pcie->drv_owned));
		else
			dev_dbg(dev, "Received Link down event\n");

		mutex_lock(&pcie->reset_lock);
		qcom_pcie_enable_outbound_blocker(pcie);
		mutex_unlock(&pcie->reset_lock);

		for_each_pci_bridge(port, pp->bridge->bus) {
			if (pci_pcie_type(port) == PCI_EXP_TYPE_ROOT_PORT)
				pci_host_handle_link_down(port);
		}
	}

	return IRQ_HANDLED;
}

static void qcom_pci_free_msi(void *ptr)
{
	struct dw_pcie_rp *pp = (struct dw_pcie_rp *)ptr;

	if (pp && pp->use_imsi_rx)
		dw_pcie_free_msi(pp);
}

static int qcom_pcie_ecam_host_init(struct pci_config_window *cfg)
{
	struct device *dev = cfg->parent;
	struct dw_pcie_rp *pp;
	struct dw_pcie *pci;
	int ret;

	pci = devm_kzalloc_obj(dev, *pci);
	if (!pci)
		return -ENOMEM;

	pci->dev = dev;
	pp = &pci->pp;
	pci->dbi_base = cfg->win;
	pp->num_vectors = MSI_DEF_NUM_VECTORS;

	/*
	 * dw_pcie_msi_host_init() is called directly here, bypassing
	 * dw_pcie_host_init() where pp->lock is normally initialized.
	 */
	raw_spin_lock_init(&pp->lock);

	pp->use_imsi_rx = !pci_host_of_has_msi_map(dev);
	if (pp->use_imsi_rx) {
		ret = dw_pcie_msi_host_init(pp);
		if (ret)
			return ret;
	}

	dw_pcie_msi_init(pp);

	return devm_add_action_or_reset(dev, qcom_pci_free_msi, pp);
}

static const struct pci_ecam_ops pci_qcom_ecam_ops = {
	.init		= qcom_pcie_ecam_host_init,
	.pci_ops	= {
		.map_bus	= pci_ecam_map_bus,
		.read		= pci_generic_config_read,
		.write		= pci_generic_config_write,
	}
};

/* Check if @node is a child of @dev in DT */
static bool qcom_pcie_is_child_node(struct device *dev,
				    struct device_node *node)
{
	struct device_node *parent;

	for (parent = of_get_parent(node); parent;
	     parent = of_get_next_parent(parent)) {
		if (parent == dev->of_node) {
			of_node_put(parent);
			return true;
		}
	}

	return false;
}

/* Collect PERST# GPIOs from PCI bridge nodes depth-first, starting at @np */
static int qcom_pcie_parse_perst(struct qcom_pcie *pcie,
				 struct qcom_pcie_port *port,
				 struct device_node *np)
{
	struct device *dev = pcie->pci->dev;
	struct qcom_pcie_perst *perst;
	struct device_node *gpio_np;
	struct gpio_desc *reset;
	int ret;

	if (pcie->reset) {
		dev_warn_once(dev,
			      "Reusing PERST# from Root Complex node. DT needs to be fixed!\n");
		reset = pcie->reset;
		goto skip_perst_parsing;
	}

	if (!of_find_property(np, "reset-gpios", NULL))
		goto parse_child_node;

	/*
	 * Skip GPIOs provided by a PCIe device which is a child of the Root
	 * Complex (e.g., a PCIe switch with GPIO controller capability). Such
	 * controllers won't be available at RC probe time and their PERST#
	 * should be controlled by the respective PCI client driver
	 * implementation.
	 */
	gpio_np = of_parse_phandle(np, "reset-gpios", 0);
	if (!gpio_np) {
		dev_err(dev, "Failed to parse GPIO provider\n");
		return -EINVAL;
	}

	if (qcom_pcie_is_child_node(dev, gpio_np)) {
		of_node_put(gpio_np);
		goto parse_child_node;
	}
	of_node_put(gpio_np);

	reset = devm_fwnode_gpiod_get(dev, of_fwnode_handle(np), "reset",
				      GPIOD_OUT_HIGH, "PERST#");
	if (IS_ERR(reset)) {
		/*
		 * FIXME: GPIOLIB currently supports exclusive GPIO access only.
		 * Non exclusive access is broken. But shared PERST# requires
		 * non-exclusive access. So once GPIOLIB properly supports it,
		 * implement it here.
		 */
		if (PTR_ERR(reset) == -EBUSY)
			dev_err(dev, "Shared PERST# is not supported\n");

		return PTR_ERR(reset);
	}

skip_perst_parsing:
	perst = devm_kzalloc_obj(dev, *perst);
	if (!perst)
		return -ENOMEM;

	INIT_LIST_HEAD(&perst->list);
	perst->desc = reset;
	list_add_tail(&perst->list, &port->perst);

parse_child_node:
	for_each_available_child_of_node_scoped(np, child) {
		if (!of_node_is_type(child, "pci"))
			continue;

		ret = qcom_pcie_parse_perst(pcie, port, child);
		if (ret)
			return ret;
	}

	return 0;
}

static int qcom_pcie_parse_port(struct qcom_pcie *pcie, struct device_node *node)
{
	struct device *dev = pcie->pci->dev;
	struct qcom_pcie_port *port;
	struct phy *phy;
	int ret;

	if (of_machine_is_compatible("samsung,r8q") &&
	    of_property_match_string(node, "reset-names", "modem") >= 0)
		pcie->modem_reset = true;

	phy = devm_of_phy_get(dev, node, NULL);
	if (IS_ERR(phy))
		return PTR_ERR(phy);

	port = devm_kzalloc_obj(dev, *port);
	if (!port)
		return -ENOMEM;

	ret = phy_init(phy);
	if (ret)
		return ret;

	INIT_LIST_HEAD(&port->perst);

	ret = qcom_pcie_parse_perst(pcie, port, node);
	if (ret)
		return ret;

	/* TODO: Move to DWC core after multi Root Port support is added */
	of_property_read_u32(node, "t-power-on-us", &port->l1ss_t_power_on);

	port->phy = phy;
	INIT_LIST_HEAD(&port->list);
	list_add_tail(&port->list, &pcie->ports);

	return 0;
}

static int qcom_pcie_parse_ports(struct qcom_pcie *pcie)
{
	struct qcom_pcie_perst *perst, *tmp_perst;
	struct qcom_pcie_port *port, *tmp_port;
	struct device *dev = pcie->pci->dev;
	int ret = -ENODEV;

	if (of_find_property(dev->of_node, "perst-gpios", NULL)) {
		pcie->reset = devm_gpiod_get_optional(dev, "perst",
						      GPIOD_OUT_HIGH);
		if (IS_ERR(pcie->reset))
			return PTR_ERR(pcie->reset);
	}

	for_each_available_child_of_node_scoped(dev->of_node, of_port) {
		if (!of_node_is_type(of_port, "pci"))
			continue;
		ret = qcom_pcie_parse_port(pcie, of_port);
		if (ret)
			goto err_port_del;
	}

	return ret;

err_port_del:
	list_for_each_entry_safe(port, tmp_port, &pcie->ports, list) {
		list_for_each_entry_safe(perst, tmp_perst, &port->perst, list)
			list_del(&perst->list);
		phy_exit(port->phy);
		list_del(&port->list);
	}

	return ret;
}

static int qcom_pcie_parse_legacy_binding(struct qcom_pcie *pcie)
{
	struct device *dev = pcie->pci->dev;
	struct qcom_pcie_perst *perst;
	struct qcom_pcie_port *port;
	struct phy *phy;
	int ret;

	phy = devm_phy_optional_get(dev, "pciephy");
	if (IS_ERR(phy))
		return PTR_ERR(phy);

	ret = phy_init(phy);
	if (ret)
		return ret;

	port = devm_kzalloc_obj(dev, *port);
	if (!port)
		return -ENOMEM;

	perst = devm_kzalloc_obj(dev, *perst);
	if (!perst)
		return -ENOMEM;

	port->phy = phy;
	INIT_LIST_HEAD(&port->list);
	list_add_tail(&port->list, &pcie->ports);

	perst->desc = pcie->reset;
	INIT_LIST_HEAD(&port->perst);
	INIT_LIST_HEAD(&perst->list);
	list_add_tail(&perst->list, &port->perst);

	return 0;
}

static void qcom_pcie_put_qmp(void *data)
{
	qmp_put(data);
}

static int qcom_pcie_probe(struct platform_device *pdev)
{
	struct qcom_pcie_perst *perst, *tmp_perst;
	struct qcom_pcie_port *port, *tmp_port;
	const struct qcom_pcie_cfg *pcie_cfg;
	struct device *dev = &pdev->dev;
	struct qcom_pcie *pcie;
	struct dw_pcie_rp *pp;
	struct resource *res;
	struct dw_pcie *pci;
	int ret, irq;

	pcie_cfg = of_device_get_match_data(dev);
	if (!pcie_cfg) {
		dev_err(dev, "No platform data\n");
		return -ENODATA;
	}

	if (!pcie_cfg->firmware_managed && !pcie_cfg->ops) {
		dev_err(dev, "No platform ops\n");
		return -ENODATA;
	}

	pm_runtime_enable(dev);
	ret = pm_runtime_get_sync(dev);
	if (ret < 0)
		goto err_pm_runtime_put;

	if (pcie_cfg->firmware_managed) {
		struct pci_host_bridge *bridge;
		struct pci_config_window *cfg;

		bridge = devm_pci_alloc_host_bridge(dev, 0);
		if (!bridge) {
			ret = -ENOMEM;
			goto err_pm_runtime_put;
		}

		/* Parse and map our ECAM configuration space area */
		cfg = pci_host_common_ecam_create(dev, bridge,
				&pci_qcom_ecam_ops);
		if (IS_ERR(cfg)) {
			ret = PTR_ERR(cfg);
			goto err_pm_runtime_put;
		}

		bridge->sysdata = cfg;
		bridge->ops = (struct pci_ops *)&pci_qcom_ecam_ops.pci_ops;
		bridge->msi_domain = true;

		ret = pci_host_probe(bridge);
		if (ret)
			goto err_pm_runtime_put;

		return 0;
	}

	pcie = devm_kzalloc_obj(dev, *pcie);
	if (!pcie) {
		ret = -ENOMEM;
		goto err_pm_runtime_put;
	}

	pci = devm_kzalloc_obj(dev, *pci);
	if (!pci) {
		ret = -ENOMEM;
		goto err_pm_runtime_put;
	}

	INIT_LIST_HEAD(&pcie->ports);

	ret = devm_mutex_init(dev, &pcie->reset_lock);
	if (ret)
		goto err_pm_runtime_put;

	pci->dev = dev;
	pci->ops = &dw_pcie_ops;
	pp = &pci->pp;

	pcie->pci = pci;

	pcie->cfg = pcie_cfg;

	if (IS_REACHABLE(CONFIG_QCOM_AOSS_QMP) &&
	    of_device_is_compatible(dev->of_node, "qcom,pcie-sm8250") &&
	    of_property_present(dev->of_node, "qcom,qmp")) {
		pcie->qmp = qmp_get(dev);
		if (IS_ERR(pcie->qmp)) {
			ret = dev_err_probe(dev, PTR_ERR(pcie->qmp), "Cannot get AOSS channel\n");
			goto err_pm_runtime_put;
		}

		ret = devm_add_action_or_reset(dev, qcom_pcie_put_qmp, pcie->qmp);
		if (ret)
			goto err_pm_runtime_put;
	}

	pcie->parf = devm_platform_ioremap_resource_byname(pdev, "parf");
	if (IS_ERR(pcie->parf)) {
		ret = PTR_ERR(pcie->parf);
		goto err_pm_runtime_put;
	}

	/* MHI region is optional */
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "mhi");
	if (res) {
		pcie->mhi = devm_ioremap_resource(dev, res);
		if (IS_ERR(pcie->mhi)) {
			ret = PTR_ERR(pcie->mhi);
			goto err_pm_runtime_put;
		}
	}

	/* OPP table is optional */
	ret = devm_pm_opp_of_add_table(dev);
	if (ret && ret != -ENODEV) {
		dev_err_probe(dev, ret, "Failed to add OPP table\n");
		goto err_pm_runtime_put;
	}

	/*
	 * Before the PCIe link is initialized, vote for highest OPP in the OPP
	 * table, so that we are voting for maximum voltage corner for the
	 * link to come up in maximum supported speed. At the end of the
	 * probe(), OPP will be updated using qcom_pcie_icc_opp_update().
	 */
	if (!ret) {
		ret = qcom_pcie_set_max_opp(dev);
		if (ret) {
			dev_err_probe(dev, ret, "Failed to set max OPP\n");
			goto err_pm_runtime_put;
		}

		pcie->use_pm_opp = true;
	} else {
		/* Skip ICC init if OPP is supported as it is handled by OPP */
		ret = qcom_pcie_icc_init(pcie);
		if (ret)
			goto err_pm_runtime_put;
	}

	ret = pcie->cfg->ops->get_resources(pcie);
	if (ret)
		goto err_pm_runtime_put;

	pp->ops = &qcom_pcie_dw_ops;
	pcie->quick_resume = of_machine_is_compatible("samsung,r8q");

	ret = qcom_pcie_parse_ports(pcie);
	if (ret) {
		if (ret != -ENODEV) {
			dev_err_probe(pci->dev, ret,
				      "Failed to parse Root Port: %d\n", ret);
			goto err_pm_runtime_put;
		}

		/*
		 * In the case of properties not populated in Root Port node,
		 * fallback to the legacy method of parsing the Host Bridge
		 * node. This is to maintain DT backwards compatibility.
		 */
		ret = qcom_pcie_parse_legacy_binding(pcie);
		if (ret)
			goto err_pm_runtime_put;
	}

	platform_set_drvdata(pdev, pcie);

	ret = dw_pcie_host_init(pp);
	if (ret) {
		dev_err_probe(dev, ret, "cannot initialize host\n");
		goto err_phy_exit;
	}

	irq = platform_get_irq_byname_optional(pdev, "global");
	if (irq > 0) {
		const char *name;

		name = devm_kasprintf(dev, GFP_KERNEL, "qcom_pcie_global_irq%d",
				      pci_domain_nr(pp->bridge->bus));
		if (!name) {
			ret = -ENOMEM;
			goto err_host_deinit;
		}

		ret = devm_request_threaded_irq(&pdev->dev, irq, NULL,
						qcom_pcie_global_irq_thread,
						IRQF_ONESHOT, name, pcie);
		if (ret) {
			dev_err_probe(&pdev->dev, ret,
				      "Failed to request Global IRQ\n");
			goto err_host_deinit;
		}

		writel_relaxed(PARF_INT_ALL_LINK_DOWN | PARF_INT_MSI_DEV_0_7,
				pcie->parf + PARF_INT_ALL_MASK);

		pcie->global_irq = irq;
	}

	qcom_pcie_icc_opp_update(pcie);

	if (pcie->mhi)
		qcom_pcie_init_debugfs(pcie);

	return 0;

err_host_deinit:
	dw_pcie_host_deinit(pp);
err_phy_exit:
	list_for_each_entry_safe(port, tmp_port, &pcie->ports, list) {
		list_for_each_entry_safe(perst, tmp_perst, &port->perst, list)
			list_del(&perst->list);
		phy_exit(port->phy);
		list_del(&port->list);
	}
err_pm_runtime_put:
	pm_runtime_put(dev);
	pm_runtime_disable(dev);

	return ret;
}

static bool r8q_drv_gate_clks = true;
module_param(r8q_drv_gate_clks, bool, 0600);
MODULE_PARM_DESC(r8q_drv_gate_clks, "Drop PCIe2 clock votes after the SDX55 DRV ACK");

static bool r8q_drv_gate_phy = true;
module_param(r8q_drv_gate_phy, bool, 0600);
MODULE_PARM_DESC(r8q_drv_gate_phy, "Release shared PIPE and CFG AHB votes during r8q DRV");

/* PIPE is sequenced separately. Leave REFCLK and both TBU clocks alone. */
static const char * const qcom_drv_clk_names[] = {
	"aux", "cfg", "bus_master", "bus_slave", "slave_q2a",
};

static struct clk *qcom_pcie_drv_clk(struct qcom_pcie *pcie, const char *name)
{
	struct qcom_pcie_resources_2_7_0 *res = &pcie->res.v2_7_0;
	int i;

	for (i = 0; i < res->num_clks; i++)
		if (res->clks[i].id && !strcmp(res->clks[i].id, name))
			return res->clks[i].clk;

	return NULL;
}

static int qcom_pcie_drv_phy_notify(struct qcom_pcie *pcie, enum phy_pcie_state event)
{
	union phy_notify state = { .pcie_state = event };
	struct qcom_pcie_port *port;

	/* The SDX55 is the only device on this dedicated root complex. */
	if (!list_is_singular(&pcie->ports))
		return -ENODEV;
	port = list_first_entry(&pcie->ports, struct qcom_pcie_port, list);
	if (!port->phy)
		return -ENODEV;

	return phy_notify_state(port->phy, state);
}

static int qcom_pcie_drv_gate(struct qcom_pcie *pcie)
{
	struct clk *pipe = qcom_pcie_drv_clk(pcie, "pipe");
	int i, ret;

	if (!READ_ONCE(r8q_drv_gate_clks))
		return 0;

	/* Let the PHY stop PIPE before it switches the shared REFGEN mux. */
	clk_disable_unprepare(pipe);
	if (READ_ONCE(r8q_drv_gate_phy)) {
		ret = qcom_pcie_drv_phy_notify(pcie, PHY_PCIE_RETENTION_ENTER);
		if (ret) {
			if (clk_prepare_enable(pipe)) {
				pcie->drv_reclaim_failed = true;
				dev_err(pcie->pci->dev, "Cannot roll back PIPE clock\n");
			}
			dev_err(pcie->pci->dev, "Cannot retain modem PHY (%d)\n", ret);
			pcie->drv_failed = true;
			return ret;
		}
		pcie->drv_phy_retained = true;
	}

	for (i = ARRAY_SIZE(qcom_drv_clk_names) - 1; i >= 0; i--)
		clk_disable_unprepare(qcom_pcie_drv_clk(pcie, qcom_drv_clk_names[i]));
	pcie->drv_clks_off = true;
	return 0;
}

static int qcom_pcie_drv_ungate(struct qcom_pcie *pcie)
{
	int i, ret, err = 0;

	if (!pcie->drv_clks_off)
		return 0;

	for (i = 0; i < ARRAY_SIZE(qcom_drv_clk_names); i++) {
		const char *name = qcom_drv_clk_names[i];
		struct clk *clk = qcom_pcie_drv_clk(pcie, name);

		ret = clk_prepare_enable(clk);
		if (ret)
			ret = clk_prepare_enable(clk);
		if (ret) {
			dev_err(pcie->pci->dev, "Cannot restore %s clock (%d)\n", name, ret);
			err = ret;
		}
	}

	/* Both the PHY and PIPE depend on the host clocks being available. */
	if (err)
		goto out;

	if (pcie->drv_phy_retained) {
		ret = qcom_pcie_drv_phy_notify(pcie, PHY_PCIE_RETENTION_EXIT);
		if (ret)
			ret = qcom_pcie_drv_phy_notify(pcie, PHY_PCIE_RETENTION_EXIT);
		if (ret) {
			dev_err(pcie->pci->dev, "Cannot restore modem PHY clocks (%d)\n", ret);
			err = ret;
			goto out;
		}
		pcie->drv_phy_retained = false;
	}

	/* The PHY restores REFGEN and its AUX clock before enabling PIPE. */
	ret = clk_prepare_enable(qcom_pcie_drv_clk(pcie, "pipe"));
	if (ret)
		ret = clk_prepare_enable(qcom_pcie_drv_clk(pcie, "pipe"));
	if (ret) {
		dev_err(pcie->pci->dev, "Cannot restore PIPE clock (%d)\n", ret);
		err = ret;
	}
out:
	if (err) {
		pcie->drv_failed = true;
		pcie->drv_reclaim_failed = true;
	}
	pcie->drv_clks_off = false;
	return err;
}

static struct platform_driver qcom_pcie_driver;

static struct qcom_pcie *qcom_pcie_drv_host(struct pci_dev *pdev)
{
	struct device *dev = pci_find_host_bridge(pdev->bus)->dev.parent;

	if (!dev || dev->driver != &qcom_pcie_driver.driver ||
	    !of_device_is_compatible(dev->of_node, "qcom,pcie-sm8250"))
		return NULL;

	return dev_get_drvdata(dev);
}

/*
 * The endpoint arms its parent during system suspend. Device PM ordering
 * keeps it bound through the host's late suspend and early resume phases.
 */
bool qcom_pcie_drv_arm(struct pci_dev *pdev)
{
	struct pci_dev *port = pci_upstream_bridge(pdev);
	struct qcom_pcie *pcie = qcom_pcie_drv_host(pdev);

	if (!pcie || pcie->cfg != &cfg_1_9_0 || pcie->drv_failed ||
	    !pcie->global_irq || !port || !pm_suspend_no_platform() ||
	    !port->wake || !device_may_wakeup(&port->dev) ||
	    pci_domain_nr(pdev->bus) != 2 || pdev->vendor != PCI_VENDOR_ID_QCOM ||
	    pdev->device != 0x0306 || !of_machine_is_compatible("samsung,r8q") ||
	    pm_suspend_target_state != PM_SUSPEND_TO_IDLE || !qcom_drv_connected())
		return false;

	pcie->drv_ep = pdev;
	return true;
}
EXPORT_SYMBOL_GPL(qcom_pcie_drv_arm);

/*
 * The modem can crash while its link is off and recovers after a restart.
 * Holding the link up from then on would keep the whole SoC out of deep sleep,
 * so only give up when this keeps failing.
 */
#define QCOM_PCIE_M3_MAX_FAILURES	3

static bool r8q_m3_poweroff = true;
module_param(r8q_m3_poweroff, bool, 0600);
MODULE_PARM_DESC(r8q_m3_poweroff, "Power down PCIe2 after SDX55 M3 on r8q");

/* Device PM keeps the endpoint bound until the host completes resume. */
void qcom_pcie_m3_arm(struct pci_dev *pdev)
{
	struct pci_dev *port = pci_upstream_bridge(pdev);
	struct qcom_pcie *pcie;

	if (!READ_ONCE(r8q_m3_poweroff) || !port || !port->wake ||
	    !device_may_wakeup(&port->dev) || !pm_suspend_no_platform() ||
	    pm_suspend_target_state != PM_SUSPEND_TO_IDLE ||
	    !of_machine_is_compatible("samsung,r8q") || pci_domain_nr(pdev->bus) != 2 ||
	    pdev->vendor != PCI_VENDOR_ID_QCOM || pdev->device != 0x0306)
		return;

	pcie = qcom_pcie_drv_host(pdev);
	if (pcie && pcie->cfg == &cfg_1_9_0 && pcie->global_irq &&
	    !pcie->drv_ep && !pcie->drv_failed && !pcie->cx_held &&
	    pcie->m3_failures < QCOM_PCIE_M3_MAX_FAILURES)
		pcie->m3_ep = pdev;
}
EXPORT_SYMBOL_GPL(qcom_pcie_m3_arm);

bool qcom_pcie_drv_disarm(struct pci_dev *pdev, bool failed)
{
	struct qcom_pcie *pcie = qcom_pcie_drv_host(pdev);

	if (pcie && pcie->drv_ep == pdev) {
		pcie->drv_ep = NULL;
		pcie->drv_failed |= failed;
		return !pcie->drv_reclaim_failed;
	}

	return false;
}
EXPORT_SYMBOL_GPL(qcom_pcie_drv_disarm);

/*
 * ASPM policy alone does not set PARF's independent L1 inhibit.
 * Keep the modem link in L0 while changing speed and throughout s2idle
 * when firmware has not taken ownership.
 */
static void qcom_pcie_release_l0(struct qcom_pcie *pcie)
{
	u32 val;

	if (pcie->restore_l1) {
		val = readl(pcie->parf + PARF_PM_CTRL);
		writel(val & ~REQ_NOT_ENTR_L1, pcie->parf + PARF_PM_CTRL);
		pcie->restore_l1 = false;
	}
	pcie->hold_l0 = false;
}

static int qcom_pcie_hold_l0(struct qcom_pcie *pcie)
{
	u32 val;
	int ret;

	if (pcie->hold_l0)
		return 0;

	val = readl(pcie->parf + PARF_PM_CTRL);
	pcie->restore_l1 = !(val & REQ_NOT_ENTR_L1);
	writel(val | REQ_NOT_ENTR_L1, pcie->parf + PARF_PM_CTRL);
	ret = readl_poll_timeout(pcie->parf + PARF_LTSSM, val,
				 FIELD_GET(PARF_LTSSM_STATE_MASK, val) == DW_PCIE_LTSSM_L0,
				 100, 100000);
	if (ret) {
		qcom_pcie_release_l0(pcie);
		dev_err_ratelimited(pcie->pci->dev, "PCIe2 failed to enter L0, LTSSM %#x\n", val);
		return ret;
	}

	pcie->hold_l0 = true;
	return 0;
}

/* Only read local registers until the link has left low power. */
static int qcom_pcie_drv_wait_link(struct qcom_pcie *pcie)
{
	bool up;
	int ret;

	if (readl(pcie->parf + PARF_INT_ALL_STATUS) & PARF_INT_ALL_LINK_DOWN)
		return -ENOLINK;

	ret = qcom_pcie_hold_l0(pcie);
	if (ret)
		return ret;

	ret = read_poll_timeout(qcom_pcie_link_up, up, up, 100, 100000, false, pcie->pci);
	if (readl(pcie->parf + PARF_INT_ALL_STATUS) & PARF_INT_ALL_LINK_DOWN)
		return -ENOLINK;

	return ret;
}

static int qcom_pcie_drv_restore(struct qcom_pcie *pcie)
{
	struct pci_dev *ep = pcie->drv_ep;
	struct pci_dev *port = pci_upstream_bridge(ep);
	int speed_ret, ret = 0;
	u32 val;

	if (pcie->drv_owned) {
		ret = qcom_drv_command(false);
		if (ret)
			ret = qcom_drv_command(false);
		pcie->drv_reclaim_failed |= !!ret;
		pcie->drv_owned = false;
		if (pcie->drv_reclaim_failed) {
			if (!ret)
				ret = -EIO;
			goto out;
		}

		/* Release the remote CLKREQ# override before accessing PCI. */
		val = readl(pcie->parf + PARF_CLKREQ_OVERRIDE);
		writel(val & ~(BIT(1) | BIT(3)), pcie->parf + PARF_CLKREQ_OVERRIDE);
	}

	/* The DRV reply can precede exit from L1. Wait before retraining. */
	ret = qcom_pcie_drv_wait_link(pcie);
	if (ret)
		goto failed_link;

	speed_ret = pcie_set_target_speed(port, pcie->drv_speed, true);
	if (pcie_capability_clear_and_set_word(port, PCI_EXP_LNKCTL2,
					       PCI_EXP_LNKCTL2_TLS, pcie->drv_tls))
		speed_ret = -EIO;

	ret = qcom_pcie_drv_wait_link(pcie);
	if (!ret && !pci_device_is_present(ep))
		ret = -ENODEV;
	if (!ret) {
		ret = speed_ret;
		goto out;
	}

failed_link:
	pcie->drv_reclaim_failed = true;
	dev_err(&ep->dev, "DRV link unavailable: LTSSM %#x, status %#x, CLKREQ %#x\n",
		readl(pcie->parf + PARF_LTSSM), readl(pcie->parf + PARF_INT_ALL_STATUS),
		readl(pcie->parf + PARF_CLKREQ_OVERRIDE));
out:
	qcom_pcie_release_l0(pcie);
	enable_irq(pcie->global_irq);
	if (ret) {
		pcie->drv_failed = true;
		dev_err(&ep->dev, "DRV resume failed (%d), disabling handoff\n", ret);
	} else {
		qcom_pcie_icc_opp_update(pcie);
	}

	return ret;
}

static int qcom_pcie_set_cx_floor(struct qcom_pcie *pcie, bool hold)
{
	int ret;

	if (!IS_REACHABLE(CONFIG_QCOM_AOSS_QMP) || !pcie->qmp)
		return 0;

	/* A lost acknowledgment still requires a release in complete(). */
	ret = qmp_send(pcie->qmp, "{class: cx_mol, res: cx, val: %s}",
		       hold ? "mol" : "off");
	if (hold || !ret)
		pcie->cx_held = hold;

	return ret;
}

static int qcom_pcie_suspend_late(struct device *dev)
{
	const struct qcom_pcie_cfg *cfg = of_device_get_match_data(dev);
	struct qcom_pcie *pcie = dev_get_drvdata(dev);
	struct pci_dev *ep, *port;
	u16 ctl, status, width;
	int ret;

	if (cfg != &cfg_1_9_0 || !pcie ||
	    pm_suspend_target_state != PM_SUSPEND_TO_IDLE ||
	    !of_machine_is_compatible("samsung,r8q") ||
	    pci_domain_nr(pcie->pci->pp.bridge->bus) != 2)
		return 0;

	if (pcie->m3_ep) {
		ep = pcie->m3_ep;
		port = pci_upstream_bridge(ep);
		if (pm_wakeup_pending())
			return -EBUSY;

		if (!ep->pm_cap || !ep->is_busmaster || pci_channel_offline(ep) ||
		    !pci_device_is_present(ep) || ep->current_state != PCI_D0 ||
		    port->current_state != PCI_D0 ||
		    !pci_wait_for_pending_transaction(ep)) {
			pcie->m3_failures++;
			return -EBUSY;
		}

		/* Save both functions before PERST# while config space is live. */
		ret = pci_save_state(ep);
		if (!ret)
			ret = pci_save_state(port);
		if (ret)
			pcie->m3_failures++;
		return ret;
	}

	if (!pcie->drv_ep) {
		if (!qcom_pcie_link_up(pcie->pci))
			return 0;

		ret = qcom_pcie_hold_l0(pcie);
		if (ret)
			return ret;

		/*
		 * Without a firmware handoff the modem link stays in L0.
		 * CX collapse loses the link even with L1 inhibited. Keep
		 * CX at its minimum operating level but let DDR sleep.
		 */
		ret = qcom_pcie_set_cx_floor(pcie, true);
		if (ret) {
			qcom_pcie_release_l0(pcie);
			dev_err_ratelimited(dev, "Cannot retain CX for PCIe2: %d\n", ret);
		}
		return ret;
	}

	ep = pcie->drv_ep;
	port = pci_upstream_bridge(ep);
	if (pm_wakeup_pending())
		return -EBUSY;

	if (!qcom_drv_connected() || pci_channel_offline(ep) ||
	    !pci_device_is_present(ep) || ep->current_state != PCI_D0 ||
	    port->current_state != PCI_D0) {
		pcie->drv_failed = true;
		return -EBUSY;
	}

	/* Save before handoff so PCI PM need not read the endpoint in noirq. */
	ret = pci_save_state(ep);
	if (!ret)
		ret = pci_save_state(port);
	if (ret) {
		pcie->drv_failed = true;
		return ret;
	}

	pcie->drv_speed = ep->bus->cur_bus_speed;
	if ((pcie->drv_speed != PCIE_SPEED_8_0GT && pcie->drv_speed != PCIE_SPEED_5_0GT &&
	     pcie->drv_speed != PCIE_SPEED_2_5GT) ||
	    pcie_capability_read_word(port, PCI_EXP_LNKSTA, &status) ||
	    pcie_capability_read_word(port, PCI_EXP_LNKCTL2, &ctl)) {
		pcie->drv_failed = true;
		return -EIO;
	}
	width = status & PCI_EXP_LNKSTA_NLW;
	pcie->drv_tls = ctl & PCI_EXP_LNKCTL2_TLS;

	ret = qcom_pcie_hold_l0(pcie);
	if (ret) {
		pcie->drv_failed = true;
		return ret;
	}
	disable_irq(pcie->global_irq);

	ret = pcie_set_target_speed(port, PCIE_SPEED_2_5GT, true);
	if (ret)
		goto rollback;

	if (pcie_capability_read_word(port, PCI_EXP_LNKSTA, &status) ||
	    (status & PCI_EXP_LNKSTA_CLS) != PCI_EXP_LNKSTA_CLS_2_5GB ||
	    (status & PCI_EXP_LNKSTA_NLW) != width ||
	    !(status & PCI_EXP_LNKSTA_DLLLA) || !pci_device_is_present(ep) ||
	    (readl(pcie->parf + PARF_INT_ALL_STATUS) & PARF_INT_ALL_LINK_DOWN)) {
		ret = -ENOLINK;
		goto rollback;
	}

	qcom_pcie_release_l0(pcie);
	ret = qcom_drv_command(true);
	/* A lost ACK does not imply that firmware ignored the command. */
	pcie->drv_owned = !ret || ret == -ETIMEDOUT;
	if (ret)
		goto rollback;

	dev_info_ratelimited(dev, "SDX55 DRV handoff acknowledged at Gen1, LTSSM %#x, CLKREQ %#x\n",
			     readl(pcie->parf + PARF_LTSSM),
			     readl(pcie->parf + PARF_CLKREQ_OVERRIDE));
	return 0;

rollback:
	pcie->drv_failed = true;
	dev_err(dev, "SDX55 DRV suspend failed (%d), disabling handoff\n", ret);
	qcom_pcie_drv_restore(pcie);
	return ret;
}

static int qcom_pcie_resume_early(struct device *dev)
{
	const struct qcom_pcie_cfg *cfg = of_device_get_match_data(dev);
	struct qcom_pcie *pcie = dev_get_drvdata(dev);
	u32 ltssm = 0, clkreq = 0;
	int ret;

	if (cfg != &cfg_1_9_0 || !pcie || !pcie->drv_owned)
		return 0;

	if (!pcie->drv_reclaim_failed) {
		ltssm = readl(pcie->parf + PARF_LTSSM);
		clkreq = readl(pcie->parf + PARF_CLKREQ_OVERRIDE);
	}

	ret = qcom_pcie_drv_restore(pcie);
	if (!ret)
		dev_info_ratelimited(dev, "SDX55 DRV link reclaimed, prior LTSSM %#x, CLKREQ %#x\n",
				     ltssm, clkreq);

	return ret;
}

static void qcom_pcie_complete(struct device *dev)
{
	struct qcom_pcie *pcie = dev_get_drvdata(dev);

	/*
	 * Without DRV the r8q modem stays in D0. Keep the PARF L1
	 * inhibit until the endpoint and its MHI clients have resumed,
	 * including when a suspend attempt is aborted.
	 */
	if (of_device_get_match_data(dev) != &cfg_1_9_0 || !pcie)
		return;

	pcie->m3_ep = NULL;
	if (pcie->hold_l0)
		qcom_pcie_release_l0(pcie);
	if (pcie->cx_held && qcom_pcie_set_cx_floor(pcie, false))
		dev_err_ratelimited(dev, "Cannot release PCIe2 CX floor\n");
}

static int qcom_pcie_m3_restore_ep(struct pci_dev *ep)
{
	int ret;

	if (!pci_device_is_present(ep))
		return -ENODEV;

	ret = pci_set_power_state(ep, PCI_D0);
	if (ret || ep->current_state != PCI_D0)
		return ret ?: -EIO;

	pci_restore_state(ep);
	pci_set_master(ep);
	return 0;
}

static int qcom_pcie_m3_poweroff(struct qcom_pcie *pcie)
{
	struct dw_pcie *pci = pcie->pci;
	struct pci_dev *ep = pcie->m3_ep;
	u16 command, pmcsr, status;
	int ret, restore;
	u32 val;

	if (pm_wakeup_pending())
		return -EBUSY;

	if (!qcom_pcie_link_up(pci) ||
	    (readl(pcie->parf + PARF_INT_ALL_STATUS) & PARF_INT_ALL_LINK_DOWN) ||
	    !ep->state_saved || ep->current_state != PCI_D0) {
		pcie->m3_failures++;
		return -EBUSY;
	}

	/* A stale L23 indication cannot acknowledge a new request. */
	if (readl(pcie->parf + PARF_PM_STTS) & PARF_PM_STTS_L23_READY) {
		pcie->m3_failures++;
		return -EIO;
	}

	/* PCI saved the original command register before we stopped DMA. */
	pci_clear_master(ep);
	if (pci_read_config_word(ep, PCI_COMMAND, &command) ||
	    (command & PCI_COMMAND_MASTER) ||
	    pcie_capability_read_word(ep, PCI_EXP_DEVSTA, &status) ||
	    (status & PCI_EXP_DEVSTA_TRPND)) {
		ret = -EBUSY;
		goto rollback;
	}

	/*
	 * MHI only arms this path if it installed the D3 restriction.
	 * The endpoint has completed noirq suspend. Keep D3cold disabled
	 * and allow D3hot only for this explicit transition.
	 */
	ep->dev_flags &= ~PCI_DEV_FLAGS_NO_D3;
	ret = pci_set_power_state(ep, PCI_D3hot);
	ep->dev_flags |= PCI_DEV_FLAGS_NO_D3;
	if (ret)
		goto rollback;

	if (ep->current_state != PCI_D3hot ||
	    pci_read_config_word(ep, ep->pm_cap + PCI_PM_CTRL, &pmcsr) ||
	    PCI_POSSIBLE_ERROR(pmcsr) || (pmcsr & PCI_PM_CTRL_STATE_MASK) != PCI_D3hot) {
		ret = -EIO;
		goto rollback;
	}
	if (pm_wakeup_pending()) {
		ret = -EBUSY;
		goto rollback;
	}

	/* Suppress only the expected link-down event. WAKE# stays armed. */
	pcie->m3_irq_mask = readl(pcie->parf + PARF_INT_ALL_MASK);
	writel(pcie->m3_irq_mask & ~PARF_INT_ALL_LINK_DOWN,
	       pcie->parf + PARF_INT_ALL_MASK);

	qcom_pcie_host_pme_turn_off(&pci->pp);
	ret = readl_poll_timeout(pcie->parf + PARF_PM_STTS, val,
				 !PCI_POSSIBLE_ERROR(val) && (val & PARF_PM_STTS_L23_READY),
				 1000, 100000);
	if (ret) {
		writel(pcie->m3_irq_mask, pcie->parf + PARF_INT_ALL_MASK);
		dev_err(pci->dev, "SDX55 L23 timeout: PM_STTS %#x LTSSM %#x\n",
			val, qcom_pcie_get_ltssm(pci));
		goto rollback;
	}

	dev_info_ratelimited(pci->dev, "SDX55 D3hot, L23 ready: PM_STTS %#x LTSSM %#x\n",
			     val, qcom_pcie_get_ltssm(pci));

	/* Leave the modem supply on and remove only the host and PHY votes. */
	udelay(1);
	pci->pp.skip_pwrctrl_off = true;
	qcom_pcie_host_deinit(&pci->pp);
	pci->suspended = true;
	return 0;

rollback:
	/* No resume_noirq callback follows a failed suspend_noirq. */
	restore = qcom_pcie_m3_restore_ep(ep);
	if (restore || ret != -EBUSY)
		pcie->m3_failures++;
	if (restore)
		dev_err(pci->dev, "SDX55 D0 rollback failed: %d\n", restore);
	return restore ?: ret;
}

/*
 * The link comes up at 2.5 GT/s and then changes its speed. The votes for the
 * power domain and the interconnects follow the speed, so let it settle.
 */
static void qcom_pcie_wait_for_speed(struct qcom_pcie *pcie)
{
	u16 mask = PCI_EXP_LNKSTA_CLS | PCI_EXP_LNKSTA_NLW;
	struct dw_pcie *pci = pcie->pci;
	u16 offset = dw_pcie_find_capability(pci, PCI_CAP_ID_EXP);
	u16 val;

	if (read_poll_timeout(readw, val,
			      (val & mask) == (pcie->suspend_lnksta & mask),
			      1000, PCIE_RESET_CONFIG_WAIT_MS * USEC_PER_MSEC, false,
			      pci->dbi_base + offset + PCI_EXP_LNKSTA))
		dev_warn(pci->dev, "Link was %#x before suspend, now %#x\n",
			 pcie->suspend_lnksta & mask, val & mask);
}

static int qcom_pcie_suspend_noirq(struct device *dev)
{
	struct qcom_pcie *pcie;
	int ret = 0;
	const struct qcom_pcie_cfg *pcie_cfg = of_device_get_match_data(dev);

	if (pcie_cfg && pcie_cfg->firmware_managed)
		return 0;

	pcie = dev_get_drvdata(dev);
	if (!pcie || pcie->hold_l0)
		return 0;
	if (pcie->drv_owned) {
		if (!qcom_drv_connected() ||
		    (readl(pcie->parf + PARF_INT_ALL_STATUS) & PARF_INT_ALL_LINK_DOWN)) {
			pcie->drv_failed = true;
			return -ENOLINK;
		}
		return qcom_pcie_drv_gate(pcie);
	}

	pcie->suspend_lnksta = readw(pcie->pci->dbi_base + PCI_EXP_LNKSTA +
				     dw_pcie_find_capability(pcie->pci, PCI_CAP_ID_EXP));

	if (pcie->m3_ep)
		ret = qcom_pcie_m3_poweroff(pcie);
	else
		ret = dw_pcie_suspend_noirq(pcie->pci);
	if (ret)
		return ret;

	if (pcie->pci->suspended) {
		ret = icc_disable(pcie->icc_mem);
		if (ret)
			dev_err(dev, "Failed to disable PCIe-MEM interconnect path: %d\n", ret);

		ret = icc_disable(pcie->icc_cpu);
		if (ret)
			dev_err(dev, "Failed to disable CPU-PCIe interconnect path: %d\n", ret);

		if (pcie->use_pm_opp)
			dev_pm_opp_set_opp(pcie->pci->dev, NULL);
	} else {
		/*
		 * Set minimum bandwidth required to keep data path
		 * functional during suspend.
		 */
		if (pcie->icc_mem) {
			ret = icc_set_bw(pcie->icc_mem, 0, kBps_to_icc(1));
			if (ret) {
				dev_err(dev,
					"Failed to set bandwidth for PCIe-MEM interconnect path: %d\n",
					ret);
				return ret;
			}
		}

		/*
		 * Only disable CPU-PCIe interconnect path if the suspend
		 * is non-S2RAM.  On some platforms, DBI access can happen
		 * very late during S2RAM and a non-active CPU-PCIe
		 * interconnect path may lead to NoC error.
		 */
		if (pm_suspend_target_state != PM_SUSPEND_MEM) {
			ret = icc_disable(pcie->icc_cpu);
			if (ret)
				dev_err(dev, "Failed to disable CPU-PCIe interconnect path: %d\n",
					ret);

			if (pcie->use_pm_opp)
				dev_pm_opp_set_opp(pcie->pci->dev, NULL);
		}
	}
	return ret;
}

static int qcom_pcie_m3_restore(struct qcom_pcie *pcie)
{
	struct pci_dev *ep = pcie->m3_ep;
	struct pci_dev *port = pci_upstream_bridge(ep);
	struct dw_pcie *pci = pcie->pci;
	int ret;

	/*
	 * Leave the host powered if link training fails. The PCI core still
	 * needs to access the root port when it resumes the hierarchy.
	 */
	ret = qcom_pcie_host_init(&pci->pp);
	if (ret)
		return ret;

	pci->suspended = false;
	ret = dw_pcie_setup_rc(&pci->pp);
	if (ret)
		return ret;

	ret = qcom_pcie_start_link(pci);
	if (ret)
		return ret;

	ret = dw_pcie_wait_for_link(pci);
	if (ret) {
		qcom_pcie_perst_assert(pcie);
		qcom_pcie_perst_deassert(pcie);
		ret = dw_pcie_wait_for_link(pci);
	}

	/* PARF loses its mask when the controller is reset. */
	writel(PARF_INT_ALL_LINK_DOWN, pcie->parf + PARF_INT_ALL_CLEAR);
	writel(pcie->m3_irq_mask, pcie->parf + PARF_INT_ALL_MASK);
	if (ret)
		return ret;

	/* Restore the bridge windows before accessing the endpoint. */
	pci_restore_state(port);
	ret = qcom_pcie_m3_restore_ep(ep);
	if (ret)
		return ret;
	qcom_pcie_host_post_init(&pci->pp);
	return 0;
}

static int qcom_pcie_resume_noirq(struct device *dev)
{
	struct qcom_pcie *pcie;
	bool quick;
	int ret;
	const struct qcom_pcie_cfg *pcie_cfg = of_device_get_match_data(dev);

	if (pcie_cfg && pcie_cfg->firmware_managed)
		return 0;

	pcie = dev_get_drvdata(dev);
	if (!pcie || pcie->hold_l0)
		return 0;
	if (pcie->drv_owned)
		return qcom_pcie_drv_ungate(pcie);

	if (pcie->pci->suspended) {
		if (pcie->use_pm_opp) {
			ret = qcom_pcie_set_max_opp(dev);
			if (ret) {
				dev_err(dev, "Failed to set max OPP: %d\n", ret);
				return ret;
			}
		}

		ret = icc_enable(pcie->icc_cpu);
		if (ret) {
			dev_err(dev, "Failed to enable CPU-PCIe interconnect path: %d\n", ret);
			return ret;
		}

		ret = icc_enable(pcie->icc_mem);
		if (ret) {
			dev_err(dev, "Failed to enable PCIe-MEM interconnect path: %d\n", ret);
			goto disable_icc_cpu;
		}

		/* Samsung's kernel gives both endpoints this long as well. */
		quick = qcom_pcie_quick_resume(pcie) &&
			(pcie->suspend_lnksta & PCI_EXP_LNKSTA_DLLLA);
		if (quick)
			pcie->pci->config_wait_ms = 10;

		if (pcie->m3_ep) {
			ret = qcom_pcie_m3_restore(pcie);
			pcie->pci->config_wait_ms = 0;
			if (ret) {
				pcie->m3_failures++;
				dev_err(dev, "SDX55 link restore failed: %d\n", ret);
				return ret;
			}
			pcie->m3_failures = 0;
		} else {
			/* Empty slots may report -ENODEV or -EIO. */
			ret = dw_pcie_resume_noirq(pcie->pci);
			pcie->pci->config_wait_ms = 0;
			if (ret && ret != -ENODEV && ret != -EIO)
				goto disable_icc_mem;
		}
		if (quick && !ret)
			qcom_pcie_wait_for_speed(pcie);
	} else {
		if (pm_suspend_target_state != PM_SUSPEND_MEM) {
			if (pcie->use_pm_opp) {
				ret = qcom_pcie_set_max_opp(dev);
				if (ret) {
					dev_err(dev, "Failed to set max OPP: %d\n", ret);
					return ret;
				}
			}

			ret = icc_enable(pcie->icc_cpu);
			if (ret) {
				dev_err(dev, "Failed to enable CPU-PCIe interconnect path: %d\n",
					ret);
				return ret;
			}
		}
	}

	qcom_pcie_icc_opp_update(pcie);

	return 0;
disable_icc_mem:
	icc_disable(pcie->icc_mem);
disable_icc_cpu:
	icc_disable(pcie->icc_cpu);

	return ret;
}

static const struct of_device_id qcom_pcie_match[] = {
	{ .compatible = "qcom,hawi-pcie", .data = &cfg_1_9_0 },
	{ .compatible = "qcom,pcie-apq8064", .data = &cfg_2_1_0 },
	{ .compatible = "qcom,pcie-apq8084", .data = &cfg_1_0_0 },
	{ .compatible = "qcom,pcie-ipq4019", .data = &cfg_2_4_0 },
	{ .compatible = "qcom,pcie-ipq5018", .data = &cfg_2_9_0 },
	{ .compatible = "qcom,pcie-ipq6018", .data = &cfg_2_9_0 },
	{ .compatible = "qcom,pcie-ipq8064", .data = &cfg_2_1_0 },
	{ .compatible = "qcom,pcie-ipq8064-v2", .data = &cfg_2_1_0 },
	{ .compatible = "qcom,pcie-ipq8074", .data = &cfg_2_3_3 },
	{ .compatible = "qcom,pcie-ipq8074-gen3", .data = &cfg_2_9_0 },
	{ .compatible = "qcom,pcie-ipq9574", .data = &cfg_2_9_0 },
	{ .compatible = "qcom,pcie-msm8996", .data = &cfg_2_3_2 },
	{ .compatible = "qcom,pcie-qcs404", .data = &cfg_2_4_0 },
	{ .compatible = "qcom,pcie-sa8255p", .data = &cfg_fw_managed },
	{ .compatible = "qcom,pcie-sa8540p", .data = &cfg_sc8280xp },
	{ .compatible = "qcom,pcie-sa8775p", .data = &cfg_1_34_0},
	{ .compatible = "qcom,pcie-sc7280", .data = &cfg_1_9_0 },
	{ .compatible = "qcom,pcie-sc8180x", .data = &cfg_1_9_0 },
	{ .compatible = "qcom,pcie-sc8280xp", .data = &cfg_sc8280xp },
	{ .compatible = "qcom,pcie-sdm845", .data = &cfg_2_7_0 },
	{ .compatible = "qcom,pcie-sdx55", .data = &cfg_1_9_0 },
	{ .compatible = "qcom,pcie-sm8150", .data = &cfg_1_9_0 },
	{ .compatible = "qcom,pcie-sm8250", .data = &cfg_1_9_0 },
	{ .compatible = "qcom,pcie-sm8350", .data = &cfg_1_9_0 },
	{ .compatible = "qcom,pcie-sm8450-pcie0", .data = &cfg_1_9_0 },
	{ .compatible = "qcom,pcie-sm8450-pcie1", .data = &cfg_1_9_0 },
	{ .compatible = "qcom,pcie-sm8550", .data = &cfg_1_9_0 },
	{ .compatible = "qcom,pcie-x1e80100", .data = &cfg_sc8280xp },
	{ }
};

static void qcom_fixup_class(struct pci_dev *dev)
{
	dev->class = PCI_CLASS_BRIDGE_PCI_NORMAL;
}
DECLARE_PCI_FIXUP_EARLY(PCI_VENDOR_ID_QCOM, 0x0101, qcom_fixup_class);
DECLARE_PCI_FIXUP_EARLY(PCI_VENDOR_ID_QCOM, 0x0104, qcom_fixup_class);
DECLARE_PCI_FIXUP_EARLY(PCI_VENDOR_ID_QCOM, 0x0106, qcom_fixup_class);
DECLARE_PCI_FIXUP_EARLY(PCI_VENDOR_ID_QCOM, 0x0107, qcom_fixup_class);
DECLARE_PCI_FIXUP_EARLY(PCI_VENDOR_ID_QCOM, 0x0302, qcom_fixup_class);
DECLARE_PCI_FIXUP_EARLY(PCI_VENDOR_ID_QCOM, 0x1000, qcom_fixup_class);
DECLARE_PCI_FIXUP_EARLY(PCI_VENDOR_ID_QCOM, 0x1001, qcom_fixup_class);

static const struct dev_pm_ops qcom_pcie_pm_ops = {
	.complete = pm_sleep_ptr(qcom_pcie_complete),
	.suspend_late = pm_sleep_ptr(qcom_pcie_suspend_late),
	.resume_early = pm_sleep_ptr(qcom_pcie_resume_early),
	NOIRQ_SYSTEM_SLEEP_PM_OPS(qcom_pcie_suspend_noirq, qcom_pcie_resume_noirq)
};

static struct platform_driver qcom_pcie_driver = {
	.probe = qcom_pcie_probe,
	.driver = {
		.name = "qcom-pcie",
		.suppress_bind_attrs = true,
		.of_match_table = qcom_pcie_match,
		.pm = &qcom_pcie_pm_ops,
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
};
builtin_platform_driver(qcom_pcie_driver);
