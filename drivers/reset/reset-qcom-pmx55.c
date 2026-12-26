// SPDX-License-Identifier: GPL-2.0-only
/* PMX55 modem-only warm reset via the AP's SPMI bus. */

#include <linux/delay.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/reset-controller.h>
#include <linux/spmi.h>

#define PON_SW_RST_S2_CTL	0x862
#define PON_SW_RST_S2_CTL2	0x863
#define PON_SW_RST_GO		0x864
#define PON_WARM_RESET		0x01
#define PON_RESET_EN		BIT(7)
#define PON_GO_KEY		0xa5

static int pmx55_reset(struct reset_controller_dev *rcdev, unsigned long id)
{
	struct spmi_device *sdev = to_spmi_device(rcdev->dev);
	u8 val = 0;
	int ret;

	ret = spmi_ext_register_writel(sdev, PON_SW_RST_S2_CTL2, &val, 1);
	if (ret)
		return ret;

	/* Allow at least ten sleep clock cycles after changing enable. */
	usleep_range(500, 600);
	val = PON_WARM_RESET;
	ret = spmi_ext_register_writel(sdev, PON_SW_RST_S2_CTL, &val, 1);
	if (ret)
		return ret;

	val = PON_RESET_EN;
	ret = spmi_ext_register_writel(sdev, PON_SW_RST_S2_CTL2, &val, 1);
	if (ret)
		return ret;

	usleep_range(500, 600);
	val = PON_GO_KEY;
	return spmi_ext_register_writel(sdev, PON_SW_RST_GO, &val, 1);
}

static const struct reset_control_ops pmx55_ops = {
	.reset = pmx55_reset,
};

static int pmx55_probe(struct spmi_device *sdev)
{
	struct device *dev = &sdev->dev;
	struct reset_controller_dev *rcdev;

	/* Never issue a software reset to an application processor PMIC. */
	if (sdev->usid != 8 || !of_machine_is_compatible("samsung,r8q"))
		return -ENODEV;

	rcdev = devm_kzalloc_obj(dev, *rcdev);
	if (!rcdev)
		return -ENOMEM;

	rcdev->owner = THIS_MODULE;
	rcdev->dev = dev;
	rcdev->ops = &pmx55_ops;
	rcdev->nr_resets = 1;

	return devm_reset_controller_register(dev, rcdev);
}

static const struct of_device_id pmx55_match[] = {
	{ .compatible = "qcom,pmx55-modem-reset" },
	{ }
};
MODULE_DEVICE_TABLE(of, pmx55_match);

static struct spmi_driver pmx55_driver = {
	.driver = {
		.name = "pmx55-modem-reset",
		.of_match_table = pmx55_match,
	},
	.probe = pmx55_probe,
};
module_spmi_driver(pmx55_driver);

MODULE_DESCRIPTION("Qualcomm PMX55 modem reset controller");
MODULE_LICENSE("GPL");
