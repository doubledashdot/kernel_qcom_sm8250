// SPDX-License-Identifier: GPL-2.0
/*
 * RT8547 flash LED driver
 */

#include <linux/delay.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/led-class-flash.h>
#include <linux/kernel.h>
#include <linux/leds.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/property.h>

#define RT8547_REG_LVP                    0x1
#define RT8547_REG_FLASH_CURRENT_TIMEOUT  0x2
#define RT8547_REG_CURRENT                0x3
#define RT8547_REG_FLASH_TIMEOUT          0x4

#define RT8547_SLAVE_ADDR                 0x99
#define RT8547_TORCH_SELECT               0x10
#define RT8547_STROBE_SELECT              0x0f

#define RT8547_LVP_3V                     0x00
#define RT8547_TIMEOUT_CURRENT_400MA      0x07
#define RT8547_FLASH_TIMEOUT_1216MS       0x24

#define RT8547_T_SHORT_US                 4
#define RT8547_T_LONG_US                  60
#define RT8547_T_SOD_US                   10
#define RT8547_T_EOD_US                   10

#define RT8547_TORCH_MIN_UA               25000
#define RT8547_TORCH_MAX_UA               400000
#define RT8547_FLASH_MIN_UA               100000
#define RT8547_FLASH_MAX_UA               1600000

struct rt8547 {
	struct device *dev;
	struct gpio_desc *control_gpio;
	struct gpio_desc *enable_gpio;
	struct mutex lock;
	struct led_classdev_flash fled;
	u8 torch_current;
	u8 flash_current;
	bool strobing;
};

/*
 * Flash-current register values are not linear over the whole range.
 * Keep the values supported by the original RT8547 programming table.
 */
struct rt8547_flash_level {
	u32 ua;
	u8 value;
};

static const struct rt8547_flash_level rt8547_flash_levels[] = {
	{ 100000, 0x00 },
	{ 150000, 0x01 },
	{ 200000, 0x02 },
	{ 250000, 0x03 },
	{ 900000, 0x10 },
	{ 950000, 0x11 },
	{ 1000000, 0x12 },
	{ 1200000, 0x16 },
	{ 1250000, 0x17 },
	{ 1300000, 0x18 },
	{ 1350000, 0x19 },
	{ 1400000, 0x1a },
	{ 1450000, 0x1b },
	{ 1500000, 0x1c },
	{ 1550000, 0x1d },
	{ 1600000, 0x1e },
};

static void rt8547_set_control(struct rt8547 *rt, int value)
{
	/* Raw levels are required by the one-wire signalling protocol. */
	gpiod_set_raw_value(rt->control_gpio, value);
}

static void rt8547_set_enable(struct rt8547 *rt, int value)
{
	gpiod_set_raw_value(rt->enable_gpio, value);
}

static void rt8547_set_low_bit(struct rt8547 *rt)
{
	rt8547_set_control(rt, 0);
	udelay(RT8547_T_LONG_US);
	rt8547_set_control(rt, 1);
	udelay(RT8547_T_SHORT_US);
}

static void rt8547_set_high_bit(struct rt8547 *rt)
{
	rt8547_set_control(rt, 0);
	udelay(RT8547_T_SHORT_US);
	rt8547_set_control(rt, 1);
	udelay(RT8547_T_LONG_US);
}

static void rt8547_write_bits(struct rt8547 *rt, u32 data, unsigned int len)
{
	int bit;

	for (bit = len - 1; bit >= 0; bit--) {
		if (data & BIT(bit))
			rt8547_set_high_bit(rt);
		else
			rt8547_set_low_bit(rt);
	}
}

static void rt8547_write_reg(struct rt8547 *rt, u8 reg, u8 value)
{
	rt8547_set_control(rt, 1);
	udelay(RT8547_T_SOD_US);

	rt8547_write_bits(rt, RT8547_SLAVE_ADDR, 8);
	rt8547_write_bits(rt, reg, 3);
	rt8547_write_bits(rt, value, 8);

	rt8547_set_control(rt, 0);
	udelay(RT8547_T_SHORT_US);
	rt8547_set_control(rt, 1);
	udelay(RT8547_T_EOD_US);
}

static void rt8547_disable(struct rt8547 *rt)
{
	rt8547_set_control(rt, 0);
	rt8547_set_enable(rt, 0);
	rt->strobing = false;
}

static int rt8547_torch_set(struct led_classdev *led_cdev,
			    enum led_brightness brightness)
{
	struct rt8547 *rt = container_of(led_cdev, struct rt8547,
					 fled.led_cdev);
	u32 ua;
	u8 level;

	mutex_lock(&rt->lock);

	if (!brightness) {
		rt8547_disable(rt);
		goto out;
	}

	/* LED torch brightness is exposed as a 0..15 intensity level. */
	level = min_t(u32, brightness, 0x0f);
	ua = RT8547_TORCH_MIN_UA + level * 25000;
	level = min_t(u8, DIV_ROUND_CLOSEST(ua - RT8547_TORCH_MIN_UA,
						 25000), 0x0f);
	rt->torch_current = level;

	rt8547_write_reg(rt, RT8547_REG_LVP, RT8547_LVP_3V);
	rt8547_write_reg(rt, RT8547_REG_CURRENT,
			 rt->torch_current | RT8547_TORCH_SELECT);
	rt8547_write_reg(rt, RT8547_REG_FLASH_CURRENT_TIMEOUT,
			 (RT8547_TIMEOUT_CURRENT_400MA << 5) | 0x01);
	rt8547_write_reg(rt, RT8547_REG_FLASH_TIMEOUT,
			 RT8547_FLASH_TIMEOUT_1216MS);
	rt8547_set_enable(rt, 1);
	rt->strobing = false;

out:
	mutex_unlock(&rt->lock);
	return 0;
}

static int rt8547_flash_brightness_set(struct led_classdev_flash *fled,
				       u32 brightness)
{
	struct rt8547 *rt = container_of(fled, struct rt8547, fled);
	unsigned int i, best = 0;
	u32 best_delta = U32_MAX;

	brightness = clamp_val(brightness, RT8547_FLASH_MIN_UA,
			       RT8547_FLASH_MAX_UA);

	for (i = 0; i < ARRAY_SIZE(rt8547_flash_levels); i++) {
		u32 delta = abs((s32)brightness -
				(s32)rt8547_flash_levels[i].ua);

		if (delta < best_delta) {
			best = i;
			best_delta = delta;
		}
	}

	mutex_lock(&rt->lock);
	rt->flash_current = rt8547_flash_levels[best].value;
	mutex_unlock(&rt->lock);

	return 0;
}

static int rt8547_strobe_set(struct led_classdev_flash *fled, bool state)
{
	struct rt8547 *rt = container_of(fled, struct rt8547, fled);

	mutex_lock(&rt->lock);

	if (!state) {
		rt8547_disable(rt);
		goto out;
	}

	/* Stop torch output before programming flash mode. */
	rt8547_set_enable(rt, 0);
	rt8547_write_reg(rt, RT8547_REG_LVP, RT8547_LVP_3V);
	rt8547_write_reg(rt, RT8547_REG_CURRENT, RT8547_STROBE_SELECT);
	rt8547_write_reg(rt, RT8547_REG_FLASH_CURRENT_TIMEOUT,
			 (RT8547_TIMEOUT_CURRENT_400MA << 5) |
			 rt->flash_current);
	rt8547_write_reg(rt, RT8547_REG_FLASH_TIMEOUT,
			 RT8547_FLASH_TIMEOUT_1216MS);
	rt8547_set_enable(rt, 1);
	rt->strobing = true;

out:
	mutex_unlock(&rt->lock);
	return 0;
}

static int rt8547_strobe_get(struct led_classdev_flash *fled, bool *state)
{
	struct rt8547 *rt = container_of(fled, struct rt8547, fled);

	mutex_lock(&rt->lock);
	*state = rt->strobing;
	mutex_unlock(&rt->lock);

	return 0;
}

static const struct led_flash_ops rt8547_flash_ops = {
	.flash_brightness_set = rt8547_flash_brightness_set,
	.strobe_set = rt8547_strobe_set,
	.strobe_get = rt8547_strobe_get,
};

static int rt8547_parse_properties(struct rt8547 *rt)
{
	u32 value;
	unsigned int i;

	rt->torch_current = 7; /* 200 mA */
	rt->flash_current = 1; /* 150 mA */

	if (!device_property_read_u32(rt->dev, "flash-max-microamp",
				      &value)) {
		u32 best_delta = U32_MAX;
		unsigned int best = 0;

		value = clamp_val(value, RT8547_FLASH_MIN_UA,
				  RT8547_FLASH_MAX_UA);
		for (i = 0; i < ARRAY_SIZE(rt8547_flash_levels); i++) {
			u32 delta = abs((s32)value -
					(s32)rt8547_flash_levels[i].ua);

			if (delta < best_delta) {
				best = i;
				best_delta = delta;
			}
		}
		rt->flash_current = rt8547_flash_levels[best].value;
	}

	if (!device_property_read_u32(rt->dev, "led-max-microamp",
				      &value)) {
		value = clamp_val(value, RT8547_TORCH_MIN_UA,
				  RT8547_TORCH_MAX_UA);
		rt->torch_current = min_t(u8,
			DIV_ROUND_CLOSEST(value - RT8547_TORCH_MIN_UA, 25000),
			0x0f);
	}

	return 0;
}

static int rt8547_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct rt8547 *rt;
	struct led_classdev *led_cdev;
	int ret;

	rt = devm_kzalloc(dev, sizeof(*rt), GFP_KERNEL);
	if (!rt)
		return -ENOMEM;

	rt->dev = dev;
	mutex_init(&rt->lock);

	/*
	 * GPIO descriptor names map to "control-gpios" and "enable-gpios"
	 * in firmware. Raw access below preserves the RT8547 wire levels.
	 */
	rt->control_gpio = devm_gpiod_get(dev, "control", GPIOD_ASIS);
	if (IS_ERR(rt->control_gpio))
		return dev_err_probe(dev, PTR_ERR(rt->control_gpio),
				     "failed to get control GPIO\n");

	rt->enable_gpio = devm_gpiod_get(dev, "enable", GPIOD_ASIS);
	if (IS_ERR(rt->enable_gpio))
		return dev_err_probe(dev, PTR_ERR(rt->enable_gpio),
				     "failed to get enable GPIO\n");

	/*
	 * The protocol uses udelay() and cannot operate through a GPIO
	 * controller whose access may sleep.
	 */
	if (gpiod_cansleep(rt->control_gpio) ||
	    gpiod_cansleep(rt->enable_gpio))
		return dev_err_probe(dev, -EINVAL,
				     "RT8547 GPIOs must not sleep\n");

	ret = gpiod_direction_output_raw(rt->control_gpio, 1);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to configure control GPIO\n");

	ret = gpiod_direction_output_raw(rt->enable_gpio, 0);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to configure enable GPIO\n");

	rt8547_parse_properties(rt);

	led_cdev = &rt->fled.led_cdev;
	led_cdev->name = "rt8547:torch";
	led_cdev->max_brightness = 0x0f;
	led_cdev->brightness = 0;
	led_cdev->brightness_set_blocking = rt8547_torch_set;
	led_cdev->flags = LED_DEV_CAP_FLASH;

	rt->fled.ops = &rt8547_flash_ops;
	rt->fled.brightness.min = RT8547_FLASH_MIN_UA;
	rt->fled.brightness.max = RT8547_FLASH_MAX_UA;
	rt->fled.brightness.step = 50000;
	rt->fled.brightness.val = 150000;
	rt->fled.timeout.min = 64000;
	rt->fled.timeout.max = 1216000;
	rt->fled.timeout.step = 32000;
	rt->fled.timeout.val = 1216000;

	ret = devm_led_classdev_flash_register(dev, &rt->fled);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to register flash LED\n");

	platform_set_drvdata(pdev, rt);
	dev_info(dev, "RT8547 flash LED registered\n");

	return 0;
}

static void rt8547_remove(struct platform_device *pdev)
{
	struct rt8547 *rt = platform_get_drvdata(pdev);

	mutex_lock(&rt->lock);
	rt8547_disable(rt);
	mutex_unlock(&rt->lock);
}

static void rt8547_shutdown(struct platform_device *pdev)
{
	rt8547_remove(pdev);
}

static const struct of_device_id rt8547_of_match[] = {
	{ .compatible = "richtek,rt8547" },
	{ }
};
MODULE_DEVICE_TABLE(of, rt8547_of_match);

static const struct platform_device_id rt8547_id[] = {
	{ "rt8547", 0 },
	{ }
};
MODULE_DEVICE_TABLE(platform, rt8547_id);

static struct platform_driver rt8547_driver = {
	.probe = rt8547_probe,
	.remove = rt8547_remove,
	.shutdown = rt8547_shutdown,
	.id_table = rt8547_id,
	.driver = {
		.name = "rt8547",
		.of_match_table = rt8547_of_match,
	},
};
module_platform_driver(rt8547_driver);

MODULE_DESCRIPTION("RT8547 flash LED driver");
MODULE_LICENSE("GPL");
