// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * I2C Link Layer for Samsung S3FWRN5 NCI based Driver
 *
 * Copyright (C) 2015 Samsung Electronics
 * Robert Baldyga <r.baldyga@samsung.com>
 */

#include <linux/clk.h>
#include <linux/i2c.h>
#include <linux/ioctl.h>
#include <linux/gpio/consumer.h>
#include <linux/delay.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/poll.h>
#include <linux/skbuff.h>
#include <linux/uaccess.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include <net/nfc/nfc.h>

#include "phy_common.h"

#define S3FWRN5_I2C_DRIVER_NAME "s3fwrn5_i2c"
#define S3FWRN5_NCI_RAW_NAME "s3fwrn5-nci"
#define S3FWRN5_NCI_RAW_MAX_FRAME 512
#define S3FWRN5_NCI_RAW_MAX_QUEUE 64
#define S3FWRN5_NCI_RAW_IDLE_MS 1000
#define S3FWRN5_NCI_IOC_POWER_CYCLE _IO('N', 1)

struct s3fwrn5_i2c_phy {
	struct phy_common common;
	struct i2c_client *i2c_dev;
	struct clk *clk;

	struct miscdevice raw_miscdev;
	struct sk_buff_head rx_queue;
	wait_queue_head_t rx_wait;
	bool raw_open;
	bool raw_awake;
	struct delayed_work raw_idle_work;

	unsigned int irq_skip:1;
};

static void s3fwrn5_i2c_raw_wake(struct s3fwrn5_i2c_phy *phy)
{
	if (!phy->raw_awake) {
		gpiod_set_value_cansleep(phy->common.gpio_fw_wake, 1);
		msleep(S3FWRN5_EN_WAIT_TIME);
		phy->raw_awake = true;
	}

	mod_delayed_work(system_percpu_wq, &phy->raw_idle_work,
			 msecs_to_jiffies(S3FWRN5_NCI_RAW_IDLE_MS));
}

static void s3fwrn5_i2c_raw_sleep(struct s3fwrn5_i2c_phy *phy)
{
	mutex_lock(&phy->common.mutex);
	if (phy->raw_open && phy->raw_awake) {
		gpiod_set_value_cansleep(phy->common.gpio_fw_wake, 0);
		phy->raw_awake = false;
	}
	mutex_unlock(&phy->common.mutex);
}

static void s3fwrn5_i2c_raw_idle_work(struct work_struct *work)
{
	s3fwrn5_i2c_raw_sleep(container_of(to_delayed_work(work),
					   struct s3fwrn5_i2c_phy,
					   raw_idle_work));
}

static void s3fwrn5_i2c_raw_power_on(struct s3fwrn5_i2c_phy *phy)
{
	s3fwrn5_phy_power_ctrl(&phy->common, S3FWRN5_MODE_NCI);
	phy->raw_awake = false;
	s3fwrn5_i2c_raw_wake(phy);
	phy->irq_skip = false;
}

static void s3fwrn5_i2c_raw_power_off(struct s3fwrn5_i2c_phy *phy)
{
	phy->irq_skip = true;
	cancel_delayed_work(&phy->raw_idle_work);
	gpiod_set_value_cansleep(phy->common.gpio_fw_wake, 0);
	phy->raw_awake = false;
	s3fwrn5_phy_power_ctrl(&phy->common, S3FWRN5_MODE_COLD);
}

static void s3fwrn5_i2c_set_mode(void *phy_id, enum s3fwrn5_mode mode)
{
	struct s3fwrn5_i2c_phy *phy = phy_id;

	mutex_lock(&phy->common.mutex);

	if (phy->raw_open)
		goto out;

	if (s3fwrn5_phy_power_ctrl(&phy->common, mode) == false)
		goto out;

	phy->irq_skip = true;

out:
	mutex_unlock(&phy->common.mutex);
}

static int s3fwrn5_i2c_write(void *phy_id, struct sk_buff *skb)
{
	struct s3fwrn5_i2c_phy *phy = phy_id;
	int ret;

	mutex_lock(&phy->common.mutex);

	phy->irq_skip = false;

	ret = i2c_master_send(phy->i2c_dev, skb->data, skb->len);
	if (ret == -EREMOTEIO) {
		/* Retry, chip was in standby */
		usleep_range(110000, 120000);
		ret  = i2c_master_send(phy->i2c_dev, skb->data, skb->len);
	}

	mutex_unlock(&phy->common.mutex);

	if (ret < 0)
		return ret;

	if (ret != skb->len)
		return -EREMOTEIO;

	return 0;
}

static const struct s3fwrn5_phy_ops i2c_phy_ops = {
	.set_wake = s3fwrn5_phy_set_wake,
	.set_mode = s3fwrn5_i2c_set_mode,
	.get_mode = s3fwrn5_phy_get_mode,
	.write = s3fwrn5_i2c_write,
};

static int s3fwrn5_i2c_read(struct s3fwrn5_i2c_phy *phy)
{
	struct sk_buff *skb;
	size_t hdr_size;
	size_t data_len;
	char hdr[4];
	int ret;

	hdr_size = (phy->common.mode == S3FWRN5_MODE_NCI) ?
		NCI_CTRL_HDR_SIZE : S3FWRN5_FW_HDR_SIZE;
	ret = i2c_master_recv(phy->i2c_dev, hdr, hdr_size);
	if (ret < 0)
		return ret;

	if (ret < hdr_size)
		return -EBADMSG;

	data_len = (phy->common.mode == S3FWRN5_MODE_NCI) ?
		((struct nci_ctrl_hdr *)hdr)->plen :
		((struct s3fwrn5_fw_header *)hdr)->len;

	skb = alloc_skb(hdr_size + data_len, GFP_KERNEL);
	if (!skb)
		return -ENOMEM;

	skb_put_data(skb, hdr, hdr_size);

	if (data_len == 0)
		goto out;

	ret = i2c_master_recv(phy->i2c_dev, skb_put(skb, data_len), data_len);
	if (ret != data_len) {
		kfree_skb(skb);
		return -EBADMSG;
	}

out:
	if (phy->raw_open) {
		if (skb_queue_len(&phy->rx_queue) >= S3FWRN5_NCI_RAW_MAX_QUEUE)
			kfree_skb(skb_dequeue(&phy->rx_queue));
		skb_queue_tail(&phy->rx_queue, skb);
		wake_up_interruptible(&phy->rx_wait);
		return 0;
	}

	return s3fwrn5_recv_frame(phy->common.ndev, skb, phy->common.mode);
}

static int s3fwrn5_i2c_raw_open(struct inode *inode, struct file *filp)
{
	struct s3fwrn5_i2c_phy *phy = container_of(filp->private_data,
						   struct s3fwrn5_i2c_phy,
						   raw_miscdev);

	mutex_lock(&phy->common.mutex);
	if (phy->raw_open || phy->common.mode != S3FWRN5_MODE_COLD) {
		mutex_unlock(&phy->common.mutex);
		return -EBUSY;
	}

	skb_queue_purge(&phy->rx_queue);
	WRITE_ONCE(phy->raw_open, true);
	s3fwrn5_i2c_raw_power_on(phy);
	mutex_unlock(&phy->common.mutex);

	filp->private_data = phy;
	return 0;
}

static int s3fwrn5_i2c_raw_release(struct inode *inode, struct file *filp)
{
	struct s3fwrn5_i2c_phy *phy = filp->private_data;

	mutex_lock(&phy->common.mutex);
	WRITE_ONCE(phy->raw_open, false);
	s3fwrn5_i2c_raw_power_off(phy);
	mutex_unlock(&phy->common.mutex);

	skb_queue_purge(&phy->rx_queue);
	wake_up_interruptible_all(&phy->rx_wait);
	return 0;
}

static ssize_t s3fwrn5_i2c_raw_read(struct file *filp, char __user *buf,
				    size_t count, loff_t *ppos)
{
	struct s3fwrn5_i2c_phy *phy = filp->private_data;
	struct sk_buff *skb;
	size_t len;
	int ret;

	for (;;) {
		skb = skb_dequeue(&phy->rx_queue);
		if (skb)
			break;

		if (!READ_ONCE(phy->raw_open))
			return 0;

		if (filp->f_flags & O_NONBLOCK)
			return -EAGAIN;

		ret = wait_event_interruptible(phy->rx_wait,
					       !skb_queue_empty(&phy->rx_queue) ||
					       !READ_ONCE(phy->raw_open));
		if (ret)
			return ret;
	}

	len = skb->len;
	if (count < len) {
		skb_queue_head(&phy->rx_queue, skb);
		return -EMSGSIZE;
	}

	if (copy_to_user(buf, skb->data, len)) {
		kfree_skb(skb);
		return -EFAULT;
	}

	kfree_skb(skb);
	return len;
}

static ssize_t s3fwrn5_i2c_raw_write(struct file *filp, const char __user *buf,
				     size_t count, loff_t *ppos)
{
	struct s3fwrn5_i2c_phy *phy = filp->private_data;
	u8 kbuf[S3FWRN5_NCI_RAW_MAX_FRAME];
	int ret;

	if (count == 0 || count > sizeof(kbuf))
		return -EINVAL;

	if (copy_from_user(kbuf, buf, count))
		return -EFAULT;

	mutex_lock(&phy->common.mutex);
	if (!phy->raw_open || phy->common.mode != S3FWRN5_MODE_NCI) {
		mutex_unlock(&phy->common.mutex);
		return -ENODEV;
	}

	phy->irq_skip = false;
	s3fwrn5_i2c_raw_wake(phy);
	ret = i2c_master_send(phy->i2c_dev, kbuf, count);
	if (ret == -EREMOTEIO) {
		usleep_range(110000, 120000);
		ret = i2c_master_send(phy->i2c_dev, kbuf, count);
	}
	mutex_unlock(&phy->common.mutex);

	if (ret < 0)
		return ret;

	if ((size_t)ret != count)
		return -EREMOTEIO;

	return ret;
}

static __poll_t s3fwrn5_i2c_raw_poll(struct file *filp, poll_table *wait)
{
	struct s3fwrn5_i2c_phy *phy = filp->private_data;
	__poll_t mask = EPOLLOUT | EPOLLWRNORM;

	poll_wait(filp, &phy->rx_wait, wait);

	if (!skb_queue_empty(&phy->rx_queue))
		mask |= EPOLLIN | EPOLLRDNORM;

	if (!READ_ONCE(phy->raw_open))
		mask |= EPOLLHUP;

	return mask;
}

static long s3fwrn5_i2c_raw_ioctl(struct file *filp, unsigned int cmd,
				  unsigned long arg)
{
	struct s3fwrn5_i2c_phy *phy = filp->private_data;

	if (cmd != S3FWRN5_NCI_IOC_POWER_CYCLE)
		return -ENOTTY;

	mutex_lock(&phy->common.mutex);
	if (!phy->raw_open) {
		mutex_unlock(&phy->common.mutex);
		return -ENODEV;
	}

	s3fwrn5_i2c_raw_power_off(phy);
	skb_queue_purge(&phy->rx_queue);
	s3fwrn5_i2c_raw_power_on(phy);
	mutex_unlock(&phy->common.mutex);

	return 0;
}

static const struct file_operations s3fwrn5_i2c_raw_fops = {
	.owner = THIS_MODULE,
	.open = s3fwrn5_i2c_raw_open,
	.release = s3fwrn5_i2c_raw_release,
	.read = s3fwrn5_i2c_raw_read,
	.write = s3fwrn5_i2c_raw_write,
	.poll = s3fwrn5_i2c_raw_poll,
	.unlocked_ioctl = s3fwrn5_i2c_raw_ioctl,
};

static irqreturn_t s3fwrn5_i2c_irq_thread_fn(int irq, void *phy_id)
{
	struct s3fwrn5_i2c_phy *phy = phy_id;

	if (!phy || !phy->common.ndev) {
		WARN_ON_ONCE(1);
		return IRQ_NONE;
	}

	mutex_lock(&phy->common.mutex);

	if (phy->irq_skip)
		goto out;

	switch (phy->common.mode) {
	case S3FWRN5_MODE_NCI:
	case S3FWRN5_MODE_FW:
		s3fwrn5_i2c_read(phy);
		break;
	case S3FWRN5_MODE_COLD:
		break;
	}

out:
	mutex_unlock(&phy->common.mutex);

	return IRQ_HANDLED;
}

static int s3fwrn5_i2c_detect(struct s3fwrn5_i2c_phy *phy)
{
	struct i2c_client *client = phy->i2c_dev;
	int ret;

	phy->common.gpio_en = devm_gpiod_get(&client->dev, "en", GPIOD_OUT_HIGH);
	if (IS_ERR(phy->common.gpio_en)) {
		ret = PTR_ERR(phy->common.gpio_en);
		return (ret == -EBUSY || ret == -EPROBE_DEFER) ?
		       -EPROBE_DEFER : ret;
	}

	phy->common.gpio_fw_wake = devm_gpiod_get(&client->dev, "wake", GPIOD_OUT_LOW);
	if (IS_ERR(phy->common.gpio_fw_wake)) {
		ret = PTR_ERR(phy->common.gpio_fw_wake);
		return (ret == -EBUSY || ret == -EPROBE_DEFER) ?
		       -EPROBE_DEFER : ret;
	}

	/*
	 * S3FWRN5 depends on a clock input ("XI" pin) to function properly.
	 * Enable it before probing the controller over I2C.
	 */
	phy->clk = devm_clk_get_optional_enabled(&client->dev, NULL);
	if (IS_ERR(phy->clk))
		return dev_err_probe(&client->dev, PTR_ERR(phy->clk),
				     "failed to get clock\n");

	/*
	 * Verify S3FWRN5 hardware presence before claiming the shared NFC
	 * GPIOs/IRQ permanently so boards with an NXP NCI chip at 0x2b can probe.
	 * Release EN with WAKE low first so the controller boots into NCI mode
	 * rather than firmware download mode, then assert WAKE before sending
	 * NCI CORE_RESET_CMD.
	 */
	gpiod_set_value_cansleep(phy->common.gpio_en, 1);
	gpiod_set_value_cansleep(phy->common.gpio_fw_wake, 0);
	msleep(S3FWRN5_EN_WAIT_TIME);
	gpiod_set_value_cansleep(phy->common.gpio_en, 0);
	msleep(S3FWRN5_EN_WAIT_TIME);
	gpiod_set_value_cansleep(phy->common.gpio_fw_wake, 1);
	msleep(S3FWRN5_EN_WAIT_TIME);
	{
		static const u8 core_reset_cmd[4] = { 0x20, 0x00, 0x01, 0x01 };
		int tries;

		for (tries = 0; tries < 3; tries++) {
			ret = i2c_master_send(client, core_reset_cmd,
					      sizeof(core_reset_cmd));
			if (ret == sizeof(core_reset_cmd))
				break;
			usleep_range(10000, 15000);
		}
	}
	gpiod_set_value_cansleep(phy->common.gpio_fw_wake, 0);
	gpiod_set_value_cansleep(phy->common.gpio_en, 1);
	msleep(S3FWRN5_EN_WAIT_TIME);
	if (ret != 4) {
		dev_info(&client->dev, "No S3FWRN5 controller at 0x%02x (%d)\n",
			 client->addr, ret < 0 ? ret : -EIO);
		/* Release the lines before the other driver may use them */
		devm_gpiod_put(&client->dev, phy->common.gpio_fw_wake);
		devm_gpiod_put(&client->dev, phy->common.gpio_en);
		return -ENODEV;
	}

	return 0;
}

static int s3fwrn5_i2c_probe(struct i2c_client *client)
{
	struct s3fwrn5_i2c_phy *phy;
	int ret;

	phy = devm_kzalloc_obj(&client->dev, *phy);
	if (!phy)
		return -ENOMEM;

	mutex_init(&phy->common.mutex);
	INIT_DELAYED_WORK(&phy->raw_idle_work, s3fwrn5_i2c_raw_idle_work);
	skb_queue_head_init(&phy->rx_queue);
	init_waitqueue_head(&phy->rx_wait);
	phy->common.mode = S3FWRN5_MODE_COLD;
	phy->irq_skip = true;

	phy->i2c_dev = client;
	i2c_set_clientdata(client, phy);

	/*
	 * Boards with an NXP NCI chip at 0x2b share the NFC GPIOs with it. Its
	 * driver looks for the controller in the same way, so do not let both
	 * drive the lines at the same time.
	 */
	device_lock(&client->adapter->dev);
	ret = s3fwrn5_i2c_detect(phy);
	device_unlock(&client->adapter->dev);
	if (ret < 0)
		return ret;

	ret = s3fwrn5_probe(&phy->common.ndev, phy, &phy->i2c_dev->dev,
			    &i2c_phy_ops);
	if (ret < 0)
		return ret;

	ret = devm_request_threaded_irq(&client->dev, phy->i2c_dev->irq, NULL,
		s3fwrn5_i2c_irq_thread_fn, IRQF_ONESHOT,
		S3FWRN5_I2C_DRIVER_NAME, phy);
	if (ret)
		goto s3fwrn5_remove;

	phy->raw_miscdev.minor = MISC_DYNAMIC_MINOR;
	phy->raw_miscdev.name = S3FWRN5_NCI_RAW_NAME;
	phy->raw_miscdev.fops = &s3fwrn5_i2c_raw_fops;
	phy->raw_miscdev.parent = &client->dev;

	ret = misc_register(&phy->raw_miscdev);
	if (ret)
		goto s3fwrn5_remove;

	return 0;

s3fwrn5_remove:
	s3fwrn5_remove(phy->common.ndev);
	return ret;
}

static void s3fwrn5_i2c_remove(struct i2c_client *client)
{
	struct s3fwrn5_i2c_phy *phy = i2c_get_clientdata(client);

	misc_deregister(&phy->raw_miscdev);

	mutex_lock(&phy->common.mutex);
	WRITE_ONCE(phy->raw_open, false);
	mutex_unlock(&phy->common.mutex);
	cancel_delayed_work_sync(&phy->raw_idle_work);

	skb_queue_purge(&phy->rx_queue);
	wake_up_interruptible_all(&phy->rx_wait);

	s3fwrn5_remove(phy->common.ndev);
}

static int s3fwrn5_i2c_suspend(struct device *dev)
{
	struct s3fwrn5_i2c_phy *phy = dev_get_drvdata(dev);

	cancel_delayed_work_sync(&phy->raw_idle_work);
	s3fwrn5_i2c_raw_sleep(phy);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(s3fwrn5_i2c_pm_ops, s3fwrn5_i2c_suspend, NULL);

static const struct i2c_device_id s3fwrn5_i2c_id_table[] = {
	{ .name = S3FWRN5_I2C_DRIVER_NAME },
	{ }
};
MODULE_DEVICE_TABLE(i2c, s3fwrn5_i2c_id_table);

static const struct of_device_id of_s3fwrn5_i2c_match[] = {
	{ .compatible = "samsung,s3fwrn5-i2c" },
	{ }
};
MODULE_DEVICE_TABLE(of, of_s3fwrn5_i2c_match);

static struct i2c_driver s3fwrn5_i2c_driver = {
	.driver = {
		.name = S3FWRN5_I2C_DRIVER_NAME,
		.of_match_table = of_match_ptr(of_s3fwrn5_i2c_match),
		.pm = pm_sleep_ptr(&s3fwrn5_i2c_pm_ops),
	},
	.probe = s3fwrn5_i2c_probe,
	.remove = s3fwrn5_i2c_remove,
	.id_table = s3fwrn5_i2c_id_table,
};

module_i2c_driver(s3fwrn5_i2c_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("I2C driver for Samsung S3FWRN5");
MODULE_AUTHOR("Robert Baldyga <r.baldyga@samsung.com>");
