// SPDX-License-Identifier: GPL-2.0-only
/*
 * I2C link layer for the NXP NCI driver
 *
 * Copyright (C) 2014  NXP Semiconductors  All rights reserved.
 * Copyright (C) 2012-2015  Intel Corporation. All rights reserved.
 *
 * Authors: Clément Perrochaud <clement.perrochaud@nxp.com>
 * Authors: Oleg Zhurakivskyy <oleg.zhurakivskyy@intel.com>
 *
 * Derived from PN544 device driver:
 * Copyright (C) 2012  Intel Corporation. All rights reserved.
 */

#include <linux/acpi.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/ioctl.h>
#include <linux/irq.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/nfc.h>
#include <linux/gpio/consumer.h>
#include <linux/poll.h>
#include <linux/skbuff.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>
#include <linux/wait.h>

#include <net/nfc/nfc.h>

#include "nxp-nci.h"

#define NXP_NCI_I2C_DRIVER_NAME	"nxp-nci_i2c"
#define NXP_NCI_RAW_NAME	"nxp-nci"
#define NXP_NCI_RAW_MAX_FRAME	512
#define NXP_NCI_RAW_MAX_QUEUE	64
#define NXP_NCI_IOC_POWER_CYCLE	_IO('N', 1)

#define NXP_NCI_I2C_MAX_PAYLOAD	32

struct nxp_nci_i2c_phy {
	struct i2c_client *i2c_dev;
	struct nci_dev *ndev;

	struct gpio_desc *gpiod_en;
	struct gpio_desc *gpiod_fw;

	struct miscdevice raw_miscdev;
	struct sk_buff_head rx_queue;
	wait_queue_head_t rx_wait;
	bool raw_open;

	int hard_fault; /*
			 * < 0 if hardware error occurred (e.g. i2c err)
			 * and prevents normal operation.
			 */
};

static void nxp_nci_i2c_raw_power_on(struct nxp_nci_i2c_phy *phy)
{
	gpiod_set_value_cansleep(phy->gpiod_fw, 0);
	gpiod_set_value_cansleep(phy->gpiod_en, 0);
	usleep_range(10000, 15000);
	gpiod_set_value_cansleep(phy->gpiod_en, 1);
	usleep_range(10000, 15000);
	phy->hard_fault = 0;
}

static void nxp_nci_i2c_raw_power_off(struct nxp_nci_i2c_phy *phy)
{
	gpiod_set_value_cansleep(phy->gpiod_fw, 0);
	gpiod_set_value_cansleep(phy->gpiod_en, 0);
	usleep_range(10000, 15000);
	phy->hard_fault = 0;
}

static int nxp_nci_i2c_set_mode(void *phy_id,
				    enum nxp_nci_mode mode)
{
	struct nxp_nci_i2c_phy *phy = (struct nxp_nci_i2c_phy *) phy_id;

	if (READ_ONCE(phy->raw_open))
		return 0;

	gpiod_set_value_cansleep(phy->gpiod_fw, (mode == NXP_NCI_MODE_FW) ? 1 : 0);
	gpiod_set_value_cansleep(phy->gpiod_en, (mode != NXP_NCI_MODE_COLD) ? 1 : 0);
	usleep_range(10000, 15000);

	if (mode == NXP_NCI_MODE_COLD)
		phy->hard_fault = 0;

	return 0;
}

static int nxp_nci_i2c_write(void *phy_id, struct sk_buff *skb)
{
	int r;
	struct nxp_nci_i2c_phy *phy = phy_id;
	struct i2c_client *client = phy->i2c_dev;

	if (phy->hard_fault != 0)
		return phy->hard_fault;

	r = i2c_master_send(client, skb->data, skb->len);
	if (r < 0) {
		/* Retry, chip was in standby */
		msleep(110);
		r = i2c_master_send(client, skb->data, skb->len);
	}

	if (r < 0) {
		nfc_err(&client->dev, "Error %d on I2C send\n", r);
	} else if (r != skb->len) {
		nfc_err(&client->dev,
			"Invalid length sent: %u (expected %u)\n",
			r, skb->len);
		r = -EREMOTEIO;
	} else {
		/* Success but return 0 and not number of bytes */
		r = 0;
	}

	return r;
}

static const struct nxp_nci_phy_ops i2c_phy_ops = {
	.set_mode = nxp_nci_i2c_set_mode,
	.write = nxp_nci_i2c_write,
};

static int nxp_nci_i2c_fw_read(struct nxp_nci_i2c_phy *phy,
			       struct sk_buff **skb)
{
	struct i2c_client *client = phy->i2c_dev;
	size_t frame_len;
	__be16 header;
	int r;

	r = i2c_master_recv(client, (u8 *) &header, NXP_NCI_FW_HDR_LEN);
	if (r < 0) {
		goto fw_read_exit;
	} else if (r != NXP_NCI_FW_HDR_LEN) {
		nfc_err(&client->dev, "Incorrect header length: %u\n", r);
		r = -EBADMSG;
		goto fw_read_exit;
	}

	frame_len = (be16_to_cpu(header) & NXP_NCI_FW_FRAME_LEN_MASK) +
		    NXP_NCI_FW_CRC_LEN;

	*skb = alloc_skb(NXP_NCI_FW_HDR_LEN + frame_len, GFP_KERNEL);
	if (*skb == NULL) {
		r = -ENOMEM;
		goto fw_read_exit;
	}

	skb_put_data(*skb, &header, NXP_NCI_FW_HDR_LEN);

	r = i2c_master_recv(client, skb_put(*skb, frame_len), frame_len);
	if (r < 0) {
		goto fw_read_exit_free_skb;
	} else if (r != frame_len) {
		nfc_err(&client->dev,
			"Invalid frame length: %u (expected %zu)\n",
			r, frame_len);
		r = -EBADMSG;
		goto fw_read_exit_free_skb;
	}

	return 0;

fw_read_exit_free_skb:
	kfree_skb(*skb);
fw_read_exit:
	return r;
}

static int nxp_nci_i2c_nci_read(struct nxp_nci_i2c_phy *phy,
				struct sk_buff **skb)
{
	struct nci_ctrl_hdr header; /* May actually be a data header */
	struct i2c_client *client = phy->i2c_dev;
	int r;

	r = i2c_master_recv(client, (u8 *) &header, NCI_CTRL_HDR_SIZE);
	if (r < 0) {
		goto nci_read_exit;
	} else if (r != NCI_CTRL_HDR_SIZE) {
		nfc_err(&client->dev, "Incorrect header length: %u\n", r);
		r = -EBADMSG;
		goto nci_read_exit;
	}

	*skb = alloc_skb(NCI_CTRL_HDR_SIZE + header.plen, GFP_KERNEL);
	if (*skb == NULL) {
		r = -ENOMEM;
		goto nci_read_exit;
	}

	skb_put_data(*skb, (void *)&header, NCI_CTRL_HDR_SIZE);

	if (!header.plen)
		return 0;

	r = i2c_master_recv(client, skb_put(*skb, header.plen), header.plen);
	if (r < 0) {
		goto nci_read_exit_free_skb;
	} else if (r != header.plen) {
		nfc_err(&client->dev,
			"Invalid frame payload length: %u (expected %u)\n",
			r, header.plen);
		r = -EBADMSG;
		goto nci_read_exit_free_skb;
	}

	return 0;

nci_read_exit_free_skb:
	kfree_skb(*skb);
nci_read_exit:
	return r;
}

static irqreturn_t nxp_nci_i2c_irq_thread_fn(int irq, void *phy_id)
{
	struct nxp_nci_i2c_phy *phy = phy_id;
	struct i2c_client *client;
	struct nxp_nci_info *info;

	struct sk_buff *skb = NULL;
	int r = 0;

	if (!phy || !phy->ndev)
		goto exit_irq_none;

	client = phy->i2c_dev;

	if (!client || irq != client->irq)
		goto exit_irq_none;

	info = nci_get_drvdata(phy->ndev);

	if (!info)
		goto exit_irq_none;

	mutex_lock(&info->info_lock);

	if (phy->hard_fault != 0)
		goto exit_irq_handled;

	switch (info->mode) {
	case NXP_NCI_MODE_NCI:
		r = nxp_nci_i2c_nci_read(phy, &skb);
		break;
	case NXP_NCI_MODE_FW:
		r = nxp_nci_i2c_fw_read(phy, &skb);
		break;
	case NXP_NCI_MODE_COLD:
		r = -EREMOTEIO;
		break;
	}

	if (r == -EREMOTEIO) {
		if (phy->raw_open)
			goto exit_irq_handled;
		phy->hard_fault = r;
		if (info->mode == NXP_NCI_MODE_FW)
			nxp_nci_fw_recv_frame(phy->ndev, NULL);
	}
	if (r == -ENXIO) {
		/*
		 * -ENXIO may occur if the controller has not yet
		 * provided data after asserting IRQ.
		 */
		dev_dbg(&client->dev, "No data available yet\n");
		goto exit_irq_handled;
	}
	if (r < 0) {
		nfc_err(&client->dev, "Read failed with error %d\n", r);
		goto exit_irq_handled;
	}

	if (phy->raw_open) {
		if (skb_queue_len(&phy->rx_queue) >= NXP_NCI_RAW_MAX_QUEUE)
			kfree_skb(skb_dequeue(&phy->rx_queue));
		skb_queue_tail(&phy->rx_queue, skb);
		wake_up_interruptible(&phy->rx_wait);
		goto exit_irq_handled;
	}

	switch (info->mode) {
	case NXP_NCI_MODE_NCI:
		nci_recv_frame(phy->ndev, skb);
		break;
	case NXP_NCI_MODE_FW:
		nxp_nci_fw_recv_frame(phy->ndev, skb);
		break;
	case NXP_NCI_MODE_COLD:
		break;
	}

exit_irq_handled:
	mutex_unlock(&info->info_lock);
	return IRQ_HANDLED;
exit_irq_none:
	WARN_ON_ONCE(1);
	return IRQ_NONE;
}

static int nxp_nci_i2c_raw_open(struct inode *inode, struct file *filp)
{
	struct nxp_nci_i2c_phy *phy = container_of(filp->private_data,
						   struct nxp_nci_i2c_phy,
						   raw_miscdev);
	struct nxp_nci_info *info = nci_get_drvdata(phy->ndev);

	if (!info)
		return -ENODEV;

	mutex_lock(&info->info_lock);
	if (phy->raw_open || info->mode != NXP_NCI_MODE_COLD) {
		mutex_unlock(&info->info_lock);
		return -EBUSY;
	}

	skb_queue_purge(&phy->rx_queue);
	WRITE_ONCE(phy->raw_open, true);
	info->mode = NXP_NCI_MODE_NCI;
	nxp_nci_i2c_raw_power_on(phy);
	mutex_unlock(&info->info_lock);

	filp->private_data = phy;
	return 0;
}

static int nxp_nci_i2c_raw_release(struct inode *inode, struct file *filp)
{
	struct nxp_nci_i2c_phy *phy = filp->private_data;
	struct nxp_nci_info *info = nci_get_drvdata(phy->ndev);

	if (info) {
		mutex_lock(&info->info_lock);
		WRITE_ONCE(phy->raw_open, false);
		info->mode = NXP_NCI_MODE_COLD;
		nxp_nci_i2c_raw_power_off(phy);
		mutex_unlock(&info->info_lock);
	} else {
		WRITE_ONCE(phy->raw_open, false);
		nxp_nci_i2c_raw_power_off(phy);
	}

	skb_queue_purge(&phy->rx_queue);
	wake_up_interruptible_all(&phy->rx_wait);
	return 0;
}

static ssize_t nxp_nci_i2c_raw_read(struct file *filp, char __user *buf,
				    size_t count, loff_t *ppos)
{
	struct nxp_nci_i2c_phy *phy = filp->private_data;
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

static ssize_t nxp_nci_i2c_raw_write(struct file *filp, const char __user *buf,
				     size_t count, loff_t *ppos)
{
	struct nxp_nci_i2c_phy *phy = filp->private_data;
	struct nxp_nci_info *info = nci_get_drvdata(phy->ndev);
	u8 kbuf[NXP_NCI_RAW_MAX_FRAME];
	int ret;

	if (count == 0 || count > sizeof(kbuf))
		return -EINVAL;

	if (copy_from_user(kbuf, buf, count))
		return -EFAULT;

	if (!info)
		return -ENODEV;

	mutex_lock(&info->info_lock);
	if (!phy->raw_open || info->mode != NXP_NCI_MODE_NCI) {
		mutex_unlock(&info->info_lock);
		return -ENODEV;
	}

	ret = i2c_master_send(phy->i2c_dev, kbuf, count);
	if (ret < 0) {
		usleep_range(10000, 15000);
		ret = i2c_master_send(phy->i2c_dev, kbuf, count);
	}
	mutex_unlock(&info->info_lock);

	if (ret < 0)
		return ret;

	if ((size_t)ret != count)
		return -EREMOTEIO;

	return ret;
}

static __poll_t nxp_nci_i2c_raw_poll(struct file *filp, poll_table *wait)
{
	struct nxp_nci_i2c_phy *phy = filp->private_data;
	__poll_t mask = EPOLLOUT | EPOLLWRNORM;

	poll_wait(filp, &phy->rx_wait, wait);

	if (!skb_queue_empty(&phy->rx_queue))
		mask |= EPOLLIN | EPOLLRDNORM;

	if (!READ_ONCE(phy->raw_open))
		mask |= EPOLLHUP;

	return mask;
}

static long nxp_nci_i2c_raw_ioctl(struct file *filp, unsigned int cmd,
				  unsigned long arg)
{
	struct nxp_nci_i2c_phy *phy = filp->private_data;
	struct nxp_nci_info *info = nci_get_drvdata(phy->ndev);

	if (cmd != NXP_NCI_IOC_POWER_CYCLE)
		return -ENOTTY;

	if (!info)
		return -ENODEV;

	mutex_lock(&info->info_lock);
	if (!phy->raw_open) {
		mutex_unlock(&info->info_lock);
		return -ENODEV;
	}

	nxp_nci_i2c_raw_power_off(phy);
	skb_queue_purge(&phy->rx_queue);
	nxp_nci_i2c_raw_power_on(phy);
	mutex_unlock(&info->info_lock);

	return 0;
}

static const struct file_operations nxp_nci_i2c_raw_fops = {
	.owner = THIS_MODULE,
	.open = nxp_nci_i2c_raw_open,
	.release = nxp_nci_i2c_raw_release,
	.read = nxp_nci_i2c_raw_read,
	.write = nxp_nci_i2c_raw_write,
	.poll = nxp_nci_i2c_raw_poll,
	.unlocked_ioctl = nxp_nci_i2c_raw_ioctl,
};

static const struct acpi_gpio_params firmware_gpios = { 1, 0, false };
static const struct acpi_gpio_params enable_gpios = { 2, 0, false };

static const struct acpi_gpio_mapping acpi_nxp_nci_gpios[] = {
	{ "enable-gpios", &enable_gpios, 1 },
	{ "firmware-gpios", &firmware_gpios, 1 },
	{ }
};

static int nxp_nci_i2c_detect(struct nxp_nci_i2c_phy *phy)
{
	struct i2c_client *client = phy->i2c_dev;
	struct device *dev = &client->dev;
	int r;

	phy->gpiod_en = devm_gpiod_get(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(phy->gpiod_en)) {
		if (PTR_ERR(phy->gpiod_en) == -EBUSY ||
		    PTR_ERR(phy->gpiod_en) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		nfc_err(dev, "Failed to get EN gpio\n");
		return PTR_ERR(phy->gpiod_en);
	}

	phy->gpiod_fw = devm_gpiod_get_optional(dev, "firmware", GPIOD_OUT_LOW);
	if (IS_ERR(phy->gpiod_fw)) {
		if (PTR_ERR(phy->gpiod_fw) == -EBUSY ||
		    PTR_ERR(phy->gpiod_fw) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		nfc_err(dev, "Failed to get FW gpio\n");
		return PTR_ERR(phy->gpiod_fw);
	}

	/*
	 * Probe physical presence before reserving NCI/misc resources so boards
	 * with a Samsung S3FWRN5 at 0x27 can share the EN/FW/IRQ GPIOs cleanly.
	 * NXP NCI controllers NACK I2C reads when IRQ is low, so pulse VEN and
	 * send NCI CORE_RESET_CMD instead.
	 */
	gpiod_set_value_cansleep(phy->gpiod_fw, 0);
	gpiod_set_value_cansleep(phy->gpiod_en, 1);
	usleep_range(4900, 5000);
	gpiod_set_value_cansleep(phy->gpiod_en, 0);
	usleep_range(14900, 15000);
	gpiod_set_value_cansleep(phy->gpiod_en, 1);
	usleep_range(10000, 15000);
	{
		static const u8 core_reset_cmd[4] = { 0x20, 0x00, 0x01, 0x01 };
		int tries;

		for (tries = 0; tries < 3; tries++) {
			r = i2c_master_send(client, core_reset_cmd,
					    sizeof(core_reset_cmd));
			if (r == sizeof(core_reset_cmd))
				break;
			usleep_range(10000, 15000);
		}
	}
	gpiod_set_value_cansleep(phy->gpiod_en, 0);
	gpiod_set_value_cansleep(phy->gpiod_fw, 0);
	if (r < 0) {
		dev_info(dev, "No NXP NCI controller at 0x%02x (%d)\n",
			 client->addr, r);
		/* Release the lines before the other driver may use them */
		if (phy->gpiod_fw)
			devm_gpiod_put(dev, phy->gpiod_fw);
		devm_gpiod_put(dev, phy->gpiod_en);
		return -ENODEV;
	}

	return 0;
}

static int nxp_nci_i2c_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct nxp_nci_i2c_phy *phy;
	unsigned long irqflags;
	int r;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C)) {
		nfc_err(&client->dev, "Need I2C_FUNC_I2C\n");
		return -ENODEV;
	}

	phy = devm_kzalloc_obj(&client->dev, struct nxp_nci_i2c_phy);
	if (!phy)
		return -ENOMEM;

	phy->i2c_dev = client;
	i2c_set_clientdata(client, phy);
	skb_queue_head_init(&phy->rx_queue);
	init_waitqueue_head(&phy->rx_wait);

	r = devm_acpi_dev_add_driver_gpios(dev, acpi_nxp_nci_gpios);
	if (r)
		dev_dbg(dev, "Unable to add GPIO mapping table\n");

	/*
	 * Boards with a Samsung S3FWRN5 at 0x27 share the EN/FW/IRQ GPIOs with it.
	 * Its driver looks for the controller in the same way, so do not let both
	 * drive the lines at the same time.
	 */
	device_lock(&client->adapter->dev);
	r = nxp_nci_i2c_detect(phy);
	device_unlock(&client->adapter->dev);
	if (r < 0)
		return r;

	r = nxp_nci_probe(phy, &client->dev, &i2c_phy_ops,
			  NXP_NCI_I2C_MAX_PAYLOAD, &phy->ndev);
	if (r < 0)
		return r;

	/*
	 * ACPI platforms may report incorrect IRQ trigger types
	 * (e.g. level-high), which can lead to interrupt storms.
	 *
	 * Use the historically stable rising-edge trigger for ACPI devices.
	 *
	 * On non-ACPI systems (e.g. Device Tree), prefer the firmware-
	 * provided trigger type, falling back to rising-edge if not set.
	 */
	if (ACPI_COMPANION(dev)) {
		irqflags = IRQF_TRIGGER_RISING;
	} else {
		irqflags = irq_get_trigger_type(client->irq);
		if (!irqflags)
			irqflags = IRQF_TRIGGER_RISING;
	}

	r = request_threaded_irq(client->irq, NULL,
				 nxp_nci_i2c_irq_thread_fn,
				 irqflags | IRQF_ONESHOT,
				 NXP_NCI_I2C_DRIVER_NAME, phy);
	if (r < 0) {
		nfc_err(&client->dev, "Unable to register IRQ handler\n");
		nxp_nci_remove(phy->ndev);
		return r;
	}

	phy->raw_miscdev.minor = MISC_DYNAMIC_MINOR;
	phy->raw_miscdev.name = NXP_NCI_RAW_NAME;
	phy->raw_miscdev.fops = &nxp_nci_i2c_raw_fops;
	phy->raw_miscdev.parent = &client->dev;

	r = misc_register(&phy->raw_miscdev);
	if (r) {
		free_irq(client->irq, phy);
		nxp_nci_remove(phy->ndev);
	}

	return r;
}

static void nxp_nci_i2c_remove(struct i2c_client *client)
{
	struct nxp_nci_i2c_phy *phy = i2c_get_clientdata(client);
	struct nxp_nci_info *info = nci_get_drvdata(phy->ndev);

	misc_deregister(&phy->raw_miscdev);

	if (info) {
		mutex_lock(&info->info_lock);
		WRITE_ONCE(phy->raw_open, false);
		mutex_unlock(&info->info_lock);
	} else {
		WRITE_ONCE(phy->raw_open, false);
	}

	skb_queue_purge(&phy->rx_queue);
	wake_up_interruptible_all(&phy->rx_wait);

	nxp_nci_remove(phy->ndev);
	free_irq(client->irq, phy);
}

static const struct i2c_device_id nxp_nci_i2c_id_table[] = {
	{ .name = "nxp-nci_i2c" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, nxp_nci_i2c_id_table);

static const struct of_device_id of_nxp_nci_i2c_match[] = {
	{ .compatible = "nxp,nxp-nci-i2c" },
	{ }
};
MODULE_DEVICE_TABLE(of, of_nxp_nci_i2c_match);

#ifdef CONFIG_ACPI
static const struct acpi_device_id acpi_id[] = {
	{ .id = "NXP1001" },
	{ .id = "NXP1002" },
	{ .id = "NXP7471" },
	{ }
};
MODULE_DEVICE_TABLE(acpi, acpi_id);
#endif

static struct i2c_driver nxp_nci_i2c_driver = {
	.driver = {
		   .name = NXP_NCI_I2C_DRIVER_NAME,
		   .acpi_match_table = ACPI_PTR(acpi_id),
		   .of_match_table = of_nxp_nci_i2c_match,
		  },
	.probe = nxp_nci_i2c_probe,
	.id_table = nxp_nci_i2c_id_table,
	.remove = nxp_nci_i2c_remove,
};

module_i2c_driver(nxp_nci_i2c_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("I2C driver for NXP NCI NFC controllers");
MODULE_AUTHOR("Clément Perrochaud <clement.perrochaud@nxp.com>");
MODULE_AUTHOR("Oleg Zhurakivskyy <oleg.zhurakivskyy@intel.com>");
