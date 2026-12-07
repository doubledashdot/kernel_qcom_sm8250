// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2020, The Linux Foundation. All rights reserved.
 */

#include <linux/cdev.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/idr.h>
#include <linux/kernel.h>
#include <linux/kref.h>
#include <linux/list.h>
#include <linux/mhi.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/poll.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

#define MHI_UCI_MAX_DEVICES	32
#define MHI_UCI_DEFAULT_MTU	SZ_32K

struct uci_buf {
	struct list_head node;
	void *data;
	size_t len;
};

struct uci_dev {
	struct mhi_device *mhi_dev;
	struct device *dev;
	struct mutex lock;
	spinlock_t rx_lock;
	wait_queue_head_t rx_wq;
	wait_queue_head_t tx_wq;
	struct list_head rx_inflight;
	struct list_head rx_pending;
	struct uci_buf *rx_cur;
	size_t rx_cur_off;
	size_t mtu;
	int minor;
	unsigned int open_count;
	bool enabled;
	bool started;
	struct kref ref;
};

static DEFINE_IDA(mhi_uci_ida);
static DEFINE_MUTEX(mhi_uci_drv_lock);
static struct class *mhi_uci_class;
static struct cdev mhi_uci_cdev;
static dev_t mhi_uci_devt;
static struct uci_dev *mhi_uci_devs[MHI_UCI_MAX_DEVICES];

static void mhi_uci_dev_release(struct kref *ref)
{
	struct uci_dev *udev = container_of(ref, struct uci_dev, ref);
	struct uci_buf *ubuf, *tmp;

	list_for_each_entry_safe(ubuf, tmp, &udev->rx_pending, node) {
		list_del(&ubuf->node);
		kfree(ubuf->data);
		kfree(ubuf);
	}
	list_for_each_entry_safe(ubuf, tmp, &udev->rx_inflight, node) {
		list_del(&ubuf->node);
		kfree(ubuf->data);
		kfree(ubuf);
	}
	if (udev->rx_cur) {
		kfree(udev->rx_cur->data);
		kfree(udev->rx_cur);
	}

	kfree(udev);
}

static int __mhi_uci_queue_rx(struct uci_dev *udev, unsigned int count)
{
	unsigned int i;
	int queued = 0;

	if (!udev->enabled || !udev->started)
		return 0;

	for (i = 0; i < count; i++) {
		struct uci_buf *ubuf;
		unsigned long flags;
		int ret;

		ubuf = kzalloc(sizeof(*ubuf), GFP_KERNEL);
		if (!ubuf)
			return queued ? 0 : -ENOMEM;

		ubuf->data = kmalloc(udev->mtu, GFP_KERNEL);
		if (!ubuf->data) {
			kfree(ubuf);
			return queued ? 0 : -ENOMEM;
		}

		spin_lock_irqsave(&udev->rx_lock, flags);
		list_add_tail(&ubuf->node, &udev->rx_inflight);
		spin_unlock_irqrestore(&udev->rx_lock, flags);

		ret = mhi_queue_buf(udev->mhi_dev, DMA_FROM_DEVICE, ubuf->data,
				    udev->mtu, MHI_EOT);
		if (ret) {
			spin_lock_irqsave(&udev->rx_lock, flags);
			list_del(&ubuf->node);
			spin_unlock_irqrestore(&udev->rx_lock, flags);
			kfree(ubuf->data);
			kfree(ubuf);
			return queued ? 0 : ret;
		}
		queued++;
	}

	return 0;
}

static int mhi_uci_open(struct inode *inode, struct file *filp)
{
	int minor = iminor(inode);
	struct uci_dev *udev;
	int rx_desc;
	int ret = 0;

	if (minor >= MHI_UCI_MAX_DEVICES)
		return -ENODEV;

	mutex_lock(&mhi_uci_drv_lock);
	udev = mhi_uci_devs[minor];
	if (udev)
		kref_get(&udev->ref);
	mutex_unlock(&mhi_uci_drv_lock);

	if (!udev)
		return -ENODEV;

	mutex_lock(&udev->lock);
	if (!udev->enabled) {
		ret = -ENODEV;
		goto err_unlock;
	}

	if (!udev->open_count) {
		ret = mhi_prepare_for_transfer(udev->mhi_dev);
		if (ret)
			goto err_unlock;

		udev->started = true;
		rx_desc = mhi_get_free_desc_count(udev->mhi_dev, DMA_FROM_DEVICE);
		if (rx_desc > 0) {
			ret = __mhi_uci_queue_rx(udev, min(rx_desc, 16));
			if (ret) {
				udev->started = false;
				mhi_unprepare_from_transfer(udev->mhi_dev);
				goto err_unlock;
			}
		}
	}

	udev->open_count++;
	filp->private_data = udev;
	mutex_unlock(&udev->lock);
	return 0;

err_unlock:
	mutex_unlock(&udev->lock);
	kref_put(&udev->ref, mhi_uci_dev_release);
	return ret;
}

static int mhi_uci_release(struct inode *inode, struct file *filp)
{
	struct uci_dev *udev = filp->private_data;
	struct uci_buf *ubuf, *tmp;
	unsigned long flags;

	mutex_lock(&udev->lock);
	if (udev->open_count > 0)
		udev->open_count--;

	if (!udev->open_count && udev->started) {
		udev->started = false;
		mhi_unprepare_from_transfer(udev->mhi_dev);

		spin_lock_irqsave(&udev->rx_lock, flags);
		list_for_each_entry_safe(ubuf, tmp, &udev->rx_pending, node) {
			list_del(&ubuf->node);
			kfree(ubuf->data);
			kfree(ubuf);
		}
		if (udev->rx_cur) {
			kfree(udev->rx_cur->data);
			kfree(udev->rx_cur);
			udev->rx_cur = NULL;
			udev->rx_cur_off = 0;
		}
		spin_unlock_irqrestore(&udev->rx_lock, flags);
	}
	mutex_unlock(&udev->lock);

	kref_put(&udev->ref, mhi_uci_dev_release);
	return 0;
}

static ssize_t mhi_uci_read(struct file *filp, char __user *buf, size_t count,
			    loff_t *ppos)
{
	struct uci_dev *udev = filp->private_data;
	struct uci_buf *ubuf;
	unsigned long flags;
	size_t avail, to_copy;
	bool requeue = false;
	int ret;

	if (!count)
		return 0;

	spin_lock_irqsave(&udev->rx_lock, flags);
	while (!udev->rx_cur && list_empty(&udev->rx_pending)) {
		if (!READ_ONCE(udev->enabled)) {
			spin_unlock_irqrestore(&udev->rx_lock, flags);
			return -ENODEV;
		}
		if (filp->f_flags & O_NONBLOCK) {
			spin_unlock_irqrestore(&udev->rx_lock, flags);
			return -EAGAIN;
		}
		spin_unlock_irqrestore(&udev->rx_lock, flags);

		ret = wait_event_interruptible(udev->rx_wq,
			!READ_ONCE(udev->enabled) ||
			udev->rx_cur || !list_empty(&udev->rx_pending));
		if (ret)
			return ret;

		spin_lock_irqsave(&udev->rx_lock, flags);
	}

	if (!udev->rx_cur) {
		udev->rx_cur = list_first_entry(&udev->rx_pending,
						struct uci_buf, node);
		list_del(&udev->rx_cur->node);
		udev->rx_cur_off = 0;
	}

	ubuf = udev->rx_cur;
	avail = ubuf->len - udev->rx_cur_off;
	to_copy = min(count, avail);
	spin_unlock_irqrestore(&udev->rx_lock, flags);

	if (copy_to_user(buf, (u8 *)ubuf->data + udev->rx_cur_off, to_copy))
		return -EFAULT;

	spin_lock_irqsave(&udev->rx_lock, flags);
	udev->rx_cur_off += to_copy;
	if (udev->rx_cur_off >= ubuf->len) {
		udev->rx_cur = NULL;
		udev->rx_cur_off = 0;
		requeue = true;
	}
	spin_unlock_irqrestore(&udev->rx_lock, flags);

	if (requeue) {
		kfree(ubuf->data);
		kfree(ubuf);
		mutex_lock(&udev->lock);
		__mhi_uci_queue_rx(udev, 1);
		mutex_unlock(&udev->lock);
	}

	return to_copy;
}

static ssize_t mhi_uci_write(struct file *filp, const char __user *buf,
			     size_t count, loff_t *ppos)
{
	struct uci_dev *udev = filp->private_data;
	size_t copied = 0;
	int ret;

	while (copied < count) {
		size_t to_copy = min(count - copied, udev->mtu);
		void *kbuf;

		if (!READ_ONCE(udev->enabled))
			return copied ? copied : -ENODEV;

		if (mhi_queue_is_full(udev->mhi_dev, DMA_TO_DEVICE)) {
			if (filp->f_flags & O_NONBLOCK)
				return copied ? copied : -EAGAIN;

			ret = wait_event_interruptible(udev->tx_wq,
				!READ_ONCE(udev->enabled) ||
				!mhi_queue_is_full(udev->mhi_dev, DMA_TO_DEVICE));
			if (ret)
				return copied ? copied : ret;

			if (!READ_ONCE(udev->enabled))
				return copied ? copied : -ENODEV;
		}

		kbuf = memdup_user(buf + copied, to_copy);
		if (IS_ERR(kbuf))
			return copied ? copied : PTR_ERR(kbuf);

		mutex_lock(&udev->lock);
		if (!udev->enabled || !udev->started) {
			mutex_unlock(&udev->lock);
			kfree(kbuf);
			return copied ? copied : -ENODEV;
		}

		ret = mhi_queue_buf(udev->mhi_dev, DMA_TO_DEVICE, kbuf,
				    to_copy, MHI_EOT);
		mutex_unlock(&udev->lock);

		if (ret) {
			kfree(kbuf);
			return copied ? copied : ret;
		}

		copied += to_copy;
	}

	return copied;
}

static __poll_t mhi_uci_poll(struct file *filp, poll_table *wait)
{
	struct uci_dev *udev = filp->private_data;
	unsigned long flags;
	__poll_t mask = 0;

	poll_wait(filp, &udev->rx_wq, wait);
	poll_wait(filp, &udev->tx_wq, wait);

	if (!READ_ONCE(udev->enabled))
		return EPOLLERR | EPOLLHUP;

	spin_lock_irqsave(&udev->rx_lock, flags);
	if (udev->rx_cur || !list_empty(&udev->rx_pending))
		mask |= EPOLLIN | EPOLLRDNORM;
	spin_unlock_irqrestore(&udev->rx_lock, flags);

	if (!mhi_queue_is_full(udev->mhi_dev, DMA_TO_DEVICE))
		mask |= EPOLLOUT | EPOLLWRNORM;

	return mask;
}

static const struct file_operations mhi_uci_fops = {
	.owner = THIS_MODULE,
	.open = mhi_uci_open,
	.release = mhi_uci_release,
	.read = mhi_uci_read,
	.write = mhi_uci_write,
	.poll = mhi_uci_poll,
	.llseek = noop_llseek,
};

static void mhi_uci_dl_callback(struct mhi_device *mhi_dev,
				struct mhi_result *mhi_res)
{
	struct uci_dev *udev = dev_get_drvdata(&mhi_dev->dev);
	struct uci_buf *ubuf = NULL, *itr;
	unsigned long flags;

	spin_lock_irqsave(&udev->rx_lock, flags);
	list_for_each_entry(itr, &udev->rx_inflight, node) {
		if (itr->data == mhi_res->buf_addr) {
			ubuf = itr;
			list_del(&ubuf->node);
			break;
		}
	}

	if (!ubuf) {
		spin_unlock_irqrestore(&udev->rx_lock, flags);
		return;
	}

	if (!mhi_res->transaction_status && mhi_res->bytes_xferd > 0) {
		ubuf->len = mhi_res->bytes_xferd;
		list_add_tail(&ubuf->node, &udev->rx_pending);
		spin_unlock_irqrestore(&udev->rx_lock, flags);
		wake_up_interruptible(&udev->rx_wq);
		return;
	}

	spin_unlock_irqrestore(&udev->rx_lock, flags);
	kfree(ubuf->data);
	kfree(ubuf);
}

static void mhi_uci_ul_callback(struct mhi_device *mhi_dev,
				struct mhi_result *mhi_res)
{
	struct uci_dev *udev = dev_get_drvdata(&mhi_dev->dev);

	kfree(mhi_res->buf_addr);
	wake_up_interruptible(&udev->tx_wq);
}

static int mhi_uci_probe(struct mhi_device *mhi_dev,
			 const struct mhi_device_id *id)
{
	struct uci_dev *udev;
	int minor;

	udev = kzalloc(sizeof(*udev), GFP_KERNEL);
	if (!udev)
		return -ENOMEM;

	minor = ida_alloc_max(&mhi_uci_ida, MHI_UCI_MAX_DEVICES - 1, GFP_KERNEL);
	if (minor < 0) {
		kfree(udev);
		return minor;
	}

	kref_init(&udev->ref);
	mutex_init(&udev->lock);
	spin_lock_init(&udev->rx_lock);
	init_waitqueue_head(&udev->rx_wq);
	init_waitqueue_head(&udev->tx_wq);
	INIT_LIST_HEAD(&udev->rx_inflight);
	INIT_LIST_HEAD(&udev->rx_pending);

	udev->mhi_dev = mhi_dev;
	udev->minor = minor;
	udev->enabled = true;
	udev->mtu = mhi_dev->mhi_cntrl->mru ?
		min_t(size_t, mhi_dev->mhi_cntrl->mru, SZ_64K) :
		MHI_UCI_DEFAULT_MTU;

	dev_set_drvdata(&mhi_dev->dev, udev);

	mutex_lock(&mhi_uci_drv_lock);
	mhi_uci_devs[minor] = udev;
	mutex_unlock(&mhi_uci_drv_lock);

	udev->dev = device_create(mhi_uci_class, &mhi_dev->dev,
				  MKDEV(MAJOR(mhi_uci_devt), minor),
				  udev, "%s", dev_name(&mhi_dev->dev));
	if (IS_ERR(udev->dev)) {
		int err = PTR_ERR(udev->dev);

		mutex_lock(&mhi_uci_drv_lock);
		mhi_uci_devs[minor] = NULL;
		mutex_unlock(&mhi_uci_drv_lock);
		ida_free(&mhi_uci_ida, minor);
		kref_put(&udev->ref, mhi_uci_dev_release);
		return err;
	}

	return 0;
}

static void mhi_uci_remove(struct mhi_device *mhi_dev)
{
	struct uci_dev *udev = dev_get_drvdata(&mhi_dev->dev);

	mutex_lock(&udev->lock);
	WRITE_ONCE(udev->enabled, false);
	if (udev->started) {
		udev->started = false;
		mhi_unprepare_from_transfer(udev->mhi_dev);
	}
	mutex_unlock(&udev->lock);

	wake_up_interruptible_all(&udev->rx_wq);
	wake_up_interruptible_all(&udev->tx_wq);

	device_destroy(mhi_uci_class, MKDEV(MAJOR(mhi_uci_devt), udev->minor));

	mutex_lock(&mhi_uci_drv_lock);
	mhi_uci_devs[udev->minor] = NULL;
	mutex_unlock(&mhi_uci_drv_lock);

	ida_free(&mhi_uci_ida, udev->minor);
	kref_put(&udev->ref, mhi_uci_dev_release);
}

static const struct mhi_device_id mhi_uci_match_table[] = {
	{ .chan = "SAHARA" },
	{ .chan = "EFS" },
	{},
};
MODULE_DEVICE_TABLE(mhi, mhi_uci_match_table);

static struct mhi_driver mhi_uci_driver = {
	.id_table = mhi_uci_match_table,
	.probe = mhi_uci_probe,
	.remove = mhi_uci_remove,
	.dl_xfer_cb = mhi_uci_dl_callback,
	.ul_xfer_cb = mhi_uci_ul_callback,
	.driver = {
		.name = "mhi_uci",
	},
};

static int __init mhi_uci_init(void)
{
	int ret;

	ret = alloc_chrdev_region(&mhi_uci_devt, 0, MHI_UCI_MAX_DEVICES,
				  "mhi_uci");
	if (ret)
		return ret;

	mhi_uci_class = class_create("mhi_uci");
	if (IS_ERR(mhi_uci_class)) {
		ret = PTR_ERR(mhi_uci_class);
		goto err_unreg_chrdev;
	}

	cdev_init(&mhi_uci_cdev, &mhi_uci_fops);
	mhi_uci_cdev.owner = THIS_MODULE;
	ret = cdev_add(&mhi_uci_cdev, mhi_uci_devt, MHI_UCI_MAX_DEVICES);
	if (ret)
		goto err_destroy_class;

	ret = mhi_driver_register(&mhi_uci_driver);
	if (ret)
		goto err_del_cdev;

	return 0;

err_del_cdev:
	cdev_del(&mhi_uci_cdev);
err_destroy_class:
	class_destroy(mhi_uci_class);
err_unreg_chrdev:
	unregister_chrdev_region(mhi_uci_devt, MHI_UCI_MAX_DEVICES);
	return ret;
}

static void __exit mhi_uci_exit(void)
{
	mhi_driver_unregister(&mhi_uci_driver);
	cdev_del(&mhi_uci_cdev);
	class_destroy(mhi_uci_class);
	unregister_chrdev_region(mhi_uci_devt, MHI_UCI_MAX_DEVICES);
}

module_init(mhi_uci_init);
module_exit(mhi_uci_exit);

MODULE_DESCRIPTION("MHI Userspace Client Interface Driver");
MODULE_LICENSE("GPL");
