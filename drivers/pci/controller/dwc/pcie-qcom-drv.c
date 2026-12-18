// SPDX-License-Identifier: GPL-2.0-only
/* Qualcomm PCIe DRV v1 transport for the r8q SDX55 on root complex 2. */
#include <linux/completion.h>
#include <linux/init.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/rpmsg.h>
#include <linux/spinlock.h>
#include <linux/unaligned.h>

#include "pcie-qcom-drv.h"

#define DRV_RC			2
#define DRV_ACK			0xa
#define DRV_CMD			0xc
#define DRV_ENABLE		0xc0000000
#define DRV_DISABLE		0xc0000001
#define DRV_NO_SEQ		0xffff
#define DRV_TIMEOUT_MS		250
#define DRV_L1SS_TIMEOUT_MS	100

struct drv_header {
	__le16 major;
	__le16 minor;
	__le16 id;
	__le16 seq;
	__le16 reply;
	__le16 size;
	__le32 rc;
	u8 reserved[8];
} __packed;

static DEFINE_MUTEX(drv_lock);
static DEFINE_SPINLOCK(ack_lock);
static DECLARE_COMPLETION(drv_ack);
static struct rpmsg_device *channel;
static u16 next_seq;
static u16 pending = DRV_NO_SEQ;
static int result;

bool qcom_drv_connected(void)
{
	return READ_ONCE(channel) != NULL;
}

static int drv_rx(struct rpmsg_device *rpdev, void *data, int len, void *priv, u32 src)
{
	unsigned long flags;

	while (len > 0) {
		const struct drv_header *hdr = data;
		u16 size;

		if (len < (int)sizeof(*hdr))
			return -EINVAL;
		size = le16_to_cpu(hdr->size);
		if (size > len - sizeof(*hdr))
			return -EINVAL;

		data += sizeof(*hdr);
		len -= sizeof(*hdr) + size;
		if (hdr->major == cpu_to_le16(1) && hdr->id == cpu_to_le16(DRV_ACK) &&
		    hdr->rc == cpu_to_le32(DRV_RC) &&
		    size == sizeof(__le32)) {
			spin_lock_irqsave(&ack_lock, flags);
			if (rpdev == READ_ONCE(channel) && pending != DRV_NO_SEQ &&
			    le16_to_cpu(hdr->reply) == pending) {
				result = get_unaligned_le32(data) ? -EREMOTEIO : 0;
				pending = DRV_NO_SEQ;
				complete(&drv_ack);
			}
			spin_unlock_irqrestore(&ack_lock, flags);
		}
		data += size;
	}
	return 0;
}

/* Keep the endpoint alive across send and the bounded ACK wait. */
int qcom_drv_command(bool enable)
{
	struct {
		struct drv_header hdr;
		__le32 payload[4];
	} msg = {
		.hdr.major = cpu_to_le16(1),
		.hdr.id = cpu_to_le16(DRV_CMD),
		.hdr.size = cpu_to_le16(sizeof(msg.payload)),
		.hdr.rc = cpu_to_le32(DRV_RC),
		.payload[0] = cpu_to_le32(enable ? DRV_ENABLE : DRV_DISABLE),
		.payload[1] = cpu_to_le32(DRV_RC),
		.payload[2] = cpu_to_le32(enable ? DRV_L1SS_TIMEOUT_MS : 0),
	};
	unsigned long flags;
	int ret;

	static_assert(sizeof(msg) == 40);
	guard(mutex)(&drv_lock);
	if (!channel)
		return -ENODEV;

	spin_lock_irqsave(&ack_lock, flags);
	reinit_completion(&drv_ack);
	pending = next_seq++;
	if (next_seq == DRV_NO_SEQ)
		next_seq = 0;
	msg.hdr.seq = cpu_to_le16(pending);
	result = -ETIMEDOUT;
	spin_unlock_irqrestore(&ack_lock, flags);

	ret = rpmsg_trysend(channel->ept, &msg, sizeof(msg));
	if (!ret)
		wait_for_completion_timeout(&drv_ack, msecs_to_jiffies(DRV_TIMEOUT_MS));

	spin_lock_irqsave(&ack_lock, flags);
	pending = DRV_NO_SEQ;
	if (!ret)
		ret = result;
	spin_unlock_irqrestore(&ack_lock, flags);

	return ret;
}

static int drv_probe(struct rpmsg_device *rpdev)
{
	guard(mutex)(&drv_lock);
	if (channel)
		return -EBUSY;
	WRITE_ONCE(channel, rpdev);
	return 0;
}

static void drv_remove(struct rpmsg_device *rpdev)
{
	guard(mutex)(&drv_lock);
	WRITE_ONCE(channel, NULL);
}

static const struct rpmsg_device_id drv_ids[] = {
	{ .name = "pcie_drv" },
	{}
};

static struct rpmsg_driver drv_driver = {
	.drv.name = "qcom-pcie-drv",
	.id_table = drv_ids,
	.probe = drv_probe,
	.remove = drv_remove,
	.callback = drv_rx,
};

static int __init qcom_drv_init(void)
{
	if (!of_machine_is_compatible("samsung,r8q"))
		return 0;

	return register_rpmsg_driver(&drv_driver);
}
device_initcall(qcom_drv_init);
