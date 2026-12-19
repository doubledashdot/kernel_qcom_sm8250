// SPDX-License-Identifier: GPL-2.0
#include <linux/completion.h>
#include <linux/dma-mapping.h>
#include <linux/gfp.h>
#include <linux/mm.h>
#include <linux/mhi.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/scatterlist.h>
#include <linux/workqueue.h>
#include "q6voice-mhi.h"

#define VSS_SET_MAILBOX_CONFIG	0x0001333b
#define VOICE_PORT		0x103
#define VOICE_SIZE		SZ_128K

struct voice_mailbox_cmd {
	struct apr_hdr hdr;
	u64 adsp;
	u64 modem;
	u32 size;
} __packed;

static DEFINE_MUTEX(voice_lock);
static DEFINE_SPINLOCK(reply_lock);
static DECLARE_COMPLETION(reply);
static u32 token;
static int status;
static struct mhi_device *modem;
static struct device *owner;
static struct sg_table table;
static dma_addr_t dsp_addr;
static void *mailbox;
static bool mapped;
static bool configured;
static bool voted;
static void voice_configure_work_fn(struct work_struct *work);
static DECLARE_DELAYED_WORK(voice_configure_work, voice_configure_work_fn);

bool q6voice_mhi_response(const struct apr_resp_pkt *pkt)
{
	const struct aprv2_ibasic_rsp_result_t *result = pkt->payload;
	unsigned long flags;

	if (pkt->hdr.dest_port != VOICE_PORT)
		return false;
	if (pkt->hdr.opcode != APR_BASIC_RSP_RESULT ||
	    pkt->payload_size < sizeof(*result) || result->opcode != VSS_SET_MAILBOX_CONFIG)
		return true;

	spin_lock_irqsave(&reply_lock, flags);
	if (pkt->hdr.token == token) {
		status = result->status ? -EIO : 0;
		complete(&reply);
	}
	spin_unlock_irqrestore(&reply_lock, flags);
	return true;
}
EXPORT_SYMBOL_GPL(q6voice_mhi_response);

static void voice_unmap(void)
{
	if (voted)
		mhi_device_put(modem);
	if (mapped)
		dma_unmap_sgtable(modem->mhi_cntrl->cntrl_dev, &table, DMA_BIDIRECTIONAL, 0);
	voted = false;
	mapped = false;
	configured = false;
}

static void voice_release(void *data)
{
	cancel_delayed_work_sync(&voice_configure_work);
	mutex_lock(&voice_lock);
	voice_unmap();
	sg_free_table(&table);
	dma_free_attrs(owner, VOICE_SIZE, mailbox, dsp_addr, DMA_ATTR_FORCE_CONTIGUOUS);
	owner = NULL;
	mutex_unlock(&voice_lock);
}

static int voice_alloc(struct device *dev)
{
	struct page *dummy;
	int ret;

	/* Dummy at top IOVA: a 4 GiB end overflows into SMMU-context bits. */
	dummy = alloc_page(GFP_KERNEL);
	if (dummy)
		dma_map_resource(dev, page_to_phys(dummy), PAGE_SIZE,
				 DMA_BIDIRECTIONAL, 0);

	mailbox = dma_alloc_attrs(dev, VOICE_SIZE, &dsp_addr, GFP_KERNEL,
				  DMA_ATTR_FORCE_CONTIGUOUS);
	if (!mailbox)
		return -ENOMEM;

	ret = dma_get_sgtable_attrs(dev, &table, mailbox, dsp_addr, VOICE_SIZE,
				    DMA_ATTR_FORCE_CONTIGUOUS);
	if (ret)
		goto free_dma;
	ret = devm_add_action(dev, voice_release, dev);
	if (!ret) {
		owner = dev;
		return 0;
	}

	sg_free_table(&table);
free_dma:
	dma_free_attrs(dev, VOICE_SIZE, mailbox, dsp_addr, DMA_ATTR_FORCE_CONTIGUOUS);
	return ret;
}

static int voice_configure(struct device *dev)
{
	struct device *pci = modem->mhi_cntrl->cntrl_dev;
	struct voice_mailbox_cmd cmd = {};
	struct of_phandle_args args;
	unsigned long flags;
	int ret;

	ret = of_parse_phandle_with_args(dev->of_node, "iommus", "#iommu-cells", 0, &args);
	if (ret)
		return ret;
	of_node_put(args.np);
	if (!args.args_count || upper_32_bits(dsp_addr))
		return -EINVAL;

	if (!mapped) {
		ret = dma_map_sgtable(pci, &table, DMA_BIDIRECTIONAL, 0);
		if (ret)
			return ret;
		mapped = true;
	}
	if (table.nents != 1 || sg_dma_len(table.sgl) < VOICE_SIZE)
		return -ERANGE;

	cmd.hdr.hdr_field = APR_HDR_FIELD(APR_MSG_TYPE_SEQ_CMD,
					  APR_HDR_LEN(APR_HDR_SIZE), APR_PKT_VER);
	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.src_port = VOICE_PORT;
	cmd.hdr.opcode = VSS_SET_MAILBOX_CONFIG;
	cmd.adsp = dsp_addr | ((u64)(args.args[0] & 0xf) << 32);
	cmd.modem = sg_dma_address(table.sgl);
	cmd.size = VOICE_SIZE;

	spin_lock_irqsave(&reply_lock, flags);
	reinit_completion(&reply);
	cmd.hdr.token = ++token;
	spin_unlock_irqrestore(&reply_lock, flags);
	ret = apr_send_pkt(to_apr_device(dev->parent), (struct apr_pkt *)&cmd);
	if (ret < 0)
		return ret;
	if (!wait_for_completion_timeout(&reply, msecs_to_jiffies(500)))
		return -ETIMEDOUT;

	return status;
}

/* Modem asks ADSP for mailbox at call start; retry until both are up. */
static void voice_configure_work_fn(struct work_struct *work)
{
	int ret = 0;

	mutex_lock(&voice_lock);
	if (modem && owner && !configured) {
		ret = voice_configure(owner);
		if (!ret)
			configured = true;
	}
	mutex_unlock(&voice_lock);

	if (ret)
		schedule_delayed_work(&voice_configure_work, HZ);
}

int q6voice_mhi_register(struct device *dev)
{
	int ret = 0;

	if (!of_property_read_bool(dev->of_node, "qcom,voice-mhi"))
		return 0;

	mutex_lock(&voice_lock);
	if (!owner) {
		ret = voice_alloc(dev);
		if (!ret)
			schedule_delayed_work(&voice_configure_work, 0);
	}
	mutex_unlock(&voice_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(q6voice_mhi_register);

int q6voice_mhi_get(struct device *dev)
{
	int ret = 0;

	if (!of_property_read_bool(dev->of_node, "qcom,voice-mhi"))
		return 0;

	mutex_lock(&voice_lock);
	if (!modem) {
		ret = -ENODEV;
		goto out;
	}
	if (voted || (owner && owner != dev)) {
		ret = -EBUSY;
		goto out;
	}
	if (!owner) {
		ret = voice_alloc(dev);
		if (ret)
			goto out;
	}

	ret = mhi_device_get_sync(modem);
	if (ret)
		goto out;
	if (!configured) {
		ret = voice_configure(dev);
		if (ret) {
			mhi_device_put(modem);
			goto out;
		}
		configured = true;
	}
	voted = true;
out:
	mutex_unlock(&voice_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(q6voice_mhi_get);

void q6voice_mhi_put(struct device *dev)
{
	mutex_lock(&voice_lock);
	if (voted && dev == owner) {
		mhi_device_put(modem);
		voted = false;
	}
	mutex_unlock(&voice_lock);
}
EXPORT_SYMBOL_GPL(q6voice_mhi_put);

static int voice_probe(struct mhi_device *mdev, const struct mhi_device_id *id)
{
	guard(mutex)(&voice_lock);
	if (modem)
		return -EBUSY;
	modem = mdev;
	if (owner && !configured)
		schedule_delayed_work(&voice_configure_work, 0);
	return 0;
}

static void voice_remove(struct mhi_device *mdev)
{
	guard(mutex)(&voice_lock);
	voice_unmap();
	modem = NULL;
}

static const struct mhi_device_id voice_ids[] = {
	{ .chan = "AUDIO_VOICE_0" },
	{}
};
MODULE_DEVICE_TABLE(mhi, voice_ids);

static struct mhi_driver voice_driver = {
	.id_table = voice_ids,
	.probe = voice_probe,
	.remove = voice_remove,
	.driver.name = "q6voice-mhi",
};
module_mhi_driver(voice_driver);

MODULE_DESCRIPTION("QDSP6 voice mailbox for external MHI modems");
MODULE_LICENSE("GPL");
