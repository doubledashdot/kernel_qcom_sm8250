// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2018-2020, The Linux Foundation. All rights reserved.
 */

#include <linux/mhi.h>
#include <linux/module.h>
#include <linux/pci.h>
#include <linux/skbuff.h>
#include <net/sock.h>

#include "qrtr.h"

struct qrtr_mhi_dev {
	struct qrtr_endpoint ep;
	struct mhi_device *mhi_dev;
	struct device *dev;
	bool channels_retained;
};

#define PCI_DEVICE_ID_QCOM_SDX55	0x0306

/*
 * The SDX55 greets the host on its own. If it handles our HELLO before it has
 * sent its own, it stops announcing its services to us.
 */
static bool qcom_mhi_qrtr_remote_hello_first(struct mhi_device *mhi_dev)
{
	struct device *cntrl_dev = mhi_dev->mhi_cntrl->cntrl_dev;

	return dev_is_pci(cntrl_dev) &&
	       to_pci_dev(cntrl_dev)->vendor == PCI_VENDOR_ID_QCOM &&
	       to_pci_dev(cntrl_dev)->device == PCI_DEVICE_ID_QCOM_SDX55;
}

/* From MHI to QRTR */
static void qcom_mhi_qrtr_dl_callback(struct mhi_device *mhi_dev,
				      struct mhi_result *mhi_res)
{
	struct qrtr_mhi_dev *qdev = dev_get_drvdata(&mhi_dev->dev);
	int rc;

	if (!qdev || (mhi_res->transaction_status && mhi_res->transaction_status != -ENOTCONN))
		return;

	/* Channel got reset. So just free the buffer */
	if (mhi_res->transaction_status == -ENOTCONN) {
		devm_kfree(&mhi_dev->dev, mhi_res->buf_addr);
		return;
	}

	rc = qrtr_endpoint_post(&qdev->ep, mhi_res->buf_addr,
				mhi_res->bytes_xferd);
	if (rc == -EINVAL)
		dev_err(qdev->dev, "invalid ipcrouter packet\n");

	/* Done with the buffer, now recycle it for future use */
	rc = mhi_queue_buf(mhi_dev, DMA_FROM_DEVICE, mhi_res->buf_addr,
			   mhi_dev->mhi_cntrl->buffer_len, MHI_EOT);
	if (rc)
		dev_err(&mhi_dev->dev, "Failed to recycle the buffer: %d\n", rc);
}

/* From QRTR to MHI */
static void qcom_mhi_qrtr_ul_callback(struct mhi_device *mhi_dev,
				      struct mhi_result *mhi_res)
{
	struct sk_buff *skb = mhi_res->buf_addr;

	if (skb->sk)
		sock_put(skb->sk);
	consume_skb(skb);
}

/* Send data over MHI */
static int qcom_mhi_qrtr_send(struct qrtr_endpoint *ep, struct sk_buff *skb)
{
	struct qrtr_mhi_dev *qdev = container_of(ep, struct qrtr_mhi_dev, ep);
	int rc;

	if (skb->sk)
		sock_hold(skb->sk);

	rc = skb_linearize(skb);
	if (rc)
		goto free_skb;

	rc = mhi_queue_skb(qdev->mhi_dev, DMA_TO_DEVICE, skb, skb->len,
			   MHI_EOT);
	if (rc)
		goto free_skb;

	return rc;

free_skb:
	if (skb->sk)
		sock_put(skb->sk);
	kfree_skb(skb);

	return rc;
}

static int qcom_mhi_qrtr_queue_dl_buffers(struct mhi_device *mhi_dev)
{
	u32 free_desc;
	void *buf;
	int ret;

	free_desc = mhi_get_free_desc_count(mhi_dev, DMA_FROM_DEVICE);
	while (free_desc--) {
		buf = devm_kmalloc(&mhi_dev->dev, mhi_dev->mhi_cntrl->buffer_len, GFP_KERNEL);
		if (!buf)
			return -ENOMEM;

		ret = mhi_queue_buf(mhi_dev, DMA_FROM_DEVICE, buf, mhi_dev->mhi_cntrl->buffer_len,
				    MHI_EOT);
		if (ret) {
			dev_err(&mhi_dev->dev, "Failed to queue buffer: %d\n", ret);
			return ret;
		}
	}

	return 0;
}

static int qcom_mhi_qrtr_probe(struct mhi_device *mhi_dev,
			       const struct mhi_device_id *id)
{
	struct qrtr_mhi_dev *qdev;
	int rc;

	qdev = devm_kzalloc_obj(&mhi_dev->dev, *qdev);
	if (!qdev)
		return -ENOMEM;

	qdev->mhi_dev = mhi_dev;
	qdev->dev = &mhi_dev->dev;
	qdev->ep.xmit = qcom_mhi_qrtr_send;
	qdev->ep.net_id = 1;
	qdev->ep.remote_hello_first = qcom_mhi_qrtr_remote_hello_first(mhi_dev);

	dev_set_drvdata(&mhi_dev->dev, qdev);

	/* start channels */
	rc = mhi_prepare_for_transfer(mhi_dev);
	if (rc)
		return rc;

	rc = qrtr_endpoint_register(&qdev->ep, QRTR_EP_NID_AUTO);
	if (rc)
		goto err_unprepare;

	rc = qcom_mhi_qrtr_queue_dl_buffers(mhi_dev);
	if (rc)
		goto err_unregister;

	dev_dbg(qdev->dev, "Qualcomm MHI QRTR driver probed\n");

	return 0;

err_unregister:
	qrtr_endpoint_unregister(&qdev->ep);
err_unprepare:
	mhi_unprepare_from_transfer(mhi_dev);

	return rc;
}

static void qcom_mhi_qrtr_remove(struct mhi_device *mhi_dev)
{
	struct qrtr_mhi_dev *qdev = dev_get_drvdata(&mhi_dev->dev);

	qrtr_endpoint_unregister(&qdev->ep);
	mhi_unprepare_from_transfer(mhi_dev);
	dev_set_drvdata(&mhi_dev->dev, NULL);
}

static const struct mhi_device_id qcom_mhi_qrtr_id_table[] = {
	{ .chan = "IPCR" },
	{}
};
MODULE_DEVICE_TABLE(mhi, qcom_mhi_qrtr_id_table);

static int __maybe_unused qcom_mhi_qrtr_pm_suspend_late(struct device *dev)
{
	struct mhi_device *mhi_dev = container_of(dev, struct mhi_device, dev);
	struct qrtr_mhi_dev *qdev = dev_get_drvdata(dev);
	enum mhi_state state;

	/*
	 * Controllers with no_m3 keep the device in M0 while transitioning
	 * the host to MHI_PM_M3 (and may disable PCI MMIO in suspend), so
	 * reading MHISTATUS or resetting channels here would time out.
	 */
	if (mhi_dev->mhi_cntrl->no_m3)
		return 0;

	/*
	 * Fast suspend leaves MHISTATUS in M0 or M2, but the host cannot
	 * process channel commands until after our early resume callback.
	 * Remember the decision across a failed or aborted handoff too.
	 */
	if (mhi_pm_is_fast_suspended(mhi_dev->mhi_cntrl)) {
		qdev->channels_retained = true;
		return 0;
	}

	state = mhi_get_mhi_state(mhi_dev->mhi_cntrl);
	qdev->channels_retained = state == MHI_STATE_M3;

	/*
	 * If the device is in suspend state, then no need for the
	 * client driver to unprepare the channels.
	 */
	if (state == MHI_STATE_M3)
		return 0;

	mhi_unprepare_from_transfer(mhi_dev);

	return 0;
}

static int __maybe_unused qcom_mhi_qrtr_pm_resume_early(struct device *dev)
{
	struct mhi_device *mhi_dev = container_of(dev, struct mhi_device, dev);
	struct qrtr_mhi_dev *qdev = dev_get_drvdata(dev);
	enum mhi_state state;
	int rc;

	if (mhi_dev->mhi_cntrl->no_m3)
		return 0;

	/*
	 * Link loss or PERST# can invalidate MHISTATUS before resume.
	 * Don't prepare channels we left running in suspend_late().
	 */
	if (qdev->channels_retained) {
		qdev->channels_retained = false;
		return 0;
	}

	state = mhi_get_mhi_state(mhi_dev->mhi_cntrl);
	/*
	 * If the device is in suspend state, we won't unprepare channels
	 * in suspend callback, therefore no need to prepare channels when
	 * resume.
	 */
	if (state == MHI_STATE_M3)
		return 0;

	rc = mhi_prepare_for_transfer(mhi_dev);
	if (rc) {
		dev_err(dev, "failed to prepare for autoqueue transfer %d\n", rc);
		return rc;
	}

	rc = qcom_mhi_qrtr_queue_dl_buffers(mhi_dev);
	if (rc)
		return rc;

	qrtr_endpoint_hello(&qdev->ep);

	return 0;
}

static const struct dev_pm_ops qcom_mhi_qrtr_pm_ops = {
	SET_LATE_SYSTEM_SLEEP_PM_OPS(qcom_mhi_qrtr_pm_suspend_late,
				     qcom_mhi_qrtr_pm_resume_early)
};

static struct mhi_driver qcom_mhi_qrtr_driver = {
	.probe = qcom_mhi_qrtr_probe,
	.remove = qcom_mhi_qrtr_remove,
	.dl_xfer_cb = qcom_mhi_qrtr_dl_callback,
	.ul_xfer_cb = qcom_mhi_qrtr_ul_callback,
	.id_table = qcom_mhi_qrtr_id_table,
	.driver = {
		.name = "qcom_mhi_qrtr",
		.pm = &qcom_mhi_qrtr_pm_ops,
	},
};

module_mhi_driver(qcom_mhi_qrtr_driver);

MODULE_AUTHOR("Chris Lew <clew@codeaurora.org>");
MODULE_AUTHOR("Manivannan Sadhasivam <manivannan.sadhasivam@linaro.org>");
MODULE_DESCRIPTION("Qualcomm IPC-Router MHI interface driver");
MODULE_LICENSE("GPL v2");
