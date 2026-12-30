// SPDX-License-Identifier: GPL-2.0-only
/*
 * SLIMbus call audio interface of the Qualcomm QCA6390 Bluetooth chip
 *
 * The chip is only on the bus while Bluetooth is on, and a SLIMbus driver can
 * not bind to a device that does not answer. The sound card must not wait for
 * Bluetooth, so this is a platform driver that looks up the SLIMbus devices
 * when a stream starts.
 *
 * Based on the downstream btfm_slim driver:
 * Copyright (c) 2016-2021, The Linux Foundation. All rights reserved.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slimbus.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

/* Registers of the interface device */
#define BT_SLIM_REG(r)			(0x800 + (r))
#define BT_SLIM_RX_PORT_CFG(p)		BT_SLIM_REG(0x40 + (p))
#define BT_SLIM_TX_PORT_CFG(p)		BT_SLIM_REG(0x50 + (p))
#define BT_SLIM_TX_PORT_MULTI_CH(p)	BT_SLIM_REG(0x100 + 4 * (p))
#define BT_SLIM_RX_PORT_MULTI_CH(p)	BT_SLIM_REG(0x180 + 4 * (p))
#define BT_SLIM_TX_PORT_RECOVERY(p)	BT_SLIM_REG(0x1f0 + (p))

#define BT_SLIM_PORT_ENABLE		BIT(0)
#define BT_SLIM_PORT_WATERMARK(n)	((n) << 1)
#define BT_SLIM_RECOVER_UNDERRUN	BIT(0)
#define BT_SLIM_RECOVER_OVERRUN		BIT(1)

/* The receive ports are numbered after the 16 transmit ports on the bus */
#define BT_SLIM_SCO_PORT		0
#define BT_SLIM_RX_PORT_BASE		16

/* The chip drops messages while it sleeps */
#define BT_SLIM_WRITE_TRIES		5

/* The DSP lists the chip some time after the bus woke up */
#define BT_SLIM_ADDRESS_TRIES		20

enum {
	BT_SLIM_DAI_SCO_RX,
	BT_SLIM_DAI_SCO_TX,
	BT_SLIM_NUM_DAIS
};

struct bt_slim_stream {
	struct slim_stream_runtime *runtime;
	struct slim_stream_config config;
	unsigned int channel;
	bool running;
};

struct bt_slim {
	struct device *dev;
	/* Serializes the lookup of the devices, which both streams share */
	struct mutex lock;
	unsigned int users;
	struct device_node *np;
	struct device_node *ifc_np;
	struct slim_device *sdev;
	struct slim_device *ifdev;
	struct bt_slim_stream streams[BT_SLIM_NUM_DAIS];
};

/*
 * The controller does not report a write that the chip did not take, so read
 * the register back.
 */
static int bt_slim_write(struct bt_slim *bt, u32 reg, u8 val)
{
	int i, ret;

	for (i = 0; i < BT_SLIM_WRITE_TRIES; i++) {
		ret = slim_writeb(bt->ifdev, reg, val);
		if (!ret)
			ret = slim_readb(bt->ifdev, reg);
		if (ret == val)
			return 0;

		dev_dbg(bt->dev, "register %#x: wrote %#x, got %d\n", reg, val, ret);
		usleep_range(5000, 6000);
	}

	dev_err(bt->dev, "failed to write register %#x: %d\n", reg, ret);

	return ret < 0 ? ret : -EIO;
}

static struct slim_device *bt_slim_find(struct device_node *np)
{
	struct device *dev = bus_find_device_by_of_node(&slimbus_bus, np);

	return dev ? to_slim_device(dev) : NULL;
}

static void bt_slim_put_devices(struct bt_slim *bt)
{
	guard(mutex)(&bt->lock);

	if (--bt->users)
		return;

	put_device(&bt->ifdev->dev);
	put_device(&bt->sdev->dev);
}

static int bt_slim_get_devices(struct bt_slim *bt)
{
	guard(mutex)(&bt->lock);

	if (bt->users) {
		bt->users++;
		return 0;
	}

	bt->sdev = bt_slim_find(bt->np);
	if (!bt->sdev)
		return -ENODEV;

	bt->ifdev = bt_slim_find(bt->ifc_np);
	if (!bt->ifdev) {
		put_device(&bt->sdev->dev);
		return -ENODEV;
	}

	bt->users = 1;

	return 0;
}

/* The chip enumerates again after Bluetooth was off, so ask for its address */
static int bt_slim_update_address(struct slim_device *sdev)
{
	int i, ret;

	for (i = 0; i < BT_SLIM_ADDRESS_TRIES; i++) {
		sdev->is_laddr_valid = false;
		ret = slim_get_logical_addr(sdev);
		if (ret != -ENXIO)
			break;

		usleep_range(10000, 11000);
	}

	return ret;
}

static int bt_slim_port_enable(struct bt_slim *bt, int id)
{
	const unsigned int port = BT_SLIM_SCO_PORT;
	int ret;

	if (id == BT_SLIM_DAI_SCO_RX) {
		ret = bt_slim_write(bt, BT_SLIM_RX_PORT_MULTI_CH(port), BIT(port));
		if (ret)
			return ret;

		return bt_slim_write(bt, BT_SLIM_RX_PORT_CFG(port),
				     BT_SLIM_PORT_WATERMARK(0xb) |
				     BT_SLIM_PORT_ENABLE);
	}

	ret = bt_slim_write(bt, BT_SLIM_TX_PORT_MULTI_CH(port), BIT(port));
	if (ret)
		return ret;

	ret = bt_slim_write(bt, BT_SLIM_TX_PORT_RECOVERY(port),
			    BT_SLIM_RECOVER_UNDERRUN | BT_SLIM_RECOVER_OVERRUN);
	if (ret)
		return ret;

	return bt_slim_write(bt, BT_SLIM_TX_PORT_CFG(port),
			     BT_SLIM_PORT_WATERMARK(1) | BT_SLIM_PORT_ENABLE);
}

static void bt_slim_port_disable(struct bt_slim *bt, int id)
{
	/* A chip that is off or asleep has nothing left to disable */
	slim_writeb(bt->ifdev, id == BT_SLIM_DAI_SCO_RX ?
		    BT_SLIM_RX_PORT_CFG(BT_SLIM_SCO_PORT) :
		    BT_SLIM_TX_PORT_CFG(BT_SLIM_SCO_PORT), 0);
}

static void bt_slim_stop(struct bt_slim *bt, int id)
{
	struct bt_slim_stream *stream = &bt->streams[id];

	if (!stream->running)
		return;

	slim_stream_disable(stream->runtime);
	slim_stream_unprepare(stream->runtime);
	bt_slim_port_disable(bt, id);
	stream->running = false;
}

static int bt_slim_startup(struct snd_pcm_substream *substream,
			   struct snd_soc_dai *dai)
{
	struct bt_slim *bt = snd_soc_dai_get_drvdata(dai);
	struct bt_slim_stream *stream = &bt->streams[dai->id];

	int ret;

	ret = bt_slim_get_devices(bt);
	if (ret) {
		dev_err(dai->dev, "no SLIMbus device: %d\n", ret);
		return ret;
	}

	stream->runtime = slim_stream_allocate(bt->sdev, dai->name);
	if (IS_ERR(stream->runtime)) {
		ret = PTR_ERR(stream->runtime);
		stream->runtime = NULL;
		bt_slim_put_devices(bt);
	}

	return ret;
}

static void bt_slim_shutdown(struct snd_pcm_substream *substream,
			     struct snd_soc_dai *dai)
{
	struct bt_slim *bt = snd_soc_dai_get_drvdata(dai);
	struct bt_slim_stream *stream = &bt->streams[dai->id];

	bt_slim_stop(bt, dai->id);
	slim_stream_free(stream->runtime);
	stream->runtime = NULL;
	bt_slim_put_devices(bt);
}

static int bt_slim_hw_params(struct snd_pcm_substream *substream,
			     struct snd_pcm_hw_params *params,
			     struct snd_soc_dai *dai)
{
	struct bt_slim *bt = snd_soc_dai_get_drvdata(dai);
	struct bt_slim_stream *stream = &bt->streams[dai->id];
	struct slim_stream_config *config = &stream->config;

	config->rate = params_rate(params);
	config->bps = params_width(params);
	config->ch_count = 1;
	config->chs = &stream->channel;
	config->direction = substream->stream;
	config->port_mask = BIT(BT_SLIM_SCO_PORT);
	if (dai->id == BT_SLIM_DAI_SCO_RX)
		config->port_mask <<= BT_SLIM_RX_PORT_BASE;

	return 0;
}

static int bt_slim_prepare(struct snd_pcm_substream *substream,
			   struct snd_soc_dai *dai)
{
	struct bt_slim *bt = snd_soc_dai_get_drvdata(dai);
	struct bt_slim_stream *stream = &bt->streams[dai->id];
	int ret;

	if (stream->running)
		return 0;

	ret = bt_slim_update_address(bt->sdev);
	if (!ret)
		ret = bt_slim_update_address(bt->ifdev);
	if (ret) {
		dev_err(dai->dev, "Bluetooth is not on the bus: %d\n", ret);
		return ret;
	}

	ret = bt_slim_port_enable(bt, dai->id);
	if (ret)
		return ret;

	ret = slim_stream_prepare(stream->runtime, &stream->config);
	if (ret)
		goto err_port;

	ret = slim_stream_enable(stream->runtime);
	if (ret)
		goto err_unprepare;

	stream->running = true;

	return 0;

err_unprepare:
	slim_stream_unprepare(stream->runtime);
err_port:
	bt_slim_port_disable(bt, dai->id);
	dev_err(dai->dev, "failed to start the stream: %d\n", ret);

	return ret;
}

static int bt_slim_set_channel_map(struct snd_soc_dai *dai,
				   unsigned int tx_num, const unsigned int *tx_slot,
				   unsigned int rx_num, const unsigned int *rx_slot)
{
	struct bt_slim *bt = snd_soc_dai_get_drvdata(dai);

	if (dai->id == BT_SLIM_DAI_SCO_RX) {
		if (rx_num != 1 || !rx_slot)
			return -EINVAL;
		bt->streams[dai->id].channel = rx_slot[0];
	} else {
		if (tx_num != 1 || !tx_slot)
			return -EINVAL;
		bt->streams[dai->id].channel = tx_slot[0];
	}

	return 0;
}

static const struct snd_soc_dai_ops bt_slim_dai_ops = {
	.startup = bt_slim_startup,
	.shutdown = bt_slim_shutdown,
	.hw_params = bt_slim_hw_params,
	.prepare = bt_slim_prepare,
	.set_channel_map = bt_slim_set_channel_map,
};

static struct snd_soc_dai_driver bt_slim_dais[] = {
	{
		.name = "qca6390-sco-rx",
		.id = BT_SLIM_DAI_SCO_RX,
		.playback = {
			.stream_name = "BT SCO Playback",
			.rates = SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000,
			.formats = SNDRV_PCM_FMTBIT_S16_LE,
			.channels_min = 1,
			.channels_max = 1,
		},
		.ops = &bt_slim_dai_ops,
	}, {
		.name = "qca6390-sco-tx",
		.id = BT_SLIM_DAI_SCO_TX,
		.capture = {
			.stream_name = "BT SCO Capture",
			.rates = SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000,
			.formats = SNDRV_PCM_FMTBIT_S16_LE,
			.channels_min = 1,
			.channels_max = 1,
		},
		.ops = &bt_slim_dai_ops,
	},
};

static const struct snd_soc_dapm_widget bt_slim_widgets[] = {
	SND_SOC_DAPM_OUTPUT("BT_SCO_RX"),
	SND_SOC_DAPM_INPUT("BT_SCO_TX"),
};

static const struct snd_soc_dapm_route bt_slim_routes[] = {
	{ "BT_SCO_RX", NULL, "BT SCO Playback" },
	{ "BT SCO Capture", NULL, "BT_SCO_TX" },
};

static const struct snd_soc_component_driver bt_slim_component = {
	.name = "qca6390-slim",
	.dapm_widgets = bt_slim_widgets,
	.num_dapm_widgets = ARRAY_SIZE(bt_slim_widgets),
	.dapm_routes = bt_slim_routes,
	.num_dapm_routes = ARRAY_SIZE(bt_slim_routes),
	.endianness = 1,
};

static void bt_slim_put_node(void *np)
{
	of_node_put(np);
}

static int bt_slim_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct bt_slim *bt;
	int ret;

	bt = devm_kzalloc_obj(dev, *bt);
	if (!bt)
		return -ENOMEM;

	bt->dev = dev;
	ret = devm_mutex_init(dev, &bt->lock);
	if (ret)
		return ret;

	bt->np = of_parse_phandle(dev->of_node, "qcom,slim-dev", 0);
	ret = devm_add_action_or_reset(dev, bt_slim_put_node, bt->np);
	if (ret)
		return ret;

	bt->ifc_np = of_parse_phandle(dev->of_node, "qcom,slim-ifc-dev", 0);
	ret = devm_add_action_or_reset(dev, bt_slim_put_node, bt->ifc_np);
	if (ret)
		return ret;

	if (!bt->np || !bt->ifc_np)
		return dev_err_probe(dev, -EINVAL, "missing SLIMbus device\n");

	platform_set_drvdata(pdev, bt);

	return devm_snd_soc_register_component(dev, &bt_slim_component,
					       bt_slim_dais,
					       ARRAY_SIZE(bt_slim_dais));
}

static const struct of_device_id bt_slim_of_match[] = {
	{ .compatible = "qcom,qca6390-bt-codec" },
	{}
};
MODULE_DEVICE_TABLE(of, bt_slim_of_match);

static struct platform_driver bt_slim_driver = {
	.driver = {
		.name = "qca6390-slim",
		.of_match_table = bt_slim_of_match,
	},
	.probe = bt_slim_probe,
};
module_platform_driver(bt_slim_driver);

MODULE_DESCRIPTION("QCA6390 Bluetooth SLIMbus call audio driver");
MODULE_LICENSE("GPL");
