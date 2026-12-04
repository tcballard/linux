// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple S5L8960X/T7000 H6ISP camera subsystem driver (Phase 1: firmware boot,
 * IPC ring transport, shared memory allocator, and sensor detection).
 */

#include <linux/atomic.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>

#define H6ISP_DRV_NAME			"apple-h6isp"
#define H6ISP_FW_NAME			"apple/h6isp-t7000.bin"

/* MMIO register offsets */
#define H6ISP_REG_BUS_CFG0		0x000018
#define H6ISP_REG_BUS_CFG1		0x00001c
#define H6ISP_REG_BUS_CFG2		0x000020
#define H6ISP_REG_POWER_CTRL		0x020080
#define H6ISP_REG_FABRIC_CFG		0x021004
#define H6ISP_REG_IRQ_STATUS		0x040100
#define H6ISP_REG_IRQ_ENABLE		0x040104
#define H6ISP_REG_VERSION		0x0a0000
#define H6ISP_REG_GP0			0x0c0100
#define H6ISP_REG_GP1			0x0c0104
#define H6ISP_REG_GP2			0x0c0108
#define H6ISP_REG_GP3			0x0c010c
#define H6ISP_REG_GP7			0x0c011c
#define H6ISP_REG_DOORBELL		0x0c0500
#define H6ISP_REG_IRQ_ACK		0x0c050c
#define H6ISP_REG_FW_IOVA		0x100008
#define H6ISP_REG_CPU_CFG0		0x10000c
#define H6ISP_REG_CPU_CFG1		0x100010
#define H6ISP_REG_CPU_CFG2		0x100014
#define H6ISP_REG_CPU_CFG3		0x100018
#define H6ISP_REG_CPU_CFG4		0x10001c
#define H6ISP_REG_CPU_CFG5		0x100020
#define H6ISP_REG_CPU_RESET		0x100028
#define H6ISP_REG_CPU_V5_CFG3		0x100030
#define H6ISP_REG_CPU_V5_CFG4		0x10003c
#define H6ISP_REG_CPU_V5_CFG5		0x100040
#define H6ISP_REG_CPU_V5_RESET		0x100044
#define H6ISP_REG_CPU_V5_FABRIC		0x10080c

/* Handshake constants */
#define H6ISP_WAKE_SIGNAL		0x08042006U
#define H6ISP_BOOT_ACK			0xf7fbdff9U
#define H6ISP_APERTURE_SIZE		0x10000000U

/* Arena layout (single DART-mapped 24 MiB region so all offsets >= fw_iova) */
#define H6ISP_ARENA_SIZE		(24 * SZ_1M)
#define H6ISP_FW_MAX_SIZE		(4 * SZ_1M)
#define H6ISP_BOOT_ARGS_OFF		0x00400000U
#define H6ISP_CMD_BUF_OFF		0x00410000U
#define H6ISP_CMD_BUF_SIZE		0x00010000U
#define H6ISP_IPC_QUEUE_OFF		0x00420000U
#define H6ISP_IPC_QUEUE_MAX		0x000e0000U
#define H6ISP_POOL_START_OFF		0x00500000U

/* IPC protocol constants */
#define H6ISP_MAX_CHANNELS		32
#define H6ISP_MAX_IRQS			4
#define H6ISP_CHAN_DESC_SIZE		256
#define H6ISP_RING_ENTRY_SIZE		64
#define H6ISP_CHAN_TYPE_H2T		0
#define H6ISP_CHAN_TYPE_T2H		1

/* CISP command opcodes */
#define CISP_CMD_START			0x0000
#define CISP_CMD_STOP			0x0001
#define CISP_CMD_PRINT_ENABLE		0x0004
#define CISP_CMD_POWER_DOWN		0x0010
#define CISP_CMD_CH_INFO_GET		0x010d

struct h6isp_boot_args {
	__le32 fw_iova;			/* +0x00 */
	__le32 ipc_queue_off;		/* +0x04 */
	__le32 fw_buf_size;		/* +0x08 */
	__le32 remaining_aperture;	/* +0x0c */
	__le32 heap_off;		/* +0x10 */
	__le32 heap_size;		/* +0x14 */
	__le32 shared_buf_size;		/* +0x18 */
	__le32 reserved0[8];		/* +0x1c..0x38 */
	__le32 unk_3c;			/* +0x3c = 0x0c */
	__le32 sensor_type;		/* +0x40 */
	__le32 reserved1[12];		/* +0x44..0x70 */
} __packed;

struct h6isp_chan_desc {
	char name[64];			/* +0x00 */
	__le32 type;			/* +0x40 (0=H2T, 1=T2H) */
	__le32 src;			/* +0x44 (IRQ/doorbell bit 0..3) */
	__le32 size;			/* +0x48 (ring entry count) */
	__le32 ring_off;		/* +0x4c (offset relative to fw_iova) */
	u8 reserved[176];		/* +0x50..0xff */
} __packed;

struct h6isp_ring_entry {
	__le32 arg0;
	__le32 arg1;
	__le32 arg2;
	u8 reserved[H6ISP_RING_ENTRY_SIZE - 12];
} __packed;

struct h6isp_channel {
	char name[64];
	u32 type;
	u32 is_h2t; /* 1 for H2T (desc->type == 0), 0 for T2H */
	u32 src;
	u32 size;
	u32 ring_off;
	struct h6isp_ring_entry *ring;
	int read_idx;
	int write_idx;
	spinlock_t lock;
};

struct h6isp_alloc_block {
	struct list_head node;
	u32 off;
	u32 size;
};

struct h6isp_dev {
	struct device *dev;
	void __iomem *mmio;
	int irqs[H6ISP_MAX_IRQS];
	int num_irqs;

	/* Power domains */
	struct device *pd_isp;
	struct device *pd_sens0;
	struct device *pd_sens1;
	struct device_link *dl_isp;
	struct device_link *dl_sens0;
	struct device_link *dl_sens1;

	/* GPIOs */
	struct gpio_desc *gpio_avdd;
	struct gpio_desc *gpio_s0_shut;
	struct gpio_desc *gpio_s0_clk;
	struct gpio_desc *gpio_s1_shut;
	struct gpio_desc *gpio_s1_clk;
	struct gpio_desc *gpio_torch;

	u32 sensor_type;
	u32 isp_version;

	/* State lock */
	struct mutex lock;
	bool running;

	/* Single DART-mapped arena */
	void *arena_cpu;
	dma_addr_t arena_iova;
	size_t arena_size;
	u32 pool_cursor;
	struct list_head allocs;
	u64 shared_alloc_count;
	u64 shared_free_count;

	/* IPC channels */
	u32 num_channels;
	struct h6isp_channel chans[H6ISP_MAX_CHANNELS];
	struct h6isp_channel *ch_io;
	struct h6isp_channel *ch_io_t2h;
	struct h6isp_channel *ch_debug;
	struct h6isp_channel *ch_terminal;
	struct h6isp_channel *ch_sharedmalloc;
	struct h6isp_channel *ch_buf_h2t;
	struct h6isp_channel *ch_buf_t2h;

	/* Command completion */
	struct mutex cmd_lock;
	struct completion cmd_done;
	u32 cmd_resp_arg0;
	u32 cmd_resp_arg1;
	u32 cmd_resp_arg2;

	/* IRQ tracking */
	atomic_t irq_pending;
	atomic64_t irq_count;

	/* Sensor detection cache */
	bool sensor_probed[2];
	u32 sensor_detected[2];
};

static inline void h6isp_ring_doorbell(struct h6isp_dev *isp, u32 src)
{
	writel(BIT(src & 0x3), isp->mmio + H6ISP_REG_DOORBELL);
}

static int h6isp_ring_push(struct h6isp_dev *isp, struct h6isp_channel *ch,
			   u32 arg0, u32 arg1, u32 arg2)
{
	struct h6isp_ring_entry *entry;
	unsigned long flags;
	int r, w, next_w;

	if (!ch || !ch->ring || !ch->size)
		return -EINVAL;

	spin_lock_irqsave(&ch->lock, flags);
	w = ch->write_idx;
	if (w < 0) {
		spin_unlock_irqrestore(&ch->lock, flags);
		return -ENOSPC;
	}

	entry = &ch->ring[w];
	entry->arg1 = cpu_to_le32(arg1);
	entry->arg2 = cpu_to_le32(arg2);
	dma_wmb();
	entry->arg0 = cpu_to_le32((arg0 & ~3U) | ((ch->is_h2t & 1U) ^ 1U));
	dma_wmb();

	r = ch->read_idx;
	if (r < 0) {
		ch->read_idx = w;
		r = w;
	}

	next_w = (w + 1 == ch->size) ? 0 : (w + 1);
	ch->write_idx = (next_w == r) ? -1 : next_w;
	spin_unlock_irqrestore(&ch->lock, flags);

	h6isp_ring_doorbell(isp, ch->src);
	return 0;
}

static int h6isp_ring_pop(struct h6isp_channel *ch, u32 *arg0, u32 *arg1, u32 *arg2)
{
	struct h6isp_ring_entry *entry;
	unsigned long flags;
	u32 raw0;
	int r, w, next_r;

	if (!ch || !ch->ring || !ch->size)
		return -EINVAL;

	spin_lock_irqsave(&ch->lock, flags);
	r = ch->read_idx;
	if (r < 0) {
		spin_unlock_irqrestore(&ch->lock, flags);
		return -EAGAIN;
	}

	entry = &ch->ring[r];
	dma_rmb();
	raw0 = le32_to_cpu(entry->arg0);
	if (((raw0 ^ ch->is_h2t) & 1U) != 0) {
		spin_unlock_irqrestore(&ch->lock, flags);
		return -EAGAIN;
	}

	*arg0 = raw0 & ~3U;
	*arg1 = le32_to_cpu(entry->arg1);
	*arg2 = le32_to_cpu(entry->arg2);

	w = ch->write_idx;
	if (w < 0) {
		ch->write_idx = r;
		w = r;
	}

	next_r = (r + 1 == ch->size) ? 0 : (r + 1);
	ch->read_idx = (next_r == w) ? -1 : next_r;
	spin_unlock_irqrestore(&ch->lock, flags);
	return 0;
}

static u32 h6isp_pool_alloc(struct h6isp_dev *isp, u32 size)
{
	struct h6isp_alloc_block *blk;
	u32 aligned = ALIGN(max_t(u32, size, SZ_4K), SZ_4K);
	u32 off;

	if (isp->pool_cursor + aligned > isp->arena_size) {
		dev_err(isp->dev, "arena OOM: requested %u bytes (cursor 0x%x / 0x%zx)\n",
			aligned, isp->pool_cursor, isp->arena_size);
		return 0;
	}

	blk = kzalloc(sizeof(*blk), GFP_KERNEL);
	if (!blk)
		return 0;

	off = isp->pool_cursor;
	isp->pool_cursor += aligned;
	blk->off = off;
	blk->size = aligned;
	list_add_tail(&blk->node, &isp->allocs);
	memset(isp->arena_cpu + off, 0, aligned);
	return off;
}

static void h6isp_pool_free(struct h6isp_dev *isp, u32 off)
{
	struct h6isp_alloc_block *blk, *tmp;

	list_for_each_entry_safe(blk, tmp, &isp->allocs, node) {
		if (blk->off == off) {
			list_del(&blk->node);
			kfree(blk);
			return;
		}
	}
}

static void h6isp_pool_reset(struct h6isp_dev *isp)
{
	struct h6isp_alloc_block *blk, *tmp;

	list_for_each_entry_safe(blk, tmp, &isp->allocs, node) {
		list_del(&blk->node);
		kfree(blk);
	}
	isp->pool_cursor = H6ISP_POOL_START_OFF;
}

static void h6isp_handle_terminal(struct h6isp_dev *isp)
{
	u32 arg0, arg1, arg2;

	while (h6isp_ring_pop(isp->ch_terminal, &arg0, &arg1, &arg2) == 0) {
		if (arg0 < isp->arena_size) {
			const char *msg = isp->arena_cpu + arg0;
			size_t maxlen = min_t(size_t, isp->arena_size - arg0, 256);

			dev_info(isp->dev, "ISPCPU: %.*s\n", (int)strnlen(msg, maxlen), msg);
		}
		h6isp_ring_push(isp, isp->ch_terminal, 0, 0, 0);
	}
}

static void h6isp_handle_sharedmalloc(struct h6isp_dev *isp)
{
	u32 arg0, arg1, arg2;

	while (h6isp_ring_pop(isp->ch_sharedmalloc, &arg0, &arg1, &arg2) == 0) {
		u32 reply = 0;

		if (arg0 != 0) {
			dev_dbg(isp->dev, "SHAREDMALLOC free off=0x%x\n", arg0);
			h6isp_pool_free(isp, arg0);
			isp->shared_free_count++;
		} else {
			reply = h6isp_pool_alloc(isp, arg1);
			if (reply)
				isp->shared_alloc_count++;
			dev_dbg(isp->dev, "SHAREDMALLOC alloc size=%u tag=0x%x -> off=0x%x\n",
				arg1, arg2, reply);
		}
		h6isp_ring_push(isp, isp->ch_sharedmalloc, reply, 0, 0);
	}
}

static void h6isp_handle_io_t2h(struct h6isp_dev *isp)
{
	u32 arg0, arg1, arg2;

	while (h6isp_ring_pop(isp->ch_io_t2h, &arg0, &arg1, &arg2) == 0) {
		dev_dbg(isp->dev, "IO_T2H msg off=0x%x arg1=0x%x arg2=0x%x\n",
			arg0, arg1, arg2);
		h6isp_ring_push(isp, isp->ch_io_t2h, arg0, 0, 0);
	}
}

static void h6isp_handle_io_reply(struct h6isp_dev *isp)
{
	u32 arg0, arg1, arg2;

	while (h6isp_ring_pop(isp->ch_io, &arg0, &arg1, &arg2) == 0) {
		isp->cmd_resp_arg0 = arg0;
		isp->cmd_resp_arg1 = arg1;
		isp->cmd_resp_arg2 = arg2;
		complete(&isp->cmd_done);
	}
}

static irqreturn_t h6isp_irq_hard(int irq, void *data)
{
	struct h6isp_dev *isp = data;
	u32 pending;

	if (!isp->running)
		return IRQ_NONE;

	pending = readl(isp->mmio + H6ISP_REG_IRQ_STATUS);
	if (!pending)
		return IRQ_NONE;

	writel(pending, isp->mmio + H6ISP_REG_IRQ_ACK);
	atomic_or(pending, &isp->irq_pending);
	atomic64_inc(&isp->irq_count);
	return IRQ_WAKE_THREAD;
}

static irqreturn_t h6isp_irq_thread(int irq, void *data)
{
	struct h6isp_dev *isp = data;

	atomic_xchg(&isp->irq_pending, 0);

	if (isp->ch_terminal)
		h6isp_handle_terminal(isp);
	if (isp->ch_sharedmalloc)
		h6isp_handle_sharedmalloc(isp);
	if (isp->ch_io_t2h)
		h6isp_handle_io_t2h(isp);
	if (isp->ch_io)
		h6isp_handle_io_reply(isp);

	return IRQ_HANDLED;
}

static int h6isp_send_cmd(struct h6isp_dev *isp, void *buf, u32 cmd_size,
			  u32 resp_size, unsigned int timeout_ms)
{
	void *cmd_cpu;
	u16 opcode;
	unsigned long left;
	int ret;

	if (!isp->ch_io)
		return -ENODEV;
	if (cmd_size > H6ISP_CMD_BUF_SIZE || resp_size > H6ISP_CMD_BUF_SIZE)
		return -EINVAL;

	mutex_lock(&isp->cmd_lock);
	cmd_cpu = isp->arena_cpu + H6ISP_CMD_BUF_OFF;
	memcpy(cmd_cpu, buf, cmd_size);
	/* Status field at +0x06 is zeroed before dispatch */
	memset(cmd_cpu + 6, 0, 2);
	opcode = le16_to_cpup((__le16 *)(cmd_cpu + 4));
	dma_wmb();

	reinit_completion(&isp->cmd_done);
	ret = h6isp_ring_push(isp, isp->ch_io, H6ISP_CMD_BUF_OFF, cmd_size, resp_size);
	if (ret) {
		mutex_unlock(&isp->cmd_lock);
		return ret;
	}

	left = wait_for_completion_timeout(&isp->cmd_done, msecs_to_jiffies(timeout_ms));
	if (!left) {
		dev_err(isp->dev, "command 0x%04x timed out (%u ms)\n", opcode, timeout_ms);
		mutex_unlock(&isp->cmd_lock);
		return -ETIMEDOUT;
	}

	dma_rmb();
	memcpy(buf, cmd_cpu, resp_size);
	mutex_unlock(&isp->cmd_lock);
	return 0;
}

static int h6isp_power_on_hw(struct h6isp_dev *isp)
{
	int ret;

	if (isp->gpio_avdd) {
		gpiod_set_value_cansleep(isp->gpio_avdd, 1);
		msleep(2);
	}
	if (isp->gpio_s0_clk)
		gpiod_set_value_cansleep(isp->gpio_s0_clk, 1);
	if (isp->gpio_s1_clk)
		gpiod_set_value_cansleep(isp->gpio_s1_clk, 1);
	if (isp->gpio_s0_shut)
		gpiod_set_value_cansleep(isp->gpio_s0_shut, 1);
	if (isp->gpio_s1_shut)
		gpiod_set_value_cansleep(isp->gpio_s1_shut, 1);
	msleep(5);

	ret = pm_runtime_resume_and_get(isp->pd_isp);
	if (ret) {
		dev_err(isp->dev, "failed to power on ps_isp: %d\n", ret);
		goto err_avdd;
	}
	if (isp->pd_sens0) {
		ret = pm_runtime_resume_and_get(isp->pd_sens0);
		if (ret)
			dev_warn(isp->dev, "ps_ispsens0 resume failed: %d\n", ret);
	}
	if (isp->pd_sens1) {
		ret = pm_runtime_resume_and_get(isp->pd_sens1);
		if (ret)
			dev_warn(isp->dev, "ps_ispsens1 resume failed: %d\n", ret);
	}

	writel(1, isp->mmio + H6ISP_REG_POWER_CTRL);
	return 0;

err_avdd:
	if (isp->gpio_s0_shut)
		gpiod_set_value_cansleep(isp->gpio_s0_shut, 0);
	if (isp->gpio_s1_shut)
		gpiod_set_value_cansleep(isp->gpio_s1_shut, 0);
	if (isp->gpio_s0_clk)
		gpiod_set_value_cansleep(isp->gpio_s0_clk, 0);
	if (isp->gpio_s1_clk)
		gpiod_set_value_cansleep(isp->gpio_s1_clk, 0);
	if (isp->gpio_avdd)
		gpiod_set_value_cansleep(isp->gpio_avdd, 0);
	return ret;
}

static void h6isp_power_off_hw(struct h6isp_dev *isp)
{
	if (isp->pd_sens1)
		pm_runtime_put_sync(isp->pd_sens1);
	if (isp->pd_sens0)
		pm_runtime_put_sync(isp->pd_sens0);
	pm_runtime_put_sync(isp->pd_isp);

	if (isp->gpio_s0_shut)
		gpiod_set_value_cansleep(isp->gpio_s0_shut, 0);
	if (isp->gpio_s1_shut)
		gpiod_set_value_cansleep(isp->gpio_s1_shut, 0);
	if (isp->gpio_s0_clk)
		gpiod_set_value_cansleep(isp->gpio_s0_clk, 0);
	if (isp->gpio_s1_clk)
		gpiod_set_value_cansleep(isp->gpio_s1_clk, 0);
	if (isp->gpio_avdd)
		gpiod_set_value_cansleep(isp->gpio_avdd, 0);
}

static int h6isp_parse_channels(struct h6isp_dev *isp, u32 table_off, u32 count)
{
	u32 i;

	if (count > H6ISP_MAX_CHANNELS) {
		dev_err(isp->dev, "invalid channel count %u\n", count);
		return -EINVAL;
	}
	if (table_off + count * H6ISP_CHAN_DESC_SIZE > isp->arena_size) {
		dev_err(isp->dev, "channel table out of bounds (0x%x, %u)\n", table_off, count);
		return -EINVAL;
	}

	isp->num_channels = count;
	isp->ch_io = NULL;
	isp->ch_io_t2h = NULL;
	isp->ch_debug = NULL;
	isp->ch_terminal = NULL;
	isp->ch_sharedmalloc = NULL;
	isp->ch_buf_h2t = NULL;
	isp->ch_buf_t2h = NULL;

	for (i = 0; i < count; i++) {
		const struct h6isp_chan_desc *desc =
			isp->arena_cpu + table_off + i * H6ISP_CHAN_DESC_SIZE;
		struct h6isp_channel *ch = &isp->chans[i];

		strscpy(ch->name, desc->name, sizeof(ch->name));
		ch->type = le32_to_cpu(desc->type);
		ch->src = le32_to_cpu(desc->src);
		ch->size = le32_to_cpu(desc->size);
		ch->ring_off = le32_to_cpu(desc->ring_off);
		spin_lock_init(&ch->lock);

		if (ch->ring_off + ch->size * H6ISP_RING_ENTRY_SIZE > isp->arena_size) {
			dev_err(isp->dev, "channel '%s' ring out of bounds (0x%x, %u)\n",
				ch->name, ch->ring_off, ch->size);
			return -EINVAL;
		}
		ch->ring = isp->arena_cpu + ch->ring_off;
		ch->is_h2t = (ch->type == H6ISP_CHAN_TYPE_H2T) ? 1 : 0;

		if (ch->is_h2t) {
			u32 j;

			ch->read_idx = -1;
			ch->write_idx = 0;
			for (j = 0; j < ch->size; j++) {
				ch->ring[j].arg0 = cpu_to_le32(1);
				ch->ring[j].arg1 = 0;
				ch->ring[j].arg2 = 0;
			}
		} else {
			ch->read_idx = 0;
			ch->write_idx = -1;
		}
		dma_wmb();

		dev_info(isp->dev, "IPC ch[%u]: %-14s type=%u src=%u entries=%u off=0x%x\n",
			 i, ch->name, ch->type, ch->src, ch->size, ch->ring_off);

		if (!strcmp(ch->name, "IO"))
			isp->ch_io = ch;
		else if (!strcmp(ch->name, "IO_T2H"))
			isp->ch_io_t2h = ch;
		else if (!strcmp(ch->name, "DEBUG"))
			isp->ch_debug = ch;
		else if (!strcmp(ch->name, "TERMINAL"))
			isp->ch_terminal = ch;
		else if (!strcmp(ch->name, "SHAREDMALLOC"))
			isp->ch_sharedmalloc = ch;
		else if (!strcmp(ch->name, "BUF_H2T"))
			isp->ch_buf_h2t = ch;
		else if (!strcmp(ch->name, "BUF_T2H"))
			isp->ch_buf_t2h = ch;
	}

	if (!isp->ch_io || !isp->ch_sharedmalloc) {
		dev_err(isp->dev, "missing required IPC channels (IO=%p SHAREDMALLOC=%p)\n",
			isp->ch_io, isp->ch_sharedmalloc);
		return -ENODEV;
	}
	return 0;
}

static void h6isp_query_sensors(struct h6isp_dev *isp)
{
	u8 buf[0xc4];
	int ch, ret;

	for (ch = 0; ch < 2; ch++) {
		memset(buf, 0, sizeof(buf));
		*(__le16 *)(buf + 0x04) = cpu_to_le16(CISP_CMD_CH_INFO_GET);
		*(__le32 *)(buf + 0x08) = cpu_to_le32(ch);

		ret = h6isp_send_cmd(isp, buf, sizeof(buf), sizeof(buf), 2000);
		if (ret) {
			dev_warn(isp->dev, "CH_INFO_GET(ch=%d) failed: %d\n", ch, ret);
			continue;
		}
		isp->sensor_probed[ch] = true;
		isp->sensor_detected[ch] = le32_to_cpup((__le32 *)(buf + 0x60));
		dev_info(isp->dev, "camera channel %d: detected=0x%x status=0x%x\n",
			 ch, isp->sensor_detected[ch],
			 le16_to_cpup((__le16 *)(buf + 0x06)));
	}
}

static void h6isp_soft_reset(struct h6isp_dev *isp)
{
	static const u32 drain_regs[] = {
		0x24, 0x28, 0x2c, 0x30, 0x34, 0x38, 0x3c, 0x40,
		0x48, 0x4c, 0x50, 0x54, 0x58, 0x5c, 0x60, 0x64,
	};
	int i;

	writel(0, isp->mmio + (isp->isp_version == 5 ?
			       H6ISP_REG_CPU_V5_RESET : H6ISP_REG_CPU_RESET));
	msleep(50);

	if (isp->isp_version >= 4) {
		for (i = 0; i < ARRAY_SIZE(drain_regs); i++)
			writel(0xffff, isp->mmio + drain_regs[i]);
	}

	writel(0xffffffff, isp->mmio + 0x100a00);
	writel(0xffffffff, isp->mmio + 0x100a04);
	writel(0xffffffff, isp->mmio + 0x100a08);
	for (i = 0; i < 8; i++)
		readl(isp->mmio + 0x10081c);
	msleep(50);
}

static int h6isp_boot(struct h6isp_dev *isp)
{
	const struct firmware *fw = NULL;
	struct h6isp_boot_args *args;
	u32 val, fw_buf_size, num_ch, ipc_q_size, heap_size, heap_off, chan_table_off;
	u8 cmd_buf[16];
	int i, ret;

	if (isp->running)
		return 0;

	ret = request_firmware(&fw, H6ISP_FW_NAME, isp->dev);
	if (ret) {
		dev_err(isp->dev, "failed to load %s: %d\n", H6ISP_FW_NAME, ret);
		return ret;
	}
	if (fw->size > H6ISP_FW_MAX_SIZE) {
		dev_err(isp->dev, "firmware too large (%zu > %u)\n",
			fw->size, H6ISP_FW_MAX_SIZE);
		release_firmware(fw);
		return -EINVAL;
	}

	isp->arena_size = H6ISP_ARENA_SIZE;
	isp->arena_cpu = dma_alloc_coherent(isp->dev, isp->arena_size,
					    &isp->arena_iova, GFP_KERNEL);
	if (!isp->arena_cpu) {
		release_firmware(fw);
		return -ENOMEM;
	}
	memset(isp->arena_cpu, 0, H6ISP_POOL_START_OFF);
	memcpy(isp->arena_cpu, fw->data, fw->size);
	dev_info(isp->dev, "loaded %s (%zu bytes) at IOVA 0x%pad\n",
		 H6ISP_FW_NAME, fw->size, &isp->arena_iova);
	release_firmware(fw);

	h6isp_pool_reset(isp);
	isp->shared_alloc_count = 0;
	isp->shared_free_count = 0;
	isp->sensor_probed[0] = false;
	isp->sensor_probed[1] = false;
	isp->sensor_detected[0] = 0;
	isp->sensor_detected[1] = 0;

	ret = h6isp_power_on_hw(isp);
	if (ret)
		goto err_free_arena;

	isp->isp_version = readl(isp->mmio + H6ISP_REG_VERSION) >> 16;
	fw_buf_size = (isp->isp_version == 5) ? 0x400000U : 0x300000U;
	dev_info(isp->dev, "H6ISP hardware version %u (fw_buf_size=0x%x)\n",
		 isp->isp_version, fw_buf_size);

	/* Ensure ISPCPU is cleanly reset before (re-)initializing */
	h6isp_soft_reset(isp);

	/* Clear GP0..GP7 */
	for (i = 0; i < 8; i++)
		writel(0, isp->mmio + H6ISP_REG_GP0 + i * 4);

	/* Version-specific bus/fabric tuning (DART/SMMU regs owned by apple-dart) */
	if (isp->isp_version == 3) {
		writel(0x404, isp->mmio + H6ISP_REG_FABRIC_CFG);
		writel(0x240010, isp->mmio + H6ISP_REG_BUS_CFG0);
		writel(0x3030, isp->mmio + H6ISP_REG_BUS_CFG1);
		writel(0x4040, isp->mmio + H6ISP_REG_BUS_CFG2);
	} else if (isp->isp_version == 5) {
		writel(0x80550034, isp->mmio + H6ISP_REG_BUS_CFG2);
		writel(0x60000001, isp->mmio + H6ISP_REG_CPU_V5_FABRIC);
		writel(0xf0401, isp->mmio + H6ISP_REG_CPU_V5_CFG5);
	}

	/* Program firmware base IOVA and release ISPCPU from reset */
	dma_wmb();
	writel((u32)isp->arena_iova, isp->mmio + H6ISP_REG_FW_IOVA);
	if (isp->isp_version != 5) {
		writel(0, isp->mmio + H6ISP_REG_CPU_CFG0);
		writel(0, isp->mmio + H6ISP_REG_CPU_CFG1);
		writel(0, isp->mmio + H6ISP_REG_CPU_CFG2);
		writel(0xfffff000, isp->mmio + H6ISP_REG_CPU_CFG3);
		writel(0, isp->mmio + H6ISP_REG_CPU_CFG4);
		writel(0x10, isp->mmio + H6ISP_REG_CPU_RESET);
	} else {
		writel(0, isp->mmio + H6ISP_REG_CPU_CFG1);
		writel(0, isp->mmio + H6ISP_REG_CPU_CFG3);
		writel(0, isp->mmio + H6ISP_REG_CPU_CFG5);
		writel(0xfffff000, isp->mmio + H6ISP_REG_CPU_RESET);
		writel(0, isp->mmio + H6ISP_REG_CPU_V5_CFG3);
		writel(0, isp->mmio + H6ISP_REG_CPU_V5_CFG4);
		writel(0x30, isp->mmio + H6ISP_REG_CPU_V5_RESET);
	}

	/* Stage 1 handshake: wait for ISPCPU wake signal */
	ret = readl_poll_timeout(isp->mmio + H6ISP_REG_GP7, val,
				 val == H6ISP_WAKE_SIGNAL, 1000, 2000000);
	if (ret) {
		dev_err(isp->dev, "stage 1 boot timeout (GP7=0x%08x)\n", val);
		goto err_power_off;
	}

	num_ch = readl(isp->mmio + H6ISP_REG_GP0);
	ipc_q_size = readl(isp->mmio + H6ISP_REG_GP1) + 1;
	heap_size = max_t(u32, readl(isp->mmio + H6ISP_REG_GP3), SZ_4K);
	dev_info(isp->dev, "ISPCPU awake: num_ch=%u ipc_q_size=0x%x heap_size=0x%x\n",
		 num_ch, ipc_q_size, heap_size);

	if (ipc_q_size > H6ISP_IPC_QUEUE_MAX) {
		dev_err(isp->dev, "ipc_q_size 0x%x exceeds reserved 0x%x\n",
			ipc_q_size, H6ISP_IPC_QUEUE_MAX);
		ret = -ENOMEM;
		goto err_power_off;
	}

	heap_off = h6isp_pool_alloc(isp, heap_size);
	if (!heap_off) {
		ret = -ENOMEM;
		goto err_power_off;
	}

	/* Populate boot_args and signal Stage 2 */
	args = isp->arena_cpu + H6ISP_BOOT_ARGS_OFF;
	memset(args, 0, sizeof(*args));
	args->fw_iova = cpu_to_le32((u32)isp->arena_iova);
	args->ipc_queue_off = cpu_to_le32(H6ISP_IPC_QUEUE_OFF);
	args->fw_buf_size = cpu_to_le32(fw_buf_size);
	args->remaining_aperture = cpu_to_le32(H6ISP_APERTURE_SIZE - fw_buf_size);
	args->heap_off = cpu_to_le32(heap_off);
	args->heap_size = cpu_to_le32(heap_size);
	args->shared_buf_size = cpu_to_le32(isp->arena_size - H6ISP_POOL_START_OFF);
	args->unk_3c = cpu_to_le32(0x0c);
	args->sensor_type = cpu_to_le32(isp->sensor_type);
	dma_wmb();

	writel(H6ISP_BOOT_ARGS_OFF, isp->mmio + H6ISP_REG_GP0);
	writel(H6ISP_BOOT_ACK, isp->mmio + H6ISP_REG_GP7);

	/* Stage 2 handshake: wait for channel table */
	ret = readl_poll_timeout(isp->mmio + H6ISP_REG_GP7, val,
				 val == H6ISP_WAKE_SIGNAL, 1000, 2000000);
	if (ret) {
		dev_err(isp->dev, "stage 2 boot timeout (GP7=0x%08x)\n", val);
		goto err_power_off;
	}

	chan_table_off = readl(isp->mmio + H6ISP_REG_GP0);
	dma_rmb();
	ret = h6isp_parse_channels(isp, chan_table_off, num_ch);
	if (ret)
		goto err_power_off;

	/* Stage 3 handshake: signal host ready on GP3 and wait for ISPCPU ack (0) */
	writel(H6ISP_WAKE_SIGNAL, isp->mmio + H6ISP_REG_GP3);
	ret = readl_poll_timeout(isp->mmio + H6ISP_REG_GP3, val,
				 val == 0, 1000, 2000000);
	if (ret) {
		dev_err(isp->dev, "stage 3 boot timeout (GP0=0x%x GP3=0x%x GP7=0x%x IRQ=0x%x)\n",
			readl(isp->mmio + H6ISP_REG_GP0), val,
			readl(isp->mmio + H6ISP_REG_GP7),
			readl(isp->mmio + H6ISP_REG_IRQ_STATUS));
		goto err_power_off;
	}
	dev_info(isp->dev, "ISPCPU Stage 3 ready, enabling interrupts\n");

	/* Enable ISP interrupts */
	isp->running = true;
	writel(0xf, isp->mmio + H6ISP_REG_IRQ_ENABLE);

	/* Enable ISPCPU print output (non-fatal if unsupported) */
	memset(cmd_buf, 0, sizeof(cmd_buf));
	*(__le16 *)(cmd_buf + 4) = cpu_to_le16(CISP_CMD_PRINT_ENABLE);
	*(__le32 *)(cmd_buf + 8) = cpu_to_le32(1);
	ret = h6isp_send_cmd(isp, cmd_buf, 12, 12, 2000);
	dev_info(isp->dev, "CISP_CMD_PRINT_ENABLE: ret=%d status=0x%x\n",
		 ret, le16_to_cpup((__le16 *)(cmd_buf + 6)));

	/* Start ISP firmware */
	memset(cmd_buf, 0, sizeof(cmd_buf));
	*(__le16 *)(cmd_buf + 4) = cpu_to_le16(CISP_CMD_START);
	ret = h6isp_send_cmd(isp, cmd_buf, 8, 8, 5000);
	if (ret) {
		dev_err(isp->dev, "CISP_CMD_START failed: %d\n", ret);
		goto err_disable_irq;
	}
	dev_info(isp->dev, "CISP_CMD_START completed (status=0x%x)\n",
		 le16_to_cpup((__le16 *)(cmd_buf + 6)));

	/* Probe camera channels 0 (rear) and 1 (front) */
	h6isp_query_sensors(isp);
	return 0;

err_disable_irq:
	isp->running = false;
	writel(0, isp->mmio + H6ISP_REG_IRQ_ENABLE);
err_power_off:
	h6isp_power_off_hw(isp);
	h6isp_pool_reset(isp);
err_free_arena:
	dma_free_coherent(isp->dev, isp->arena_size, isp->arena_cpu, isp->arena_iova);
	isp->arena_cpu = NULL;
	isp->arena_iova = 0;
	return ret;
}

static void h6isp_stop(struct h6isp_dev *isp)
{
	u8 cmd_buf[8];
	u32 val;

	if (!isp->running)
		return;

	memset(cmd_buf, 0, sizeof(cmd_buf));
	*(__le16 *)(cmd_buf + 4) = cpu_to_le16(CISP_CMD_STOP);
	h6isp_send_cmd(isp, cmd_buf, 8, 8, 1000);

	writel(H6ISP_BOOT_ACK, isp->mmio + H6ISP_REG_GP0);
	memset(cmd_buf, 0, sizeof(cmd_buf));
	*(__le16 *)(cmd_buf + 4) = cpu_to_le16(CISP_CMD_POWER_DOWN);
	h6isp_send_cmd(isp, cmd_buf, 8, 8, 1000);
	readl_poll_timeout(isp->mmio + H6ISP_REG_GP0, val,
			   val == H6ISP_WAKE_SIGNAL, 1000, 500000);

	writel(0, isp->mmio + H6ISP_REG_IRQ_ENABLE);
	writel(0, isp->mmio + (isp->isp_version == 5 ? H6ISP_REG_CPU_V5_RESET : H6ISP_REG_CPU_RESET));
	isp->running = false;

	h6isp_power_off_hw(isp);
	h6isp_pool_reset(isp);

	if (isp->arena_cpu) {
		dma_free_coherent(isp->dev, isp->arena_size,
				  isp->arena_cpu, isp->arena_iova);
		isp->arena_cpu = NULL;
		isp->arena_iova = 0;
	}
	isp->num_channels = 0;
	dev_info(isp->dev, "H6ISP stopped\n");
}

static ssize_t control_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct h6isp_dev *isp = dev_get_drvdata(dev);
	int ret = 0;

	mutex_lock(&isp->lock);
	if (sysfs_streq(buf, "boot")) {
		ret = h6isp_boot(isp);
	} else if (sysfs_streq(buf, "stop")) {
		h6isp_stop(isp);
	} else if (sysfs_streq(buf, "ch_info")) {
		if (!isp->running)
			ret = -ENODEV;
		else
			h6isp_query_sensors(isp);
	} else {
		ret = -EINVAL;
	}
	mutex_unlock(&isp->lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(control);

static ssize_t status_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct h6isp_dev *isp = dev_get_drvdata(dev);
	ssize_t len = 0;

	mutex_lock(&isp->lock);
	len += sysfs_emit_at(buf, len, "state: %s\n", isp->running ? "running" : "off");
	len += sysfs_emit_at(buf, len, "version: %u\n", isp->isp_version);
	len += sysfs_emit_at(buf, len, "sensor_type: 0x%x\n", isp->sensor_type);
	len += sysfs_emit_at(buf, len, "channels: %u\n", isp->num_channels);
	len += sysfs_emit_at(buf, len, "irqs: %lld\n",
			     (long long)atomic64_read(&isp->irq_count));
	len += sysfs_emit_at(buf, len, "shared_allocs: %llu frees: %llu\n",
			     isp->shared_alloc_count, isp->shared_free_count);
	len += sysfs_emit_at(buf, len, "sensor0: probed=%d detected=0x%x\n",
			     isp->sensor_probed[0], isp->sensor_detected[0]);
	len += sysfs_emit_at(buf, len, "sensor1: probed=%d detected=0x%x\n",
			     isp->sensor_probed[1], isp->sensor_detected[1]);
	mutex_unlock(&isp->lock);
	return len;
}
static DEVICE_ATTR_RO(status);

static struct attribute *h6isp_attrs[] = {
	&dev_attr_control.attr,
	&dev_attr_status.attr,
	NULL,
};
ATTRIBUTE_GROUPS(h6isp);

static void h6isp_detach_pds(struct h6isp_dev *isp)
{
	if (isp->dl_sens1)
		device_link_del(isp->dl_sens1);
	if (isp->dl_sens0)
		device_link_del(isp->dl_sens0);
	if (isp->dl_isp)
		device_link_del(isp->dl_isp);
	if (!IS_ERR_OR_NULL(isp->pd_sens1))
		dev_pm_domain_detach(isp->pd_sens1, true);
	if (!IS_ERR_OR_NULL(isp->pd_sens0))
		dev_pm_domain_detach(isp->pd_sens0, true);
	if (!IS_ERR_OR_NULL(isp->pd_isp))
		dev_pm_domain_detach(isp->pd_isp, true);
}

static int h6isp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct h6isp_dev *isp;
	struct resource *res;
	int i, ret;

	isp = devm_kzalloc(dev, sizeof(*isp), GFP_KERNEL);
	if (!isp)
		return -ENOMEM;

	isp->dev = dev;
	mutex_init(&isp->lock);
	mutex_init(&isp->cmd_lock);
	init_completion(&isp->cmd_done);
	INIT_LIST_HEAD(&isp->allocs);
	platform_set_drvdata(pdev, isp);

	/*
	 * Use devm_ioremap() without request_mem_region() because isp_dart
	 * occupies +0x22000..+0x27fff inside the 5 MiB ISP MMIO aperture.
	 */
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -ENODEV;
	isp->mmio = devm_ioremap(dev, res->start, resource_size(res));
	if (!isp->mmio)
		return -ENOMEM;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	if (of_property_read_u32(dev->of_node, "apple,sensor-type", &isp->sensor_type))
		isp->sensor_type = 0x2a;

	/* Attach PMGR power domains (kept off until booted) */
	isp->pd_isp = dev_pm_domain_attach_by_name(dev, "isp");
	if (IS_ERR(isp->pd_isp))
		return PTR_ERR(isp->pd_isp);
	isp->dl_isp = device_link_add(dev, isp->pd_isp, DL_FLAG_STATELESS);

	isp->pd_sens0 = dev_pm_domain_attach_by_name(dev, "sens0");
	if (IS_ERR(isp->pd_sens0))
		isp->pd_sens0 = NULL;
	else
		isp->dl_sens0 = device_link_add(dev, isp->pd_sens0, DL_FLAG_STATELESS);

	isp->pd_sens1 = dev_pm_domain_attach_by_name(dev, "sens1");
	if (IS_ERR(isp->pd_sens1))
		isp->pd_sens1 = NULL;
	else
		isp->dl_sens1 = device_link_add(dev, isp->pd_sens1, DL_FLAG_STATELESS);

	/* Optional camera GPIOs */
	isp->gpio_avdd = devm_gpiod_get_optional(dev, "cam-avdd", GPIOD_OUT_LOW);
	if (IS_ERR(isp->gpio_avdd)) {
		ret = PTR_ERR(isp->gpio_avdd);
		goto err_pds;
	}
	isp->gpio_s0_shut = devm_gpiod_get_optional(dev, "sensor0-shutdown", GPIOD_OUT_LOW);
	isp->gpio_s0_clk = devm_gpiod_get_optional(dev, "sensor0-extclk", GPIOD_OUT_LOW);
	isp->gpio_s1_shut = devm_gpiod_get_optional(dev, "sensor1-shutdown", GPIOD_OUT_LOW);
	isp->gpio_s1_clk = devm_gpiod_get_optional(dev, "sensor1-extclk", GPIOD_OUT_LOW);
	isp->gpio_torch = devm_gpiod_get_optional(dev, "torch", GPIOD_OUT_LOW);

	/* Request ISP IRQs */
	isp->num_irqs = min(platform_irq_count(pdev), H6ISP_MAX_IRQS);
	if (isp->num_irqs <= 0) {
		ret = -ENODEV;
		goto err_pds;
	}
	for (i = 0; i < isp->num_irqs; i++) {
		isp->irqs[i] = platform_get_irq(pdev, i);
		if (isp->irqs[i] < 0) {
			ret = isp->irqs[i];
			goto err_pds;
		}
		ret = devm_request_threaded_irq(dev, isp->irqs[i],
						h6isp_irq_hard, h6isp_irq_thread,
						IRQF_SHARED, H6ISP_DRV_NAME, isp);
		if (ret)
			goto err_pds;
	}

	dev_info(dev, "Apple H6ISP probed (%d IRQs, sensor_type=0x%x)\n",
		 isp->num_irqs, isp->sensor_type);
	return 0;

err_pds:
	h6isp_detach_pds(isp);
	return ret;
}

static void h6isp_remove(struct platform_device *pdev)
{
	struct h6isp_dev *isp = platform_get_drvdata(pdev);

	mutex_lock(&isp->lock);
	h6isp_stop(isp);
	mutex_unlock(&isp->lock);
	h6isp_detach_pds(isp);
}

static const struct of_device_id h6isp_of_match[] = {
	{ .compatible = "apple,t7000-h6isp" },
	{ .compatible = "apple,s5l8960x-h6isp" },
	{ }
};
MODULE_DEVICE_TABLE(of, h6isp_of_match);

static struct platform_driver h6isp_driver = {
	.probe = h6isp_probe,
	.remove = h6isp_remove,
	.driver = {
		.name = H6ISP_DRV_NAME,
		.of_match_table = h6isp_of_match,
		.dev_groups = h6isp_groups,
	},
};
module_platform_driver(h6isp_driver);

MODULE_DESCRIPTION("Apple S5L8960X/T7000 H6ISP camera subsystem driver");
MODULE_LICENSE("GPL");
