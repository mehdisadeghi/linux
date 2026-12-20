// SPDX-License-Identifier: GPL-2.0
/*
 * Cedrus VPU driver
 *
 * Copyright (C) 2016 Florent Revest <florent.revest@free-electrons.com>
 * Copyright (C) 2018 Paul Kocialkowski <paul.kocialkowski@bootlin.com>
 * Copyright (C) 2018 Bootlin
 *
 * Based on the vim2m driver, that is:
 *
 * Copyright (c) 2009-2010 Samsung Electronics Co., Ltd.
 * Pawel Osciak, <pawel@osciak.com>
 * Marek Szyprowski, <m.szyprowski@samsung.com>
 */

#include <linux/platform_device.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/clk.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/reset.h>
#include <linux/semaphore.h>
#include <linux/soc/sunxi/sunxi_sram.h>

#include <media/videobuf2-core.h>
#include <media/v4l2-mem2mem.h>

#include "cedrus.h"
#include "cedrus_hw.h"
#include "cedrus_regs.h"

/*
 * The sun55i (A523/T527) VE is a single hardware engine shared by the
 * cedrus decoder and the sunxi-venc encoder. This counting semaphore
 * serialises VE ownership: a decode and an encode must never program
 * the engine concurrently. It is held by cedrus from device_run() until
 * the completion IRQ, and by sunxi-venc for the duration of one
 * (synchronous, poll-mode) encode.
 */
DEFINE_SEMAPHORE(sunxi_ve_sem, 1);
EXPORT_SYMBOL_GPL(sunxi_ve_sem);

/*
 * Tracks whether cedrus_device_run() has claimed sunxi_ve_sem and is
 * still waiting for the completion IRQ. Set to 1 right after down(),
 * cleared by cedrus_irq() before up(). Lets the stale-ctx path know
 * whether it owes an up() — calling up() unconditionally would corrupt
 * the semaphore count when cedrus_irq() fires from a stray AVC
 * interrupt with no decode pending.
 */
atomic_t cedrus_dec_inflight = ATOMIC_INIT(0);
EXPORT_SYMBOL_GPL(cedrus_dec_inflight);

/*
 * Encoder side of the shared VE IRQ line. sunxi-venc has no DT IRQ of
 * its own — the AVC engine asserts on the cedrus-owned IRQ. The encoder
 * pre-arms cedrus_enc_inflight before triggering, then waits on
 * sunxi_venc_done. cedrus_irq() captures the AVC status word and
 * signals the completion so the encoder can read VLE_LENGTH after the
 * wait.
 */
atomic_t cedrus_enc_inflight = ATOMIC_INIT(0);
EXPORT_SYMBOL_GPL(cedrus_enc_inflight);

DECLARE_COMPLETION(sunxi_venc_done);
EXPORT_SYMBOL_GPL(sunxi_venc_done);

u32 sunxi_venc_last_status;
EXPORT_SYMBOL_GPL(sunxi_venc_last_status);

/*
 * The VE interrupt line belongs to cedrus. The poll-mode sunxi-venc
 * encoder still makes the AVC engine assert it on encode-done, and
 * cedrus_irq() cannot clear an interrupt with no decode in flight —
 * left unhandled it storms and the kernel disables the line ("irq N:
 * nobody cared"), killing decode. The encoder masks the line for the
 * duration of an encode via these helpers.
 */
static int cedrus_ve_irq = -1;

void sunxi_ve_irq_disable(void)
{
	if (cedrus_ve_irq > 0)
		disable_irq(cedrus_ve_irq);
}
EXPORT_SYMBOL_GPL(sunxi_ve_irq_disable);

void sunxi_ve_irq_enable(void)
{
	if (cedrus_ve_irq > 0)
		enable_irq(cedrus_ve_irq);
}
EXPORT_SYMBOL_GPL(sunxi_ve_irq_enable);

int cedrus_engine_enable(struct cedrus_ctx *ctx)
{
	u32 reg = 0;

	/*
	 * The DDR mode depends on the SoC. Like the vendor library, use the
	 * 128-bit mode with the 2 MiB reconstruction write mode, unless the
	 * variant says otherwise.
	 */
	if (ctx->dev->ve_mode_ddr) {
		reg |= ctx->dev->ve_mode_ddr;
	} else {
		reg |= VE_MODE_REC_WR_MODE_2MB;
		reg |= VE_MODE_DDR_MODE_BW_128;
	}

	switch (ctx->src_fmt.pixelformat) {
	case V4L2_PIX_FMT_MPEG2_SLICE:
		reg |= VE_MODE_DEC_MPEG;
		break;

	/* H.264 and VP8 both use the same decoding mode bit. */
	case V4L2_PIX_FMT_H264_SLICE:
	case V4L2_PIX_FMT_VP8_FRAME:
		reg |= VE_MODE_DEC_H264;
		break;

	case V4L2_PIX_FMT_HEVC_SLICE:
		reg |= VE_MODE_DEC_H265;
		break;

	default:
		return -EINVAL;
	}

	if (ctx->src_fmt.width == 4096)
		reg |= VE_MODE_PIC_WIDTH_IS_4096;
	if (ctx->src_fmt.width > 2048)
		reg |= VE_MODE_PIC_WIDTH_MORE_2048;

	cedrus_write(ctx->dev, VE_MODE, reg);

	return 0;
}

void cedrus_engine_disable(struct cedrus_dev *dev)
{
	cedrus_write(dev, VE_MODE, VE_MODE_DISABLED);
}

void cedrus_dst_format_set(struct cedrus_dev *dev,
			   struct v4l2_pix_format *fmt)
{
	unsigned int width = fmt->width;
	unsigned int height = fmt->height;
	u32 chroma_size;
	u32 reg;
	u32 sec;

	switch (fmt->pixelformat) {
	case V4L2_PIX_FMT_NV12:
	case V4L2_PIX_FMT_NV21:
	case V4L2_PIX_FMT_YUV420:
	case V4L2_PIX_FMT_YVU420:
		chroma_size = ALIGN(width, 16) * ALIGN(height, 16) / 2;

		switch (fmt->pixelformat) {
		case V4L2_PIX_FMT_NV12:
			reg = VE_PRIMARY_OUT_FMT_NV12;
			sec = VE_SECONDARY_OUT_FMT_EXT_NV12;
			break;
		case V4L2_PIX_FMT_NV21:
			reg = VE_PRIMARY_OUT_FMT_NV21;
			sec = VE_SECONDARY_OUT_FMT_EXT_NV21;
			break;
		case V4L2_PIX_FMT_YUV420:
			reg = VE_PRIMARY_OUT_FMT_YU12;
			sec = VE_SECONDARY_OUT_FMT_EXT_YU12;
			break;
		case V4L2_PIX_FMT_YVU420:
		default:
			reg = VE_PRIMARY_OUT_FMT_YV12;
			sec = VE_SECONDARY_OUT_FMT_EXT_YV12;
			break;
		}

		/*
		 * Set SECONDARY_OUT_FMT_EXT (used for inter-frame ref reads)
		 * to match the primary format, and point CHROMA_BUF_LEN bits
		 * 31..30 at the EXT bits. Without this the secondary defaults
		 * to TILED_32 and ref reads interpret linear storage as tiled
		 * = garbage motion comp on all P/B frames.
		 */
		cedrus_write(dev, VE_PRIMARY_OUT_FMT, reg | sec);

		reg = (chroma_size / 2) | VE_SECONDARY_OUT_FMT_EXT;
		cedrus_write(dev, VE_CHROMA_BUF_LEN, reg);

		reg = chroma_size / 2;
		cedrus_write(dev, VE_PRIMARY_CHROMA_BUF_LEN, reg);

		reg = VE_PRIMARY_FB_LINE_STRIDE_LUMA(ALIGN(width, 16)) |
		      VE_PRIMARY_FB_LINE_STRIDE_CHROMA(ALIGN(width, 16) / 2);
		cedrus_write(dev, VE_PRIMARY_FB_LINE_STRIDE, reg);

		break;
	case V4L2_PIX_FMT_NV12_32L32:
	default:
		chroma_size = ALIGN(width, 16) * ALIGN(height, 16) / 2;

		reg = VE_PRIMARY_OUT_FMT_TILED_32_NV12;
		cedrus_write(dev, VE_PRIMARY_OUT_FMT, reg);

		reg = VE_SECONDARY_OUT_FMT_TILED_32_NV12 |
		      VE_CHROMA_BUF_LEN_SDRT(chroma_size / 2);
		cedrus_write(dev, VE_CHROMA_BUF_LEN, reg);

		cedrus_write(dev, VE_PRIMARY_CHROMA_BUF_LEN, chroma_size / 2);

		reg = VE_PRIMARY_FB_LINE_STRIDE_LUMA(ALIGN(width, 16)) |
		      VE_PRIMARY_FB_LINE_STRIDE_CHROMA(ALIGN(width, 16));
		cedrus_write(dev, VE_PRIMARY_FB_LINE_STRIDE, reg);

		break;
	}
}

static irqreturn_t cedrus_irq(int irq, void *data)
{
	struct cedrus_dev *dev = data;
	struct cedrus_ctx *ctx;
	enum vb2_buffer_state state;
	enum cedrus_irq_status status;

	/*
	 * Read + w1c-ack any latched AVC_STATUS bits up front. The AVC
	 * engine asserts the shared VE IRQ line whenever it finishes an
	 * encode; cedrus does not otherwise care about those bits.
	 * Capturing the value lets the encoder-completion dispatch below
	 * report SUCCESS / DONE bits back to sunxi-venc before the kernel
	 * clears them.
	 */
	{
		u32 avc_status = cedrus_read(dev, VE_AVC_STATUS);

		cedrus_write(dev, VE_AVC_STATUS, avc_status);

		/*
		 * If sunxi-venc pre-armed cedrus_enc_inflight before
		 * triggering its encode, this IRQ is the encode-done signal
		 * it is waiting for. Hand off the status word and complete;
		 * the encoder will read VLE_LENGTH and validate after
		 * wait_for_completion returns.
		 */
		if (atomic_xchg(&cedrus_enc_inflight, 0)) {
			sunxi_venc_last_status = avc_status;
			complete(&sunxi_venc_done);
			return IRQ_HANDLED;
		}
	}

	/*
	 * If cancel_delayed_work returns false it means watchdog already
	 * executed and finished the job. This check must run *after* the
	 * AVC_STATUS read/w1c and encoder hand-off above: an encoder IRQ
	 * never arms the decode watchdog, so checking it first would make
	 * the handler return with AVC_STATUS still latched, leaving the
	 * shared VE IRQ line asserted (IRQ storm).
	 */
	if (!cancel_delayed_work(&dev->watchdog_work))
		return IRQ_HANDLED;

	ctx = v4l2_m2m_get_curr_priv(dev->m2m_dev);
	if (!ctx) {
		v4l2_err(&dev->v4l2_dev,
			 "Instance released before the end of transaction\n");
		/*
		 * ctx released during an in-flight decode (cleanup race) —
		 * cedrus_dec_inflight == 1, so we owe an up(). A stray IRQ
		 * from a finished encode has dec_inflight == 0; do NOT up()
		 * — the sem isn't held by us. AVC_STATUS was already acked
		 * above so the shared IRQ line is low.
		 */
		if (atomic_xchg(&cedrus_dec_inflight, 0))
			up(&sunxi_ve_sem);
		return IRQ_NONE;
	}

	status = ctx->current_codec->irq_status(ctx);
	if (status == CEDRUS_IRQ_NONE) {
		/*
		 * Stray AVC IRQ while a decode is pending: AVC_STATUS was
		 * already acked above. Decode is still in flight — do NOT
		 * touch inflight or sem. Return IRQ_HANDLED so genirq does
		 * not count this as spurious (which would eventually mask
		 * the line via "nobody cared").
		 */
		return IRQ_HANDLED;
	}

	ctx->current_codec->irq_disable(ctx);
	ctx->current_codec->irq_clear(ctx);

	if (status == CEDRUS_IRQ_ERROR)
		state = VB2_BUF_STATE_ERROR;
	else
		state = VB2_BUF_STATE_DONE;

	/*
	 * HW transaction done — clear the in-flight flag *before* up() so
	 * a subsequent stray IRQ doesn't observe (inflight==1,
	 * sem==released).
	 */
	atomic_set(&cedrus_dec_inflight, 0);
	up(&sunxi_ve_sem);

	/*
	 * Complete the request AFTER HW finishes, so userspace poll
	 * returns only once the frame is actually decoded. This prevents
	 * the next frame's device_run from overwriting VE registers while
	 * the current frame is still in progress.
	 */
	if (ctx->current_req)
		v4l2_ctrl_request_complete(ctx->current_req, &ctx->hdl);
	ctx->current_req = NULL;

	v4l2_m2m_buf_done_and_job_finish(ctx->dev->m2m_dev, ctx->fh.m2m_ctx,
					 state);

	return IRQ_HANDLED;
}

void cedrus_watchdog(struct work_struct *work)
{
	struct cedrus_dev *dev;
	struct cedrus_ctx *ctx;

	dev = container_of(to_delayed_work(work),
			   struct cedrus_dev, watchdog_work);

	ctx = v4l2_m2m_get_curr_priv(dev->m2m_dev);
	if (!ctx)
		return;

	v4l2_err(&dev->v4l2_dev, "frame processing timed out!\n");
	reset_control_reset(dev->rstc);
	if (ctx->current_req) {
		v4l2_ctrl_request_complete(ctx->current_req, &ctx->hdl);
		ctx->current_req = NULL;
	}
	/*
	 * The completion IRQ never fired; release the shared engine so the
	 * encoder (and the next decode) are not wedged in down().
	 */
	if (atomic_xchg(&cedrus_dec_inflight, 0))
		up(&sunxi_ve_sem);
	v4l2_m2m_buf_done_and_job_finish(ctx->dev->m2m_dev, ctx->fh.m2m_ctx,
					 VB2_BUF_STATE_ERROR);
}

int cedrus_hw_suspend(struct device *device)
{
	struct cedrus_dev *dev = dev_get_drvdata(device);

	clk_disable_unprepare(dev->ram_clk);
	clk_disable_unprepare(dev->mod_clk);
	clk_disable_unprepare(dev->ahb_clk);

	reset_control_assert(dev->rstc);

	return 0;
}

int cedrus_hw_resume(struct device *device)
{
	struct cedrus_dev *dev = dev_get_drvdata(device);
	int ret;

	ret = reset_control_reset(dev->rstc);
	if (ret) {
		dev_err(dev->dev, "Failed to apply reset\n");

		return ret;
	}

	ret = clk_prepare_enable(dev->ahb_clk);
	if (ret) {
		dev_err(dev->dev, "Failed to enable AHB clock\n");

		goto err_rst;
	}

	ret = clk_prepare_enable(dev->mod_clk);
	if (ret) {
		dev_err(dev->dev, "Failed to enable MOD clock\n");

		goto err_ahb_clk;
	}

	ret = clk_prepare_enable(dev->ram_clk);
	if (ret) {
		dev_err(dev->dev, "Failed to enable RAM clock\n");

		goto err_mod_clk;
	}

	return 0;

err_mod_clk:
	clk_disable_unprepare(dev->mod_clk);
err_ahb_clk:
	clk_disable_unprepare(dev->ahb_clk);
err_rst:
	reset_control_assert(dev->rstc);

	return ret;
}

int cedrus_hw_probe(struct cedrus_dev *dev)
{
	const struct cedrus_variant *variant;
	int irq_dec;
	int ret;

	variant = of_device_get_match_data(dev->dev);
	if (!variant)
		return -EINVAL;

	dev->capabilities = variant->capabilities;
	dev->ve_mode_ddr = variant->ve_mode_ddr;

	irq_dec = platform_get_irq(dev->pdev, 0);
	if (irq_dec <= 0)
		return irq_dec;
	cedrus_ve_irq = irq_dec;
	ret = devm_request_irq(dev->dev, irq_dec, cedrus_irq,
			       0, dev_name(dev->dev), dev);
	if (ret) {
		dev_err(dev->dev, "Failed to request IRQ\n");

		return ret;
	}

	ret = devm_of_reserved_mem_device_init(dev->dev);
	if (ret && ret != -ENODEV) {
		dev_err(dev->dev, "Failed to reserve memory\n");

		return ret;
	}

	if (!(dev->capabilities & CEDRUS_CAPABILITY_NO_SRAM)) {
		ret = sunxi_sram_claim(dev->dev);
		if (ret) {
			dev_err(dev->dev, "Failed to claim SRAM\n");

			return ret;
		}
	}

	dev->ahb_clk = devm_clk_get(dev->dev, "ahb");
	if (IS_ERR(dev->ahb_clk)) {
		dev_err(dev->dev, "Failed to get AHB clock\n");

		ret = PTR_ERR(dev->ahb_clk);
		goto err_sram;
	}

	dev->mod_clk = devm_clk_get(dev->dev, "mod");
	if (IS_ERR(dev->mod_clk)) {
		dev_err(dev->dev, "Failed to get MOD clock\n");

		ret = PTR_ERR(dev->mod_clk);
		goto err_sram;
	}

	dev->ram_clk = devm_clk_get(dev->dev, "ram");
	if (IS_ERR(dev->ram_clk)) {
		dev_err(dev->dev, "Failed to get RAM clock\n");

		ret = PTR_ERR(dev->ram_clk);
		goto err_sram;
	}

	dev->rstc = devm_reset_control_get(dev->dev, NULL);
	if (IS_ERR(dev->rstc)) {
		dev_err(dev->dev, "Failed to get reset control\n");

		ret = PTR_ERR(dev->rstc);
		goto err_sram;
	}

	dev->base = devm_platform_ioremap_resource(dev->pdev, 0);
	if (IS_ERR(dev->base)) {
		dev_err(dev->dev, "Failed to map registers\n");

		ret = PTR_ERR(dev->base);
		goto err_sram;
	}

	{
		/* Optional VE mod clock override via the cedrus.clk_hz module
		 * param — exported from cedrus.c. 0 = use variant default.
		 */
		unsigned long rate = cedrus_clk_hz_override ?
				     cedrus_clk_hz_override :
				     variant->mod_rate;

		ret = clk_set_rate(dev->mod_clk, rate);
		if (ret) {
			dev_err(dev->dev,
				"Failed to set VE clock rate %lu Hz: %d\n",
				rate, ret);
			goto err_sram;
		}
		dev_info(dev->dev,
			 "VE mod clock requested %lu Hz, got %lu Hz%s\n",
			 rate, clk_get_rate(dev->mod_clk),
			 cedrus_clk_hz_override ? " (clk_hz override)" : "");
	}

	pm_runtime_enable(dev->dev);
	if (!pm_runtime_enabled(dev->dev)) {
		ret = cedrus_hw_resume(dev->dev);
		if (ret)
			goto err_pm;
	}

	/*
	 * TODO: the T527 BSP also enables the second VE MBUS master
	 * (VE_MBUS1, master 3, MC reference reads) via
	 * sunxi_enable_device_iommu(3, true). The sun55i (A523) IOMMU
	 * master IDs are not documented for the VE and the DTS iommus
	 * property is still missing, so the extra master enable is left
	 * out until the master ID is confirmed.
	 */

	return 0;

err_pm:
	pm_runtime_disable(dev->dev);
err_sram:
	sunxi_sram_release(dev->dev);
	return ret;
}

void cedrus_hw_remove(struct cedrus_dev *dev)
{
	pm_runtime_disable(dev->dev);
	if (!pm_runtime_status_suspended(dev->dev))
		cedrus_hw_suspend(dev->dev);

	sunxi_sram_release(dev->dev);
}
