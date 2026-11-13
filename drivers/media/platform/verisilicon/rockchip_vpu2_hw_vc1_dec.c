// SPDX-License-Identifier: GPL-2.0
/*
 * Hantro VPU codec driver: VPU2 (VDPU2) VC-1 decoding
 *
 * The register fields were identified from the behaviour of the vendor
 * userspace library on the RK3399 VPU2 and checked on the RK3588 VDPU121.
 */

#include <linux/minmax.h>
#include <media/v4l2-mem2mem.h>
#include "hantro.h"
#include "hantro_hw.h"

#define VDPU_SWREG(nr)			((nr) * 4)

#define VDPU_REG_DIR_MV_BASE		VDPU_SWREG(62)
#define VDPU_REG_DEC_OUT_BASE		VDPU_SWREG(63)
#define VDPU_REG_RLC_VLC_BASE		VDPU_SWREG(64)
#define VDPU_REG_REFER0_BASE		VDPU_SWREG(131)
#define VDPU_REG_REFER2_BASE		VDPU_SWREG(134)
#define VDPU_REG_REFER3_BASE		VDPU_SWREG(135)
#define VDPU_REG_BITPL_CTRL_BASE	VDPU_SWREG(145)
#define VDPU_REG_REFER1_BASE		VDPU_SWREG(148)

/* swreg 50 */
#define VDPU_REG_FILTERING_DIS(v)	((v) ? BIT(8) : 0)
#define VDPU_REG_PIC_FIXED_QUANT(v)	((v) ? BIT(7) : 0)
/* swreg 51 */
#define VDPU_REG_INIT_QP(v)		(((v) << 25) & GENMASK(30, 25))
#define VDPU_REG_STREAM_LEN(v)		(((v) << 0) & GENMASK(23, 0))
/* swreg 52 */
#define VDPU_REG_APF_THRESHOLD(v)	(((v) << 17) & GENMASK(30, 17))
/* swreg 53 */
#define VDPU_REG_DEC_MODE(v)		(((v) << 0) & GENMASK(3, 0))
#define VDPU_DEC_MODE_VC1		4
/* swreg 54 */
#define VDPU_REG_DEC_STRENDIAN_E(v)	((v) ? BIT(5) : 0)
#define VDPU_REG_DEC_STRSWAP32_E(v)	((v) ? BIT(4) : 0)
#define VDPU_REG_DEC_OUTSWAP32_E(v)	((v) ? BIT(3) : 0)
#define VDPU_REG_DEC_INSWAP32_E(v)	((v) ? BIT(2) : 0)
#define VDPU_REG_DEC_OUT_ENDIAN(v)	((v) ? BIT(1) : 0)
#define VDPU_REG_DEC_IN_ENDIAN(v)	((v) ? BIT(0) : 0)
/* swreg 56 */
#define VDPU_REG_DEC_MAX_BURST(v)	(((v) << 16) & GENMASK(20, 16))
/* swreg 57 */
#define VDPU_REG_START_CODE_E(v)	((v) ? BIT(22) : 0)
#define VDPU_REG_PIC_INTERLACE_E(v)	((v) ? BIT(17) : 0)
#define VDPU_REG_PIC_FIELDMODE_E(v)	((v) ? BIT(16) : 0)
#define VDPU_REG_PIC_B_E(v)		((v) ? BIT(15) : 0)
#define VDPU_REG_PIC_INTER_E(v)		((v) ? BIT(14) : 0)
#define VDPU_REG_PIC_TOPFIELD_E(v)	((v) ? BIT(13) : 0)
#define VDPU_REG_FWD_INTERLACE_E(v)	((v) ? BIT(12) : 0)
#define VDPU_REG_WRITE_MVS_E(v)		((v) ? BIT(10) : 0)
#define VDPU_REG_REF_TOPFIELD_E(v)	((v) ? BIT(9) : 0)
#define VDPU_REG_REFTOPFIRST_E(v)	((v) ? BIT(8) : 0)
#define VDPU_REG_DEC_TIMEOUT_E(v)	((v) ? BIT(5) : 0)
#define VDPU_REG_DEC_CLK_GATE_E(v)	((v) ? BIT(4) : 0)
#define VDPU_REG_DEC_E(v)		((v) ? BIT(0) : 0)
/* swregs 59 and 153-155: bicubic interpolation filter taps */
#define VDPU_REG_PRED_BC_TAP_HI(v)	(((v) & 0x3ff) << 22)
#define VDPU_REG_PRED_BC_TAP_MID(v)	(((v) & 0x3ff) << 12)
#define VDPU_REG_PRED_BC_TAP_LO(v)	(((v) & 0x3ff) << 2)
/* swreg 120 */
#define VDPU_REG_PIC_MB_WIDTH(v)	(((v) << 23) & GENMASK(31, 23))
#define VDPU_REG_MB_WIDTH_OFF(v)	(((v) << 19) & GENMASK(22, 19))
#define VDPU_REG_PIC_MB_HEIGHT_P(v)	(((v) << 11) & GENMASK(18, 11))
#define VDPU_REG_MB_HEIGHT_OFF(v)	(((v) << 7) & GENMASK(10, 7))
#define VDPU_REG_TOPFIELDFIRST_E(v)	((v) ? BIT(5) : 0)
#define VDPU_REG_REF_FRAMES(v)		(((v) << 0) & GENMASK(4, 0))
/* swreg 121 */
#define VDPU_REG_BITPLANE0_E(v)		((v) ? BIT(31) : 0)
#define VDPU_REG_BITPLANE1_E(v)		((v) ? BIT(30) : 0)
#define VDPU_REG_BITPLANE2_E(v)		((v) ? BIT(29) : 0)
#define VDPU_REG_ALT_PQUANT(v)		(((v) << 24) & GENMASK(28, 24))
#define VDPU_REG_DQ_EDGES(v)		(((v) << 20) & GENMASK(23, 20))
#define VDPU_REG_TTMBF(v)		((v) ? BIT(19) : 0)
#define VDPU_REG_PQINDEX(v)		(((v) << 14) & GENMASK(18, 14))
#define VDPU_REG_VC1_HEIGHT_EXT(v)	((v) ? BIT(13) : 0)
#define VDPU_REG_BILIN_MC_E(v)		((v) ? BIT(12) : 0)
#define VDPU_REG_UNIQP_E(v)		((v) ? BIT(11) : 0)
#define VDPU_REG_HALFQP_E(v)		((v) ? BIT(10) : 0)
#define VDPU_REG_TTFRM(v)		(((v) << 8) & GENMASK(9, 8))
#define VDPU_REG_2ND_BYTE_EMUL_E(v)	((v) ? BIT(7) : 0)
#define VDPU_REG_DQUANT_E(v)		((v) ? BIT(6) : 0)
#define VDPU_REG_VC1_ADV_E(v)		((v) ? BIT(5) : 0)
/* swreg 122 */
#define VDPU_REG_STRM_START_BIT(v)	(((v) << 26) & GENMASK(31, 26))
#define VDPU_REG_SYNC_MARKER_E(v)	((v) ? BIT(25) : 0)
#define VDPU_REG_DQ_PROFILE(v)		((v) ? BIT(24) : 0)
#define VDPU_REG_DQBI_LEVEL(v)		((v) ? BIT(23) : 0)
#define VDPU_REG_RANGE_RED_FRM_E(v)	((v) ? BIT(22) : 0)
#define VDPU_REG_FAST_UVMC_E(v)		((v) ? BIT(20) : 0)
#define VDPU_REG_TRANSDCTAB(v)		((v) ? BIT(17) : 0)
#define VDPU_REG_TRANSACFRM(v)		(((v) << 15) & GENMASK(16, 15))
#define VDPU_REG_TRANSACFRM2(v)		(((v) << 13) & GENMASK(14, 13))
#define VDPU_REG_MB_MODE_TAB(v)		(((v) << 10) & GENMASK(12, 10))
#define VDPU_REG_MVTAB(v)		(((v) << 7) & GENMASK(9, 7))
#define VDPU_REG_CBPTAB(v)		(((v) << 4) & GENMASK(6, 4))
#define VDPU_REG_2MV_BLK_PAT_TAB(v)	(((v) << 2) & GENMASK(3, 2))
#define VDPU_REG_4MV_BLK_PAT_TAB(v)	(((v) << 0) & GENMASK(1, 0))
/* swreg 123 */
#define VDPU_REG_MV_SCALEFACTOR(v)	(((v) << 24) & GENMASK(31, 24))
#define VDPU_REG_REF_DIST_FWD(v)	(((v) << 19) & GENMASK(23, 19))
#define VDPU_REG_REF_DIST_BWD(v)	(((v) << 14) & GENMASK(18, 14))
/* swregs 124, 149, 150, 137 and 138: intensity compensation 0 to 4 */
#define VDPU_REG_ICOMP_E(v)		((v) ? BIT(24) : 0)
#define VDPU_REG_ISCALE(v)		(((v) << 16) & GENMASK(23, 16))
#define VDPU_REG_ISHIFT(v)		(((v) << 0) & GENMASK(15, 0))
/* swreg 136 */
#define VDPU_REG_PIC_HEADER_LEN(v)	(((v) << 16) & GENMASK(31, 16))
#define VDPU_REG_PIC_4MV_E(v)		((v) ? BIT(13) : 0)
#define VDPU_REG_RANGE_RED_REF_E(v)	((v) ? BIT(11) : 0)
#define VDPU_REG_VC1_DIFMV_RANGE(v)	(((v) << 9) & GENMASK(10, 9))
#define VDPU_REG_MV_RANGE(v)		(((v) << 6) & GENMASK(7, 6))
#define VDPU_REG_OVERLAP_E(v)		((v) ? BIT(5) : 0)
#define VDPU_REG_OVERLAP_METHOD(v)	(((v) << 3) & GENMASK(4, 3))
#define VDPU_REG_MV_ACCURACY_FWD(v)	((v) ? BIT(2) : 0)
#define VDPU_REG_MPEG4_VC1_RC(v)	((v) ? BIT(1) : 0)
#define VDPU_REG_PREV_ANC_TYPE(v)	((v) ? BIT(0) : 0)

/* DQ_EDGES bits */
#define VC1_DQ_EDGE_LEFT		BIT(0)
#define VC1_DQ_EDGE_TOP			BIT(1)
#define VC1_DQ_EDGE_RIGHT		BIT(2)
#define VC1_DQ_EDGE_BOTTOM		BIT(3)

/* Macroblocks per word of the bitplane buffer, 3 bits each */
#define VC1_BITPLANE_MBS_PER_WORD	10
#define VC1_BITPLANE_MAX_MBS		(V4L2_VC1_BITPLANE_SIZE * 8)
#define VC1_BITPLANE_BUF_SIZE		\
	(DIV_ROUND_UP(VC1_BITPLANE_MAX_MBS, VC1_BITPLANE_MBS_PER_WORD) * 4)

/* Intensity compensation registers, in the order the hardware numbers them */
static const unsigned int vc1_icomp_regs[] = { 124, 149, 150, 137, 138 };

#define VC1_NUM_ICOMP			ARRAY_SIZE(vc1_icomp_regs)

/* Scale factors of the BFRACTION fractions, in units of 1/256 */
static const u8 vc1_bfraction_scale[V4L2_VC1_BFRACTION_NUM] = {
	128, 85, 170, 64, 192, 51, 102, 153, 204, 43, 215,
	37, 74, 111, 148, 185, 222, 32, 96, 160, 224,
};

struct vc1_icomp {
	bool enable;
	u8 lumscale;
	u8 lumshift;
};

/* Intensity compensations applied to one reference field, oldest first */
struct vc1_ic_chain {
	unsigned int num;
	struct vc1_icomp ic[V4L2_VC1_REFERENCE_NUM_INTCOMP + 1];
};

static void vc1_chain_add(struct vc1_ic_chain *c, u8 lumscale, u8 lumshift)
{
	if (c->num >= ARRAY_SIZE(c->ic))
		return;
	c->ic[c->num].enable = true;
	c->ic[c->num].lumscale = lumscale;
	c->ic[c->num].lumshift = lumshift;
	c->num++;
}

static void vc1_chain_from_ref(struct vc1_ic_chain *c,
			       const struct v4l2_vc1_reference *ref,
			       unsigned int field)
{
	unsigned int i, num = min_t(unsigned int, ref->num_intcomp[field],
				    V4L2_VC1_REFERENCE_NUM_INTCOMP);

	c->num = 0;
	for (i = 0; i < num; i++)
		vc1_chain_add(c, ref->intcomp[field][i].lumscale,
			      ref->intcomp[field][i].lumshift);
}

static const struct vc1_icomp *vc1_chain_last(const struct vc1_ic_chain *c)
{
	return c->num ? &c->ic[c->num - 1] : NULL;
}

/*
 * The hardware wants the scale and the offset of the linear mapping of
 * the samples, as specified by section 8.3.8 of SMPTE 421M, scaled by 64.
 */
static u32 vc1_icomp_reg(const struct vc1_icomp *ic)
{
	int scale, shift;

	if (!ic || !ic->enable)
		return 0;

	if (!ic->lumscale) {
		scale = -64;
		shift = 255 * 64 - ic->lumshift * 2 * 64;
		if (ic->lumshift > 31)
			shift += 128 * 64;
	} else {
		scale = ic->lumscale + 32;
		shift = ic->lumshift * 64;
		if (ic->lumshift > 31)
			shift -= 64 * 64;
	}

	return VDPU_REG_ICOMP_E(1) | VDPU_REG_ISCALE((u32)scale) |
	       VDPU_REG_ISHIFT((u32)shift);
}

struct vc1_run {
	const struct v4l2_ctrl_vc1_sequence *seq;
	const struct v4l2_ctrl_vc1_entrypoint_header *ep;
	const struct v4l2_ctrl_vc1_picture_layer *pic;
	const struct v4l2_ctrl_vc1_bitplanes *bp;
	bool advanced;
	bool has_b;
	bool inter;
	bool p_pic;
	bool b_pic;
	bool field;
	bool second_field;
	bool tff;
	/* the field being decoded is the top field (or this is a frame) */
	bool top;
	unsigned int mb_width;
	unsigned int mb_height;
	unsigned int mvmode;
};

/* The MV mode in effect, which selects the motion compensation tools */
static unsigned int vc1_mvmode(const struct vc1_run *r)
{
	const struct v4l2_ctrl_vc1_picture_layer *pic = r->pic;

	if (pic->fcm == V4L2_VC1_FCM_FRAME_INTERLACE)
		return r->p_pic && (pic->flags & V4L2_VC1_PICTURE_LAYER_FLAG_4MVSWITCH) ?
		       V4L2_VC1_MVMODE_MIXED_MV : V4L2_VC1_MVMODE_1MV;
	if (pic->mvmode == V4L2_VC1_MVMODE_INTENSITY_COMP)
		return pic->mvmode2;
	return pic->mvmode;
}

/*
 * Intensity compensation which the current P picture signals, per parity of
 * the reference field it applies to (0 top, 1 bottom).
 */
static void vc1_current_icomp(const struct vc1_run *r, struct vc1_icomp ic[2])
{
	const struct v4l2_ctrl_vc1_picture_layer *pic = r->pic;

	memset(ic, 0, 2 * sizeof(*ic));
	if (!r->p_pic)
		return;

	if (pic->fcm == V4L2_VC1_FCM_FRAME_INTERLACE) {
		if (!(pic->flags & V4L2_VC1_PICTURE_LAYER_FLAG_INTCOMP))
			return;
	} else if (pic->mvmode != V4L2_VC1_MVMODE_INTENSITY_COMP) {
		return;
	}

	if (!r->field) {
		ic[0] = (struct vc1_icomp){ true, pic->lumscale, pic->lumshift };
		ic[1] = ic[0];
		return;
	}

	switch (pic->intcompfield) {
	case V4L2_VC1_INTCOMPFIELD_TOP:
		ic[0] = (struct vc1_icomp){ true, pic->lumscale, pic->lumshift };
		break;
	case V4L2_VC1_INTCOMPFIELD_BOTTOM:
		ic[1] = (struct vc1_icomp){ true, pic->lumscale, pic->lumshift };
		break;
	default:
		ic[0] = (struct vc1_icomp){ true, pic->lumscale, pic->lumshift };
		ic[1] = (struct vc1_icomp){ true, pic->lumscale2, pic->lumshift2 };
		break;
	}
}

/*
 * The hardware applies up to five intensity compensations to the reference
 * fields. Their slots depend on how the most recent anchor is coded:
 *
 * - a frame: slot 0 applies to both fields of the forward reference, last,
 *   slot 1 to its first field, before slot 0;
 * - the first field of a P field pair: slots 1 and 0 to the fields of the
 *   forward reference of the same and of the opposite parity, slot 2 to the
 *   field of the same parity before slot 1;
 * - a complete field pair (second P field, or the backward reference of a B
 *   picture), its first field having parity F and its second field parity S:
 *   slot 0 to the most recent field of parity F, slots 2 then 1 to the field
 *   of parity S of the forward reference, slots 4 then 3 to its field of
 *   parity F.
 *
 * The controls give, per field, the compensations already applied to the
 * forward and backward references, oldest first; the one which the current
 * P picture signals is applied after them.
 */
static void vc1_set_icomp(struct hantro_dev *vpu, const struct vc1_run *r)
{
	const struct v4l2_ctrl_vc1_picture_layer *pic = r->pic;
	const struct vc1_icomp *slot[VC1_NUM_ICOMP] = {};
	struct vc1_ic_chain fwd[2], anchor;
	struct vc1_icomp cur[2];
	unsigned int f, s, i;
	bool anchor_field;

	vc1_current_icomp(r, cur);
	for (i = 0; i < 2; i++)
		vc1_chain_from_ref(&fwd[i], &pic->forward_ref, i);

	if (r->b_pic)
		anchor_field = pic->backward_ref.fcm == V4L2_VC1_FCM_FIELD_INTERLACE;
	else
		anchor_field = r->field;

	if (!anchor_field) {
		/* F and S: first and second field of the forward reference */
		f = (pic->forward_ref.flags & V4L2_VC1_REFERENCE_FLAG_TFF) ? 0 : 1;
		s = !f;
		for (i = 0; i < 2; i++)
			if (cur[i].enable)
				vc1_chain_add(&fwd[i], cur[i].lumscale,
					      cur[i].lumshift);
		if (fwd[s].num) {
			slot[0] = vc1_chain_last(&fwd[s]);
			if (fwd[f].num >= 2)
				slot[1] = &fwd[f].ic[fwd[f].num - 2];
		} else {
			slot[1] = vc1_chain_last(&fwd[f]);
		}
	} else if (r->p_pic && !r->second_field) {
		/* F: parity of the current field */
		f = r->top ? 0 : 1;
		s = !f;
		slot[0] = cur[s].enable ? &cur[s] : NULL;
		slot[1] = cur[f].enable ? &cur[f] : NULL;
		slot[2] = vc1_chain_last(&fwd[f]);
	} else {
		if (r->b_pic) {
			f = (pic->backward_ref.flags & V4L2_VC1_REFERENCE_FLAG_TFF) ? 0 : 1;
			s = !f;
			/* the first field of the backward reference */
			vc1_chain_from_ref(&anchor, &pic->backward_ref, f);
			slot[0] = vc1_chain_last(&anchor);
		} else {
			/* second P field, of parity S */
			s = r->top ? 0 : 1;
			f = !s;
			/* slot 0: the first field of the current frame */
			slot[0] = cur[f].enable ? &cur[f] : NULL;
			if (cur[s].enable)
				vc1_chain_add(&fwd[s], cur[s].lumscale,
					      cur[s].lumshift);
		}

		/* field of parity S of the forward reference: slots 2 then 1 */
		if (fwd[s].num >= 2) {
			slot[2] = &fwd[s].ic[fwd[s].num - 2];
			slot[1] = &fwd[s].ic[fwd[s].num - 1];
		} else {
			slot[1] = vc1_chain_last(&fwd[s]);
		}

		/* field of parity F of the forward reference: slots 4 then 3 */
		if (fwd[f].num >= 2) {
			slot[4] = &fwd[f].ic[fwd[f].num - 2];
			slot[3] = &fwd[f].ic[fwd[f].num - 1];
		} else {
			slot[3] = vc1_chain_last(&fwd[f]);
		}
	}

	for (i = 0; i < VC1_NUM_ICOMP; i++)
		vdpu_write_relaxed(vpu, vc1_icomp_reg(slot[i]),
				   VDPU_SWREG(vc1_icomp_regs[i]));
}

/* Bitplanes of the picture header, in the order of the hardware planes */
static void vc1_bitplanes(const struct vc1_run *r, u8 flag[3])
{
	const struct v4l2_ctrl_vc1_picture_layer *pic = r->pic;

	memset(flag, 0, 3);

	switch (pic->ptype) {
	case V4L2_VC1_PICTURE_TYPE_I:
	case V4L2_VC1_PICTURE_TYPE_BI:
		/* Simple and Main profiles code ACPRED per macroblock */
		if (!r->advanced)
			break;
		flag[0] = V4L2_VC1_BITPLANE_FLAG_ACPRED;
		flag[1] = V4L2_VC1_BITPLANE_FLAG_OVERFLAGS;
		if (pic->fcm == V4L2_VC1_FCM_FRAME_INTERLACE)
			flag[2] = V4L2_VC1_BITPLANE_FLAG_FIELDTX;
		break;
	case V4L2_VC1_PICTURE_TYPE_P:
		if (pic->fcm == V4L2_VC1_FCM_FIELD_INTERLACE)
			break;
		flag[0] = V4L2_VC1_BITPLANE_FLAG_SKIPMB;
		if (pic->fcm == V4L2_VC1_FCM_PROGRESSIVE)
			flag[1] = V4L2_VC1_BITPLANE_FLAG_MVTYPEMB;
		break;
	case V4L2_VC1_PICTURE_TYPE_B:
		if (pic->fcm == V4L2_VC1_FCM_FIELD_INTERLACE) {
			flag[0] = V4L2_VC1_BITPLANE_FLAG_FORWARDMB;
		} else {
			flag[0] = V4L2_VC1_BITPLANE_FLAG_SKIPMB;
			flag[1] = V4L2_VC1_BITPLANE_FLAG_DIRECTMB;
		}
		break;
	}
}

static const u8 *vc1_bitplane_data(const struct v4l2_ctrl_vc1_bitplanes *bp,
				   u8 flag)
{
	switch (flag) {
	case V4L2_VC1_BITPLANE_FLAG_MVTYPEMB:
		return bp->mvtypemb;
	case V4L2_VC1_BITPLANE_FLAG_DIRECTMB:
		return bp->directmb;
	case V4L2_VC1_BITPLANE_FLAG_SKIPMB:
		return bp->skipmb;
	case V4L2_VC1_BITPLANE_FLAG_FIELDTX:
		return bp->fieldtx;
	case V4L2_VC1_BITPLANE_FLAG_FORWARDMB:
		return bp->forwardmb;
	case V4L2_VC1_BITPLANE_FLAG_ACPRED:
		return bp->acpred;
	case V4L2_VC1_BITPLANE_FLAG_OVERFLAGS:
		return bp->overflags;
	}
	return NULL;
}

/*
 * Fill the bitplane buffer and return the enable bits of register 121.
 *
 * The hardware reads 10 macroblocks per big-endian 32-bit word, the first
 * one in the most significant bits, 3 bits per macroblock: plane 0 in the most
 * significant bit. A plane is enabled unless it is unused or coded in raw
 * mode; an enabled plane which is not in the picture header reads zeros.
 */
static u32 vc1_write_bitplanes(struct hantro_ctx *ctx, const struct vc1_run *r,
			       unsigned int num_mbs)
{
	const struct v4l2_ctrl_vc1_picture_layer *pic = r->pic;
	__be32 *buf = ctx->vc1_dec.bitplanes.cpu;
	const u8 *plane[3] = {};
	bool enable[3] = {};
	unsigned int i, n, words;
	u8 flag[3];

	vc1_bitplanes(r, flag);

	for (i = 0; i < 3; i++) {
		if (!flag[i])
			continue;
		if (flag[i] == V4L2_VC1_BITPLANE_FLAG_OVERFLAGS)
			/* only used when coded as a bitplane */
			enable[i] = pic->bitplane_flags & flag[i];
		else
			enable[i] = !(pic->raw_coding_flags & flag[i]);
		if (enable[i] && r->bp && (pic->bitplane_flags & flag[i]))
			plane[i] = vc1_bitplane_data(r->bp, flag[i]);
	}

	words = DIV_ROUND_UP(num_mbs, VC1_BITPLANE_MBS_PER_WORD);
	for (i = 0; i < words; i++) {
		u32 word = 0;
		unsigned int j;

		for (j = 0; j < VC1_BITPLANE_MBS_PER_WORD; j++) {
			unsigned int bits = 0, p;

			n = i * VC1_BITPLANE_MBS_PER_WORD + j;
			for (p = 0; p < 3; p++)
				if (plane[p] && n < num_mbs &&
				    (plane[p][n / 8] >> (n % 8)) & 1)
					bits |= BIT(2 - p);
			word = (word << 3) | bits;
		}
		buf[i] = cpu_to_be32(word << 2);
	}

	return VDPU_REG_BITPLANE0_E(enable[0]) |
	       VDPU_REG_BITPLANE1_E(enable[1]) |
	       VDPU_REG_BITPLANE2_E(enable[2]);
}

static u32 vc1_dq_edges(const struct v4l2_vc1_vopdquant *dq)
{
	static const u8 double_edges[4] = {
		VC1_DQ_EDGE_LEFT | VC1_DQ_EDGE_TOP,
		VC1_DQ_EDGE_RIGHT | VC1_DQ_EDGE_TOP,
		VC1_DQ_EDGE_RIGHT | VC1_DQ_EDGE_BOTTOM,
		VC1_DQ_EDGE_LEFT | VC1_DQ_EDGE_BOTTOM,
	};

	if (!(dq->flags & V4L2_VC1_VOPDQUANT_FLAG_DQUANTFRM))
		return 0;

	switch (dq->dqprofile) {
	case V4L2_VC1_DQPROFILE_ALL_FOUR_EDGES:
		return VC1_DQ_EDGE_LEFT | VC1_DQ_EDGE_TOP |
		       VC1_DQ_EDGE_RIGHT | VC1_DQ_EDGE_BOTTOM;
	case V4L2_VC1_DQPROFILE_DOUBLE_EDGES:
		return double_edges[dq->dqdbedge & 3];
	case V4L2_VC1_DQPROFILE_SINGLE_EDGE:
		return BIT(dq->dqsbedge & 3);
	}
	return 0;
}

/*
 * Locate the first macroblock layer: the hardware reads from a 64-bit
 * aligned address and a bit offset into it, and parses the slice start
 * codes and the emulation prevention bytes of the Advanced profile itself.
 */
static int vc1_stream(struct vb2_buffer *src_buf, const struct vc1_run *r,
		      dma_addr_t *strm, u32 *strm_len, u32 *start_bit,
		      bool *emul)
{
	const struct v4l2_ctrl_vc1_picture_layer *pic = r->pic;
	u32 payload = vb2_get_plane_payload(src_buf, 0);
	const u8 *data = vb2_plane_vaddr(src_buf, 0);
	u64 bit;
	u32 pos, offset;

	bit = pic->data_bit_offset;
	if (r->advanced)
		bit += 32 + 8 * (u64)pic->header_emulation_bytes;

	pos = bit / 8;
	if (bit / 8 >= payload)
		return -EINVAL;

	offset = pos & ~7;
	*strm = vb2_dma_contig_plane_dma_addr(src_buf, 0) + offset;
	*strm_len = payload - offset;
	*start_bit = bit & 63;

	/*
	 * An emulation prevention byte right after the byte holding the first
	 * bit would not be seen by the hardware, which starts in the middle
	 * of its 00 00 03 pattern.
	 */
	*emul = r->advanced && data && pos > 0 && payload - pos >= 3 &&
		!data[pos - 1] && !data[pos] && data[pos + 1] == 3;

	return 0;
}

static dma_addr_t vc1_ref(struct hantro_ctx *ctx, u64 ts, dma_addr_t dflt)
{
	dma_addr_t addr = hantro_get_ref(ctx, ts);

	return addr ? addr : dflt;
}

int rockchip_vpu2_vc1_dec_run(struct hantro_ctx *ctx)
{
	struct hantro_dev *vpu = ctx->dev;
	const struct v4l2_ctrl_vc1_picture_layer *pic;
	const struct v4l2_vc1_vopdquant *dq;
	struct vb2_v4l2_buffer *src_buf, *dst_buf;
	dma_addr_t dst_addr, fwd_addr, bwd_addr, ref0, ref1, mv_addr, strm;
	unsigned int width, height, fields_mbs, overlap = 0, method = 0;
	unsigned int refdist, fwd_dist = 0, bwd_dist = 0, scale = 0;
	u32 strm_len, start_bit, reg, reg57;
	struct vc1_run r = {};
	bool emul, dquant, prev_inter;
	int ret;

	src_buf = hantro_get_src_buf(ctx);
	dst_buf = hantro_get_dst_buf(ctx);

	hantro_start_prepare_run(ctx);

	r.seq = hantro_get_ctrl(ctx, V4L2_CID_STATELESS_VC1_SEQUENCE);
	r.ep = hantro_get_ctrl(ctx, V4L2_CID_STATELESS_VC1_ENTRYPOINT_HEADER);
	pic = hantro_get_ctrl(ctx, V4L2_CID_STATELESS_VC1_PICTURE_LAYER);
	r.pic = pic;
	r.bp = hantro_get_ctrl(ctx, V4L2_CID_STATELESS_VC1_BITPLANES);
	dq = &pic->vopdquant;

	width = r.ep->coded_width;
	height = r.ep->coded_height;
	if (!width || !height || width > ctx->src_fmt.width ||
	    height > ctx->src_fmt.height || pic->respic ||
	    r.seq->profile == V4L2_VC1_PROFILE_COMPLEX ||
	    pic->ptype > V4L2_VC1_PICTURE_TYPE_BI ||
	    pic->fcm > V4L2_VC1_FCM_FIELD_INTERLACE)
		return -EINVAL;

	r.advanced = r.seq->profile == V4L2_VC1_PROFILE_ADVANCED;
	r.has_b = r.advanced || r.seq->maxbframes;
	r.p_pic = pic->ptype == V4L2_VC1_PICTURE_TYPE_P;
	r.b_pic = pic->ptype == V4L2_VC1_PICTURE_TYPE_B;
	r.inter = r.p_pic || r.b_pic;
	r.field = pic->fcm == V4L2_VC1_FCM_FIELD_INTERLACE;
	r.second_field = r.field &&
			 (pic->flags & V4L2_VC1_PICTURE_LAYER_FLAG_SECOND_FIELD);
	r.tff = pic->flags & V4L2_VC1_PICTURE_LAYER_FLAG_TFF;
	r.top = !r.field || (!r.second_field == r.tff);
	r.mb_width = MB_WIDTH(width);
	r.mb_height = MB_HEIGHT(height);
	r.mvmode = vc1_mvmode(&r);

	fields_mbs = r.mb_width *
		     (r.field ? DIV_ROUND_UP(r.mb_height, 2) : r.mb_height);
	if (fields_mbs > VC1_BITPLANE_MAX_MBS)
		return -EINVAL;

	ret = vc1_stream(&src_buf->vb2_buf, &r, &strm, &strm_len, &start_bit,
			 &emul);
	if (ret)
		return ret;

	/*
	 * The decoder register range is shared by all decoding modes. Clear
	 * the registers which VC-1 does not use, so that no value left by a
	 * job of another codec takes effect. The interrupt status (55),
	 * enable (57), soft reset (58) and the read-only registers (66-70)
	 * are left alone.
	 */
	for (reg = 50; reg <= 158; reg++) {
		if (reg == 55 || reg == 57 || reg == 58 ||
		    (reg >= 66 && reg <= 70))
			continue;
		vdpu_write_relaxed(vpu, 0, VDPU_SWREG(reg));
	}

	reg = VDPU_REG_FILTERING_DIS(!(r.ep->flags & V4L2_VC1_ENTRYPOINT_HEADER_FLAG_LOOPFILTER)) |
	      VDPU_REG_PIC_FIXED_QUANT(!r.ep->dquant);
	vdpu_write_relaxed(vpu, reg, VDPU_SWREG(50));

	reg = VDPU_REG_INIT_QP(pic->pquant) | VDPU_REG_STREAM_LEN(strm_len);
	vdpu_write_relaxed(vpu, reg, VDPU_SWREG(51));

	vdpu_write_relaxed(vpu, VDPU_REG_APF_THRESHOLD(1), VDPU_SWREG(52));
	vdpu_write_relaxed(vpu, VDPU_REG_DEC_MODE(VDPU_DEC_MODE_VC1),
			   VDPU_SWREG(53));

	reg = VDPU_REG_DEC_STRENDIAN_E(1) |
	      VDPU_REG_DEC_STRSWAP32_E(1) |
	      VDPU_REG_DEC_OUTSWAP32_E(1) |
	      VDPU_REG_DEC_INSWAP32_E(1) |
	      VDPU_REG_DEC_OUT_ENDIAN(1) |
	      VDPU_REG_DEC_IN_ENDIAN(1);
	vdpu_write_relaxed(vpu, reg, VDPU_SWREG(54));

	vdpu_write_relaxed(vpu, VDPU_REG_DEC_MAX_BURST(16), VDPU_SWREG(56));

	/* Bicubic filter: -4 53 18 -3, -1 9 9 -1, -3 18 53 -4 */
	reg = VDPU_REG_PRED_BC_TAP_HI(-4) |
	      VDPU_REG_PRED_BC_TAP_MID(53) |
	      VDPU_REG_PRED_BC_TAP_LO(18);
	vdpu_write_relaxed(vpu, reg, VDPU_SWREG(59));
	reg = VDPU_REG_PRED_BC_TAP_HI(-3) |
	      VDPU_REG_PRED_BC_TAP_MID(-1) |
	      VDPU_REG_PRED_BC_TAP_LO(9);
	vdpu_write_relaxed(vpu, reg, VDPU_SWREG(153));
	reg = VDPU_REG_PRED_BC_TAP_HI(9) |
	      VDPU_REG_PRED_BC_TAP_MID(-1) |
	      VDPU_REG_PRED_BC_TAP_LO(-3);
	vdpu_write_relaxed(vpu, reg, VDPU_SWREG(154));
	reg = VDPU_REG_PRED_BC_TAP_HI(18) |
	      VDPU_REG_PRED_BC_TAP_MID(53) |
	      VDPU_REG_PRED_BC_TAP_LO(-4);
	vdpu_write_relaxed(vpu, reg, VDPU_SWREG(155));

	vdpu_write_relaxed(vpu, strm, VDPU_REG_RLC_VLC_BASE);

	/* Picture size: the height in macroblocks takes one extra bit */
	reg = VDPU_REG_PIC_MB_WIDTH(r.mb_width) |
	      VDPU_REG_PIC_MB_HEIGHT_P(r.mb_height & 0xff) |
	      VDPU_REG_TOPFIELDFIRST_E(r.tff) |
	      VDPU_REG_REF_FRAMES(!!(pic->flags & V4L2_VC1_PICTURE_LAYER_FLAG_NUMREF));
	if (r.advanced)
		reg |= VDPU_REG_MB_WIDTH_OFF(width & 15) |
		       VDPU_REG_MB_HEIGHT_OFF(height & 15);
	vdpu_write_relaxed(vpu, reg, VDPU_SWREG(120));

	/* Quantization */
	dquant = dq->flags & V4L2_VC1_VOPDQUANT_FLAG_DQUANTFRM;
	reg = vc1_write_bitplanes(ctx, &r, fields_mbs) |
	      VDPU_REG_DQ_EDGES(vc1_dq_edges(dq)) |
	      VDPU_REG_TTMBF(pic->flags & V4L2_VC1_PICTURE_LAYER_FLAG_TTMBF) |
	      VDPU_REG_PQINDEX(pic->pqindex) |
	      VDPU_REG_VC1_HEIGHT_EXT(r.mb_height >> 8) |
	      VDPU_REG_BILIN_MC_E(r.inter && r.mvmode == V4L2_VC1_MVMODE_1MV_HPEL_BILIN) |
	      VDPU_REG_UNIQP_E(pic->flags & V4L2_VC1_PICTURE_LAYER_FLAG_PQUANTIZER) |
	      VDPU_REG_TTFRM(pic->ttfrm) |
	      VDPU_REG_2ND_BYTE_EMUL_E(emul) |
	      VDPU_REG_DQUANT_E(dquant) |
	      VDPU_REG_VC1_ADV_E(r.advanced);
	if (dq->altpquant)
		reg |= VDPU_REG_ALT_PQUANT(clamp_t(unsigned int, dq->altpquant, 1, 31));
	/* No HALFQP when MQUANT is coded for each macroblock */
	if (!(dquant && dq->dqprofile == V4L2_VC1_DQPROFILE_ALL_MBS &&
	      !(dq->flags & V4L2_VC1_VOPDQUANT_FLAG_DQBILEVEL)))
		reg |= VDPU_REG_HALFQP_E(pic->flags & V4L2_VC1_PICTURE_LAYER_FLAG_HALFQP);
	vdpu_write_relaxed(vpu, ctx->vc1_dec.bitplanes.dma,
			   VDPU_REG_BITPL_CTRL_BASE);
	vdpu_write_relaxed(vpu, reg, VDPU_SWREG(121));

	/* Tables */
	reg = VDPU_REG_STRM_START_BIT(start_bit) |
	      VDPU_REG_SYNC_MARKER_E(r.seq->flags & V4L2_VC1_SEQUENCE_FLAG_SYNCMARKER) |
	      VDPU_REG_DQ_PROFILE(dquant && dq->dqprofile == V4L2_VC1_DQPROFILE_ALL_MBS) |
	      VDPU_REG_DQBI_LEVEL(dq->flags & V4L2_VC1_VOPDQUANT_FLAG_DQBILEVEL) |
	      VDPU_REG_FAST_UVMC_E(r.ep->flags & V4L2_VC1_ENTRYPOINT_HEADER_FLAG_FASTUVMC) |
	      VDPU_REG_TRANSDCTAB(pic->flags & V4L2_VC1_PICTURE_LAYER_FLAG_TRANSDCTAB) |
	      VDPU_REG_TRANSACFRM(pic->transacfrm) |
	      /* TRANSACFRM2 is only coded in I and BI pictures */
	      VDPU_REG_TRANSACFRM2(r.inter ? pic->transacfrm : pic->transacfrm2) |
	      VDPU_REG_MB_MODE_TAB(pic->mbmodetab) |
	      VDPU_REG_2MV_BLK_PAT_TAB(pic->twomvbptab) |
	      VDPU_REG_4MV_BLK_PAT_TAB(pic->fourmvbptab);
	if (pic->fcm == V4L2_VC1_FCM_PROGRESSIVE)
		reg |= VDPU_REG_MVTAB(pic->mvtab) | VDPU_REG_CBPTAB(pic->cbptab);
	else
		reg |= VDPU_REG_MVTAB(pic->imvtab) | VDPU_REG_CBPTAB(pic->icbptab);
	/* B pictures take RANGEREDFRM from their backward reference */
	if (r.b_pic)
		reg |= VDPU_REG_RANGE_RED_FRM_E(pic->backward_ref.flags &
						V4L2_VC1_REFERENCE_FLAG_RANGEREDFRM);
	else
		reg |= VDPU_REG_RANGE_RED_FRM_E(pic->flags &
						V4L2_VC1_PICTURE_LAYER_FLAG_RANGEREDFRM);
	vdpu_write_relaxed(vpu, reg, VDPU_SWREG(122));

	/* Distances of the reference fields and B fraction */
	refdist = r.b_pic && r.field ? pic->backward_ref.refdist : pic->refdist;
	if (pic->bfraction < V4L2_VC1_BFRACTION_NUM)
		scale = vc1_bfraction_scale[pic->bfraction];
	if (r.b_pic && r.field) {
		fwd_dist = (refdist * scale) >> 8;
		bwd_dist = refdist > fwd_dist ? refdist - fwd_dist - 1 : 0;
	} else {
		fwd_dist = refdist;
	}
	reg = VDPU_REG_REF_DIST_FWD(fwd_dist) | VDPU_REG_REF_DIST_BWD(bwd_dist);
	if (r.b_pic)
		reg |= VDPU_REG_MV_SCALEFACTOR(scale);
	vdpu_write_relaxed(vpu, reg, VDPU_SWREG(123));

	if (r.inter)
		vc1_set_icomp(vpu, &r);

	/* Overlap smoothing */
	if ((r.ep->flags & V4L2_VC1_ENTRYPOINT_HEADER_FLAG_OVERLAP) &&
	    !r.b_pic) {
		if (pic->pquant >= 9) {
			overlap = 1;
			method = 1;
		} else if (!r.p_pic) {
			method = min_t(unsigned int, pic->condover,
				       V4L2_VC1_CONDOVER_SELECT);
			overlap = method != 0;
		}
	}

	/* The direct mode treats the MVs of an intra or skipped anchor as zero */
	if (r.b_pic || pic->ptype == V4L2_VC1_PICTURE_TYPE_BI)
		prev_inter = pic->backward_ref.ptype[r.top ? 0 : 1] ==
			     V4L2_VC1_PICTURE_TYPE_P;
	else
		prev_inter = r.p_pic;

	reg = VDPU_REG_PIC_4MV_E(r.inter && r.mvmode == V4L2_VC1_MVMODE_MIXED_MV) |
	      VDPU_REG_MV_RANGE(pic->mvrange) |
	      VDPU_REG_OVERLAP_E(overlap) |
	      VDPU_REG_OVERLAP_METHOD(method) |
	      VDPU_REG_MV_ACCURACY_FWD(!(r.inter &&
					 (r.mvmode == V4L2_VC1_MVMODE_1MV_HPEL ||
					  r.mvmode == V4L2_VC1_MVMODE_1MV_HPEL_BILIN))) |
	      VDPU_REG_MPEG4_VC1_RC(pic->flags & V4L2_VC1_PICTURE_LAYER_FLAG_RNDCTRL) |
	      VDPU_REG_PREV_ANC_TYPE(prev_inter);
	if (r.advanced)
		reg |= VDPU_REG_PIC_HEADER_LEN(pic->data_bit_offset +
					       8 * pic->header_emulation_bytes) |
		       VDPU_REG_VC1_DIFMV_RANGE(pic->dmvrange);
	else if (r.inter)
		reg |= VDPU_REG_RANGE_RED_REF_E(pic->forward_ref.flags &
						V4L2_VC1_REFERENCE_FLAG_RANGEREDFRM);
	vdpu_write_relaxed(vpu, reg, VDPU_SWREG(136));

	/* Output: the bottom field starts one line down */
	dst_addr = hantro_get_dec_buf_addr(ctx, &dst_buf->vb2_buf);
	if (r.top)
		vdpu_write_relaxed(vpu, dst_addr, VDPU_REG_DEC_OUT_BASE);
	else
		vdpu_write_relaxed(vpu, dst_addr + r.mb_width * 16,
				   VDPU_REG_DEC_OUT_BASE);

	/*
	 * References. REFER0 and REFER1 hold the top and bottom fields of the
	 * forward reference, REFER2 and REFER3 the backward reference. The
	 * second field of a field pair can refer to the first field, which is
	 * in the capture buffer being decoded.
	 */
	fwd_addr = vc1_ref(ctx, pic->forward_ref_ts, dst_addr);
	bwd_addr = vc1_ref(ctx, pic->backward_ref_ts, dst_addr);
	ref0 = fwd_addr;
	ref1 = fwd_addr;
	if (r.field && r.second_field && r.inter) {
		if (r.p_pic && !(pic->flags & V4L2_VC1_PICTURE_LAYER_FLAG_NUMREF)) {
			/* REFFIELD 0: the field of the opposite parity */
			if (!(pic->flags & V4L2_VC1_PICTURE_LAYER_FLAG_REFFIELD)) {
				ref0 = dst_addr;
				ref1 = dst_addr;
			}
		} else if (r.tff) {
			ref0 = dst_addr;
		} else {
			ref1 = dst_addr;
		}
	}
	if (!r.inter) {
		ref0 = dst_addr;
		ref1 = dst_addr;
	}
	vdpu_write_relaxed(vpu, ref0, VDPU_REG_REFER0_BASE);
	vdpu_write_relaxed(vpu, ref1, VDPU_REG_REFER1_BASE);
	vdpu_write_relaxed(vpu, r.b_pic ? bwd_addr : ref0, VDPU_REG_REFER2_BASE);
	vdpu_write_relaxed(vpu, r.b_pic ? bwd_addr : ref0, VDPU_REG_REFER3_BASE);

	/*
	 * P pictures store their motion vectors after their own picture, for
	 * the direct mode of the B pictures which use them as backward
	 * reference; the vectors of the bottom field follow those of the top
	 * field.
	 */
	mv_addr = (r.b_pic ? bwd_addr : dst_addr) +
		  384 * MB_WIDTH(ctx->src_fmt.width) * MB_HEIGHT(ctx->src_fmt.height);
	if (r.field && !r.top)
		mv_addr += hantro_vc1_mv_field_offset(width, height);
	vdpu_write_relaxed(vpu, mv_addr, VDPU_REG_DIR_MV_BASE);

	reg57 = VDPU_REG_START_CODE_E(r.advanced) |
		VDPU_REG_PIC_INTERLACE_E(pic->fcm != V4L2_VC1_FCM_PROGRESSIVE) |
		VDPU_REG_PIC_FIELDMODE_E(r.field) |
		VDPU_REG_PIC_B_E(r.b_pic || pic->ptype == V4L2_VC1_PICTURE_TYPE_BI) |
		VDPU_REG_PIC_INTER_E(r.inter) |
		VDPU_REG_PIC_TOPFIELD_E(r.top) |
		VDPU_REG_WRITE_MVS_E(r.p_pic && r.has_b) |
		VDPU_REG_DEC_TIMEOUT_E(1) |
		VDPU_REG_DEC_CLK_GATE_E(1);
	if (r.inter) {
		reg57 |= VDPU_REG_FWD_INTERLACE_E(pic->forward_ref.fcm !=
						  V4L2_VC1_FCM_PROGRESSIVE) |
			 VDPU_REG_REFTOPFIRST_E(pic->forward_ref.flags &
						V4L2_VC1_REFERENCE_FLAG_TFF);
		/* One reference field: REFFIELD 0 is the opposite parity */
		if (r.p_pic && r.field &&
		    !(pic->flags & V4L2_VC1_PICTURE_LAYER_FLAG_NUMREF))
			reg57 |= VDPU_REG_REF_TOPFIELD_E((pic->flags &
							  V4L2_VC1_PICTURE_LAYER_FLAG_REFFIELD) ?
							 r.top : !r.top);
	}
	vdpu_write_relaxed(vpu, reg57, VDPU_SWREG(57));

	/* Kick the watchdog and start decoding */
	hantro_end_prepare_run(ctx);

	vdpu_write(vpu, reg57 | VDPU_REG_DEC_E(1), VDPU_SWREG(57));

	return 0;
}

int hantro_vc1_dec_init(struct hantro_ctx *ctx)
{
	struct hantro_dev *vpu = ctx->dev;
	struct hantro_aux_buf *bitplanes = &ctx->vc1_dec.bitplanes;

	bitplanes->size = VC1_BITPLANE_BUF_SIZE;
	bitplanes->cpu = dma_alloc_coherent(vpu->dev, bitplanes->size,
					    &bitplanes->dma, GFP_KERNEL);
	if (!bitplanes->cpu)
		return -ENOMEM;

	return 0;
}

void hantro_vc1_dec_exit(struct hantro_ctx *ctx)
{
	struct hantro_dev *vpu = ctx->dev;
	struct hantro_aux_buf *bitplanes = &ctx->vc1_dec.bitplanes;

	dma_free_coherent(vpu->dev, bitplanes->size, bitplanes->cpu,
			  bitplanes->dma);
}
