// SPDX-License-Identifier: GPL-2.0
/* Tesseract VP bridge module: Amlogic HDR10 tone-mapping hook (pre_hdr10_tmo_alg) and video taps for the brain. */
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/irqdesc.h>
#include <linux/kprobes.h>
#include <linux/kallsyms.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/notifier.h>
#include <linux/poll.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>
#include <asm/unaligned.h>
#include <linux/vmalloc.h>
#include <linux/wait.h>
#include <linux/workqueue.h>
#include <linux/amlogic/media/amvecm/amvecm.h>
#include <linux/amlogic/media/amvecm/hdr2_ext.h>
#include <linux/amlogic/media/vfm/vframe.h>
#include <linux/amlogic/media/vfm/vframe_receiver.h>
#include <linux/amlogic/media/vfm/vframe_provider.h>
#include <linux/amlogic/media/vfm/vfm_ext.h>
#include <linux/amlogic/media/amvecm/hdr10_tmo_alg.h>
#include <linux/amlogic/media/vout/vout_notify.h>
#include <linux/amlogic/media/utils/vdec_reg.h>	/* VSYNC_WR_MPEG_REG*: the per-vsync register queue */
#include <linux/amlogic/media/codec_mm/codec_mm.h>
#include <linux/amlogic/media/vout/hdmi_tx21/hdmi_tx_module.h>	/* get_hdmitx21_device: the BT.2020 label */

#include "cubevp_uapi.h"
#include "scope_clip.h"
#include "hd422.h"
#if __has_include("cubevp_kernel.h")
#include <linux/utsname.h>
#include "cubevp_kernel.h"	/* CUBEVP_UTS_VERSION: the one build of this kernel release it was checked against */
#endif

static bool pg_owns(const struct vframe_s *vf);	/* pgen.c: one of our pattern frames */

#define GAIN_MIN	1	/* hardware LUT is 12-bit; 64 = x1.0 */
#define GAIN_MAX	4095

/* VD1 HDR stage: CTRL bit 0 = chroma gain on, bit 12 = its index (0 = Y'). */
#define VD1_HDR2_CTRL		0x3800
#define VD1_CGAIN_LUT_ADDR_PORT	0x3822
#define VD1_CGAIN_LUT_DATA_PORT	0x3823
#define CGAIN_MAX		4095
/* Its output table (OETF), 149 x 12-bit on the gain grid (VD1 runs 12-bit). */
#define VD1_OETF_LUT_ADDR_PORT	0x3820
#define VD1_OETF_LUT_DATA_PORT	0x3821
#define OETF_MAX		4095
/* The gain index's channel weights (ADPS, max mode): COEF0 = G << 16 | R, COEF1 = B. */
#define VD1_HDR2_ADPS_CTRL	0x3828	/* bits 0-1: 0 = Ys, 1 = max */
#define VD1_HDR2_ADPS_COEF0	0x382e
#define VD1_HDR2_ADPS_COEF1	0x382f

/* Amlogic's static HDR->SDR OOTF gain curve (oo_y_lut_hdr_sdr default). */
static const u32 passthrough_gains[CUBEVP_GAINS] = {
	1600, 1600, 1600, 1600, 1600, 1600, 1600, 1600, 1600, 1600,
	1600, 1600, 1600, 1600, 1600, 1600, 1600, 1600, 1600, 1600,
	1600, 1600, 1600, 1600, 1600, 1600, 1600, 1600, 1600, 1600,
	1600, 1600, 1600, 1600, 1600, 1600, 1600, 1600, 1600, 1600,
	1600, 1600, 1600, 1600, 1600, 1600, 1600, 1600, 1600, 1600,
	1600, 1600, 1600, 1600, 1600, 1600, 1600, 1600, 1600, 1600,
	1600, 1600, 1600, 1600, 1600, 1600, 1600, 1600, 1600, 1600,
	1600, 1600, 1600, 1600, 1600, 1600, 1600, 1600, 1600, 1600,
	1600, 1600, 1600, 1600, 1600, 1600, 1600, 1600, 1600, 1600,
	1600, 1600, 1600, 1600, 1600, 1600, 1600, 1600, 1600, 1532,
	1440, 1287, 1165, 1065, 982, 911, 850, 798, 752, 675,
	613, 563, 520, 484, 454, 427, 403, 364, 332, 306,
	283, 265, 248, 234, 221, 199, 182, 167, 154, 144,
	134, 126, 119, 113, 107, 102, 97, 93, 89, 86,
	82, 79, 77, 74, 72, 69, 67, 65, 64
};

static DEFINE_SPINLOCK(lock);
static DECLARE_WAIT_QUEUE_HEAD(frame_wq);

static struct cubevp_gains user_gains;
static struct cubevp_frame last;
static struct cubevp_cut_ladder *ladder;	/* NULL until loaded */
static struct cubevp_cgain user_cgain;
static bool cgain_on;			/* we switched the chroma-gain stage on */
static struct cubevp_adps user_adps;
static bool adps_on;			/* the hardware holds our weights, not Amlogic's 1024s */
static u32 base_oetf[CUBEVP_GAINS];
static bool have_base_oetf;		/* until set, the output table is left alone */
static bool oetf_own;			/* the hardware holds a frame's own table, not the base */
static u64 user_updates, ladder_cuts;

static bool attached;
static bool refreshing;		/* our own re-run, not a new frame */
static int (*dyn_proc)(struct vframe_master_display_colour_s *p);
static int (*tm_update)(enum hdr_module_sel m, enum hdr_process_sel s, enum vpp_index v);

/* Paused: run the kernel's tone-curve step once so the new table reaches the screen. */
static void refresh_fn(struct work_struct *w)
{
	static struct vframe_master_display_colour_s md;

	md.present_flag = 1;
	md.luminance[0] = 1000;
	WRITE_ONCE(refreshing, true);
	dyn_proc(&md);
	WRITE_ONCE(refreshing, false);
	tm_update(VD1_HDR, HDR_SDR, VPP_TOP0);
}
static DECLARE_WORK(refresh_work, refresh_fn);
static void (*prev_alg)(struct aml_tmo_reg_sw *reg, u32 *gain, int *hist);

/* log2(v) x 64 for v >= 1, the mantissa linear (within 0.09 stops), and back */
static u32 lg64(u64 v)
{
	u32 e = fls64(v ? v : 1) - 1;
	u64 m = e >= 6 ? v >> (e - 6) : v << (6 - e);

	return e * 64 + (u32)(m - 64);
}

static u64 ex64(u32 l)
{
	u64 m = 64 + (l & 63);
	u32 e = l >> 6;

	return e >= 6 ? m << (e - 6) : m >> (6 - e);
}

/* Steady (dtm_core's steady): the cut's own target t (millinits) moved towards the sequence's from st
 * (dtm_steady_word): a cut whose FALL is within the band of the sequence's continues it. */
static u64 steady_target(const struct cubevp_cut_ladder *l, u32 st, u64 fall_mn, u64 peak, u64 t)
{
	s32 near = l->steady_band & 0xffff, far = l->steady_band >> 16, d, lo, ls, lt;
	u32 x, pull, k = min_t(u32, l->steady_1024, 1024);
	u64 top = max_t(u64, peak, l->target_mn), l1000 = lg64(1000);

	if (!k || !(st >> 31) || peak <= l->target_mn || far <= near)
		return t;
	d = abs((s32)(lg64(fall_mn + 1000) - l1000) - (s32)(st & 1023));	/* log2(FALL + 1) x 64 */
	x = (u32)clamp_t(s32, (d - near) * 1024 / (far - near), 0, 1024);
	pull = x * x / 1024 * (3072 - 2 * x) / 1024;	/* smoothstep, x 1024 */
	if (st & 0x40000000)
		pull = 0;	/* a strobe: the sequence holds */
	lo = (s32)(lg64(t) - l1000);	/* the cut's own target, log2 nits x 64 */
	ls = (s32)((st >> 10) & 1023);	/* the sequence's */
	ls += (lo - ls) * (s32)pull / 1024;
	lt = lo + (ls - lo) * (s32)k / 1024;
	t = ex64((u32)max_t(s32, lt + (s32)l1000, 0));
	return clamp_t(u64, t, l->target_mn, top);
}

/* On a scene cut, the new scene's ladder curve into gain[], measured as the brain measures a cut; false if no cut. */
static bool cut_gains(const struct cubevp_cut_ladder *l, const u32 *prev, const int *hist, u32 st, u32 *gain)
{
	u64 total = 0, ptotal = 0, change = 0, keep, above = 0, n = 0, sum = 0, hn = 0, hsum = 0;
	u64 t, peak, scale;
	u32 w = 0;
	int i, j, k;

	for (i = 0; i < CUBEVP_HIST; i++) {
		total += (u32)hist[i];
		ptotal += prev[i];
	}
	if (!total || !ptotal)
		return false;
	/* sum |hist/total - prev/ptotal| >= threshold, scaled by total x ptotal */
	for (i = 0; i < CUBEVP_HIST; i++) {
		u64 a = (u64)(u32)hist[i] * ptotal, b = (u64)prev[i] * total;

		change += a > b ? a - b : b - a;
	}
	scale = div64_u64(total * ptotal, 1000000) ? : 1;
	if (div64_u64(change, scale) < l->cut_thr_ppm)
		return false;

	/* the peak: the brightest bin with more pixels above it than allowed */
	keep = div_u64(total * l->keep_ppb, 1000000000);
	for (i = CUBEVP_HIST - 1; i > 0; i--) {
		above += (u32)hist[i];
		if (above > keep)
			break;
	}
	peak = l->peak_mn[i];
	for (j = 1; j < CUBEVP_HIST; j++) {	/* bin 0 is black (letterbox bars) */
		n += (u32)hist[j];
		sum += (u64)(u32)hist[j] * l->fall_mn[j];
		if (l->hl_mn[j]) {
			hn += (u32)hist[j];
			hsum += (u64)(u32)hist[j] * l->hl_mn[j];
		}
	}
	t = l->target_mn;
	if (l->coef_milli && n) {
		t = l->add_mn + div_u64(div64_u64(sum, n) * l->coef_milli, 1000);
		if (l->ceil_milli && hn) {
			u64 lim = div_u64(div64_u64(hsum, hn) * l->ceil_milli, 1000);

			if (t > lim)
				t = lim;
		}
		if (t < l->floor_mn[i])
			t = l->floor_mn[i];
		if (t > peak)
			t = peak;
		if (t < l->target_mn)
			t = l->target_mn;
		if (st)
			t = steady_target(l, st, div64_u64(sum, n), peak, t);
	}

	/* blend two target rungs in 1/target (compressed gains go roughly as 1/target) */
	for (j = 0; j < CUBEVP_LADDER_TARGETS - 2 && t > l->tgt_mn[j + 1]; j++)
		;
	if (t > l->tgt_mn[j])
		w = t >= l->tgt_mn[j + 1] ? 1024 :
		    (u32)div64_u64((t - l->tgt_mn[j]) * l->tgt_mn[j + 1] * 1024,
				   (l->tgt_mn[j + 1] - l->tgt_mn[j]) * t);
	for (k = 0; k < CUBEVP_GAINS; k++)
		gain[k] = clamp_t(u32, (l->gain[i][j][k] * (1024 - w) + l->gain[i][j + 1][k] * w + 512) >> 10,
				  GAIN_MIN, GAIN_MAX);
	return true;
}

/* Rewritten every frame while on: Amlogic switches the stage off on each HDR->SDR setup. */
static void write_cgain(const u32 *lut)
{
	int i;

	VSYNC_WR_MPEG_REG(VD1_CGAIN_LUT_ADDR_PORT, 0);
	for (i = 0; i < CUBEVP_CGAIN / 2; i++)
		VSYNC_WR_MPEG_REG(VD1_CGAIN_LUT_DATA_PORT, (lut[i * 2 + 1] << 16) | lut[i * 2]);
	VSYNC_WR_MPEG_REG(VD1_CGAIN_LUT_DATA_PORT, lut[CUBEVP_CGAIN - 1]);
	VSYNC_WR_MPEG_REG_BITS(VD1_HDR2_CTRL, 0, 12, 1);
	VSYNC_WR_MPEG_REG_BITS(VD1_HDR2_CTRL, 1, 0, 1);
}

static void write_adps(const u32 *w, bool sum)
{
	VSYNC_WR_MPEG_REG(VD1_HDR2_ADPS_COEF0, (w[1] << 16) | w[0]);
	VSYNC_WR_MPEG_REG(VD1_HDR2_ADPS_COEF1, w[2]);
	VSYNC_WR_MPEG_REG_BITS(VD1_HDR2_ADPS_CTRL, sum ? 0 : 1, 0, 2);
}

static const u32 adps_one[3] = { CUBEVP_ADPS_ONE, CUBEVP_ADPS_ONE, CUBEVP_ADPS_ONE };

/* 74 pairs packed low first, then the last alone (set_oetf_lut's 12-bit layout). */
static void write_oetf(const u32 *lut)
{
	int i;

	VSYNC_WR_MPEG_REG(VD1_OETF_LUT_ADDR_PORT, 0);
	for (i = 0; i < CUBEVP_GAINS / 2; i++)
		VSYNC_WR_MPEG_REG(VD1_OETF_LUT_DATA_PORT,
				  (min_t(u32, lut[i * 2 + 1], OETF_MAX) << 16) | min_t(u32, lut[i * 2], OETF_MAX));
	VSYNC_WR_MPEG_REG(VD1_OETF_LUT_DATA_PORT, min_t(u32, lut[CUBEVP_GAINS - 1], OETF_MAX));
}

/* Look-ahead (lookahead=1): a kprobe on vdec_vframe_ready reads the decoder's 8-bit double-write copy. */
static int lookahead;
module_param(lookahead, int, 0444);
static int la_log;
module_param(la_log, int, 0644);
static int la_dump;
module_param(la_dump, int, 0644);
static int la_dump_row;	/* la_dump 1: the first row copied */
module_param(la_dump_row, int, 0644);
static int la_swap = 7;	/* byte order within each 64-bit word (7: big-endian canvases) */
module_param(la_swap, int, 0644);
static int la_step = 2;	/* sample every la_step-th copy pixel each way */
module_param(la_step, int, 0644);
/*
 * Subtitles: bright near-white or yellow samples in the bottom band of the picture and in the bars
 * are left out of the measurement, up to SUBS_SHARE of the band, so a line of text can't dim the film.
 */
static int la_subs = 1;
module_param(la_subs, int, 0644);
static int subs_band = 18;	/* % of the picture height, up from its bottom edge */
module_param(subs_band, int, 0644);
static unsigned long subs_left_out;	/* samples left out, all frames */
module_param(subs_left_out, ulong, 0444);
#define SUBS_SHARE 5	/* % of the band's samples at most */
#define SUBS_BIN 58	/* from about 50 nits (PQ x 128) */
static u32 sb_rows, sb_top, sb_bottom;	/* the last measured frame: rows, top and bottom bar */
static unsigned long sb_jiffies;
static u32 subs_window(u32 h, bool cropped);

struct la_desc {
	u64 t_ns, pts_us;
	u32 pts, index, type, flag, w, h, ystride, yrows, uvstride, endian, bmode;
	u32 hdmi, planes, bitdepth;	/* hdmi: from vdin0 (the HDMI input), not the decoder */
	u32 sig, dv;
	int mem_sec;
	phys_addr_t y, uv;
	phys_addr_t head;	/* AFBC headers (vdin: 4 bytes a 32 x 4 block) */
	u32 cw, ch;		/* the compressed frame's size */
};

/* a plane byte's offset in canvas memory, row part + column part: linear, or tiles 32 rows high and
 * 32 (bmode 1, Kodi's H.264) or 64 bytes wide (bmode 2); sh is 0 linear, else log2 of the tile width */
static inline u32 la_tile_sh(u32 bmode)
{
	return bmode == 1 ? 5 : bmode == 2 ? 6 : 0;
}

static inline size_t la_row(u32 sh, u32 stride, u32 y)
{
	return sh ? ((size_t)(y >> 5) * stride << 5) + ((y & 31) << sh) : (size_t)y * stride;
}

static inline size_t la_col(u32 sh, u32 x)
{
	return sh ? ((size_t)(x >> sh) << (sh + 5)) + (x & ((1u << sh) - 1)) : x;
}

/* RGB stored as it came (vdin 4:4:4 PC mode): to limited 8-bit BT.2020 Y'CbCr for the bins */
static void hd_rgb_yuv(int full, int r, int g, int b, int *Y, int *U, int *V)
{
	int y;

	if (!full) {	/* limited RGB to full */
		r = clamp((r - 16) * 255 / 219, 0, 255);
		g = clamp((g - 16) * 255 / 219, 0, 255);
		b = clamp((b - 16) * 255 / 219, 0, 255);
	}
	y = (2627 * r + 6780 * g + 593 * b) / 10000;
	*Y = 16 + y * 219 / 255;
	*U = clamp(128 + (b - y) * 224 / 482, 1, 254);	/* 482 = 2 * (1 - Kb) * 255 */
	*V = clamp(128 + (r - y) * 224 / 376, 1, 254);	/* 376 = 2 * (1 - Kr) * 255 */
}

/* a frame's storage, or -1 when we can't read it */
static int hd_fmt(const struct la_desc *d)
{
	u32 bd = d->bitdepth & BITDEPTH_YMASK;

	if (d->type & VIDTYPE_COMPRESS)	/* canvas0 is the 8-bit double-write copy, in the frame's sampling */
		return d->type & (VIDTYPE_VIU_444 | VIDTYPE_RGB_444) ? HD_444_8 : HD_422_8;
	if (d->type & VIDTYPE_SCATTER)
		return -1;
	if (d->type & (VIDTYPE_VIU_444 | VIDTYPE_RGB_444))
		return bd == BITDEPTH_Y10 ? HD_444_10 : bd == BITDEPTH_Y8 ? HD_444_8 : -1;
	if (!(d->type & VIDTYPE_VIU_422))
		return -1;
	if (bd == BITDEPTH_Y10 && (d->bitdepth & FULL_PACK_422_MODE))
		return HD_422_10;
	return bd == BITDEPTH_Y8 && !(d->bitdepth & FULL_PACK_422_MODE) ? HD_422_8 : -1;
}

/* pixel x of a row as 8-bit Y Cb Cr */
static inline void hd_yuv(const u8 *row, u32 x, int fmt, int rgb, int full, u32 swap, int yo, int *Y, int *U, int *V)
{
	int a, b, c;

	hd_pixel(row, x, fmt, swap, yo, &a, &b, &c);
	if (rgb)
		hd_rgb_yuv(full, HD444_R(a, b, c), HD444_G(a, b, c), HD444_B(a, b, c), Y, U, V);
	else
		*Y = a, *U = b, *V = c;
}

#include "thumb.c"
#include "vdin444.c"

/* HDMI output AVI label (avi_bt2020=1), via driver calls only: a raw AVI register read SErrors on this HDMI 2.1 block. */
static int avi_bt2020;
module_param(avi_bt2020, int, 0644);
static unsigned long avi_sets;
module_param(avi_sets, ulong, 0444);
/* 0x100 colormetry flag, 0x30 colorimetry (1 601, 2 709, 3 ext), 0x0f ext colorimetry (6 BT.2020) */
static int avi_now = -1;
module_param(avi_now, int, 0444);
static void (*avi_config)(int conf, u8 val);
/* 2 output locked to input (vdin frame lock), 1 vlock phase/frequency lock, 0 free-running */
static int lock_now;
module_param(lock_now, int, 0444);
static int gl_lock_state;	/* our own lock (gl_servo): 2 held, 1 pulling in, 0 off */
/* signal_type: bit 29 present, 16-23 primaries, 8-15 transfer, 0-7 matrix (-1 none); srcfmt -2 none */
static int vf_sig = -1, vf_srcfmt = -1;
module_param(vf_sig, int, 0444);
module_param(vf_srcfmt, int, 0444);
/* DRM-protected frame on screen: no capture, no software look-ahead */
static int vf_secure;
module_param(vf_secure, int, 0444);
/* test: treat every frame as protected */
static int la_as_secure;
module_param(la_as_secure, int, 0644);
/* mastering display in 0.00002 units: max primary x, max primary y, white x (0 none) */
static int vf_md_rx, vf_md_gy, vf_md_wx;
module_param(vf_md_rx, int, 0444);
module_param(vf_md_gy, int, 0444);
module_param(vf_md_wx, int, 0444);
/* md_max/min raw (0.0001 nits, but some decoders store max in nits); cll/fall in nits; 0 none */
static int vf_md_max, vf_md_min, vf_cll, vf_fall;
module_param(vf_md_max, int, 0444);
module_param(vf_md_min, int, 0444);
module_param(vf_cll, int, 0444);
module_param(vf_fall, int, 0444);
/* frame rate x1000 from the mean pts step over 32 frames: frame dur can't tell 23.976 from 24 */
static int vf_fps;
module_param(vf_fps, int, 0444);
static unsigned int vf_fps_n;
module_param(vf_fps_n, uint, 0444);
static u32 fps_pts, fps_ref, fps_cnt;
static u64 fps_sum;
static struct vframe_s *(*get_dispbuf)(void);
static bool (*fl_locked)(void), (*vl_phase)(void), (*vl_freq)(void);
static bool avi_forced;
static void avi_fn(struct work_struct *w);
static void hdr_out_check(void);
static DECLARE_DELAYED_WORK(avi_work, avi_fn);
#define AVI_CONF_BT2020 1	/* hdmitx21 hdmi_tx.h: CONF_AVI_BT2020, SET 1 / CLR 0 */
#define AVI_CONF_Q01 2		/* RGB range: HDMI_QUANTIZATION_RANGE_LIMITED 1, FULL 2 */
#define AVI_CONF_YQ01 3		/* Y'CbCr range: HDMI_YCC_QUANTIZATION_RANGE_LIMITED 0, FULL 1 */
/* label full range (the brain expands levels in the 3D LUT; the driver only sends limited) */
static int avi_full;
module_param(avi_full, int, 0644);
static bool avi_full_forced;

/* The TX converts Y'CbCr to RGB with BT.601 whatever the signal; CSC0's CONFIG bits 7:5 pick its built-in matrix (1 BT.709, 3 BT.601, 5 BT.2020). */
static int tx_csc = 1;
module_param(tx_csc, int, 0644);
static int tx_csc_now = -1;
module_param(tx_csc_now, int, 0444);
static u32 (*tx_rd)(u32);
static void (*tx_wr)(u32, u32);
static bool tx_csc_forced;
#define TX_CSC0_CONFIG 0x0d20	/* hdmitx21 VP_CMS_CSC0_MULTI_CSC_CONFIG: bit 0 converts (RGB out) */

static void tx_csc_fn(bool want, bool bt2020)
{
	u32 cur, hi;

	if (!tx_rd || !tx_wr)
		return;
	cur = tx_rd(TX_CSC0_CONFIG) & 0xff;
	hi = tx_rd(TX_CSC0_CONFIG + 1) & 0xff;
	tx_csc_now = cur;
	if (!(cur & 1))		/* Y'CbCr out: no conversion to change */
		return;
	if (want) {
		u32 nv = (cur & ~0xe0u) | ((bt2020 ? 5u : 1u) << 5);

		if (nv != cur) {
			tx_wr(TX_CSC0_CONFIG, nv);
			tx_wr(TX_CSC0_CONFIG + 1, hi);	/* the high byte commits the pair */
			tx_csc_forced = true;
		}
	} else if (tx_csc_forced && (cur & 0xe0) != 0x60) {
		tx_wr(TX_CSC0_CONFIG, (cur & ~0xe0u) | 0x60);	/* the driver's own matrix back */
		tx_wr(TX_CSC0_CONFIG + 1, hi);
		tx_csc_forced = false;
	}
}

static void avi_fn(struct work_struct *w)
{
	struct hdmitx_dev *hdev = get_hdmitx21_device();

	if (hdev && avi_config && hdev->ready && hdev->para) {
		struct hdmi_avi_infoframe *info = &hdev->infoframes.avi.avi;

		if (READ_ONCE(avi_bt2020)) {
			if (!hdev->colormetry || info->colorimetry != HDMI_COLORIMETRY_EXTENDED ||
			    info->extended_colorimetry != HDMI_EXTENDED_COLORIMETRY_BT2020) {
				hdev->colormetry = 1;
				avi_config(AVI_CONF_BT2020, 1);
				avi_forced = true;
				avi_sets++;
			}
		} else if (avi_forced) {
			hdev->colormetry = 0;
			avi_config(AVI_CONF_BT2020, 0);
			avi_forced = false;
		}
		if (READ_ONCE(avi_full)) {
			bool rgb = info->colorspace == HDMI_COLORSPACE_RGB;

			if (rgb ? info->quantization_range != HDMI_QUANTIZATION_RANGE_FULL :
				  info->ycc_quantization_range != HDMI_YCC_QUANTIZATION_RANGE_FULL) {
				avi_config(rgb ? AVI_CONF_Q01 : AVI_CONF_YQ01,
					   rgb ? HDMI_QUANTIZATION_RANGE_FULL : HDMI_YCC_QUANTIZATION_RANGE_FULL);
				avi_full_forced = true;
			}
		} else if (avi_full_forced) {
			avi_config(AVI_CONF_Q01, HDMI_QUANTIZATION_RANGE_LIMITED);
			avi_config(AVI_CONF_YQ01, HDMI_YCC_QUANTIZATION_RANGE_LIMITED);
			avi_full_forced = false;
		}
		tx_csc_fn(READ_ONCE(tx_csc), READ_ONCE(avi_bt2020));
		avi_now = (hdev->colormetry ? 0x100 : 0) | (info->colorimetry & 3) << 4 |
			  (info->extended_colorimetry & 0xf);
	}
	hdr_out_check();
	if (fl_locked && vl_phase && vl_freq)
		lock_now = fl_locked() ? 2 : vl_phase() || vl_freq() ? 1 : 0;
	if (READ_ONCE(gl_lock_state) > lock_now)
		lock_now = READ_ONCE(gl_lock_state);
	schedule_delayed_work(&avi_work, HZ);
}

/* Modes 1 fill, 2/3 shift up/down, 4 anamorphic, 5 scope; swap rewrites vf axis/crop since sysfs crop/axis never stick. */
static int zoom_mode, zoom_bar_v, zoom_bar_h, zoom_lens = 133, zoom_nls, zoom_scope = 240;
/* fill: bar rows kept for burned-in subtitles (1/10000 of the frame height) */
static int zoom_keep_t, zoom_keep_b;
module_param(zoom_keep_t, int, 0644);
module_param(zoom_keep_b, int, 0644);
static int mask_t, mask_b, mask_l, mask_r;	/* 1/10000 of the box */
module_param(zoom_mode, int, 0644);
module_param(zoom_bar_v, int, 0644);
module_param(zoom_bar_h, int, 0644);
module_param(zoom_lens, int, 0644);
module_param(zoom_nls, int, 0644);
module_param(zoom_scope, int, 0644);
module_param(mask_t, int, 0644);
module_param(mask_b, int, 0644);
module_param(mask_l, int, 0644);
module_param(mask_r, int, 0644);
static unsigned long zoom_calls, swap_calls;
module_param(zoom_calls, ulong, 0444);
module_param(swap_calls, ulong, 0444);
/* HDMI input frames (DISP_RATIO_ADAPTED_PICMODE) take their crop from vf->pic_mode: hd_crop_* in source pixels. */
static int hd_crop_t, hd_crop_l, hd_crop_b, hd_crop_r;
module_param(hd_crop_t, int, 0644);
module_param(hd_crop_l, int, 0644);
module_param(hd_crop_b, int, 0644);
module_param(hd_crop_r, int, 0644);
/* What we last wrote into a cropped HDMI frame's pic_mode.screen_mode: 1 full stretch, 16 non-linear.
 * Read back to show which one the driver is actually being given. */
static int hd_screen_mode;
module_param(hd_screen_mode, int, 0444);
/* The source's part on screen after zoom, crop and masks, as each edge cut off (1/10000 of the frame):
 * the DTM measures only this. */
static int vis_t, vis_l, vis_b, vis_r;
module_param(vis_t, int, 0444);
module_param(vis_l, int, 0444);
module_param(vis_b, int, 0444);
module_param(vis_r, int, 0444);

static void vis_set(s32 t, s32 l, s32 b, s32 r, s32 w, s32 h)
{
	if (w <= 0 || h <= 0 || t < 0 || l < 0 || b < 0 || r < 0 || t + b >= h || l + r >= w)
		t = l = b = r = 0, w = h = 1;
	WRITE_ONCE(vis_t, (int)div_s64((s64)t * 10000, h));
	WRITE_ONCE(vis_b, (int)div_s64((s64)b * 10000, h));
	WRITE_ONCE(vis_l, (int)div_s64((s64)l * 10000, w));
	WRITE_ONCE(vis_r, (int)div_s64((s64)r * 10000, w));
}
#define ZOOM_SEEN_HD 16
struct hd_zoom_s {
	const struct vframe_s *vf;
	struct vframe_pic_mode_s own, out;
};
static struct hd_zoom_s hd_zoom[ZOOM_SEEN_HD];
static unsigned int hd_zoom_n;

struct zoom_seen {
	const struct vframe_s *vf;
	u32 axis[4], crop[4];		/* the frame's own */
	u32 out_axis[4], out_crop[4];	/* what we wrote */
};
#define ZOOM_SEEN 16
static struct zoom_seen zoom_seen[ZOOM_SEEN];
static unsigned int zoom_seen_n;

/* the last Kodi frame's zoom for warpd: "seq w h crop(t l b r) box(x0 y0 x1 y1) screen(w h) nls whole seq" */
static char gs_view[160];
module_param_string(gs_view, gs_view, sizeof(gs_view), 0444);
/* the same for the HDMI input, from the brain (its zoom goes through sysfs) */
static char gs_view_hd[160];
module_param_string(gs_view_hd, gs_view_hd, sizeof(gs_view_hd), 0644);
static s32 gs_view_v[13];
static u32 gs_view_seq;
static bool gs_screen_vf(const struct vframe_s *vf);

static void view_set(s32 sw, s32 sh, const u32 *cr, const u32 *ax, const struct vinfo_s *vi)
{
	s32 v[13] = { sw, sh, cr[0], cr[1], cr[2], cr[3], ax[0], ax[1], ax[2], ax[3],
		      vi ? vi->width : 0, vi ? vi->height : 0, !!READ_ONCE(zoom_nls) };

	if (!memcmp(v, gs_view_v, sizeof(v)))
		return;
	memcpy(gs_view_v, v, sizeof(v));
	gs_view_seq++;
	snprintf(gs_view, sizeof(gs_view), "%u %d %d %d %d %d %d %d %d %d %d %d %d %d 1 %u", gs_view_seq,
		 v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8], v[9], v[10], v[11], v[12], gs_view_seq);
}

/* the frame shows box ax and crop cr, or, drawn as the whole screen by the GPU stage, the screen uncropped */
static void zoom_out(struct vframe_s *vf, struct zoom_seen *z, const u32 *ax, const u32 *cr, s32 sw, s32 sh,
		     const struct vinfo_s *vi, bool scr)
{
	view_set(sw, sh, cr, ax, vi);
	if (scr && vi && vi->width && vi->height) {
		vf->axis[0] = 0;
		vf->axis[1] = 0;
		vf->axis[2] = vi->width - 1;
		vf->axis[3] = vi->height - 1;
		memset(vf->crop, 0, sizeof(vf->crop));
	} else {
		memcpy(vf->axis, ax, sizeof(vf->axis));
		memcpy(vf->crop, cr, sizeof(vf->crop));
	}
	memcpy(z->out_axis, vf->axis, sizeof(z->out_axis));
	memcpy(z->out_crop, vf->crop, sizeof(z->out_crop));
}
static bool swap_kp_on;

/* Under LTO primary_swap_frame takes the frame in x0 (x1 is a line number); not dereferenced until it matches a dequeued frame. */
#define SWAP_CONFIRM 30
/* x0 known to be the frame on this kernel: protected video never passes the dequeue check */
static int swap_trust;
module_param(swap_trust, int, 0644);
static unsigned long swap_deq;		/* the frame last dequeued for the screen */
static unsigned long swap_last;		/* x0 at the last swap (values only) */
static int swap_match;
module_param(swap_match, int, 0444);
static int fel_el;		/* Dolby Vision's EL input registered (FEL, below the VD2 feed) */
module_param(fel_el, int, 0444);

static int swap_zoom(struct kprobe *kp, struct pt_regs *regs)
{
	struct vframe_s *vf = (struct vframe_s *)regs->regs[0];
	int mode = READ_ONCE(zoom_mode), bv = clamp(READ_ONCE(zoom_bar_v), 0, 6000);
	int bh = clamp(READ_ONCE(zoom_bar_h), 0, 6000), lens = clamp(READ_ONCE(zoom_lens), 100, 200);
	int mt = clamp(READ_ONCE(mask_t), 0, 3000), mb = clamp(READ_ONCE(mask_b), 0, 3000);
	int ml = clamp(READ_ONCE(mask_l), 0, 3000), mr = clamp(READ_ONCE(mask_r), 0, 3000);
	const struct vinfo_s *vi;
	struct zoom_seen *z = NULL;
	u32 ax[4], cr[4];
	s32 sw, sh, aw, ah, cv, ch, x0, y0, bw, bhh, nx0, ny0, nw, nh;
	unsigned int i;
	bool scr;

	swap_calls++;
	WRITE_ONCE(swap_last, regs->regs[0]);
	if (READ_ONCE(swap_match) < SWAP_CONFIRM && !READ_ONCE(swap_trust)) {
		if (regs->regs[0] && regs->regs[0] == READ_ONCE(swap_deq))
			WRITE_ONCE(swap_match, swap_match + 1);
		return 0;
	}
	if (!vf || mode < 0 || mode > 5)
		return 0;
	WRITE_ONCE(vf_sig, (int)vf->signal_type);
	WRITE_ONCE(vf_secure, !!(vf->flag & VFRAME_FLAG_VIDEO_SECURE) || READ_ONCE(la_as_secure));
	WRITE_ONCE(vf_srcfmt, vf->src_fmt.sei_magic_code == SEI_MAGIC_CODE ? (int)vf->src_fmt.fmt : -2);
	{
		const struct vframe_master_display_colour_s *md = &vf->prop.master_display_colour;
		u32 rx = 0, gy = 0;

		if (md->present_flag) {
			for (i = 0; i < 3; i++) {
				rx = max(rx, md->primaries[i][0]);
				gy = max(gy, md->primaries[i][1]);
			}
		}
		WRITE_ONCE(vf_md_rx, (int)rx);
		WRITE_ONCE(vf_md_gy, (int)gy);
		WRITE_ONCE(vf_md_wx, md->present_flag ? (int)md->white_point[0] : 0);
		WRITE_ONCE(vf_md_max, md->present_flag ? (int)min_t(u32, md->luminance[0], INT_MAX) : 0);
		WRITE_ONCE(vf_md_min, md->present_flag ? (int)min_t(u32, md->luminance[1], INT_MAX) : 0);
		WRITE_ONCE(vf_cll, md->content_light_level.present_flag ?
			   (int)min_t(u32, md->content_light_level.max_content, 65535) : 0);
		WRITE_ONCE(vf_fall, md->content_light_level.present_flag ?
			   (int)min_t(u32, md->content_light_level.max_pic_average, 65535) : 0);
	}
	vis_set(0, 0, 0, 0, 1, 1);	/* the whole frame unless a crop below says otherwise */
	if (pg_owns(vf))	/* a test pattern: always the whole frame, 1:1, never zoomed or masked */
		return 0;
	if (vf->pts && vf->pts != fps_pts) {
		u32 d = vf->pts - fps_pts;

		fps_pts = vf->pts;
		if (d >= 1400 && d <= 9000) {	/* 10 to 64 frames a second */
			if (fps_cnt && d * 4 < fps_ref * 3)
				fps_cnt = 0, fps_sum = 0;	/* a shorter step: the window began on a skipped frame */
			if (!fps_cnt)
				fps_ref = d;
			if (d * 4 >= fps_ref * 3 && d * 4 <= fps_ref * 5) {
				fps_sum += d;
				if (++fps_cnt == 32) {
					WRITE_ONCE(vf_fps, (int)div_u64(90000000ULL * 32 + fps_sum / 2, fps_sum));
					WRITE_ONCE(vf_fps_n, vf_fps_n + 1);
					fps_cnt = 0;
					fps_sum = 0;
				}
			}
		}
	}
	if (vf->source_type == VFRAME_SOURCE_TYPE_HDMI) {
		int t = READ_ONCE(hd_crop_t), l = READ_ONCE(hd_crop_l), b = READ_ONCE(hd_crop_b), r = READ_ONCE(hd_crop_r);
		struct hd_zoom_s *hz = NULL;

		if (!(vf->ratio_control & DISP_RATIO_ADAPTED_PICMODE))
			return 0;	/* the layer's own crop applies: the brain's sysfs crop */
		for (i = 0; i < ZOOM_SEEN_HD; i++)
			if (hd_zoom[i].vf == vf && !memcmp(&hd_zoom[i].out, &vf->pic_mode, sizeof(vf->pic_mode))) {
				hz = &hd_zoom[i];
				break;
			}
		if (!hz) {
			if (!t && !l && !b && !r)
				return 0;	/* off, and not a frame we changed */
			hz = &hd_zoom[hd_zoom_n++ % ZOOM_SEEN_HD];
			hz->vf = vf;
			hz->own = vf->pic_mode;
		}
		vf->pic_mode = hz->own;
		if ((t || l || b || r) && t >= 0 && l >= 0 && b >= 0 && r >= 0 &&
		    t + b < (s32)vf->height - 16 && l + r < (s32)vf->width - 16) {
			vf->pic_mode.vs = t;
			vf->pic_mode.hs = l;
			vf->pic_mode.ve = b;
			vf->pic_mode.he = r;
			vf->pic_mode.screen_mode = READ_ONCE(zoom_nls) ? 16 : 1;
			/*
			 * 16 = VIDEO_WIDEOPTION_NONLINEAR_T (plain NONLINEAR is 4), which is the
			 * mode the brain asks the layer for when non-linear stretch is on and the
			 * one whose factor it feeds through nonlinear_t_factor. Stamping
			 * FULL_STRETCH here, as this once did unconditionally, overrode the layer
			 * for every vdin frame, so stretch could not take effect on the input at
			 * all while a crop was active.
			 */
			zoom_calls++;
			WRITE_ONCE(hd_screen_mode, vf->pic_mode.screen_mode);
			vis_set(t, l, b, r, vf->width, vf->height);
		}
		hz->out = vf->pic_mode;
		return 0;
	}
	if (!(vf->flag & (VFRAME_FLAG_VIDEO_COMPOSER | VFRAME_FLAG_VIDEO_DRM)) ||
	    (vf->flag & VFRAME_FLAG_FAKE_FRAME))
		return 0;
	/* the frame's own values: from the table if this is a frame we already rewrote */
	for (i = 0; i < ZOOM_SEEN; i++)
		if (zoom_seen[i].vf == vf && !memcmp(zoom_seen[i].out_axis, vf->axis, sizeof(ax)) &&
		    !memcmp(zoom_seen[i].out_crop, vf->crop, sizeof(cr))) {
			z = &zoom_seen[i];
			break;
		}
	scr = gs_screen_vf(vf);
	vi = get_current_vinfo();
	if (!z && !scr && !mode && !mt && !mb && !ml && !mr && (!vi || vi->width != 4096)) {	/* off, and not a frame we changed */
		bool cw = (vf->type & VIDTYPE_COMPRESS) && vf->compWidth > vf->width;

		view_set(cw ? vf->compWidth : vf->width, cw ? vf->compHeight : vf->height, vf->crop, vf->axis,
			 vi);
		return 0;
	}
	if (z) {
		memcpy(ax, z->axis, sizeof(ax));
		memcpy(cr, z->crop, sizeof(cr));
	} else {
		memcpy(ax, vf->axis, sizeof(ax));
		memcpy(cr, vf->crop, sizeof(cr));
		z = &zoom_seen[zoom_seen_n++ % ZOOM_SEEN];
		z->vf = vf;
		memcpy(z->axis, ax, sizeof(ax));
		memcpy(z->crop, cr, sizeof(cr));
	}
	sw = vf->width;
	sh = vf->height;
	/* compressed frames show at compWidth/Height: DV's width/height is a quarter-size double-write copy */
	if ((vf->type & VIDTYPE_COMPRESS) && vf->compWidth > sw && vf->compHeight > sh) {
		sw = vf->compWidth;
		sh = vf->compHeight;
	}
	if (!vi || !vi->width || !vi->height || sw <= 16 || sh <= 16)
		goto keep;
	x0 = (s32)ax[0];
	y0 = (s32)ax[1];
	bw = (s32)ax[2] - x0 + 1;
	bhh = (s32)ax[3] - y0 + 1;
	if (bw < (s32)vi->width * 9 / 10 || bhh < (s32)vi->height * 9 / 10)
		goto keep;	/* not full-screen video */
	if (vi->width == 4096) {
		x0 = 0;
		bw = vi->width;
	}
	aw = sw - (s32)cr[1] - (s32)cr[3];
	ah = sh - (s32)cr[0] - (s32)cr[2];
	if (aw <= 16 || ah <= 16)
		goto keep;
	nx0 = x0;
	ny0 = y0;
	nw = bw;
	nh = bhh;
	if (mode > 0) {
		cv = (s32)((s64)ah * bv / 20000);	/* each bar */
		ch = (s32)((s64)aw * bh / 20000);
		cr[0] += cv;
		cr[2] += cv;
		cr[1] += ch;
		cr[3] += ch;
		switch (mode) {
		case 1: {	/* fill: cut what is left to the box's shape */
			/* a subtitle zone: that much of the bar kept (the picture zooms a little less) */
			s32 kt = min_t(s32, (s32)((s64)ah * clamp(READ_ONCE(zoom_keep_t), 0, 3000) / 10000), cv);
			s32 kb = min_t(s32, (s32)((s64)ah * clamp(READ_ONCE(zoom_keep_b), 0, 3000) / 10000), cv);
			s32 pw = aw - 2 * ch, ph = ah - 2 * cv + kt + kb, extra;

			cr[0] -= kt;
			cr[2] -= kb;

			if ((s64)pw * ah > (s64)ph * aw) {
				extra = (s32)((pw - (s64)ph * aw / ah) / 2);
				cr[1] += extra;
				cr[3] += extra;
			} else {
				extra = (s32)((ph - (s64)pw * ah / aw) / 2);
				cr[0] += extra;
				cr[2] += extra;
			}
			break;
		}
		case 2:		/* the top bar cut, the bottom one kept: subtitles in it stay */
		case 3:		/* the bottom bar cut, the top one kept */
			if (mode == 2)
				cr[2] -= cv;
			else
				cr[0] -= cv;
			nh = (s32)((s64)bhh * (20000 - bv) / 20000);
			nw = (s32)((s64)bw * (10000 - bh) / 10000);
			nx0 = x0 + (bw - nw) / 2;
			ny0 = mode == 2 ? y0 : y0 + bhh - nh;
			break;
		case 4:
			if (bv < 500) {	/* about 16:9 or narrower: squeeze to the middle */
				cr[0] -= cv;
				cr[2] -= cv;
				if (!READ_ONCE(zoom_nls)) {	/* else full width, non-linear */
					nw = bw * 100 / lens;
					nx0 = x0 + (bw - nw) / 2;
				}
			}
			break;
		case 5: {	/* scope screen, projector zoomed: the band the screen shows */
			s32 scope = clamp(READ_ONCE(zoom_scope), 180, 300);
			s32 band = (s32)((s64)bw * 100 / scope);
			s32 pw = aw - 2 * ch, ph = ah - 2 * cv;
			/* the picture's width on screen at the band's height */
			s32 dw = ph > 0 ? (s32)div64_s64((s64)band * pw * bw / aw * ah, (s64)ph * bhh) : bw;

			if (band >= bhh || dw >= bw * 98 / 100) {	/* as wide as the screen: as it comes */
				cr[0] -= cv;
				cr[2] -= cv;
				cr[1] -= ch;
				cr[3] -= ch;
				break;
			}
			nh = band;
			ny0 = y0 + (bhh - band) / 2;
			nw = READ_ONCE(zoom_nls) ? bw : dw;	/* full width: the brain's non-linear mode */
			nx0 = x0 + (bw - nw) / 2;
			break;
		}
		}
	}
	/* Projector zoom: nothing outside the physical scope-screen band. */
	if (mode == 5) {
		int top = cr[0], bottom = cr[2], yy = ny0, hh = nh;

		if (scope_clip_vertical(vi->width, vi->height, clamp(READ_ONCE(zoom_scope), 180, 300),
					sh, &top, &bottom, &yy, &hh)) {
			cr[0] = top;
			cr[2] = bottom;
			ny0 = yy;
			nh = hh;
		}
	}
	if (mt || mb || ml || mr) {	/* masking: the edges of the box go black */
		s32 pw = sw - (s32)cr[1] - (s32)cr[3], ph = sh - (s32)cr[0] - (s32)cr[2];
		s32 dt = (s32)((s64)nh * mt / 10000), db = (s32)((s64)nh * mb / 10000);
		s32 dl = (s32)((s64)nw * ml / 10000), dr = (s32)((s64)nw * mr / 10000);

		cr[0] += (s32)((s64)ph * dt / nh);
		cr[2] += (s32)((s64)ph * db / nh);
		cr[1] += (s32)((s64)pw * dl / nw);
		cr[3] += (s32)((s64)pw * dr / nw);
		ny0 += dt;
		nh -= dt + db;
		nx0 += dl;
		nw -= dl + dr;
	}
	if (nw < 64 || nh < 64 || (s32)(cr[0] + cr[2]) >= sh - 16 || (s32)(cr[1] + cr[3]) >= sw - 16)
		goto keep;	/* nonsense: leave the frame as it came */
	if (READ_ONCE(fel_el)) {	/* the half-size EL takes VD1's crop >> 1: even keeps the layers aligned */
		cr[0] &= ~1U;
		cr[1] &= ~1U;
		cr[2] &= ~1U;
		cr[3] &= ~1U;
	}
	ax[0] = nx0;
	ax[1] = ny0;
	ax[2] = nx0 + nw - 1;
	ax[3] = ny0 + nh - 1;
	zoom_out(vf, z, ax, cr, sw, sh, vi, scr);
	zoom_calls++;
	vis_set(cr[0], cr[1], cr[2], cr[3], sw, sh);
	return 0;
keep:
	zoom_out(vf, z, z->axis, z->crop, sw, sh, vi, scr);
	vis_set(z->crop[0], z->crop[1], z->crop[2], z->crop[3], sw, sh);
	return 0;
}

/* the shown frame as the screen has it, for the page's picture and scopes: frame w h (the crop's pixels),
 * crop t l b r, then its box on screen x0 y0 x1 y1 (all 0: the layer's own, /sys/class/video/axis), screen w h */
static u32 vp_geom[12];
static int vp_geom_n = 12;
module_param_array(vp_geom, uint, &vp_geom_n, 0444);

/* geometry draws the HDMI input with its zoom on a whole-screen layer (the brain's gs_view_hd): that zoom, g[0..9] */
static bool view_hd_whole(u32 *g)
{
	unsigned int s0, s1;
	int v[14], i;

	if (!gs_view_hd[0] ||
	    sscanf(gs_view_hd, "%u %d %d %d %d %d %d %d %d %d %d %d %d %d %d %u", &s0, &v[0], &v[1], &v[2], &v[3], &v[4],
		   &v[5], &v[6], &v[7], &v[8], &v[9], &v[10], &v[11], &v[12], &v[13], &s1) != 16 || s0 != s1 || !v[13])
		return false;
	for (i = 0; i < 10; i++)
		g[i] = v[i];
	return true;
}

static int box_now[4];	/* VD1's box as the last composed frame has it: the brain sets VD2's and VD3's windows to it */
module_param_array(box_now, int, NULL, 0444);

/* HDR10+ (transfer 0x30) takes an amcsc route that skips our hook: relabelled PQ (16) so the base layer gets our curve.
 * A stream with HDR mastering metadata but no PQ/HLG transfer in its header (some apps' HDR10) is relabelled the same way.
 * Run for every frame the display takes (primary_swap_frame) and for the composer's dequeue. */
static int hdr10p_hdr10 = 1;
module_param(hdr10p_hdr10, int, 0644);
static int hdr_from_md = 1;
module_param(hdr_from_md, int, 0644);
static int hdr10p_dq = 1;	/* 0: not at the composer's dequeue (only at the display), to test that path alone */
module_param(hdr10p_dq, int, 0644);
static unsigned long hdr10p_frames, hdr_md_frames;
module_param(hdr10p_frames, ulong, 0444);
module_param(hdr_md_frames, ulong, 0444);

static inline void hdr10p_as_hdr10(struct vframe_s *vf)
{
	u32 st = READ_ONCE(vf->signal_type), tr = (st >> 8) & 0xff;

	if (!READ_ONCE(hdr10p_hdr10))
		return;
	if (tr == 0x30) {
		WRITE_ONCE(vf->signal_type, (st & ~0xff00u) | (16u << 8));
		hdr10p_frames++;
	} else if (READ_ONCE(hdr_from_md) && ((vf->flag & VFRAME_FLAG_VIDEO_SECURE) || vf->mem_sec) &&
		   tr != 16 && tr != 18 && !(st & (1u << 30)) && (st & 0x23ffffff) != 0x23020202 &&
		   vf->prop.master_display_colour.present_flag && vf->prop.master_display_colour.luminance[0] >= 3000000) {
		u32 pr = (st >> 16) & 0xff;

		/* mastering peak of 300 nits or more (luminance is in 0.0001 nits): not SDR; unspecified primaries are BT.2020 */
		WRITE_ONCE(vf->signal_type, (st & ~0xffff00u) | ((pr == 0 || pr == 2 ? 9u : pr) << 16) | (16u << 8) | (1u << 24));
		hdr_md_frames++;
	}
}

/* Signal format, per source (sig_force apps and local, sig_force_hd HDMI input): 1 PQ, 2 HLG (both BT.2020), 3 SDR BT.709;
 * for a missing or wrong label. Dolby Vision and test patterns are left alone. sig_forced_now: the shown frame's. */
static int sig_force, sig_force_hd, sig_forced_now;
module_param(sig_force, int, 0644);
module_param(sig_force_hd, int, 0644);
module_param(sig_forced_now, int, 0444);

static inline int sig_forced(struct vframe_s *vf)
{
	static const u32 want[4] = { 0, 0x091009, 0x091209, 0x010101 };	/* primaries, transfer, matrix */
	u32 st = READ_ONCE(vf->signal_type);
	int f = vf->source_type == VFRAME_SOURCE_TYPE_HDMI ? READ_ONCE(sig_force_hd) : READ_ONCE(sig_force);

	if (f < 1 || f > 3 || (st & (1u << 30)) || (st & 0x23ffffff) == 0x23020202 || pg_owns(vf))
		return 0;
	WRITE_ONCE(vf->signal_type, (st & ~0x00ffffffu) | (1u << 29) | (1u << 24) | want[f]);
	return f;
}

static int swap_pre(struct kprobe *kp, struct pt_regs *regs)
{
	const struct vframe_s *vf = (const struct vframe_s *)regs->regs[0];
	const struct vinfo_s *vi;
	u32 g[12] = {0};
	int i;

	if (vf) {
		int f = sig_forced((struct vframe_s *)vf);

		if (f != READ_ONCE(sig_forced_now))
			WRITE_ONCE(sig_forced_now, f);
	}
	swap_zoom(kp, regs);
	if (vf && !READ_ONCE(sig_forced_now))
		hdr10p_as_hdr10((struct vframe_s *)vf);
	if (vf && (vf->flag & (VFRAME_FLAG_VIDEO_COMPOSER | VFRAME_FLAG_VIDEO_DRM)) && (vf->axis[2] || vf->axis[3]) &&
	    (READ_ONCE(swap_match) >= SWAP_CONFIRM || READ_ONCE(swap_trust))) {
		int k;

		for (k = 0; k < 4; k++)
			WRITE_ONCE(box_now[k], (int)vf->axis[k]);
	}
	if (!vf || (READ_ONCE(swap_match) < SWAP_CONFIRM && !READ_ONCE(swap_trust)) || pg_owns(vf))
		return 0;
	vi = get_current_vinfo();
	if (vf->source_type == VFRAME_SOURCE_TYPE_HDMI ? view_hd_whole(&g[0]) : gs_screen_vf(vf) && gs_view_v[0] > 0) {
		if (vf->source_type != VFRAME_SOURCE_TYPE_HDMI)	/* drawn as the whole screen: the zoom it was drawn with */
			for (i = 0; i < 10; i++)
				g[i] = gs_view_v[i];
		goto put;
	}
	g[0] = vf->width;
	g[1] = vf->height;
	if ((vf->type & VIDTYPE_COMPRESS) && vf->compWidth > g[0] && vf->compHeight > g[1]) {
		g[0] = vf->compWidth;
		g[1] = vf->compHeight;
	}
	if (vf->source_type == VFRAME_SOURCE_TYPE_HDMI) {	/* the input's crop rides in pic_mode */
		if ((vf->ratio_control & DISP_RATIO_ADAPTED_PICMODE) &&
		    (vf->pic_mode.screen_mode == 1 || vf->pic_mode.screen_mode == 16)) {
			/* 1 = FULL_STRETCH, 16 = NONLINEAR_T: both are ours, and the crop is in
			 * pic_mode's own fields either way */
			g[2] = vf->pic_mode.vs;
			g[3] = vf->pic_mode.hs;
			g[4] = vf->pic_mode.ve;
			g[5] = vf->pic_mode.he;
		}
	} else {
		memcpy(&g[2], vf->crop, sizeof(vf->crop));
		if (vf->flag & (VFRAME_FLAG_VIDEO_COMPOSER | VFRAME_FLAG_VIDEO_DRM))
			memcpy(&g[6], vf->axis, sizeof(vf->axis));
	}
	vi = get_current_vinfo();
put:
	if (vi) {
		g[10] = vi->width;
		g[11] = vi->height;
	}
	if (memcmp(g, vp_geom, sizeof(g)))
		memcpy(vp_geom, g, sizeof(g));
	return 0;
}

static struct kprobe swap_kp = {
	.symbol_name = "primary_swap_frame",
	.pre_handler = swap_pre,
};

/* Raises FireOS's hdr_priority_mode writes to hdr_prio_min: 1 hides DV from apps, which have no DV decoder here. */
static int hdr_prio_min;
module_param(hdr_prio_min, int, 0644);
static unsigned long hdr_prio_raised;
module_param(hdr_prio_raised, ulong, 0444);
static const char prio_str[3][3] = { "0\n", "1\n", "2\n" };

static int prio_pre(struct kprobe *kp, struct pt_regs *regs)
{
	const char *buf = (const char *)regs->regs[2];	/* (dev, attr, buf, count) */
	int min = READ_ONCE(hdr_prio_min);

	if (min < 1 || min > 2 || !buf || buf[0] < '0' || buf[0] > '2' || buf[0] - '0' >= min)
		return 0;
	regs->regs[2] = (unsigned long)prio_str[min];
	hdr_prio_raised++;
	return 0;
}

static struct kprobe prio_kp = {
	.symbol_name = "hdr_priority_mode_store",
	.pre_handler = prio_pre,
};
static int prio_kp_on;

/* quiet_audio_ms: drop HDMI-audio "unplugged" events for N ms (a mode change kills app audio); "plugged" always passes. */
#define HDMITX_AUDIO_EVENT_ID 3	/* hdmi_tx21/hdmi_tx_module.h enum hdmitx_event */
static unsigned long quiet_until;
static unsigned long quiet_held;
module_param(quiet_held, ulong, 0444);

static int quiet_set(const char *val, const struct kernel_param *kp)
{
	unsigned int ms;
	int ret = kstrtouint(val, 0, &ms);

	if (ret)
		return ret;
	WRITE_ONCE(quiet_until, jiffies + msecs_to_jiffies(min(ms, 10000u)));
	return 0;
}

static const struct kernel_param_ops quiet_ops = { .set = quiet_set, .get = param_get_uint };
static unsigned int quiet_audio_ms;
module_param_cb(quiet_audio_ms, &quiet_ops, &quiet_audio_ms, 0644);

/* test_audio_on: capture-rig test only, never set by the brain or any config. A sink without HDCP leaves Android's
 * HDMI audio switch at "unplugged"; 1 raises it and keeps it raised so a capture card gets the audio. */
static int test_audio_on;
static int test_audio_set(const char *val, const struct kernel_param *kp)
{
	void (*set_uevent)(int type, int val) = (void *)kallsyms_lookup_name("hdmitx21_set_uevent");
	int ret = param_set_int(val, kp);

	if (!ret && test_audio_on && set_uevent)
		set_uevent(HDMITX_AUDIO_EVENT_ID, 1);
	return ret;
}
static const struct kernel_param_ops test_audio_ops = { .set = test_audio_set, .get = param_get_int };
module_param_cb(test_audio_on, &test_audio_ops, &test_audio_on, 0644);

static int quiet_pre(struct kprobe *kp, struct pt_regs *regs)
{
	/* hdmitx21_set_uevent(type, val): x0 = type, x1 = val */
	if (regs->regs[0] == HDMITX_AUDIO_EVENT_ID && regs->regs[1] == 0 && READ_ONCE(test_audio_on)) {
		regs->regs[0] = 0;	/* test rig: the switch stays raised */
		return 0;
	}
	if (regs->regs[0] == HDMITX_AUDIO_EVENT_ID && regs->regs[1] == 0 &&
	    time_before(jiffies, READ_ONCE(quiet_until))) {
		regs->regs[0] = 0;	/* HDMITX_NONE_EVENT: the function returns at once */
		quiet_held++;
	}
	return 0;
}

static struct kprobe quiet_kp = {
	.symbol_name = "hdmitx21_set_uevent",
	.pre_handler = quiet_pre,
};
static int quiet_kp_on;

/* VD2's HDR stage has its own 128-bin max-RGB histogram, unused by FireOS; read per vsync (vd2la=1). */
#define VD2_HDR2_HIST_CTRL_R 0x388d
#define VD2_HDR2_HIST_RD_2_R 0x386d
#define VD2_HDR_IN_SIZE_R 0x1a58	/* T7 (not VPP_VD2_HDR_IN_SIZE 0x1df0) */
extern int aml_read_vcbus(unsigned int reg);
extern void aml_write_vcbus(unsigned int reg, unsigned int val);
static int vd2la;
module_param(vd2la, int, 0644);
static u32 vd2_hist[128];
static unsigned int vd2_total, vd2_top, vd2_size, vd2_reads;
module_param(vd2_total, uint, 0444);
module_param(vd2_top, uint, 0444);
module_param(vd2_size, uint, 0444);
module_param(vd2_reads, uint, 0444);

static void feed_vsync(bool have_hist);
static void bars_vsync(void);

/* VD2's histogram of the field just scanned: true when read */
static bool vd2_read(void)
{
	int size, w, h, i, top = 0;
	u32 total = 0, cols;

	if (!READ_ONCE(vd2la))
		return false;
	size = aml_read_vcbus(VD2_HDR_IN_SIZE_R);
	w = size & 0x1fff;
	h = (size >> 16) & 0x1fff;
	vd2_size = size;
	if (size < 0 || !w || !h)
		return false;
	{	/* VD2 has the whole frame: the columns on screen (start << 16 | end), as the rows */
		u32 l = (u32)READ_ONCE(vis_l) * w / 10000, r = (u32)READ_ONCE(vis_r) * w / 10000;

		cols = l + r + 16 < (u32)w ? l << 16 | (w - r - 1) : (u32)w - 1;
	}
	if (aml_read_vcbus(VD2_HDR2_HIST_CTRL_R + 1) != cols || aml_read_vcbus(VD2_HDR2_HIST_CTRL_R + 2) != subs_window(h, false) ||
	    (aml_read_vcbus(VD2_HDR2_HIST_CTRL_R) & 0x17) != 0x10) {
		aml_write_vcbus(VD2_HDR2_HIST_CTRL_R + 1, cols);
		aml_write_vcbus(VD2_HDR2_HIST_CTRL_R + 2, subs_window(h, false));
		aml_write_vcbus(VD2_HDR2_HIST_CTRL_R, (1 << 4) | 0);	/* on, max(R,G,B) */
		return false;
	}
	for (i = 0; i < 128; i++) {
		u32 c = aml_read_vcbus(VD2_HDR2_HIST_CTRL_R);

		aml_write_vcbus(VD2_HDR2_HIST_CTRL_R, (c & ~(0xffu << 16)) | (i << 16));
		vd2_hist[i] = aml_read_vcbus(VD2_HDR2_HIST_RD_2_R);
		total += vd2_hist[i];
		if (vd2_hist[i])
			top = i;
	}
	vd2_total = total;
	vd2_top = top;
	vd2_reads++;
	return true;
}

/* LLDV (lldv=1): core1 puts Dolby IPT-PQ on VD1, core3 bypassed; VD1's HDR stage takes Dolby's matrices, then our curve. */
#define VD1_HDR2_MATRIXI_COEF00_01_R	0x3802
#define VD1_HDR2_MATRIXI_PRE_OFFSET0_1_R	0x380c
#define VD1_HDR2_GMUT_COEF0_R		0x3831
static int lldv;
module_param(lldv, int, 0644);
static unsigned long lldv_setups, lldv_frames, lldv_ns, lldv_src_max, lldv_src_min;
module_param(lldv_setups, ulong, 0444);
module_param(lldv_frames, ulong, 0444);
module_param(lldv_ns, ulong, 0444);	/* time in the vsync work, for its cost */
/* exactly the kernel's types: with CFI a call through any other pointer type panics */
struct matrix_s;
enum hdr_hist_sel {
	HIST_E_RGBMAX = 0,
	HIST_E_LUMA = 1,
	HIST_E_SAT = 2,
	HIST_O_BEFORE = 4,
	HIST_O_AFTER = 6,
	HIST_MAX
};
static enum hdr_process_sel (*hdr_func_p)(enum hdr_module_sel m, enum hdr_process_sel s, struct vinfo_s *vinfo,
					  struct matrix_s *gmt, enum vpp_index v);
static void (*get_hist_p)(enum vd_path_e vd_path, enum hdr_hist_sel hist_sel);
static bool (*amdv_on_p)(void);
/* IPT -> L'M'S' (core3 d2c / 16384), 1.0 = 1024, I's limited range (64, 876/1024) undone */
static int lldv_mtxi[12] = { 1197, 21, 133, 1197, -21, -133, 1197, 1341, -384, -64, -512, -512 };
static int lldv_mtxi_n = 12;
module_param_array_named(lldv_m, lldv_mtxi, int, &lldv_mtxi_n, 0644);	/* 9 coefficients, then the 3 input offsets */
/* LMS -> BT.2020 RGB (core3 b2a / 8192), 1.0 = 256 (rows sum to 256) */
static int lldv_gmut[9] = { 880, -642, 18, -203, 508, -49, -7, -25, 288 };
static int lldv_gmut_n = 9;
module_param_array_named(lldv_g, lldv_gmut, int, &lldv_gmut_n, 0644);	/* override, 1.0 = 256 */
/* enum hdr_hist_sel: 0 input max(R,G,B), 4/6 before/after the curve stage */
static int lldv_hsel;
module_param(lldv_hsel, int, 0644);
/* 1: let look-ahead curves in (they measure the base layer, not Dolby's composed picture) */
static int lldv_ahead = 1;
module_param(lldv_ahead, int, 0644);
static u32 la_disp_pts;
static u64 la_disp_t;
static u32 lldv_pts;	/* the frame the Dolby driver last put up on VD1 */
static bool lldv_calling;	/* the hook is running for LLDV's vsync work */
static int lldv_gate = 1;	/* 0: a curve every vsync */
/* test: VPP (address, value) pairs written each LLDV vsync; only 0x3200-0x32ff and 0x39a0-0x39bf */
static int lldv_vregs[32];
static int lldv_vregs_n;
module_param_array_named(lldv_vregs, lldv_vregs, int, &lldv_vregs_n, 0644);
module_param(lldv_gate, int, 0644);
static unsigned long lldv_nobuf, lldv_newbuf;
module_param(lldv_nobuf, ulong, 0444);
module_param(lldv_newbuf, ulong, 0444);

/* HDR10 out (hdr_out=1): while the stage tone maps, the output table is PQ at the display's peak; menus via SDR_HDR. */
static int hdr_out;
module_param(hdr_out, int, 0644);
static int hdr_out_max = 1000;	/* nits: mastering peak and MaxCLL told */
module_param(hdr_out_max, int, 0644);
static int hdr_out_min = 50;	/* 0.0001 nits: mastering black */
module_param(hdr_out_min, int, 0644);
static int hdr_osd_nits = 203;	/* a change sets the menus' layers up again */
module_param(hdr_osd_nits, int, 0644);
static int hdr_out_now;		/* 1 while the output is HDR10 */
module_param(hdr_out_now, int, 0444);
static unsigned long hdr_out_pkts, hdr_osd_sets, hdr_osd_rw;
module_param(hdr_out_pkts, ulong, 0444);
module_param(hdr_osd_sets, ulong, 0444);
module_param(hdr_osd_rw, ulong, 0444);
static u32 vd1_sel;		/* VD1's mode as amvecm last set it */
static int osd_pq, osd_pq_nits;	/* the menus' layers as last set: 1 PQ */

static bool hdr_tm(void)
{
	return (READ_ONCE(vd1_sel) & (HDR_SDR | HLG_SDR)) || (READ_ONCE(lldv) && amdv_on_p && amdv_on_p());
}

static bool hdr_out_on(void)
{
	return READ_ONCE(hdr_out) && hdr_tm();
}

/* HDR_SDR with Dolby's matrices: the driver's IPT_SDR shifts the curve stage's input. */
static void lldv_setup(void)
{
	const int *m = lldv_mtxi, *g = lldv_gmut;

	hdr_func_p(VD1_HDR, HDR_SDR, get_current_vinfo(), NULL, VPP_TOP0);
	hdr_func_p(OSD1_HDR, HDR_BYPASS | RGB_OSD, get_current_vinfo(), NULL, VPP_TOP0);
	osd_pq = 0;	/* HDR10 out sets the menus up again on the next vsync */
	/* 13-bit signed fields (the HDR10 baseline reads -64 as 0x1fc0) */
	VSYNC_WR_MPEG_REG(VD1_HDR2_MATRIXI_COEF00_01_R, ((m[0] & 0x1fff) << 16) | (m[1] & 0x1fff));
	VSYNC_WR_MPEG_REG(VD1_HDR2_MATRIXI_COEF00_01_R + 1, ((m[2] & 0x1fff) << 16) | (m[3] & 0x1fff));
	VSYNC_WR_MPEG_REG(VD1_HDR2_MATRIXI_COEF00_01_R + 2, ((m[4] & 0x1fff) << 16) | (m[5] & 0x1fff));
	VSYNC_WR_MPEG_REG(VD1_HDR2_MATRIXI_COEF00_01_R + 3, ((m[6] & 0x1fff) << 16) | (m[7] & 0x1fff));
	VSYNC_WR_MPEG_REG(VD1_HDR2_MATRIXI_COEF00_01_R + 4, m[8] & 0x1fff);
	VSYNC_WR_MPEG_REG(VD1_HDR2_MATRIXI_PRE_OFFSET0_1_R, ((m[9] & 0x1fff) << 16) | (m[10] & 0x1fff));
	VSYNC_WR_MPEG_REG(VD1_HDR2_MATRIXI_PRE_OFFSET0_1_R + 1, m[11] & 0x1fff);
	VSYNC_WR_MPEG_REG(VD1_HDR2_GMUT_COEF0_R, (g[1] & 0xffff) << 16 | (g[0] & 0xffff));
	VSYNC_WR_MPEG_REG(VD1_HDR2_GMUT_COEF0_R + 1, (g[3] & 0xffff) << 16 | (g[2] & 0xffff));
	VSYNC_WR_MPEG_REG(VD1_HDR2_GMUT_COEF0_R + 2, (g[5] & 0xffff) << 16 | (g[4] & 0xffff));
	VSYNC_WR_MPEG_REG(VD1_HDR2_GMUT_COEF0_R + 3, (g[7] & 0xffff) << 16 | (g[6] & 0xffff));
	VSYNC_WR_MPEG_REG(VD1_HDR2_GMUT_COEF0_R + 4, g[8] & 0xffff);
	lldv_setups++;
}

/* The Dolby driver mutes via the VPP clip window and lifts it only in core3 set-up, which LLDV bypasses. */
#define VPP_CLIP_MISC0_R	0x1dd9
#define VPP_CLIP_MISC1_R	0x1dda
static int (*output_mute_p)(void);
static unsigned long lldv_unmutes;
module_param(lldv_unmutes, ulong, 0444);
static void lldv_unmute(void)
{
	if (!output_mute_p || output_mute_p() != 0)	/* only when known to be VIDEO_MUTE_OFF */
		return;
	if ((u32)aml_read_vcbus(VPP_CLIP_MISC0_R) != 0x3fffffff || aml_read_vcbus(VPP_CLIP_MISC1_R)) {
		VSYNC_WR_MPEG_REG(VPP_CLIP_MISC0_R, 0x3fffffff);
		VSYNC_WR_MPEG_REG(VPP_CLIP_MISC1_R, 0);
		lldv_unmutes++;
	}
}

/* defined with the HDMI packet probe, below */
static int lldv_pkt_kp_on;
static unsigned long lldv_pkt_next;
static bool lldv_pkt_gave_up;	/* a real failure (not "HDMI not up"): no more retries */
static struct work_struct lldv_pkt_work;

/* so a matrix change is set up again, even while paused */
static u32 lldv_sig(void)
{
	u32 h = 2166136261u;
	int i;

	for (i = 0; i < 12; i++)
		h = (h ^ (u32)lldv_mtxi[i]) * 16777619u;
	for (i = 0; i < 9; i++)
		h = (h ^ (u32)lldv_gmut[i]) * 16777619u;
	return (h ^ (u32)READ_ONCE(lldv_hsel)) * 16777619u;
}

/* Under DV get_cur_dispbuf doesn't change per frame; both probes in case LTO inlined one; lldv_fsrc 1 toggle, 2 metadata, 0 screen. */
static unsigned long lldv_tog_frames, lldv_upd_frames;
module_param(lldv_tog_frames, ulong, 0444);
module_param(lldv_upd_frames, ulong, 0444);
static int lldv_fsrc;
module_param(lldv_fsrc, int, 0444);
static void lldv_note(struct pt_regs *regs)
{
	const struct vframe_s *vf = (const struct vframe_s *)regs->regs[0];
	u32 pts;

	if (READ_ONCE(lldv) && !probe_kernel_read(&pts, &vf->pts, sizeof(pts)) && pts)
		WRITE_ONCE(lldv_pts, pts);
}
static int lldv_tog_pre(struct kprobe *kp, struct pt_regs *regs)
{
	if (regs->regs[0] && !regs->regs[1] && (regs->regs[2] & 0xff)) {	/* a frame, VD1_PATH, new */
		WRITE_ONCE(lldv_tog_frames, lldv_tog_frames + 1);
		lldv_note(regs);
	}
	return 0;
}
static int lldv_upd_pre(struct kprobe *kp, struct pt_regs *regs)
{
	if (regs->regs[0] && !regs->regs[1] && !(regs->regs[2] & 0xff)) {	/* a frame, VD1_PATH, not a drop */
		WRITE_ONCE(lldv_upd_frames, lldv_upd_frames + 1);
		lldv_note(regs);
	}
	return 0;
}
static struct kprobe lldv_tog_kp = { .symbol_name = "dv_toggle_frame", .pre_handler = lldv_tog_pre };
static struct kprobe lldv_upd_kp = { .symbol_name = "amdv_update_metadata", .pre_handler = lldv_upd_pre };
static int lldv_tog_kp_on, lldv_upd_kp_on;

/* how the Dolby driver takes HDMI-in low-latency DV: 1 as HDR10, 0 as LLDV via core1, -1 unknown */
static int hdmi_ll_hdr10_get(char *buf, const struct kernel_param *kp)
{
	bool (*f)(void) = (void *)kallsyms_lookup_name("is_hdmi_ll_as_hdr10");

	return sprintf(buf, "%d\n", f ? (int)f() : -1);
}
static const struct kernel_param_ops hdmi_ll_hdr10_ops = { .get = hdmi_ll_hdr10_get };
module_param_cb(hdmi_ll_hdr10, &hdmi_ll_hdr10_ops, NULL, 0444);

static void lldv_vsync(void)
{
	static struct vframe_master_display_colour_s md;
	static u32 applied;
	static u64 seen_t;
	static int pending;
	const u32 want = ((u32)(lldv_mtxi[0] & 0x1fff) << 16) | (lldv_mtxi[1] & 0x1fff);
	u64 t0, dt;
	int hs;

	if (!READ_ONCE(lldv) || !hdr_func_p || !get_hist_p || !amdv_on_p || !dyn_proc || !tm_update)
		return;
	if (!amdv_on_p()) {
		WRITE_ONCE(lldv_src_max, 0);	/* the next title's range is read afresh */
		return;
	}
	lldv_unmute();
	/* retry the packet probe from a work item (can't register here), at most every 5 s */
	if (!READ_ONCE(lldv_pkt_kp_on) && !READ_ONCE(lldv_pkt_gave_up) && time_after(jiffies, lldv_pkt_next)) {
		lldv_pkt_next = jiffies + 5 * HZ;
		schedule_work(&lldv_pkt_work);
	}
	/* the Dolby driver and amvecm put the stage back in bypass: set up again whenever ours isn't there */
	if (applied != lldv_sig() || (u32)aml_read_vcbus(VD1_HDR2_MATRIXI_COEF00_01_R) != want ||
	    (u32)aml_read_vcbus(VD1_HDR2_MATRIXI_PRE_OFFSET0_1_R) !=
	    (((u32)(lldv_mtxi[9] & 0x1fff) << 16) | (lldv_mtxi[10] & 0x1fff))) {
		applied = lldv_sig();
		lldv_setup();
		pending = 1;
		return;	/* the setup goes out with this vsync's batch; the curve from the next */
	}
	/* one curve per film frame, on the vsync after it went up on VD1 (its histogram is then in) */
	{
		const unsigned long tf = READ_ONCE(lldv_tog_frames), uf = READ_ONCE(lldv_upd_frames);
		const struct vframe_s *cur;

		if (tf) {
			dt = tf | (1ull << 63);
			lldv_fsrc = 1;
		} else if (uf) {
			dt = uf | (1ull << 62);
			lldv_fsrc = 2;
		} else {
			cur = get_dispbuf ? get_dispbuf() : NULL;
			dt = cur ? ((u64)(unsigned long)cur ^ ((u64)cur->pts << 1)) : 0;
			lldv_fsrc = 0;
		}
	}
	if (!dt)
		lldv_nobuf++;
	/* curve the previous vsync's new frame (at 24p on 24 Hz every vsync has one) */
	{
		const int newf = dt != seen_t;
		int run;

		if (newf) {
			seen_t = dt;
			lldv_newbuf++;
		}
		run = pending || (newf && READ_ONCE(lldv_ahead)) || !READ_ONCE(lldv_gate);
		pending = newf;
		if (!run)
			return;
	}
	t0 = ktime_get_ns();
	hs = READ_ONCE(lldv_hsel);
	get_hist_p(VD1_PATH, hs == 4 ? HIST_O_BEFORE : hs == 6 ? HIST_O_AFTER : HIST_E_RGBMAX);
	md.present_flag = 1;
	md.luminance[0] = 10000;
	{
		int k;

		for (k = 0; k + 1 < READ_ONCE(lldv_vregs_n); k += 2) {
			u32 a = (u32)lldv_vregs[k];

			if ((a >= 0x3200 && a < 0x3300) || (a >= 0x39a0 && a < 0x39c0) ||
			    (a >= 0x1d6a && a <= 0x1d6e) || a == 0x1da1 || a == 0x39d0)	/* gain/offset, VE enable, 3D LUT on */
				VSYNC_WR_MPEG_REG(a, (u32)lldv_vregs[k + 1]);
		}
	}
	if (READ_ONCE(lldv_ahead) && READ_ONCE(lldv_pts)) {	/* the look-ahead's curve for the frame on VD1 */
		WRITE_ONCE(la_disp_pts, READ_ONCE(lldv_pts));
		WRITE_ONCE(la_disp_t, ktime_get_ns());
	}
	WRITE_ONCE(lldv_calling, true);
	dyn_proc(&md);
	WRITE_ONCE(lldv_calling, false);
	tm_update(VD1_HDR, HDR_SDR, VPP_TOP0);
	lldv_ns += ktime_get_ns() - t0;
	lldv_frames++;
}

/* Dolby's library hard-codes an HDR10 target of 1000 nits (nits << 18); mapping is identity only at the title's own range. */
#include "pq12_nits.h"
#define DV_SIG_OFF	0x114		/* set_default_target_param: "mov w0, wzr" */
#define DV_SIG_INSN	0x2a1f03e0
#define DV_PRI_IDX	0x4d94		/* primary input index, from the src_param_t array */
#define DV_SRC_LEN	0xa0
#define DV_SRC_P_MD	0x38
static int lldv_tmax;			/* nits; 0: the title's mastering range */
module_param(lldv_tmax, int, 0644);
static unsigned long lldv_cp_calls, lldv_cp_misses;
module_param(lldv_cp_calls, ulong, 0444);	/* targets replaced */
module_param(lldv_cp_misses, ulong, 0444);	/* no metadata: the stock target */
module_param(lldv_src_max, ulong, 0444);	/* source_max_PQ, 12-bit code */
module_param(lldv_src_min, ulong, 0444);	/* source_min_PQ */
/* the frame's Dolby metadata (12-bit PQ): level 1 min, max and avg of max(R,G,B) per shot, level 4's per-frame average */
static u32 lldv_l1_min, lldv_l1_max, lldv_l1_avg, lldv_l4_pq;
static unsigned long lldv_md_jiffies;
module_param(lldv_l1_min, uint, 0444);
module_param(lldv_l1_max, uint, 0444);
module_param(lldv_l1_avg, uint, 0444);
module_param(lldv_l4_pq, uint, 0444);
static int lldv_md = 1;	/* protected Dolby Vision: the histogram made from that metadata */
module_param(lldv_md, int, 0644);

static void dvm_note(u32 kind, u32 pts, u32 mn, u32 mx, u32 av, u32 an);

/* extension blocks follow the header at 0x47, each: length (4, big-endian), level (1), payload */
static void lldv_md_parse(const u8 *b, int n)
{
	u32 mn = 0, mx = 0, av = 0, an = 0;
	int o = 0x47;

	while (o + 5 <= n) {
		const u32 len = (u32)b[o] << 24 | b[o + 1] << 16 | b[o + 2] << 8 | b[o + 3];

		if (!len || len > 32 || o + 5 + (int)len > n)
			break;
		if (b[o + 4] == 1 && len >= 6) {
			mn = (b[o + 5] << 8 | b[o + 6]) & 0xfff;
			mx = (b[o + 7] << 8 | b[o + 8]) & 0xfff;
			av = (b[o + 9] << 8 | b[o + 10]) & 0xfff;
		} else if (b[o + 4] == 4 && len >= 4) {
			an = (b[o + 5] << 8 | b[o + 6]) & 0xfff;
		}
		o += 5 + len;
	}
	if (mx <= mn)
		return;
	WRITE_ONCE(lldv_l1_min, mn);
	WRITE_ONCE(lldv_l1_max, mx);
	WRITE_ONCE(lldv_l1_avg, av);
	WRITE_ONCE(lldv_l4_pq, an);
	WRITE_ONCE(lldv_md_jiffies, jiffies | 1);
	dvm_note(2, READ_ONCE(lldv_pts), mn, mx, av, an);
}

/* x2 = src_param_t[]; DM metadata holds 12-bit PQ min/max big-endian at +0x40 */
static int lldv_md_pre(struct kprobe *kp, struct pt_regs *regs)
{
	unsigned long src = regs->regs[2];
	struct module *mod;
	u8 *md = NULL, b[4];
	int idx;

	if (!READ_ONCE(lldv))
		return 0;
	mod = __module_address(src);
	if (!mod || strcmp(mod->name, "dovi") ||
	    probe_kernel_read(&idx, (void *)(src + DV_PRI_IDX), 4) || idx < 0 || idx > 2 ||
	    probe_kernel_read(&md, (void *)(src + idx * DV_SRC_LEN + DV_SRC_P_MD), 8) || !md ||
	    probe_kernel_read(b, md + 0x40, 4))
		return 0;
	WRITE_ONCE(lldv_src_min, (b[0] << 8 | b[1]) & 0xfff);
	WRITE_ONCE(lldv_src_max, (b[2] << 8 | b[3]) & 0xfff);
	{
		u8 blk[256];

		if (!probe_kernel_read(blk, md, sizeof(blk)))
			lldv_md_parse(blk, sizeof(blk));
	}
	return 0;
}

/* set_default_target_param's last step: the target (x19) */
static int lldv_cp_pre(struct kprobe *kp, struct pt_regs *regs)
{
	u32 *t = (u32 *)regs->regs[19];	/* target_param_t: ..., +0x10 min, +0x14 max */
	unsigned long mx = READ_ONCE(lldv_src_max), mn = READ_ONCE(lldv_src_min);
	int fixed = READ_ONCE(lldv_tmax);

	if (!READ_ONCE(lldv) || !t || t[5] != (1000u << 18))
		return 0;
	if (fixed > 0) {
		t[5] = (u32)clamp(fixed, 100, 10000) << 18;
	} else if (mx > mn && mx >= 2081 && mx < 4096) {	/* a real master: 100 nits or more */
		t[5] = pq12_nits[mx];
		t[4] = pq12_nits[mn];
	} else {
		lldv_cp_misses++;		/* nothing read yet: the stock target */
		return 0;
	}
	lldv_cp_calls++;
	return 0;
}

static struct kprobe lldv_cp_kp = {
	.symbol_name = "set_default_target_param",
	.offset = DV_SIG_OFF,
	.pre_handler = lldv_cp_pre,
};
static struct kprobe lldv_md_kp = {
	.symbol_name = "commit_reg",
	.pre_handler = lldv_md_pre,
};
static int lldv_cp_kp_on;

/* Under LLDV Dolby's PQ infoframe becomes BT.2020 + gamma; address from vout_device (two static copies share the name). */
static unsigned long lldv_pkts;
module_param(lldv_pkts, ulong, 0444);
static struct master_display_info_s hdr_md, hdr_md_w;
static void hdr_md_fill(struct master_display_info_s *d);
static int lldv_pkt_pre(struct kprobe *kp, struct pt_regs *regs)
{
	struct master_display_info_s *d = (struct master_display_info_s *)regs->regs[0];

	if (d && d != &hdr_md_w && hdr_out_on()) {
		hdr_md_fill(&hdr_md);
		regs->regs[0] = (unsigned long)&hdr_md;
		hdr_out_pkts++;
		return 0;
	}
	if (!READ_ONCE(lldv) || !d || !amdv_on_p || !amdv_on_p())
		return 0;
	if (((d->features >> 8) & 0xff) == 0x10) {	/* SMPTE ST 2084 */
		d->features = (d->features & ~0xffff00u) | (9u << 16) | (1u << 8);
		lldv_pkts++;
	}
	return 0;
}
static struct kprobe lldv_pkt_kp = { .pre_handler = lldv_pkt_pre };
static int lldv_pkt_kp_on;

static void lldv_pkt_register(void)
{
	const struct vinfo_s *vi = get_current_vinfo();
	char name[KSYM_SYMBOL_LEN];

	if (READ_ONCE(lldv_pkt_kp_on))
		return;
	if (!vi || !vi->vout_device || !vi->vout_device->fresh_tx_hdr_pkt) {
		pr_info("cubevp: HDR packet probe waits: HDMI not up (tried again when needed)\n");
		return;
	}
	sprint_symbol(name, (unsigned long)vi->vout_device->fresh_tx_hdr_pkt);
	if (strncmp(name, "hdmitx_set_drm_pkt", 18)) {
		pr_info("cubevp: no HDR packet probe (%s): not retried\n", name);
		WRITE_ONCE(lldv_pkt_gave_up, true);
		return;
	}
	lldv_pkt_kp.addr = (kprobe_opcode_t *)vi->vout_device->fresh_tx_hdr_pkt;
	WRITE_ONCE(lldv_pkt_kp_on, !register_kprobe(&lldv_pkt_kp));
	if (!lldv_pkt_kp_on)
		WRITE_ONCE(lldv_pkt_gave_up, true);
	pr_info("cubevp: HDR packet probe %s\n", lldv_pkt_kp_on ? "on" : "failed: not retried");
}
static DEFINE_MUTEX(lldv_pkt_mutex);
static void lldv_pkt_work_fn(struct work_struct *w)
{
	mutex_lock(&lldv_pkt_mutex);
	lldv_pkt_register();
	mutex_unlock(&lldv_pkt_mutex);
}

/* source's mastering primaries (BT.2020 without), our peak and black, MaxCLL = peak */
static void hdr_md_fill(struct master_display_info_s *d)
{
	static const u32 p2020[3][2] = { { 8500, 39850 }, { 6550, 2300 }, { 35400, 14600 } };	/* G, B, R */
	const struct vframe_s *vf = get_dispbuf ? get_dispbuf() : NULL;
	const struct vframe_master_display_colour_s *m = vf ? &vf->prop.master_display_colour : NULL;
	u32 mx = clamp(READ_ONCE(hdr_out_max), 100, 10000);

	memset(d, 0, sizeof(*d));
	d->present_flag = 1;
	d->features = (1u << 29) | (5u << 26) | (1u << 24) | (9u << 16) | (16u << 8) | 10;
	if (m && (m->present_flag & 1) && m->primaries[2][0] && m->white_point[0]) {
		memcpy(d->primaries, m->primaries, sizeof(d->primaries));
		memcpy(d->white_point, m->white_point, sizeof(d->white_point));
	} else {
		memcpy(d->primaries, p2020, sizeof(d->primaries));
		d->white_point[0] = 15635;
		d->white_point[1] = 16450;
	}
	d->luminance[0] = mx;
	d->luminance[1] = clamp(READ_ONCE(hdr_out_min), 1, 65535);
	d->max_content = mx;
	if (m && m->content_light_level.present_flag && m->content_light_level.max_pic_average)
		d->max_frame_average = min(m->content_light_level.max_pic_average, mx);
}

/* remembers VD1's mode; with HDR10 out, the menus' layers get SDR_HDR instead of bypass */
static int hf_pre(struct kprobe *kp, struct pt_regs *regs)
{
	u32 m = (u32)regs->regs[0], sel = (u32)regs->regs[1];

	if (m == VD1_HDR) {
		WRITE_ONCE(vd1_sel, sel);
	} else if ((m == OSD1_HDR || m == OSD2_HDR || m == OSD3_HDR) && (sel & HDR_BYPASS) && hdr_out_on()) {
		regs->regs[1] = (sel & ~(u32)(PROCESS_MAX - 1)) | SDR_HDR;
		hdr_osd_rw++;
	}
	return 0;
}
static struct kprobe hf_kp = { .symbol_name = "hdr_func", .pre_handler = hf_pre };
static int hf_kp_on;

/* VD1's output matrix (R'G'B' -> limited Y'CbCr, 13-bit signed, Y' x 219/256) */
#define VD1_HDR2_MATRIXO_COEF00_01_R	0x380e
static const int mtxo_2020[9] = { 230, 594, 52, -125, -323, 448, 448, -412, -36 };
static const int mtxo_709[9] = { 186, 627, 63, -103, -345, 448, 448, -407, -41 };
static bool mtxo_ours;

static u32 mtxo_word(const int *c, int i)
{
	return ((u32)c[i] << 16) | ((u32)c[i + 1] & 0x1fff);
}

static void write_mtxo(const int *c)
{
	VSYNC_WR_MPEG_REG(VD1_HDR2_MATRIXO_COEF00_01_R, mtxo_word(c, 0));
	VSYNC_WR_MPEG_REG(VD1_HDR2_MATRIXO_COEF00_01_R + 1, mtxo_word(c, 2));
	VSYNC_WR_MPEG_REG(VD1_HDR2_MATRIXO_COEF00_01_R + 2, mtxo_word(c, 4));
	VSYNC_WR_MPEG_REG(VD1_HDR2_MATRIXO_COEF00_01_R + 3, mtxo_word(c, 6));
	VSYNC_WR_MPEG_REG(VD1_HDR2_MATRIXO_COEF00_01_R + 4, (u32)c[8] & 0x1fff);
}

static unsigned long hdr_pkt_next;
static void hdr_out_vsync(void)
{
	const int on = hdr_out_on(), nits = READ_ONCE(hdr_osd_nits);
	struct vinfo_s *vi;

	WRITE_ONCE(hdr_out_now, on);
	if (!hdr_func_p)
		return;
	if (READ_ONCE(hdr_out) && !READ_ONCE(lldv_pkt_kp_on) && !READ_ONCE(lldv_pkt_gave_up) &&
	    time_after(jiffies, hdr_pkt_next)) {
		hdr_pkt_next = jiffies + 5 * HZ;
		schedule_work(&lldv_pkt_work);
	}
	if (on) {
		if ((u32)aml_read_vcbus(VD1_HDR2_MATRIXO_COEF00_01_R) != mtxo_word(mtxo_2020, 0)) {
			write_mtxo(mtxo_2020);
			mtxo_ours = true;
		}
	} else if (mtxo_ours) {
		if (hdr_tm())
			write_mtxo(mtxo_709);
		mtxo_ours = false;
	}
	if (on == osd_pq && (!on || nits == osd_pq_nits))
		return;
	vi = get_current_vinfo();
	hdr_func_p(OSD1_HDR, (on ? SDR_HDR : HDR_BYPASS) | RGB_OSD, vi, NULL, VPP_TOP0);
	hdr_func_p(OSD2_HDR, (on ? SDR_HDR : HDR_BYPASS) | RGB_OSD, vi, NULL, VPP_TOP0);
	hdr_func_p(OSD3_HDR, (on ? SDR_HDR : HDR_BYPASS) | RGB_OSD, vi, NULL, VPP_TOP0);
	osd_pq = on;
	osd_pq_nits = nits;
	hdr_osd_sets++;
}

/* once a second: follow a mid-film setting change, resend if the driver dropped the packet */
static bool hdr_pkt_sent;
static void hdr_out_check(void)
{
	static const struct master_display_info_s sdr = {
		.features = (1u << 29) | (5u << 26) | (1u << 24) | (1u << 16) | (1u << 8) | 1,
	};
	struct hdmitx_dev *hdev = get_hdmitx21_device();
	const struct vinfo_s *vi = get_current_vinfo();
	bool on = hdr_out_on();

	if (!hdev || !hdev->ready || !vi || !vi->vout_device || !vi->vout_device->fresh_tx_hdr_pkt)
		return;
	if (on && hdev->hdr_transfer_feature != T_SMPTE_ST_2084) {
		hdr_md_fill(&hdr_md_w);
		vi->vout_device->fresh_tx_hdr_pkt(&hdr_md_w);
	} else if (!on && hdr_pkt_sent && hdr_tm() && hdev->hdr_transfer_feature == T_SMPTE_ST_2084 &&
		   !(READ_ONCE(lldv) && amdv_on_p && amdv_on_p())) {	/* still ours: the stage tone maps */
		struct master_display_info_s d = sdr;

		vi->vout_device->fresh_tx_hdr_pkt(&d);
	}
	hdr_pkt_sent = on;
}

static int lldv_cp_register(void)
{
	unsigned long a = kallsyms_lookup_name("set_default_target_param");

	if (!a || *(u32 *)(a + DV_SIG_OFF) != DV_SIG_INSN) {
		pr_info("cubevp: no LLDV target probe (Dolby library %s)\n", a ? "differs" : "not loaded");
		return 0;
	}
	if (register_kprobe(&lldv_md_kp))
		return 0;
	if (register_kprobe(&lldv_cp_kp)) {
		unregister_kprobe(&lldv_md_kp);
		return 0;
	}
	return 1;
}

static int vd2_pre(struct kprobe *kp, struct pt_regs *regs)
{
	feed_vsync(vd2_read());
	bars_vsync();
	lldv_vsync();
	hdr_out_vsync();
	return 0;
}

/* vd2mirror=1: VD2 under VD1 fed VD1's frame; VD2's get_hist is skipped, as it feeds VD1's shared history. */
#define VD2_PATH_ID 1	/* amvecm.h enum vd_path_e */
/* video_sink exports (video.c), not all in its header */
extern u32 set_blackout_pip_policy(int policy);
extern void set_video_zorder(u32 zorder, u32 index);
extern s32 set_video_path_select(const char *recv_name, u8 layer_id);
static int vd2mirror;
static unsigned long vd2_hist_skips;
module_param(vd2_hist_skips, ulong, 0444);
static void (*global_output)(u32 index, u32 val);

static int vd2mirror_set(const char *val, const struct kernel_param *kp)
{
	int on, ret = kstrtoint(val, 0, &on);

	if (ret)
		return ret;
	on = !!on;
	if (on == vd2mirror)
		return 0;
	if (!global_output)
		global_output = (void *)kallsyms_lookup_name("video_set_global_output");
	if (!global_output)
		return -ENOENT;
	if (on) {
		set_blackout_pip_policy(1);	/* a stopped feed blacks VD2 out, never keeps (copies) a frame */
		set_video_zorder(0, 1);	/* under VD1 whatever its z-order */
		WRITE_ONCE(vd2mirror, 1);
		global_output(1, 1);
		set_video_path_select("amvideo", 1);
	} else {
		set_video_path_select("default", 1);
		global_output(1, 0);
		set_video_zorder(126, 1);
		set_blackout_pip_policy(0);
		WRITE_ONCE(vd2mirror, 0);
	}
	pr_info("cubevp: VD2 mirror %s\n", on ? "on (under VD1)" : "off");
	return 0;
}

static const struct kernel_param_ops vd2mirror_ops = { .set = vd2mirror_set, .get = param_get_int };
module_param_cb(vd2mirror, &vd2mirror_ops, &vd2mirror, 0644);

/* vd2feed=1: decoder frames go to a hidden VD2 via provider "cubevp_la"; its histogram is published vd2lag vsyncs later. */
#define FEED_Q 8
#define FEED_HELD 8	/* copies VD2 may still hold: cur_pipbuf, the RDMA one, spares */
#define FEED_IDLE 30	/* idle vsyncs before re-registering, so VD2 drops its frame before the decoder frees it */
#define FEED_LATE 15000	/* 90 kHz: ~4 film frames */
#define FEED_KEEP 3
static unsigned int feed_takes, feed_minq = 8;
static bool helpers_on;		/* VD2 (and VD3) given output by feed_vsync */
static unsigned int shown_vsyncs;	/* vsyncs since they were last given output */
static int vd3bars;		/* the bar finder on VD3 (below) */
static unsigned long helper_hides;
module_param(helper_hides, ulong, 0444);
static u32 la_disp_pts;	/* the frame on screen (defined with the display tap) */
static u64 la_disp_t;
static int vd2feed, vd2lag = 2;
module_param(vd2lag, int, 0644);
static unsigned long feed_queued, feed_given, feed_dropped, feed_published, feed_resets, feed_peeked;
module_param(feed_peeked, ulong, 0444);
module_param(feed_queued, ulong, 0444);
module_param(feed_given, ulong, 0444);
module_param(feed_dropped, ulong, 0444);
module_param(feed_published, ulong, 0444);
module_param(feed_resets, ulong, 0444);
static struct vframe_s feed_q[FEED_Q], feed_held[FEED_HELD];
static unsigned int feed_qh, feed_qt, feed_hn;
static bool feed_given_now;	/* one frame a vsync: VD2's pick keeps only the last */
static u32 feed_pts_now, feed_pts_ago[4];
static unsigned int feed_idle;
static bool feed_reg, feed_active;	/* active: a frame given since the last reset */
static DEFINE_SPINLOCK(feed_lock);
static struct vframe_provider_s feed_prov;
static void la_result(u32 pts, u32 total, const u32 *hist, const u16 *bars, u32 rows, u32 cols);
static void la_record(u32 kind, u32 pts, const u32 *hist, u32 step);

/* Decoder thread: a copy of the frame description, nothing in its memory */
static void feed_push(const struct vframe_s *vf)
{
	unsigned long flags;
	struct vframe_s *c;

	spin_lock_irqsave(&feed_lock, flags);
	if (feed_qh - feed_qt >= FEED_Q) {
		feed_qt++;
		feed_dropped++;
	}
	c = &feed_q[feed_qh++ % FEED_Q];
	*c = *vf;
	c->early_process_fun = NULL;
	c->process_fun = NULL;
	c->private_data = NULL;
	c->vc_private = NULL;
	c->vf_ext = NULL;
	c->fence = NULL;
	c->frame_dirty = 0;
	c->flag &= ~(VFRAME_FLAG_VIDEO_COMPOSER | VFRAME_FLAG_VIDEO_DRM);
	/* always secure: not flagged yet here, and a protected frame read as unprotected trips the firewall */
	c->flag |= VFRAME_FLAG_VIDEO_SECURE;
	atomic_set(&c->use_cnt, 0);
	atomic_set(&c->use_cnt_pip, 0);
	feed_queued++;
	spin_unlock_irqrestore(&feed_lock, flags);
}

/* vsync interrupt (videopip's pick): oldest copy first, one a vsync; the lead absorbs decoder bursts */
static struct vframe_s *feed_take(bool take)
{
	struct vframe_s *vf = NULL;
	unsigned long flags;

	spin_lock_irqsave(&feed_lock, flags);
	if (!feed_given_now && feed_qh != feed_qt) {
		if (take) {
			/* frames within ~4 of the screen are too late to help: skipped */
			u32 disp = READ_ONCE(la_disp_pts);

			/* at most FEED_KEEP waiting: VD2 measures one a vsync, so a backlog would never clear */
			while (feed_qh - feed_qt > FEED_KEEP) {
				feed_qt++;
				feed_dropped++;
			}
			/* a lasting backlog (>= 2 at every take for 24 takes) drains one frame at a time */
			feed_minq = min(feed_minq, feed_qh - feed_qt);
			if (++feed_takes >= 24) {
				if (feed_minq >= 2) {
					feed_qt++;
					feed_dropped++;
				}
				feed_takes = 0;
				feed_minq = FEED_Q;
			}
			if (disp &&ktime_get_ns() - READ_ONCE(la_disp_t) < 200000000ull)
				while (feed_qh - feed_qt > 1 &&
				       (s32)(feed_q[feed_qt % FEED_Q].pts - disp) < FEED_LATE) {
					feed_qt++;
					feed_dropped++;
				}
			vf = &feed_held[feed_hn++ % FEED_HELD];
			*vf = feed_q[feed_qt++ % FEED_Q];
			feed_given_now = true;
			feed_pts_now = vf->pts ? vf->pts : 1;
			feed_given++;
			feed_active = true;
		} else {
			vf = &feed_q[feed_qt % FEED_Q];
			feed_peeked++;	/* offered; the driver may still decline it (VD2's colour setup pending) */
		}
	}
	spin_unlock_irqrestore(&feed_lock, flags);
	return vf;
}

static struct vframe_s *feed_peek(void *arg)
{
	return feed_take(false);
}

static struct vframe_s *feed_get(void *arg)
{
	return feed_take(true);
}

static void feed_put(struct vframe_s *vf, void *arg)
{
}

static int feed_states(struct vframe_states *st, void *arg)
{
	unsigned long flags;

	spin_lock_irqsave(&feed_lock, flags);
	st->vf_pool_size = FEED_Q;
	st->buf_avail_num = feed_qh - feed_qt;
	st->buf_free_num = FEED_Q - st->buf_avail_num;
	st->buf_recycle_num = 0;
	spin_unlock_irqrestore(&feed_lock, flags);
	return 0;
}

static const struct vframe_operations_s feed_ops = {
	.peek = feed_peek,
	.get = feed_get,
	.put = feed_put,
	.vf_states = feed_states,
};

/* VD2 allowed on again (the unregister leaves it disabled for good) */
static void feed_enable_vd2(void)
{
	struct file *f = filp_open("/sys/class/video/disable_videopip", O_WRONLY, 0);

	if (!IS_ERR(f)) {
		loff_t pos = 0;

		kernel_write(f, "0", 1, &pos);
		filp_close(f, NULL);
	}
}

static void feed_reset_fn(struct work_struct *w)
{
	if (!READ_ONCE(vd2feed) || !feed_reg)
		return;
	vf_unreg_provider(&feed_prov);	/* blackout policy 1: VD2 off, its frame let go */
	vf_reg_provider(&feed_prov);
	feed_enable_vd2();
	feed_resets++;
}
static DECLARE_WORK(feed_reset_work, feed_reset_fn);

/* the driver can disable VD2 again after our re-enable */
static void feed_enable_fn(struct work_struct *w)
{
	if (READ_ONCE(vd2feed))
		feed_enable_vd2();
}
static DECLARE_WORK(feed_enable_work, feed_enable_fn);
static unsigned int feed_empty;

static void feed_vsync(bool have_hist)
{
	unsigned long flags;
	u32 pts = 0, lag = clamp(READ_ONCE(vd2lag), 1, 4);
	bool reset = false;
	int i;

	if (!READ_ONCE(vd2feed))
		return;
	spin_lock_irqsave(&feed_lock, flags);
	if (have_hist)
		pts = feed_pts_ago[lag - 1];
	for (i = 3; i > 0; i--)
		feed_pts_ago[i] = feed_pts_ago[i - 1];
	feed_pts_ago[0] = feed_given_now ? feed_pts_now : 0;
	if (feed_given_now) {
		feed_idle = 0;
	} else if (feed_active && ++feed_idle >= FEED_IDLE) {
		feed_active = false;	/* once, until a frame is given again */
		reset = true;
	}
	feed_given_now = false;
	spin_unlock_irqrestore(&feed_lock, flags);
	{
		/* helper layers only while live, or they show for a moment as VD1 goes */
		bool live = ktime_get_ns() - READ_ONCE(la_disp_t) < 150000000ull && feed_idle < 4;

		if (live != helpers_on && global_output) {
			global_output(1, live);
			if (READ_ONCE(vd3bars))
				global_output(2, live);
			helpers_on = live;
			if (!live)
				helper_hides++;
			shown_vsyncs = 0;
		}
		if (helpers_on && shown_vsyncs < 255)
			shown_vsyncs++;
	}
	if (helpers_on && feed_active) {
		bool whole = (u64)vd2_total * 2 >= (u64)(vd2_size & 0x1fff) * ((vd2_size >> 16) & 0x1fff);

		feed_empty = whole ? 0 : feed_empty + 1;
		if (feed_empty % 48 == 24)	/* each ~2 s of nothing while fed */
			schedule_work(&feed_enable_work);
	}
	/* whole-frame measurements only: VD2 just off or back reads a few hundred pixels */
	if (pts && vd2_total && helpers_on && shown_vsyncs > 3 &&
	    (u64)vd2_total * 2 >= (u64)(vd2_size & 0x1fff) * ((vd2_size >> 16) & 0x1fff)) {
		static const u16 nobars[8];

		la_record(3, pts, vd2_hist, 0);
		/* to the brain only where the software look-ahead can't measure */
		if (READ_ONCE(vf_secure)) {
			la_result(pts, vd2_total, vd2_hist, nobars, 0, 0);
			feed_published++;
		}
	}
	if (reset)
		schedule_work(&feed_reset_work);
}

/* vd3bars=1: bars on protected video, by binary search over row strips of VD3's histogram of the decoder's small copy. */
#define VD3_HDR2_HIST_CTRL_R	0x596d
#define VD3_HDR2_HIST_RD_2_R	0x594d
#define VD3_HDR_IN_SIZE_R	0x1a59
#define BAR_STRIP		1	/* rows a strip measures */
static int vd3_bar_top = -1, vd3_bar_bottom = -1, vd3_bar_rows, vd3_bar_cols;
static unsigned int vd3_bar_seq, vd3_bar_probes;
module_param(vd3_bar_top, int, 0444);
module_param(vd3_bar_bottom, int, 0444);
module_param(vd3_bar_rows, int, 0444);
module_param(vd3_bar_cols, int, 0444);
module_param(vd3_bar_seq, uint, 0444);
module_param(vd3_bar_probes, uint, 0444);
static unsigned int vd3_last_total, vd3_last_dark, vd3_last_y0, vd3_last_lo, vd3_last_hi;
module_param(vd3_last_lo, uint, 0444);	/* its lowest and highest occupied bins */
module_param(vd3_last_hi, uint, 0444);
module_param(vd3_last_total, uint, 0444);	/* the last strip: pixels, black ones, first row */
module_param(vd3_last_dark, uint, 0444);
module_param(vd3_last_y0, uint, 0444);
static struct vframe_s bar_q, bar_held[FEED_HELD];
static bool bar_have, bar_given_now, bar_reg, bar_active;
static unsigned int bar_hn, bar_idle;
static DEFINE_SPINLOCK(bar_lock);
static struct vframe_provider_s bar_prov;
static u32 (*blackout_pip2)(int policy);
/* top then bottom by halving, then watch rows inside the bar (widened) and the picture (narrowed) */
enum { BS_TOP, BS_BOTTOM, BS_WATCH, BS_WIDEN };
static int bs_state, bs_lo, bs_hi, bs_mid, bs_row, bs_wait, bs_top = -1, bs_now_top = -1, bs_now_bottom = -1;
static int bs_cand[12], bs_nc, bs_clo, bs_chi, bs_narrow;
/* rows found black from each edge (a bar's last ~7 rows read as picture in the small copy) */
static int bs_raw_top, bs_raw_bottom;
#define BAR_SOFT 8	/* rows of soft edge allowed between found black and a ratio's edge */
#define BAR_DEEP 10	/* watch and test rows sit this far inside a bar */
static unsigned int bs_tick;
static bool bs_set;
static u32 bar_pts_now, bs_probe_pts, bs_change_pts;
static unsigned int vd3_bar_pts;
module_param(vd3_bar_pts, uint, 0444);	/* the frame the published bars start at */
static int vd3wait = 2;	/* vsyncs from setting the strip to reading it */
module_param(vd3wait, int, 0644);
static int vd3fast = 1;	/* 1: a widening jumps to the nearest standard edge; 0: searched row by row */
module_param(vd3fast, int, 0644);

/* Decoder thread: the double-write copy's description */
static void bar_push(const struct vframe_s *vf)
{
	unsigned long flags;

	if (!(vf->type & VIDTYPE_COMPRESS) || !vf->canvas0_config[0].phy_addr || vf->width < 64 ||
	    vf->width >= vf->compWidth)
		return;	/* no separate small copy */
	spin_lock_irqsave(&bar_lock, flags);
	bar_q = *vf;
	bar_q.early_process_fun = NULL;
	bar_q.process_fun = NULL;
	bar_q.private_data = NULL;
	bar_q.vc_private = NULL;
	bar_q.vf_ext = NULL;
	bar_q.fence = NULL;
	bar_q.frame_dirty = 0;
	bar_q.type &= ~(VIDTYPE_COMPRESS | VIDTYPE_SCATTER);	/* read the small copy, not the full frame */
	bar_q.flag &= ~(VFRAME_FLAG_VIDEO_COMPOSER | VFRAME_FLAG_VIDEO_DRM);
	bar_q.flag |= VFRAME_FLAG_VIDEO_SECURE;	/* as the feed's: read as the display does */
	atomic_set(&bar_q.use_cnt, 0);
	atomic_set(&bar_q.use_cnt_pip, 0);
	bar_have = true;
	spin_unlock_irqrestore(&bar_lock, flags);
}

static struct vframe_s *bar_take(bool take)
{
	struct vframe_s *vf = NULL;
	unsigned long flags;

	spin_lock_irqsave(&bar_lock, flags);
	if (!bar_given_now && bar_have) {
		if (take) {
			vf = &bar_held[bar_hn++ % FEED_HELD];
			*vf = bar_q;
			bar_have = false;
			bar_given_now = true;
			bar_active = true;
			bar_pts_now = vf->pts;
		} else {
			vf = &bar_q;
		}
	}
	spin_unlock_irqrestore(&bar_lock, flags);
	return vf;
}

static struct vframe_s *bar_peek(void *arg)
{
	return bar_take(false);
}

static struct vframe_s *bar_get(void *arg)
{
	return bar_take(true);
}

static int bar_states(struct vframe_states *st, void *arg)
{
	st->vf_pool_size = 1;
	st->buf_avail_num = READ_ONCE(bar_have) ? 1 : 0;
	st->buf_free_num = 1 - st->buf_avail_num;
	st->buf_recycle_num = 0;
	return 0;
}

static const struct vframe_operations_s bar_ops = {
	.peek = bar_peek,
	.get = bar_get,
	.put = feed_put,
	.vf_states = bar_states,
};

static void bar_sysfs(const char *path, const char *v)
{
	struct file *f = filp_open(path, O_WRONLY, 0);

	if (!IS_ERR(f)) {
		loff_t pos = 0;

		kernel_write(f, v, strlen(v), &pos);
		filp_close(f, NULL);
	}
}

static void bar_enable_vd3(void)
{
	bar_sysfs("/sys/class/video/disable_videopip2", "0");
}

static void bar_reset_fn(struct work_struct *w)
{
	if (!READ_ONCE(vd3bars) || !bar_reg)
		return;
	vf_unreg_provider(&bar_prov);	/* blackout policy 1: VD3 off, its frame let go */
	vf_reg_provider(&bar_prov);
	bar_enable_vd3();
}
static DECLARE_WORK(bar_reset_work, bar_reset_fn);

/* the driver can disable VD3 again after our re-enable */
static void bar_enable_fn(struct work_struct *w)
{
	if (READ_ONCE(vd3bars))
		bar_enable_vd3();
}
static DECLARE_WORK(bar_enable_work, bar_enable_fn);
static unsigned int bar_empty;

/* the strip's rows: from the top in phase 0, from the bottom in phase 1 */
static void bar_window(int w, int y0)
{
	/* middle 80% of the row: a corner logo in the bar isn't picture */
	aml_write_vcbus(VD3_HDR2_HIST_CTRL_R + 1, ((w / 10) << 16) | (w - w / 10 - 1));
	aml_write_vcbus(VD3_HDR2_HIST_CTRL_R + 2, (y0 << 16) | (y0 + BAR_STRIP - 1));
	aml_write_vcbus(VD3_HDR2_HIST_CTRL_R, (1 << 4) | 0);	/* on, max(R,G,B) */
}

static void bars_publish(int top, int bottom, u32 pts)
{
	bs_now_top = top;
	bs_now_bottom = bottom;
	WRITE_ONCE(vd3_bar_top, top);
	WRITE_ONCE(vd3_bar_bottom, bottom);
	WRITE_ONCE(vd3_bar_pts, pts);
	WRITE_ONCE(vd3_bar_seq, vd3_bar_seq + 1);
}

static const int bar_ratio100[] = { 178, 185, 190, 200, 220, 235, 239, 240, 255, 276 };

static int bar_edge(int h, int i)
{
	int d = h * (bar_ratio100[i] * 9 - 1600) / (bar_ratio100[i] * 9 * 2);

	return d < 0 ? 0 : d;
}

/* fast: snap to the furthest standard ratio's edge within the soft edge; else as found */
static int bar_snap(int h, int raw)
{
	int i, best = raw;

	if (!READ_ONCE(vd3fast) || raw < 0)
		return raw;
	for (i = 0; i < ARRAY_SIZE(bar_ratio100); i++) {
		int d = bar_edge(h, i);

		if (d >= raw && d <= raw + BAR_SOFT && d > best)	/* the furthest: the soft edge runs short */
			best = d;
	}
	return best;
}

/* the standard ratios' top bars in rows, narrower than the current one, ascending */
static void bars_candidates(int h)
{
	int i, d, last = -1;

	bs_nc = 0;
	for (i = 0; i < ARRAY_SIZE(bar_ratio100) && bs_nc < ARRAY_SIZE(bs_cand); i++) {
		d = bar_edge(h, i);
		if (d >= bs_now_top || d == last)
			continue;
		bs_cand[bs_nc++] = d;
		last = d;
	}
	bs_clo = 0;
	bs_chi = bs_nc - 1;
}

static void bars_next(int h)
{
	switch (bs_state) {
	case BS_TOP:
		bs_mid = (bs_lo + bs_hi) / 2;
		bs_row = bs_mid;
		break;
	case BS_BOTTOM:
		bs_mid = (bs_lo + bs_hi) / 2;
		bs_row = h - bs_mid - BAR_STRIP;
		break;
	case BS_WATCH:
		if (++bs_tick % 8 == 0 || bs_raw_top < 4)
			bs_row = bs_now_top + BAR_DEEP;	/* well inside the picture: narrowed? */
		else
			bs_row = bs_raw_top - 3;	/* inside the black found: widened? */
		break;
	case BS_WIDEN:
		bs_mid = (bs_clo + bs_chi + 1) / 2;
		bs_row = bs_cand[bs_mid] - BAR_DEEP;	/* inside that ratio's bar, clear of its soft edge */
		break;
	}
	if (bs_row < 0)
		bs_row = 0;
	if (bs_row > h - BAR_STRIP)
		bs_row = h - BAR_STRIP;
}

/* a strip's verdict, by state */
static void bars_step(int h, bool bar)
{
	switch (bs_state) {
	case BS_TOP:
	case BS_BOTTOM:
		if (bar)
			bs_lo = bs_mid + BAR_STRIP;
		else
			bs_hi = bs_mid;
		if (bs_hi - bs_lo > BAR_STRIP)
			return;
		if (bs_state == BS_TOP) {
			bs_top = bs_lo >= h / 2 - BAR_STRIP ? -1 : bs_lo;
			bs_state = BS_BOTTOM;
		} else {
			int bottom = bs_lo >= h / 2 - BAR_STRIP ? -1 : bs_lo;

			bs_raw_top = bs_top;
			bs_raw_bottom = bottom;
			bars_publish(bar_snap(h, bs_top), bar_snap(h, bottom), bs_change_pts);
			bs_state = bs_top >= 0 && bottom >= 0 ? BS_WATCH : BS_TOP;
		}
		bs_lo = 0;
		bs_hi = h / 2;
		bs_change_pts = 0;
		return;
	case BS_WATCH:
		if (bs_row == bs_now_top + BAR_DEEP) {	/* inside the picture */
			if (!bar) {
				bs_narrow = 0;
				return;
			}
			if (++bs_narrow == 1)
				bs_change_pts = bs_probe_pts;
			if (bs_narrow >= 4) {	/* black there four looks running: search again */
				bs_state = BS_TOP;
				bs_lo = 0;
				bs_hi = h / 2;
				bs_narrow = 0;
			}
			return;
		}
		if (bar)
			return;
		bs_change_pts = bs_probe_pts;	/* picture inside the bar: widened */
		bars_candidates(h);
		bs_state = bs_nc > 1 && READ_ONCE(vd3fast) ? BS_WIDEN : BS_TOP;
		if (bs_state == BS_TOP) {
			bs_lo = 0;
			bs_hi = h / 2;
		}
		return;
	case BS_WIDEN:
		if (bar)
			bs_clo = bs_mid;
		else
			bs_chi = bs_mid - 1;
		if (bs_clo < bs_chi)
			return;
		{
			/* the bottom moves as the top did (letterboxes are even) */
			int top = bs_cand[bs_clo], bottom = bs_now_bottom - (bs_now_top - top);

			if (bottom < 0)
				bottom = 0;
			bs_raw_top = top > BAR_DEEP ? top - BAR_DEEP + 1 : 0;	/* known black to here */
			bs_raw_bottom = bottom > BAR_DEEP ? bottom - BAR_DEEP + 1 : 0;
			bars_publish(top, bottom, bs_change_pts);
			bs_state = top ? BS_WATCH : BS_TOP;	/* no bars: search again for new ones */
			if (!top) {
				bs_lo = 0;
				bs_hi = h / 2;
			}
			bs_narrow = 0;
		}
		return;
	}
}

static void bars_vsync(void)
{
	int size, w, h, i;
	u32 total = 0, dark = 0, lo = 999, hi = 0, hist[128], mode = 0, above = 0;
	bool reset = false;
	unsigned long flags;

	if (!READ_ONCE(vd3bars))
		return;
	spin_lock_irqsave(&bar_lock, flags);
	if (bar_given_now)
		bar_idle = 0;
	else if (bar_active && ++bar_idle >= FEED_IDLE) {
		bar_active = false;
		reset = true;
	}
	bar_given_now = false;
	spin_unlock_irqrestore(&bar_lock, flags);
	if (reset)
		schedule_work(&bar_reset_work);
	size = aml_read_vcbus(VD3_HDR_IN_SIZE_R);
	w = size & 0x1fff;
	h = (size >> 16) & 0x1fff;
	if (size < 0 || w < 64 || h < 64) {
		bs_set = false;
		return;
	}
	if (w != vd3_bar_cols || h != vd3_bar_rows) {	/* a new size: start over */
		vd3_bar_cols = w;
		vd3_bar_rows = h;
		bs_state = BS_TOP;
		bs_lo = 0;
		bs_hi = h / 2;
		bs_set = false;
	}
	if (!bs_set) {
		bars_next(h);
		bar_window(w, bs_row);
		bs_probe_pts = READ_ONCE(bar_pts_now);
		bs_set = true;
		bs_wait = clamp(READ_ONCE(vd3wait), 1, 3);	/* the field it applies to, then read */
		return;
	}
	if (--bs_wait > 0)
		return;
	for (i = 0; i < 128; i++) {
		u32 c = aml_read_vcbus(VD3_HDR2_HIST_CTRL_R), v;

		aml_write_vcbus(VD3_HDR2_HIST_CTRL_R, (c & ~(0xffu << 16)) | (i << 16));
		v = aml_read_vcbus(VD3_HDR2_HIST_RD_2_R);
		hist[i] = v;
		total += v;
		if (i <= 2)
			dark += v;
		if (v && i < lo)
			lo = i;
		if (v)
			hi = i;
		if (v > hist[mode])
			mode = i;
	}
	for (i = mode + 5; i < 128; i++)
		above += hist[i];
	vd3_last_lo = lo;
	vd3_last_hi = hi;
	bs_set = false;
	vd3_last_total = total;
	vd3_last_dark = dark;
	vd3_last_y0 = bs_row;
	if ((u64)total * 2 < (u64)(w - 2 * (w / 10)) * BAR_STRIP)	/* not a whole strip: VD3 off or just back */
		total = 0;
	if (!total) {
		if (++bar_empty % 24 == 12 && READ_ONCE(bar_active))	/* each ~2 s of nothing while fed */
			schedule_work(&bar_enable_work);
		return;
	}
	bar_empty = 0;
	vd3_bar_probes++;
	/* a bar: a dark mode (VD3 black is ~bin 30), under 0.5% more than 4 bins above it (ringing) */
	bars_step(h, mode <= 48 && (u64)above * 200 < total);
}

static int vd3bars_set(const char *val, const struct kernel_param *kp)
{
	int on, ret = kstrtoint(val, 0, &on);

	if (ret)
		return ret;
	on = !!on;
	if (on == vd3bars)
		return 0;
	if (!global_output)
		global_output = (void *)kallsyms_lookup_name("video_set_global_output");
	if (!blackout_pip2)
		blackout_pip2 = (void *)kallsyms_lookup_name("set_blackout_pip2_policy");
	if (!global_output || !blackout_pip2)
		return -ENOENT;
	if (on) {
		bar_have = false;
		bar_idle = 0;
		vd3_bar_rows = vd3_bar_cols = 0;
		vd3_bar_top = vd3_bar_bottom = -1;
		vf_provider_init(&bar_prov, "cubevp_bar", &bar_ops, NULL);
		ret = vfm_map_add("cubevp_bar", "cubevp_bar videopip2");
		if (ret < 0)
			return ret;
		blackout_pip2(1);
		/* set_video_zorder() ignores layer 2: VD3 has its own control */
		bar_sysfs("/sys/class/video/videopip2_zorder", "0");
		WRITE_ONCE(vd3bars, 1);
		vf_reg_provider(&bar_prov);
		bar_reg = true;
		global_output(2, 1);
		set_video_path_select("videopip2", 2);
		bar_enable_vd3();
	} else {
		WRITE_ONCE(vd3bars, 0);
		cancel_work_sync(&bar_reset_work);
		cancel_work_sync(&bar_enable_work);
		set_video_path_select("default", 2);
		global_output(2, 0);
		if (bar_reg)
			vf_unreg_provider(&bar_prov);
		bar_reg = false;
		vfm_map_remove("cubevp_bar");
		bar_sysfs("/sys/class/video/videopip2_zorder", "127");
		blackout_pip2(0);
	}
	pr_info("cubevp: VD3 bar finder %s\n", on ? "on" : "off");
	return 0;
}

static const struct kernel_param_ops vd3bars_ops = { .set = vd3bars_set, .get = param_get_int };
module_param_cb(vd3bars, &vd3bars_ops, &vd3bars, 0644);

static int vd2feed_set(const char *val, const struct kernel_param *kp)
{
	int on, ret = kstrtoint(val, 0, &on);

	if (ret)
		return ret;
	on = !!on;
	if (on == vd2feed)
		return 0;
	if (!global_output)
		global_output = (void *)kallsyms_lookup_name("video_set_global_output");
	if (!global_output || READ_ONCE(vd2mirror))
		return -EBUSY;
	if (on && READ_ONCE(fel_el))	/* Dolby Vision's EL has VD2 (below) */
		return -EBUSY;
	if (on) {
		feed_qh = feed_qt = 0;
		feed_idle = 0;
		memset(feed_pts_ago, 0, sizeof(feed_pts_ago));
		vf_provider_init(&feed_prov, "cubevp_la", &feed_ops, NULL);
		ret = vfm_map_add("cubevp_la", "cubevp_la videopip");
		if (ret < 0)
			return ret;
		set_blackout_pip_policy(1);
		/* under VD1 whatever its z-order: compositor frames give VD1 their own (1, not 125) */
		set_video_zorder(0, 1);
		WRITE_ONCE(vd2la, 1);
		WRITE_ONCE(vd2feed, 1);
		vf_reg_provider(&feed_prov);
		feed_reg = true;
		global_output(1, 1);
		helpers_on = true;
		set_video_path_select("videopip", 1);
		feed_enable_vd2();
	} else {
		WRITE_ONCE(vd2feed, 0);
		cancel_work_sync(&feed_reset_work);
		cancel_work_sync(&feed_enable_work);
		set_video_path_select("default", 1);
		global_output(1, 0);
		if (feed_reg)
			vf_unreg_provider(&feed_prov);
		feed_reg = false;
		vfm_map_remove("cubevp_la");
		set_video_zorder(126, 1);
		set_blackout_pip_policy(0);
		WRITE_ONCE(vd2la, 0);
	}
	pr_info("cubevp: VD2 feed %s\n", on ? "on (decoded frames to a hidden VD2)" : "off");
	return 0;
}

static const struct kernel_param_ops vd2feed_ops = { .set = vd2feed_set, .get = param_get_int };
module_param_cb(vd2feed, &vd2feed_ops, &vd2feed, 0644);

/* While DV's EL input "dveldec" is registered, VD2 carries the EL (same pts as the film): no feed, no taps. */
static unsigned long fel_skipped;
module_param(fel_skipped, ulong, 0444);
static unsigned int fel_bl_w, fel_el_w;	/* the widest and narrowest pictures this FEL session: base layer, EL */
module_param(fel_bl_w, uint, 0444);
module_param(fel_el_w, uint, 0444);
static int fel_el_sig;	/* the last skipped picture's signal_type */
module_param(fel_el_sig, int, 0444);
static unsigned long la_dv;	/* Dolby Vision base-layer frames measured (for their bars) */
module_param(la_dv, ulong, 0444);

static bool is_dveldec(const struct vframe_provider_s *p)
{
	const char *name;
	char n[8];

	return p && !probe_kernel_read(&name, &p->name, sizeof(name)) && name &&
	       !probe_kernel_read(n, name, sizeof(n)) && !memcmp(n, "dveldec", 8);
}

static void fel_off_fn(struct work_struct *w)
{
	if (READ_ONCE(vd2feed)) {
		vd2feed_set("0", NULL);
		pr_info("cubevp: Dolby Vision EL input registered: VD2 feed off\n");
	}
}
static DECLARE_WORK(fel_off_work, fel_off_fn);

static int fel_reg_pre(struct kprobe *kp, struct pt_regs *regs)
{
	if (is_dveldec((const struct vframe_provider_s *)regs->regs[0])) {
		WRITE_ONCE(fel_bl_w, 0);
		WRITE_ONCE(fel_el_w, 0);
		WRITE_ONCE(fel_el, 1);
		schedule_work(&fel_off_work);
	}
	return 0;
}
static int fel_unreg_pre(struct kprobe *kp, struct pt_regs *regs)
{
	if (is_dveldec((const struct vframe_provider_s *)regs->regs[0]))
		WRITE_ONCE(fel_el, 0);
	return 0;
}
static struct kprobe fel_reg_kp = { .symbol_name = "vf_reg_provider", .pre_handler = fel_reg_pre };
static struct kprobe fel_unreg_kp = { .symbol_name = "vf_unreg_provider", .pre_handler = fel_unreg_pre };
static int fel_reg_kp_on, fel_unreg_kp_on;

/* regdump: write "start count", read "reg value" lines; listed vcbus blocks only (a guessed paddr read SErrors). */
static unsigned int regdump_start = 0x3800, regdump_n = 16;

static int regdump_set(const char *val, const struct kernel_param *kp)
{
	unsigned int s, n;

	if (sscanf(val, "%x %u", &s, &n) != 2 || !n || n > 128)
		return -EINVAL;
	if (!((s >= 0x3800 && s + n <= 0x3900) || (s >= 0x1b00 && s + n <= 0x1d00) || (s >= 0x5930 && s + n <= 0x5980) ||
	      (s >= 0x4840 && s + n <= 0x4860) ||	/* VD1's AFBC block: the chroma formatter */
	      (s >= 0x5000 && s + n <= 0x5100) ||	/* SR0 (super-scaler, sharpness, deband; T7 at +0x1200) */
	      (s >= 0x3200 && s + n <= 0x3300) ||	/* VPP: VD1 and post matrices, adjusters */
	      (s >= 0x39a0 && s + n <= 0x39e0) ||	/* VPP post2 matrix, 3D LUT control */
	      (s >= 0x1d00 && s + n <= 0x1e00) ||	/* VPP misc: blend, gain/offset, VE enables, Dolby control */
	      (s >= 0x2e00 && s + n <= 0x2e40)))	/* VPP luma histogram (VI_HIST) */
		return -EPERM;
	regdump_start = s;
	regdump_n = n;
	return 0;
}

static int regdump_get(char *buf, const struct kernel_param *kp)
{
	unsigned int i;
	int len = 0;

	for (i = 0; i < regdump_n; i++)
		len += scnprintf(buf + len, PAGE_SIZE - len, "%04x %08x\n", regdump_start + i,
				 (u32)aml_read_vcbus(regdump_start + i));
	return len;
}

static const struct kernel_param_ops regdump_ops = { .set = regdump_set, .get = regdump_get };
module_param_cb(regdump, &regdump_ops, NULL, 0644);

/* get_hist(vd_path, sel) for VD2 returns at once while the mirror is on */
static int gethist_pre(struct kprobe *kp, struct pt_regs *regs)
{
	if (((READ_ONCE(vd2mirror) || READ_ONCE(vd2feed)) && regs->regs[0] == VD2_PATH_ID) ||
	    (READ_ONCE(vd3bars) && regs->regs[0] == VD2_PATH_ID + 1)) {	/* VD3 (path 2) */
		vd2_hist_skips++;
		instruction_pointer_set(regs, regs->regs[30]);	/* straight back to the caller */
		return 1;
	}
	return 0;
}

static struct kprobe gethist_kp = {
	.symbol_name = "get_hist",
	.pre_handler = gethist_pre,
};
static int gethist_kp_on;

/* Encoder line at each vdin0 interrupt: still when locked; VRR frame lock and vlock never report on this box. */
#define ENCP_VIDEO_MAX_LNCNT_R 0x1bae
static u32 (*enc_line)(void);
static int gl_irq = -1;
static int gl_line = -1;
static unsigned int gl_spread, gl_slips, gl_samples, gl_vtotal, gl_vtotal_prev;
module_param(gl_line, int, 0444);
module_param(gl_spread, uint, 0444);
module_param(gl_slips, uint, 0444);
module_param(gl_samples, uint, 0444);
module_param(gl_vtotal, uint, 0444);
static u32 gl_min = ~0u, gl_max, gl_n;
static void gl_servo_step(s64 m, u32 vt);
static s64 gl_u, gl_wmin;	/* phase unwrapped (lines), the earliest look this second */
static int gl_wn, gl_k;
static bool gl_have_k;
static int gl_vrr;
static u32 gl_vrr_vt;
static struct work_struct gl_vrr_off_work;

static int glr_pre(struct kprobe *kp, struct pt_regs *regs)
{
	int irq = (int)regs->regs[0];	/* vdin_isr(irq, dev_id) */
	u32 line, vt;

	if (irq != READ_ONCE(gl_irq)) {
		struct irq_desc *desc;

		if (READ_ONCE(gl_irq) >= 0 || !(desc = irq_to_desc(irq)) || !desc->action || !desc->action->name ||
		    strcmp(desc->action->name, "vdin0-irq"))
			return 0;
		WRITE_ONCE(gl_irq, irq);
	}
	if (!enc_line)
		return 0;
	line = enc_line();
	vt = (aml_read_vcbus(ENCP_VIDEO_MAX_LNCNT_R) & 0x1fff) + 1;
	WRITE_ONCE(gl_vtotal, vt);
	if (READ_ONCE(gl_vrr) && vt != READ_ONCE(gl_vrr_vt))
		schedule_work(&gl_vrr_off_work);	/* the output mode changed */
	if (gl_line >= 0 && vt > 2 && vt == READ_ONCE(gl_vtotal_prev)) {
		int d = (int)line - gl_line;

		/* the nearest way round: the phase as one unbroken line count */
		if (d > (int)vt / 2)
			d -= vt;
		else if (d < -(int)vt / 2)
			d += vt;
		gl_u += d;
		if (!gl_wn || gl_u < gl_wmin)
			gl_wmin = gl_u;	/* the look's delay only ever adds lines */
		if (++gl_wn >= 60) {
			/* a slip: the second's earliest phase past a frame boundary, clear of it */
			s64 q = gl_wmin;
			int k = (int)div_s64(q >= 0 ? q : q - vt + 1, vt);
			s64 in = q - (s64)k * vt;

			if (!gl_have_k) {
				gl_k = k;
				gl_have_k = true;
			} else if (k != gl_k && in > 20 && in < vt - 20) {
				gl_slips += abs(k - gl_k);
				gl_k = k;
			}
			gl_servo_step(gl_wmin, vt);
			gl_wn = 0;
		}
	} else {
		gl_u = line;
		gl_wn = 0;
		gl_have_k = false;
		gl_servo_step(S64_MIN, vt);	/* new timing: start over */
	}
	WRITE_ONCE(gl_vtotal_prev, vt);
	gl_line = line;
	gl_samples++;
	gl_min = min(gl_min, line);
	gl_max = max(gl_max, line);
	if (++gl_n >= 120) {
		WRITE_ONCE(gl_spread, gl_max - gl_min);
		gl_n = 0;
		gl_min = ~0u;
		gl_max = 0;
	}
	return 0;
}

static struct kprobe glr_kp = {
	.symbol_name = "vdin_isr",
	.pre_handler = glr_pre,
};
static int glr_kp_on;

/* The encoder's VRR block ends each output frame gl_vrr_dly lines after the HDMI-in vsync (vrr_hdmi_enable's writes). */
#define VENP_VRR_CTRL_R 0x1be8
#define VENP_VRR_ADJ_LMT_R 0x1be9
static int gl_vrr_dly, gl_vrr_lo = 2, gl_vrr_hi = 2;
module_param(gl_vrr_dly, int, 0644);	/* 0: vtotal / 8 */
module_param(gl_vrr_lo, int, 0644);
module_param(gl_vrr_hi, int, 0644);
static u32 gl_vrr_ctrl0, gl_vrr_adj0;
static DEFINE_MUTEX(gl_vrr_mx);

static void gl_vrr_apply(int on)
{
	mutex_lock(&gl_vrr_mx);
	if (on && !gl_vrr) {
		u32 vt = (aml_read_vcbus(ENCP_VIDEO_MAX_LNCNT_R) & 0x1fff) + 1;
		u32 dly = gl_vrr_dly > 0 ? gl_vrr_dly : vt / 8;
		u32 lo = clamp(gl_vrr_lo, 0, 100), hi = clamp(gl_vrr_hi, 0, 100);

		if (vt > 200) {
			gl_vrr_ctrl0 = aml_read_vcbus(VENP_VRR_CTRL_R);
			gl_vrr_adj0 = aml_read_vcbus(VENP_VRR_ADJ_LMT_R);
			aml_write_vcbus(VENP_VRR_ADJ_LMT_R, ((vt - lo) << 16) | (vt + hi));
			aml_write_vcbus(VENP_VRR_CTRL_R, ((dly & 0xffff) << 8) | (1 << 2) | (1 << 1) | 1);
			gl_vrr_vt = vt;
			gl_slips = 0;
			WRITE_ONCE(gl_vrr, 1);
			pr_info("cubevp: lock on: vtotal %u (%u..%u), %u lines after the input vsync (was ctrl 0x%x adj 0x%x)\n",
				vt, vt - lo, vt + hi, dly, gl_vrr_ctrl0, gl_vrr_adj0);
		}
	} else if (!on && gl_vrr) {
		aml_write_vcbus(VENP_VRR_CTRL_R, aml_read_vcbus(VENP_VRR_CTRL_R) & ~(1u << 1) & 0x00ffffff);
		aml_write_vcbus(VENP_VRR_ADJ_LMT_R, gl_vrr_adj0);
		aml_write_vcbus(VENP_VRR_CTRL_R, gl_vrr_ctrl0 & 0x00ffffff);
		WRITE_ONCE(gl_vrr, 0);
		pr_info("cubevp: lock off\n");
	}
	mutex_unlock(&gl_vrr_mx);
}

static void gl_vrr_off_fn(struct work_struct *w)
{
	gl_vrr_apply(0);
}

static int gl_vrr_set(const char *val, const struct kernel_param *kp)
{
	int on, ret = kstrtoint(val, 0, &on);

	if (ret)
		return ret;
	gl_vrr_apply(!!on);
	return 0;
}

static int gl_vrr_get(char *buf, const struct kernel_param *kp)
{
	/* on/off, then the live registers (ctrl's top byte: input frames counted, max error) */
	return sprintf(buf, "%d 0x%08x 0x%08x\n", READ_ONCE(gl_vrr),
		       aml_read_vcbus(VENP_VRR_CTRL_R), aml_read_vcbus(VENP_VRR_ADJ_LMT_R));
}

static const struct kernel_param_ops gl_vrr_ops = { .set = gl_vrr_set, .get = gl_vrr_get };
module_param_cb(gl_vrr, &gl_vrr_ops, NULL, 0644);

/* gl_pll: offset of the HDMI PLL's 17-bit fraction from hdmitx's value; one step is ~0.03 ppm. */
extern u32 hd21_read_reg(u32 vaddr);
extern void hd21_write_reg(u32 vaddr, u32 val);
#define HPLL_CTRL0 ((5u << 24) + (0x70 << 2))	/* ANACTRL_REG_IDX 5 */
#define HPLL_CTRL1 ((5u << 24) + (0x71 << 2))
#define GL_PLL_MAX 6500
static int gl_pll;
static u32 gl_pll_base, gl_pll_last = ~0u;
static unsigned int gl_pll_unlocks;
module_param(gl_pll_unlocks, uint, 0444);
static DEFINE_SPINLOCK(gl_pll_lock);

/* the offset applied now (process or interrupt context) */
static void gl_pll_apply(int ofs)
{
	unsigned long fl;
	u32 cur, v;

	ofs = clamp(ofs, -GL_PLL_MAX, GL_PLL_MAX);
	spin_lock_irqsave(&gl_pll_lock, fl);
	cur = hd21_read_reg(HPLL_CTRL1) & 0x1ffff;
	if (cur != gl_pll_last) {	/* first use, or hdmitx set a mode: its value is the base */
		gl_pll_base = cur;
		gl_pll = 0;
	}
	v = (u32)((int)gl_pll_base + ofs) & 0x1ffff;
	if (v != cur)
		hd21_write_reg(HPLL_CTRL1, (hd21_read_reg(HPLL_CTRL1) & ~0x1ffffu) | v);
	if (((hd21_read_reg(HPLL_CTRL0) >> 30) & 3) != 3) {
		hd21_write_reg(HPLL_CTRL1, (hd21_read_reg(HPLL_CTRL1) & ~0x1ffffu) | gl_pll_base);
		gl_pll_unlocks++;
		v = gl_pll_base;
		ofs = 0;
	}
	gl_pll_last = v;
	gl_pll = ofs;
	spin_unlock_irqrestore(&gl_pll_lock, fl);
}

static int gl_pll_set(const char *val, const struct kernel_param *kp)
{
	int ofs, ret = kstrtoint(val, 0, &ofs);

	if (ret)
		return ret;
	gl_pll_apply(ofs);
	return 0;
}

static int gl_pll_get(char *buf, const struct kernel_param *kp)
{
	/* offset, base, the register now, the PLL's lock bits */
	return sprintf(buf, "%d 0x%05x 0x%05x %u\n", READ_ONCE(gl_pll), gl_pll_base,
		       hd21_read_reg(HPLL_CTRL1) & 0x1ffff, (hd21_read_reg(HPLL_CTRL0) >> 30) & 3);
}

static const struct kernel_param_ops gl_pll_ops = { .set = gl_pll_set, .get = gl_pll_get };
module_param_cb(gl_pll, &gl_pll_ops, NULL, 0644);

/* PI loop once a second on gl_pll to hold the output's phase on the input; gains in steps per line of error. */
static int gl_servo, gl_target = -1, gl_kp = 40, gl_ki = 2, gl_slew = 100;
static int gl_good;	/* seconds in a row within 3 lines of the target */
static int gl_far;	/* seconds in a row more than half a frame off */
module_param(gl_target, int, 0644);
module_param(gl_kp, int, 0644);
module_param(gl_ki, int, 0644);
module_param(gl_slew, int, 0644);
static s64 gl_tgt_u;
static bool gl_tgt_have;
static s64 gl_int;	/* the integral, in steps */
static int gl_err;	/* the last error, lines */
module_param(gl_err, int, 0444);
static int gl_on_was;

static void gl_servo_step(s64 m, u32 vt)
{
	int on = READ_ONCE(gl_servo), ofs, prev;
	s64 e;

	if (m == S64_MIN || !on) {
		if (gl_on_was && !on)
			gl_pll_apply(0);	/* off: the mode's own clock */
		gl_on_was = 0;
		gl_tgt_have = false;
		gl_good = 0;
		WRITE_ONCE(gl_lock_state, 0);
		return;
	}
	prev = READ_ONCE(gl_pll);
	if (!gl_tgt_have || !gl_on_was) {
		int t = READ_ONCE(gl_target);

		if (t >= 0 && t < (int)vt) {	/* that line, the nearest frame to now */
			s64 base = m - (s64)((m % vt + vt) % vt);

			gl_tgt_u = base + t;
			if (gl_tgt_u - m > vt / 2)
				gl_tgt_u -= vt;
			else if (m - gl_tgt_u > vt / 2)
				gl_tgt_u += vt;
		} else {
			gl_tgt_u = m;
		}
		gl_tgt_have = true;
		gl_int = prev;	/* bumpless: from the clock as it is */
		gl_on_was = on;
	}
	e = m - gl_tgt_u;
	if (e > (s64)vt / 2 || e < -(s64)vt / 2) {
		/* half a frame off for 5 s: rates don't match, back to the mode's own clock */
		if (++gl_far >= 5) {
			gl_far = 0;
			gl_tgt_have = false;
			gl_good = 0;
			WRITE_ONCE(gl_lock_state, 1);
			gl_pll_apply(0);
			return;
		}
	} else {
		gl_far = 0;
	}
	e = clamp_t(s64, e, -(s64)vt, (s64)vt);
	gl_err = (int)e;
	gl_good = abs(gl_err) <= 3 ? gl_good + 1 : 0;
	WRITE_ONCE(gl_lock_state, gl_good >= 5 ? 2 : 1);
	gl_int -= (s64)READ_ONCE(gl_ki) * e;
	gl_int = clamp_t(s64, gl_int, -GL_PLL_MAX, GL_PLL_MAX);
	ofs = (int)(gl_int - (s64)READ_ONCE(gl_kp) * e);
	ofs = clamp(ofs, prev - READ_ONCE(gl_slew), prev + READ_ONCE(gl_slew));
	gl_pll_apply(ofs);
}

/* off at once (the input may already be gone, and with it the interrupt) */
static int gl_servo_set(const char *val, const struct kernel_param *kp)
{
	int on, ret = kstrtoint(val, 0, &on);

	if (ret)
		return ret;
	WRITE_ONCE(gl_servo, !!on);
	if (!on) {
		WRITE_ONCE(gl_lock_state, 0);
		if (gl_pll_last != ~0u)
			gl_pll_apply(0);
	}
	return 0;
}

static const struct kernel_param_ops gl_servo_ops = { .set = gl_servo_set, .get = param_get_int };
module_param_cb(gl_servo, &gl_servo_ops, &gl_servo, 0644);

/* fr_trim: PLL fraction offset ramped over fr_trim_ms; rate_up: a 1000/1001 mode's clock x1.001 */
static int fr_trim, fr_trim_ms = 1000, rate_up;
static u32 rate_up_frac = ~0u;
static unsigned int fr_trim_unlocks;
module_param(fr_trim_ms, int, 0644);
module_param(fr_trim_unlocks, uint, 0444);
static DEFINE_MUTEX(fr_trim_mx);

/* caller holds fr_trim_mx; 0 done, -EIO the PLL unlocked (the mode's clock is back) */
static int fr_ramp(int to)
{
	int from, n, i, ms;
	unsigned long fl;

	to = clamp(to, -40000, 40000);
	spin_lock_irqsave(&gl_pll_lock, fl);
	if ((hd21_read_reg(HPLL_CTRL1) & 0x1ffff) != gl_pll_last) {	/* a mode set since: its value is the base */
		gl_pll_base = hd21_read_reg(HPLL_CTRL1) & 0x1ffff;
		gl_pll_last = gl_pll_base;
		fr_trim = 0;
	}
	spin_unlock_irqrestore(&gl_pll_lock, fl);
	from = fr_trim;
	ms = clamp(READ_ONCE(fr_trim_ms), 0, 20000);
	n = to == from ? 0 : max(1, ms / 5);
	for (i = 1; i <= n; i++) {
		int ofs = from + (int)div_s64((s64)(to - from) * i, n);
		u32 v = (u32)((int)gl_pll_base + ofs) & 0x1ffff;

		spin_lock_irqsave(&gl_pll_lock, fl);
		hd21_write_reg(HPLL_CTRL1, (hd21_read_reg(HPLL_CTRL1) & ~0x1ffffu) | v);
		gl_pll_last = v;
		fr_trim = ofs;
		if (((hd21_read_reg(HPLL_CTRL0) >> 30) & 3) != 3) {
			hd21_write_reg(HPLL_CTRL1, (hd21_read_reg(HPLL_CTRL1) & ~0x1ffffu) | gl_pll_base);
			gl_pll_last = gl_pll_base;
			fr_trim = 0;
			fr_trim_unlocks++;
			spin_unlock_irqrestore(&gl_pll_lock, fl);
			pr_warn("cubevp: fr_trim: PLL unlocked at offset %d, mode's clock back\n", ofs);
			return -EIO;
		}
		spin_unlock_irqrestore(&gl_pll_lock, fl);
		if (i < n)
			usleep_range(5000, 5500);
	}
	return 0;
}

static int fr_trim_set(const char *val, const struct kernel_param *kp)
{
	int to, ret = kstrtoint(val, 0, &to);

	if (ret)
		return ret;
	mutex_lock(&fr_trim_mx);
	WRITE_ONCE(rate_up, 0);
	fr_ramp(to);
	mutex_unlock(&fr_trim_mx);
	return 0;
}

static int fr_trim_get(char *buf, const struct kernel_param *kp)
{
	/* offset, base, the register now, the PLL's lock bits, M */
	return sprintf(buf, "%d 0x%05x 0x%05x %u 0x%02x\n", READ_ONCE(fr_trim), gl_pll_base,
		       hd21_read_reg(HPLL_CTRL1) & 0x1ffff, (hd21_read_reg(HPLL_CTRL0) >> 30) & 3,
		       hd21_read_reg(HPLL_CTRL0) & 0xff);
}

static const struct kernel_param_ops fr_trim_ops = { .set = fr_trim_set, .get = fr_trim_get };
module_param_cb(fr_trim, &fr_trim_ops, NULL, 0644);

static int rate_up_set(const char *val, const struct kernel_param *kp)
{
	int on, ret = kstrtoint(val, 0, &on);

	if (ret)
		return ret;
	mutex_lock(&fr_trim_mx);
	if (on) {
		u64 m = (u64)(hd21_read_reg(HPLL_CTRL0) & 0xff) << 17;
		u32 cur = hd21_read_reg(HPLL_CTRL1) & 0x1ffff;
		u32 base = cur == gl_pll_last ? gl_pll_base : cur;
		u64 t = div_u64((m + base) * 1001 + 500, 1000) - m;

		if (t > 0x1ffff) {
			ret = -ERANGE;
		} else if (!fr_ramp((int)t - (int)base)) {
			WRITE_ONCE(rate_up_frac, (u32)t);
			WRITE_ONCE(rate_up, 1);
		} else {
			ret = -EIO;
		}
	} else {
		WRITE_ONCE(rate_up, 0);
		fr_ramp(0);
	}
	mutex_unlock(&fr_trim_mx);
	return ret;
}

static int rate_up_get(char *buf, const struct kernel_param *kp)
{
	return sprintf(buf, "%d\n", READ_ONCE(rate_up) && (hd21_read_reg(HPLL_CTRL1) & 0x1ffff) == READ_ONCE(rate_up_frac));
}

static const struct kernel_param_ops rate_up_ops = { .set = rate_up_set, .get = rate_up_get };
module_param_cb(rate_up, &rate_up_ops, NULL, 0644);

/* the video layer's clock steps follow the trimmed rate; a mode set (new fraction) ends it */
static bool rate_up_live(void)
{
	return READ_ONCE(rate_up) && (hd21_read_reg(HPLL_CTRL1) & 0x1ffff) == READ_ONCE(rate_up_frac);
}

static int pcr_scale_pre(struct kprobe *p, struct pt_regs *regs)
{
	if (rate_up_live()) {	/* (inc, base): 90000 * inc / base per vsync */
		regs->regs[0] = (u32)regs->regs[0] * 1000;
		regs->regs[1] = (u32)regs->regs[1] * 1001;
	}
	return 0;
}

static int apts_inc_pre(struct kprobe *p, struct pt_regs *regs)
{
	if (rate_up_live())
		regs->regs[0] = (u32)div_u64((u64)(u32)regs->regs[0] * 1000, 1001);
	return 0;
}

static struct kprobe rate_kp[] = {
	{ .symbol_name = "timestamp_pcrscr_inc_scale", .pre_handler = pcr_scale_pre },
	{ .symbol_name = "videosync_pcrscr_update", .pre_handler = pcr_scale_pre },
	{ .symbol_name = "videoqueue_pcrscr_update", .pre_handler = pcr_scale_pre },
	{ .symbol_name = "timestamp_apts_inc", .pre_handler = apts_inc_pre },
};
static int rate_kp_on[ARRAY_SIZE(rate_kp)];

static struct kprobe vd2_kp = {
	.symbol_name = "video_secure_set",
	.pre_handler = vd2_pre,
};
static int vd2_kp_on;

static int hd_on = 1;
module_param(hd_on, int, 0444);
#define HD_BIG_STEP 4	/* rows and columns sampled in a linear 4K frame: as dense as the 960 x 540 copy */
static int hd444;	/* read every linear 4:4:4 vdin frame (PC mode, Dolby Vision tunnel); ours are read anyway */
module_param(hd444, int, 0644);
static int hd_order;	/* packed 4:2:2 byte order: 0 Y U Y V, 1 U Y V Y */
module_param(hd_order, int, 0644);
static unsigned long hd_seen, hd_shown, hd_keyed;	/* measured, shown, shown with their own curve */
module_param(hd_seen, ulong, 0444);
module_param(hd_shown, ulong, 0444);
module_param(hd_keyed, ulong, 0444);
static bool hd_kp_on;
#define HD_PTS(j) ((u32)((u64)(j) * (90000 / HZ)))
#define LA_RING 16
static struct la_desc la_q[LA_RING];
static unsigned int la_head, la_tail;	/* la_q[la_tail..la_head) waiting */
static u64 la_seen, la_dropped, la_skipped;
static DEFINE_SPINLOCK(la_lock);
static struct workqueue_struct *la_wq;
static void la_work_fn(struct work_struct *w);
static DECLARE_WORK(la_work, la_work_fn);
static struct dentry *la_dir;
static struct debugfs_blob_wrapper la_blob;
#define LA_DUMP_MAX (4u << 20)

/* Compositor frames go through video_sink's render receiver, not amvideo (cur_dispbuf NULL): its dequeue is probed. */
static u32 la_disp_pts, la_prev_pts;
static u64 la_disp_us, la_disp_t;

/* Cadence on video_render.0 (a dequeue per refresh): cd_gap1/2/3 frames 1/2/3+ refreshes apart; cd_off_us display minus pts. */
static unsigned long cd_frames, cd_gap1, cd_gap2, cd_gap3, cd_drop, cd_vs;
static long cd_off_us, cd_off0_us;
static int cd_dur90;
module_param(cd_frames, ulong, 0444);
module_param(cd_gap1, ulong, 0444);
module_param(cd_gap2, ulong, 0444);
module_param(cd_gap3, ulong, 0444);
module_param(cd_drop, ulong, 0444);
module_param(cd_off_us, long, 0444);
module_param(cd_off0_us, long, 0444);
module_param(cd_dur90, int, 0444);
static unsigned long cd_since;	/* refreshes since the last new frame */
static u32 cd_last_pts;
static bool cd_have;

static int cd_reset_set(const char *val, const struct kernel_param *kp)
{
	cd_frames = cd_gap1 = cd_gap2 = cd_gap3 = cd_drop = 0;
	cd_have = false;
	return 0;
}
static const struct kernel_param_ops cd_reset_ops = { .set = cd_reset_set };
module_param_cb(cd_reset, &cd_reset_ops, NULL, 0200);

static int la_entry(struct kretprobe_instance *ri, struct pt_regs *regs)
{
	const char *const *name = (const char *const *)regs->regs[0];	/* ins->recv_name, its first field */

	*(bool *)ri->data = name && *name && !strcmp(*name, "video_render.0");
	return 0;
}

static void cd_count(const struct vframe_s *vf)
{
	cd_vs++;
	cd_since++;
	if (!vf)
		return;
	if (cd_have && cd_since <= 8) {
		u32 d = vf->pts - cd_last_pts;
		int dur = vf->duration > 0 ? vf->duration * 90000 / 96000 : 0;	/* 1/96000 s to 90 kHz */

		cd_frames++;
		if (cd_since == 1)
			cd_gap1++;
		else if (cd_since == 2)
			cd_gap2++;
		else
			cd_gap3++;
		if (dur > 0 && vf->pts && cd_last_pts && d > (u32)dur * 3 / 2 && d < (u32)dur * 10)
			cd_drop += (d + dur / 2) / dur - 1;
		cd_dur90 = dur;
		if (vf->pts_us64) {
			long long off = (long long)div_u64(ktime_get_ns(), 1000) - (long long)vf->pts_us64;

			WRITE_ONCE(cd_off_us, off);
		}
	} else if (vf->pts_us64) {
		cd_off0_us = (long long)div_u64(ktime_get_ns(), 1000) - (long long)vf->pts_us64;
	}
	cd_have = true;
	cd_last_pts = vf->pts;
	cd_since = 0;
}

/* HDR10+ (transfer 0x30) takes an amcsc route that skips our hook: relabelled PQ (16) so the base layer gets our curve. */
static bool la_mapped(phys_addr_t a, size_t len);
#include "gpustage.c"	/* GPU stage (prototype, gs_on): Kodi frames through a GPU helper */
#include "pgen.c"	/* pattern source: the brain's test patterns on VD1 */
#include "cecguard.c"	/* Fire OS's One Touch Play held back unless a remote key asked */

static int la_toggled(struct kretprobe_instance *ri, struct pt_regs *regs)
{
	const struct vframe_s *vf = (const struct vframe_s *)regs_return_value(regs);

	if (*(bool *)ri->data) {
		cd_count(vf);
		if (vf) {
			if (!sig_forced((struct vframe_s *)vf) && READ_ONCE(hdr10p_dq))
				hdr10p_as_hdr10((struct vframe_s *)vf);
			gs_swap((struct vframe_s *)vf, vf->pts);
		}
	}
	if (vf) {
		/* primary_swap_frame checks its x0 against this */
		WRITE_ONCE(swap_deq, (unsigned long)vf);
		WRITE_ONCE(la_prev_pts, la_disp_pts);
		WRITE_ONCE(la_disp_pts, vf->pts);
		WRITE_ONCE(la_disp_us, vf->pts_us64);
		WRITE_ONCE(la_disp_t, ktime_get_ns());
	}
	return 0;
}

/* chroma_lin: vd1_set_dcu makes AFBC chroma repeat (bit 28); cleared in the same RDMA batch so it interpolates. */
#define T7_AFBC_VD_CFMT_CTRL 0x484b
static int chroma_lin;
static unsigned long chroma_fixed;
module_param(chroma_fixed, ulong, 0444);
/* the driver sets the formatter only on a format change: applied at once too */
static int chroma_lin_set(const char *val, const struct kernel_param *kp)
{
	int on, ret = kstrtoint(val, 0, &on);

	if (ret)
		return ret;
	WRITE_ONCE(chroma_lin, !!on);
	VSYNC_WR_MPEG_REG_BITS(0x484b, on ? 0 : 1, 28, 1);
	return 0;
}
static const struct kernel_param_ops chroma_lin_ops = { .set = chroma_lin_set, .get = param_get_int };
module_param_cb(chroma_lin, &chroma_lin_ops, &chroma_lin, 0644);
static int dcu_ret(struct kretprobe_instance *ri, struct pt_regs *regs)
{
	if (READ_ONCE(chroma_lin)) {
		VSYNC_WR_MPEG_REG_BITS(T7_AFBC_VD_CFMT_CTRL, 0, 28, 1);
		chroma_fixed++;
	}
	return 0;
}

/* fp3d: HDMI 3D frame packing. hdmitx21 doubles the clock but programs the 2D vertical timing; after each mode set the encoder gets the frame-packed one */
#define ENCP_VIDEO_VAVON_BLINE_R 0x1ba6
#define ENCP_VIDEO_MAX_LNCNT_R 0x1bae
#define ENCP_VIDEO_VAVON_ELINE_R 0x1baf
#define ENCP_DE_V_BEGIN_EVEN_R 0x1c3c
#define ENCP_DE_V_END_EVEN_R 0x1c3d
static int fp3d;
module_param(fp3d, int, 0644);
static unsigned int fp3d_sets;
module_param(fp3d_sets, uint, 0444);

static int fp3d_ret(struct kretprobe_instance *ri, struct pt_regs *regs)
{
	u32 total, begin, active, eye;
	struct vinfo_s *vi;

	if (!READ_ONCE(fp3d))
		return 0;
	total = aml_read_vcbus(ENCP_VIDEO_MAX_LNCNT_R) + 1;
	begin = aml_read_vcbus(ENCP_DE_V_BEGIN_EVEN_R);
	active = aml_read_vcbus(ENCP_DE_V_END_EVEN_R) - begin;
	if ((active != 1080 && active != 720) || total <= active)
		return 0;	/* interlaced, 4K or already frame packed */
	eye = active;
	active = 2 * active + (total - active);
	total *= 2;
	aml_write_vcbus(ENCP_DE_V_END_EVEN_R, begin + active);
	aml_write_vcbus(ENCP_VIDEO_VAVON_BLINE_R, begin);
	aml_write_vcbus(ENCP_VIDEO_VAVON_ELINE_R, begin + active - 1);
	aml_write_vcbus(ENCP_VIDEO_MAX_LNCNT_R, total - 1);
	/* the video layer stacks both MVC eyes (framepacking_support) on a screen this tall */
	vi = get_current_vinfo();
	if (vi && vi->height == eye) {
		vi->height = active;
		vi->field_height = active;
		vi->vtotal = total;
		vi->info_3d = FP_3D;
	}
	fp3d_sets++;
	return 0;
}
static struct kretprobe fp3d_krp = {
	.handler = fp3d_ret,
	.kp.symbol_name = "set_tv_encp_new",
	.maxactive = 2,
};
static bool fp3d_krp_on;

/* the stacked MVC picture (2205 lines) is over the layer's 2160-line source limit, which halves it with a line skip */
static int fp3d_filt_pre(struct kprobe *p, struct pt_regs *regs)
{
	struct disp_info_s *in = (struct disp_info_s *)regs->regs[0];
	const struct vframe_s *vf = (const struct vframe_s *)regs->regs[1];

	if (READ_ONCE(fp3d) && in && vf && (vf->type & VIDTYPE_MVC) && vf->height > in->src_height_max &&
	    vf->height <= 2250)
		in->src_height_max = vf->height;
	return 0;
}
static struct kprobe fp3d_filt_kp = {
	.symbol_name = "vpp_set_filters",
	.pre_handler = fp3d_filt_pre,
};
static bool fp3d_filt_on;

/* osd_sync.h: the compositor's frame request, with where it puts the menus on the screen */
struct fp3d_flip {
	u32 background_w, background_h, fullscreen_w, fullscreen_h, position_x, position_y, position_w, position_h;
};
struct fp3d_hwc_cmd {
	int out_fen_fd;
	unsigned char hdr_mode;
	struct fp3d_flip disp_info;
};

/* osd_sync.h: one layer of the compositor's frame, placed on its screen */
struct fp3d_layer {
	int magic, len;
	unsigned int xoffset, yoffset;
	int in_fen_fd, out_fen_fd, width, height, format, shared_fd;
	unsigned int op, type, dst_x, dst_y, dst_w, dst_h;
};
static u32 fp3d_hwc_w, fp3d_hwc_h;	/* the screen the compositor sizes for: the mode it last set */

static int fp3d_frame_pre(struct kprobe *p, struct pt_regs *regs)
{
	struct fp3d_hwc_cmd *cmd = (struct fp3d_hwc_cmd *)regs->regs[1];

	if (cmd) {
		WRITE_ONCE(fp3d_hwc_w, 2 * cmd->disp_info.position_x + cmd->disp_info.position_w);
		WRITE_ONCE(fp3d_hwc_h, 2 * cmd->disp_info.position_y + cmd->disp_info.position_h);
	}
	return 0;
}
static struct kprobe fp3d_frame_kp = {
	.symbol_name = "osd_sync_do_hwc",
	.pre_handler = fp3d_frame_pre,
};
static bool fp3d_frame_on;

/* frame packing bypasses the compositor, which keeps placing the menus for its old screen; frame packed, they span both eyes */
static int fp3d_layer_pre(struct kprobe *p, struct pt_regs *regs)
{
	struct fp3d_layer *l = (struct fp3d_layer *)regs->regs[2];
	u32 sw = READ_ONCE(fp3d_hwc_w), sh = READ_ONCE(fp3d_hwc_h);
	struct vinfo_s *vi;

	if (!READ_ONCE(fp3d) || !l || !sw || !sh)
		return 0;
	vi = get_current_vinfo();
	if (vi && (vi->height == 2205 || vi->height == 1470) && sh != vi->height) {	/* a frame-packed 1080p or 720p screen */
		l->dst_x = l->dst_x * vi->width / sw;
		l->dst_w = l->dst_w * vi->width / sw;
		l->dst_y = l->dst_y * vi->height / sh;
		l->dst_h = l->dst_h * vi->height / sh;
	}
	return 0;
}
static struct kprobe fp3d_axis_kp = {
	.symbol_name = "osd_sync_request_render",
	.pre_handler = fp3d_layer_pre,
};
static bool fp3d_axis_on;

static struct kretprobe dcu_krp = {
	.handler = dcu_ret,
	.kp.symbol_name = "vd1_set_dcu",
	.maxactive = 4,
};
static bool dcu_krp_on;

static struct kretprobe la_krp = {
	.handler = la_toggled,
	.entry_handler = la_entry,
	.data_size = sizeof(bool),
	.kp.symbol_name = "recv_common_dequeue_frame",
	.maxactive = 8,
};

/* la_rec=N: the next N histograms (kind 1 decoded copy, 2 hardware, 3 VD2) to debugfs cubevp/hists */
static int la_rec;
module_param(la_rec, int, 0644);
struct la_rec_s {
	u32 kind, pts, total, step;
	u32 hist[CUBEVP_HIST];
};
#define LA_RECS 4096
static struct la_rec_s *la_recs;
static unsigned int la_rec_n;
static struct debugfs_blob_wrapper la_rec_blob;

/* vtrace=N: the next N runs of the tone-curve hook to debugfs cubevp/vtrace (-1 clears it): the frame
 * on screen, the curve applied and the output's luma (VI_HIST, the last vsync's picture after the curve) */
static int vtrace;
module_param(vtrace, int, 0644);
struct vtrace_s {
	u64 t_ns;
	u32 key;		/* the frame on screen (pts or HDMI key) */
	u32 curve_key;		/* the frame the applied curve was made for (0: not a look-ahead curve) */
	u16 source, index;	/* CUBEVP_SRC_*, the vframe's index */
	u16 g[3];		/* applied gain at grid points 48, 80, 112 */
	u16 fp;		/* HDMI, vtrace on: 1 the shown buffer still holds what was measured, 0 not known, else see fp_check */
	u32 luma_sum, pix_sum;	/* VI_HIST of the picture sent out during the last vsync */
};
#define VTRACE_MAX 8192
static struct vtrace_s *vtraces;
static unsigned int vtrace_n;
static struct debugfs_blob_wrapper vtrace_blob;

/* HDMI buffer fingerprints: a few rows sampled when a frame is measured, checked again while it is shown */
#define FP_RING 32
#define FP_ROWS 8
struct fp_s {
	u32 key;
	phys_addr_t y;
	u32 ystride, rows;
	u64 sum[FP_ROWS];
	u64 t_ns;
};
static struct fp_s fp_ring[FP_RING];
static unsigned int fp_head;
static DEFINE_SPINLOCK(fp_lock);
static unsigned long fp_checked, fp_bad;
module_param(fp_checked, ulong, 0444);
module_param(fp_bad, ulong, 0444);

static void fp_take(phys_addr_t y, u32 ystride, u32 rows, u64 *sum)
{
	const u8 *p = phys_to_virt(y);
	u32 i, k;

	for (i = 0; i < FP_ROWS; i++) {
		u32 r = rows * (2 * i + 1) / (2 * FP_ROWS) / 4 * 4;
		const u64 *q = (const u64 *)(p + (size_t)r * ystride + (ystride / 2 & ~63u));

		codec_mm_dma_flush((void *)q, 64, DMA_BIDIRECTIONAL);
		sum[i] = 0;
		for (k = 0; k < 8; k++)
			sum[i] = (sum[i] ^ q[k]) * 0x100000001b3ull;
	}
}

static void fp_note(const struct la_desc *d)
{
	unsigned long flags;
	struct fp_s f = { d->pts, d->y, d->ystride, min_t(u32, d->h, d->yrows) };

	f.t_ns = ktime_get_ns() - d->t_ns;
	fp_take(f.y, f.ystride, f.rows, f.sum);
	spin_lock_irqsave(&fp_lock, flags);
	fp_ring[fp_head++ % FP_RING] = f;
	spin_unlock_irqrestore(&fp_lock, flags);
}

/* 1: the buffer shown for key still holds what was measured, else the rows that changed (see below), 0: not known */
static u16 fp_check(u32 key)
{
	unsigned long flags;
	struct fp_s f = { 0 };
	unsigned int i;

	spin_lock_irqsave(&fp_lock, flags);
	for (i = 0; i < FP_RING; i++)
		if (fp_ring[i].key == key && fp_ring[i].y) {
			f = fp_ring[i];
			break;
		}
	spin_unlock_irqrestore(&fp_lock, flags);
	if (!f.y || !la_mapped(f.y, (size_t)f.ystride * f.rows))
		return 0;
	{
		u64 now[FP_ROWS];
		u16 bad = 0;

		fp_take(f.y, f.ystride, f.rows, now);
		for (i = 0; i < FP_ROWS; i++)
			if (now[i] != f.sum[i])
				bad |= 1u << i;
		fp_checked++;
		if (!bad)
			return 1;
		fp_bad++;
		/* bits 0-7: the sample rows (top to bottom) that changed; 8-15: ms from capture to measuring */
		return bad | (u16)min_t(u64, div_u64(f.t_ns, 1000000), 255) << 8;
	}
}

static void la_record(u32 kind, u32 pts, const u32 *hist, u32 step)
{
	unsigned long flags;
	struct la_rec_s *r;
	u32 i, total = 0;

	if (READ_ONCE(la_rec) <= 0 || !la_recs)
		return;
	spin_lock_irqsave(&la_lock, flags);
	if (la_rec > 0 && la_rec_n < LA_RECS) {
		la_rec--;
		r = &la_recs[la_rec_n++];
		r->kind = kind;
		r->pts = pts;
		r->step = step;
		for (i = 0; i < CUBEVP_HIST; i++) {
			r->hist[i] = hist[i];
			total += hist[i];
		}
		r->total = total;
		la_rec_blob.size = la_rec_n * sizeof(*r);
	}
	spin_unlock_irqrestore(&la_lock, flags);
}

/* The decoded frames' histograms, for the brain (CUBEVP_IOC_GET_AHEAD). */
#define LA_RES 32
struct la_res_s {
	u32 pts, total;
	u32 hist[CUBEVP_HIST];
	u16 bars[8], rows, cols;	/* top, bottom, left, right; subtitles top at/height, bottom at/height */
};

/* Bars: edge rows/columns whose brightest sample is <= BAR_Y; a short text band inside a bar still counts as bar. */
#define BAR_Y 22	/* 8-bit limited: 16 black, 22 ~0.02 nits in PQ */
#define BAR_MAX 1100	/* sampled rows or columns */
static u8 bar_rowmax[BAR_MAX], bar_colmax[BAR_MAX];

static void bars_reset(void)
{
	memset(bar_rowmax, 0, sizeof(bar_rowmax));
	memset(bar_colmax, 0, sizeof(bar_colmax));
}

static inline void bars_add(u32 ri, u32 ci, int y)
{
	if (ri < BAR_MAX && y > bar_rowmax[ri])
		bar_rowmax[ri] = y;
	if (ci < BAR_MAX && y > bar_colmax[ci])
		bar_colmax[ci] = y;
}

/* the bar at one end of the rows, and a subtitle band inside it (0, 0: none) */
static void edge_bar(u32 n, int from_end, u32 *bar, u32 *sub_at, u32 *sub_h)
{
	u32 i = 0, j, k;
#define ROW(x) bar_rowmax[from_end ? n - 1 - (x) : (x)]

	while (i < n && ROW(i) <= BAR_Y)
		i++;
	*bar = i;
	*sub_at = *sub_h = 0;
	for (j = i; j < n && ROW(j) > BAR_Y; j++)
		;
	for (k = j; k < n && ROW(k) <= BAR_Y; k++)
		;
	if (i > 0 && j > i && k - j >= 2 && (j - i) * 100 <= n * 12 && k * 100 <= n * 35 && k < n) {
		*sub_at = i;
		*sub_h = j - i;
		*bar = k;
	}
#undef ROW
}

/* nr, nc sampled rows and columns, step apart */
static void bars_get(u32 nr, u32 nc, u32 step, u16 *bars)
{
	u32 i, b, at, h;

	nr = min_t(u32, nr, BAR_MAX);
	nc = min_t(u32, nc, BAR_MAX);
	edge_bar(nr, 0, &b, &at, &h);
	bars[0] = b * step;
	bars[4] = at * step;
	bars[5] = h * step;
	edge_bar(nr, 1, &b, &at, &h);
	bars[1] = b * step;
	bars[6] = at * step;
	bars[7] = h * step;
	for (i = 0; i < nc && bar_colmax[i] <= BAR_Y; i++)
		;
	bars[2] = i * step;
	for (i = 0; i < nc && bar_colmax[nc - 1 - i] <= BAR_Y; i++)
		;
	bars[3] = i * step;
}
static struct la_res_s la_res[LA_RES];
static u64 la_res_seq;	/* la_res[seq % LA_RES] for the last LA_RES seqs */
static DECLARE_WAIT_QUEUE_HEAD(la_res_wq);

/* Curves from the brain, each for one frame (CUBEVP_IOC_SET_TAGGED). */
#define TAGGED 24
static struct cubevp_tagged tagged[TAGGED];
static bool tagged_used[TAGGED];
static unsigned long tagged_hits, tagged_misses;
static u32 tagged_last_dp;	/* the frame the hook last ran for */
module_param(tagged_hits, ulong, 0444);
module_param(tagged_misses, ulong, 0444);
/*
 * hold_ms: a frame on screen the brain has no curve for (a look-ahead miss, mostly protected video) keeps the last
 * look-ahead curve, for up to hold_ms after it was last hit, instead of dropping for a frame or two to the base
 * curve, which flashes the picture. 0: off (the old fallback).
 */
static int hold_ms = 250;
module_param(hold_ms, int, 0644);
static unsigned long hold_used;	/* frames shown with a held curve */
module_param(hold_used, ulong, 0444);
static struct {
	u64 t_ns;
	u32 gain[CUBEVP_GAINS], cg[CUBEVP_CGAIN], oe[CUBEVP_GAINS];
	bool valid, cg_use, oe_own;
} held;

static bool la_logging(void)
{
	int n = READ_ONCE(la_log);

	if (n <= 0)
		return false;
	WRITE_ONCE(la_log, n - 1);
	return true;
}

/* dvsei_dump=N: the next N decoded frames' Dolby Vision SEI/RPU bytes to debugfs cubevp/dvsei (-1 clears) */
static int dvsei_dump;
module_param(dvsei_dump, int, 0644);
#define DVSEI_MAX 96
#define DVSEI_BYTES 1536
struct dvsei_rec {
	u32 pts, size, fmt, sig;
	u8 data[DVSEI_BYTES];
};
static struct dvsei_rec *dvseis;
static unsigned int dvsei_n;
static struct debugfs_blob_wrapper dvsei_blob;

static void dv_syn_hist(int *hist, u32 mx, u32 av);
/* Dolby Vision frames' RPU: asked of the decoder's own provider ("dvbldec") from a work item soon after each frame is decoded,
 * as the Dolby driver does at display time; only the frame's index is needed */
static int dvmd = 1;
module_param(dvmd, int, 0644);
#define DVQ 16
struct dvq_e {
	u32 pts, index;
	bool secure;
};
static struct dvq_e dvq[DVQ];
static unsigned int dvq_h, dvq_t;
static DEFINE_SPINLOCK(dvq_lock);
static struct vframe_s *dvfake;
static int (*notify_prov)(const char *, int, void *);
static unsigned long dvmd_asked, dvmd_got, dvmd_dropped;
module_param(dvmd_asked, ulong, 0444);
module_param(dvmd_got, ulong, 0444);
module_param(dvmd_dropped, ulong, 0444);

/* the RPU bytes of one frame from the decoder's aux data (entries: size, type, payload, big-endian), as the Dolby driver
 * takes them: HEVC SEI after its NAL header (escaped bytes undone), AV1 OBU bits shifted back */
static int dv_rpu_get(const u8 *aux, int n, u8 *rpu, int cap)
{
	int p = 0;

	while (p + 8 <= n) {
		const u32 sz = get_unaligned_be32(aux + p), ty = get_unaligned_be32(aux + p + 4);
		const u8 *pl = aux + p + 8;
		int i, o = 0, zeros = 0;

		if (!sz || sz > (u32)(n - p - 8))
			return 0;
		if (ty == 0x01000000 && sz > 3) {
			for (i = 2; i < (int)sz && o < cap; i++) {
				if (zeros >= 2 && pl[i] == 3) {
					zeros = 0;
					continue;
				}
				rpu[o++] = pl[i];
				zeros = pl[i] ? 0 : zeros + 1;
			}
			return o;
		}
		if ((ty & 0xffff0000) == 0x14000000 && sz > 14 && pl[0] == 0xb5 && pl[1] == 0 && pl[2] == 0x3b && pl[3] == 0 &&
		    pl[4] == 0 && pl[5] == 8 && pl[6] == 0 && pl[7] == 0x37 && pl[8] == 0xcd && pl[9] == 8) {
			int len;

			rpu[o++] = 0x19;
			if (pl[11] & 0x10) {
				len = 0x100 | ((pl[11] & 0x0f) << 4) | ((pl[12] >> 4) & 0x0f);
				if ((pl[12] & 8) || 13 + len >= (int)sz)
					return 0;
				for (i = 0; i < len && o < cap; i++)
					rpu[o++] = ((pl[12 + i] & 7) << 5) | ((pl[13 + i] >> 3) & 0x1f);
			} else {
				len = ((pl[10] & 0x1f) << 3) | ((pl[11] >> 5) & 7);
				if (12 + len >= (int)sz)
					return 0;
				for (i = 0; i < len && o < cap; i++)
					rpu[o++] = ((pl[11 + i] & 0x0f) << 4) | ((pl[12 + i] >> 4) & 0x0f);
			}
			return o;
		}
		p += 8 + sz;
	}
	return 0;
}

static u32 rpu_bits(const u8 *r, int n, int pos, int cnt)
{
	u32 v = 0;

	while (cnt-- > 0) {
		v = v << 1 | (pos >> 3 < n ? (r[pos >> 3] >> (7 - (pos & 7))) & 1 : 0);
		pos++;
	}
	return v;
}

static int rpu_ue(const u8 *r, int n, int *pos)
{
	int z = 0, v;

	while (z < 16 && !rpu_bits(r, n, *pos + z, 1))
		z++;

	if (z >= 16)
		return -1;
	*pos += z + 1;
	v = (1 << z) - 1 + rpu_bits(r, n, *pos, z);
	*pos += z;
	return v;
}

/* DM metadata's extension blocks start on a byte, level 1 first (ue length 5, level 1): its 12-bit PQ min, max, avg; level 4's anchor */
static bool dv_rpu_l1(const u8 *r, int n, u32 *mn, u32 *mx, u32 *av, u32 *an)
{
	int b;

	for (b = 3; b + 8 < n; b++) {
		int pos, k;

		if (r[b] != 0x30 || (r[b + 1] & 0xf8) != 0x08)
			continue;
		pos = b * 8 + 13;
		*mn = rpu_bits(r, n, pos, 12);
		*mx = rpu_bits(r, n, pos + 12, 12);
		*av = rpu_bits(r, n, pos + 24, 12);
		if (*mx <= *mn || *av > *mx || *av < *mn)
			continue;
		*an = 0;
		pos = b * 8;
		for (k = 0; k < 10 && pos + 16 < n * 8; k++) {
			int len = rpu_ue(r, n, &pos), lv;

			if (len <= 0 || len > 40)
				break;
			lv = rpu_bits(r, n, pos, 8);
			pos += 8;
			if (lv == 4 && len >= 3)
				*an = rpu_bits(r, n, pos, 12);
			pos += len * 8;
		}
		return true;
	}
	return false;
}

/* validation: what the decoder-side parse and the Dolby driver's display-side parse each gave, per frame */
static int dvmd_rec;
module_param(dvmd_rec, int, 0644);
struct dvm_rec { u32 kind, pts, mn, mx, av, an; };
#define DVM_RECS 1024
static struct dvm_rec *dvm_recs;
static unsigned int dvm_n;
static struct debugfs_blob_wrapper dvm_blob;
static DEFINE_SPINLOCK(dvm_lock);

static void dvm_note(u32 kind, u32 pts, u32 mn, u32 mx, u32 av, u32 an)
{
	unsigned long flags;

	if (READ_ONCE(dvmd_rec) <= 0 || !dvm_recs)
		return;
	spin_lock_irqsave(&dvm_lock, flags);
	if (dvmd_rec > 0 && dvm_n < DVM_RECS) {
		dvm_recs[dvm_n++] = (struct dvm_rec){ kind, pts, mn, mx, av, an };
		dvm_blob.size = dvm_n * sizeof(*dvm_recs);
		if (kind == 1)
			dvmd_rec--;
	}
	spin_unlock_irqrestore(&dvm_lock, flags);
}

static int dvmd_ahead = 1;
module_param(dvmd_ahead, int, 0644);
static unsigned long dvmd_pub, dvmd_bad;
module_param(dvmd_pub, ulong, 0444);
module_param(dvmd_bad, ulong, 0444);

static void dvmd_work_fn(struct work_struct *w)
{
	struct dvq_e e;
	unsigned long flags;

	for (;;) {
		struct provider_aux_req_s *req;
		struct dvsei_rec *r;
		u8 buf[DVSEI_BYTES];
		int sz;

		spin_lock_irqsave(&dvq_lock, flags);
		if (dvq_h == dvq_t) {
			spin_unlock_irqrestore(&dvq_lock, flags);
			return;
		}
		e = dvq[dvq_t++ % DVQ];
		spin_unlock_irqrestore(&dvq_lock, flags);
		if (!notify_prov || !dvfake)
			continue;
		req = kzalloc(sizeof(*req) + 256, GFP_KERNEL);	/* the decoders write only the first fields */
		if (!req)
			continue;
		dvfake->index = e.index;
		req->vf = dvfake;
		dvmd_asked++;
		notify_prov("dvbldec", VFRAME_EVENT_RECEIVER_GET_AUX_DATA, req);
		sz = req->aux_size;
		if (req->aux_buf && sz > 8 && sz <= (int)sizeof(buf) && !probe_kernel_read(buf, req->aux_buf, sz)) {
			dvmd_got++;
			{
				u8 rpu[DVSEI_BYTES];
				int rn = dv_rpu_get(buf, sz, rpu, sizeof(rpu));
				u32 mn, mx, av, an;

				if (rn > 16 && dv_rpu_l1(rpu, rn, &mn, &mx, &av, &an)) {
					static const u16 nobars[8];
					static int hist[CUBEVP_HIST];

					dvm_note(1, e.pts, mn, mx, av, an);
					if (e.secure && READ_ONCE(dvmd_ahead) && READ_ONCE(lldv)) {
						dv_syn_hist(hist, mx, an ?: av);
						la_result(e.pts, 3840 * 2160, (const u32 *)hist, nobars, 0, 0);
						dvmd_pub++;
					}
				} else {
					dvmd_bad++;
				}
			}
			if (READ_ONCE(dvsei_dump) > 0 && dvseis && dvsei_n < DVSEI_MAX) {
				r = &dvseis[dvsei_n];
				memset(r, 0, sizeof(*r));
				memcpy(r->data, buf, sz);
				r->pts = e.pts;
				r->size = sz;
				r->fmt = e.index;
				dvsei_n++;
				dvsei_blob.size = dvsei_n * sizeof(*r);
				WRITE_ONCE(dvsei_dump, dvsei_dump - 1);
			}
		}
		kfree(req);
	}
}
static DECLARE_WORK(dvmd_work, dvmd_work_fn);

static void dvsei_take(const struct vframe_s *vf)
{
	unsigned long flags;

	if (READ_ONCE(dvsei_dump) < 0 && dvseis) {
		dvsei_n = 0;
		dvsei_blob.size = 0;
		WRITE_ONCE(dvsei_dump, 0);
	}
	if (!READ_ONCE(dvmd) || !la_wq || !notify_prov)
		return;
	/* protected Dolby Vision only: a local film (Kodi, FEL included) has its pixels to measure and pays nothing for this */
	if (READ_ONCE(fel_el) || !((vf->flag & VFRAME_FLAG_VIDEO_SECURE) || vf->mem_sec || codec_mm_video_tvp_enabled()))
		return;
	spin_lock_irqsave(&dvq_lock, flags);
	if (dvq_h - dvq_t >= DVQ) {
		dvq_t++;
		dvmd_dropped++;
	}
	dvq[dvq_h++ % DVQ] = (struct dvq_e){ vf->pts, vf->index,
					    (vf->flag & VFRAME_FLAG_VIDEO_SECURE) || vf->mem_sec || codec_mm_video_tvp_enabled() };
	spin_unlock_irqrestore(&dvq_lock, flags);
	queue_work(la_wq, &dvmd_work);
}

/* Decoder thread, preemption off: copy the description, nothing more. */
static int la_pre(struct kprobe *kp, struct pt_regs *regs)
{
	const struct vframe_s *vf = (const struct vframe_s *)regs->regs[1];
	struct la_desc d = {0};
	unsigned long flags;
	bool dv;

	if (!vf)
		return 0;
	dv = (vf->signal_type & (1u << 30)) || (vf->signal_type & 0x23ffffff) == 0x23020202;
	if (dv || READ_ONCE(dvsei_dump) < 0)
		dvsei_take(vf);
	if (READ_ONCE(fel_el)) {
		/* FEL: neither layer is flagged DV here; only the widest (base layer) is measured, for its bars */
		u32 w = vf->width;

		dv = true;
		if (w > READ_ONCE(fel_bl_w))
			WRITE_ONCE(fel_bl_w, w);
		if (w && (!READ_ONCE(fel_el_w) || w < READ_ONCE(fel_el_w)))
			WRITE_ONCE(fel_el_w, w);
		if (w < READ_ONCE(fel_bl_w) || READ_ONCE(fel_el_w) * 2 > w) {
			WRITE_ONCE(fel_el_sig, (int)vf->signal_type);
			fel_skipped++;
			return 0;
		}
	} else {
		if (READ_ONCE(vd2feed))
			feed_push(vf);
		if (READ_ONCE(vd3bars))
			bar_push(vf);
		gs_push(vf);
	}
	/* DV: the base layer isn't the picture on screen, so it is measured only for its bars */
	if (dv)
		la_dv++;
	d.t_ns = ktime_get_ns();
	d.pts = vf->pts;
	d.pts_us = vf->pts_us64;
	d.sig = vf->signal_type;
	d.dv = dv;
	d.index = vf->index;
	d.type = vf->type;
	d.flag = vf->flag;
	d.w = vf->width;
	d.h = vf->height;
	d.y = vf->canvas0_config[0].phy_addr;
	d.ystride = vf->canvas0_config[0].width;
	d.yrows = vf->canvas0_config[0].height;
	d.uv = vf->canvas0_config[1].phy_addr;
	d.uvstride = vf->canvas0_config[1].width;
	d.endian = vf->canvas0_config[0].endian;
	d.bmode = vf->canvas0_config[0].block_mode;
	d.mem_sec = vf->mem_sec;
	if (la_logging())
		pr_info("cubevp la dec t=%llu pts=%u us=%llu idx=%u %ux%u y=%pa/%u/%u uv=%pa/%u type=%x flag=%x planes=%u e=%u bm=%u comp=%ux%u sec=%d\n",
			d.t_ns, d.pts, d.pts_us, d.index, d.w, d.h, &d.y, d.ystride, d.yrows, &d.uv, d.uvstride,
			d.type, d.flag, vf->plane_num, d.endian, d.bmode, vf->compWidth, vf->compHeight, vf->mem_sec);
	spin_lock_irqsave(&la_lock, flags);
	la_seen++;
	if (la_head - la_tail >= LA_RING) {
		la_tail++;
		la_dropped++;
	}
	la_q[la_head++ % LA_RING] = d;
	spin_unlock_irqrestore(&la_lock, flags);
	queue_work(la_wq, &la_work);
	return 0;
}

static struct kprobe la_kp = {
	.symbol_name = "vdec_vframe_ready",
	.pre_handler = la_pre,
};

/* HDMI input lag: write done (hd_pre) -> first vsync on screen (hook) */
#define HD_LAG_N 16
static struct { u32 key; u64 t_ns; } hd_lag_ring[HD_LAG_N];
static unsigned int hd_lag_i, hd_lag_last;
static unsigned int hd_lag_us, hd_frame_us;
static u64 hd_lag_prev;
module_param(hd_lag_us, uint, 0644);	/* the brain zeroes it when a setting that changes the delay does */
module_param(hd_frame_us, uint, 0444);

static DEFINE_SPINLOCK(hd_lag_lock);

/* the screen delay the look-ahead has: from when the frame's measurement is done */
static void hd_lag_measured(u32 key)
{
	unsigned long flags;

	spin_lock_irqsave(&hd_lag_lock, flags);
	hd_lag_ring[hd_lag_i % HD_LAG_N].key = key;
	hd_lag_ring[hd_lag_i % HD_LAG_N].t_ns = ktime_get_ns();
	hd_lag_i++;
	spin_unlock_irqrestore(&hd_lag_lock, flags);
}

static void hd_lag_shown(u32 key)
{
	u64 now = ktime_get_ns();
	int k;

	if (key == hd_lag_last)
		return;
	hd_lag_last = key;
	spin_lock(&hd_lag_lock);
	for (k = 0; k < HD_LAG_N; k++)
		if (hd_lag_ring[k].key == key && now > hd_lag_ring[k].t_ns) {
			u32 us = (u32)div_u64(now - hd_lag_ring[k].t_ns, 1000);

			WRITE_ONCE(hd_lag_us, hd_lag_us ? (hd_lag_us * 7 + us) / 8 : us);
			break;
		}
	spin_unlock(&hd_lag_lock);
}

/* vdin_isr labels the frame it has just started writing (RDMA latches its address a vsync early) and hands it to
 * the display one interrupt later: measured then, once written, or the picture is mostly the one 8 buffers back */
static int hd_defer = 1;
module_param(hd_defer, int, 0644);
static struct la_desc hd_pend;
static bool hd_have_pend;

/* vdin interrupt; HDMI frames carry no pts, so ready_jiffies64 is the key */
static int hd_pre(struct kprobe *kp, struct pt_regs *regs)
{
	const struct vframe_s *vf = (const struct vframe_s *)regs->regs[0];
	struct la_desc d = {0};
	unsigned long flags;

	if (!vf || vf->source_type != VFRAME_SOURCE_TYPE_HDMI || !vf->ready_jiffies64)
		return 0;
	d.hdmi = 1;
	d.sig = vf->signal_type;
	d.t_ns = ktime_get_ns();
	d.pts = HD_PTS(vf->ready_jiffies64);
	if (d.t_ns - hd_lag_prev > 500000000ull)
		WRITE_ONCE(hd_lag_us, 0);	/* a new run of frames: the old average is no longer this signal's */
	hd_lag_prev = d.t_ns;
	if (vf->duration) {
		u32 fu = vf->duration * 1000000u / 96000;

		if (fu != READ_ONCE(hd_frame_us))
			WRITE_ONCE(hd_lag_us, 0);	/* another frame rate */
		WRITE_ONCE(hd_frame_us, fu);
	}
	gs_push_hd(vf, d.pts);
	d.index = vf->index;
	d.type = vf->type;
	d.flag = vf->flag;
	d.planes = vf->plane_num;
	d.bitdepth = vf->bitdepth;
	d.w = vf->width;
	d.h = vf->height;
	d.y = vf->canvas0_config[0].phy_addr;
	d.ystride = vf->canvas0_config[0].width;
	d.yrows = vf->canvas0_config[0].height;
	d.uv = vf->canvas0_config[1].phy_addr;
	d.uvstride = vf->canvas0_config[1].width;
	d.endian = vf->canvas0_config[0].endian;
	d.bmode = vf->canvas0_config[0].block_mode;
	d.mem_sec = vf->mem_sec;
	d.head = (d.type & VIDTYPE_COMPRESS) ? vf->compHeadAddr : 0;
	d.cw = vf->compWidth;
	d.ch = vf->compHeight;
	if (la_logging())
		pr_info("cubevp hd in t=%llu key=%u idx=%u %ux%u y=%pa/%u/%u uv=%pa/%u type=%x flag=%x planes=%u bd=%x e=%u bm=%u comp=%ux%u sec=%d\n",
			d.t_ns, d.pts, d.index, d.w, d.h, &d.y, d.ystride, d.yrows, &d.uv, d.uvstride,
			d.type, d.flag, d.planes, d.bitdepth, d.endian, d.bmode, vf->compWidth, vf->compHeight, vf->mem_sec);
	if (READ_ONCE(hd_defer) && !(vf->flag & VFRAME_FLAG_GAME_MODE)) {
		struct la_desc now = d;
		bool have = hd_have_pend && now.t_ns - hd_pend.t_ns < 150000000ull;

		d = hd_pend;
		hd_pend = now;
		hd_have_pend = true;
		if (!have)
			return 0;
	} else {
		hd_have_pend = false;
	}
	spin_lock_irqsave(&la_lock, flags);
	hd_seen++;
	if (la_head - la_tail >= LA_RING) {
		la_tail++;
		la_dropped++;
	}
	la_q[la_head++ % LA_RING] = d;
	spin_unlock_irqrestore(&la_lock, flags);
	queue_work(la_wq, &la_work);
	return 0;
}

static struct kprobe hd_kp = {
	.symbol_name = "vdin_set_vframe_prop_info",
	.pre_handler = hd_pre,
};

static bool la_mapped(phys_addr_t a, size_t len)
{
	return a && len && pfn_valid(PHYS_PFN(a)) && pfn_valid(PHYS_PFN(a + len - 1));
}

static void la_result(u32 pts, u32 total, const u32 *hist, const u16 *bars, u32 rows, u32 cols)
{
	unsigned long flags;
	struct la_res_s *res;

	spin_lock_irqsave(&la_lock, flags);
	res = &la_res[(la_res_seq + 1) % LA_RES];
	res->pts = pts;
	res->total = total;
	memcpy(res->hist, hist, sizeof(res->hist));
	memcpy(res->bars, bars, sizeof(res->bars));
	res->rows = rows;
	res->cols = cols;
	la_res_seq++;
	spin_unlock_irqrestore(&la_lock, flags);
	wake_up_interruptible(&la_res_wq);
}

/* Limited-range BT.2020 Y'CbCr (PQ) -> max(R',G',B') bin (128 PQ-uniform). */
static inline int la_bin(int Y, int U, int V)
{
	/* << 20: y = (Y - 16) / 219, cb/cr = (U/V - 128) / 224, BT.2020 NCL */
	int yy = (Y - 16) * 4788, cb = (U - 128) * 4681, cr = (V - 128) * 4681;
	int R = yy + ((cr * 1510) >> 10), B = yy + ((cb * 1927) >> 10);
	int G = yy - ((cb * 168) >> 10) - ((cr * 585) >> 10);

	return clamp(max3(R, G, B) >> 13, 0, CUBEVP_HIST - 1);
}

/* Profile 5's base layer, Dolby IPT-PQ-c2 (full range): through L'M'S' and the PQ table to BT.2020 linear, binned as the others. */
static u32 p5_thr[CUBEVP_HIST];

static int la_bin_p5(int Y, int U, int V)
{
	const int y = Y * 16444, u = U - 128, v = V - 128;
	const s64 l = pq12_nits[clamp((y + u * 1604 + v * 3375) >> 10, 0, 4095)];
	const s64 m = pq12_nits[clamp((y - u * 1873 + v * 2191) >> 10, 0, 4095)];
	const s64 s = pq12_nits[clamp((y + u * 536 - v * 11131) >> 10, 0, 4095)];
	const s64 r = (200830 * l - 141949 * m + 6656 * s) >> 16;
	const s64 g = (117017 * m - 43000 * l - 8483 * s) >> 16;
	const s64 b = (67505 * s + 1138 * l - 3097 * m) >> 16;
	const s64 x = max3(r, g, b);
	int lo = 0, hi = CUBEVP_HIST - 1;

	if (!p5_thr[1]) {
		int i;

		for (i = 0; i < CUBEVP_HIST; i++)
			p5_thr[i] = pq12_nits[i * 4095 / CUBEVP_HIST];
	}
	while (lo < hi) {
		const int mid = (lo + hi + 1) / 2;

		if (x >= p5_thr[mid])
			lo = mid;
		else
			hi = mid - 1;
	}
	return lo;
}

static u32 band_from(u32 h, u32 top, u32 bottom)
{
	return h - bottom - (h - top - bottom) * (u32)clamp(READ_ONCE(subs_band), 0, 50) / 100;
}

/* the band's first row for a decoded copy of h rows (h when off or the bars aren't known yet) */
static u32 subs_from(u32 h)
{
	if (!READ_ONCE(la_subs) || sb_rows != h || sb_top + sb_bottom >= h)
		return h;
	return band_from(h, sb_top, sb_bottom);
}

/* The rows and columns of a decoded copy (rows x cols, the whole frame) the DTM measures: the part on screen
 * after zoom and masks, less the letterbox bars. */
static void vis_span(u32 rows, u32 cols, u32 *r0, u32 *r1, u32 *c0, u32 *c1)
{
	u32 vt = (u32)READ_ONCE(vis_t) * rows / 10000, vb = (u32)READ_ONCE(vis_b) * rows / 10000;
	u32 vl = (u32)READ_ONCE(vis_l) * cols / 10000, vr = (u32)READ_ONCE(vis_r) * cols / 10000;

	if (sb_rows == rows && time_before(jiffies, sb_jiffies + HZ) && sb_top + sb_bottom < rows) {
		vt = max(vt, sb_top);
		vb = max(vb, sb_bottom);
	}
	if (vt + vb + 16 >= rows)
		vt = vb = 0;
	if (vl + vr + 16 >= cols)
		vl = vr = 0;
	*r0 = vt;
	*r1 = rows - vb;
	*c0 = vl;
	*c1 = cols - vr;
}

/* A hardware histogram's rows (start << 16 | end) for a picture h rows high: the part on screen, below the top bar
 * and above the bottom one (above the subtitle band when that is on). The bars from the decoded copy, else from
 * VD3's search (protected video). cropped: the picture is already the part on screen (VD1); else the whole frame (VD2). */
static u32 subs_window(u32 h, bool cropped)
{
	u32 rows = 0, top = 0, bottom = 0, vt, vb, start, end, vs, ve;

	if (!h)
		return 0;
	if (sb_rows && time_before(jiffies, sb_jiffies + HZ)) {
		rows = sb_rows;
		top = sb_top;
		bottom = sb_bottom;
	} else if (READ_ONCE(vd3_bar_rows) > 0 && READ_ONCE(vd3_bar_top) >= 0 && READ_ONCE(vd3_bar_bottom) >= 0) {
		rows = READ_ONCE(vd3_bar_rows);
		top = READ_ONCE(vd3_bar_top);
		bottom = READ_ONCE(vd3_bar_bottom);
	}
	if (!rows) {
		rows = h;
		top = bottom = 0;
	}
	if (top + bottom >= rows)
		top = bottom = 0;
	vt = (u32)READ_ONCE(vis_t) * rows / 10000;
	vb = (u32)READ_ONCE(vis_b) * rows / 10000;
	if (vt + vb + 16 >= rows)
		vt = vb = 0;
	start = max(top, vt);
	end = min(READ_ONCE(la_subs) ? band_from(rows, top, bottom) : rows - bottom, rows - vb);
	if (end <= start)
		return h - 1;
	if (cropped) {
		u32 n = rows - vt - vb;

		vs = (start - vt) * h / n;
		ve = (end - vt) * h / n;
	} else {
		vs = start * h / rows;
		ve = end * h / rows;
	}
	return ve > vs + 16 ? vs << 16 | (ve - 1) : h - 1;
}

static inline bool subs_colour(int U, int V)
{
	return abs(V - 128) <= 16 && U - 128 >= -90 && U - 128 <= 12;	/* white to yellow */
}

/* the band's text-like samples back into the histogram, less up to SUBS_SHARE of the band from the top */
static u32 subs_merge(u32 *hist, const u32 *band, u32 band_n)
{
	u32 keep = band_n * SUBS_SHARE / 100, out = 0;
	int i;

	for (i = CUBEVP_HIST - 1; i >= 0; i--) {
		u32 take = min(band[i], keep);

		keep -= take;
		out += take;
		hist[i] += band[i] - take;
	}
	subs_left_out += out;
	return out;
}

static void subs_bars(u32 h, const u16 *bars)
{
	u32 t = bars[0], b = bars[1];

	/* letterbox bars match: a dark edge of the picture beyond the other bar isn't bar */
	if (t > b + h / 33)
		t = b;
	else if (b > t + h / 33)
		b = t;
	sb_rows = h;
	sb_top = t;
	sb_bottom = b;
	sb_jiffies = jiffies;
}

/* HDMI: the 8-bit 4:2:2 copy, a linear 10-bit full-pack frame, or a linear 4:4:4 frame (PC mode). */
static void hd_measure(const struct la_desc *d)
{
	u32 hist[CUBEVP_HIST] = {0}, band[CUBEVP_HIST] = {0}, band_n = 0;
	size_t len = (size_t)d->ystride * d->yrows;
	u32 w, rows, x, r, total = 0, step = clamp(READ_ONCE(la_step), 1, 8), from, r0, r1, c0, c1;
	u32 swap = READ_ONCE(la_swap) & 7;
	int yo = READ_ONCE(hd_order) ? 1 : 0;
	int fmt = hd_fmt(d), rgb = !!(d->type & VIDTYPE_RGB_444), full = !!(d->sig & (1 << 25));
	bool big;
	u64 t0 = ktime_get_ns();
	const u8 *p;
	u16 bars[8];

	if (fmt < 0 || d->planes != 1 || d->mem_sec || !d->w || !d->h || !d->ystride || !d->yrows ||
	    d->bmode || (d->ystride & 7) || !la_mapped(d->y, len)) {
		la_skipped++;
		return;
	}
	/* Linear frames must contain the whole advertised image; the smaller
	 * compressed double-write canvas is intentionally allowed to be narrower. */
	if (!(d->type & VIDTYPE_COMPRESS) &&
	    ((u64)d->w * hd_bpp2(fmt) > (u64)d->ystride * 2 || d->h > d->yrows)) {
		la_skipped++;
		return;
	}
	w = min_t(u32, d->w, (u64)d->ystride * 2 / hd_bpp2(fmt)) & ~1u;
	rows = min_t(u32, d->h, d->yrows);
	if (w < 2 || rows < 2) {
		la_skipped++;
		return;
	}
	if (ktime_get_ns() - d->t_ns > 150000000ull) {	/* the source restarted meanwhile: its buffers may be someone else's now */
		la_skipped++;
		return;
	}
	p = phys_to_virt(d->y);
	/* clean and invalidate, not invalidate alone: a buffer given back to the system must not lose its new owner's dirty lines.
	 * A linear 4K frame (4:4:4) is flushed and read only on the rows measured, every HD_BIG_STEP-th. */
	big = len > (16u << 20);
	if (!big) {
		codec_mm_dma_flush((void *)p, len, DMA_BIDIRECTIONAL);
	} else {
		size_t used = (size_t)w * hd_bpp2(fmt) / 2;

		for (r = 0; r < rows; r += HD_BIG_STEP)
			codec_mm_dma_flush((void *)(p + (size_t)r * d->ystride), used, DMA_BIDIRECTIONAL);
	}
	if (READ_ONCE(vtrace) > 0)
		fp_note(d);
	if (READ_ONCE(la_dump) == 2 && la_blob.data && d->head) {	/* the frame's AFBC headers */
		size_t hn = (size_t)((d->cw + 31) / 32) * ((d->ch + 3) / 4) * 4;

		if (hn <= LA_DUMP_MAX && la_mapped(d->head, hn)) {
			codec_mm_dma_flush(phys_to_virt(d->head), hn, DMA_BIDIRECTIONAL);
			memcpy(la_blob.data, phys_to_virt(d->head), hn);
			la_blob.size = hn;
			WRITE_ONCE(la_dump, 0);
			pr_info("cubevp hd head dump key=%u %ux%u bd %x: %zu bytes\n", d->pts, d->cw, d->ch, d->bitdepth, hn);
		}
	}
	if ((READ_ONCE(la_dump) == 1 || READ_ONCE(la_dump) == 3) && la_blob.data) {
		size_t n = min_t(size_t, len, LA_DUMP_MAX);

		/* 3: the frame's last rows, where a write that stopped short shows */
		const u8 *from = READ_ONCE(la_dump) == 3 ? p + len - n :
			p + min_t(size_t, (size_t)clamp(READ_ONCE(la_dump_row), 0, (int)d->yrows) * d->ystride, len - n);

		if (big)
			codec_mm_dma_flush((void *)from, n, DMA_BIDIRECTIONAL);
		memcpy(la_blob.data, from, n);
		la_blob.size = n;
		WRITE_ONCE(la_dump, 0);
		pr_info("cubevp hd dump key=%u stride %u rows %u type %x bd %x fmt %d: %zu of %zu bytes\n",
			d->pts, d->ystride, d->yrows, d->type, d->bitdepth, fmt, n, len);
	}
	if (fmt >= HD_444_8 && !READ_ONCE(hd444) && !READ_ONCE(v444_cur)) {
		la_skipped++;	/* 4:4:4 storage: layout not yet confirmed on hardware */
		return;
	}
	thumb_hd(d, p, swap, yo, fmt, rgb, full, w, rows);
	/* Unpacking costs more per sample. At 50/60 Hz, keep up with
	 * incoming frames instead of building a stale queue of preview work. */
	if (fmt != HD_422_8 && READ_ONCE(hd_frame_us) && READ_ONCE(hd_frame_us) < 25000)
		step = max_t(u32, step, 4);
	step = (step + 1) & ~1u;	/* whole Y U Y V groups */
	if (big)
		step = roundup(step, HD_BIG_STEP);	/* only flushed rows */
	from = subs_from(rows);
	vis_span(rows, w, &r0, &r1, &c0, &c1);
	bars_reset();
	for (r = 0; r < rows; r += step) {
		const size_t row = (size_t)r * d->ystride;
		const bool in_band = r >= from || (from < rows && r < sb_top), on_row = r >= r0 && r < r1;

		for (x = 0; x + 1 < w; x += step) {
			int Y, U, V, bin;

			hd_yuv(p + row, x, fmt, rgb, full, swap, yo, &Y, &U, &V);
			bin = la_bin(Y, U, V);

			bars_add(r / step, x / step, Y);	/* the bars from the whole frame */
			if (!on_row || x < c0 || x >= c1)
				continue;	/* cropped, masked or bar: not on screen */
			band_n += in_band;
			if (in_band && bin >= SUBS_BIN && subs_colour(U, V))
				band[bin]++;
			else
				hist[bin]++;
			total++;
		}
	}
	if (band_n)
		total -= subs_merge(hist, band, band_n);
	bars_get((rows + step - 1) / step, (w - 1 + step - 1) / step, step, bars);
	subs_bars(rows, bars);
	la_record(1, d->pts, hist, step);
	la_result(d->pts, total, hist, bars, rows, w);
	hd_lag_measured(d->pts);
	if (la_logging())
		pr_info("cubevp hd hist key=%u n=%u since_in=%lluus took=%lluus\n", d->pts, total,
			div_u64(ktime_get_ns() - d->t_ns, 1000), div_u64(ktime_get_ns() - t0, 1000));
}

/* max(R',G',B') per luma sample, binned as the hardware does */
static void la_measure(const struct la_desc *d)
{
	u32 hist[CUBEVP_HIST] = {0}, band[CUBEVP_HIST] = {0}, band_n = 0, from;
	size_t ylen = (size_t)d->ystride * ALIGN(d->yrows, d->bmode ? 32 : 1), uvlen = (size_t)d->uvstride * ALIGN(d->yrows / 2, d->bmode ? 32 : 1);
	const u8 *y, *uv;
	/* Cb first once the 64-bit byte swap is undone, though the frame is flagged NV21 */
	u32 nv21 = !!(d->type & VIDTYPE_VIU_NV21), swap = la_swap & 7, tsh = la_tile_sh(d->bmode);
	u64 t0 = ktime_get_ns(), sum = 0;
	u32 x, r, total = 0, step, r0, r1, c0, c1;
	const bool p5 = d->dv && (d->sig & 0x23ffffff) == 0x23020202;
	int top;
	u16 bars[8];

	/* the CPU must not touch protected frames, and the flag isn't set yet: check the pool too */
	if ((d->flag & VFRAME_FLAG_VIDEO_SECURE) || d->mem_sec || codec_mm_video_tvp_enabled() || READ_ONCE(vf_secure) ||
	    READ_ONCE(la_as_secure) || !d->w || !d->h || d->w > d->ystride || d->bmode > 2 ||
	    d->h > d->yrows || !la_mapped(d->y, ylen) || !la_mapped(d->uv, uvlen)) {
		la_skipped++;
		return;
	}
	y = phys_to_virt(d->y);
	uv = phys_to_virt(d->uv);
	codec_mm_dma_flush((void *)y, ylen, DMA_BIDIRECTIONAL);
	codec_mm_dma_flush((void *)uv, uvlen, DMA_BIDIRECTIONAL);
	if (READ_ONCE(la_dump) && la_blob.data && ylen + uvlen <= LA_DUMP_MAX) {
		memcpy(la_blob.data, y, ylen);
		memcpy((u8 *)la_blob.data + ylen, uv, uvlen);
		la_blob.size = ylen + uvlen;
		WRITE_ONCE(la_dump, 0);
		pr_info("cubevp la dump pts=%u %ux%u stride %u rows %u uvstride %u nv21 %u: %zu bytes\n",
			d->pts, d->w, d->h, d->ystride, d->yrows, d->uvstride, nv21, ylen + uvlen);
	}
	thumb_dec(d, y, uv, swap);
	step = clamp(READ_ONCE(la_step), 1, 8);
	from = subs_from(d->h);
	vis_span(d->h, d->w, &r0, &r1, &c0, &c1);
	bars_reset();
	for (r = 0; r < d->h; r += step) {
		const bool in_band = r >= from || (from < d->h && r < sb_top), on_row = r >= r0 && r < r1;
		const size_t yo = la_row(tsh, d->ystride, r), co = la_row(tsh, d->uvstride, r / 2);

		for (x = 0; x < d->w; x += step) {
			const size_t c = co + la_col(tsh, x & ~1u);
			int Y = y[(yo + la_col(tsh, x)) ^ swap], U, V, yy, cb, cr, R, G, B, m;

			bars_add(r / step, x / step, Y);	/* the bars from the whole frame */
			if (!on_row || x < c0 || x >= c1)
				continue;	/* cropped, masked or bar: not on screen */
			U = uv[c ^ swap];
			V = uv[(c + 1) ^ swap];
			if (p5) {
				m = la_bin_p5(Y, U, V);
			} else {
				/* << 20: y = (Y - 16) / 219, cb/cr = (U/V - 128) / 224, BT.2020 NCL */
				yy = (Y - 16) * 4788;
				cb = (U - 128) * 4681;
				cr = (V - 128) * 4681;
				R = yy + ((cr * 1510) >> 10);
				B = yy + ((cb * 1927) >> 10);
				G = yy - ((cb * 168) >> 10) - ((cr * 585) >> 10);
				m = clamp(max3(R, G, B) >> 13, 0, CUBEVP_HIST - 1);	/* 0..128 */
			}
			band_n += in_band;
			if (in_band && m >= SUBS_BIN && subs_colour(U, V)) {
				band[m]++;
			} else {
				hist[m]++;
				sum += m;
			}
			total++;
		}
	}
	if (band_n)
		total -= subs_merge(hist, band, band_n);
	bars_get((d->h + step - 1) / step, (d->w + step - 1) / step, step, bars);
	subs_bars(d->h, bars);
	la_record(1, d->pts, hist, step);
	la_result(d->pts, total, hist, bars, d->h, d->w);
	for (top = CUBEVP_HIST - 1; top > 0 && !hist[top]; top--)
		;
	if (la_logging())
		pr_info("cubevp la hist pts=%u n=%u mean=%llu top=%d since_dec=%lluus took=%lluus\n",
			d->pts, total, total ? div_u64(sum, total) : 0, top,
			div_u64(ktime_get_ns() - d->t_ns, 1000), div_u64(ktime_get_ns() - t0, 1000));
}

static void la_work_fn(struct work_struct *w)
{
	struct la_desc d;
	unsigned long flags;

	for (;;) {
		spin_lock_irqsave(&la_lock, flags);
		if (la_tail == la_head) {
			spin_unlock_irqrestore(&la_lock, flags);
			return;
		}
		d = la_q[la_tail++ % LA_RING];
		spin_unlock_irqrestore(&la_lock, flags);
		if (d.hdmi)
			hd_measure(&d);
		else
			la_measure(&d);
	}
}

/* in the hook: the frame on screen and the hardware's histogram, for matching */
static void la_log_display(const int *hist)
{
	const struct vframe_s *vf = get_dispbuf ? get_dispbuf() : NULL;
	u64 sum = 0, n = 0;
	int i, top = 0;

	if (hist && READ_ONCE(la_rec) > 0)
		la_record(2, READ_ONCE(la_prev_pts), (const u32 *)hist, 0);
	if (!la_logging())
		return;
	for (i = 0; hist && i < CUBEVP_HIST; i++) {
		sum += (u64)(u32)hist[i] * i;
		n += (u32)hist[i];
		if (hist[i])
			top = i;
	}
	pr_info("cubevp la disp t=%llu pts=%u us=%llu toggled=%lluus_ago amvideo_pts=%u hwhist mean=%llu top=%d\n",
		ktime_get_ns(), READ_ONCE(la_disp_pts), READ_ONCE(la_disp_us),
		div_u64(ktime_get_ns() - READ_ONCE(la_disp_t), 1000), vf ? vf->pts : 0,
		n ? div64_u64(sum, n) : 0, top);
}

#define VD1_HDR2_HIST_V_START_END 0x383f	/* start << 16 | end row; end 0: histogram off */

/* The display's own histogram stops above the subtitle band (and below the top bar), as the decoded copy's measure
 * does. The full height is the one the driver last set (start 0, end h - 1). */
static u32 hist_h, hist_written;

static void subs_hist_window(void)
{
	u32 cur = aml_read_vcbus(VD1_HDR2_HIST_V_START_END), want;

	if (!(cur & 0xffff))
		return;	/* histogram off */
	if (cur != hist_written && !(cur >> 16))
		hist_h = (cur & 0xffff) + 1;	/* the driver's own window */
	if (!hist_h)
		return;
	want = subs_window(hist_h, true);
	if (cur != want) {
		aml_write_vcbus(VD1_HDR2_HIST_V_START_END, want);	/* after the driver's per-frame write, for this frame's scan */
		hist_written = want;
	}
}

/* Protected Dolby Vision (no pixels to read): a triangle (+-12 bins) at the frame's level 4 average, so a small drift is no scene cut,
 * and a sliver at the shot's level 1 max. */
#define SYN_HALF	12
static void dv_syn_hist(int *hist, u32 mx, u32 av)
{
	const u32 total = 3840 * 2160, tail = total / 50000, wsum = (SYN_HALF + 1) * (SYN_HALF + 1);
	int i, k;

	mx = min_t(u32, mx >> 5, CUBEVP_HIST - 1);
	av = min(av >> 5, mx);
	for (i = 0; i < CUBEVP_HIST; i++)
		hist[i] = 0;
	for (k = -SYN_HALF; k <= SYN_HALF; k++)
		hist[clamp_t(int, (int)av + k, 0, (int)mx)] += (total - tail) * (SYN_HALF + 1 - abs(k)) / wsum;
	hist[mx] += tail;
}

static void lldv_synth_hist(int *hist)
{
	u32 mx = READ_ONCE(lldv_l1_max), av = READ_ONCE(lldv_l4_pq) ?: READ_ONCE(lldv_l1_avg);

	if (!hist || !READ_ONCE(lldv_md) || !READ_ONCE(lldv_calling) || !READ_ONCE(vf_secure) || !mx ||
	    time_after(jiffies, READ_ONCE(lldv_md_jiffies) + HZ / 2))
		return;
	dv_syn_hist(hist, mx, av);
}

/* runs in the display's vsync path: no sleeping, spinlock only, integers only */
static void cubevp_alg(struct aml_tmo_reg_sw *reg, u32 *gain, int *hist)
{
	const u32 *src = passthrough_gains;
	unsigned long flags;
	u32 source = CUBEVP_SRC_PASSTHROUGH, cg[CUBEVP_CGAIN];
	u32 oe[CUBEVP_GAINS];
	bool cg_use, cg_off = false, oe_own = false, oe_write = false, ad_use, ad_off = false;
	u32 ad[3], vt_curve = 0;
	int i;

	subs_hist_window();
	lldv_synth_hist(hist);
	spin_lock_irqsave(&lock, flags);
	if (user_gains.flags & CUBEVP_GAINS_USE) {
		src = user_gains.gain;
		source = CUBEVP_SRC_USER;
	}
	for (i = 0; i < CUBEVP_GAINS; i++)
		gain[i] = clamp_t(u32, src[i], GAIN_MIN, GAIN_MAX);
	/* last.hist still holds the previous frame's histogram here */
	if (source == CUBEVP_SRC_USER && ladder && hist && last.frame && !READ_ONCE(refreshing) &&
	    cut_gains(ladder, last.hist, hist, user_gains.reserved, gain)) {
		source = CUBEVP_SRC_CUT;	/* the ladder's gains go with the base table */
		ladder_cuts++;
	}
	if (source == CUBEVP_SRC_USER && (user_gains.flags & CUBEVP_GAINS_OETF)) {
		memcpy(oe, user_gains.oetf, sizeof(oe));
		oe_own = true;
	}

	cg_use = user_cgain.flags & CUBEVP_CGAIN_USE;
	if (cg_use)
		for (i = 0; i < CUBEVP_CGAIN; i++)
			cg[i] = min_t(u32, user_cgain.lut[i], CGAIN_MAX);
	ad_use = user_adps.flags & CUBEVP_ADPS_USE;
	for (i = 0; i < 3; i++)
		ad[i] = clamp_t(u32, user_adps.coef[i], 64, CUBEVP_ADPS_ONE);
	/* a curve the brain made for this very frame (look-ahead) wins */
	last.pts = 0;
	if (lookahead && !READ_ONCE(refreshing) && !(READ_ONCE(lldv_calling) && !READ_ONCE(lldv_ahead))) {
		u32 dp = READ_ONCE(la_disp_pts);
		int k, hit = -1;
		bool hd = false;

		if (get_dispbuf && READ_ONCE(swap_match) < SWAP_CONFIRM && READ_ONCE(swap_last) &&
		    (unsigned long)get_dispbuf() == READ_ONCE(swap_last))
			WRITE_ONCE(swap_match, swap_match + 1);	/* x0 is amvideo's frame on screen */
		if (hd_kp_on && get_dispbuf) {
			/* the HDMI input through amvideo: the frame on screen by its key */
			const struct vframe_s *cur = get_dispbuf();

			if (cur && cur->source_type == VFRAME_SOURCE_TYPE_HDMI && cur->ready_jiffies64) {
				dp = HD_PTS(cur->ready_jiffies64);
				WRITE_ONCE(la_disp_pts, dp);
				hd = true;
				hd_shown++;
				hd_lag_shown(dp);
				if (la_logging())
					pr_info("cubevp hd shown t=%llu key=%u idx=%u\n", ktime_get_ns(), dp, cur->index);
			}
		}
		if (!hd && get_dispbuf && !READ_ONCE(lldv)) {
			/* a tunnelled decoder's frame through amvideo: by its own pts (under Dolby Vision it doesn't move per frame) */
			const struct vframe_s *cur = get_dispbuf();

			if (cur && cur->source_type != VFRAME_SOURCE_TYPE_HDMI && cur->pts) {
				dp = cur->pts;
				WRITE_ONCE(la_disp_pts, dp);
				WRITE_ONCE(la_disp_t, ktime_get_ns());
			}
		}
		for (k = 0; k < TAGGED; k++) {
			if (!tagged_used[k])
				continue;
			if (tagged[k].pts == dp)
				hit = k;
			else if ((s32)(tagged[k].pts - dp) < 0)
				tagged_used[k] = false;	/* for a frame already gone */
		}
		last.pts = dp;
		vt_curve = hit >= 0 ? tagged[hit].pts : 0;
		if (hit >= 0) {
			for (i = 0; i < CUBEVP_GAINS; i++)
				gain[i] = clamp_t(u32, tagged[hit].gain[i], GAIN_MIN, GAIN_MAX);
			cg_use = tagged[hit].flags & CUBEVP_TAGGED_CGAIN;
			for (i = 0; cg_use && i < CUBEVP_CGAIN; i++)
				cg[i] = min_t(u32, tagged[hit].cgain[i], CGAIN_MAX);
			oe_own = tagged[hit].flags & CUBEVP_TAGGED_OETF;
			if (oe_own)
				memcpy(oe, tagged[hit].oetf, sizeof(oe));
			/* kept while the frame is up: the hook can run more than once for it */
			source = CUBEVP_SRC_AHEAD;
			if (dp != tagged_last_dp) {
				tagged_hits++;
				if (hd)
					hd_keyed++;
			}
			memcpy(held.gain, gain, sizeof(held.gain));
			held.cg_use = cg_use;
			if (cg_use)
				memcpy(held.cg, cg, sizeof(held.cg));
			held.oe_own = oe_own;
			if (oe_own)
				memcpy(held.oe, oe, sizeof(held.oe));
			held.t_ns = ktime_get_ns();
			held.valid = true;
		} else if (source == CUBEVP_SRC_USER) {
			int hms = READ_ONCE(hold_ms);

			if (dp != tagged_last_dp)
				tagged_misses++;
			if (hms > 0 && held.valid && ktime_get_ns() - held.t_ns < (u64)hms * 1000000ull) {
				/* vt_curve stays 0: a held curve reads in vtrace as source 3 with no curve key */
				memcpy(gain, held.gain, sizeof(held.gain));
				cg_use = held.cg_use;
				if (cg_use)
					memcpy(cg, held.cg, sizeof(cg));
				oe_own = held.oe_own;
				if (oe_own)
					memcpy(oe, held.oe, sizeof(oe));
				source = CUBEVP_SRC_AHEAD;
				if (dp != tagged_last_dp)
					hold_used++;
			}
		}
		tagged_last_dp = dp;
	}
	if (cg_use) {
		cgain_on = true;
	} else if (cgain_on) {
		cg_off = true;
		cgain_on = false;
	}
	if (ad_use) {
		adps_on = true;
	} else if (adps_on) {
		ad_off = true;
		adps_on = false;
	}
	/* a frame's own table every frame (Amlogic reloads the base on each HDR->SDR setup); the base back once */
	if (have_base_oetf) {
		if (oe_own) {
			oe_write = true;
		} else if (oetf_own) {
			memcpy(oe, base_oetf, sizeof(oe));
			oe_write = true;
		}
		oetf_own = oe_own;
	}

	memcpy(last.applied, gain, sizeof(last.applied));
	last.source = source;
	if (unlikely(READ_ONCE(vtrace)) && vtraces) {
		const struct vframe_s *vf = get_dispbuf ? get_dispbuf() : NULL;

		if (vtrace < 0) {
			vtrace_n = 0;
			vtrace_blob.size = 0;
			WRITE_ONCE(vtrace, 0);
		} else if (vtrace_n < VTRACE_MAX) {
			struct vtrace_s *v = &vtraces[vtrace_n++];

			WRITE_ONCE(vtrace, vtrace - 1);
			v->t_ns = ktime_get_ns();
			v->key = last.pts;
			v->curve_key = vt_curve;
			v->source = source;
			v->index = vf ? vf->index : 0xffff;
			v->fp = fp_check(last.pts);
			v->g[0] = gain[48];
			v->g[1] = gain[80];
			v->g[2] = gain[112];
			v->luma_sum = vf ? vf->prop.hist.vpp_luma_sum : 0;
			v->pix_sum = vf ? vf->prop.hist.vpp_pixel_sum : 0;
			vtrace_blob.size = vtrace_n * sizeof(*v);
		}
	}
	if (READ_ONCE(refreshing)) {	/* our re-run of the paused frame, not a new one */
		spin_unlock_irqrestore(&lock, flags);
		if (oe_write)
			write_oetf(oe);
		if (cg_use)
			write_cgain(cg);
		else if (cg_off)
			VSYNC_WR_MPEG_REG_BITS(VD1_HDR2_CTRL, 0, 0, 1);
		if (ad_use || ad_off)
			write_adps(ad_use ? ad : adps_one, ad_use && (user_adps.flags & CUBEVP_ADPS_SUM));
		return;
	}
	last.frame++;
	if (lookahead)
		la_log_display(hist);
	last.time_ns = ktime_get_ns();
	if (hist)
		for (i = 0; i < CUBEVP_HIST; i++)
			last.hist[i] = hist[i];
	spin_unlock_irqrestore(&lock, flags);
	if (oe_write)
		write_oetf(oe);
	if (cg_use)
		write_cgain(cg);
	else if (cg_off)
		VSYNC_WR_MPEG_REG_BITS(VD1_HDR2_CTRL, 0, 0, 1);
	if (ad_use || ad_off)
		write_adps(ad_use ? ad : adps_one, ad_use && (user_adps.flags & CUBEVP_ADPS_SUM));

	wake_up_interruptible(&frame_wq);
}


static int cubevp_release(struct inode *inode, struct file *file)
{
	gs_release(file);
	pg_release(file);
	return 0;
}

static long cubevp_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	void __user *argp = (void __user *)arg;
	unsigned long flags;

	switch (cmd) {
	case CUBEVP_IOC_INFO: {
		struct cubevp_info info = {0};

		spin_lock_irqsave(&lock, flags);
		info.version = CUBEVP_VERSION;
		info.attached = attached;
		info.frames = last.frame;
		info.user_updates = user_updates;
		spin_unlock_irqrestore(&lock, flags);
		return copy_to_user(argp, &info, sizeof(info)) ? -EFAULT : 0;
	}
	case CUBEVP_IOC_SET_GAINS: {
		struct cubevp_gains g;
		u64 since;

		if (copy_from_user(&g, argp, sizeof(g)))
			return -EFAULT;
		spin_lock_irqsave(&lock, flags);
		user_gains = g;
		user_updates++;
		since = ktime_get_ns() - last.time_ns;
		spin_unlock_irqrestore(&lock, flags);
		/* only while HDR10 video sits still: frames stopped 200 ms to 30 min ago */
		if ((g.flags & CUBEVP_GAINS_REFRESH) && dyn_proc && tm_update && last.frame &&
		    since > 200 * NSEC_PER_MSEC && since < 1800ULL * NSEC_PER_SEC)
			schedule_work(&refresh_work);
		return 0;
	}
	case CUBEVP_IOC_SET_BASE_OETF: {
		struct cubevp_oetf o;

		if (copy_from_user(&o, argp, sizeof(o)))
			return -EFAULT;
		spin_lock_irqsave(&lock, flags);
		memcpy(base_oetf, o.lut, sizeof(base_oetf));
		have_base_oetf = true;
		spin_unlock_irqrestore(&lock, flags);
		return 0;
	}
	case CUBEVP_IOC_SET_CGAIN: {
		struct cubevp_cgain c;

		if (copy_from_user(&c, argp, sizeof(c)))
			return -EFAULT;
		spin_lock_irqsave(&lock, flags);
		user_cgain = c;	/* the hook loads it from the next frame */
		spin_unlock_irqrestore(&lock, flags);
		return 0;
	}
	case CUBEVP_IOC_SET_ADPS: {
		struct cubevp_adps a;

		if (copy_from_user(&a, argp, sizeof(a)))
			return -EFAULT;
		spin_lock_irqsave(&lock, flags);
		user_adps = a;	/* the hook writes them from the next frame */
		spin_unlock_irqrestore(&lock, flags);
		return 0;
	}
	case CUBEVP_IOC_GET_AHEAD:
	case CUBEVP_IOC_GET_AHEAD_V1: {
		/* V1: without the subtitle fields (8 bytes shorter) */
		size_t alen = cmd == CUBEVP_IOC_GET_AHEAD ? sizeof(struct cubevp_ahead) : CUBEVP_AHEAD_V1_SIZE;
		struct cubevp_ahead *a;
		u64 want;
		int ret = 0;

		if (!lookahead)
			return -ENODEV;
		a = kmalloc(sizeof(*a), GFP_KERNEL);
		if (!a)
			return -ENOMEM;
		if (copy_from_user(&want, argp, sizeof(want))) {
			kfree(a);
			return -EFAULT;
		}
		wait_event_interruptible_timeout(la_res_wq, READ_ONCE(la_res_seq) > want, HZ / 10);
		memset(a, 0, sizeof(*a));
		spin_lock_irqsave(&la_lock, flags);
		a->seq = want;
		if (la_res_seq > want) {
			const struct la_res_s *res;

			/* the next one, or the oldest still held if the brain fell behind */
			a->seq = la_res_seq >= LA_RES && want < la_res_seq - LA_RES + 1 ?
				 la_res_seq - LA_RES + 1 : want + 1;
			res = &la_res[a->seq % LA_RES];
			a->pts = res->pts;
			a->total = res->total;
			memcpy(a->hist, res->hist, sizeof(a->hist));
			a->bar_top = res->bars[0];
			a->bar_bottom = res->bars[1];
			a->bar_left = res->bars[2];
			a->bar_right = res->bars[3];
			a->rows = res->rows;
			a->cols = res->cols;
			a->sub_top_at = res->bars[4];
			a->sub_top_h = res->bars[5];
			a->sub_bottom_at = res->bars[6];
			a->sub_bottom_h = res->bars[7];
		}
		a->skipped = (u32)la_skipped;
		spin_unlock_irqrestore(&la_lock, flags);
		a->disp_pts = READ_ONCE(la_disp_pts);
		if (copy_to_user(argp, a, alen))
			ret = -EFAULT;
		kfree(a);
		return ret;
	}
	case CUBEVP_IOC_SET_TAGGED: {
		struct cubevp_tagged *t = kmalloc(sizeof(*t), GFP_KERNEL);
		int k, slot = -1, far = -1;
		u32 dp = READ_ONCE(la_disp_pts), dist = 0;

		if (!t)
			return -ENOMEM;
		if (copy_from_user(t, argp, sizeof(*t))) {
			kfree(t);
			return -EFAULT;
		}
		spin_lock_irqsave(&lock, flags);
		if (t->flags & CUBEVP_TAGGED_CLEAR)
			memset(tagged_used, 0, sizeof(tagged_used));
		for (k = 0; k < TAGGED && slot < 0; k++)
			if (tagged_used[k] && tagged[k].pts == t->pts)
				slot = k;	/* a newer curve for the same frame */
		for (k = 0; k < TAGGED && slot < 0; k++)
			if (!tagged_used[k])
				slot = k;
		for (k = 0; k < TAGGED && slot < 0; k++) {	/* full: drop the furthest away */
			u32 d = (s32)(tagged[k].pts - dp) < 0 ? dp - tagged[k].pts : tagged[k].pts - dp;

			if (far < 0 || d > dist) {
				far = k;
				dist = d;
			}
		}
		if (slot < 0)
			slot = far;
		tagged[slot] = *t;
		tagged_used[slot] = true;
		spin_unlock_irqrestore(&lock, flags);
		kfree(t);
		return 0;
	}
	case CUBEVP_IOC_SET_LADDER: {
		struct cubevp_ladder_load ld;
		struct cubevp_cut_ladder *l = NULL, *old;

		if (copy_from_user(&ld, argp, sizeof(ld)))
			return -EFAULT;
		if (ld.size) {
			if (ld.size != sizeof(*l))
				return -EINVAL;
			l = vmalloc(sizeof(*l));
			if (!l)
				return -ENOMEM;
			if (copy_from_user(l, u64_to_user_ptr(ld.ptr), sizeof(*l))) {
				vfree(l);
				return -EFAULT;
			}
		}
		spin_lock_irqsave(&lock, flags);
		old = ladder;
		ladder = l;
		spin_unlock_irqrestore(&lock, flags);
		vfree(old);	/* the hook only reads it under the lock */
		return 0;
	}
	case CUBEVP_IOC_GET_FRAME: {
		struct cubevp_frame *f;
		u64 after;
		int ret = 0;

		f = kmalloc(sizeof(*f), GFP_KERNEL);
		if (!f)
			return -ENOMEM;
		if (copy_from_user(&after, argp, sizeof(after))) {
			kfree(f);
			return -EFAULT;
		}
		if (after)
			wait_event_interruptible_timeout(frame_wq,
							 READ_ONCE(last.frame) > after,
							 HZ / 10);
		spin_lock_irqsave(&lock, flags);
		*f = last;
		spin_unlock_irqrestore(&lock, flags);
		if (copy_to_user(argp, f, sizeof(*f)))
			ret = -EFAULT;
		kfree(f);
		return ret;
	}
	}
	{
		long ret = gs_ioctl(file, cmd, argp);

		return ret == -ENOTTY ? pg_ioctl(file, cmd, argp) : ret;
	}
}

static const struct file_operations cubevp_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = cubevp_ioctl,
	.compat_ioctl = cubevp_ioctl,
	.mmap = pg_mmap,
	.release = cubevp_release,
};

static struct miscdevice cubevp_dev = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "cubevp",
	.fops = &cubevp_fops,
	.mode = 0600,
};

/* Input EDID tx_hdr_priority held at 1 (DV hidden, HDR10 kept); FireOS's forced SDR would set 2 (no HDR). */
static int rx_keep_hdr = 1;
module_param(rx_keep_hdr, int, 0444);

#define HDMITX_HDR_PRIORITY 5	/* hdmi_rx_repeater.c */

static u32 rx_hdr_priority_want = 1;
static int rx_hdr_notifies;
module_param(rx_hdr_notifies, int, 0444);

/* rx_hdmi_tx_notify_handler(nb, value, p): point p at our value instead */
static int rx_notify_pre(struct kprobe *kp, struct pt_regs *regs)
{
	if (regs->regs[1] == HDMITX_HDR_PRIORITY && regs->regs[2]) {
		rx_hdr_notifies++;
		regs->regs[2] = (unsigned long)&rx_hdr_priority_want;
	}
	return 0;
}

static struct kprobe rx_hdr_kp = {
	.symbol_name = "rx_hdmi_tx_notify_handler",
	.pre_handler = rx_notify_pre,
};
static bool rx_hdr_kp_on;

static int __init cubevp_init(void)
{
	struct aml_tmo_reg_sw *reg;
	int ret;

#ifdef CUBEVP_UTS_VERSION
	if (strcmp(utsname()->version, CUBEVP_UTS_VERSION)) {
		pr_err("cubevp: built for kernel build \"%s\", this is \"%s\": not loaded\n",
		       CUBEVP_UTS_VERSION, utsname()->version);
		return -ENODEV;
	}
#endif
	reg = tmo_fw_param_get();
	if (!reg) {
		pr_err("cubevp: tmo_fw_param_get returned NULL\n");
		return -ENODEV;
	}
	ret = misc_register(&cubevp_dev);
	if (ret)
		return ret;
	if (gs_init())
		pr_warn("cubevp: gs: no memory; GPU stage off\n");
	pg_init();

	dyn_proc = (void *)kallsyms_lookup_name("hdr10_tm_dynamic_proc");
	hdr_func_p = (void *)kallsyms_lookup_name("hdr_func");
	get_hist_p = (void *)kallsyms_lookup_name("get_hist");
	amdv_on_p = (void *)kallsyms_lookup_name("is_amdv_on");
	tm_update = (void *)kallsyms_lookup_name("hdr10_tm_update");
	if (!dyn_proc || !tm_update)
		pr_warn("cubevp: kernel tone-curve steps not found; paused frames update on play only\n");

	get_dispbuf = (void *)kallsyms_lookup_name("get_cur_dispbuf");	/* LLDV's new-frame test too */
	output_mute_p = (void *)kallsyms_lookup_name("get_output_mute");
	pr_info("cubevp: get_output_mute %s (LLDV unmute %s)\n", output_mute_p ? "found" : "missing",
		output_mute_p ? "on" : "off");
	if (lookahead) {
		la_wq = alloc_workqueue("cubevp_la", WQ_HIGHPRI | WQ_UNBOUND, 1);
		la_blob.data = vmalloc(LA_DUMP_MAX);
		la_dir = debugfs_create_dir("cubevp", NULL);
		debugfs_create_blob("frame", 0400, la_dir, &la_blob);
		la_recs = vzalloc(LA_RECS * sizeof(*la_recs));
		la_rec_blob.data = la_recs;
		debugfs_create_blob("hists", 0400, la_dir, &la_rec_blob);
		vtraces = vzalloc(VTRACE_MAX * sizeof(*vtraces));
		vtrace_blob.data = vtraces;
		debugfs_create_blob("vtrace", 0400, la_dir, &vtrace_blob);
		dvfake = kzalloc(sizeof(*dvfake), GFP_KERNEL);
		notify_prov = (void *)kallsyms_lookup_name("vf_notify_provider_by_name");
		dvm_recs = vzalloc(DVM_RECS * sizeof(*dvm_recs));
		dvm_blob.data = dvm_recs;
		debugfs_create_blob("dvmd", 0400, la_dir, &dvm_blob);
		dvseis = vzalloc(DVSEI_MAX * sizeof(*dvseis));
		dvsei_blob.data = dvseis;
		debugfs_create_blob("dvsei", 0400, la_dir, &dvsei_blob);
		thumb_register(la_dir);
		if (register_kretprobe(&la_krp))
			pr_warn("cubevp: no display probe; frames on screen not matched\n");
		if (!la_wq || register_kprobe(&la_kp)) {
			pr_warn("cubevp: look-ahead tap not installed\n");
			lookahead = 0;
		} else {
			pr_info("cubevp: look-ahead tap on %s (test stage, logging only)\n", la_kp.symbol_name);
			if (hd_on && get_dispbuf) {
				hd_kp_on = !register_kprobe(&hd_kp);
				pr_info("cubevp: HDMI input look-ahead tap %s\n", hd_kp_on ? "on" : "failed");
			}
		}
	}
	swap_kp_on = !register_kprobe(&swap_kp);
	prio_kp_on = !register_kprobe(&prio_kp);
	quiet_kp_on = !register_kprobe(&quiet_kp);
	vd2_kp_on = !register_kprobe(&vd2_kp);
	{
		int i;

		for (i = 0; i < ARRAY_SIZE(rate_kp); i++)
			rate_kp_on[i] = !register_kprobe(&rate_kp[i]);
	}
	hf_kp_on = !register_kprobe(&hf_kp);
	if (!hf_kp_on)
		pr_warn("cubevp: no probe on hdr_func: no HDR10 out\n");
	gethist_kp_on = !register_kprobe(&gethist_kp);
	lldv_cp_kp_on = lldv_cp_register();	/* the Dolby library (dovi_vs12.ko) may not be loaded */
	INIT_WORK(&lldv_pkt_work, lldv_pkt_work_fn);
	lldv_pkt_work_fn(NULL);
	lldv_tog_kp_on = !register_kprobe(&lldv_tog_kp);
	lldv_upd_kp_on = !register_kprobe(&lldv_upd_kp);
	pr_info("cubevp: LLDV frame probes: toggle %s, metadata %s\n",
		lldv_tog_kp_on ? "on" : "failed", lldv_upd_kp_on ? "on" : "failed");
	{	/* FEL: an EL input already there (a session open before we loaded) */
		struct vframe_provider_s *(*by_name)(const char *) =
			(void *)kallsyms_lookup_name("vf_get_provider_by_name");

		fel_reg_kp_on = !register_kprobe(&fel_reg_kp);
		fel_unreg_kp_on = !register_kprobe(&fel_unreg_kp);
		if (by_name && by_name("dveldec"))
			WRITE_ONCE(fel_el, 1);
		pr_info("cubevp: Dolby Vision EL watch %s%s\n",
			fel_reg_kp_on && fel_unreg_kp_on ? "on" : "failed", READ_ONCE(fel_el) ? " (EL input registered)" : "");
	}
	v444_register();
	dcu_krp_on = !register_kretprobe(&dcu_krp);
	if (!dcu_krp_on)
		pr_warn("cubevp: no chroma probe on vd1_set_dcu\n");
	fp3d_krp_on = !register_kretprobe(&fp3d_krp);
	if (!fp3d_krp_on)
		pr_warn("cubevp: no 3D frame packing probe on set_tv_encp_new\n");
	fp3d_filt_on = !register_kprobe(&fp3d_filt_kp);
	if (!fp3d_filt_on)
		pr_warn("cubevp: no 3D frame packing probe on vpp_set_filters\n");
	fp3d_frame_on = !register_kprobe(&fp3d_frame_kp);
	fp3d_axis_on = fp3d_frame_on && !register_kprobe(&fp3d_axis_kp);
	if (!fp3d_axis_on)
		pr_warn("cubevp: no 3D frame packing probe on the menus' layers\n");
	INIT_WORK(&gl_vrr_off_work, gl_vrr_off_fn);
	enc_line = (void *)kallsyms_lookup_name("get_cur_enc_line");
	glr_kp_on = !register_kprobe(&glr_kp);
	cecguard_register();
	if (!prio_kp_on)
		pr_warn("cubevp: no probe on hdr_priority_mode_store; apps may see Dolby Vision\n");
	if (!swap_kp_on)
		pr_warn("cubevp: no zoom probe on primary_swap_frame\n");
	avi_config = (void *)kallsyms_lookup_name("hdmi_avi_infoframe_config");
	tx_rd = (void *)kallsyms_lookup_name("hdmitx21_rd_reg");
	tx_wr = (void *)kallsyms_lookup_name("hdmitx21_wr_reg");
	fl_locked = (void *)kallsyms_lookup_name("frame_lock_vrr_lock_status");
	vl_phase = (void *)kallsyms_lookup_name("vlock_get_phlock_flag");
	vl_freq = (void *)kallsyms_lookup_name("vlock_get_vlock_flag");
	if (avi_config || fl_locked)
		schedule_delayed_work(&avi_work, HZ);
	else
		pr_warn("cubevp: hdmi_avi_infoframe_config not found; no BT.2020 label\n");
	if (rx_keep_hdr) {
		rx_hdr_kp_on = !register_kprobe(&rx_hdr_kp);
		if (!rx_hdr_kp_on)
			pr_warn("cubevp: HDMI input: FireOS can still hide HDR from the source (probe failed)\n");
	}
	prev_alg = reg->pre_hdr10_tmo_alg;
	WRITE_ONCE(reg->pre_hdr10_tmo_alg, cubevp_alg);
	attached = true;
	pr_info("cubevp: attached to the HDR10 tone-curve hook (previous %ps)\n", prev_alg);
	return 0;
}

static void __exit cubevp_exit(void)
{
	struct aml_tmo_reg_sw *reg = tmo_fw_param_get();

	WRITE_ONCE(hdr_out, 0);	/* the vsync puts the menus' layers and VD1's matrix back */
	if (osd_pq || mtxo_ours)
		msleep(100);
	if (reg && reg->pre_hdr10_tmo_alg == cubevp_alg)
		WRITE_ONCE(reg->pre_hdr10_tmo_alg, prev_alg);
	attached = false;
	gs_exit();	/* swapped frames get their own description back first */
	pg_exit();	/* our pattern frames off VD1 */
	if (cgain_on)	/* hand the stage back off, as Amlogic runs HDR->SDR */
		VSYNC_WR_MPEG_REG_BITS(VD1_HDR2_CTRL, 0, 0, 1);
	if (adps_on)	/* and Amlogic's own gain index weights */
		write_adps(adps_one, false);
	if (have_base_oetf && oetf_own)	/* and the base output table back */
		write_oetf(base_oetf);
	cancel_work_sync(&refresh_work);
	cancel_delayed_work_sync(&avi_work);
	tx_csc_fn(false, false);
	hdr_out_check();	/* an HDR10 packet of ours goes back to SDR */
	if (avi_forced) {	/* the driver's own label back */
		struct hdmitx_dev *hdev = get_hdmitx21_device();

		if (hdev && hdev->para) {
			hdev->colormetry = 0;
			avi_config(AVI_CONF_BT2020, 0);
		}
	}
	if (rx_hdr_kp_on)
		unregister_kprobe(&rx_hdr_kp);
	if (hd_kp_on)
		unregister_kprobe(&hd_kp);
	if (swap_kp_on)
		unregister_kprobe(&swap_kp);	/* the next frame comes with its own box and crop */
	if (prio_kp_on)
		unregister_kprobe(&prio_kp);
	if (quiet_kp_on)
		unregister_kprobe(&quiet_kp);
	if (vd2_kp_on)
		unregister_kprobe(&vd2_kp);
	{
		int i;

		for (i = 0; i < ARRAY_SIZE(rate_kp); i++)
			if (rate_kp_on[i])
				unregister_kprobe(&rate_kp[i]);
	}
	if (READ_ONCE(rate_up) || fr_trim) {	/* the mode's own clock back */
		mutex_lock(&fr_trim_mx);
		WRITE_ONCE(rate_up, 0);
		WRITE_ONCE(fr_trim_ms, 0);
		fr_ramp(0);
		mutex_unlock(&fr_trim_mx);
	}
	if (READ_ONCE(vd2mirror))
		vd2mirror_set("0", NULL);
	if (READ_ONCE(vd2feed))
		vd2feed_set("0", NULL);
	if (READ_ONCE(vd3bars))
		vd3bars_set("0", NULL);	/* VD2 back as FireOS keeps it before the module goes */
	if (lldv_tog_kp_on)
		unregister_kprobe(&lldv_tog_kp);
	if (lldv_upd_kp_on)
		unregister_kprobe(&lldv_upd_kp);
	if (fel_reg_kp_on)
		unregister_kprobe(&fel_reg_kp);
	if (fel_unreg_kp_on)
		unregister_kprobe(&fel_unreg_kp);
	cancel_work_sync(&fel_off_work);
	if (lldv_cp_kp_on) {
		unregister_kprobe(&lldv_cp_kp);
		unregister_kprobe(&lldv_md_kp);
	}
	if (hf_kp_on)
		unregister_kprobe(&hf_kp);
	cancel_work_sync(&lldv_pkt_work);
	if (lldv_pkt_kp_on)
		unregister_kprobe(&lldv_pkt_kp);
	if (gethist_kp_on)
		unregister_kprobe(&gethist_kp);
	v444_unregister();
	if (dcu_krp_on)
		unregister_kretprobe(&dcu_krp);	/* the driver's own setting comes back with the next frame */
	if (fp3d_krp_on)
		unregister_kretprobe(&fp3d_krp);
	if (fp3d_filt_on)
		unregister_kprobe(&fp3d_filt_kp);
	if (fp3d_axis_on)
		unregister_kprobe(&fp3d_axis_kp);
	if (fp3d_frame_on)
		unregister_kprobe(&fp3d_frame_kp);
	cecguard_unregister();
	if (glr_kp_on)
		unregister_kprobe(&glr_kp);
	cancel_work_sync(&gl_vrr_off_work);
	gl_vrr_apply(0);	/* the encoder back free-running before the module goes */
	if (gl_pll_last != ~0u)
		gl_pll_apply(0);	/* the HDMI clock back to the mode's own */
	if (lookahead) {
		unregister_kprobe(&la_kp);
		unregister_kretprobe(&la_krp);
	}
	if (la_wq)
		destroy_workqueue(la_wq);	/* runs what is queued, then frees */
	debugfs_remove_recursive(la_dir);
	vfree(la_blob.data);
	vfree(la_recs);
	vfree(vtraces);
	vfree(dvseis);
	vfree(dvm_recs);
	kfree(dvfake);
	if (lookahead)
		pr_info("cubevp: look-ahead saw %llu frames (%llu dropped, %llu skipped), %lu shown with their own curve, %lu without; HDMI %lu measured, %lu shown, %lu with their own curve\n",
			la_seen, la_dropped, la_skipped, tagged_hits, tagged_misses, hd_seen, hd_shown, hd_keyed);
	/* let a hook call running on another CPU finish (a frame is at most ~42 ms) before unload */
	msleep(100);
	misc_deregister(&cubevp_dev);
	vfree(ladder);
	pr_info("cubevp: detached, hook restored to %ps (%llu cuts answered by the ladder)\n",
		prev_alg, ladder_cuts);
}

module_init(cubevp_init);
module_exit(cubevp_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Cube VP bridge: per-frame HDR10 tone-curve hook");
