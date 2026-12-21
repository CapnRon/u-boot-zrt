// SPDX-License-Identifier: GPL-2.0+
/*
 * Ingenic T23 SPL SFC clock + controller bring-up, plus a minimal
 * polled NOR read.
 *
 * After PLL + DDR init, the T23 SPL hands U-Boot loading to the
 * standard SPL_SPI framework (NOR cold-boot, via board_init_r) or
 * returns to the mask ROM (USB-boot). Both need the SFC clock derived
 * off MPLL and the controller GLB/DEV_CONF programmed before the DM
 * SFC driver (drivers/spi/ingenic_sfc.c, compatible ingenic,t31-sfc)
 * touches the flash.
 *
 * T23 clocks the SFC off the SSI clock divider (CPM_SSICDR), exactly
 * like T31 (same SFC block, same SSICDR, same MPLL 1200 source).
 *
 * t23_spl_nor_read() is a pre-driver-model polled NOR read (vendor
 * sfc_read transliteration). The T23 SPL boots cache-as-RAM and must
 * make itself DRAM-resident once DDR is up; the bootrom-loaded cache
 * copy of the image is NOT trustworthy by then (cold clean lines may
 * already have been evicted - discarded - by pre-DDR stack/data cache
 * pressure), so soc.c re-reads the pristine image straight from NOR
 * into DRAM instead of copying it out of the cache.
 *
 * Copyright (c) 2019 Ingenic Semiconductor Co.,Ltd
 */

#include <asm/io.h>
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/string.h>
#include <vsprintf.h>
#include <mach/t23.h>
#include <mach/t23-sfc.h>
#include <cpu_func.h>

/*
 * SFC built-in DMA (the Linux jz_sfc NOR driver uses it on T23 with
 * CONFIG_SFC_DMA): GLB.OP_MODE = 1 and SFC_MEM_ADDR = the physical
 * destination; the controller then writes the read data to memory itself
 * and raises END.  The PIO loop is bound by the CPU (~14.5 MB/s at 80 MHz
 * quad); DMA is bound by the bus (80 MHz x 4 bit = 40 MB/s).
 */
#ifndef GLB_OP_MODE
#define GLB_OP_MODE		BIT(6)
#endif
#ifndef SFC_MEM_ADDR
#define SFC_MEM_ADDR		(0x0060)
#endif
#define SFC_DMA_MIN_LEN		4096

/*
 * The console is a polled 115200 UART: each line holds the boot ~4 ms.
 * Progress lines only with ZRT_SPL_VERBOSE; errors always print.
 */
#ifdef ZRT_SPL_VERBOSE
#define zrt_vprintf(...)	printf(__VA_ARGS__)
#else
#define zrt_vprintf(...)	do { } while (0)
#endif

/*
 * SSI cgu entry from the vendor cgu_clk_sel[] table (clk.c):
 *   [SSI] = {1, CPM_SSICDR, 30, MPLL, {APLL, MPLL, VPLL}, 28, 27, 26}
 * source-mux at bits 31:30 (MPLL = 1), ce = bit 28, busy = bit 27,
 * stop = bit 26.
 */
#define CPM_SSICDR	0x74
#define SSI_CGU_CE	28
#define SSI_CGU_BUSY	27
#define SSI_CGU_STOP	26

/*
 * MPLL = 1200 MHz (the SSI source). The SFC read clock is kept
 * conservative at 40 MHz: the DM SFC driver reads at this rate and
 * U-Boot proper re-rates for its own faster reads. On the lower-MPLL
 * SKU (T23DL, MPLL 1000) this just comes out slightly slower, never
 * faster - safe. SSI source select = MPLL (index 1 of {APLL,MPLL,VPLL}).
 */
#define T23_MPLL_RATE	1200000000U
#define T23_SSI_RATE	100000000U

static u32 cpm_readl(unsigned int off)
{
	return readl((void __iomem *)(CPM_BASE + off));
}

static void cpm_writel(u32 val, unsigned int off)
{
	writel(val, (void __iomem *)(CPM_BASE + off));
}

static u32 jz_sfc_readl(unsigned int offset)
{
	return readl((void __iomem *)(SFC_BASE + offset));
}

static void jz_sfc_writel(unsigned int value, unsigned int offset)
{
	writel(value, (void __iomem *)(SFC_BASE + offset));
}

/*
 * SSI branch of the vendor clk_set_rate() (clk.c). SSI is not MSC0/MSC1
 * and not DDR, so cdr = (pll_rate/rate - 1) & 0xff, with pll_rate
 * rounded to a multiple of rate exactly as the vendor does.
 */
static void ssi_clk_set_rate(void)
{
	unsigned int pll_rate = T23_MPLL_RATE;
	unsigned int rate = T23_SSI_RATE;
	unsigned int cdr;
	u32 regval;

	regval = cpm_readl(CPM_SSICDR);

	if (pll_rate % rate >= rate / 2)
		pll_rate += rate - (pll_rate % rate);
	else
		pll_rate -= (pll_rate % rate);

	cdr = (pll_rate / rate - 1) & 0xff;

	regval &= ~((3 << SSI_CGU_STOP) | 0xff);
	regval &= ~(0x3 << 30);
	regval |= (0x1 << 30);			/* source = MPLL */
	regval |= ((1 << SSI_CGU_CE) | cdr);
	cpm_writel(regval, CPM_SSICDR);
	while (cpm_readl(CPM_SSICDR) & (1 << SSI_CGU_BUSY))
		;
}

/*
 * Bring up the SFC clock + controller for the DM SPI driver. Called
 * from board_init_f before board_init_r runs the SPL_SPI load (NOR
 * cold-boot) or before returning to the mask ROM (USB-boot). The DM SFC
 * driver expects the clock derived and the GLB threshold / DEV_CONF
 * line-enable delays already programmed.
 */
void t23_spl_sfc_clk_init(void)
{
	ssi_clk_set_rate();

	jz_sfc_writel(THRESHOLD << THRESHOLD_OFFSET, SFC_GLB);
	jz_sfc_writel(CEDL | HOLDDL | WPDL, SFC_DEV_CONF);

	/* low power consumption */
	jz_sfc_writel(0, SFC_CGE);
}

/*
 * Minimal polled NOR read (vendor sfc_read transliteration): basic
 * 1-1-1 READ (0x03), 3-byte address, FIFO polling, no DMA/IRQ. Word
 * (u32) granularity.
 */
static void sfc_set_read_reg(unsigned int cmd, unsigned int addr,
			     unsigned int addr_len)
{
	unsigned int tmp;

	tmp = jz_sfc_readl(SFC_GLB);
	tmp &= ~PHASE_NUM_MSK;
	tmp |= (0x1 << PHASE_NUM_OFFSET);
	jz_sfc_writel(tmp, SFC_GLB);

	tmp = (addr_len << ADDR_WIDTH_OFFSET) | CMD_EN | DATEEN |
	      (cmd << CMD_OFFSET);
	jz_sfc_writel(tmp, SFC_TRAN_CONF(0));
	jz_sfc_writel(addr, SFC_DEV_ADDR(0));
	jz_sfc_writel(0, SFC_DEV_ADDR_PLUS(0));

	/* zero dummy bits, standard single-line SPI mode */
	tmp = jz_sfc_readl(SFC_TRAN_CONF(0));
	tmp &= ~TRAN_CONF_DMYBITS_MSK;
	jz_sfc_writel(tmp, SFC_TRAN_CONF(0));
	tmp = jz_sfc_readl(SFC_TRAN_CONF(0));
	tmp &= ~TRAN_MODE_MSK;
	jz_sfc_writel(tmp, SFC_TRAN_CONF(0));

	jz_sfc_writel(START, SFC_TRIG);
}

static int sfc_read_data(unsigned int *data, unsigned int words)
{
	unsigned int tmp_len = 0;
	unsigned int fifo_num;
	unsigned int i;
	unsigned int timeout = 0xfffff;

	while (tmp_len < words) {
		if (!(jz_sfc_readl(SFC_SR) & RECE_REQ)) {
			if (!timeout--)
				return -EIO;
			continue;
		}
		timeout = 0xfffff;

		jz_sfc_writel(CLR_RREQ, SFC_SCR);
		if ((words - tmp_len) > THRESHOLD)
			fifo_num = THRESHOLD;
		else
			fifo_num = words - tmp_len;

		for (i = 0; i < fifo_num; i++) {
			*data = jz_sfc_readl(SFC_DR);
			data++;
			tmp_len++;
		}
	}

	timeout = 0xfffff;
	while ((jz_sfc_readl(SFC_SR) & SFC_SR_END) != SFC_SR_END) {
		if (!timeout--)
			return -EIO;
	}
	jz_sfc_writel(CLR_END, SFC_SCR);

	return 0;
}

/*
 * Read `bytes` (rounded up to a whole word) from NOR offset `nor_off`
 * to `dst`. Self-contained: derives the SFC clock and programs the
 * controller, so it works before driver model is up. `dst` should be
 * a KSEG1 (uncached) pointer when the point is to populate DRAM
 * without disturbing the cache (the cache-as-RAM reload).
 */
int t23_spl_nor_single_read(unsigned int nor_off, void *dst,
			   unsigned int bytes)
{
	unsigned int words = (bytes + 3) / 4;

	t23_spl_sfc_clk_init();

	jz_sfc_writel(STOP, SFC_TRIG);
	jz_sfc_writel(FLUSH, SFC_TRIG);

	jz_sfc_writel(words * 4, SFC_TRAN_LEN);
	sfc_set_read_reg(CMD_READ, nor_off, 3);

	return sfc_read_data(dst, words);
}

void t23_spl_nor_read(unsigned int nor_off, unsigned int *dst,
		      unsigned int bytes)
{
	t23_spl_nor_single_read(nor_off, dst, bytes);
}


/*
 * W25Q128-only quad path for the ZRT SPL.  The stock A1 bootloader does
 * not trust SFDP for this part: it writes SR2 QE and then uses the
 * flash's 0xEB quad-output fast read.  The timing is calibrated against
 * a single-line read of the same bytes so a wrong SFC sample delay can
 * never silently feed garbage to the tag parser.
 */
static int sfc_write_data(const void *data, unsigned int words)
{
	const unsigned int *p = data;
	unsigned int i;

	for (i = 0; i < words; i++) {
		unsigned int timeout = 0xfffff;

		while (!(jz_sfc_readl(SFC_SR) & TRAN_REQ)) {
			if (!timeout--)
				return -EIO;
		}
		jz_sfc_writel(CLR_TREQ, SFC_SCR);
		jz_sfc_writel(p[i], SFC_DR);
	}
	return 0;
}

static int sfc_xfer(unsigned int cmd, unsigned int addr,
		    unsigned int addr_len, void *data, unsigned int len,
		    int write, unsigned int dummy, unsigned int mode,
		    unsigned int smp_delay, unsigned int tsetup,
		    unsigned int tsh, unsigned int thold)
{
	unsigned int tmp;
	unsigned int glb;
	int dma;

	t23_spl_sfc_clk_init();

	tmp = CEDL | HOLDDL | WPDL;
	tmp |= (smp_delay & 0x1f) << SFC_DEV_CONF_SMP_DELAY_OFFSET;
	tmp |= (tsetup & 0x3) << SFC_DEV_CONF_TSETUP_OFFSET;
	tmp |= (tsh & 0xf) << SFC_DEV_CONF_TSH_OFFSET;
	tmp |= (thold & 0x3) << SFC_DEV_CONF_THOLD_OFFSET;
	jz_sfc_writel(tmp, SFC_DEV_CONF);

	jz_sfc_writel(STOP, SFC_TRIG);
	jz_sfc_writel(FLUSH, SFC_TRIG);
	jz_sfc_writel(CLR_END | CLR_TREQ | CLR_RREQ, SFC_SCR);

	dma = !write && len >= SFC_DMA_MIN_LEN && data &&
	      !((unsigned long)data & 3);

	glb = jz_sfc_readl(SFC_GLB);
	glb &= ~(PHASE_NUM_MSK | GLB_TRAN_DIR | GLB_OP_MODE);
	glb |= 1 << PHASE_NUM_OFFSET;
	if (write)
		glb |= GLB_TRAN_DIR;
	if (dma) {
		/* no dirty line may be written back over the DMA data later */
		flush_dcache_range((unsigned long)data,
				   (unsigned long)data + len);
		jz_sfc_writel((unsigned long)data & 0x1fffffff, SFC_MEM_ADDR);
		glb |= GLB_OP_MODE;
	} else {
		jz_sfc_writel(0, SFC_MEM_ADDR);
	}
	jz_sfc_writel(glb, SFC_GLB);

	jz_sfc_writel(len, SFC_TRAN_LEN);
	tmp = (mode << TRAN_MODE_OFFSET) |
	      ((addr_len & 0x7) << ADDR_WIDTH_OFFSET) |
	      CMD_EN | (len ? DATEEN : 0) |
	      ((dummy & 0x3f) << TRAN_CONF_DMYBITS_OFFSET) |
	      (cmd & 0xffff);
	jz_sfc_writel(tmp, SFC_TRAN_CONF(0));
	jz_sfc_writel(addr, SFC_DEV_ADDR(0));
	jz_sfc_writel(0, SFC_DEV_ADDR_PLUS(0));
	jz_sfc_writel(START, SFC_TRIG);

	if (dma) {
		/* 2.5 MB at 40 MB/s is ~65 ms; the bound only stops a hang */
		unsigned int timeout = 0x4000000;

		while (!(jz_sfc_readl(SFC_SR) & SFC_SR_END)) {
			if (!timeout--) {
				jz_sfc_writel(STOP, SFC_TRIG);
				jz_sfc_writel(glb & ~GLB_OP_MODE, SFC_GLB);
				return -EIO;
			}
		}
		jz_sfc_writel(CLR_END, SFC_SCR);
		jz_sfc_writel(glb & ~GLB_OP_MODE, SFC_GLB);
		invalidate_dcache_range((unsigned long)data,
					(unsigned long)data + len);
		return 0;
	} else if (write && len) {
		if (sfc_write_data(data, (len + 3) / 4))
			return -EIO;
	} else if (!write && len) {
		/* sfc_read_data() waits for and clears SFC_SR_END itself */
		return sfc_read_data(data, (len + 3) / 4);
	}

	{
		unsigned int timeout = 0xfffff;

		while (!(jz_sfc_readl(SFC_SR) & SFC_SR_END)) {
			if (!timeout--)
				return -EIO;
		}
		jz_sfc_writel(CLR_END, SFC_SCR);
	}

	return 0;
}

static int sfc_read_id(u8 id[3])
{
	unsigned int w = 0;
	int ret;

	ret = sfc_xfer(CMD_RDID, 0, 0, &w, 3, 0, 0, 0, 1, 0, 0, 0);
	if (ret)
		return ret;
	id[0] = w;
	id[1] = w >> 8;
	id[2] = w >> 16;
	return 0;
}

static int sfc_quad_enable(void)
{
	unsigned int v = 0x02;
	unsigned int sr = 0;
	int i;
	int ret;

	/* QE is non-volatile: rewriting it every boot costs ~10 ms and wear */
	ret = sfc_xfer(CMD_RDSR2, 0, 0, &sr, 1, 0, 0, 0, 1, 0, 0, 0);
	if (!ret && (sr & 0x02))
		return 0;
	sr = 0;

	ret = sfc_xfer(CMD_WREN, 0, 0, NULL, 0, 1, 0, 0, 1, 0, 0, 0);
	if (ret)
		return ret;
	zrt_vprintf("zrt: nor QE: WRSR2=0x02\n");
	ret = sfc_xfer(CMD_WRSR, 0, 0, &v, 1, 1, 0, 0, 1, 0, 0, 0);
	if (ret)
		return ret;

	for (i = 0; i < 100; i++) {
		ret = sfc_xfer(CMD_RDSR, 0, 0, &sr, 1, 0, 0, 0, 1, 0, 0, 0);
		if (ret)
			return ret;
		if (!(sr & 1))
			break;
		mdelay(1);
	}
	if (i == 100)
		return -EIO;

	sr = 0;
	ret = sfc_xfer(CMD_RDSR2, 0, 0, &sr, 1, 0, 0, 0, 1, 0, 0, 0);
	if (ret)
		return ret;
	zrt_vprintf("zrt: nor QE: RDSR2=0x%02x\n", sr & 0xff);
	if (!(sr & 0x02))
		return -EIO;

	return 0;
}

/*
 * A previous U-Boot or Linux quad read can leave W25Q128 in continuous read
 * mode; after a reset that does not cut the flash rail, every read then
 * returns 0xff until the flash is reset.  The reset sequence also clears a
 * half-finished transaction from a failed boot.
 */
static int sfc_flash_reset(void)
{
	int ret;

	ret = sfc_xfer(CMD_EN_RESET, 0, 0, NULL, 0, 0, 0, 0, 0, 0, 0, 0);
	if (ret)
		return ret;
	ret = sfc_xfer(CMD_RESET, 0, 0, NULL, 0, 0, 0, 0, 0, 0, 0, 0);
	if (ret)
		return ret;
	mdelay(1);
	return 0;
}

static int sfc_words_all_ff(const u32 *p, unsigned int n)
{
	unsigned int i;

	for (i = 0; i < n; i++)
		if (p[i] != 0xffffffffU)
			return 0;
	return 1;
}

int t23_spl_nor_quad_read(unsigned int nor_off, void *dst, unsigned int bytes)
{
	static u32 ref[64];
	static u32 tmp[64];
	static int qe_done;
	static int qvalid;
	static unsigned int qdummy, qmode, qsmp, qts, qtsh, qthold;
	static const unsigned int dummies[] = { 8, 6 };
	unsigned int di, smp, ts, tsh, thold;
	int ret;

	if (!qe_done) {
		u8 id[3];

		ret = sfc_flash_reset();
		if (ret)
			return ret;
		ret = sfc_read_id(id);
		if (ret)
			return ret;
		zrt_vprintf("zrt: nor id %02x %02x %02x\n", id[0], id[1], id[2]);
		if (id[0] != 0xef || id[1] != 0x40 || id[2] != 0x18)
			return -ENODEV;
		ret = sfc_quad_enable();
		if (ret)
			return ret;
		qe_done = 1;
	}

	if (!qvalid) {
		t23_spl_nor_read(nor_off, ref, sizeof(ref));
		if (sfc_words_all_ff(ref, 4)) {
			printf("zrt: ref all-ff, resetting flash\n");
			ret = sfc_flash_reset();
			if (ret)
				return ret;
			t23_spl_nor_read(nor_off, ref, sizeof(ref));
		}
		zrt_vprintf("zrt: ref %08x %08x %08x %08x\n",
		       ref[0], ref[1], ref[2], ref[3]);
		if (sfc_words_all_ff(ref, 4)) {
			printf("zrt: ref still all-ff, aborting tag read\n");
			return -EIO;
		}

		ret = sfc_xfer(CMD_READ, nor_off, 3, tmp, sizeof(tmp), 0,
			       0, 0, 0, 0, 0, 0);
		zrt_vprintf("zrt: xfer single ret %d %08x %08x %08x %08x\n",
		       ret, tmp[0], tmp[1], tmp[2], tmp[3]);

		for (di = 0; di < sizeof(dummies) / sizeof(dummies[0]) && !qvalid; di++) {
			for (smp = 0; smp < 4 && !qvalid; smp++) {
				for (ts = 0; ts < 2 && !qvalid; ts++) {
					for (tsh = 0; tsh < 2 && !qvalid; tsh++) {
						for (thold = 0; thold < 2; thold++) {
							ret = sfc_xfer(CMD_QUAD_READ,
								       nor_off, 3, tmp,
								       sizeof(tmp), 0,
								       dummies[di],
								       TRAN_MODE_QI_QO,
								       smp, ts, tsh, thold);
							if (ret) {
								printf("zrt: q d%u s%u t%u h%u H%u err %d\n",
								       dummies[di], smp, ts, tsh, thold, ret);
								continue;
							}
							zrt_vprintf("zrt: q d%u s%u t%u h%u H%u %08x %08x %08x %08x\n",
							       dummies[di], smp, ts, tsh, thold,
							       tmp[0], tmp[1], tmp[2], tmp[3]);
							if (!memcmp(ref, tmp, sizeof(ref))) {
								qdummy = dummies[di];
								qmode = TRAN_MODE_QI_QO;
								qsmp = smp;
								qts = ts;
								qtsh = tsh;
								qthold = thold;
								qvalid = 1;
								break;
							}
						}
					}
				}
			}
		}
		if (!qvalid)
			return -EIO;
		zrt_vprintf("zrt: nor quad timing d%u s%u t%u h%u H%u\n",
		       qdummy, qsmp, qts, qtsh, qthold);
	}

	return sfc_xfer(CMD_QUAD_READ, nor_off, 3, dst, bytes, 0,
			qdummy, qmode, qsmp, qts, qtsh, qthold);
}
