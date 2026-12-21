// SPDX-License-Identifier: GPL-2.0+
/*
 * Ingenic Zeratul: load what a tag names from the boot flash.
 *
 * The kernel is a legacy uImage. The root filesystem is a compressed cpio
 * archive (lzop, or JZLZMA where the SoC has the engine) that the loader, not
 * the kernel, unpacks and passes as rd_start/rd_size.
 */

#include <image.h>
#include <malloc.h>
#include <mapmem.h>
#include <vsprintf.h>
#include <asm/unaligned.h>
#include <u-boot/crc.h>
#include <linux/lzo.h>
#include <linux/sizes.h>
#include <mach/lzma.h>
#include <mach/zrt.h>
#include <asm/io.h>

/* T23 GPIO port B (PB29 == kernel gpio 61, the SD card-detect line). */
#define ZRT_T23_GPIO_PORTB	0xb0011000u

int zrt_cd_level(void)
{
	void __iomem *b = (void __iomem *)ZRT_T23_GPIO_PORTB;
	u32 m = 1u << 29;

	/* PB29 is not a GPIO input out of reset (and the pads are not routed
	 * until their function/pull registers are written).  Select function 0,
	 * no interrupt, and a pull-up before sampling the card-detect pad. */
	writel(m, b + 0x18);	/* PXINTC  */
	writel(m, b + 0x28);	/* PXMSKC  */
	writel(m, b + 0x38);	/* PXPAT1C -> func 0 */
	writel(m, b + 0x48);	/* PXPAT0C */
	writel(m, b + 0x128);	/* PXPDENC (no pull-down) */
	writel(m, b + 0x114);	/* PXPUENS (pull-up) */

	return (readl(b + 0x00) >> 29) & 1;
}

static const u8 lzop_magic[] = { 0x89, 'L', 'Z', 'O' };

int zrt_read_tag(struct zrt_tag *tag)
{
	void *buf = map_sysmem(CONFIG_XBURST_ZRT_TAG_ADDR, ZRT_TAG_AREA_MAX);
	int ret;

	ret = zrt_flash_read_quad(CONFIG_XBURST_ZRT_TAG_OFFSET,
				  ZRT_TAG_AREA_MAX, buf);
	if (!ret) {
		ret = zrt_tag_parse(buf, ZRT_TAG_AREA_MAX, tag);
		if (!ret) {
			zrt_flash_set_quad(true);
			debug("zrt: tag read: quad\n");
			return 0;
		}
	}

	ret = zrt_flash_read_single(CONFIG_XBURST_ZRT_TAG_OFFSET,
				    ZRT_TAG_AREA_MAX, buf);
	if (!ret) {
		ret = zrt_tag_parse(buf, ZRT_TAG_AREA_MAX, tag);
		if (!ret) {
			zrt_flash_set_quad(false);
			printf("zrt: tag read: single\n");
			return 0;
		}
	}
	if (ret)
		printf("zrt: tag error: %d\n", ret);

	return ret;
}

/*
 * JZLZMA root filesystems come in the vendor's mark_rootfs wrapper, which
 * puts the legacy image magic after one or two size words.
 */
struct zrt_jz_rootfs {
	__le32 size[2];		/* packed; or unpacked, packed */
	__le32 magic;
};

static int zrt_load_jz_rootfs(const struct zrt_image *img, size_t *packed,
			      size_t *unpacked)
{
	struct zrt_jz_rootfs *hdr = map_sysmem(CONFIG_XBURST_ZRT_ROOTFS_STAGE_ADDR,
					       img->size);
	void *dst = map_sysmem(CONFIG_XBURST_ZRT_RAMDISK_ADDR, 0);
	u32 skip = sizeof(*hdr);
	int ret;

	if (!CONFIG_IS_ENABLED(XBURST_LZMA))
		return -ENOSYS;

	if (le32_to_cpu(hdr->magic) == IH_MAGIC) {
		*packed = le32_to_cpu(hdr->size[1]);
	} else {
		*packed = le32_to_cpu(hdr->size[0]);
		skip -= sizeof(hdr->magic);
	}
	if (*packed > img->size - skip)
		return -EINVAL;
	ret = zrt_flash_read(img->offset + skip, *packed, hdr);
	if (ret)
		return ret;

	return xburst_lzma_decompress(hdr, *packed, dst, unpacked);
}

int zrt_load_rootfs(const struct zrt_image *img, size_t *packed,
		    size_t *unpacked)
{
	u8 *src = map_sysmem(CONFIG_XBURST_ZRT_ROOTFS_STAGE_ADDR, img->size);
	u8 *dst = map_sysmem(CONFIG_XBURST_ZRT_RAMDISK_ADDR, 0);
	struct zrt_jz_rootfs *jz = (void *)src;
	size_t len = img->size;
	u32 mark;
	int ret;

	ret = zrt_flash_read(img->offset, sizeof(*jz), src);
	if (ret)
		return ret;
	if (le32_to_cpu(jz->magic) == IH_MAGIC ||
	    le32_to_cpu(jz->size[1]) == IH_MAGIC)
		return zrt_load_jz_rootfs(img, packed, unpacked);

	/*
	 * The vendor's mark_rootfs tool replaces the first magic word of an
	 * lzop archive with its length, so only that much needs reading.
	 */
	if (memcmp(src, lzop_magic, sizeof(lzop_magic))) {
		mark = ALIGN(get_unaligned_le32(src), SZ_4K);
		if (mark && mark < img->size)
			len = mark;
	}

	ret = zrt_flash_read(img->offset, len, src);
	if (ret)
		return ret;
	memcpy(src, lzop_magic, sizeof(lzop_magic));

	*unpacked = CONFIG_XBURST_ZRT_ROOTFS_STAGE_ADDR -
		    CONFIG_XBURST_ZRT_RAMDISK_ADDR;
	ret = lzop_decompress(src, len, dst, unpacked);
	if (ret)
		return -EIO;
	*packed = len;

	return 0;
}

int zrt_load_kernel(const struct zrt_image *img, struct legacy_img_hdr **hdrp)
{
	struct legacy_img_hdr *hdr = map_sysmem(CONFIG_XBURST_ZRT_KERNEL_STAGE_ADDR,
						 img->size);
	u32 len;
	int ret;

	ret = zrt_flash_read(img->offset, sizeof(*hdr), hdr);
	if (ret)
		return ret;
	if (!image_check_magic(hdr))
		return -EINVAL;

	len = image_get_data_size(hdr);
	if (len > img->size - sizeof(*hdr))
		return -EINVAL;
	*hdrp = hdr;

	return zrt_flash_read(img->offset + sizeof(*hdr), len, hdr + 1);
}

bool zrt_kernel_is_jzlzma(const struct legacy_img_hdr *hdr)
{
	return CONFIG_IS_ENABLED(XBURST_LZMA) &&
	       image_get_comp(hdr) == IH_COMP_LZ4 &&
	       get_unaligned_le32(hdr + 1) != LZ4F_MAGIC;
}

/*
 * The exposure seed log zrt-seed keeps in the tag's last 32K block: 32-byte
 * records (magic 'ZEED', seq, it, again, tgain, rgain, bgain, crc32 of the
 * first 28 bytes), appended until the first blank one.  Hand the newest valid
 * record to the kernel, so that init needs no flash driver before the ISP.
 */
#define ZRT_SEED_OFFS	(CONFIG_XBURST_ZRT_TAG_OFFSET + 0x58000)
#define ZRT_SEED_LEN	0x8000
#define ZRT_SEED_MAGIC	0x5a454544

struct zrt_seed {
	u32 magic, seq, it, again, tgain, rgain, bgain, crc;
};

static bool zrt_seed_ok(const struct zrt_seed *r)
{
	return r->magic == ZRT_SEED_MAGIC &&
	       crc32(0, (const void *)r, 28) == r->crc &&
	       r->it >= 1 && r->it <= 0xffff && r->again >= 1 &&
	       r->again <= 0xffff && r->tgain >= 0x10000 &&
	       r->tgain <= 0x2000000 && r->rgain >= 0x100 &&
	       r->rgain <= 0x3fff && r->bgain >= 0x100 && r->bgain <= 0x3fff;
}

static int zrt_seed_args(char *args)
{
	struct zrt_seed chunk[32], best;
	bool have = false;
	u32 offs, i;

	for (offs = 0; offs < ZRT_SEED_LEN; offs += sizeof(chunk)) {
		if (zrt_flash_read(ZRT_SEED_OFFS + offs, sizeof(chunk), chunk))
			break;
		for (i = 0; i < ARRAY_SIZE(chunk); i++) {
			if (chunk[i].magic == 0xffffffff &&
			    chunk[i].crc == 0xffffffff)
				goto done;
			if (zrt_seed_ok(&chunk[i]) &&
			    (!have || (s32)(chunk[i].seq - best.seq) > 0)) {
				best = chunk[i];
				have = true;
			}
		}
	}
done:
	if (!have)
		return sprintf(args, " zrt_seed=none");
	return sprintf(args, " zrt_seed=%u:%u:%u:%u:%u", best.it, best.again,
		       best.tgain, best.rgain, best.bgain);
}

char *zrt_bootargs(const struct zrt_tag *tag, int slot, size_t packed,
		   size_t unpacked)
{
	char *args;
	int len;

	args = malloc(strlen(tag->cmdline) + strlen(tag->env) + 288);
	if (!args)
		return NULL;

	len = sprintf(args, "%s %s lzo_size=%u rd_start=0x%x rd_size=0x%x%s",
		      tag->cmdline, tag->env, (uint)packed,
		      CONFIG_XBURST_ZRT_RAMDISK_ADDR, (uint)unpacked,
		      slot ? " os2_flag=1" : "");
	/* The kernel's ISP driver takes silence as "the fast start ran" */
	if (tag->backup || tag->riscv_fw || tag->sensor_setting_fw)
		len += sprintf(args + len,
			       " tagbk=%u riscv_fw=%d sensor_setting_fw=%d",
			       tag->backup, tag->riscv_fw,
			       tag->sensor_setting_fw);
	if (IS_ENABLED(CONFIG_SOC_T23))
		len += sprintf(args + len, " sensor_i2c_error=%d",
			tag->sensor_i2c_error);
	if (tag->sensor_us)
		len += sprintf(args + len, " zrt_sensor_us=%u", tag->sensor_us);
	else if (zrt_sensor_fail)
		len += sprintf(args + len, " zrt_sensor_fail=%d", zrt_sensor_fail);
	len += zrt_seed_args(args + len);
	len += sprintf(args + len, " zrt_cd=%d tx_isp_t23.fast_start=1", zrt_cd_level());

	return args;
}
