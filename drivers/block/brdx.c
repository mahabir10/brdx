// SPDX-License-Identifier: GPL-2.0-only
/*
 * Ram backed block device driver.
 *
 * Copyright (C) 2007 Nick Piggin
 * Copyright (C) 2007 Novell Inc.
 *
 * Parts derived from drivers/block/rd.c, and drivers/block/loop.c, copyright
 * of their respective owners.
 * 
 * Slightly modified for training purposes, Kevin Dankwardt
 */

#include <linux/init.h>
#include <linux/initrd.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/major.h>
#include <linux/blkdev.h>
#include <linux/bio.h>
#include <linux/highmem.h>
#include <linux/mutex.h>
#include <linux/radix-tree.h>
#include <linux/fs.h>
#include <linux/slab.h>
#include <linux/backing-dev.h>

#include <linux/uaccess.h>

#define PAGE_SECTORS_SHIFT	(PAGE_SHIFT - SECTOR_SHIFT)
#define PAGE_SECTORS		(1 << PAGE_SECTORS_SHIFT)
#define RAMDISKX_MAJOR (99)

/*
 * Each block ramdisk device has a radix_tree brdx_pages of pages that stores
 * the pages containing the block device's contents. A brd page's ->index is
 * its offset in PAGE_SIZE units. This is similar to, but in no way connected
 * with, the kernel's pagecache or buffer cache (which sit above our block
 * device).
 */
struct brdx_device {
	int		brdx_number;

	struct gendisk		*brdx_disk;
	struct list_head	brdx_list;

	/*
	 * Backing store of pages and lock to protect it. This is the contents
	 * of the block device.
	 */
	spinlock_t		brdx_lock;
	struct radix_tree_root	brdx_pages;
};

/*
 * Look up and return a brd's page for a given sector.
 */
static struct page *brdx_lookup_page(struct brdx_device *brdx, sector_t sector)
{
	pgoff_t idx;
	struct page *page;

	/*
	 * The page lifetime is protected by the fact that we have opened the
	 * device node -- brd pages will never be deleted under us, so we
	 * don't need any further locking or refcounting.
	 *
	 * This is strictly true for the radix-tree nodes as well (ie. we
	 * don't actually need the rcu_read_lock()), however that is not a
	 * documented feature of the radix-tree API so it is better to be
	 * safe here (we don't have total exclusion from radix tree updates
	 * here, only deletes).
	 */
	rcu_read_lock(); // I will definitely read about what does the rcu_read_lock() function do, but I am not sure what it does yet
	idx = sector >> PAGE_SECTORS_SHIFT; /* sector to page index */
	page = radix_tree_lookup(&brdx->brdx_pages, idx);
	rcu_read_unlock();

	BUG_ON(page && page->index != idx); // I am not sure what this does

	return page;
}

/*
 * Look up and return a brd's page for a given sector.
 * If one does not exist, allocate an empty page, and insert that. Then
 * return it.
 */
static struct page *brdx_insert_page(struct brdx_device *brdx, sector_t sector)
{
	pgoff_t idx;
	struct page *page;
	gfp_t gfp_flags;

	page = brdx_lookup_page(brdx, sector);
	if (page)
		return page;

	/*
	 * Must use NOIO because we don't want to recurse back into the
	 * block or filesystem layers from page reclaim.
	 */
	gfp_flags = GFP_NOIO | __GFP_ZERO | __GFP_HIGHMEM; // Go through about the flags later
	page = alloc_page(gfp_flags);
	if (!page)
		return NULL;

	if (radix_tree_preload(GFP_NOIO)) {
		__free_page(page);
		return NULL;
	}

	spin_lock(&brdx->brdx_lock);
	idx = sector >> PAGE_SECTORS_SHIFT;
	page->index = idx;
	if (radix_tree_insert(&brdx->brdx_pages, idx, page)) {
		__free_page(page);
		page = radix_tree_lookup(&brdx->brdx_pages, idx);
		BUG_ON(!page);
		BUG_ON(page->index != idx);
	}
	spin_unlock(&brdx->brdx_lock);

	radix_tree_preload_end();

	return page;
}

/*
 * Free all backing store pages and radix tree. This must only be called when
 * there are no other users of the device.
 */
#define FREE_BATCH 16
static void brdx_free_pages(struct brdx_device *brdx)
{
	unsigned long pos = 0;
	struct page *pages[FREE_BATCH];
	int nr_pages;

	do {
		int i;

		nr_pages = radix_tree_gang_lookup(&brdx->brdx_pages,
				(void **)pages, pos, FREE_BATCH);

		for (i = 0; i < nr_pages; i++) {
			void *ret;

			BUG_ON(pages[i]->index < pos);
			pos = pages[i]->index;
			ret = radix_tree_delete(&brdx->brdx_pages, pos);
			BUG_ON(!ret || ret != pages[i]);
			__free_page(pages[i]);
		}

		pos++;

		/*
		 * It takes 3.4 seconds to remove 80GiB ramdisk.
		 * So, we need cond_resched to avoid stalling the CPU.
		 */
		cond_resched();

		/*
		 * This assumes radix_tree_gang_lookup always returns as
		 * many pages as possible. If the radix-tree code changes,
		 * so will this have to.
		 */
	} while (nr_pages == FREE_BATCH);
}

/*
 * copy_to_brdx_setup must be called before copy_to_brd. It may sleep.
 */
static int copy_to_brdx_setup(struct brdx_device *brdx, sector_t sector, size_t n)
{
	unsigned int offset = (sector & (PAGE_SECTORS-1)) << SECTOR_SHIFT;
	size_t copy;

	copy = min_t(size_t, n, PAGE_SIZE - offset);
	if (!brdx_insert_page(brdx, sector))
		return -ENOSPC;
	if (copy < n) {
		sector += copy >> SECTOR_SHIFT;
		if (!brdx_insert_page(brdx, sector))
			return -ENOSPC;
	}
	return 0;
}

/*
 * Copy n bytes from src to the brdx starting at sector. Does not sleep.
 */
static void copy_to_brd(struct brdx_device *brdx, const void *src,
			sector_t sector, size_t n)
{
	struct page *page;
	void *dst;
	unsigned int offset = (sector & (PAGE_SECTORS-1)) << SECTOR_SHIFT;
	size_t copy;

	copy = min_t(size_t, n, PAGE_SIZE - offset);
	page = brdx_lookup_page(brdx, sector);
	BUG_ON(!page);

	dst = kmap_atomic(page);
	memcpy(dst + offset, src, copy);
	kunmap_atomic(dst);

	if (copy < n) {
		src += copy;
		sector += copy >> SECTOR_SHIFT;
		copy = n - copy;
		page = brdx_lookup_page(brdx, sector);
		BUG_ON(!page);

		dst = kmap_atomic(page);
		memcpy(dst, src, copy);
		kunmap_atomic(dst);
	}
}

/*
 * Copy n bytes to dst from the brdx starting at sector. Does not sleep.
 */
static void copy_from_brd(void *dst, struct brdx_device *brdx,
			sector_t sector, size_t n)
{
	struct page *page;
	void *src;
	unsigned int offset = (sector & (PAGE_SECTORS-1)) << SECTOR_SHIFT;
	size_t copy;

	copy = min_t(size_t, n, PAGE_SIZE - offset);
	page = brdx_lookup_page(brdx, sector);
	if (page) {
		src = kmap_atomic(page);
		memcpy(dst, src + offset, copy);
		kunmap_atomic(src);
	} else
		memset(dst, 0, copy);

	if (copy < n) {
		dst += copy;
		sector += copy >> SECTOR_SHIFT;
		copy = n - copy;
		page = brdx_lookup_page(brdx, sector);
		if (page) {
			src = kmap_atomic(page);
			memcpy(dst, src, copy);
			kunmap_atomic(src);
		} else
			memset(dst, 0, copy);
	}
}

/*
 * Process a single bvec of a bio.
 */
static int brdx_do_bvec(struct brdx_device *brdx, struct page *page,
			unsigned int len, unsigned int off, unsigned int op,
			sector_t sector)
{
	void *mem;
	int err = 0;

	if (op_is_write(op)) {
		err = copy_to_brdx_setup(brdx, sector, len);
		if (err)
			goto out;
	}

	mem = kmap_atomic(page);
	if (!op_is_write(op)) {
		copy_from_brd(mem + off, brdx, sector, len);
		flush_dcache_page(page);
	} else {
		flush_dcache_page(page);
		copy_to_brd(brdx, mem + off, sector, len);
	}
	kunmap_atomic(mem);

out:
	return err;
}


static blk_qc_t brdx_make_request(struct request_queue *q, struct bio *bio)
{
	struct brdx_device *brdx = bio->bi_disk->private_data;
	struct bio_vec bvec;
	sector_t sector;
	struct bvec_iter iter;

	sector = bio->bi_iter.bi_sector;
	if (bio_end_sector(bio) > get_capacity(bio->bi_disk))
		goto io_error;

	bio_for_each_segment(bvec, bio, iter) {
		unsigned int len = bvec.bv_len;
		int err;

		err = brdx_do_bvec(brdx, bvec.bv_page, len, bvec.bv_offset,
				  bio_op(bio), sector);
		if (err)
			goto io_error;
		sector += len >> SECTOR_SHIFT;
	}

	bio_endio(bio);
	return BLK_QC_T_NONE;
io_error:
	bio_io_error(bio);
	return BLK_QC_T_NONE;
}

static void brdx_submit_bio(struct bio *bio)
{
	struct brdx_device *brdx = bio->bi_bdev->bd_disk->private_data;
	brdx_make_request(brdx->brdx_queue, bio);
}

static int brdx_rw_page(struct block_device *bdev, sector_t sector,
		       struct page *page, unsigned int op)
{
	struct brdx_device *brdx = bdev->bd_disk->private_data;
	int err;

	if (PageTransHuge(page))
		return -ENOTSUPP;
	err = brdx_do_bvec(brdx, page, PAGE_SIZE, 0, op, sector);
	page_endio(page, op_is_write(op), err);
	return err;
}

static const struct block_device_operations brdx_fops = {
	.owner =		THIS_MODULE,
	.submit_bio =		brdx_submit_bio,
	.rw_page =		brdx_rw_page,
};

/*
 * And now the modules code and kernel interface.
 */
static int rd_nr = CONFIG_BLK_DEV_RAM_COUNT;
module_param(rd_nr, int, 0444);
MODULE_PARM_DESC(rd_nr, "Maximum number of brdx devices");

unsigned long rd_size = CONFIG_BLK_DEV_RAM_SIZE;
module_param(rd_size, ulong, 0444);
MODULE_PARM_DESC(rd_size, "Size of each RAM disk in kbytes.");

static int max_part = 1;
module_param(max_part, int, 0444);
MODULE_PARM_DESC(max_part, "Num Minors to reserve between devices");

MODULE_LICENSE("GPL");
MODULE_ALIAS_BLOCKDEV_MAJOR(RAMDISKX_MAJOR);
MODULE_ALIAS("rd");

#ifndef MODULE
/* Legacy boot options - nonmodular */
static int __init ramdisk_size(char *str)
{
	rd_size = simple_strtol(str, NULL, 0);
	return 1;
}
__setup("ramdisk_size=", ramdisk_size);
#endif

/*
 * The device scheme is derived from loop.c. Keep them in synch where possible
 * (should share code eventually).
 */
static LIST_HEAD(brdx_devices);
static DEFINE_MUTEX(brdx_devices_mutex);

static struct brdx_device *brdx_alloc(int i)
{
	struct brdx_device *brdx;
	struct gendisk *disk;

	brdx = kzalloc(sizeof(*brdx), GFP_KERNEL); // Read about the kzalloc function, who manages kernel's virtual memory ? 
	if (!brdx)
		goto out;
	brdx->brdx_number		= i;
	spin_lock_init(&brdx->brdx_lock);
	INIT_RADIX_TREE(&brdx->brdx_pages, GFP_ATOMIC); // Again , check about the GFP_ATOMIC flag, and the radix tree data structure, and how it works in the kernel



	



	disk = brdx->brdx_disk = blk_alloc_disk(NUMA_NO_NODE);
	if (!disk)
		goto out_free_dev;

	disk->major		= RAMDISKX_MAJOR;
	disk->first_minor	= i * max_part;
	disk->minors		= max_part;
	disk->fops		= &brdx_fops;
	disk->private_data	= brdx;
	sprintf(disk->disk_name, "ram%d", i);
	set_capacity(disk, rd_size * 2);

	blk_queue_max_hw_sectors(disk->queue, 1024);

	/* This is so fdisk will align partitions on 4k, because of
	 * direct_access API needing 4k alignment, returning a PFN
	 * (This is only a problem on very small devices <= 4M,
	 *  otherwise fdisk will align on 1M. Regardless this call
	 *  is harmless)
	 */
	blk_queue_physical_block_size(disk->queue, PAGE_SIZE);

	/* Tell the block layer that this is not a rotational device */
	blk_queue_flag_set(QUEUE_FLAG_NONROT, disk->queue);
	blk_queue_flag_clear(QUEUE_FLAG_ADD_RANDOM, disk->queue);
	blk_queue_flag_set(QUEUE_FLAG_NOWAIT, disk->queue);

	return brdx;

out_free_dev:
	kfree(brdx);
out:
	return NULL;
}

static void brdx_free(struct brdx_device *brdx)
{
	del_gendisk(brdx->brdx_disk);
	put_disk(brdx->brdx_disk);
	brdx_free_pages(brdx);
	kfree(brdx);
}

static struct brdx_device *brdx_init_one(int i, bool *new)
{
	struct brdx_device *brdx;

	*new = false;
	list_for_each_entry(brdx, &brdx_devices, brdx_list) {
		if (brdx->brdx_number == i)
			goto out;
	}

	brdx = brdx_alloc(i);
	if (brdx) {
		brdx->brdx_disk->queue = brdx->brdx_queue;
		add_disk(brdx->brdx_disk);
		list_add_tail(&brdx->brdx_list, &brdx_devices);
	}
	*new = true;
out:
	return brdx;
}

static void brdx_del_one(struct brdx_device *brdx)
{
	list_del(&brdx->brdx_list);
	del_gendisk(brdx->brdx_disk);
	brdx_free(brdx);
}

static struct kobject *brdx_probe(dev_t dev, int *part, void *data)
{
	struct brdx_device *brdx;
	struct kobject *kobj;
	bool new;

	mutex_lock(&brdx_devices_mutex);
	brdx = brdx_init_one(MINOR(dev) / max_part, &new);
	kobj = brdx ? get_disk_and_module(brdx->brdx_disk) : NULL;
	mutex_unlock(&brdx_devices_mutex);

	if (new)
		*part = 0;

	return kobj;
}

static inline void brdx_check_and_reset_par(void)
{
	if (unlikely(!max_part))
		max_part = 1;


	printk(KERN_INFO "brd: max_part is %d\n", max_part);
	printk(KERN_INFO "brd: minorbits is %d\n", MINORBITS);

	// Why does the max_part need to be a multiple of 1 << MINORBITS?
	// Ans: Because the minor number space is divided into groups of size 1 << MINORBITS for each device, 
	// and max_part represents the number of minors reserved for each device. 
	// If max_part is not a multiple of 1 << MINORBITS, it could lead to overlapping minor numbers 
	// between devices, causing conflicts when accessing the devices. 
	// Therefore, ensuring that max_part is a multiple of 1 << MINORBITS guarantees 
	// that each device has a unique range of minor numbers.


	/*
	 * make sure 'max_part' can be divided exactly by (1U << MINORBITS),
	 * otherwise, it is possiable to get same dev_t when adding partitions.
	 */
	if ((1U << MINORBITS) % max_part != 0)
		max_part = 1UL << fls(max_part);

	if (max_part > DISK_MAX_PARTS) {
		pr_info("brd: max_part can't be larger than %d, reset max_part = %d.\n",
			DISK_MAX_PARTS, DISK_MAX_PARTS);
		max_part = DISK_MAX_PARTS;
	}
}

static int __init brdx_init(void)
{
	struct brdx_device *brdx, *next;
	int i;

	/*
	 * brdx module now has a feature to instantiate underlying device
	 * structure on-demand, provided that there is an access dev node.
	 *
	 * (1) if rd_nr is specified, create that many upfront. else
	 *     it defaults to CONFIG_BLK_DEV_RAM_COUNT
	 * (2) User can further extend brdx devices by create dev node themselves
	 *     and have kernel automatically instantiate actual device
	 *     on-demand. Example:
	 *		mknod /path/devnod_name b 1 X	# 1 is the rd major
	 *		fdisk -l /path/devnod_name
	 *	If (X / max_part) was not already created it will be created
	 *	dynamically.
	 */

	if (register_blkdev(RAMDISKX_MAJOR, "ramdiskx"))
		return -EIO;

	brdx_check_and_reset_par();

	for (i = 0; i < rd_nr; i++) {
		brdx = brdx_alloc(i);
		if (!brdx)
			goto out_free;
		list_add_tail(&brdx->brdx_list, &brdx_devices);
	}

	/* point of no return */

	list_for_each_entry(brdx, &brdx_devices, brdx_list) {
		/*
		 * associate with queue just before adding disk for
		 * avoiding to mess up failure path
		 */
		brdx->brdx_disk->queue = brdx->brdx_queue;
		add_disk(brdx->brdx_disk);
	}

	blk_register_region(MKDEV(RAMDISKX_MAJOR, 0), 1UL << MINORBITS,
				  THIS_MODULE, brdx_probe, NULL, NULL);

	pr_info("brd: module loaded\n");
	return 0;

out_free:
	list_for_each_entry_safe(brdx, next, &brdx_devices, brdx_list) {
		list_del(&brdx->brdx_list);
		brdx_free(brdx);
	}
	unregister_blkdev(RAMDISKX_MAJOR, "ramdiskx");

	pr_info("brd: module NOT loaded !!!\n");
	return -ENOMEM;
}

static void __exit brdx_exit(void)
{
	struct brdx_device *brdx, *next;

	list_for_each_entry_safe(brdx, next, &brdx_devices, brdx_list)
		brdx_del_one(brdx);

	blk_unregister_region(MKDEV(RAMDISKX_MAJOR, 0), 1UL << MINORBITS);
	unregister_blkdev(RAMDISKX_MAJOR, "ramdiskx");

	pr_info("brd: module unloaded\n");
}

module_init(brdx_init);
module_exit(brdx_exit);

