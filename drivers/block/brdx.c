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
	rcu_read_lock();
	idx = sector >> PAGE_SECTORS_SHIFT; /* sector to page index */
	page = radix_tree_lookup(&brdx->brdx_pages, idx);
	rcu_read_unlock();

	BUG_ON(page && page->index != idx);

	return page;
}

/*
 * Look up and return a brd's page for a given sector.
 * If one does not exist, allocate an empty page, and insert that. Then
 * return it.
 * I am thinking to return int from this. 
 */
static int brdx_insert_page(struct brdx_device *brdx, sector_t sector, gfp_t gfp)
{
	pgoff_t idx;
	struct page *page;
	gfp_t gfp_flags;

	page = brdx_lookup_page(brdx, sector);
	if (page)
		return 0;

	/*
	 * Must use NOIO because we don't want to recurse back into the
	 * block or filesystem layers from page reclaim.
	 * gfp, sends either GFP_NOIO or GFP_NOWAIT, depending on whether the bio is REQ_NOWAIT or not.
	 */
	gfp_flags = gfp | __GFP_ZERO | __GFP_HIGHMEM;
	page = alloc_page(gfp_flags);
	if (!page)
		return -ENOMEM;

	if (radix_tree_maybe_preload(gfp)) {
		__free_page(page);
		return -ENOMEM;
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

	return 0;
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
static int copy_to_brdx_setup(struct brdx_device *brdx, sector_t sector, size_t n, gfp_t gfp_flags)
{
	// offset is the byte offset within the page for the given sector
	unsigned int offset = (sector & (PAGE_SECTORS-1)) << SECTOR_SHIFT;
	size_t copy;

	// copy is the number of bytes to copy in this page, which is the minimum of n and the remaining bytes in the page
	copy = min_t(size_t, n, PAGE_SIZE - offset);
	if (brdx_insert_page(brdx, sector, gfp_flags))
		return -ENOSPC;

	
	// If there are more bytes to copy than can fit in the current page, we need to insert the next page as well
	// This is done by incrementing the sector by the number of bytes copied (in sectors) and calling brdx_insert_page again
	// Note that this only works for 4K pages, it wont work for larger pages, but the brdx driver only supports 4K pages anyway
	if (copy < n) {
		sector += copy >> SECTOR_SHIFT;
		if (brdx_insert_page(brdx, sector, gfp_flags))
			return -ENOSPC;
	}
	return 0;
}

/*
 * Copy n bytes from src to the brdx starting at sector. Does not sleep.
   Why does this function not sleep? Because it is called from the process context, and it is not allowed to sleep in the process context. 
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

	dst = kmap_local_page(page);
	memcpy(dst + offset, src, copy);
	kunmap_local(dst);

	if (copy < n) {
		src += copy;
		sector += copy >> SECTOR_SHIFT;
		copy = n - copy;
		page = brdx_lookup_page(brdx, sector);
		BUG_ON(!page);

		dst = kmap_local_page(page);
		memcpy(dst, src, copy);
		kunmap_local(dst);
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
		src = kmap_local_page(page);
		memcpy(dst, src + offset, copy);
		kunmap_local(src);
	} else
		memset(dst, 0, copy);

	if (copy < n) {
		dst += copy;
		sector += copy >> SECTOR_SHIFT;
		copy = n - copy;
		page = brdx_lookup_page(brdx, sector);
		if (page) {
			src = kmap_local_page(page);
			memcpy(dst, src, copy);
			kunmap_local(src);
		} else
			memset(dst, 0, copy);
	}
}

/*
 * Process a single bvec of a bio.
 */
static int brdx_do_bvec(struct brdx_device *brdx, struct page *page,
			unsigned int len, unsigned int off, blk_opf_t opf,
			sector_t sector)
{
	void *mem;
	int err = 0;

	/*
	This is the device write path. 
	It checks if the operation is a write operation using the op_is_write() function. 
	If it is a write operation, it calls the copy_to_brdx_setup() function to prepare for writing data to the brdx device. 
	If this setup fails (returns a non-zero error code), it jumps to the out label to handle the error.
	*/
	if (op_is_write(opf)) {

		/*
		 * Must use NOIO because we don't want to recurse back into the
		 * block or filesystem layers from page reclaim.
		 */
		gfp_t gfp = opf & REQ_NOWAIT ? GFP_NOWAIT : GFP_NOIO;

		err = copy_to_brdx_setup(brdx, sector, len, gfp);
		if (err)
			goto out;
	}

	/*
		Here we are mapping the page into kernel address space using kmap_local_page().
		Note that the kmap_local_page() function is used for high memory pages, which are not permanently mapped into the kernel's address space.
		But this page is not a high memory page, so we can use kmap_local_page() to get a temporary mapping of the page.
		
		kmap_local_page() also:

		disables page faults while the mapping exists;
		disables preemption, or migration on PREEMPT_RT;
		allows use from atomic contexts;
		must be paired with kunmap_local().
		Do we require preemption to be disabled here? 
		I think not, because we are in a process context, and we are not in an interrupt handler.

		Do we require page faults to be disabled here?
		I think not, because we are in a process context, and we are not in an interrupt handler. 
		so we can allow page faults to occur.
	*/
	mem = kmap_local_page(page);
	if (!op_is_write(opf)) {
		copy_from_brd(mem + off, brdx, sector, len);
		/*
			We have written to the page, so we need to flush the dcache for this page to ensure that the CPU sees the updated data. 
		*/
		flush_dcache_page(page);
	} else {
		/*
			The flush_dcache_page() function synchronizes the CPU data cache with the page’s memory contents, 
			especially on architectures where the same page can be accessed through different virtual mappings.

			Do i require to flush the dcache here?
		*/
		flush_dcache_page(page);
		copy_to_brd(brdx, mem + off, sector, len);
	}
	kunmap_local(mem);

out:
	return err;
}


static void brdx_submit_bio(struct bio *bio)
{
	struct brdx_device *brdx = bio->bi_bdev->bd_disk->private_data;
	sector_t sector = bio->bi_iter.bi_sector;


	struct bio_vec bvec;
	struct bvec_iter iter;

	/*
		It checks if the end sector of the bio is greater than the capacity of the disk. 
		If it is, it calls bio_io_error(bio) to indicate an I/O error and returns.
	*/
	if (bio_end_sector(bio) > get_capacity(bio->bi_bdev->bd_disk))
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
	return;
io_error:
	bio_io_error(bio);
}

static int brdx_rw_page(struct block_device *bdev, sector_t sector,
		       struct page *page, blk_opf_t opf)
{
	struct brdx_device *brdx = bdev->bd_disk->private_data;
	int err;

	if (PageTransHuge(page))
		return -ENOTSUPP;
	err = brdx_do_bvec(brdx, page, PAGE_SIZE, 0, opf, sector);
	page_endio(page, op_is_write(opf), err);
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

	brdx = kzalloc(sizeof(*brdx), GFP_KERNEL);
	if (!brdx)
		goto out;
	brdx->brdx_number		= i;
	spin_lock_init(&brdx->brdx_lock);
	INIT_RADIX_TREE(&brdx->brdx_pages, GFP_ATOMIC);

	brdx->brdx_queue = blk_alloc_queue(GFP_KERNEL);
	if (!brdx->brdx_queue)
		goto out_free_dev;

	blk_queue_make_request(brdx->brdx_queue, brdx_make_request);
	blk_queue_max_hw_sectors(brdx->brdx_queue, 1024);

	/* This is so fdisk will align partitions on 4k, because of
	 * direct_access API needing 4k alignment, returning a PFN
	 * (This is only a problem on very small devices <= 4M,
	 *  otherwise fdisk will align on 1M. Regardless this call
	 *  is harmless)
	 */
	blk_queue_physical_block_size(brdx->brdx_queue, PAGE_SIZE);
	disk = brdx->brdx_disk = alloc_disk(max_part);
	if (!disk)
		goto out_free_queue;
	disk->major		= RAMDISKX_MAJOR;
	disk->first_minor	= i * max_part;
	disk->fops		= &brdx_fops;
	disk->private_data	= brdx;
	disk->flags		= GENHD_FL_EXT_DEVT;
	sprintf(disk->disk_name, "ram%d", i);
	set_capacity(disk, rd_size * 2);
	brdx->brdx_queue->backing_dev_info->capabilities |= BDI_CAP_SYNCHRONOUS_IO;

	/* Tell the block layer that this is not a rotational device */
	blk_queue_flag_set(QUEUE_FLAG_NONROT, brdx->brdx_queue);
	blk_queue_flag_clear(QUEUE_FLAG_ADD_RANDOM, brdx->brdx_queue);

	return brdx;

out_free_queue:
	blk_cleanup_queue(brdx->brdx_queue);
out_free_dev:
	kfree(brdx);
out:
	return NULL;
}

static void brdx_free(struct brdx_device *brdx)
{
	put_disk(brdx->brdx_disk);
	blk_cleanup_queue(brdx->brdx_queue);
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
	struct brdx_device *brdx;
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

	brdx_check_and_reset_par();

	if (__register_blkdev(RAMDISK_MAJOR, "ramdisk", brdx_probe)) {
		err = -EIO;
		goto out_free;
	}

	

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

