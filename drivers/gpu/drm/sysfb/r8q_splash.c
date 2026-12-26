// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung Galaxy S20 FE boot framebuffer handoff.
 *
 * The DPU is still scanning the boot buffer when MSM evicts simpledrm.
 * Wait for command-mode transfers of native frames before returning RAM.
 */

#include <linux/memblock.h>
#include <linux/mm.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/sizes.h>
#include <linux/workqueue.h>

#include <asm/cacheflush.h>

#include <drm/drm_r8q_splash.h>

#include "drm_sysfb_helper.h"

/* Never include the adjacent DFPS firmware data at 0x9e300000. */
#define SPLASH_BASE	0x9c000000UL
#define SPLASH_SIZE	(35 * SZ_1M)

enum splash_state {
	SPLASH_BOOT,
	SPLASH_DETACHED,
	SPLASH_FIRST_FRAME,
	SPLASH_RETIRED,
};

static atomic_t splash_state = ATOMIC_INIT(SPLASH_BOOT);

static bool splash_exclusive(struct device_node *np, const struct resource *mem)
{
	struct device_node *pool __free(device_node) = of_parse_phandle(np, "memory-region", 0);
	struct resource other;

	if (!pool || !pool->parent || of_property_present(pool, "no-map") ||
	    of_property_present(pool, "compatible") || of_property_present(pool, "reusable"))
		return false;

	/* An overlapping firmware or dump area cannot be returned to the buddy. */
	for_each_available_child_of_node_scoped(pool->parent, node) {
		if (node == pool)
			continue;

		for (int i = 0; !of_address_to_resource(node, i, &other); i++)
			if (resource_overlaps(mem, &other))
				return false;
	}

	return true;
}

static bool splash_reserved(bool releasing)
{
	unsigned long addr;

	for (addr = SPLASH_BASE; addr < SPLASH_BASE + SPLASH_SIZE; addr += PAGE_SIZE) {
		struct page *page;

		if (!pfn_is_map_memory(PHYS_PFN(addr)) || !memblock_is_reserved(addr))
			return false;

		page = phys_to_page(addr);
		if (!PageReserved(page) || PageCompound(page) ||
		    (releasing && page_count(page) != 1))
			return false;
	}

	return true;
}

/* The boot display fetches pixels outside the CPU cache coherency domain. */
static void splash_flush(struct drm_sysfb_device *sysfb, int y1, int y2)
{
	unsigned long base = (unsigned long)sysfb->fb_addr.vaddr;

	dcache_clean_poc(base + y1 * sysfb->fb_pitch, base + y2 * sysfb->fb_pitch);
}

int r8q_splash_prepare(struct drm_sysfb_device *sysfb, const struct resource *mem)
{
	struct device_node *np = sysfb->dev.dev->of_node;
	struct resource reg;

	if (!of_machine_is_compatible("samsung,r8q") || mem->start != SPLASH_BASE ||
	    resource_size(mem) != SPLASH_SIZE)
		return 0;

	/* Only the matching /chosen simple-framebuffer owns this reservation. */
	if (!np || np->parent != of_chosen || of_address_to_resource(np, 0, &reg) ||
	    reg.start != mem->start || reg.end != mem->end)
		return -EINVAL;

	if (atomic_read(&splash_state) != SPLASH_BOOT)
		return -EBUSY;

	/* Firmware may still exclude the framebuffer from the linear map. */
	if (!pfn_is_map_memory(PHYS_PFN(SPLASH_BASE)))
		return 0;

	if (!splash_reserved(false))
		return -EINVAL;

	if (!splash_exclusive(np, mem)) {
		pr_warn("r8q: splash reservation is not exclusive, keeping it reserved\n");
		atomic_set(&splash_state, SPLASH_RETIRED);
	}

	/* A write-combined alias of the normal linear map is not safe. */
	sysfb->flush_scanout = splash_flush;
	return 1;
}

void r8q_splash_detach(struct drm_sysfb_device *sysfb)
{
	/* drm_dev_unplug() has drained all in-flight CPU blits. */
	if (sysfb->flush_scanout == splash_flush)
		atomic_cmpxchg(&splash_state, SPLASH_BOOT, SPLASH_DETACHED);
}

static void splash_release(struct work_struct *work)
{
	void *base = phys_to_virt(SPLASH_BASE);

	/* Check the entire range before changing any page or reservation. */
	if (!splash_reserved(true)) {
		pr_warn("r8q: retaining splash memory after failed page checks\n");
		return;
	}

	free_reserved_area(base, base + SPLASH_SIZE, 0, "r8q splash");
}
static DECLARE_WORK(splash_work, splash_release);

void drm_r8q_splash_frame_done(void)
{
	int state = atomic_read(&splash_state);

	/*
	 * Ignore the first transfer in case its completion overlaps the
	 * firmware handoff. Only the next completed kickoff can queue work.
	 */
	if (state == SPLASH_DETACHED)
		atomic_cmpxchg(&splash_state, state, SPLASH_FIRST_FRAME);
	else if (state == SPLASH_FIRST_FRAME &&
		 atomic_cmpxchg(&splash_state, state, SPLASH_RETIRED) == state)
		schedule_work(&splash_work);
}
EXPORT_SYMBOL_GPL(drm_r8q_splash_frame_done);
