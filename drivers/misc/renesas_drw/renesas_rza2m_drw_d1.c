/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#include <string.h>
#include <dave_base.h>
/* Keep the SDK BIT macro out of the Zephyr port. */
#undef BIT
#include <zephyr/cache.h>
#include <zephyr/drivers/misc/renesas_rza2m_drw.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/mem_blocks.h>
#include "renesas_rza2m_drw_d1.h"

/* RZ/A2M UM 43.2.3/5; register indices are byte offsets / 4. */
#define D1_STATUS     0U
#define D1_IRQCTL     48U
#define D1_DLISTSTART 50U

#define D1_STATUS_DLISTIRQ    BIT(5)
#define D1_IRQCTL_DLIST_EN    BIT(1)
#define D1_IRQCTL_CLEAR_ALL   (BIT(2) | BIT(3) | BIT(5))
#define D1_IRQCTL_DLIST_START (D1_IRQCTL_CLEAR_ALL | D1_IRQCTL_DLIST_EN)

#define D1_MEM_ALIGNMENT   32U
#define D1_MEM_BLOCK_COUNT (CONFIG_RENESAS_RZA2M_DRW_D1_POOL_SIZE / D1_MEM_ALIGNMENT)
#define D1_POOL_SIZE       (D1_MEM_BLOCK_COUNT * D1_MEM_ALIGNMENT)

BUILD_ASSERT(CONFIG_DCACHE_LINE_SIZE == D1_MEM_ALIGNMENT);

struct d1_block {
	uint32_t size;
	uint32_t gpu_size;
	bool gpu_owned;
	/* Memory returned to the caller; starts at the next 32-byte block. */
	uint8_t mem[] __aligned(D1_MEM_ALIGNMENT);
};

static struct {
	uintptr_t base;
	void (*irq_control)(bool enable);
	/* Next entry of a zero-terminated list of display list addresses. */
	const uint32_t *volatile dlist_next;
	long dlist_indirect;
} port;

static K_SEM_DEFINE(d1_dlist_sem, 0, 1);

/* D1 allocations use complete 32-byte blocks from cacheable SRAM. */
uint8_t rza2m_drw_d1_pool[ROUND_UP(CONFIG_RENESAS_RZA2M_DRW_D1_POOL_SIZE, CONFIG_MMU_PAGE_SIZE)]
	__aligned(CONFIG_MMU_PAGE_SIZE);

SYS_MEM_BLOCKS_DEFINE_STATIC_WITH_EXT_BUF(rza2m_drw_d1_mem, D1_MEM_ALIGNMENT, D1_MEM_BLOCK_COUNT,
					  rza2m_drw_d1_pool);

/*
 * Helper functions
 */

static inline void d1_reg_write(uint32_t index, uint32_t value)
{
	sys_write32(value, port.base + index * sizeof(uint32_t));
}

static inline uint32_t d1_reg_read(uint32_t index)
{
	return sys_read32(port.base + index * sizeof(uint32_t));
}

/* Only pointers returned by d1_allocmem() carry a header. */
static struct d1_block *d1_block_get(const void *ptr)
{
	uintptr_t addr = (uintptr_t)ptr;
	uintptr_t start = (uintptr_t)rza2m_drw_d1_pool + sizeof(struct d1_block);

	if (addr < start || addr - start >= D1_POOL_SIZE - sizeof(struct d1_block) ||
	    !IS_ALIGNED(addr, D1_MEM_ALIGNMENT)) {
		return NULL;
	}

	return CONTAINER_OF(ptr, struct d1_block, mem);
}

static inline void d1_clean(const void *ptr, size_t size)
{
	(void)sys_cache_data_flush_range((void *)ptr, size);
}

/* Hand a block to the engine or back to the CPU; the payload owns both boundary lines. */
static void d1_transfer(struct d1_block *block, bool to_gpu)
{
	if (block->gpu_owned != to_gpu) {
		void *ptr = block->mem;
		size_t len = ROUND_UP(block->gpu_size, D1_MEM_ALIGNMENT);

		if (to_gpu) {
			(void)sys_cache_data_flush_and_invd_range(ptr, len);
		} else {
			(void)sys_cache_data_invd_range(ptr, len);
		}
	}
	block->gpu_owned = to_gpu;
	if (!to_gpu) {
		block->gpu_size = block->size;
	}
}

static void *d1_map(void *ptr, bool to_gpu)
{
	struct d1_block *block = d1_block_get(ptr);

	if (block == NULL) {
		return NULL;
	}

	d1_transfer(block, to_gpu);

	return ptr;
}

/*
 * Interface to the DRW driver and LVGL
 */

int rza2m_drw_d1_init(uintptr_t base, void (*irq_control)(bool enable))
{
	if (base == 0U || irq_control == NULL) {
		return -EINVAL;
	}
	port.base = base;
	port.irq_control = irq_control;

	return 0;
}

void rza2m_drw_d1_isr(const void *arg __unused)
{
	uint32_t status = d1_reg_read(D1_STATUS);

	d1_reg_write(D1_IRQCTL, D1_IRQCTL_DLIST_START);

	if ((status & D1_STATUS_DLISTIRQ) == 0U) {
		return;
	}

	if (port.dlist_indirect != 0 && port.dlist_next != NULL && *port.dlist_next != 0U) {
		/* Chain the next display list without waking the waiting thread. */
		d1_reg_write(D1_DLISTSTART, *port.dlist_next);
		port.dlist_next++;
	} else {
		k_sem_give(&d1_dlist_sem);
	}
}

bool rza2m_drw_d1_unmap_target(void *ptr, uint32_t size)
{
	struct d1_block *block = d1_block_get(ptr);

	if (block == NULL || block->gpu_owned || size == 0U || size > block->size) {
		return false;
	}
	block->gpu_size = size;
	d1_transfer(block, true);

	return true;
}

/*
 * dave_base.h
 * D1 porting layer: device, registers and interrupt
 */

d1_device *d1_opendevice(long flags __unused)
{
	if (port.base == 0U) {
		return NULL;
	}
	k_sem_reset(&d1_dlist_sem);
	port.dlist_indirect = 0;
	port.dlist_next = NULL;
	d1_reg_write(D1_IRQCTL, D1_IRQCTL_DLIST_START);
	port.irq_control(true);

	return &port;
}

int d1_closedevice(d1_device *handle __unused)
{
	port.irq_control(false);
	d1_reg_write(D1_IRQCTL, D1_IRQCTL_CLEAR_ALL);

	return 1;
}

int d1_devicesupported(d1_device *handle __unused, int deviceid)
{
	return deviceid == D1_DAVE2D || (IS_ENABLED(CONFIG_RENESAS_RZA2M_DRW_D1_DLIST_INDIRECT) &&
					 deviceid == D1_DLISTINDIRECT);
}

long d1_getregister(d1_device *handle __unused, int deviceid, int index)
{
	switch (deviceid) {
	case D1_DAVE2D:
		return (long)(int32_t)d1_reg_read((uint32_t)index);
	case D1_DLISTINDIRECT:
		return port.dlist_indirect;
	default:
		return 0;
	}
}

void d1_setregister(d1_device *handle __unused, int deviceid, int index, long value)
{
	switch (deviceid) {
	case D1_DAVE2D:
		if (index == D1_DLISTSTART && port.dlist_indirect != 0) {
			/* value points to the list; the ISR starts the remaining entries. */
			const uint32_t *list = (const uint32_t *)(uintptr_t)value;

			port.dlist_next = list + 1;
			d1_reg_write(D1_DLISTSTART, list[0]);
		} else {
			d1_reg_write((uint32_t)index, (uint32_t)value);
		}
		break;
	case D1_DLISTINDIRECT:
		port.dlist_indirect =
			IS_ENABLED(CONFIG_RENESAS_RZA2M_DRW_D1_DLIST_INDIRECT) ? value : 0;
		break;
	default:
		break;
	}
}

int d1_queryirq(d1_device *handle __unused, int irqmask, int timeout)
{
	k_timeout_t wait = timeout == d1_to_wait_forever ? K_FOREVER : K_MSEC(timeout);

	if ((irqmask & d1_irq_dlist) == 0) {
		return 0;
	}

	return k_sem_take(&d1_dlist_sem, wait) == 0 ? d1_irq_dlist : 0;
}

/*
 * dave_base.h
 * D1 porting layer: memory allocation
 */

void *d1_allocmem(unsigned int size)
{
	struct d1_block *block;
	size_t count = DIV_ROUND_UP(sizeof(struct d1_block) + (size_t)size, D1_MEM_ALIGNMENT);

	if (size == 0U || size > D1_POOL_SIZE ||
	    sys_mem_blocks_alloc_contiguous(&rza2m_drw_d1_mem, count, (void **)&block) != 0) {
		return NULL;
	}
	block->size = size;
	block->gpu_size = size;
	block->gpu_owned = false;

	return block->mem;
}

void d1_freemem(void *ptr)
{
	struct d1_block *block;
	size_t count;

	if (ptr == NULL) {
		return;
	}
	block = CONTAINER_OF(ptr, struct d1_block, mem);
	count = DIV_ROUND_UP(sizeof(*block) + block->size, D1_MEM_ALIGNMENT);

	(void)sys_mem_blocks_free_contiguous(&rza2m_drw_d1_mem, block, count);
}

unsigned int d1_memsize(void *ptr)
{
	struct d1_block *block = d1_block_get(ptr);

	return block == NULL ? 0U : block->size;
}

void *d1_allocvidmem(d1_device *handle __unused, int memtype __unused, unsigned int size)
{
	return d1_allocmem(size);
}

void d1_freevidmem(d1_device *handle __unused, int memtype __unused, void *ptr)
{
	d1_freemem(ptr);
}

/*
 * dave_base.h
 * D1 porting layer: buffer ownership, copy and cache maintenance
 */

int d1_queryarchitecture(d1_device *handle __unused)
{
	return d1_ma_unified;
}

void *d1_maptovidmem(d1_device *handle __unused, void *ptr)
{
	return d1_map(ptr, true);
}

void *d1_mapfromvidmem(d1_device *handle __unused, void *ptr)
{
	return d1_map(ptr, false);
}

void *d1_mapvidmem(d1_device *handle __unused, void *ptr, int flags __unused)
{
	return d1_map(ptr, false);
}

int d1_unmapvidmem(d1_device *handle __unused, void *ptr)
{
	return d1_map(ptr, true) != NULL;
}

int d1_copytovidmem(d1_device *handle __unused, void *dst, const void *src, unsigned int size,
		    int flags __unused)
{
	memcpy(dst, src, size);
	d1_clean(dst, size);

	return 1;
}

int d1_copyfromvidmem(d1_device *handle __unused, void *dst, const void *src, unsigned int size,
		      int flags __unused)
{
	(void)sys_cache_data_flush_and_invd_range((void *)src, size);
	memcpy(dst, src, size);

	return 1;
}

int d1_cacheflush(d1_device *handle __unused, int memtype __unused)
{
	/* Engine-owned blocks hold no dirty lines, so cleaning the whole pool is safe. */
	d1_clean(rza2m_drw_d1_pool, D1_POOL_SIZE);

	return 1;
}

int d1_cacheblockflush(d1_device *handle __unused, int memtype __unused, const void *ptr,
		       unsigned int size)
{
	d1_clean(ptr, size);

	return 1;
}

/*
 * Hooks called by the D/AVE 2D library to platform
 */

void R_DRW_CheckThread(void)
{
}

int_fast32_t R_DRW_ToPhysicalAddress(const volatile void *const ptr, uintptr_t *const physical)
{
	struct d1_block *block = d1_block_get((const void *)ptr);

	/* The SDK translates texture addresses here; write back CPU-written textures. */
	if (block != NULL && !block->gpu_owned) {
		/* Stay in the pool, as a pointer into a block has no valid header. */
		size_t max = (uintptr_t)rza2m_drw_d1_pool + D1_POOL_SIZE - (uintptr_t)ptr;

		d1_clean(block->mem, MIN(block->size, max));
	}
	/* The pool and SRAM are flat-mapped by the SoC MMU table. */
	*physical = (uintptr_t)ptr;

	return 0;
}
