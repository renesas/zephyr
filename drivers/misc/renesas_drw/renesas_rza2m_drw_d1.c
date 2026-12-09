/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#include <string.h>
#include <dave_base.h>
#include <dave_driver.h>
/* Keep the SDK BIT macro out of the Zephyr port. */
#undef BIT
#include <zephyr/cache.h>
#include <zephyr/drivers/misc/renesas_rza2m_drw.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/barrier.h>
#include <zephyr/sys/mem_blocks.h>
#include <zephyr/sys/slist.h>
#include "renesas_rza2m_drw_d1.h"

LOG_MODULE_REGISTER(renesas_rza2m_drw_d1, CONFIG_LOG_DEFAULT_LEVEL);

/* RZ/A2M UM 43.2.3/5 and 43.7.2; register indices are byte offsets / 4. */
#define D1_STATUS        0
#define D1_HWREVISION    1
#define D1_PERFCOUNT1    51
#define D1_PERFCOUNT2    52
#define D1_IRQCTL        48U
#define D1_ORIGIN        32
#define D1_TEXORIGIN     47U
#define D1_DLISTSTART    50U
#define D1_CACHECTL      49U
#define D1_CONTROL       0
#define D1_CONTROL2      1
#define D1_L1START       4
#define D1_L2BAND        23
#define D1_COLOR1        25
#define D1_COLOR2        26
#define D1_PATTERN       29
#define D1_LUSTART       36
#define D1_LVYXADDF      43
#define D1_TEXPITCH      45
#define D1_PERFTRIGGER   53
#define D1_TEXCLADDR     55
#define D1_COLKEY        58
#define D1_CACHE_ENABLE  (BIT(0) | BIT(2))
#define D1_CACHE_FLUSH   BIT(1)
#define D1_BUSY          GENMASK(3, 0)
#define D1_ENUMIRQ       BIT(4)
#define D1_DLISTIRQ      BIT(5)
#define D1_BUS_ERROR     (BIT(6) | GENMASK(10, 8))
#define D1_IRQ_ENABLE    (BIT(1) | BIT(4))
#define D1_IRQ_ENUM_EN   BIT(0)
#define D1_IRQ_CLEAR     (BIT(2) | BIT(3) | BIT(5))
#define D1_MEM_ALIGNMENT 32U

#define D1_MEM_BLOCK_COUNT (CONFIG_RENESAS_RZA2M_DRW_D1_POOL_SIZE / D1_MEM_ALIGNMENT)

BUILD_ASSERT(CONFIG_DCACHE_LINE_SIZE == D1_MEM_ALIGNMENT);
BUILD_ASSERT(sizeof(long) == sizeof(uint32_t), "D1 requires the 32-bit ARM ABI");
BUILD_ASSERT(sizeof(uintptr_t) == sizeof(uint32_t), "D1 requires 32-bit addresses");

struct d1_block {
	sys_snode_t node;
	uint32_t size;
	uint32_t gpu_size;
	bool gpu_owned;
} __aligned(D1_MEM_ALIGNMENT);

static struct {
	const struct device *dev;
	uintptr_t base;
	void (*irq_control)(bool enable);
	struct k_sem event;
	atomic_t pending;
	atomic_t seen;
	atomic_t fault;
	bool open;
	k_tid_t owner;
	uint32_t cachectl;
} port;

K_MUTEX_DEFINE(rza2m_drw_d1_lock);
/* D1 allocations use complete 32-byte blocks from cacheable SRAM. */
uint8_t rza2m_drw_d1_pool[ROUND_UP(CONFIG_RENESAS_RZA2M_DRW_D1_POOL_SIZE, CONFIG_MMU_PAGE_SIZE)]
	__aligned(CONFIG_MMU_PAGE_SIZE);

SYS_MEM_BLOCKS_DEFINE_STATIC_WITH_EXT_BUF(rza2m_drw_d1_mem, D1_MEM_ALIGNMENT, D1_MEM_BLOCK_COUNT,
					  rza2m_drw_d1_pool);
static sys_slist_t blocks = SYS_SLIST_STATIC_INIT(&blocks);

static uint32_t d1_status(void)
{
	return sys_read32(port.base + D1_STATUS * sizeof(uint32_t));
}

static void d1_reg_write(uint32_t index, uint32_t value)
{
	sys_write32(value, port.base + index * sizeof(uint32_t));
}

static bool d1_valid(d1_device *handle)
{
	return handle == &port && port.open && port.owner == k_current_get() &&
	       atomic_get(&port.fault) == 0;
}

static bool d1_idle(void)
{
	return atomic_get(&port.pending) == 0 && atomic_get(&port.fault) == 0 &&
	       (port.dev == NULL || (d1_status() & (D1_BUSY | D1_BUS_ERROR)) == 0U);
}

/* Caller holds the mutex; subtraction avoids overflowing end pointers. */
static struct d1_block *d1_find(const void *ptr, uint32_t size)
{
	struct d1_block *block;
	uintptr_t addr = (uintptr_t)ptr;

	SYS_SLIST_FOR_EACH_CONTAINER(&blocks, block, node) {
		uintptr_t start = (uintptr_t)(block + 1);

		if (addr >= start && addr - start < block->size &&
		    size <= block->size - (addr - start)) {
			return block;
		}
	}
	return NULL;
}

/* The padded payload owns both boundary lines, including for interior pointers. */
static bool d1_transfer(struct d1_block *block, bool to_gpu)
{
	if (block->gpu_owned != to_gpu) {
		void *ptr = block + 1;
		size_t len = ROUND_UP(block->gpu_size, D1_MEM_ALIGNMENT);
		int ret = to_gpu ? sys_cache_data_flush_and_invd_range(ptr, len)
				 : sys_cache_data_invd_range(ptr, len);

		if (ret != 0) {
			atomic_set(&port.fault, 1);
			return false;
		}
		barrier_dsync_fence_full();
		block->gpu_owned = to_gpu;
	}
	if (!to_gpu) {
		block->gpu_size = block->size;
	}
	return true;
}

static bool d1_clean(const void *ptr, size_t size)
{
	if (size > 0U && sys_cache_data_flush_range((void *)ptr, size) != 0) {
		atomic_set(&port.fault, 1);
		return false;
	}
	barrier_dsync_fence_full();
	return true;
}

static uint32_t d1_irq_enable_mask(void)
{
	return atomic_get(&port.pending) == d1_irq_enum ? BIT(4) | D1_IRQ_ENUM_EN : D1_IRQ_ENABLE;
}

static void d1_mask_fault(uint32_t status)
{
	port.irq_control(false);
	/* UM 43.7.2 forbids direct register writes while the list reader is active. */
	if ((status & BIT(3)) == 0U) {
		d1_reg_write(D1_IRQCTL, D1_IRQ_CLEAR);
	}
}

int rza2m_drw_d1_init(const struct device *dev, uintptr_t base, void (*irq_control)(bool enable))
{
	uintptr_t start = (uintptr_t)rza2m_drw_d1_pool;
	uintptr_t end = start + CONFIG_RENESAS_RZA2M_DRW_D1_POOL_SIZE - 1U;
	int ret;

	if (dev == NULL || base == 0U || irq_control == NULL || end < start) {
		return -EINVAL;
	}
#ifdef CONFIG_MMU
	/* The current D1 UMA contract accepts only identity-mapped SRAM. */
	for (uintptr_t addr = ROUND_DOWN(start, CONFIG_MMU_PAGE_SIZE); addr <= end;
	     addr += CONFIG_MMU_PAGE_SIZE) {
		uintptr_t phys;

		ret = arch_page_phys_get((void *)addr, &phys);
		if (ret != 0 || phys != addr) {
			return -ENOTSUP;
		}
	}
#endif
	ret = k_sem_init(&port.event, 0, 1);
	if (ret != 0) {
		return ret;
	}
	port.dev = dev;
	port.base = base;
	port.irq_control = irq_control;
	return 0;
}

d1_device *d1_opendevice(long flags)
{
	d1_device *handle = NULL;

	k_mutex_lock(&rza2m_drw_d1_lock, K_FOREVER);
	if (flags == 0 && port.dev != NULL && device_is_ready(port.dev) && !port.open &&
	    d1_idle()) {
		k_sem_reset(&port.event);
		atomic_clear(&port.seen);
		port.cachectl = 0U;
		d1_reg_write(D1_CACHECTL, 0U);
		d1_reg_write(D1_IRQCTL, D1_IRQ_CLEAR | D1_IRQ_ENABLE);
		port.open = true;
		port.owner = k_current_get();
		port.irq_control(true);
		handle = &port;
	}
	k_mutex_unlock(&rza2m_drw_d1_lock);
	return handle;
}

int d1_closedevice(d1_device *handle)
{
	int ret = 0;

	k_mutex_lock(&rza2m_drw_d1_lock, K_FOREVER);
	if (d1_valid(handle) && d1_idle()) {
		port.irq_control(false);
		d1_reg_write(D1_IRQCTL, D1_IRQ_CLEAR);
		port.open = false;
		port.owner = NULL;
		ret = 1;
	}
	k_mutex_unlock(&rza2m_drw_d1_lock);
	return ret;
}

int d1_devicesupported(d1_device *handle, int deviceid)
{
	int ret;

	k_mutex_lock(&rza2m_drw_d1_lock, K_FOREVER);
	/* The engine accepts direct display lists. */
	ret = d1_valid(handle) && deviceid == D1_DAVE2D;
	k_mutex_unlock(&rza2m_drw_d1_lock);
	return ret;
}

long d1_getregister(d1_device *handle, int deviceid, int index)
{
	long ret = 0;

	k_mutex_lock(&rza2m_drw_d1_lock, K_FOREVER);
	/* Read aliases STATUS/HWREVISION share offsets with CONTROL/CONTROL2 (UM 43.2). */
	if (handle == &port && port.open && deviceid == D1_DAVE2D &&
	    (index == D1_STATUS || index == D1_HWREVISION || index == D1_PERFCOUNT1 ||
	     index == D1_PERFCOUNT2)) {
		ret = (long)(int32_t)sys_read32(port.base + (uint32_t)index * sizeof(uint32_t));
	}
	k_mutex_unlock(&rza2m_drw_d1_lock);
	return ret;
}

static bool d1_writable(int index)
{
	/* RZ/A2M UM Table 43.11: register indices are byte offsets / 4. */
	return index == D1_CONTROL || index == D1_CONTROL2 ||
	       (index >= D1_L1START && index <= D1_L2BAND) || index == D1_COLOR1 ||
	       index == D1_COLOR2 || (index >= D1_PATTERN && index <= D1_ORIGIN) ||
	       (index >= D1_LUSTART && index <= D1_LVYXADDF) ||
	       (index >= D1_TEXPITCH && index <= D1_PERFTRIGGER) ||
	       (index >= D1_TEXCLADDR && index <= D1_COLKEY);
}

void d1_setregister(d1_device *handle, int deviceid, int index, long value)
{
	uint32_t val = (uint32_t)value;

	k_mutex_lock(&rza2m_drw_d1_lock, K_FOREVER);
	if (!d1_valid(handle) || deviceid != D1_DAVE2D) {
		goto out;
	}
	if (!d1_writable(index) || !d1_idle()) {
		atomic_set(&port.fault, 1);
		goto out;
	}
	if (index == D1_ORIGIN || index == D1_TEXORIGIN || index == D1_DLISTSTART) {
		/* List contents remain trusted vendor commands, not an untrusted DMA sandbox. */
		uint32_t bytes = index == D1_DLISTSTART ? sizeof(uint32_t) : 1U;

		struct d1_block *block = d1_find((void *)(uintptr_t)val, bytes);

		if (block == NULL ||
		    (index == D1_DLISTSTART && !IS_ALIGNED(val, sizeof(uint32_t)))) {
			atomic_set(&port.fault, 1);
			goto out;
		}
		if (index == D1_ORIGIN && !d1_transfer(block, true)) {
			goto out;
		}
		if (index == D1_TEXORIGIN && !block->gpu_owned &&
		    !d1_clean(block + 1, block->size)) {
			goto out;
		}
	}
	if (index == D1_CACHECTL) {
		port.cachectl = val & D1_CACHE_ENABLE;
	}
	unsigned int key = irq_lock();

	if (atomic_get(&port.fault) != 0) {
		irq_unlock(key);
		goto out;
	}
	if (index == D1_ORIGIN || index == D1_DLISTSTART) {
		k_sem_reset(&port.event);
		atomic_clear(&port.seen);
		atomic_set(&port.pending, index == D1_ORIGIN ? d1_irq_enum : d1_irq_dlist);
		d1_reg_write(D1_IRQCTL, D1_IRQ_CLEAR | d1_irq_enable_mask());
		barrier_dsync_fence_full();
	}
	if (index == D1_IRQCTL) {
		/* IRQ routing/completion belongs to this port, including bus-error delivery. */
		val = (val & D1_IRQ_CLEAR) | d1_irq_enable_mask();
	}
	d1_reg_write((uint32_t)index, val);
	barrier_dsync_fence_full();
	irq_unlock(key);
out:
	k_mutex_unlock(&rza2m_drw_d1_lock);
}

void rza2m_drw_d1_isr(const void *arg)
{
	uint32_t status = d1_status();
	int pending = atomic_get(&port.pending);

	ARG_UNUSED(arg);
	if ((status & (D1_BUS_ERROR | BIT(3))) != 0U) {
		atomic_set(&port.fault, 1);
	}
	if (atomic_get(&port.fault) != 0) {
		d1_mask_fault(status);
		k_sem_give(&port.event);
		return;
	}
	d1_reg_write(D1_IRQCTL, D1_IRQ_CLEAR | d1_irq_enable_mask());
	if ((pending == d1_irq_dlist && (status & D1_DLISTIRQ) != 0U) ||
	    (pending == d1_irq_enum && (status & D1_ENUMIRQ) != 0U)) {
		atomic_set(&port.seen, pending);
		k_sem_give(&port.event);
	}
}

int d1_queryirq(d1_device *handle, int irqmask, int timeout)
{
	int ret = 0;
	int pending;
	int32_t wait_ms;
	int64_t deadline;
	bool flushed = false;

	k_mutex_lock(&rza2m_drw_d1_lock, K_FOREVER);
	pending = atomic_get(&port.pending);
	if (!d1_valid(handle) || pending == 0 || (irqmask & pending) == 0 || timeout < -1) {
		goto out;
	}
	/* A library wait-forever request is bounded to retain fault ownership safely. */
	wait_ms = timeout < 0 ? CONFIG_RENESAS_RZA2M_DRW_D1_TIMEOUT_MS
			      : MIN(timeout, CONFIG_RENESAS_RZA2M_DRW_D1_TIMEOUT_MS);
	deadline = k_uptime_get() + wait_ms;
	while (true) {
		uint32_t status = d1_status();

		if ((status & D1_BUS_ERROR) != 0U || atomic_get(&port.fault) != 0) {
			atomic_set(&port.fault, 1);
			break;
		}
		if (pending == d1_irq_enum && atomic_get(&port.seen) == pending &&
		    (status & D1_BUSY) == BIT(2) && !flushed) {
			/* Register Mode has no display-list flush instruction to drain FX cache. */
			d1_reg_write(D1_CACHECTL, port.cachectl | D1_CACHE_FLUSH);
			barrier_dsync_fence_full();
			flushed = true;
		}
		if (atomic_get(&port.seen) == pending && (status & D1_BUSY) == 0U) {
			barrier_dsync_fence_full();
			atomic_clear(&port.pending);
			atomic_clear(&port.seen);
			ret = pending;
			break;
		}
		if (k_uptime_get() >= deadline) {
			if (timeout != d1_to_no_wait) {
				LOG_ERR("Completion timeout: STATUS=0x%08x; buffers retained",
					status);
				atomic_set(&port.fault, 1);
			}
			break;
		}
		/* Poll writeback after the IRQ as well; an IRQ alone is not SRAM visibility. */
		(void)k_sem_take(&port.event, K_MSEC(atomic_get(&port.seen) == pending
							     ? 1
							     : MAX(1, deadline - k_uptime_get())));
	}
	if (atomic_get(&port.fault) != 0) {
		ret = 0;
		d1_mask_fault(d1_status());
	}
out:
	k_mutex_unlock(&rza2m_drw_d1_lock);
	return ret;
}

static int d1_wait(void)
{
	int pending;
	int ret = 0;

	k_mutex_lock(&rza2m_drw_d1_lock, K_FOREVER);
	pending = atomic_get(&port.pending);
	if (!d1_valid(&port)) {
		if (port.open) {
			atomic_set(&port.fault, 1);
		}
		ret = -EIO;
	} else if (pending == 0 && !d1_idle()) {
		atomic_set(&port.fault, 1);
		d1_mask_fault(d1_status());
		ret = -EIO;
	}
	k_mutex_unlock(&rza2m_drw_d1_lock);
	if (ret == 0 && pending != 0) {
		ret = d1_queryirq(&port, pending, d1_to_wait_forever) == pending ? 0 : -EIO;
	}
	return ret;
}

void R_DRW_CheckThread(void)
{
	k_mutex_lock(&rza2m_drw_d1_lock, K_FOREVER);
	if (!d1_valid(&port)) {
		LOG_ERR("D/AVE2D access outside the owning thread");
		atomic_set(&port.fault, 1);
	}
	k_mutex_unlock(&rza2m_drw_d1_lock);
}

static bool d1_faulted(void)
{
	return atomic_get(&port.fault) != 0;
}

int_fast32_t R_DRW_ToPhysicalAddress(const volatile void *const ptr, uintptr_t *const physical)
{
	struct d1_block *block;
	int ret = -EINVAL;

	k_mutex_lock(&rza2m_drw_d1_lock, K_FOREVER);
	block = d1_find((const void *)ptr, 1U);
	/* The SDK translates texture addresses while encoding blits. */

	if (physical != NULL && d1_valid(&port) && block != NULL &&
	    (block->gpu_owned || d1_clean(block + 1, block->size))) {
		/* Pool identity mapping is checked at initialization. */
		*physical = (uintptr_t)ptr;
		ret = 0;
	}
	k_mutex_unlock(&rza2m_drw_d1_lock);
	return ret;
}

void *d1_allocmem(unsigned int size)
{
	struct d1_block *block = NULL;

	k_mutex_lock(&rza2m_drw_d1_lock, K_FOREVER);
	if (size > 0U && size <= D1_MEM_BLOCK_COUNT * D1_MEM_ALIGNMENT - sizeof(*block) &&
	    d1_idle()) {
		size_t count = DIV_ROUND_UP(sizeof(*block) + size, D1_MEM_ALIGNMENT);
		void *mem;

		if (sys_mem_blocks_alloc_contiguous(&rza2m_drw_d1_mem, count, &mem) == 0) {
			block = mem;
			block->size = size;
			block->gpu_size = size;
			block->gpu_owned = false;
			sys_slist_append(&blocks, &block->node);
		}
	}
	k_mutex_unlock(&rza2m_drw_d1_lock);
	return block == NULL ? NULL : block + 1;
}

void d1_freemem(void *ptr)
{
	struct d1_block *block;

	k_mutex_lock(&rza2m_drw_d1_lock, K_FOREVER);
	block = d1_find(ptr, 1U);
	if (block != NULL && ptr == block + 1 && d1_idle()) {
		size_t count = DIV_ROUND_UP(sizeof(*block) + block->size, D1_MEM_ALIGNMENT);

		if (sys_mem_blocks_free_contiguous(&rza2m_drw_d1_mem, block, count) == 0) {
			(void)sys_slist_find_and_remove(&blocks, &block->node);
		} else {
			atomic_set(&port.fault, 1);
		}
	}
	k_mutex_unlock(&rza2m_drw_d1_lock);
}

unsigned int d1_memsize(void *ptr)
{
	struct d1_block *block;
	unsigned int size = 0U;

	k_mutex_lock(&rza2m_drw_d1_lock, K_FOREVER);
	block = d1_find(ptr, 1U);
	if (block != NULL && ptr == block + 1) {
		size = block->size;
	}
	k_mutex_unlock(&rza2m_drw_d1_lock);
	return size;
}

void *d1_allocvidmem(d1_device *handle, int memtype, unsigned int size)
{
	bool valid;

	ARG_UNUSED(memtype);
	k_mutex_lock(&rza2m_drw_d1_lock, K_FOREVER);
	valid = d1_valid(handle);
	k_mutex_unlock(&rza2m_drw_d1_lock);
	return valid ? d1_allocmem(size) : NULL;
}

void d1_freevidmem(d1_device *handle, int memtype, void *ptr)
{
	ARG_UNUSED(memtype);
	if (handle == &port) {
		d1_freemem(ptr);
	}
}

int d1_queryarchitecture(d1_device *handle)
{
	int ret;

	k_mutex_lock(&rza2m_drw_d1_lock, K_FOREVER);
	/* No full-UMA claim: external cached objects are not supported. */
	ret = d1_valid(handle) ? d1_ma_unified : 0;
	k_mutex_unlock(&rza2m_drw_d1_lock);
	return ret;
}

static void *d1_map(d1_device *handle, void *ptr, bool to_gpu)
{
	struct d1_block *block;
	void *ret = NULL;

	k_mutex_lock(&rza2m_drw_d1_lock, K_FOREVER);
	block = d1_find(ptr, 1U);
	if (d1_valid(handle) && d1_idle() && block != NULL && d1_transfer(block, to_gpu)) {
		ret = ptr;
	}
	k_mutex_unlock(&rza2m_drw_d1_lock);
	return ret;
}

void *d1_maptovidmem(d1_device *handle, void *ptr)
{
	return d1_map(handle, ptr, true);
}

void *d1_mapfromvidmem(d1_device *handle, void *ptr)
{
	return d1_map(handle, ptr, false);
}

void *d1_mapvidmem(d1_device *handle, void *ptr, int flags)
{
	ARG_UNUSED(flags);
	return d1_map(handle, ptr, false);
}

int d1_unmapvidmem(d1_device *handle, void *ptr)
{
	return d1_map(handle, ptr, true) != NULL;
}

bool rza2m_drw_d1_unmap_target(void *ptr, uint32_t size)
{
	struct d1_block *block;
	bool transferred = false;

	k_mutex_lock(&rza2m_drw_d1_lock, K_FOREVER);
	block = d1_find(ptr, 1U);
	if (d1_valid(&port) && d1_idle() && block != NULL && ptr == block + 1 &&
	    !block->gpu_owned && size > 0U && size <= block->size) {
		block->gpu_size = size;
		transferred = d1_transfer(block, true);
		if (!transferred) {
			block->gpu_size = block->size;
		}
	}
	k_mutex_unlock(&rza2m_drw_d1_lock);
	return transferred;
}

static int d1_copy(d1_device *handle, void *dst, const void *src, unsigned int size, bool to_gpu)
{
	struct d1_block *source;
	struct d1_block *target;
	int ret = 0;

	k_mutex_lock(&rza2m_drw_d1_lock, K_FOREVER);
	source = d1_find(src, size);
	target = d1_find(dst, size);
	if (d1_valid(handle) && d1_idle() && src != NULL && dst != NULL &&
	    (to_gpu ? target != NULL : source != NULL) &&
	    (source == NULL || d1_transfer(source, false)) &&
	    (target == NULL || d1_transfer(target, false))) {
		barrier_dsync_fence_full();
		memmove(dst, src, size);
		ret = !to_gpu || d1_clean(dst, size);
	}
	k_mutex_unlock(&rza2m_drw_d1_lock);
	return ret;
}

int d1_copytovidmem(d1_device *handle, void *dst, const void *src, unsigned int size, int flags)
{
	ARG_UNUSED(flags);
	return d1_copy(handle, dst, src, size, true);
}

int d1_copyfromvidmem(d1_device *handle, void *dst, const void *src, unsigned int size, int flags)
{
	ARG_UNUSED(flags);
	return d1_copy(handle, dst, src, size, false);
}

int d1_cacheflush(d1_device *handle, int memtype)
{
	int ret;

	ARG_UNUSED(memtype);
	k_mutex_lock(&rza2m_drw_d1_lock, K_FOREVER);
	ret = d1_valid(handle) && d1_idle();
	if (ret != 0) {
		struct d1_block *block;

		SYS_SLIST_FOR_EACH_CONTAINER(&blocks, block, node) {
			if (!block->gpu_owned && !d1_clean(block + 1, block->size)) {
				ret = 0;
				break;
			}
		}
	}
	barrier_dsync_fence_full();
	k_mutex_unlock(&rza2m_drw_d1_lock);
	return ret;
}

int d1_cacheblockflush(d1_device *handle, int memtype, const void *ptr, unsigned int size)
{
	int ret = 0;

	ARG_UNUSED(memtype);
	k_mutex_lock(&rza2m_drw_d1_lock, K_FOREVER);
	if (d1_valid(handle) && d1_idle()) {
		if (d1_find(ptr, size) != NULL) {
			ret = d1_clean(ptr, size);
		} else {
			/* No L1-only cache operation may pretend to cover an unknown L2 mapping. */
			LOG_ERR("Cached/external buffers are not supported by this D1 port");
			atomic_set(&port.fault, 1);
		}
	}
	k_mutex_unlock(&rza2m_drw_d1_lock);
	return ret;
}

BUILD_ASSERT(D2_VERSION_MAJOR == 3 && D2_VERSION_MINOR == 17,
	     "The adapter requires the D/AVE2D 3.17 public headers");

/* Wrap SDK polling loops without modifying the vendor archive. */
void __wrap_d2hw_finish(const d2_device *handle)
{
	ARG_UNUSED(handle);
	(void)d1_wait();
}

void __wrap_d2hw_wait(d1_device *handle)
{
	ARG_UNUSED(handle);
	(void)d1_wait();
}

d2_s32 __real_d2_flushframe(d2_device *handle);
d2_s32 __real_d2_geterror(const d2_device *handle);
const d2_char *__real_d2_geterrorstring(const d2_device *handle);

d2_s32 __wrap_d2_flushframe(d2_device *handle)
{
	d2_s32 ret = __real_d2_flushframe(handle);

	return ret == D2_OK && d1_faulted() ? D2_DEVICEBUSY : ret;
}

d2_s32 __wrap_d2_geterror(const d2_device *handle)
{
	d2_s32 ret = __real_d2_geterror(handle);

	return ret == D2_OK && d1_faulted() ? D2_DEVICEBUSY : ret;
}

const d2_char *__wrap_d2_geterrorstring(const d2_device *handle)
{
	if (handle != NULL && __real_d2_geterror(handle) == D2_OK && d1_faulted()) {
		return d2_translateerror(D2_DEVICEBUSY);
	}
	return __real_d2_geterrorstring(handle);
}
