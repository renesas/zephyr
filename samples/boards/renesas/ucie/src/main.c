/*
 * Copyright (c) 2026 Renesas Electronics Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdbool.h>
#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/util.h>

#include <renesas_rcar_ucie.h>

#define UCIE_NODE DT_NODELABEL(ucie0)
#define UCIE_CH   ((e_ucie_ch_t)DT_PROP(UCIE_NODE, channel))

/* Local DRAM areas, from the board overlay */
#define MSG_RX_ADDR ((uintptr_t)DT_REG_ADDR(DT_NODELABEL(ucie_msg)))
#define MSG_TX_ADDR (MSG_RX_ADDR + 0x20U)
#define TX_ADDR     ((uintptr_t)DT_REG_ADDR(DT_NODELABEL(ucie_tx)))
#define TX_SIZE     ((uint32_t)DT_REG_SIZE(DT_NODELABEL(ucie_tx)))
#define RX_ADDR     ((uintptr_t)DT_REG_ADDR(DT_NODELABEL(ucie_rx)))
#define RX_SIZE     ((uint32_t)DT_REG_SIZE(DT_NODELABEL(ucie_rx)))

/*
 * Addresses in the DRAM of the partner die. The partner die uses the same
 * layout, so they have the same values as the local addresses.
 */
#define REMOTE_MSG_ADDR ((uint64_t)MSG_RX_ADDR)
#define REMOTE_RX_ADDR  ((uint64_t)RX_ADDR)

#define LINK_RETRIES   10
#define MSG_TIMEOUT_MS 3000
#define PATTERN_WORDS  8U

/*
 * Transfer-done message. After its data, each die writes this message to the
 * message area of the other die, so the other die knows where the data is
 * and that the transfer is complete.
 */
struct ucie_msg {
	/* Address of the data in the DRAM of the receiving die */
	uint64_t addr;
	/* Size of the data in bytes */
	uint32_t size;
	/* 1 when the data transfer is complete */
	uint32_t flag;
};

/*
 * Clear the received message and data before the UCIe driver brings the link
 * up.
 *
 * The DRAM can hold an old message and old data, so they must be cleared
 * before they are checked. The partner die can only write once the link is
 * up, and the driver brings the link up during its initialization, before
 * main(). Clearing them here, before any driver initialization, removes the
 * old content without risk of removing the new one.
 */
static int ucie_rx_clear(void)
{
	volatile struct ucie_msg *msg = (volatile struct ucie_msg *)MSG_RX_ADDR;
	volatile uint32_t *rx = (volatile uint32_t *)RX_ADDR;

	msg->addr = 0U;
	msg->size = 0U;
	msg->flag = 0U;

	for (uint32_t i = 0U; i < (RX_SIZE / sizeof(uint32_t)); i++) {
		rx[i] = 0U;
	}

	return 0;
}

SYS_INIT(ucie_rx_clear, PRE_KERNEL_1, 0);

/* Fill a buffer with the 8-word pattern, repeated */
static void pattern_fill(uintptr_t addr, const uint32_t *pattern, uint32_t size)
{
	volatile uint32_t *word = (volatile uint32_t *)addr;

	for (uint32_t i = 0U; i < (size / sizeof(uint32_t)); i++) {
		word[i] = pattern[i % PATTERN_WORDS];
	}
}

/* Check that a buffer holds the 8-word pattern, repeated */
static bool pattern_check(uintptr_t addr, const uint32_t *pattern, uint32_t size)
{
	volatile const uint32_t *word = (volatile const uint32_t *)addr;

	for (uint32_t i = 0U; i < (size / sizeof(uint32_t)); i++) {
		if (word[i] != pattern[i % PATTERN_WORDS]) {
			printk("Data mismatch at 0x%lx: 0x%08x, expected 0x%08x\n",
			       (unsigned long)(addr + (i * sizeof(uint32_t))), word[i],
			       pattern[i % PATTERN_WORDS]);
			return false;
		}
	}

	return true;
}

/*
 * Wait for the link. The driver brings the link up during its
 * initialization; when it is still down, run the bring-up again.
 */
static bool link_up_wait(const struct device *dev)
{
	bool link_up = false;
	int ret;

	ret = ucie_rcar_link_status_get(dev, &link_up);
	if (ret < 0) {
		printk("Link status error: %d\n", ret);
		return false;
	}

	for (int retry = 1; (retry <= LINK_RETRIES) && !link_up; retry++) {
		ret = ucie_rcar_link_retry(dev);
		printk("Link-up retry %d: %d\n", retry, ret);
		if (ret == 0) {
			link_up = true;
		}
	}

	return link_up;
}

/* Copy local memory to the DRAM of the partner die with HDMA write channel 0 */
static int hdma_write(const struct device *dev, uint64_t src, uint64_t dst, uint32_t size)
{
	const st_ucie_hdma_cfg_t cfg = {
		.ucie_ch = UCIE_CH,
		.hdma_ch = HDMA_CH0,
		.mSrcAddr = src,
		.mDestAddr = dst,
		.size = size,
		.rw = HDMA_WRITE,
	};
	int ret;

	ret = ucie_rcar_hdma_start(dev, &cfg);
	if (ret < 0) {
		return ret;
	}

	return ucie_rcar_hdma_wait(dev, &cfg);
}

/* Send the data to the partner die, then the transfer-done message */
static int data_send(const struct device *dev)
{
	/* Pattern sent by this die */
	static const uint32_t tx_pattern[PATTERN_WORDS] = {
		0x12345678U, 0xFEDCBA98U, 0xA5A5A5A5U, 0x5A5A5A5AU,
		0x11223344U, 0x55667788U, 0xAABBCCDDU, 0xEEEEFFFFU,
	};
	volatile struct ucie_msg *msg = (volatile struct ucie_msg *)MSG_TX_ADDR;
	int ret;

	pattern_fill(TX_ADDR, tx_pattern, TX_SIZE);

	ret = hdma_write(dev, TX_ADDR, REMOTE_RX_ADDR, TX_SIZE);
	if (ret < 0) {
		printk("HDMA write failed: %d\n", ret);
		return ret;
	}
	printk("HDMA write done: %u bytes\n", TX_SIZE);

	msg->addr = REMOTE_RX_ADDR;
	msg->size = TX_SIZE;
	msg->flag = 1U;

	ret = hdma_write(dev, MSG_TX_ADDR, REMOTE_MSG_ADDR, sizeof(struct ucie_msg));
	if (ret < 0) {
		printk("Message write failed: %d\n", ret);
		return ret;
	}

	return 0;
}

/* Wait for the message of the partner die, then check the data it wrote */
static bool data_check(void)
{
	/* Pattern sent by the partner die */
	static const uint32_t rx_pattern[PATTERN_WORDS] = {
		0x11111111U, 0x22222222U, 0x66666666U, 0x88888888U,
		0xBBBBBBBBU, 0xCCCCCCCCU, 0xEEEEEEEEU, 0x55555555U,
	};
	volatile struct ucie_msg *msg = (volatile struct ucie_msg *)MSG_RX_ADDR;
	int64_t end = k_uptime_get() + MSG_TIMEOUT_MS;
	uint64_t addr;
	uint32_t size;

	while ((msg->flag != 1U) && (k_uptime_get() < end)) {
		k_msleep(1);
	}

	if (msg->flag != 1U) {
		printk("No message from the partner die\n");
		return false;
	}

	addr = msg->addr;
	size = msg->size;

	/* The partner die writes the whole receive area */
	if ((addr != RX_ADDR) || (size != RX_SIZE)) {
		printk("Invalid message: 0x%llx, %u bytes\n", addr, size);
		return false;
	}

	if (!pattern_check(RX_ADDR, rx_pattern, RX_SIZE)) {
		return false;
	}
	printk("Data received: %u bytes\n", RX_SIZE);

	return true;
}

int main(void)
{
	const struct device *dev = DEVICE_DT_GET(UCIE_NODE);

	if (!device_is_ready(dev)) {
		printk("UCIe device not ready\n");
		printk("Data exchange failed\n");
		return 0;
	}

	if (!link_up_wait(dev)) {
		printk("UCIe link is down\n");
		printk("Data exchange failed\n");
		return 0;
	}
	printk("UCIe link is up\n");

	if (data_send(dev) != 0) {
		printk("Data exchange failed\n");
		return 0;
	}

	if (!data_check()) {
		printk("Data exchange failed\n");
		return 0;
	}

	printk("Data exchange passed\n");

	return 0;
}
