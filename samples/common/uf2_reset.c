/*
 * Copyright (c) 2024 Matthew Macdonald-Wallace
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/* XIAO BLE convenience: sending "b" on the USB console restarts the board
 * into its UF2 bootloader, so new firmware can be copied without
 * double-clicking RESET. Built only for the xiao_ble board.
 */

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/reboot.h>
#include <hal/nrf_power.h>

/* Value the Adafruit UF2 bootloader looks for in GPREGRET after a reset */
#define DFU_MAGIC_UF2_RESET 0x57

static void uf2_reset_thread(void *p1, void *p2, void *p3)
{
	const struct device *const console = DEVICE_DT_GET(DT_CHOSEN(zephyr_console));
	unsigned char c;

	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while (true) {
		while (uart_poll_in(console, &c) == 0) {
			if (c == 'b') {
				printk("Restarting into UF2 bootloader\n");
				k_msleep(100);
				nrf_power_gpregret_set(NRF_POWER, 0, DFU_MAGIC_UF2_RESET);
				sys_reboot(SYS_REBOOT_COLD);
			}
		}
		k_msleep(100);
	}
}

K_THREAD_DEFINE(uf2_reset_tid, 1024, uf2_reset_thread, NULL, NULL, NULL, 10, 0, 0);
