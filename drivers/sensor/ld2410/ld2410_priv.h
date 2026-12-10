/*
 * Copyright (c) 2024 Matthew Macdonald-Wallace
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef LD2410_PRIV_H_
#define LD2410_PRIV_H_

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/ring_buffer.h>

#include <ld2410/ld2410.h>
#include "ld2410_protocol.h"

/** Settings given in the devicetree. Only those with has_* set are applied. */
struct ld2410_dt_settings {
	bool has_max_moving_gate;
	bool has_max_static_gate;
	bool has_no_one_duration;
	bool has_moving_sensitivity;
	bool has_static_sensitivity;
	bool has_resolution;
	bool engineering_mode;
	uint8_t max_moving_gate;
	uint8_t max_static_gate;
	uint16_t no_one_duration_s;
	uint8_t moving_sensitivity[LD2410_MAX_GATES];
	uint8_t static_sensitivity[LD2410_MAX_GATES];
	uint8_t resolution_cm;
};

/** DT-derived configuration (const, per-instance) */
struct ld2410_config {
	const struct device *uart_dev;
	struct gpio_dt_spec out_gpio;
	bool has_out_gpio;
	struct ld2410_dt_settings dt;
};

/** Runtime data (mutable, per-instance) */
struct ld2410_data {
	K_KERNEL_STACK_MEMBER(rx_stack, CONFIG_LD2410_THREAD_STACK_SIZE);

	/* RX ring buffer fed by ISR */
	struct ring_buf rx_ring;
	uint8_t rx_ring_buf[CONFIG_LD2410_RX_BUF_SIZE];
	atomic_t rx_dropped;

	/* Parser, used by the RX thread only */
	struct ld2410_parser parser;

	/* RX processing thread */
	struct k_thread rx_thread;
	struct k_sem rx_sem; /* posted by ISR when data arrives */

	/* Command/response synchronisation. The mutex is held for each
	 * command, and from config_enable() to config_end() by cfg_owner.
	 */
	struct k_mutex lock;
	k_tid_t cfg_owner;
	struct k_msgq ack_q;
	atomic_t end_pending; /* config_end() is waiting for its ACK */
	char ack_q_buf[2 * sizeof(struct ld2410_raw_frame)];

	/* Command frame being sent by the ISR */
	uint8_t tx_buf[LD2410_MAX_CMD_FRAME_SIZE];
	size_t tx_len;
	size_t tx_pos;
	struct k_sem tx_done;

	/* Proof that the sensor sends on its own, see ld2410_watch_arm() */
	atomic_t watch;
	atomic_t watch_bytes;
	struct k_sem evidence;

	/* Latest report and user callback, shared with the RX thread */
	struct k_spinlock frame_lock;
	struct ld2410_frame latest;
	int64_t latest_ms;
	bool have_latest;
	ld2410_data_cb_t data_cb;
	void *data_cb_user;

	/* Report taken by sensor_sample_fetch(), guarded by frame_lock */
	struct ld2410_frame fetched;
	bool have_fetched;

	const struct device *dev;

#ifdef CONFIG_LD2410_DT_SETTINGS_AT_BOOT
	struct k_work_delayable dt_work;
	uint8_t dt_attempts;
#endif

#ifdef CONFIG_LD2410_TRIGGER
	struct gpio_callback trig_cb;
	sensor_trigger_handler_t trig_handler;
	const struct sensor_trigger *trig;
#if defined(CONFIG_LD2410_TRIGGER_OWN_THREAD)
	K_KERNEL_STACK_MEMBER(trig_stack, CONFIG_LD2410_TRIGGER_THREAD_STACK_SIZE);
	struct k_thread trig_thread;
	struct k_sem trig_sem;
#else
	struct k_work trig_work;
#endif
#endif /* CONFIG_LD2410_TRIGGER */

#ifdef CONFIG_LD2410_ASYNC
	struct k_work async_work;
	atomic_t async_busy;
	int (*async_fn)(const struct device *dev, void *user_data);
	void *async_user;
	ld2410_done_cb_t async_done;
	void *async_done_user;
#endif
};

/* What the RX thread reports through the 'evidence' semaphore */
enum ld2410_watch {
	LD2410_WATCH_NONE,
	LD2410_WATCH_REPORT, /* a decoded report */
	LD2410_WATCH_ANY,    /* a report, or a run of bytes of any kind */
};

/* Only expires when the UART never asks for data to send */
#define LD2410_TX_GUARD_MS 1000

#define LD2410_DT_HAS_SETTINGS(dt)                                             \
	((dt)->has_max_moving_gate || (dt)->has_max_static_gate ||             \
	 (dt)->has_no_one_duration || (dt)->has_moving_sensitivity ||          \
	 (dt)->has_static_sensitivity || (dt)->has_resolution ||               \
	 (dt)->engineering_mode)

#ifdef CONFIG_LD2410_TRIGGER
int ld2410_trigger_init(const struct device *dev);
int ld2410_trigger_set(const struct device *dev, const struct sensor_trigger *trig,
		       sensor_trigger_handler_t handler);
#endif

#endif /* LD2410_PRIV_H_ */
