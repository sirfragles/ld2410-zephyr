/*
 * Copyright (c) 2024 Matthew Macdonald-Wallace
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT hilink_ld2410

#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/ring_buffer.h>
#include <zephyr/logging/log.h>

#include <ld2410/ld2410.h>
#include "ld2410_protocol.h"
#include "ld2410_priv.h"

LOG_MODULE_REGISTER(ld2410, CONFIG_LD2410_LOG_LEVEL);


/* UART ISR callback */

static void ld2410_uart_isr(const struct device *uart_dev, void *user_data)
{
	const struct device *dev = user_data;
	struct ld2410_data *data = dev->data;

	if (!uart_irq_update(uart_dev)) {
		return;
	}

	while (uart_irq_rx_ready(uart_dev)) {
		uint8_t buf[32];
		int len = uart_fifo_read(uart_dev, buf, sizeof(buf));

		if (len <= 0) {
			break;
		}

		uint32_t stored = ring_buf_put(&data->rx_ring, buf, len);

		if (stored < len) {
			atomic_add(&data->rx_dropped, len - stored);
		}
		k_sem_give(&data->rx_sem);
	}

	if (uart_irq_tx_ready(uart_dev)) {
		if (data->tx_pos < data->tx_len) {
			data->tx_pos += uart_fifo_fill(uart_dev, &data->tx_buf[data->tx_pos],
						       data->tx_len - data->tx_pos);
		} else {
			/* The UART has taken the whole frame */
			uart_irq_tx_disable(uart_dev);
			k_sem_give(&data->tx_done);
		}
	}
}

/* Proof that the sensor sends on its own.
 *
 * In configuration mode the sensor only answers commands. A command that takes
 * the sensor out of configuration mode can lose its ACK, and the sensor then
 * shows what happened by sending again. A thread that waits for that arms the
 * watch, and the RX thread gives 'evidence' when it sees what was asked for.
 */
static void ld2410_watch_arm(struct ld2410_data *data, enum ld2410_watch what)
{
	atomic_set(&data->watch, LD2410_WATCH_NONE);
	k_sem_reset(&data->evidence);
	atomic_set(&data->watch_bytes, 0);
	atomic_set(&data->watch, what);
}

/* Also count bytes from now on. Evidence already given stays. */
static void ld2410_watch_any(struct ld2410_data *data)
{
	atomic_set(&data->watch_bytes, 0);
	atomic_set(&data->watch, LD2410_WATCH_ANY);
}

static void ld2410_watch_disarm(struct ld2410_data *data)
{
	atomic_set(&data->watch, LD2410_WATCH_NONE);
}

static bool ld2410_watch_wait(struct ld2410_data *data, k_timeout_t timeout)
{
	return k_sem_take(&data->evidence, timeout) == 0;
}

/* RX processing thread */

static void ld2410_handle_report(const struct device *dev,
				 const struct ld2410_raw_frame *raw)
{
	struct ld2410_data *data = dev->data;
	struct ld2410_frame parsed;
	ld2410_data_cb_t cb;
	void *cb_user;

	if (ld2410_parse_data_frame(raw, &parsed) != 0) {
		return;
	}

	K_SPINLOCK(&data->frame_lock) {
		data->latest = parsed;
		data->latest_ms = k_uptime_get();
		data->have_latest = true;
		cb = data->data_cb;
		cb_user = data->data_cb_user;
	}

	if (cb) {
		cb(&parsed, cb_user);
	}
}

/* Reports only flow outside configuration mode. One that arrives while
 * config_end() waits for its ACK shows that the sensor has left configuration
 * mode without a usable ACK, which it does now and then: answer for it.
 */
static void ld2410_report_ends_config(struct ld2410_data *data,
				      struct ld2410_raw_frame *frame)
{
	if (!atomic_get(&data->end_pending)) {
		return;
	}

	frame->type = LD2410_FRAME_ACK;
	frame->payload_len = 4;
	sys_put_le16(LD2410_CMD_TO_ACK(LD2410_CMD_END_CONFIG), &frame->payload[0]);
	sys_put_le16(0, &frame->payload[2]);
	(void)k_msgq_put(&data->ack_q, frame, K_NO_WAIT);
}

static void ld2410_rx_thread_fn(void *p1, void *p2, void *p3)
{
	const struct device *dev = p1;
	struct ld2410_data *data = dev->data;
	struct ld2410_raw_frame frame;
	uint8_t byte;

	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while (true) {
		k_sem_take(&data->rx_sem, K_FOREVER);

		atomic_val_t dropped = atomic_clear(&data->rx_dropped);

		if (dropped) {
			LOG_WRN("RX buffer full, %ld bytes dropped", (long)dropped);
		}

		while (ring_buf_get(&data->rx_ring, &byte, 1) == 1) {
			if (atomic_get(&data->watch) == LD2410_WATCH_ANY &&
			    atomic_inc(&data->watch_bytes) + 1 ==
				    CONFIG_LD2410_RESTART_RX_BYTES) {
				k_sem_give(&data->evidence);
			}
			if (!ld2410_parser_feed(&data->parser, byte, &frame)) {
				continue;
			}
			if (frame.type == LD2410_FRAME_ACK) {
				if (k_msgq_put(&data->ack_q, &frame, K_NO_WAIT)) {
					LOG_DBG("Unexpected ACK dropped");
				}
			} else {
				ld2410_handle_report(dev, &frame);
				if (atomic_get(&data->watch) != LD2410_WATCH_NONE) {
					k_sem_give(&data->evidence);
				}
				ld2410_report_ends_config(data, &frame);
			}
		}
	}
}

/* Command helpers */

static bool ld2410_ack_matches(const struct ld2410_raw_frame *ack, uint16_t cmd_word)
{
	return ack->payload_len >= 2 &&
	       (ack->payload[0] | (ack->payload[1] << 8)) == LD2410_CMD_TO_ACK(cmd_word);
}

/* Send one command frame and wait for its ACK. Caller holds data->lock. */
static int ld2410_send_once(const struct device *dev, const uint8_t *frame_buf,
			    int frame_len, uint16_t cmd_word,
			    struct ld2410_raw_frame *ack)
{
	const struct ld2410_config *config = dev->config;
	struct ld2410_data *data = dev->data;
	k_timepoint_t end;

	/* Drop ACKs left over from an earlier command */
	k_msgq_purge(&data->ack_q);

	/* The ISR sends the frame; sleep until the UART has taken all of it */
	memcpy(data->tx_buf, frame_buf, frame_len);
	data->tx_pos = 0;
	data->tx_len = frame_len;
	k_sem_reset(&data->tx_done);
	uart_irq_tx_enable(config->uart_dev);
	if (k_sem_take(&data->tx_done, K_MSEC(LD2410_TX_GUARD_MS)) != 0) {
		uart_irq_tx_disable(config->uart_dev);
		LOG_ERR("UART did not send the command");
		return -EIO;
	}

	/* The time allowed for the ACK starts when the command is out, so it
	 * does not depend on how long the command takes at this baud rate.
	 */
	end = sys_timepoint_calc(K_MSEC(CONFIG_LD2410_CMD_TIMEOUT_MS));

	/* An ACK for another command is a late answer: keep waiting */
	while (k_msgq_get(&data->ack_q, ack, sys_timepoint_timeout(end)) == 0) {
		if (ld2410_ack_matches(ack, cmd_word)) {
			return 0;
		}
		LOG_DBG("Ignoring ACK for another command");
	}

	return -ETIMEDOUT;
}

/* Send a command and return its ACK. Safe to call from any thread. */
static int ld2410_send_cmd(const struct device *dev, uint16_t cmd_word,
			   const uint8_t *cmd_data, size_t cmd_data_len,
			   struct ld2410_raw_frame *ack)
{
	struct ld2410_data *data = dev->data;
	uint8_t frame_buf[LD2410_MAX_CMD_FRAME_SIZE];
	int ret = -ETIMEDOUT;
	int frame_len = ld2410_build_cmd_frame(frame_buf, cmd_word,
					       cmd_data, cmd_data_len);

	if (frame_len < 0) {
		return frame_len;
	}

	k_mutex_lock(&data->lock, K_FOREVER);

	/* The sensor misses a command now and then while it is busy sending
	 * a report, so a command without an answer is sent again.
	 */
	for (int attempt = 0; attempt <= CONFIG_LD2410_CMD_RETRIES; attempt++) {
		ret = ld2410_send_once(dev, frame_buf, frame_len, cmd_word, ack);
		if (ret != -ETIMEDOUT) {
			break;
		}
		LOG_DBG("No ACK to cmd 0x%04X (attempt %d)", cmd_word, attempt + 1);
	}

	k_mutex_unlock(&data->lock);

	/* restart() reports its own timeout: it has a second way to find out */
	if (ret == -ETIMEDOUT && cmd_word != LD2410_CMD_RESTART) {
		LOG_ERR("Timeout waiting for ACK to cmd 0x%04X", cmd_word);
	}

	return ret;
}

/* Send a command and check the status word of its ACK. */
static int ld2410_status_cmd(const struct device *dev, uint16_t cmd_word,
			     const uint8_t *cmd_data, size_t cmd_data_len)
{
	struct ld2410_raw_frame ack;
	int ret = ld2410_send_cmd(dev, cmd_word, cmd_data, cmd_data_len, &ack);

	if (ret) {
		return ret;
	}

	return ld2410_parse_ack_status(&ack, cmd_word);
}

/* Public API: callback and latest report */

int ld2410_register_callback(const struct device *dev, ld2410_data_cb_t cb,
			     void *user_data)
{
	struct ld2410_data *data = dev->data;

	K_SPINLOCK(&data->frame_lock) {
		data->data_cb = cb;
		data->data_cb_user = user_data;
	}

	return 0;
}

int ld2410_get_latest_frame(const struct device *dev, struct ld2410_frame *frame)
{
	struct ld2410_data *data = dev->data;
	int ret = -ENODATA;

	if (!frame) {
		return -EINVAL;
	}

	K_SPINLOCK(&data->frame_lock) {
		if (data->have_latest &&
		    k_uptime_get() - data->latest_ms <= CONFIG_LD2410_REPORT_TIMEOUT_MS) {
			*frame = data->latest;
			ret = 0;
		}
	}

	return ret;
}

/* Public API: configuration session */

int ld2410_config_enable(const struct device *dev)
{
	struct ld2410_data *data = dev->data;
	static const uint8_t val[2] = { 0x01, 0x00 }; /* 0x0001 LE */
	int ret;

	k_mutex_lock(&data->lock, K_FOREVER);

	if (data->cfg_owner == k_current_get()) {
		k_mutex_unlock(&data->lock);
		return -EALREADY;
	}

	ret = ld2410_status_cmd(dev, LD2410_CMD_ENABLE_CONFIG, val, sizeof(val));
	if (ret) {
		k_mutex_unlock(&data->lock);
		return ret;
	}

	/* The mutex stays locked while this thread is in config mode */
	data->cfg_owner = k_current_get();

	return 0;
}

int ld2410_config_end(const struct device *dev)
{
	struct ld2410_data *data = dev->data;
	int ret;

	if (data->cfg_owner != k_current_get()) {
		return -EPERM;
	}

	ld2410_watch_arm(data, LD2410_WATCH_REPORT);
	atomic_set(&data->end_pending, 1);
	ret = ld2410_status_cmd(dev, LD2410_CMD_END_CONFIG, NULL, 0);
	atomic_clear(&data->end_pending);

	/* The sensor now and then leaves configuration mode without a usable
	 * ACK. The RX thread answers for it when a report arrives during the
	 * wait. An ACK with a failure status can still get here first: the
	 * sensor sends one when the command reaches it outside configuration
	 * mode. A report received after the command was sent settles it.
	 */
	if ((ret == -ETIMEDOUT || ret == -EIO) &&
	    ld2410_watch_wait(data, K_MSEC(CONFIG_LD2410_END_REPORT_WAIT_MS))) {
		LOG_DBG("End of config confirmed by a report (%d)", ret);
		ret = 0;
	}
	ld2410_watch_disarm(data);

	data->cfg_owner = NULL;
	k_mutex_unlock(&data->lock);

	return ret;
}

int ld2410_configure(const struct device *dev,
		     int (*config_fn)(const struct device *dev, void *user_data),
		     void *user_data)
{
	struct ld2410_data *data = dev->data;
	int end_ret = 0;
	int ret;

	if (!config_fn) {
		return -EINVAL;
	}

	ret = ld2410_config_enable(dev);
	if (ret) {
		return ret;
	}

	ret = config_fn(dev, user_data);

	/* A restart inside config_fn has already ended the session */
	if (data->cfg_owner == k_current_get()) {
		end_ret = ld2410_config_end(dev);
	}

	return ret ? ret : end_ret;
}

#ifdef CONFIG_LD2410_ASYNC
/* One queue for all sensors: its thread sleeps while a command waits */
static K_THREAD_STACK_DEFINE(ld2410_async_stack, CONFIG_LD2410_ASYNC_STACK_SIZE);
static struct k_work_q ld2410_async_q;
static bool ld2410_async_started;

static void ld2410_async_work_fn(struct k_work *work)
{
	struct ld2410_data *data = CONTAINER_OF(work, struct ld2410_data, async_work);
	ld2410_done_cb_t done = data->async_done;
	void *done_user = data->async_done_user;
	int ret = ld2410_configure(data->dev, data->async_fn, data->async_user);

	/* Free before the callback, so that it can start the next sequence */
	atomic_clear(&data->async_busy);
	if (done) {
		done(data->dev, ret, done_user);
	}
}
#endif /* CONFIG_LD2410_ASYNC */

int ld2410_configure_async(const struct device *dev,
			   int (*config_fn)(const struct device *dev, void *user_data),
			   void *user_data, ld2410_done_cb_t done_cb, void *done_user_data)
{
#ifdef CONFIG_LD2410_ASYNC
	struct ld2410_data *data = dev->data;

	if (!config_fn) {
		return -EINVAL;
	}
	if (!atomic_cas(&data->async_busy, 0, 1)) {
		return -EBUSY;
	}

	data->async_fn = config_fn;
	data->async_user = user_data;
	data->async_done = done_cb;
	data->async_done_user = done_user_data;
	k_work_submit_to_queue(&ld2410_async_q, &data->async_work);

	return 0;
#else
	ARG_UNUSED(dev);
	ARG_UNUSED(config_fn);
	ARG_UNUSED(user_data);
	ARG_UNUSED(done_cb);
	ARG_UNUSED(done_user_data);

	return -ENOTSUP;
#endif
}

/* Public API: configuration commands */

static void ld2410_put_param(uint8_t *buf, uint16_t word, uint32_t value)
{
	buf[0] = (uint8_t)(word & 0xFF);
	buf[1] = (uint8_t)(word >> 8);
	buf[2] = (uint8_t)(value & 0xFF);
	buf[3] = (uint8_t)((value >> 8) & 0xFF);
	buf[4] = (uint8_t)((value >> 16) & 0xFF);
	buf[5] = (uint8_t)((value >> 24) & 0xFF);
}

int ld2410_set_max_gate_and_duration(const struct device *dev,
				     uint8_t max_moving_gate,
				     uint8_t max_static_gate,
				     uint16_t no_one_duration_s)
{
	uint8_t val[18];

	if (max_moving_gate < 2 || max_moving_gate >= LD2410_MAX_GATES ||
	    max_static_gate < 2 || max_static_gate >= LD2410_MAX_GATES) {
		return -EINVAL;
	}

	ld2410_put_param(&val[0], LD2410_PARAM_MAX_MOVING_GATE, max_moving_gate);
	ld2410_put_param(&val[6], LD2410_PARAM_MAX_STATIC_GATE, max_static_gate);
	ld2410_put_param(&val[12], LD2410_PARAM_NO_ONE_DURATION, no_one_duration_s);

	return ld2410_status_cmd(dev, LD2410_CMD_SET_MAX_GATE, val, sizeof(val));
}

int ld2410_read_config(const struct device *dev,
		       struct ld2410_config_params *params)
{
	struct ld2410_raw_frame ack;
	int ret;

	if (!params) {
		return -EINVAL;
	}

	ret = ld2410_send_cmd(dev, LD2410_CMD_READ_PARAMS, NULL, 0, &ack);
	if (ret) {
		return ret;
	}

	return ld2410_parse_read_params(&ack, params);
}

int ld2410_engineering_mode_enable(const struct device *dev)
{
	return ld2410_status_cmd(dev, LD2410_CMD_ENABLE_ENGINEERING, NULL, 0);
}

int ld2410_engineering_mode_disable(const struct device *dev)
{
	return ld2410_status_cmd(dev, LD2410_CMD_DISABLE_ENGINEERING, NULL, 0);
}

int ld2410_set_gate_sensitivity(const struct device *dev, uint16_t gate,
				uint8_t moving_sensitivity,
				uint8_t static_sensitivity)
{
	uint8_t val[18];

	if ((gate >= LD2410_MAX_GATES && gate != LD2410_ALL_GATES) ||
	    moving_sensitivity > 100 || static_sensitivity > 100) {
		return -EINVAL;
	}

	ld2410_put_param(&val[0], LD2410_PARAM_GATE_INDEX, gate);
	ld2410_put_param(&val[6], LD2410_PARAM_MOVING_SENS, moving_sensitivity);
	ld2410_put_param(&val[12], LD2410_PARAM_STATIC_SENS, static_sensitivity);

	return ld2410_status_cmd(dev, LD2410_CMD_SET_GATE_SENS, val, sizeof(val));
}

int ld2410_read_firmware_version(const struct device *dev,
				 struct ld2410_firmware_version *ver)
{
	struct ld2410_raw_frame ack;
	int ret;

	if (!ver) {
		return -EINVAL;
	}

	ret = ld2410_send_cmd(dev, LD2410_CMD_READ_FIRMWARE, NULL, 0, &ack);
	if (ret) {
		return ret;
	}

	return ld2410_parse_firmware_version(&ack, ver);
}

int ld2410_set_baud_rate(const struct device *dev, enum ld2410_baud_rate baud)
{
	uint8_t val[2] = { (uint8_t)(baud & 0xFF), (uint8_t)((baud >> 8) & 0xFF) };

	if (ld2410_baud_rate_to_bps(baud) == 0) {
		return -EINVAL;
	}

	return ld2410_status_cmd(dev, LD2410_CMD_SET_BAUD_RATE, val, sizeof(val));
}

int ld2410_factory_reset(const struct device *dev)
{
	return ld2410_status_cmd(dev, LD2410_CMD_FACTORY_RESET, NULL, 0);
}

int ld2410_restart(const struct device *dev)
{
	struct ld2410_data *data = dev->data;
	bool owner = data->cfg_owner == k_current_get();
	k_timepoint_t end = sys_timepoint_calc(K_MSEC(CONFIG_LD2410_RESTART_WAIT_MS));
	int ret;

	if (owner) {
		ld2410_watch_arm(data, LD2410_WATCH_REPORT);
	}
	ret = ld2410_status_cmd(dev, LD2410_CMD_RESTART, NULL, 0);

	/* The sensor restarts while it still sends the ACK. At low baud rates
	 * the ACK is cut short and never arrives. In configuration mode the
	 * sensor only answers commands, so a sensor that sends on its own
	 * after the command has restarted: a report, or a run of bytes that
	 * are not a report when the baud rate was changed. Bytes only count
	 * from here on, so that the cut ACK is not taken for them. This needs
	 * a configuration session: outside of one the sensor sends reports
	 * all the time.
	 */
	if (ret == -ETIMEDOUT && owner) {
		ld2410_watch_any(data);
		if (ld2410_watch_wait(data, sys_timepoint_timeout(end))) {
			LOG_DBG("Restart confirmed by the sensor sending again");
			ret = 0;
		}
	}
	if (owner) {
		ld2410_watch_disarm(data);
	}
	if (ret == -ETIMEDOUT) {
		LOG_ERR("Timeout waiting for ACK to cmd 0x%04X", LD2410_CMD_RESTART);
	}

	/* The sensor leaves config mode when it restarts */
	if (ret == 0 && owner) {
		data->cfg_owner = NULL;
		k_mutex_unlock(&data->lock);
	}

	return ret;
}

int ld2410_bluetooth_set(const struct device *dev, bool enable)
{
	uint8_t val[2] = { enable ? 0x01 : 0x00, 0x00 };

	return ld2410_status_cmd(dev, LD2410_CMD_BLUETOOTH_SET, val, sizeof(val));
}

int ld2410_get_mac_address(const struct device *dev,
			   struct ld2410_mac_addr *mac)
{
	static const uint8_t val[2] = { 0x01, 0x00 }; /* 0x0001 */
	struct ld2410_raw_frame ack;
	int ret;

	if (!mac) {
		return -EINVAL;
	}

	ret = ld2410_send_cmd(dev, LD2410_CMD_GET_MAC, val, sizeof(val), &ack);
	if (ret) {
		return ret;
	}

	return ld2410_parse_mac_address(&ack, mac);
}

int ld2410_bluetooth_authenticate(const struct device *dev,
				  const char *password)
{
	struct ld2410_raw_frame ack;

	if (!password || strlen(password) != 6) {
		return -EINVAL;
	}

	/* Note: the ACK comes via Bluetooth, not serial, so this may time out */
	return ld2410_send_cmd(dev, LD2410_CMD_BT_AUTHENTICATE,
			       (const uint8_t *)password, 6, &ack);
}

int ld2410_bluetooth_set_password(const struct device *dev,
				  const char *password)
{
	if (!password || strlen(password) != 6) {
		return -EINVAL;
	}

	return ld2410_status_cmd(dev, LD2410_CMD_BT_SET_PASSWORD,
				 (const uint8_t *)password, 6);
}

int ld2410_set_distance_resolution(const struct device *dev,
				   enum ld2410_distance_resolution resolution)
{
	uint8_t val[2] = { (uint8_t)(resolution & 0xFF), 0x00 };

	if (resolution != LD2410_RESOLUTION_0_75M &&
	    resolution != LD2410_RESOLUTION_0_20M) {
		return -EINVAL;
	}

	return ld2410_status_cmd(dev, LD2410_CMD_SET_RESOLUTION, val, sizeof(val));
}

int ld2410_get_distance_resolution(const struct device *dev,
				   enum ld2410_distance_resolution *resolution)
{
	struct ld2410_raw_frame ack;
	int ret;

	if (!resolution) {
		return -EINVAL;
	}

	ret = ld2410_send_cmd(dev, LD2410_CMD_GET_RESOLUTION, NULL, 0, &ack);
	if (ret) {
		return ret;
	}

	return ld2410_parse_distance_resolution(&ack, resolution);
}

int ld2410_set_aux_control(const struct device *dev,
			   const struct ld2410_aux_control *cfg)
{
	if (!cfg) {
		return -EINVAL;
	}

	uint8_t val[4] = {
		(uint8_t)cfg->light_mode,
		cfg->light_threshold,
		(uint8_t)cfg->out_polarity,
		0x00 /* reserved */
	};

	return ld2410_status_cmd(dev, LD2410_CMD_SET_AUX_CONTROL, val, sizeof(val));
}

int ld2410_get_aux_control(const struct device *dev,
			   struct ld2410_aux_control *cfg)
{
	struct ld2410_raw_frame ack;
	int ret;

	if (!cfg) {
		return -EINVAL;
	}

	ret = ld2410_send_cmd(dev, LD2410_CMD_GET_AUX_CONTROL, NULL, 0, &ack);
	if (ret) {
		return ret;
	}

	return ld2410_parse_aux_control(&ack, cfg);
}

/* Public API: host UART */

uint32_t ld2410_baud_rate_to_bps(enum ld2410_baud_rate baud)
{
	static const uint32_t bps[] = {
		[LD2410_BAUD_9600] = 9600,     [LD2410_BAUD_19200] = 19200,
		[LD2410_BAUD_38400] = 38400,   [LD2410_BAUD_57600] = 57600,
		[LD2410_BAUD_115200] = 115200, [LD2410_BAUD_230400] = 230400,
		[LD2410_BAUD_256000] = 256000, [LD2410_BAUD_460800] = 460800,
	};

	if ((unsigned int)baud >= ARRAY_SIZE(bps)) {
		return 0;
	}

	return bps[baud];
}

int ld2410_set_host_baud_rate(const struct device *dev, uint32_t bps)
{
#ifdef CONFIG_UART_USE_RUNTIME_CONFIGURE
	const struct ld2410_config *config = dev->config;
	struct ld2410_data *data = dev->data;
	struct uart_config cfg;
	int ret;

	k_mutex_lock(&data->lock, K_FOREVER);

	ret = uart_config_get(config->uart_dev, &cfg);
	if (ret == 0) {
		cfg.baudrate = bps;
		ret = uart_configure(config->uart_dev, &cfg);
	}

	k_mutex_unlock(&data->lock);

	return (ret == -ENOSYS) ? -ENOTSUP : ret;
#else
	ARG_UNUSED(dev);
	ARG_UNUSED(bps);

	return -ENOTSUP;
#endif
}

/* Public API: OUT pin (hardware presence GPIO) */

int ld2410_out_pin_read(const struct device *dev)
{
	const struct ld2410_config *config = dev->config;

	if (!config->has_out_gpio) {
		return -ENOTSUP;
	}

	return gpio_pin_get_dt(&config->out_gpio);
}

int ld2410_out_pin_set_interrupt(const struct device *dev,
				 struct gpio_callback *cb,
				 gpio_callback_handler_t handler)
{
	const struct ld2410_config *config = dev->config;
	int ret;

	if (!cb || !handler) {
		return -EINVAL;
	}

	if (!config->has_out_gpio) {
		return -ENOTSUP;
	}

	gpio_init_callback(cb, handler, BIT(config->out_gpio.pin));

	ret = gpio_add_callback(config->out_gpio.port, cb);
	if (ret) {
		LOG_ERR("Failed to add OUT pin callback: %d", ret);
		return ret;
	}

	ret = gpio_pin_interrupt_configure_dt(&config->out_gpio,
					      GPIO_INT_EDGE_BOTH);
	if (ret) {
		LOG_ERR("Failed to configure OUT pin interrupt: %d", ret);
		gpio_remove_callback(config->out_gpio.port, cb);
		return ret;
	}

	return 0;
}

/* Settings from the devicetree */

struct ld2410_dt_apply {
	const struct ld2410_dt_settings *dt;
	bool resolution_only;
	bool restarted;
	int writes;
};

static int ld2410_dt_apply_fn(const struct device *dev, void *user_data)
{
	struct ld2410_dt_apply *ctx = user_data;
	const struct ld2410_dt_settings *dt = ctx->dt;
	struct ld2410_config_params cur, want;
	int ret;

	if (ctx->resolution_only) {
		enum ld2410_distance_resolution res;
		enum ld2410_distance_resolution want_res = (dt->resolution_cm == 20) ?
			LD2410_RESOLUTION_0_20M : LD2410_RESOLUTION_0_75M;

		ret = ld2410_get_distance_resolution(dev, &res);
		if (ret || res == want_res) {
			return ret;
		}
		ret = ld2410_set_distance_resolution(dev, want_res);
		if (ret) {
			return ret;
		}
		ctx->writes++;
		/* The new resolution only takes effect after a restart */
		ret = ld2410_restart(dev);
		ctx->restarted = (ret == 0);
		return ret;
	}

	ret = ld2410_read_config(dev, &cur);
	if (ret) {
		return ret;
	}

	want = cur;
	if (dt->has_max_moving_gate) {
		want.max_moving_gate = dt->max_moving_gate;
	}
	if (dt->has_max_static_gate) {
		want.max_static_gate = dt->max_static_gate;
	}
	if (dt->has_no_one_duration) {
		want.no_one_duration_s = dt->no_one_duration_s;
	}
	if (dt->has_moving_sensitivity) {
		memcpy(want.moving_sensitivity, dt->moving_sensitivity,
		       sizeof(want.moving_sensitivity));
	}
	if (dt->has_static_sensitivity) {
		memcpy(want.static_sensitivity, dt->static_sensitivity,
		       sizeof(want.static_sensitivity));
	}

	/* Write only what differs: the sensor keeps these in flash */
	if (want.max_moving_gate != cur.max_moving_gate ||
	    want.max_static_gate != cur.max_static_gate ||
	    want.no_one_duration_s != cur.no_one_duration_s) {
		ret = ld2410_set_max_gate_and_duration(dev, want.max_moving_gate,
						       want.max_static_gate,
						       want.no_one_duration_s);
		if (ret) {
			return ret;
		}
		ctx->writes++;
	}
	for (int gate = 0; gate < LD2410_MAX_GATES; gate++) {
		if (want.moving_sensitivity[gate] == cur.moving_sensitivity[gate] &&
		    want.static_sensitivity[gate] == cur.static_sensitivity[gate]) {
			continue;
		}
		ret = ld2410_set_gate_sensitivity(dev, gate, want.moving_sensitivity[gate],
						  want.static_sensitivity[gate]);
		if (ret) {
			return ret;
		}
		ctx->writes++;
	}

	/* Not kept by the sensor over a restart, so set it every time */
	if (dt->engineering_mode) {
		ret = ld2410_engineering_mode_enable(dev);
	}

	return ret;
}

int ld2410_apply_dt_settings(const struct device *dev)
{
	const struct ld2410_config *config = dev->config;
	struct ld2410_dt_apply ctx = { .dt = &config->dt };
	int ret;

	if (config->dt.has_resolution) {
		ctx.resolution_only = true;
		ret = ld2410_configure(dev, ld2410_dt_apply_fn, &ctx);
		if (ret) {
			return ret;
		}
		if (ctx.restarted) {
			/* The sensor does not answer while it starts up */
			k_msleep(CONFIG_LD2410_DT_SETTINGS_DELAY_MS);
		}
		ctx.resolution_only = false;
	}

	ret = ld2410_configure(dev, ld2410_dt_apply_fn, &ctx);
	if (ret) {
		return ret;
	}

	LOG_DBG("Devicetree settings applied, %d written", ctx.writes);

	return ctx.writes;
}

#ifdef CONFIG_LD2410_DT_SETTINGS_AT_BOOT
#define LD2410_DT_ATTEMPTS 3

static void ld2410_dt_work_fn(struct k_work *work)
{
	struct k_work_delayable *dwork = k_work_delayable_from_work(work);
	struct ld2410_data *data = CONTAINER_OF(dwork, struct ld2410_data, dt_work);
	int ret = ld2410_apply_dt_settings(data->dev);

	if (ret >= 0) {
		LOG_INF("Devicetree settings applied, %d written", ret);
		return;
	}
	if (++data->dt_attempts < LD2410_DT_ATTEMPTS) {
		k_work_schedule_for_queue(&ld2410_async_q, dwork,
					  K_MSEC(CONFIG_LD2410_DT_SETTINGS_DELAY_MS));
		return;
	}
	LOG_ERR("Devicetree settings not applied: %d", ret);
}
#endif /* CONFIG_LD2410_DT_SETTINGS_AT_BOOT */

/* Sensor attributes */

struct ld2410_attr_op {
	int attr;
	bool set;
	struct sensor_value *val;
};

static int ld2410_attr_fn(const struct device *dev, void *user_data)
{
	struct ld2410_attr_op *op = user_data;
	struct ld2410_config_params p;
	enum ld2410_distance_resolution res;
	int v = op->val->val1;
	int gate;
	int ret;

	if (op->attr == LD2410_ATTR_ENGINEERING_MODE) {
		return v ? ld2410_engineering_mode_enable(dev) :
			   ld2410_engineering_mode_disable(dev);
	}

	if (op->attr == LD2410_ATTR_DISTANCE_RESOLUTION) {
		if (op->set) {
			return ld2410_set_distance_resolution(dev, (v == 20) ?
				LD2410_RESOLUTION_0_20M : LD2410_RESOLUTION_0_75M);
		}
		ret = ld2410_get_distance_resolution(dev, &res);
		op->val->val1 = (res == LD2410_RESOLUTION_0_20M) ? 20 : 75;
		return ret;
	}

	/* The rest lives in one parameter block: a write keeps the other fields */
	ret = ld2410_read_config(dev, &p);
	if (ret) {
		return ret;
	}

	switch (op->attr) {
	case LD2410_ATTR_MAX_MOVING_GATE:
		if (!op->set) {
			op->val->val1 = p.max_moving_gate;
			return 0;
		}
		return ld2410_set_max_gate_and_duration(dev, v, p.max_static_gate,
							p.no_one_duration_s);
	case LD2410_ATTR_MAX_STATIC_GATE:
		if (!op->set) {
			op->val->val1 = p.max_static_gate;
			return 0;
		}
		return ld2410_set_max_gate_and_duration(dev, p.max_moving_gate, v,
							p.no_one_duration_s);
	case LD2410_ATTR_NO_ONE_DURATION:
		if (!op->set) {
			op->val->val1 = p.no_one_duration_s;
			return 0;
		}
		return ld2410_set_max_gate_and_duration(dev, p.max_moving_gate,
							p.max_static_gate, v);
	default:
		break;
	}

	if (op->attr >= LD2410_ATTR_STATIC_SENSITIVITY_GATE0) {
		gate = op->attr - LD2410_ATTR_STATIC_SENSITIVITY_GATE0;
		if (!op->set) {
			op->val->val1 = p.static_sensitivity[gate];
			return 0;
		}
		return ld2410_set_gate_sensitivity(dev, gate, p.moving_sensitivity[gate], v);
	}

	gate = op->attr - LD2410_ATTR_MOVING_SENSITIVITY_GATE0;
	if (!op->set) {
		op->val->val1 = p.moving_sensitivity[gate];
		return 0;
	}
	return ld2410_set_gate_sensitivity(dev, gate, v, p.static_sensitivity[gate]);
}

/* -ENOTSUP for an attribute of another driver, -EINVAL for a bad value */
static int ld2410_attr_check(int attr, bool set, const struct sensor_value *val)
{
	int v = val->val1;

	if (attr < LD2410_ATTR_MAX_MOVING_GATE ||
	    attr >= LD2410_ATTR_STATIC_SENSITIVITY_GATE0 + LD2410_MAX_GATES) {
		return -ENOTSUP;
	}
	if (!set) {
		return 0;
	}

	switch (attr) {
	case LD2410_ATTR_MAX_MOVING_GATE:
	case LD2410_ATTR_MAX_STATIC_GATE:
		return (v >= 2 && v < LD2410_MAX_GATES) ? 0 : -EINVAL;
	case LD2410_ATTR_NO_ONE_DURATION:
		return (v >= 0 && v <= UINT16_MAX) ? 0 : -EINVAL;
	case LD2410_ATTR_DISTANCE_RESOLUTION:
		return (v == 20 || v == 75) ? 0 : -EINVAL;
	case LD2410_ATTR_ENGINEERING_MODE:
		return (v == 0 || v == 1) ? 0 : -EINVAL;
	default:
		return (v >= 0 && v <= 100) ? 0 : -EINVAL;
	}
}

static int ld2410_attr_run(const struct device *dev, enum sensor_channel chan,
			   struct ld2410_attr_op *op)
{
	struct ld2410_data *data = dev->data;
	int ret;

	if (chan != SENSOR_CHAN_ALL) {
		return -ENOTSUP;
	}

	ret = ld2410_attr_check(op->attr, op->set, op->val);
	if (ret) {
		return ret;
	}

	/* Inside a session of this thread the commands go out as they are */
	if (data->cfg_owner == k_current_get()) {
		return ld2410_attr_fn(dev, op);
	}

	return ld2410_configure(dev, ld2410_attr_fn, op);
}

static int ld2410_attr_set(const struct device *dev, enum sensor_channel chan,
			   enum sensor_attribute attr, const struct sensor_value *val)
{
	struct sensor_value v = *val;
	struct ld2410_attr_op op = { .attr = (int)attr, .set = true, .val = &v };

	return ld2410_attr_run(dev, chan, &op);
}

static int ld2410_attr_get(const struct device *dev, enum sensor_channel chan,
			   enum sensor_attribute attr, struct sensor_value *val)
{
	struct ld2410_attr_op op = { .attr = (int)attr, .set = false, .val = val };
	struct ld2410_frame frame;
	int ret;

	val->val2 = 0;

	/* The sensor has no command to read this: the reports show it */
	if ((int)attr == LD2410_ATTR_ENGINEERING_MODE) {
		if (chan != SENSOR_CHAN_ALL) {
			return -ENOTSUP;
		}
		ret = ld2410_get_latest_frame(dev, &frame);
		if (ret == 0) {
			val->val1 = (frame.type == LD2410_DATA_ENGINEERING) ? 1 : 0;
		}
		return ret;
	}

	return ld2410_attr_run(dev, chan, &op);
}

/* Zephyr sensor API */

static int ld2410_sample_fetch(const struct device *dev, enum sensor_channel chan)
{
	struct ld2410_data *data = dev->data;

	struct ld2410_frame frame;
	int ret;

	ARG_UNUSED(chan);

	ret = ld2410_get_latest_frame(dev, &frame);
	if (ret) {
		return ret;
	}

	K_SPINLOCK(&data->frame_lock) {
		data->fetched = frame;
		data->have_fetched = true;
	}

	return 0;
}

static void ld2410_cm_to_value(uint16_t cm, struct sensor_value *val)
{
	val->val1 = cm / 100;
	val->val2 = (cm % 100) * 10000;
}

static int ld2410_channel_get(const struct device *dev, enum sensor_channel chan,
			      struct sensor_value *val)
{
	struct ld2410_data *data = dev->data;
	struct ld2410_target_data target;
	const struct ld2410_target_data *t = &target;
	bool fetched;

	K_SPINLOCK(&data->frame_lock) {
		target = data->fetched.target;
		fetched = data->have_fetched;
	}

	if (!fetched) {
		return -ENODATA;
	}

	val->val2 = 0;

	switch ((int)chan) {
	case SENSOR_CHAN_PROX:
		val->val1 = (t->state != LD2410_TARGET_NONE) ? 1 : 0;
		break;
	case SENSOR_CHAN_DISTANCE:
		ld2410_cm_to_value(t->detection_distance_cm, val);
		break;
	case LD2410_CHAN_TARGET_STATE:
		val->val1 = t->state;
		break;
	case LD2410_CHAN_MOVING_DISTANCE:
		ld2410_cm_to_value(t->moving_distance_cm, val);
		break;
	case LD2410_CHAN_MOVING_ENERGY:
		val->val1 = t->moving_energy;
		break;
	case LD2410_CHAN_STATIC_DISTANCE:
		ld2410_cm_to_value(t->static_distance_cm, val);
		break;
	case LD2410_CHAN_STATIC_ENERGY:
		val->val1 = t->static_energy;
		break;
	default:
		return -ENOTSUP;
	}

	return 0;
}

static DEVICE_API(sensor, ld2410_sensor_api) = {
	.sample_fetch = ld2410_sample_fetch,
	.channel_get = ld2410_channel_get,
	.attr_set = ld2410_attr_set,
	.attr_get = ld2410_attr_get,
#ifdef CONFIG_LD2410_TRIGGER
	.trigger_set = ld2410_trigger_set,
#endif
};

/* Device init */

static int ld2410_init(const struct device *dev)
{
	const struct ld2410_config *config = dev->config;
	struct ld2410_data *data = dev->data;
	int ret;

	if (!device_is_ready(config->uart_dev)) {
		LOG_ERR("UART device not ready");
		return -ENODEV;
	}

	if (config->has_out_gpio) {
		if (!gpio_is_ready_dt(&config->out_gpio)) {
			LOG_ERR("OUT GPIO device not ready");
			return -ENODEV;
		}
		ret = gpio_pin_configure_dt(&config->out_gpio, GPIO_INPUT);
		if (ret) {
			LOG_ERR("Failed to configure OUT GPIO: %d", ret);
			return ret;
		}
	}

	ring_buf_init(&data->rx_ring, sizeof(data->rx_ring_buf), data->rx_ring_buf);
	ld2410_parser_init(&data->parser);
	k_sem_init(&data->rx_sem, 0, 1);
	k_sem_init(&data->tx_done, 0, 1);
	k_sem_init(&data->evidence, 0, 1);
	k_mutex_init(&data->lock);
	k_msgq_init(&data->ack_q, data->ack_q_buf, sizeof(struct ld2410_raw_frame), 2);

	/* Set the callback first: if the UART cannot do it, no thread is left
	 * running behind a device that failed to initialise.
	 */
	ret = uart_irq_callback_user_data_set(config->uart_dev, ld2410_uart_isr,
					      (void *)dev);
	if (ret) {
		LOG_ERR("UART does not support the interrupt-driven API: %d", ret);
		return ret;
	}

	k_thread_create(&data->rx_thread, data->rx_stack,
			CONFIG_LD2410_THREAD_STACK_SIZE,
			ld2410_rx_thread_fn, (void *)dev, NULL, NULL,
			CONFIG_LD2410_THREAD_PRIORITY, 0, K_NO_WAIT);
	k_thread_name_set(&data->rx_thread, dev->name);

	uart_irq_rx_enable(config->uart_dev);

	data->dev = dev;

#ifdef CONFIG_LD2410_TRIGGER
	if (config->has_out_gpio) {
		ret = ld2410_trigger_init(dev);
		if (ret) {
			LOG_ERR("Failed to set up the OUT pin trigger: %d", ret);
			return ret;
		}
	}
#endif

#ifdef CONFIG_LD2410_ASYNC
	k_work_init(&data->async_work, ld2410_async_work_fn);
	if (!ld2410_async_started) {
		ld2410_async_started = true;
		k_work_queue_init(&ld2410_async_q);
		k_work_queue_start(&ld2410_async_q, ld2410_async_stack,
				   K_THREAD_STACK_SIZEOF(ld2410_async_stack),
				   CONFIG_LD2410_ASYNC_THREAD_PRIORITY, NULL);
		k_thread_name_set(k_work_queue_thread_get(&ld2410_async_q), "ld2410_async");
	}
#endif

#ifdef CONFIG_LD2410_DT_SETTINGS_AT_BOOT
	if (LD2410_DT_HAS_SETTINGS(&config->dt)) {
		/* Not here: the system must not wait for the sensor to start */
		k_work_init_delayable(&data->dt_work, ld2410_dt_work_fn);
		k_work_schedule_for_queue(&ld2410_async_q, &data->dt_work,
					  K_MSEC(CONFIG_LD2410_DT_SETTINGS_DELAY_MS));
	}
#endif

	return 0;
}

/* The sensor takes exactly one value per gate */
#define LD2410_DT_CHECK(inst)                                                     \
	BUILD_ASSERT(DT_INST_PROP_LEN_OR(inst, moving_sensitivity, LD2410_MAX_GATES) == \
		     LD2410_MAX_GATES, "moving-sensitivity needs 9 values");       \
	BUILD_ASSERT(DT_INST_PROP_LEN_OR(inst, static_sensitivity, LD2410_MAX_GATES) == \
		     LD2410_MAX_GATES, "static-sensitivity needs 9 values");

#define LD2410_INIT(inst)                                                         \
	LD2410_DT_CHECK(inst)                                                     \
	static const struct ld2410_config ld2410_config_##inst = {                \
		.uart_dev = DEVICE_DT_GET(DT_INST_BUS(inst)),                     \
		.out_gpio = GPIO_DT_SPEC_INST_GET_OR(inst, out_gpios, {0}),       \
		.has_out_gpio = DT_INST_NODE_HAS_PROP(inst, out_gpios),           \
		.dt = {                                                           \
			.has_max_moving_gate =                                    \
				DT_INST_NODE_HAS_PROP(inst, max_moving_gate),     \
			.has_max_static_gate =                                    \
				DT_INST_NODE_HAS_PROP(inst, max_static_gate),     \
			.has_no_one_duration =                                    \
				DT_INST_NODE_HAS_PROP(inst, no_one_duration),     \
			.has_moving_sensitivity =                                 \
				DT_INST_NODE_HAS_PROP(inst, moving_sensitivity),  \
			.has_static_sensitivity =                                 \
				DT_INST_NODE_HAS_PROP(inst, static_sensitivity),  \
			.has_resolution =                                         \
				DT_INST_NODE_HAS_PROP(inst, distance_resolution_cm), \
			.engineering_mode = DT_INST_PROP(inst, engineering_mode), \
			.max_moving_gate = DT_INST_PROP_OR(inst, max_moving_gate, 0), \
			.max_static_gate = DT_INST_PROP_OR(inst, max_static_gate, 0), \
			.no_one_duration_s = DT_INST_PROP_OR(inst, no_one_duration, 0), \
			.moving_sensitivity =                                     \
				DT_INST_PROP_OR(inst, moving_sensitivity, {0}),   \
			.static_sensitivity =                                     \
				DT_INST_PROP_OR(inst, static_sensitivity, {0}),   \
			.resolution_cm =                                          \
				DT_INST_PROP_OR(inst, distance_resolution_cm, 75), \
		},                                                                \
	};                                                                        \
										  \
	static struct ld2410_data ld2410_data_##inst;                             \
										  \
	SENSOR_DEVICE_DT_INST_DEFINE(inst, ld2410_init, NULL,                     \
				     &ld2410_data_##inst, &ld2410_config_##inst,  \
				     POST_KERNEL, CONFIG_LD2410_INIT_PRIORITY,    \
				     &ld2410_sensor_api);

DT_INST_FOREACH_STATUS_OKAY(LD2410_INIT)
