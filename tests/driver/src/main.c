/*
 * Copyright (c) 2024 Matthew Macdonald-Wallace
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/* Driver-level test against an emulated UART: a fake sensor answers command
 * frames and streams report frames, so the ISR, RX thread, parser and
 * command/ACK synchronisation run end to end without hardware.
 */
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/ztest.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/drivers/serial/uart_emul.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/drivers/gpio/gpio_emul.h>

#include <ld2410/ld2410.h>

static const struct device *const sensor = DEVICE_DT_GET(DT_NODELABEL(ld2410));
static const struct device *const uart = DEVICE_DT_GET(DT_NODELABEL(euart0));

/* ---- fake sensor ------------------------------------------------------- */

static uint8_t txbuf[128];
static size_t txlen;
static bool fake_silent;       /* do not answer at all */
static uint16_t fake_status;   /* status word put in every ACK */
static bool fake_report_first; /* send a report frame right before each ACK */
static bool fake_cut_report;   /* send a truncated report right before each ACK */
static int fake_ignore;        /* number of commands to leave unanswered */
static bool fake_stale_ack;    /* answer with an ACK for another command first */
static int fake_end_mode;      /* how "end configuration" is answered, see fake_end() */
static int fake_restart_mode;  /* how "restart" is answered, see fake_restart() */
static int cmds_seen;
static uint8_t last_cmd[64];   /* the last complete command frame */
static size_t last_cmd_len;
static uint8_t last_write[64]; /* the last command that changes a setting */
static uint16_t cmd_log[32];   /* command words in the order they arrived */
static int cmd_log_n;

/* What the fake sensor answers to "read parameters" and "get resolution" */
static const uint8_t default_params[24] = {
	0xAA, 0x08, 0x08, 0x08,
	50, 50, 40, 30, 20, 15, 15, 15, 15,
	0, 0, 40, 40, 30, 30, 20, 20, 20, 0x05, 0x00,
};
static uint8_t fake_params[24];
static uint8_t fake_resolution;

static bool cmd_logged(uint16_t cmd)
{
	for (int i = 0; i < cmd_log_n; i++) {
		if (cmd_log[i] == cmd) {
			return true;
		}
	}
	return false;
}

static const uint8_t basic_frame[] = {
	0xF4, 0xF3, 0xF2, 0xF1, 0x0D, 0x00, 0x02, 0xAA, 0x03, 0x4E, 0x00, 0x3C,
	0x00, 0x00, 0x39, 0x00, 0x00, 0x55, 0x00, 0xF8, 0xF7, 0xF6, 0xF5,
};

/* LD2410B engineering frame: 9+9 gate energies, light value, OUT state. */
static const uint8_t eng_frame[] = {
	0xF4, 0xF3, 0xF2, 0xF1, 0x23, 0x00, 0x01, 0xAA, 0x03, 0x1E, 0x00, 0x3C, 0x00,
	0x00, 0x39, 0x00, 0x00, 0x08, 0x08, 0x3C, 0x22, 0x05, 0x03, 0x03, 0x04, 0x03,
	0x06, 0x05, 0x00, 0x00, 0x39, 0x10, 0x13, 0x06, 0x06, 0x08, 0x04, 0x57, 0x01,
	0x55, 0x00, 0xF8, 0xF7, 0xF6, 0xF5,
};

static void fake_ack(uint16_t cmd, const uint8_t *data, size_t len)
{
	uint8_t f[64];
	size_t n = 0;
	uint16_t intra = 4 + len;

	f[n++] = 0xFD; f[n++] = 0xFC; f[n++] = 0xFB; f[n++] = 0xFA;
	f[n++] = intra & 0xFF; f[n++] = intra >> 8;
	f[n++] = cmd & 0xFF; f[n++] = 0x01;
	f[n++] = fake_status & 0xFF; f[n++] = fake_status >> 8;
	if (len) {
		memcpy(&f[n], data, len);
		n += len;
	}
	f[n++] = 0x04; f[n++] = 0x03; f[n++] = 0x02; f[n++] = 0x01;
	if (fake_report_first) {
		uart_emul_put_rx_data(uart, basic_frame, sizeof(basic_frame));
	}
	if (fake_cut_report) {
		/* Seen on hardware: a report is cut short by the ACK */
		uart_emul_put_rx_data(uart, basic_frame, 15);
	}
	if (fake_stale_ack) {
		static const uint8_t stale[] = {0xFD, 0xFC, 0xFB, 0xFA, 0x04, 0x00, 0x62,
						0x01, 0x00, 0x00, 0x04, 0x03, 0x02, 0x01};

		uart_emul_put_rx_data(uart, stale, sizeof(stale));
	}
	uart_emul_put_rx_data(uart, f, n);
}

/* Ways the real sensor was seen to answer "end configuration" */
enum { END_NORMAL, END_MERGED, END_NO_ACK, END_FAILURE_STATUS };

static bool fake_end(void)
{
	/* ACK whose last byte is merged with the first byte of a report */
	static const uint8_t merged[] = {0xFD, 0xFC, 0xFB, 0xFA, 0x04, 0x00, 0xFE, 0x01,
					 0x00, 0x00, 0x04, 0x03, 0x02, 0xF5};
	static const uint8_t refused[] = {0xFD, 0xFC, 0xFB, 0xFA, 0x04, 0x00, 0xFE, 0x01,
					  0x01, 0x00, 0x04, 0x03, 0x02, 0x01};

	switch (fake_end_mode) {
	case END_MERGED:
		uart_emul_put_rx_data(uart, merged, sizeof(merged));
		uart_emul_put_rx_data(uart, &basic_frame[1], sizeof(basic_frame) - 1);
		return true;
	case END_NO_ACK:
		uart_emul_put_rx_data(uart, basic_frame, sizeof(basic_frame));
		return true;
	case END_FAILURE_STATUS:
		uart_emul_put_rx_data(uart, refused, sizeof(refused));
		uart_emul_put_rx_data(uart, basic_frame, sizeof(basic_frame));
		return true;
	default:
		return false;
	}
}

/* Seen on hardware at 9600 baud: the sensor restarts while it sends the ACK,
 * the ACK is cut short, and about a second later the sensor sends again.
 */
enum {
	RESTART_NORMAL,
	RESTART_CUT_THEN_REPORTS,
	RESTART_CUT_THEN_OTHER_RATE,
	RESTART_CUT_THEN_SILENCE,
};

static void fake_boot_done(struct k_work *work)
{
	/* What a host sees of a sensor that sends at another baud rate */
	static const uint8_t noise[40] = {0x9E, 0x66, 0x18, 0x7E, 0x98, 0xE6, 0x06, 0x80};

	if (fake_restart_mode == RESTART_CUT_THEN_REPORTS) {
		uart_emul_put_rx_data(uart, basic_frame, sizeof(basic_frame));
	} else if (fake_restart_mode == RESTART_CUT_THEN_OTHER_RATE) {
		uart_emul_put_rx_data(uart, noise, sizeof(noise));
	}
}

static K_WORK_DELAYABLE_DEFINE(fake_boot, fake_boot_done);

static bool fake_restart(void)
{
	static const uint8_t cut[] = {0xFD, 0xFC, 0xFB, 0xFA, 0x04, 0x00, 0xA3, 0x01,
				      0x00, 0x00, 0x04, 0x03, 0x02};

	if (fake_restart_mode == RESTART_NORMAL) {
		return false;
	}
	/* Only the first command reaches the sensor, the rest arrive while it boots */
	if (!k_work_delayable_is_pending(&fake_boot)) {
		uart_emul_put_rx_data(uart, cut, sizeof(cut));
		k_work_schedule(&fake_boot, K_MSEC(1300));
	}
	return true;
}

static void fake_on_tx(const struct device *dev, size_t size, void *user)
{
	static const uint8_t footer[] = {0x04, 0x03, 0x02, 0x01};

	txlen += uart_emul_get_tx_data(dev, &txbuf[txlen], sizeof(txbuf) - txlen);
	if (txlen < 12 || memcmp(&txbuf[txlen - 4], footer, 4) != 0) {
		return;
	}

	uint16_t cmd = txbuf[6] | (txbuf[7] << 8);

	last_cmd_len = MIN(txlen, sizeof(last_cmd));
	memcpy(last_cmd, txbuf, last_cmd_len);
	if (cmd == 0x0060 || cmd == 0x0064 || cmd == 0x00AA) {
		memcpy(last_write, txbuf, last_cmd_len);
	}
	if (cmd_log_n < ARRAY_SIZE(cmd_log)) {
		cmd_log[cmd_log_n++] = cmd;
	}
	txlen = 0;
	cmds_seen++;
	if (fake_silent) {
		return;
	}
	if (fake_ignore > 0) {
		fake_ignore--;
		return;
	}
	if (cmd == 0x00FE && fake_end()) {
		return;
	}
	if (cmd == 0x00A3 && fake_restart()) {
		return;
	}
	switch (cmd) {
	case 0x00FF:
		fake_ack(cmd, (const uint8_t[]){0x01, 0x00, 0x40, 0x00}, 4);
		break;
	case 0x0061:
		fake_ack(cmd, fake_params, sizeof(fake_params));
		break;
	case 0x00A0:
		fake_ack(cmd, (const uint8_t[]){0x00, 0x01, 0x07, 0x01, 0x16, 0x15, 0x09, 0x22}, 8);
		break;
	case 0x00A5:
		fake_ack(cmd, (const uint8_t[]){0x8F, 0x27, 0x2E, 0xB8, 0x0F, 0x65}, 6);
		break;
	case 0x00AB:
		fake_ack(cmd, (const uint8_t[]){fake_resolution, 0x00}, 2);
		break;
	case 0x00AE:
		fake_ack(cmd, (const uint8_t[]){0x01, 0x80, 0x01, 0x00}, 4);
		break;
	default:
		fake_ack(cmd, NULL, 0);
		break;
	}
}

/* ---- report callback --------------------------------------------------- */

static atomic_t n_frames;
static struct ld2410_frame last;
static void *last_user;

static void on_data(const struct ld2410_frame *f, void *user)
{
	last = *f;
	last_user = user;
	atomic_inc(&n_frames);
}

static void before(void *fixture)
{
	fake_silent = false;
	fake_status = 0;
	fake_report_first = false;
	fake_cut_report = false;
	fake_ignore = 0;
	fake_stale_ack = false;
	fake_end_mode = END_NORMAL;
	memcpy(fake_params, default_params, sizeof(fake_params));
	fake_resolution = 0x01;
	cmd_log_n = 0;
	memset(last_write, 0, sizeof(last_write));
	fake_restart_mode = RESTART_NORMAL;
	(void)k_work_cancel_delayable(&fake_boot);
	txlen = 0;
	cmds_seen = 0;
	k_msleep(50);
	atomic_set(&n_frames, 0);
	memset(&last, 0, sizeof(last));
}

static void *setup(void)
{
	zassert_true(device_is_ready(sensor));
	uart_emul_callback_tx_data_ready_set(uart, fake_on_tx, NULL);
	zassert_ok(ld2410_register_callback(sensor, on_data, (void *)0x1234));
	return NULL;
}

ZTEST_SUITE(ld2410_driver, NULL, setup, before, NULL, NULL);

/* ---- tests ------------------------------------------------------------- */

ZTEST(ld2410_driver, test_basic_report_reaches_callback)
{
	uart_emul_put_rx_data(uart, basic_frame, sizeof(basic_frame));
	k_msleep(50);
	zassert_equal(atomic_get(&n_frames), 1);
	zassert_equal(last_user, (void *)0x1234);
	zassert_equal(last.type, LD2410_DATA_BASIC);
	zassert_equal(last.target.state, LD2410_TARGET_BOTH);
	zassert_equal(last.target.moving_distance_cm, 78);
	zassert_equal(last.target.moving_energy, 60);
	zassert_equal(last.target.static_distance_cm, 0);
	zassert_equal(last.target.static_energy, 57);
	zassert_equal(last.target.detection_distance_cm, 0);
}

ZTEST(ld2410_driver, test_engineering_report)
{
	uart_emul_put_rx_data(uart, eng_frame, sizeof(eng_frame));
	k_msleep(50);
	zassert_equal(atomic_get(&n_frames), 1);
	zassert_equal(last.type, LD2410_DATA_ENGINEERING);
	zassert_equal(last.engineering.max_moving_gate, 8);
	zassert_equal(last.engineering.moving_energy[0], 0x3C);
	zassert_equal(last.engineering.moving_energy[8], 0x05);
	zassert_equal(last.engineering.static_energy[0], 0x00);
	zassert_equal(last.engineering.static_energy[8], 0x04);
	zassert_equal(last.engineering.light_value, 0x57);
	zassert_equal(last.engineering.out_pin_state, 1);
}

ZTEST(ld2410_driver, test_garbage_and_split_frames)
{
	static const uint8_t junk[] = {0x00, 0xF4, 0xF3, 0x11, 0xFD, 0xFC, 0xF4, 0x55};

	uart_emul_put_rx_data(uart, junk, sizeof(junk));
	uart_emul_put_rx_data(uart, basic_frame, 7);
	k_msleep(20);
	uart_emul_put_rx_data(uart, &basic_frame[7], sizeof(basic_frame) - 7);
	k_msleep(50);
	zassert_equal(atomic_get(&n_frames), 1, "got %d", (int)atomic_get(&n_frames));
}

ZTEST(ld2410_driver, test_stream_of_reports)
{
	for (int i = 0; i < 200; i++) {
		zassert_equal(uart_emul_put_rx_data(uart, basic_frame, sizeof(basic_frame)),
			      sizeof(basic_frame));
		k_msleep(2);
	}
	k_msleep(50);
	zassert_equal(atomic_get(&n_frames), 200, "got %d", (int)atomic_get(&n_frames));
}

ZTEST(ld2410_driver, test_full_config_sequence)
{
	struct ld2410_firmware_version ver;
	struct ld2410_config_params p;
	struct ld2410_mac_addr mac;
	struct ld2410_aux_control aux;
	enum ld2410_distance_resolution res;

	zassert_ok(ld2410_config_enable(sensor));
	zassert_ok(ld2410_read_firmware_version(sensor, &ver));
	zassert_equal(ver.type, 0x0100);
	zassert_equal(ver.major, 0x01);
	zassert_equal(ver.minor, 0x07);
	zassert_equal(ver.build, 0x22091516);
	zassert_ok(ld2410_read_config(sensor, &p));
	zassert_equal(p.max_moving_gate, 8);
	zassert_equal(p.max_static_gate, 8);
	zassert_equal(p.moving_sensitivity[0], 50);
	zassert_equal(p.moving_sensitivity[8], 15);
	zassert_equal(p.static_sensitivity[2], 40);
	zassert_equal(p.static_sensitivity[8], 20);
	zassert_equal(p.no_one_duration_s, 5);
	zassert_ok(ld2410_get_mac_address(sensor, &mac));
	zassert_equal(mac.addr[0], 0x8F);
	zassert_equal(mac.addr[5], 0x65);
	zassert_ok(ld2410_get_distance_resolution(sensor, &res));
	zassert_equal(res, LD2410_RESOLUTION_0_20M);
	zassert_ok(ld2410_get_aux_control(sensor, &aux));
	zassert_equal(aux.light_mode, LD2410_AUX_LIGHT_BELOW);
	zassert_equal(aux.light_threshold, 0x80);
	zassert_equal(aux.out_polarity, LD2410_OUT_HIGH_DEFAULT);
	zassert_ok(ld2410_set_max_gate_and_duration(sensor, 8, 8, 5));
	zassert_ok(ld2410_set_gate_sensitivity(sensor, LD2410_ALL_GATES, 40, 30));
	zassert_ok(ld2410_set_distance_resolution(sensor, LD2410_RESOLUTION_0_75M));
	zassert_ok(ld2410_set_aux_control(sensor, &aux));
	zassert_ok(ld2410_bluetooth_set(sensor, true));
	zassert_ok(ld2410_bluetooth_set_password(sensor, "HiLink"));
	zassert_ok(ld2410_set_baud_rate(sensor, LD2410_BAUD_256000));
	zassert_ok(ld2410_engineering_mode_enable(sensor));
	zassert_ok(ld2410_engineering_mode_disable(sensor));
	zassert_ok(ld2410_factory_reset(sensor));
	zassert_ok(ld2410_config_end(sensor));
	zassert_equal(cmds_seen, 17);
}

/* The three ways the real sensor was seen to leave configuration mode
 * without a clean ACK. In each of them the session has ended.
 */
ZTEST(ld2410_driver, test_end_ack_merged_with_report)
{
	zassert_ok(ld2410_config_enable(sensor));
	fake_end_mode = END_MERGED;
	zassert_ok(ld2410_config_end(sensor));
	zassert_equal(cmds_seen, 2, "the merged ACK must be accepted without a retry");
	k_msleep(50);
	zassert_equal(atomic_get(&n_frames), 1, "the report behind the ACK must survive");
}

ZTEST(ld2410_driver, test_end_without_ack_but_reports)
{
	zassert_ok(ld2410_config_enable(sensor));
	fake_end_mode = END_NO_ACK;
	zassert_ok(ld2410_config_end(sensor));
	zassert_equal(cmds_seen, 2, "a report must end the wait without a retry");
}

ZTEST(ld2410_driver, test_end_refused_but_reports)
{
	zassert_ok(ld2410_config_enable(sensor));
	fake_end_mode = END_FAILURE_STATUS;
	zassert_ok(ld2410_config_end(sensor));
}

ZTEST(ld2410_driver, test_ack_behind_report_frame)
{
	struct ld2410_firmware_version ver;

	fake_report_first = true;
	zassert_ok(ld2410_config_enable(sensor));
	zassert_ok(ld2410_read_firmware_version(sensor, &ver));
	zassert_ok(ld2410_config_end(sensor));
	k_msleep(50);
	zassert_equal(atomic_get(&n_frames), 3);
}

ZTEST(ld2410_driver, test_no_answer_times_out_and_recovers)
{
	fake_silent = true;
	zassert_equal(ld2410_config_enable(sensor), -ETIMEDOUT);
	zassert_equal(cmds_seen, 1 + CONFIG_LD2410_CMD_RETRIES);
	fake_silent = false;
	/* The command lock must have been released by the failed enable. */
	zassert_ok(ld2410_config_enable(sensor));
	zassert_ok(ld2410_config_end(sensor));
}

ZTEST(ld2410_driver, test_failure_status)
{
	zassert_ok(ld2410_config_enable(sensor));
	fake_status = 1;
	zassert_equal(ld2410_engineering_mode_enable(sensor), -EIO);
	fake_status = 0;
	zassert_ok(ld2410_config_end(sensor));
}

static int cfg_fn(const struct device *dev, void *user)
{
	k_msleep(5);
	return ld2410_read_firmware_version(dev, user);
}

static K_SEM_DEFINE(worker_done, 0, 1);
static int worker_ret;

static void worker(void *a, void *b, void *c)
{
	struct ld2410_firmware_version ver;

	worker_ret = 0;
	for (int i = 0; i < 20 && worker_ret == 0; i++) {
		worker_ret = ld2410_configure(sensor, cfg_fn, &ver);
	}
	k_sem_give(&worker_done);
}
K_THREAD_STACK_DEFINE(worker_stack, 2048);
static struct k_thread worker_thread;

ZTEST(ld2410_driver, test_two_threads_using_configure)
{
	struct ld2410_firmware_version ver;
	int ret = 0;

	k_thread_create(&worker_thread, worker_stack, K_THREAD_STACK_SIZEOF(worker_stack), worker,
			NULL, NULL, NULL, k_thread_priority_get(k_current_get()), 0, K_NO_WAIT);
	for (int i = 0; i < 20 && ret == 0; i++) {
		ret = ld2410_configure(sensor, cfg_fn, &ver);
	}
	zassert_ok(k_sem_take(&worker_done, K_SECONDS(10)));
	zassert_ok(ret, "main thread ret %d", ret);
	zassert_ok(worker_ret, "worker ret %d", worker_ret);
}

ZTEST(ld2410_driver, test_no_out_gpio)
{
	zassert_equal(ld2410_out_pin_read(sensor), -ENOTSUP);
}

ZTEST(ld2410_driver, test_ack_after_truncated_report)
{
	struct ld2410_config_params p;

	fake_cut_report = true;
	for (int i = 0; i < 10; i++) {
		zassert_ok(ld2410_config_enable(sensor));
		zassert_ok(ld2410_read_config(sensor, &p));
		zassert_ok(ld2410_config_end(sensor));
	}
	/* No retry was needed: every ACK was found behind the broken report */
	zassert_equal(cmds_seen, 30);
}

ZTEST(ld2410_driver, test_missed_command_is_retried)
{
	fake_ignore = 1;
	zassert_ok(ld2410_config_enable(sensor));
	zassert_equal(cmds_seen, 2);
	zassert_ok(ld2410_config_end(sensor));
}

ZTEST(ld2410_driver, test_ack_for_other_command_is_skipped)
{
	struct ld2410_firmware_version ver;

	zassert_ok(ld2410_config_enable(sensor));
	fake_stale_ack = true;
	zassert_ok(ld2410_read_firmware_version(sensor, &ver));
	zassert_equal(ver.minor, 0x07);
	fake_stale_ack = false;
	zassert_ok(ld2410_config_end(sensor));
}

ZTEST(ld2410_driver, test_session_rules)
{
	zassert_equal(ld2410_config_end(sensor), -EPERM);
	zassert_ok(ld2410_config_enable(sensor));
	zassert_equal(ld2410_config_enable(sensor), -EALREADY);
	zassert_ok(ld2410_config_end(sensor));
	zassert_equal(ld2410_config_end(sensor), -EPERM);
}

static int restart_fn(const struct device *dev, void *user)
{
	return ld2410_restart(dev);
}

/* ---- sensor attributes -------------------------------------------------- */

static int attr_get(enum sensor_attribute attr)
{
	struct sensor_value v = {.val1 = -1, .val2 = -1};

	zassert_ok(sensor_attr_get(sensor, SENSOR_CHAN_ALL, attr, &v));
	zassert_equal(v.val2, 0);
	return v.val1;
}

static int attr_set(enum sensor_attribute attr, int value)
{
	struct sensor_value v = {.val1 = value};

	return sensor_attr_set(sensor, SENSOR_CHAN_ALL, attr, &v);
}

ZTEST(ld2410_driver, test_attr_get)
{
	zassert_equal(attr_get((enum sensor_attribute)LD2410_ATTR_MAX_MOVING_GATE), 8);
	zassert_equal(cmds_seen, 3, "enable, read, end");
	zassert_equal(attr_get((enum sensor_attribute)LD2410_ATTR_MAX_STATIC_GATE), 8);
	zassert_equal(attr_get((enum sensor_attribute)LD2410_ATTR_NO_ONE_DURATION), 5);
	zassert_equal(attr_get(LD2410_ATTR_MOVING_SENSITIVITY(0)), 50);
	zassert_equal(attr_get(LD2410_ATTR_MOVING_SENSITIVITY(8)), 15);
	zassert_equal(attr_get(LD2410_ATTR_STATIC_SENSITIVITY(3)), 40);
	zassert_equal(attr_get(LD2410_ATTR_STATIC_SENSITIVITY(8)), 20);
	zassert_equal(attr_get((enum sensor_attribute)LD2410_ATTR_DISTANCE_RESOLUTION), 20);
	fake_resolution = 0;
	zassert_equal(attr_get((enum sensor_attribute)LD2410_ATTR_DISTANCE_RESOLUTION), 75);
}

/* One field changes; the fields sent with it keep what the sensor has. */
ZTEST(ld2410_driver, test_attr_set)
{
	zassert_ok(attr_set((enum sensor_attribute)LD2410_ATTR_MAX_MOVING_GATE, 6));
	zassert_equal(cmds_seen, 4, "enable, read, write, end");
	zassert_equal(sys_get_le16(&last_write[6]), 0x0060);
	zassert_equal(sys_get_le32(&last_write[10]), 6);
	zassert_equal(sys_get_le32(&last_write[16]), 8);
	zassert_equal(sys_get_le32(&last_write[22]), 5);

	zassert_ok(attr_set((enum sensor_attribute)LD2410_ATTR_MAX_STATIC_GATE, 3));
	zassert_equal(sys_get_le32(&last_write[10]), 8);
	zassert_equal(sys_get_le32(&last_write[16]), 3);

	zassert_ok(attr_set((enum sensor_attribute)LD2410_ATTR_NO_ONE_DURATION, 600));
	zassert_equal(sys_get_le32(&last_write[10]), 8);
	zassert_equal(sys_get_le32(&last_write[16]), 8);
	zassert_equal(sys_get_le32(&last_write[22]), 600);

	zassert_ok(attr_set(LD2410_ATTR_MOVING_SENSITIVITY(4), 77));
	zassert_equal(sys_get_le16(&last_write[6]), 0x0064);
	zassert_equal(sys_get_le32(&last_write[10]), 4, "gate");
	zassert_equal(sys_get_le32(&last_write[16]), 77, "moving");
	zassert_equal(sys_get_le32(&last_write[22]), 30, "static stays");

	zassert_ok(attr_set(LD2410_ATTR_STATIC_SENSITIVITY(4), 11));
	zassert_equal(sys_get_le32(&last_write[10]), 4, "gate");
	zassert_equal(sys_get_le32(&last_write[16]), 20, "moving stays");
	zassert_equal(sys_get_le32(&last_write[22]), 11, "static");

	zassert_ok(attr_set((enum sensor_attribute)LD2410_ATTR_DISTANCE_RESOLUTION, 75));
	zassert_equal(sys_get_le16(&last_write[6]), 0x00AA);
	zassert_equal(sys_get_le16(&last_write[8]), 0x0000);
	zassert_ok(attr_set((enum sensor_attribute)LD2410_ATTR_DISTANCE_RESOLUTION, 20));
	zassert_equal(sys_get_le16(&last_write[8]), 0x0001);

	cmd_log_n = 0;
	zassert_ok(attr_set((enum sensor_attribute)LD2410_ATTR_ENGINEERING_MODE, 1));
	zassert_true(cmd_logged(0x0062));
	zassert_ok(attr_set((enum sensor_attribute)LD2410_ATTR_ENGINEERING_MODE, 0));
	zassert_true(cmd_logged(0x0063));
}

ZTEST(ld2410_driver, test_attr_refused_without_a_command)
{
	struct sensor_value v = {.val1 = 5};

	zassert_equal(sensor_attr_set(sensor, SENSOR_CHAN_PROX,
				      (enum sensor_attribute)LD2410_ATTR_MAX_MOVING_GATE, &v),
		      -ENOTSUP, "only SENSOR_CHAN_ALL");
	zassert_equal(sensor_attr_get(sensor, SENSOR_CHAN_PROX,
				      (enum sensor_attribute)LD2410_ATTR_ENGINEERING_MODE, &v),
		      -ENOTSUP);
	zassert_equal(attr_set(SENSOR_ATTR_SAMPLING_FREQUENCY, 10), -ENOTSUP);
	zassert_equal(attr_set(LD2410_ATTR_STATIC_SENSITIVITY(9), 10), -ENOTSUP);
	zassert_equal(attr_set((enum sensor_attribute)LD2410_ATTR_MAX_MOVING_GATE, 9), -EINVAL);
	zassert_equal(attr_set((enum sensor_attribute)LD2410_ATTR_MAX_STATIC_GATE, 1), -EINVAL);
	zassert_equal(attr_set((enum sensor_attribute)LD2410_ATTR_NO_ONE_DURATION, 65536),
		      -EINVAL);
	zassert_equal(attr_set(LD2410_ATTR_MOVING_SENSITIVITY(0), 101), -EINVAL);
	zassert_equal(attr_set(LD2410_ATTR_STATIC_SENSITIVITY(0), -1), -EINVAL);
	zassert_equal(attr_set((enum sensor_attribute)LD2410_ATTR_DISTANCE_RESOLUTION, 50),
		      -EINVAL);
	zassert_equal(attr_set((enum sensor_attribute)LD2410_ATTR_ENGINEERING_MODE, 2), -EINVAL);
	zassert_equal(cmds_seen, 0);
}

/* Inside a session of the calling thread the attribute uses that session. */
ZTEST(ld2410_driver, test_attr_inside_a_session)
{
	zassert_ok(ld2410_config_enable(sensor));
	zassert_equal(attr_get((enum sensor_attribute)LD2410_ATTR_NO_ONE_DURATION), 5);
	zassert_equal(cmds_seen, 2, "enable and read, no second enable, no end");
	zassert_ok(attr_set(LD2410_ATTR_MOVING_SENSITIVITY(2), 33));
	zassert_ok(ld2410_config_end(sensor));
	zassert_equal(cmds_seen, 5);
}

ZTEST(ld2410_driver, test_attr_engineering_mode_from_reports)
{
	struct sensor_value v;

	k_msleep(CONFIG_LD2410_REPORT_TIMEOUT_MS + 50);
	zassert_equal(sensor_attr_get(sensor, SENSOR_CHAN_ALL,
				      (enum sensor_attribute)LD2410_ATTR_ENGINEERING_MODE, &v),
		      -ENODATA, "no report, no answer");

	uart_emul_put_rx_data(uart, eng_frame, sizeof(eng_frame));
	k_msleep(20);
	zassert_equal(attr_get((enum sensor_attribute)LD2410_ATTR_ENGINEERING_MODE), 1);
	uart_emul_put_rx_data(uart, basic_frame, sizeof(basic_frame));
	k_msleep(20);
	zassert_equal(attr_get((enum sensor_attribute)LD2410_ATTR_ENGINEERING_MODE), 0);
	zassert_equal(cmds_seen, 0);
}

/* ---- settings from the devicetree --------------------------------------- */

ZTEST(ld2410_driver, test_dt_settings_nothing_to_write)
{
	zassert_equal(ld2410_apply_dt_settings(sensor), 0);
	zassert_false(cmd_logged(0x0060));
	zassert_false(cmd_logged(0x0064));
	zassert_false(cmd_logged(0x00AA));
	zassert_false(cmd_logged(0x00A3), "no restart");
	zassert_false(cmd_logged(0x0062), "engineering-mode is not in the devicetree");
}

ZTEST(ld2410_driver, test_dt_settings_one_gate_differs)
{
	fake_params[4 + 3] = 99; /* moving sensitivity of gate 3 */
	zassert_equal(ld2410_apply_dt_settings(sensor), 1);
	zassert_false(cmd_logged(0x0060));
	zassert_equal(sys_get_le16(&last_write[6]), 0x0064);
	zassert_equal(sys_get_le32(&last_write[10]), 3, "gate");
	zassert_equal(sys_get_le32(&last_write[16]), 30, "moving from the devicetree");
	zassert_equal(sys_get_le32(&last_write[22]), 40, "static");
}

ZTEST(ld2410_driver, test_dt_settings_gates_and_duration_differ)
{
	fake_params[2] = 6;      /* max moving gate */
	fake_params[22] = 0x1E;  /* unoccupied after 30 s */
	fake_params[13 + 8] = 7; /* static sensitivity of gate 8 */
	zassert_equal(ld2410_apply_dt_settings(sensor), 2);
	zassert_true(cmd_logged(0x0060));
	zassert_true(cmd_logged(0x0064));
}

/* A new resolution is written and the sensor restarted, then the rest follows. */
ZTEST(ld2410_driver, test_dt_settings_resolution_differs)
{
	fake_resolution = 0;
	zassert_equal(ld2410_apply_dt_settings(sensor), 1);
	zassert_equal(sys_get_le16(&last_write[6]), 0x00AA);
	zassert_equal(sys_get_le16(&last_write[8]), 0x0001, "20 cm");
	zassert_true(cmd_logged(0x00A3), "restart");
	zassert_true(cmd_logged(0x0061), "the other settings are still checked");
}

ZTEST(ld2410_driver, test_dt_settings_sensor_does_not_answer)
{
	fake_silent = true;
	zassert_equal(ld2410_apply_dt_settings(sensor), -ETIMEDOUT);
	fake_silent = false;
	/* the driver is not left locked or in a session */
	zassert_ok(ld2410_config_enable(sensor));
	zassert_ok(ld2410_config_end(sensor));
}

/* ---- OUT pin trigger ----------------------------------------------------- */

static const struct device *const sensor_out = DEVICE_DT_GET(DT_NODELABEL(ld2410_out));
static const struct gpio_dt_spec out_pin = GPIO_DT_SPEC_GET(DT_NODELABEL(ld2410_out), out_gpios);
static K_SEM_DEFINE(trig_sem, 0, 10);
static k_tid_t trig_thread;
static const struct sensor_trigger *trig_seen;
static const struct device *trig_dev;

static void on_trigger(const struct device *dev, const struct sensor_trigger *trig)
{
	trig_dev = dev;
	trig_seen = trig;
	trig_thread = k_current_get();
	k_sem_give(&trig_sem);
}

ZTEST(ld2410_driver, test_trigger_on_the_out_pin)
{
	static const struct sensor_trigger trig = {
		.type = SENSOR_TRIG_NEAR_FAR,
		.chan = SENSOR_CHAN_PROX,
	};
	static const struct sensor_trigger other = {
		.type = SENSOR_TRIG_DATA_READY,
		.chan = SENSOR_CHAN_PROX,
	};

	zassert_true(device_is_ready(sensor_out));
	zassert_ok(gpio_emul_input_set(out_pin.port, out_pin.pin, 0));
	k_sem_reset(&trig_sem);

	zassert_equal(sensor_trigger_set(sensor, &trig, on_trigger), -ENOTSUP,
		      "this sensor has no out-gpios");
	zassert_equal(sensor_trigger_set(sensor_out, &other, on_trigger), -ENOTSUP);
	zassert_ok(sensor_trigger_set(sensor_out, &trig, on_trigger));

	/* presence begins */
	zassert_ok(gpio_emul_input_set(out_pin.port, out_pin.pin, 1));
	zassert_ok(k_sem_take(&trig_sem, K_MSEC(100)));
	zassert_equal(trig_dev, sensor_out);
	zassert_equal(trig_seen, &trig);
	zassert_not_equal(trig_thread, k_current_get(), "the handler runs on a thread");
	zassert_equal(ld2410_out_pin_read(sensor_out), 1);

	/* presence ends */
	zassert_ok(gpio_emul_input_set(out_pin.port, out_pin.pin, 0));
	zassert_ok(k_sem_take(&trig_sem, K_MSEC(100)));
	zassert_equal(k_sem_take(&trig_sem, K_MSEC(50)), -EAGAIN, "once per edge");

	/* switched off */
	zassert_ok(sensor_trigger_set(sensor_out, &trig, NULL));
	zassert_ok(gpio_emul_input_set(out_pin.port, out_pin.pin, 1));
	zassert_equal(k_sem_take(&trig_sem, K_MSEC(50)), -EAGAIN);
	zassert_ok(gpio_emul_input_set(out_pin.port, out_pin.pin, 0));
}

/* The command goes out through the UART interrupt: whole and in order. */
ZTEST(ld2410_driver, test_command_frame_on_the_wire)
{
	static const uint8_t expected[] = {
		0xFD, 0xFC, 0xFB, 0xFA, 0x14, 0x00, 0x60, 0x00,
		0x00, 0x00, 0x08, 0x00, 0x00, 0x00,
		0x01, 0x00, 0x08, 0x00, 0x00, 0x00,
		0x02, 0x00, 0x05, 0x00, 0x00, 0x00,
		0x04, 0x03, 0x02, 0x01,
	};

	zassert_ok(ld2410_config_enable(sensor));
	zassert_ok(ld2410_set_max_gate_and_duration(sensor, 8, 8, 5));
	zassert_equal(last_cmd_len, sizeof(expected));
	zassert_mem_equal(last_cmd, expected, sizeof(expected));
	zassert_ok(ld2410_config_end(sensor));
}

/* The waits end when the proof arrives, not when their time is up. */
ZTEST(ld2410_driver, test_end_wait_ends_on_the_report)
{
	int64_t t0;

	zassert_ok(ld2410_config_enable(sensor));
	fake_end_mode = END_FAILURE_STATUS;
	t0 = k_uptime_get();
	zassert_ok(ld2410_config_end(sensor));
	zassert_true(k_uptime_get() - t0 < CONFIG_LD2410_END_REPORT_WAIT_MS / 2,
		     "took %lld ms", k_uptime_get() - t0);
}

ZTEST(ld2410_driver, test_restart_wait_ends_when_the_sensor_sends)
{
	int64_t took;

	for (int mode = RESTART_CUT_THEN_REPORTS; mode <= RESTART_CUT_THEN_OTHER_RATE; mode++) {
		int64_t t0;

		zassert_ok(ld2410_config_enable(sensor));
		fake_restart_mode = mode;
		t0 = k_uptime_get();
		zassert_ok(ld2410_restart(sensor));
		took = k_uptime_get() - t0;
		/* the fake sensor sends again 1300 ms after the command */
		zassert_true(took >= 1300 && took < 1500, "mode %d took %lld ms", mode, took);
		fake_restart_mode = RESTART_NORMAL;
		k_msleep(50);
	}
}

/* ld2410_configure_async() */
static K_SEM_DEFINE(async_done, 0, 10);
static int async_result;
static const struct device *async_dev;
static void *async_user;
static k_tid_t async_thread;

static void on_async_done(const struct device *dev, int result, void *user)
{
	async_dev = dev;
	async_result = result;
	async_user = user;
	async_thread = k_current_get();
	k_sem_give(&async_done);
}

static int async_read_fn(const struct device *dev, void *user)
{
	return ld2410_read_firmware_version(dev, user);
}

static int async_slow_fn(const struct device *dev, void *user)
{
	k_msleep(100);
	return -ECANCELED;
}

ZTEST(ld2410_driver, test_configure_async)
{
	struct ld2410_firmware_version ver = {0};

	k_sem_reset(&async_done);
	zassert_equal(ld2410_configure_async(sensor, NULL, NULL, on_async_done, NULL), -EINVAL);

	zassert_ok(ld2410_configure_async(sensor, async_read_fn, &ver, on_async_done,
					  (void *)0x55));
	zassert_ok(k_sem_take(&async_done, K_MSEC(1000)));
	zassert_ok(async_result);
	zassert_equal(async_dev, sensor);
	zassert_equal(async_user, (void *)0x55);
	zassert_not_equal(async_thread, k_current_get(), "must not run on the caller");
	zassert_equal(ver.major, 1);
	zassert_equal(cmds_seen, 3, "enable, read, end");
}

ZTEST(ld2410_driver, test_configure_async_busy_and_error)
{
	k_sem_reset(&async_done);
	zassert_ok(ld2410_configure_async(sensor, async_slow_fn, NULL, on_async_done, NULL));
	zassert_equal(ld2410_configure_async(sensor, async_slow_fn, NULL, on_async_done, NULL),
		      -EBUSY);
	zassert_ok(k_sem_take(&async_done, K_MSEC(1000)));
	zassert_equal(async_result, -ECANCELED, "the result of config_fn is passed on");

	/* free again, also without a completion callback */
	zassert_ok(ld2410_configure_async(sensor, async_slow_fn, NULL, NULL, NULL));
	k_msleep(300);
	zassert_ok(ld2410_configure_async(sensor, async_read_fn,
					  &(struct ld2410_firmware_version){0},
					  on_async_done, NULL));
	zassert_ok(k_sem_take(&async_done, K_MSEC(1000)));
	zassert_ok(async_result);
}

/* The ACK to "restart" is cut short, then the sensor sends reports again. */
ZTEST(ld2410_driver, test_restart_ack_cut_then_reports)
{
	zassert_ok(ld2410_config_enable(sensor));
	fake_restart_mode = RESTART_CUT_THEN_REPORTS;
	zassert_ok(ld2410_restart(sensor));
	/* the session is over */
	zassert_equal(ld2410_config_end(sensor), -EPERM);
}

/* Same after a baud rate change: the sensor sends at a rate the host cannot read. */
ZTEST(ld2410_driver, test_restart_ack_cut_then_other_rate)
{
	zassert_ok(ld2410_config_enable(sensor));
	fake_restart_mode = RESTART_CUT_THEN_OTHER_RATE;
	zassert_ok(ld2410_restart(sensor));
	zassert_equal(ld2410_config_end(sensor), -EPERM);
	k_msleep(50);
}

/* A sensor that stays silent has not been shown to restart. */
ZTEST(ld2410_driver, test_restart_ack_cut_then_silence)
{
	zassert_ok(ld2410_config_enable(sensor));
	fake_restart_mode = RESTART_CUT_THEN_SILENCE;
	zassert_equal(ld2410_restart(sensor), -ETIMEDOUT);
	fake_restart_mode = RESTART_NORMAL;
	zassert_ok(ld2410_config_end(sensor));
}

/* Outside a configuration session reports flow all the time and prove nothing. */
ZTEST(ld2410_driver, test_restart_without_session_needs_ack)
{
	fake_restart_mode = RESTART_CUT_THEN_REPORTS;
	zassert_equal(ld2410_restart(sensor), -ETIMEDOUT);
	k_msleep(500);
}

ZTEST(ld2410_driver, test_restart_ends_session)
{
	/* enable + restart, and no end-config after the restart */
	zassert_ok(ld2410_configure(sensor, restart_fn, NULL));
	zassert_equal(cmds_seen, 2);
	zassert_equal(ld2410_config_end(sensor), -EPERM);
	/* The lock was released */
	zassert_ok(ld2410_config_enable(sensor));
	zassert_ok(ld2410_config_end(sensor));
}

ZTEST(ld2410_driver, test_argument_validation)
{
	zassert_equal(ld2410_set_max_gate_and_duration(sensor, 1, 8, 5), -EINVAL);
	zassert_equal(ld2410_set_max_gate_and_duration(sensor, 8, 9, 5), -EINVAL);
	zassert_equal(ld2410_set_gate_sensitivity(sensor, 9, 50, 50), -EINVAL);
	zassert_equal(ld2410_set_gate_sensitivity(sensor, 0, 101, 50), -EINVAL);
	zassert_equal(ld2410_set_baud_rate(sensor, 0), -EINVAL);
	zassert_equal(ld2410_set_baud_rate(sensor, 9), -EINVAL);
	zassert_equal(ld2410_bluetooth_set_password(sensor, "short"), -EINVAL);
	zassert_equal(ld2410_read_config(sensor, NULL), -EINVAL);
	zassert_equal(ld2410_configure(sensor, NULL, NULL), -EINVAL);
	zassert_equal(cmds_seen, 0);
}

ZTEST(ld2410_driver, test_sensor_api)
{
	struct sensor_value v;

	/* before() waited long enough for older reports to expire */
	k_msleep(CONFIG_LD2410_REPORT_TIMEOUT_MS + 50);
	zassert_equal(sensor_sample_fetch(sensor), -ENODATA);
	/* Nothing was ever fetched, so there is nothing to read */
	zassert_equal(sensor_channel_get(sensor, SENSOR_CHAN_PROX, &v), -ENODATA);

	uart_emul_put_rx_data(uart, basic_frame, sizeof(basic_frame));
	k_msleep(50);
	zassert_ok(sensor_sample_fetch(sensor));

	zassert_ok(sensor_channel_get(sensor, SENSOR_CHAN_PROX, &v));
	zassert_equal(v.val1, 1);
	zassert_ok(sensor_channel_get(sensor, SENSOR_CHAN_DISTANCE, &v));
	zassert_equal(v.val1, 0);
	zassert_equal(v.val2, 0);
	zassert_ok(sensor_channel_get(sensor, (enum sensor_channel)LD2410_CHAN_TARGET_STATE, &v));
	zassert_equal(v.val1, LD2410_TARGET_BOTH);
	zassert_ok(sensor_channel_get(sensor, (enum sensor_channel)LD2410_CHAN_MOVING_DISTANCE,
				      &v));
	zassert_equal(v.val1, 0);
	zassert_equal(v.val2, 780000);
	zassert_ok(sensor_channel_get(sensor, (enum sensor_channel)LD2410_CHAN_MOVING_ENERGY, &v));
	zassert_equal(v.val1, 60);
	zassert_ok(sensor_channel_get(sensor, (enum sensor_channel)LD2410_CHAN_STATIC_ENERGY, &v));
	zassert_equal(v.val1, 57);
	zassert_equal(sensor_channel_get(sensor, SENSOR_CHAN_AMBIENT_TEMP, &v), -ENOTSUP);
}

ZTEST(ld2410_driver, test_latest_frame_and_callback_removal)
{
	struct ld2410_frame f;

	zassert_ok(ld2410_register_callback(sensor, NULL, NULL));
	uart_emul_put_rx_data(uart, eng_frame, sizeof(eng_frame));
	k_msleep(50);
	zassert_equal(atomic_get(&n_frames), 0);
	zassert_ok(ld2410_get_latest_frame(sensor, &f));
	zassert_equal(f.type, LD2410_DATA_ENGINEERING);
	zassert_equal(ld2410_get_latest_frame(sensor, NULL), -EINVAL);
	zassert_ok(ld2410_register_callback(sensor, on_data, (void *)0x1234));
}

ZTEST(ld2410_driver, test_host_baud_rate)
{
	struct uart_config cfg;

	zassert_equal(ld2410_baud_rate_to_bps(LD2410_BAUD_256000), 256000);
	zassert_equal(ld2410_baud_rate_to_bps(0), 0);
	zassert_ok(ld2410_set_host_baud_rate(sensor, 115200));
	zassert_ok(uart_config_get(uart, &cfg));
	zassert_equal(cfg.baudrate, 115200);
}
