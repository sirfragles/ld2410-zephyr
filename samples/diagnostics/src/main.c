/*
 * Copyright (c) 2024 Matthew Macdonald-Wallace
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/* Hardware check for an LD2410 sensor: finds the baud rate the sensor uses,
 * runs every read command, writes the settings back unchanged, checks
 * engineering mode and stresses the command path while reports stream.
 * The whole cycle repeats, so the log can be captured at any time.
 */

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/printk.h>

#include <ld2410/ld2410.h>

static const struct device *const sensor = DEVICE_DT_GET_ANY(hilink_ld2410);

/* Rate of the host UART; starts at current-speed from the devicetree */
static uint32_t host_baud = DT_PROP(DT_BUS(DT_COMPAT_GET_ANY_STATUS_OKAY(hilink_ld2410)),
				    current_speed);

static atomic_t n_basic, n_eng;
static int pass, fail;

static void on_data(const struct ld2410_frame *f, void *user)
{
	ARG_UNUSED(user);
	atomic_inc(f->type == LD2410_DATA_ENGINEERING ? &n_eng : &n_basic);
}

static void check(const char *name, bool ok, int ret)
{
	printk("%s  %s (ret=%d)\n", ok ? "PASS" : "FAIL", name, ret);
	if (ok) {
		pass++;
	} else {
		fail++;
	}
}

static void count_frames(int ms, int *basic, int *eng)
{
	atomic_set(&n_basic, 0);
	atomic_set(&n_eng, 0);
	k_msleep(ms);
	*basic = atomic_get(&n_basic);
	*eng = atomic_get(&n_eng);
}

static void print_latest(void)
{
	struct ld2410_frame f;

	if (ld2410_get_latest_frame(sensor, &f) != 0) {
		printk("  no recent report\n");
		return;
	}
	printk("  [%s] moving %u cm (E%u), stationary %u cm (E%u), detection %u cm\n",
	       ld2410_target_state_str(f.target.state), f.target.moving_distance_cm,
	       f.target.moving_energy, f.target.static_distance_cm, f.target.static_energy,
	       f.target.detection_distance_cm);
	if (f.type != LD2410_DATA_ENGINEERING) {
		return;
	}
	printk("  light %u, OUT %u, moving energy per gate:", f.engineering.light_value,
	       f.engineering.out_pin_state);
	for (int i = 0; i < LD2410_MAX_GATES; i++) {
		printk(" %u", f.engineering.moving_energy[i]);
	}
	printk("\n  stationary energy per gate:");
	for (int i = 0; i < LD2410_MAX_GATES; i++) {
		printk(" %u", f.engineering.static_energy[i]);
	}
	printk("\n");
}

/* True when the sensor reports, or at least answers, at the current rate */
static bool sensor_alive(void)
{
	int basic, eng;

	count_frames(1200, &basic, &eng);
	if (basic + eng > 0) {
		return true;
	}
	/* No reports: the sensor may have been left in configuration mode */
	if (ld2410_config_enable(sensor) == 0) {
		ld2410_config_end(sensor);
		return true;
	}
	return false;
}

/* Returns the baud rate at which the sensor answers, or 0 */
static uint32_t find_baud(void)
{
	/* 250000 is the closest rate some UARTs offer to the default 256000 */
	static const uint32_t rates[] = {256000, 250000, 115200, 57600, 38400,
					 19200, 9600, 230400, 460800};

	if (sensor_alive()) {
		printk("baud %u: sensor answers\n", host_baud);
		return host_baud;
	}
	for (size_t i = 0; i < ARRAY_SIZE(rates); i++) {
		int ret = ld2410_set_host_baud_rate(sensor, rates[i]);

		if (ret) {
			printk("baud %u: not supported by this UART (%d)\n", rates[i], ret);
			continue;
		}
		host_baud = rates[i];
		if (sensor_alive()) {
			printk("baud %u: sensor answers\n", rates[i]);
			return rates[i];
		}
		printk("baud %u: no answer\n", rates[i]);
	}
	return 0;
}

static int change_baud_fn(const struct device *dev, void *user)
{
	int ret = ld2410_set_baud_rate(dev, *(enum ld2410_baud_rate *)user);

	return ret ? ret : ld2410_restart(dev);
}

static void change_sensor_baud(uint32_t current)
{
	uint32_t target = CONFIG_DIAG_SET_SENSOR_BAUD;
	enum ld2410_baud_rate sel = 0;
	int basic, eng, ret;

	if (target == 0 || target == current) {
		return;
	}
	for (int i = LD2410_BAUD_9600; i <= LD2410_BAUD_460800; i++) {
		if (ld2410_baud_rate_to_bps(i) == target) {
			sel = i;
		}
	}
	if (sel == 0) {
		printk("CONFIG_DIAG_SET_SENSOR_BAUD=%u is not a rate the sensor has\n", target);
		return;
	}
	ret = ld2410_configure(sensor, change_baud_fn, &sel);
	check("set sensor baud rate and restart", ret == 0, ret);
	if (ret != 0) {
		/* The sensor kept its rate: leave the host UART alone */
		return;
	}
	ret = ld2410_set_host_baud_rate(sensor, target);
	check("switch host UART", ret == 0, ret);
	if (ret == 0) {
		host_baud = target;
	}
	count_frames(3000, &basic, &eng);
	check("reports at the new baud rate", basic + eng > 0, basic + eng);
	if (host_baud == target) {
		printk("The sensor now uses %u baud: set current-speed = <%u> in the "
		       "devicetree\n", target, target);
	} else {
		printk("The sensor now uses %u baud, which this UART cannot do: the next "
		       "cycle searches for the closest rate that works\n", target);
	}
}

static int read_fw_fn(const struct device *dev, void *user)
{
	return ld2410_read_firmware_version(dev, user);
}

static int eng_off_fn(const struct device *dev, void *user)
{
	ARG_UNUSED(user);

	return ld2410_engineering_mode_disable(dev);
}

static void run_cycle(int cycle)
{
	struct ld2410_firmware_version ver = {0};
	struct ld2410_config_params p = {0};
	struct ld2410_mac_addr mac = {0};
	struct ld2410_aux_control aux = {0};
	enum ld2410_distance_resolution res = 0;
	struct sensor_value prox = {0}, dist = {0};
	int basic, eng, ret, bad = 0;
	int64_t t0;

	pass = fail = 0;
	printk("\n===== LD2410 diagnostics, cycle %d =====\n", cycle);

	uint32_t baud = find_baud();

	check("sensor answers on UART", baud != 0, 0);
	if (baud == 0) {
		printk("RESULT cycle %d: no communication. Check power (5 V), TX/RX wiring "
		       "and that the module is an LD2410/B/C.\n", cycle);
		return;
	}
	change_sensor_baud(baud);

	count_frames(2000, &basic, &eng);
	check("reports received (about 10 per second)", basic + eng >= 10, basic + eng);
	print_latest();

	ret = sensor_sample_fetch(sensor);
	check("sensor API: sample_fetch", ret == 0, ret);
	ret = sensor_channel_get(sensor, SENSOR_CHAN_PROX, &prox);
	ret = ret ? ret : sensor_channel_get(sensor, SENSOR_CHAN_DISTANCE, &dist);
	check("sensor API: channel_get", ret == 0, ret);
	printk("  presence %d, distance %d.%02d m, OUT pin %d\n", prox.val1, dist.val1,
	       dist.val2 / 10000, ld2410_out_pin_read(sensor));

	ret = ld2410_config_enable(sensor);
	check("config_enable", ret == 0, ret);
	ret = ld2410_config_enable(sensor);
	check("second config_enable is refused", ret == -EALREADY, ret);

	ret = ld2410_read_firmware_version(sensor, &ver);
	check("read_firmware_version", ret == 0, ret);
	printk("  firmware V%x.%02x.%08x (type 0x%04x)\n", ver.major, ver.minor, ver.build,
	       ver.type);

	ret = ld2410_read_config(sensor, &p);
	check("read_config", ret == 0, ret);
	printk("  max gate: moving %u, stationary %u; unoccupied after %u s\n  moving sens:",
	       p.max_moving_gate, p.max_static_gate, p.no_one_duration_s);
	for (int i = 0; i < LD2410_MAX_GATES; i++) {
		printk(" %u", p.moving_sensitivity[i]);
	}
	printk("\n  stationary sens:");
	for (int i = 0; i < LD2410_MAX_GATES; i++) {
		printk(" %u", p.static_sensitivity[i]);
	}
	printk("\n");

	ret = ld2410_get_mac_address(sensor, &mac);
	check("get_mac_address", ret == 0, ret);
	printk("  MAC %02x:%02x:%02x:%02x:%02x:%02x\n", mac.addr[0], mac.addr[1], mac.addr[2],
	       mac.addr[3], mac.addr[4], mac.addr[5]);

	ret = ld2410_get_distance_resolution(sensor, &res);
	check("get_distance_resolution", ret == 0, ret);
	printk("  %s per gate\n", res == LD2410_RESOLUTION_0_20M ? "0.20 m" : "0.75 m");

	ret = ld2410_get_aux_control(sensor, &aux);
	check("get_aux_control", ret == 0, ret);
	printk("  light mode %d, threshold %u, OUT polarity %d\n", aux.light_mode,
	       aux.light_threshold, aux.out_polarity);

	/* Write the settings just read back, so nothing changes in the sensor */
	if (p.max_moving_gate >= 2 && p.max_static_gate >= 2) {
		ret = ld2410_set_max_gate_and_duration(sensor, p.max_moving_gate,
						       p.max_static_gate, p.no_one_duration_s);
		check("set_max_gate_and_duration (same values)", ret == 0, ret);
		ret = ld2410_set_gate_sensitivity(sensor, 2, p.moving_sensitivity[2],
						  p.static_sensitivity[2]);
		check("set_gate_sensitivity (same values)", ret == 0, ret);
	}
	ret = ld2410_set_aux_control(sensor, &aux);
	check("set_aux_control (same values)", ret == 0, ret);
	ret = ld2410_set_max_gate_and_duration(sensor, 9, 9, 5);
	check("out-of-range gate is refused", ret == -EINVAL, ret);

	ret = ld2410_engineering_mode_enable(sensor);
	check("engineering_mode_enable", ret == 0, ret);
	ret = ld2410_config_end(sensor);
	check("config_end", ret == 0, ret);
	ret = ld2410_config_end(sensor);
	check("config_end without a session is refused", ret == -EPERM, ret);

	count_frames(2000, &basic, &eng);
	check("engineering reports received", eng >= 10 && basic == 0, eng);
	print_latest();

	ret = ld2410_configure(sensor, eng_off_fn, NULL);
	check("engineering_mode_disable", ret == 0, ret);
	count_frames(2000, &basic, &eng);
	check("basic reports again", basic >= 10 && eng == 0, basic);

	memset(&ver, 0, sizeof(ver));
	ret = ld2410_configure(sensor, read_fw_fn, &ver);
	check("ld2410_configure wrapper", ret == 0 && ver.build != 0, ret);

	t0 = k_uptime_get();
	for (int i = 0; i < 50; i++) {
		struct ld2410_config_params q;

		ret = ld2410_config_enable(sensor);
		if (ret == 0) {
			ret = ld2410_read_config(sensor, &q);
			if (ret == 0 && memcmp(&q, &p, sizeof(q)) != 0) {
				ret = -EBADMSG;
			}
			int end_ret = ld2410_config_end(sensor);

			ret = ret ? ret : end_ret;
		}
		if (ret) {
			printk("  stress iteration %d failed: %d\n", i, ret);
			bad++;
		}
		/* Let a few reports through between the sessions */
		k_msleep(i % 5 * 37);
	}
	printk("  50 sessions took %lld ms\n", k_uptime_get() - t0);
	check("50 config sessions while reports are streaming", bad == 0, bad);

	count_frames(2000, &basic, &eng);
	check("reports resume after the sessions", basic >= 10, basic);
	print_latest();

	printk("RESULT cycle %d: %d passed, %d failed\n", cycle, pass, fail);
}

int main(void)
{
	if (sensor == NULL || !device_is_ready(sensor)) {
		printk("LD2410 device not ready\n");
		return 0;
	}

	ld2410_register_callback(sensor, on_data, NULL);
	k_sleep(K_SECONDS(2));

	for (int cycle = 1;; cycle++) {
		run_cycle(cycle);
		k_sleep(K_SECONDS(5));
	}

	return 0;
}
