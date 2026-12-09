/*
 * Copyright (c) 2024 Matthew Macdonald-Wallace
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/logging/log.h>

#include <ld2410/ld2410.h>

LOG_MODULE_REGISTER(app, LOG_LEVEL_INF);

static K_SEM_DEFINE(report_sem, 0, 1);
static struct k_spinlock report_lock;
static struct ld2410_frame report;

/* Called from the driver's RX thread about ten times per second: just hand
 * the report over to main().
 */
static void on_radar_data(const struct ld2410_frame *frame, void *user_data)
{
	ARG_UNUSED(user_data);

	K_SPINLOCK(&report_lock) {
		report = *frame;
	}
	k_sem_give(&report_sem);
}

/* Runs inside configuration mode */
static int read_sensor_info(const struct device *dev, void *user_data)
{
	struct ld2410_firmware_version ver;
	struct ld2410_config_params params;
	int ret;

	ARG_UNUSED(user_data);

	ret = ld2410_read_firmware_version(dev, &ver);
	if (ret) {
		return ret;
	}
	LOG_INF("Firmware V%x.%02x.%08x", ver.major, ver.minor, ver.build);

	ret = ld2410_read_config(dev, &params);
	if (ret) {
		return ret;
	}
	LOG_INF("Max gate: moving %u, stationary %u; unoccupied after %u s",
		params.max_moving_gate, params.max_static_gate,
		params.no_one_duration_s);

	/* Settings are stored in the sensor. To change them, for example:
	 *
	 *   ld2410_set_max_gate_and_duration(dev, 6, 6, 10);
	 *   ld2410_set_gate_sensitivity(dev, LD2410_ALL_GATES, 40, 30);
	 */

	return 0;
}

int main(void)
{
	const struct device *const sensor = DEVICE_DT_GET_ANY(hilink_ld2410);
	int ret;

	if (sensor == NULL || !device_is_ready(sensor)) {
		LOG_ERR("LD2410 sensor not ready");
		return 0;
	}

	/* The sensor needs a moment after power-on */
	k_sleep(K_SECONDS(1));

	ret = ld2410_configure(sensor, read_sensor_info, NULL);
	if (ret) {
		LOG_ERR("No answer from the sensor (%d): check wiring and baud rate", ret);
	}

	ld2410_register_callback(sensor, on_radar_data, NULL);

	while (true) {
		if (k_sem_take(&report_sem, K_SECONDS(2)) != 0) {
			LOG_WRN("No reports from the sensor");
			continue;
		}

		struct ld2410_target_data target;
		const struct ld2410_target_data *t = &target;

		K_SPINLOCK(&report_lock) {
			target = report.target;
		}

		LOG_INF("[%s] moving %u cm (E%u), stationary %u cm (E%u), OUT pin %d",
			ld2410_target_state_str(t->state),
			t->moving_distance_cm, t->moving_energy,
			t->static_distance_cm, t->static_energy,
			ld2410_out_pin_read(sensor));

		/* One line per second is enough for a demo */
		k_sleep(K_SECONDS(1));
	}

	return 0;
}
