/*
 * Copyright (c) 2024 Matthew Macdonald-Wallace
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/* Reads the LD2410 through the generic Zephyr sensor API: channels, an
 * attribute and, when the OUT pin is wired, a trigger.
 */

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/sys/printk.h>

#include <ld2410/ld2410.h>

/* Thread context. Called when presence begins and when it ends. */
static void on_presence(const struct device *dev, const struct sensor_trigger *trig)
{
	ARG_UNUSED(trig);

	printk("OUT pin: %s\n", ld2410_out_pin_read(dev) > 0 ? "presence" : "nobody");
}

int main(void)
{
	static const struct sensor_trigger trig = {
		.type = SENSOR_TRIG_NEAR_FAR,
		.chan = SENSOR_CHAN_PROX,
	};
	struct sensor_value attr;
	const struct device *const sensor = DEVICE_DT_GET_ANY(hilink_ld2410);
	int ret;

	if (sensor == NULL || !device_is_ready(sensor)) {
		printk("LD2410 sensor not ready\n");
		return 0;
	}

	/* The sensor needs a moment after power-on */
	k_sleep(K_SECONDS(1));

	/* A sensor left in configuration mode, for example by a program that
	 * was reset in the middle of a session, sends no reports. Ending one
	 * empty session brings the reports back. This is the only call outside
	 * the sensor API in this sample.
	 */
	ret = ld2410_config_enable(sensor);
	if (ret == 0) {
		ret = ld2410_config_end(sensor);
	}
	if (ret) {
		printk("No answer from the sensor (%d): check wiring and baud rate\n", ret);
	}

	/* A setting of the sensor, read as an attribute */
	ret = sensor_attr_get(sensor, SENSOR_CHAN_ALL,
			      (enum sensor_attribute)LD2410_ATTR_NO_ONE_DURATION, &attr);
	if (ret == 0) {
		printk("Nobody is reported %d s after the last target\n", attr.val1);
	}

	/* -ENOTSUP without out-gpios in the devicetree */
	ret = sensor_trigger_set(sensor, &trig, on_presence);
	if (ret) {
		printk("No trigger on the OUT pin (%d)\n", ret);
	}

	while (true) {
		struct sensor_value presence, distance, state, energy;

		k_sleep(K_SECONDS(1));

		ret = sensor_sample_fetch(sensor);
		if (ret) {
			printk("No report from the sensor (%d)\n", ret);
			continue;
		}

		sensor_channel_get(sensor, SENSOR_CHAN_PROX, &presence);
		sensor_channel_get(sensor, SENSOR_CHAN_DISTANCE, &distance);
		sensor_channel_get(sensor, (enum sensor_channel)LD2410_CHAN_TARGET_STATE, &state);
		sensor_channel_get(sensor, (enum sensor_channel)LD2410_CHAN_STATIC_ENERGY, &energy);

		printk("presence %d, distance %.2f m, state %s, stationary energy %d\n",
		       presence.val1, sensor_value_to_double(&distance),
		       ld2410_target_state_str(state.val1), energy.val1);
	}

	return 0;
}
