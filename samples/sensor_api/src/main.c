/*
 * Copyright (c) 2024 Matthew Macdonald-Wallace
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/* Reads the LD2410 through the generic Zephyr sensor API only. */

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/sys/printk.h>

#include <ld2410/ld2410.h>

int main(void)
{
	const struct device *const sensor = DEVICE_DT_GET_ANY(hilink_ld2410);

	if (sensor == NULL || !device_is_ready(sensor)) {
		printk("LD2410 sensor not ready\n");
		return 0;
	}

	while (true) {
		struct sensor_value presence, distance, state, energy;
		int ret;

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
