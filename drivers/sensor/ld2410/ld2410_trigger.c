/*
 * Copyright (c) 2024 Matthew Macdonald-Wallace
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/* The OUT pin of the sensor as a sensor trigger */

#include <zephyr/logging/log.h>

#include "ld2410_priv.h"

LOG_MODULE_DECLARE(ld2410, CONFIG_LD2410_LOG_LEVEL);

/* Thread context: the handler may fetch a sample or send commands */
static void ld2410_trigger_process(const struct device *dev)
{
	struct ld2410_data *data = dev->data;
	sensor_trigger_handler_t handler;
	const struct sensor_trigger *trig;
	unsigned int key = irq_lock();

	handler = data->trig_handler;
	trig = data->trig;
	irq_unlock(key);

	if (handler) {
		handler(dev, trig);
	}
}

static void ld2410_trigger_gpio_cb(const struct device *port, struct gpio_callback *cb,
				   uint32_t pins)
{
	struct ld2410_data *data = CONTAINER_OF(cb, struct ld2410_data, trig_cb);

	ARG_UNUSED(port);
	ARG_UNUSED(pins);

#if defined(CONFIG_LD2410_TRIGGER_OWN_THREAD)
	k_sem_give(&data->trig_sem);
#else
	k_work_submit(&data->trig_work);
#endif
}

#if defined(CONFIG_LD2410_TRIGGER_OWN_THREAD)
static void ld2410_trigger_thread_fn(void *p1, void *p2, void *p3)
{
	const struct device *dev = p1;
	struct ld2410_data *data = dev->data;

	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while (true) {
		k_sem_take(&data->trig_sem, K_FOREVER);
		ld2410_trigger_process(dev);
	}
}
#else
static void ld2410_trigger_work_fn(struct k_work *work)
{
	struct ld2410_data *data = CONTAINER_OF(work, struct ld2410_data, trig_work);

	ld2410_trigger_process(data->dev);
}
#endif

int ld2410_trigger_set(const struct device *dev, const struct sensor_trigger *trig,
		       sensor_trigger_handler_t handler)
{
	const struct ld2410_config *config = dev->config;
	struct ld2410_data *data = dev->data;
	unsigned int key;
	int ret;

	if (!config->has_out_gpio) {
		return -ENOTSUP;
	}

	if (!trig || trig->type != SENSOR_TRIG_NEAR_FAR ||
	    (trig->chan != SENSOR_CHAN_PROX && trig->chan != SENSOR_CHAN_ALL)) {
		return -ENOTSUP;
	}

	ret = gpio_pin_interrupt_configure_dt(&config->out_gpio, GPIO_INT_DISABLE);
	if (ret) {
		return ret;
	}

	key = irq_lock();
	data->trig_handler = handler;
	data->trig = trig;
	irq_unlock(key);

	if (!handler) {
		return 0;
	}

	/* Both edges: presence that begins and presence that ends */
	return gpio_pin_interrupt_configure_dt(&config->out_gpio, GPIO_INT_EDGE_BOTH);
}

int ld2410_trigger_init(const struct device *dev)
{
	const struct ld2410_config *config = dev->config;
	struct ld2410_data *data = dev->data;

#if defined(CONFIG_LD2410_TRIGGER_OWN_THREAD)
	k_sem_init(&data->trig_sem, 0, 1);
	k_thread_create(&data->trig_thread, data->trig_stack,
			CONFIG_LD2410_TRIGGER_THREAD_STACK_SIZE,
			ld2410_trigger_thread_fn, (void *)dev, NULL, NULL,
			CONFIG_LD2410_TRIGGER_THREAD_PRIORITY, 0, K_NO_WAIT);
	k_thread_name_set(&data->trig_thread, "ld2410_trig");
#else
	k_work_init(&data->trig_work, ld2410_trigger_work_fn);
#endif

	gpio_init_callback(&data->trig_cb, ld2410_trigger_gpio_cb, BIT(config->out_gpio.pin));

	return gpio_add_callback(config->out_gpio.port, &data->trig_cb);
}
