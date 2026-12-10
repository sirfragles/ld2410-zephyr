/*
 * Copyright (c) 2024 Matthew Macdonald-Wallace
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file ld2410.h
 * @brief LD2410 24GHz mmWave human presence sensor driver.
 *
 * Supports: LD2410, LD2410B, LD2410C
 *
 * Protocol references:
 *   - HLK-LD2410  Serial Communication Protocol V1.02
 *   - HLK-LD2410B Serial Communication Protocol V1.06
 *   - 24GHz mmWave Sensor for XIAO User Manual V1.00
 *
 * The device also implements the Zephyr sensor API (sensor_sample_fetch() /
 * sensor_channel_get()); see enum ld2410_sensor_channel. sensor_channel_get()
 * returns -ENODATA until sensor_sample_fetch() has succeeded once, and after
 * that the values of the last successful fetch.
 *
 * @defgroup ld2410 LD2410 mmWave Presence Sensor
 * @ingroup sensor_interface_ext
 * @{
 */

#ifndef LD2410_LD2410_H_
#define LD2410_LD2410_H_

#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/sensor.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Constants */

/** Maximum number of distance gates supported by the sensor */
#define LD2410_MAX_GATES            9  /* gates 0..8 */

/** Distance per gate in default resolution (0.75 m) */
#define LD2410_GATE_DISTANCE_CM_75  75

/** Distance per gate in fine resolution (0.20 m) */
#define LD2410_GATE_DISTANCE_CM_20  20

/** Default Bluetooth password */
#define LD2410_BT_DEFAULT_PASSWORD  "HiLink"

/** Gate value used to configure ALL gates at once */
#define LD2410_ALL_GATES            0xFFFF

/* Enumerations */

/**
 * Sensor API channels.
 *
 * Standard channels served by the driver:
 *  - SENSOR_CHAN_PROX: 1 when any target is present, else 0
 *  - SENSOR_CHAN_DISTANCE: detection distance in metres
 *
 * The channels below are specific to this driver.
 */
enum ld2410_sensor_channel {
	/** Target state, an enum ld2410_target_state value in val1 */
	LD2410_CHAN_TARGET_STATE = SENSOR_CHAN_PRIV_START,
	/** Distance to the moving target in metres */
	LD2410_CHAN_MOVING_DISTANCE,
	/** Energy of the moving target, 0-100 in val1 */
	LD2410_CHAN_MOVING_ENERGY,
	/** Distance to the stationary target in metres */
	LD2410_CHAN_STATIC_DISTANCE,
	/** Energy of the stationary target, 0-100 in val1 */
	LD2410_CHAN_STATIC_ENERGY,
};

/**
 * Sensor attributes specific to this driver, for sensor_attr_set() and
 * sensor_attr_get() with SENSOR_CHAN_ALL. The value is in val1.
 *
 * Each call is one configuration session and blocks like the ld2410_*()
 * functions it uses. Inside a session of the calling thread it uses that
 * session.
 */
enum ld2410_sensor_attribute {
	/** Farthest gate for moving targets, 2-8 */
	LD2410_ATTR_MAX_MOVING_GATE = SENSOR_ATTR_PRIV_START,
	/** Farthest gate for stationary targets, 2-8 */
	LD2410_ATTR_MAX_STATIC_GATE,
	/** Seconds without a target before "nobody present", 0-65535 */
	LD2410_ATTR_NO_ONE_DURATION,
	/** Length of a gate in cm, 20 or 75. Takes effect after ld2410_restart(). */
	LD2410_ATTR_DISTANCE_RESOLUTION,
	/** Engineering mode, 0 or 1. Read from the type of the latest report. */
	LD2410_ATTR_ENGINEERING_MODE,
	/** Use LD2410_ATTR_MOVING_SENSITIVITY(gate) */
	LD2410_ATTR_MOVING_SENSITIVITY_GATE0,
	/** Use LD2410_ATTR_STATIC_SENSITIVITY(gate) */
	LD2410_ATTR_STATIC_SENSITIVITY_GATE0 =
		LD2410_ATTR_MOVING_SENSITIVITY_GATE0 + LD2410_MAX_GATES,
};

/** Sensitivity of one gate (0-8) for moving targets, 0-100 */
#define LD2410_ATTR_MOVING_SENSITIVITY(gate) \
	((enum sensor_attribute)(LD2410_ATTR_MOVING_SENSITIVITY_GATE0 + (gate)))

/** Sensitivity of one gate (0-8) for stationary targets, 0-100 */
#define LD2410_ATTR_STATIC_SENSITIVITY(gate) \
	((enum sensor_attribute)(LD2410_ATTR_STATIC_SENSITIVITY_GATE0 + (gate)))

/** Target state reported by the sensor */
enum ld2410_target_state {
	LD2410_TARGET_NONE       = 0x00, /**< No target detected */
	LD2410_TARGET_MOVING     = 0x01, /**< Moving target detected */
	LD2410_TARGET_STATIONARY = 0x02, /**< Stationary target detected */
	LD2410_TARGET_BOTH       = 0x03, /**< Both moving & stationary targets */
};

/** Baud rate selection indices (matches protocol Table 6) */
enum ld2410_baud_rate {
	LD2410_BAUD_9600   = 0x0001,
	LD2410_BAUD_19200  = 0x0002,
	LD2410_BAUD_38400  = 0x0003,
	LD2410_BAUD_57600  = 0x0004,
	LD2410_BAUD_115200 = 0x0005,
	LD2410_BAUD_230400 = 0x0006,
	LD2410_BAUD_256000 = 0x0007, /**< Factory default */
	LD2410_BAUD_460800 = 0x0008,
};

/** Distance resolution selection (matches protocol Table 8) */
enum ld2410_distance_resolution {
	LD2410_RESOLUTION_0_75M = 0x0000, /**< 0.75 m per gate */
	LD2410_RESOLUTION_0_20M = 0x0001, /**< 0.20 m per gate */
};

/** Light-sense auxiliary control mode (LD2410B/C only) */
enum ld2410_aux_light_mode {
	LD2410_AUX_LIGHT_OFF        = 0x00, /**< Light-sense disabled */
	LD2410_AUX_LIGHT_BELOW      = 0x01, /**< Condition met when light < threshold */
	LD2410_AUX_LIGHT_ABOVE      = 0x02, /**< Condition met when light > threshold */
};

/** OUT pin default level / polarity (LD2410B/C only) */
enum ld2410_out_pin_polarity {
	LD2410_OUT_LOW_DEFAULT      = 0x00, /**< LOW=no target, HIGH=target (default) */
	LD2410_OUT_HIGH_DEFAULT     = 0x01, /**< HIGH=no target, LOW=target (inverted) */
};

/** Data frame type */
enum ld2410_data_type {
	LD2410_DATA_ENGINEERING = 0x01,
	LD2410_DATA_BASIC       = 0x02,
};

/* Data structures */

/** Basic target information (always present in reports) */
struct ld2410_target_data {
	enum ld2410_target_state state;
	uint16_t moving_distance_cm;   /**< Distance to moving target (cm) */
	uint8_t  moving_energy;        /**< Moving target energy (0-100) */
	uint16_t static_distance_cm;   /**< Distance to stationary target (cm) */
	uint8_t  static_energy;        /**< Stationary target energy (0-100) */
	uint16_t detection_distance_cm;/**< Detection distance (cm) */
};

/** Engineering mode additional data (per-gate energy values) */
struct ld2410_engineering_data {
	uint8_t max_moving_gate;       /**< Highest moving gate in this report (N) */
	uint8_t max_static_gate;       /**< Highest static gate in this report (N) */
	uint8_t moving_energy[LD2410_MAX_GATES];   /**< Energy per gate (moving) */
	uint8_t static_energy[LD2410_MAX_GATES];   /**< Energy per gate (static) */
	uint8_t light_value;           /**< Photosensitive detection value (0-255, LD2410B/C) */
	uint8_t out_pin_state;         /**< OUT pin status (0=no one, 1=someone, LD2410B/C) */
};

/** Complete radar report frame */
struct ld2410_frame {
	enum ld2410_data_type type;
	struct ld2410_target_data target;
	struct ld2410_engineering_data engineering; /**< Valid only when type == ENGINEERING */
};

/** Configuration parameters read from the sensor */
struct ld2410_config_params {
	uint8_t max_moving_gate;       /**< Configured max moving distance gate */
	uint8_t max_static_gate;       /**< Configured max static distance gate */
	uint8_t moving_sensitivity[LD2410_MAX_GATES];
	uint8_t static_sensitivity[LD2410_MAX_GATES];
	uint16_t no_one_duration_s;    /**< Unoccupied duration (seconds) */
};

/**
 * Firmware version info.
 *
 * All parts are hex-coded: firmware V2.44.25070917 is major 0x02,
 * minor 0x44, build 0x25070917. Print it with "V%x.%02x.%08x".
 */
struct ld2410_firmware_version {
	uint16_t type;                 /**< Firmware type */
	uint8_t  major;                /**< Major version */
	uint8_t  minor;                /**< Minor version */
	uint32_t build;                /**< Build, a hex-coded date (YYMMDDHH) */
};

/** MAC address */
struct ld2410_mac_addr {
	uint8_t addr[6];
};

/** Auxiliary control function configuration (LD2410B/C) */
struct ld2410_aux_control {
	enum ld2410_aux_light_mode light_mode;  /**< Light-sense mode */
	uint8_t light_threshold;                /**< Light-sense threshold (0-255) */
	enum ld2410_out_pin_polarity out_polarity; /**< OUT pin default level */
};

/**
 * Callback invoked when a new data frame is received from the sensor.
 *
 * @param frame  Pointer to the parsed frame data (valid only during callback).
 * @param user_data  User-supplied context pointer.
 */
typedef void (*ld2410_data_cb_t)(const struct ld2410_frame *frame, void *user_data);

/* Callback Registration */

/**
 * @brief Register a callback for incoming data frames.
 *
 * The callback is invoked from the driver's RX processing thread for every
 * report (about 10 per second). Keep it short and do not send commands to
 * the sensor from it. Pass NULL to remove the callback.
 *
 * @param dev        Pointer to the LD2410 device.
 * @param cb         Callback function, or NULL.
 * @param user_data  Context passed to the callback.
 *
 * @retval 0       Success.
 */
int ld2410_register_callback(const struct device *dev, ld2410_data_cb_t cb,
			     void *user_data);

/* Configuration Commands (Section 2.2) */

/**
 * @brief Enable configuration mode.
 *
 * Must be called before any other configuration command. The sensor stops
 * sending reports until ld2410_config_end().
 *
 * The calling thread owns the sensor until it calls ld2410_config_end():
 * commands from other threads wait. Every command is also serialised on its
 * own, so the driver is safe to use from several threads.
 *
 * @param dev  Pointer to the LD2410 device.
 * @retval 0          Success.
 * @retval -EALREADY  This thread already enabled configuration mode.
 * @retval -ETIMEDOUT No ACK received.
 * @retval -EIO       Sensor returned failure status.
 */
int ld2410_config_enable(const struct device *dev);

/**
 * @brief End configuration mode and resume normal operation.
 *
 * Releases the sensor for other threads even when the sensor does not answer.
 *
 * Some sensors now and then leave configuration mode without a usable ACK.
 * Reports only flow outside configuration mode, so a report received after
 * the command was sent also counts as success.
 *
 * @param dev  Pointer to the LD2410 device.
 * @retval 0          Success.
 * @retval -EPERM     This thread did not enable configuration mode.
 * @retval -ETIMEDOUT No ACK and no report received.
 * @retval -EIO       Sensor returned failure status and sent no report.
 */
int ld2410_config_end(const struct device *dev);

/**
 * @brief Set maximum distance gates and unoccupied duration.
 *
 * @param dev                Pointer to the LD2410 device.
 * @param max_moving_gate    Maximum moving detection gate (2-8).
 * @param max_static_gate    Maximum stationary detection gate (2-8).
 * @param no_one_duration_s  Unoccupied duration in seconds (0-65535).
 * @retval 0          Success.
 * @retval -EINVAL    Gate outside 2-8.
 * @retval -ETIMEDOUT No ACK received.
 * @retval -EIO       Sensor returned failure status.
 */
int ld2410_set_max_gate_and_duration(const struct device *dev,
				     uint8_t max_moving_gate,
				     uint8_t max_static_gate,
				     uint16_t no_one_duration_s);

/**
 * @brief Read current configuration parameters from the sensor.
 *
 * @param dev     Pointer to the LD2410 device.
 * @param params  Output: populated with current configuration.
 * @retval 0          Success.
 * @retval -ETIMEDOUT No ACK received.
 * @retval -EIO       Sensor returned failure status.
 */
int ld2410_read_config(const struct device *dev,
		       struct ld2410_config_params *params);

/**
 * @brief Enable engineering mode (adds per-gate energy to reports).
 *
 * This setting is lost on power cycle.
 *
 * @param dev  Pointer to the LD2410 device.
 * @retval 0          Success.
 * @retval -ETIMEDOUT No ACK received.
 * @retval -EIO       Sensor returned failure status.
 */
int ld2410_engineering_mode_enable(const struct device *dev);

/**
 * @brief Disable engineering mode.
 *
 * @param dev  Pointer to the LD2410 device.
 * @retval 0          Success.
 * @retval -ETIMEDOUT No ACK received.
 * @retval -EIO       Sensor returned failure status.
 */
int ld2410_engineering_mode_disable(const struct device *dev);

/**
 * @brief Configure sensitivity for a specific distance gate.
 *
 * @param dev               Pointer to the LD2410 device.
 * @param gate              Gate index (0-8) or LD2410_ALL_GATES for all.
 * @param moving_sensitivity  Moving target sensitivity (0-100).
 * @param static_sensitivity  Stationary target sensitivity (0-100).
 * @retval 0          Success.
 * @retval -EINVAL    Gate or sensitivity out of range.
 * @retval -ETIMEDOUT No ACK received.
 * @retval -EIO       Sensor returned failure status.
 */
int ld2410_set_gate_sensitivity(const struct device *dev, uint16_t gate,
				uint8_t moving_sensitivity,
				uint8_t static_sensitivity);

/**
 * @brief Read the sensor firmware version.
 *
 * @param dev   Pointer to the LD2410 device.
 * @param ver   Output: firmware version information.
 * @retval 0          Success.
 * @retval -ETIMEDOUT No ACK received.
 * @retval -EIO       Sensor returned failure status.
 */
int ld2410_read_firmware_version(const struct device *dev,
				 struct ld2410_firmware_version *ver);

/**
 * @brief Set the UART baud rate of the sensor.
 *
 * Takes effect after module restart. The host UART must then be switched to
 * the same rate, for example with ld2410_set_host_baud_rate().
 *
 * @param dev   Pointer to the LD2410 device.
 * @param baud  Baud rate selection.
 * @retval 0          Success.
 * @retval -ETIMEDOUT No ACK received.
 * @retval -EIO       Sensor returned failure status.
 */
int ld2410_set_baud_rate(const struct device *dev, enum ld2410_baud_rate baud);

/**
 * @brief Restore all configuration to factory defaults.
 *
 * Takes effect after module restart.
 *
 * @param dev  Pointer to the LD2410 device.
 * @retval 0          Success.
 * @retval -ETIMEDOUT No ACK received.
 * @retval -EIO       Sensor returned failure status.
 */
int ld2410_factory_reset(const struct device *dev);

/**
 * @brief Restart the sensor module.
 *
 * The sensor leaves configuration mode when it restarts, so on success this
 * also ends the configuration session of the calling thread: do not call
 * ld2410_config_end() afterwards. The sensor needs about a second before it
 * reports again.
 *
 * The sensor restarts while it still sends the ACK, and at low baud rates the
 * ACK is cut short. Inside a configuration session a sensor that sends again
 * on its own after the command also counts as success; the call then takes
 * up to CONFIG_LD2410_RESTART_WAIT_MS.
 *
 * @param dev  Pointer to the LD2410 device.
 * @retval 0          Success.
 * @retval -ETIMEDOUT No ACK received and the sensor did not send again.
 * @retval -EIO       Sensor returned failure status.
 */
int ld2410_restart(const struct device *dev);

/**
 * @brief Enable or disable Bluetooth on the sensor.
 *
 * Takes effect after module restart.
 *
 * @param dev     Pointer to the LD2410 device.
 * @param enable  true to enable, false to disable.
 * @retval 0          Success.
 * @retval -ETIMEDOUT No ACK received.
 * @retval -EIO       Sensor returned failure status.
 */
int ld2410_bluetooth_set(const struct device *dev, bool enable);

/**
 * @brief Get the sensor's Bluetooth MAC address.
 *
 * @param dev   Pointer to the LD2410 device.
 * @param mac   Output: MAC address.
 * @retval 0          Success.
 * @retval -ETIMEDOUT No ACK received.
 * @retval -EIO       Sensor returned failure status.
 */
int ld2410_get_mac_address(const struct device *dev,
			   struct ld2410_mac_addr *mac);

/**
 * @brief Authenticate with the sensor over Bluetooth.
 *
 * @param dev       Pointer to the LD2410 device.
 * @param password  6-character password string (default: "HiLink").
 * @retval 0          Success.
 * @retval -ETIMEDOUT No ACK received.
 * @retval -EIO       Sensor returned failure status.
 *
 * @note ACK is returned via Bluetooth only, not serial.
 */
int ld2410_bluetooth_authenticate(const struct device *dev,
				  const char *password);

/**
 * @brief Set the Bluetooth control password.
 *
 * @param dev       Pointer to the LD2410 device.
 * @param password  6-character password string.
 * @retval 0          Success.
 * @retval -ETIMEDOUT No ACK received.
 * @retval -EIO       Sensor returned failure status.
 */
int ld2410_bluetooth_set_password(const struct device *dev,
				  const char *password);

/**
 * @brief Set the distance resolution.
 *
 * Takes effect after module restart. Persists across power cycles.
 *
 * @param dev         Pointer to the LD2410 device.
 * @param resolution  Distance resolution selection.
 * @retval 0          Success.
 * @retval -ETIMEDOUT No ACK received.
 * @retval -EIO       Sensor returned failure status.
 */
int ld2410_set_distance_resolution(const struct device *dev,
				   enum ld2410_distance_resolution resolution);

/**
 * @brief Query the current distance resolution setting.
 *
 * @param dev         Pointer to the LD2410 device.
 * @param resolution  Output: current distance resolution.
 * @retval 0          Success.
 * @retval -ETIMEDOUT No ACK received.
 * @retval -EIO       Sensor returned failure status.
 */
int ld2410_get_distance_resolution(const struct device *dev,
				   enum ld2410_distance_resolution *resolution);

/**
 * @brief Set the auxiliary control function configuration.
 *
 * Controls OUT pin polarity and optional light-sense gating.
 * Requires configuration mode (config_enable / config_end).
 * Not supported on the original LD2410 (no photodiode).
 *
 * @param dev   Pointer to the LD2410 device.
 * @param cfg   Auxiliary control configuration.
 * @retval 0          Success.
 * @retval -ETIMEDOUT No ACK received.
 * @retval -EIO       Sensor returned failure status.
 */
int ld2410_set_aux_control(const struct device *dev,
			   const struct ld2410_aux_control *cfg);

/**
 * @brief Query the current auxiliary control function configuration.
 *
 * @param dev   Pointer to the LD2410 device.
 * @param cfg   Output: current configuration.
 * @retval 0          Success.
 * @retval -ETIMEDOUT No ACK received.
 * @retval -EIO       Sensor returned failure status.
 */
int ld2410_get_aux_control(const struct device *dev,
			   struct ld2410_aux_control *cfg);

/* Host side */

/**
 * @brief Convert a baud rate selection to bits per second.
 *
 * @param baud  Baud rate selection.
 * @return Bits per second, or 0 for an unknown selection.
 */
uint32_t ld2410_baud_rate_to_bps(enum ld2410_baud_rate baud);

/**
 * @brief Change the baud rate of the host UART the sensor is attached to.
 *
 * Use after ld2410_set_baud_rate() and ld2410_restart(), or to find the rate
 * a sensor with unknown settings is using.
 *
 * @param dev   Pointer to the LD2410 device.
 * @param bps   Baud rate in bits per second.
 * @retval 0          Success.
 * @retval -ENOTSUP   CONFIG_UART_USE_RUNTIME_CONFIGURE is off, or the UART
 *                    driver cannot be reconfigured at run time.
 * @retval <0         Other error from the UART driver, for example when it
 *                    does not support this rate.
 */
int ld2410_set_host_baud_rate(const struct device *dev, uint32_t bps);

/**
 * @brief Copy the most recent report frame.
 *
 * @param dev    Pointer to the LD2410 device.
 * @param frame  Output: the latest report.
 * @retval 0         Success.
 * @retval -ENODATA  No report received within the last
 *                   CONFIG_LD2410_REPORT_TIMEOUT_MS (the sensor is silent in
 *                   configuration mode).
 */
int ld2410_get_latest_frame(const struct device *dev, struct ld2410_frame *frame);

/* Convenience helpers */

/**
 * @brief Execute a complete configuration sequence.
 *
 * Calls ld2410_config_enable(), the user callback, then ld2410_config_end().
 * The end step is skipped when the callback restarted the sensor.
 *
 * @param dev       Pointer to the LD2410 device.
 * @param config_fn  Function containing configuration commands.
 * @param user_data  Passed to config_fn.
 * @retval 0 Success, or first negative errno encountered.
 */
int ld2410_configure(const struct device *dev,
		     int (*config_fn)(const struct device *dev, void *user_data),
		     void *user_data);

/**
 * @brief Called when a sequence started by ld2410_configure_async() is done.
 *
 * Runs on the driver's work queue thread.
 *
 * @param dev        Pointer to the LD2410 device.
 * @param result     What ld2410_configure() returned.
 * @param user_data  The done_user_data given to ld2410_configure_async().
 */
typedef void (*ld2410_done_cb_t)(const struct device *dev, int result, void *user_data);

/**
 * @brief Run a configuration sequence without blocking the caller.
 *
 * Hands ld2410_configure() to the driver's work queue and returns at once.
 * config_fn and done_cb run on that queue's thread, not on the caller's.
 * One sequence per sensor can be pending; done_cb may start the next one.
 * Needs CONFIG_LD2410_ASYNC.
 *
 * @param dev             Pointer to the LD2410 device.
 * @param config_fn       Function containing configuration commands.
 * @param user_data       Passed to config_fn.
 * @param done_cb         Called with the result, or NULL.
 * @param done_user_data  Passed to done_cb.
 * @retval 0        Sequence queued.
 * @retval -EINVAL  config_fn is NULL.
 * @retval -EBUSY   The previous sequence for this sensor has not finished.
 * @retval -ENOTSUP CONFIG_LD2410_ASYNC is not enabled.
 */
int ld2410_configure_async(const struct device *dev,
			   int (*config_fn)(const struct device *dev, void *user_data),
			   void *user_data, ld2410_done_cb_t done_cb, void *done_user_data);

/**
 * @brief Write the settings given in the devicetree to the sensor.
 *
 * Reads the configuration of the sensor and writes only the settings that
 * differ. Properties that the devicetree node does not have are left alone.
 * A changed distance resolution restarts the sensor. With
 * CONFIG_LD2410_DT_SETTINGS_AT_BOOT the driver calls this itself after
 * start-up.
 *
 * @param dev  Pointer to the LD2410 device.
 * @return Number of write commands sent (0 when the sensor already had the
 *         settings), or a negative errno.
 */
int ld2410_apply_dt_settings(const struct device *dev);

/* OUT pin: hardware presence GPIO.
 *
 * Available when the devicetree node has the "out-gpios" property. The driver
 * configures the GPIO as an input during initialization.
 */

/**
 * @brief Read the current state of the OUT pin.
 *
 * Requires "out-gpios" property in the devicetree node.
 *
 * @param dev  Pointer to the LD2410 device.
 * @retval 1        Presence detected (pin active).
 * @retval 0        No presence (pin inactive).
 * @retval -ENOTSUP OUT pin not configured in devicetree.
 */
int ld2410_out_pin_read(const struct device *dev);

/**
 * @brief Register a GPIO interrupt callback for the OUT pin.
 *
 * The callback fires on both rising (presence detected) and falling
 * (presence cleared) edges. Requires "out-gpios" property in devicetree.
 *
 * @param dev  Pointer to the LD2410 device.
 * @param cb   Zephyr GPIO callback struct (caller-allocated, persistent).
 * @param handler  Callback handler function.
 * @retval 0          Success.
 * @retval -ENOTSUP   OUT pin not configured in devicetree.
 */
int ld2410_out_pin_set_interrupt(const struct device *dev,
				 struct gpio_callback *cb,
				 gpio_callback_handler_t handler);

/**
 * @brief Convert a gate index and resolution to distance in centimeters.
 *
 * @param gate        Gate index (0-8).
 * @param resolution  Distance resolution.
 * @return Distance in centimeters.
 */
static inline uint16_t ld2410_gate_to_cm(uint8_t gate,
					 enum ld2410_distance_resolution resolution)
{
	return gate * ((resolution == LD2410_RESOLUTION_0_20M) ?
		       LD2410_GATE_DISTANCE_CM_20 : LD2410_GATE_DISTANCE_CM_75);
}

/**
 * @brief Get a human-readable string for a target state.
 */
static inline const char *ld2410_target_state_str(enum ld2410_target_state state)
{
	switch (state) {
	case LD2410_TARGET_NONE:       return "none";
	case LD2410_TARGET_MOVING:     return "moving";
	case LD2410_TARGET_STATIONARY: return "stationary";
	case LD2410_TARGET_BOTH:       return "moving+stationary";
	default:                       return "unknown";
	}
}

#ifdef __cplusplus
}
#endif

/**
 * @}
 */

#endif /* LD2410_LD2410_H_ */
