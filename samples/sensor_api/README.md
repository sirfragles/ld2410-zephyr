# LD2410 sensor API sample

Reads the sensor through the generic Zephyr sensor API only
(`sensor_sample_fetch()` and `sensor_channel_get()`), the way any other
Zephyr sensor is read. Hardware, wiring and build steps are the same as for
the [basic sample](../basic/README.md); build `samples/sensor_api` instead.

At start-up the sample opens and ends one empty configuration session. A
sensor that was left in configuration mode sends no reports, and ending a
session brings them back.

| Channel                       | Value                                  |
|-------------------------------|----------------------------------------|
| `SENSOR_CHAN_PROX`            | 1 when a target is present, else 0     |
| `SENSOR_CHAN_DISTANCE`        | detection distance in metres           |
| `LD2410_CHAN_TARGET_STATE`    | `enum ld2410_target_state`             |
| `LD2410_CHAN_MOVING_DISTANCE` | distance to the moving target, metres  |
| `LD2410_CHAN_MOVING_ENERGY`   | 0-100                                  |
| `LD2410_CHAN_STATIC_DISTANCE` | distance to the stationary target      |
| `LD2410_CHAN_STATIC_ENERGY`   | 0-100                                  |

`sensor_sample_fetch()` returns `-ENODATA` when no report arrived in the last
`CONFIG_LD2410_REPORT_TIMEOUT_MS`.

## Output

```
presence 1, distance 0.55 m, state stationary, stationary energy 100
```
