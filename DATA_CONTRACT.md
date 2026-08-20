# Deposition rig data contract

What this firmware publishes, and how much to trust each part of it. Nucleus
(`apps/devices/deposition/schema.py`) is written against this document; if the
firmware changes and this does not, that decoder is wrong and nothing will say
so.

## Transport

| | |
|---|---|
| Broker | MQTT, port 1883, client id `esp32-deposition-monitor` |
| QoS | 0 — at most once, no retry, no last will, no birth message |
| Topics | `deposition/line1` … `deposition/line9`, `deposition/tank` |
| Cadence | all ten messages every 5 s (`MQTT_PUBLISH_INTERVAL_MS`) |
| Sampling | every 3 s (`SENSOR_SAMPLE_INTERVAL_MS`), median of 5 reads per point |

The client id is a fixed string. A second rig on the same broker would
disconnect this one.

Absence is the only offline signal there is. Nothing is published to say the rig
has stopped, so a consumer has to infer it from silence.

## Payload

Line message (`deposition/line4`):

```json
{
  "line": 4,
  "FZ4": 12.348, "TZ4": 76.9, "PZ4": 43.2,
  "FZ13": 11.982, "TZ13": 78.1, "PZ13": 41.7,
  "all_ready": true,
  "block": "Custom",
  "heater_on": true,
  "cal": "2026-08-20-tmp36-degf"
}
```

Tank message (`deposition/tank`):

```json
{ "DS0": 412.7, "all_ready": true, "cal": "2026-08-20-tmp36-degf" }
```

| Field | Meaning |
|---|---|
| `line` | 1-9, repeated from the topic |
| `FZ<n>` / `TZ<n>` / `PZ<n>` | flow / temperature / pressure at zone `n` |
| `DS0` | tank TDS probe |
| `all_ready` | AND of the per-point board-presence flags in this message |
| `block` | which of the four physical blocks the line sits in |
| `heater_on` | whether that block's heater is currently permitted |
| `cal` | calibration version that produced these numbers |

**Zones.** 1-9 are inlets, 10-18 are outlets, and a line's outlet zone is its
inlet zone + 9. Line 4 is zones 4 and 13.

**`null` means no reading.** Either the ADC board was not answering on I2C, or
its conversion failed. It is never a measurement — do not read it as zero, and
do not drop the row, because "board absent" and "message never arrived" are
different things when you are looking at a gap in a multi-week trend.

**`all_ready` is board presence, not data quality.** It reflects presence as of
the start of the scan, not the moment a channel was read, and says nothing about
whether a sensor is connected, in range, or calibrated. A disconnected
transmitter on a live board reports a number and leaves this `true`.

## Blocks and the heater interlock

Nine cooling-channel geometries, four physical blocks, one relay each:

| Block | Lines | Relay pin | Gating sensor |
|---|---|---|---|
| Custom | 1-6 | 14 | TZ10 (primary), TZ11-TZ15 also monitored |
| Kraken | 7 | 27 | TZ16 |
| Conventional | 8 | 26 | TZ17 |
| Sundrake | 9 | 25 | TZ18 |

This mapping exists nowhere else on the wire. It is published as `block` for
exactly that reason.

The interlock is a **cutoff, not a thermostat**: it never calls for heat, it
only decides whether a block is permitted to heat. A relay closes only while its
block's primary reading is present and between `TEMP_MIN_F` (0) and
`TEMP_MAX_F` (150 degF), and any other monitored line in the block reading over
the limit opens it too. After a trip the block must cool `TEMP_HYSTERESIS_F` (5)
below the limit before the relay re-closes. A board off the bus, a dead sensor,
or a cold start all leave the heater off.

`heater_on` is published because an interlock trip changes the coolant
conditions the experiment is measuring. Without it a trend shows a step change
with nothing to attribute it to.

## Units and how much to trust them

The firmware converts ADC volts to engineering units on-device and discards the
volts. What arrives is already scaled, so these constants are the only route
back to a physical quantity.

| Measure | Unit | Conversion | Trust |
|---|---|---|---|
| Flow | L/min | `3.347 * V - 1.145` | **Unverified.** Fitted to something unnamed; no datasheet span matches it cleanly. |
| Temperature | degF | `180 * V - 58` | **Assumed.** Correct *if* the sensors are TMP36s. Not checked against a reference thermometer. |
| Pressure | psi | `25 * V - 12.5` | **Verified.** The standard ratiometric curve for a 0.5-4.5 V transducer: 0.5 V -> 0 psi, 4.5 V -> 100 psi. |
| TDS | ppm | DFRobot gravity cubic | **Uncompensated.** The formula is right; its temperature compensation is inert because the code hardcodes 25 degC, making the coefficient exactly 1.0 on every reading. |

Pressure being the trustworthy one matters: differential pressure across a
channel is the deposition signal, and both ends of it are verified. Differential
*temperature* is not, and should not be presented as a measurement.

### The TMP36 assumption

Unconfirmed, and worth confirming before the interlock is treated as a safety
device. What is known:

- The previous constants were `V * 60 + 2`. Under the TMP36 transfer function
  (0.5 V at 0 degC, 10 mV/degC) that works out to `0.6 * degC + 32`.
- The `+32` is the Fahrenheit offset exactly, and the limits were already named
  `TEMP_MIN_F` / `TEMP_MAX_F`, so Fahrenheit was the intent and only the slope
  was wrong — by a factor of three.

That is strong evidence for a botched TMP36 derivation rather than a different
sensor, but it is inference, not a measurement. To settle it: put a channel at a
known temperature and compare. If the part turns out not to be a TMP36, the
constants in `main.h` and this table are wrong together.

## Resolution is not uniform across channels

Board E is an Adafruit ADS7830 (8-bit, 2.5 V internal reference, inputs behind a
divide-by-2 network) standing in for a failed ADS7128. Reads are scaled back to
the same 0-5 V range every other board produces, so the conversions above still
apply — but the quantisation does not match:

| | Resolution |
|---|---|
| ADS7128 boards (A, B, C, D, F, G) | 12-bit, ~1.2 mV per count |
| Board E (ADS7830) | 8-bit behind a /2 divider, ~19.5 mV per count |

Roughly 16x coarser, on these eight points:

`PZ11`, `FZ12`, `TZ12`, `PZ12`, `FZ13`, `TZ13`, `PZ13`, `FZ14`

By the zone rule that is **pressure at the outlets of lines 2, 3 and 4** and
**flow at the outlets of lines 3, 4 and 5**. Since differential pressure is the
deposition signal, three of the nine channels carry it at a visibly coarser
noise floor than the other six. Comparing their trends against each other
without accounting for that will read as a difference between geometries when it
is a difference between ADCs.

## Calibration versions

Every message carries `cal`. Add a **new** dated entry when constants change
rather than editing an old one: rows already stamped with a version must keep
resolving to the constants that were actually in use.

| Version | From | What changed |
|---|---|---|
| `2026-08-20-tmp36-degf` | 2026-08-20 | Temperature corrected to `180 * V - 58` (degF). First version published on the wire. |

Anything published before that carries no `cal` field, and two undistinguishable
changes happened during it: temperature was `V * 60 + 2` throughout, and board E
switched from a 12-bit ADS7128 to the 8-bit ADS7830 on 2026-08-11. Readings from
that period cannot be told apart by content alone; date is the only guide, and
it is the reason this field now exists.
