# 03. Test methodology and results

How we tested, what we measured, and what each test can and cannot prove. All gas numbers are **mV above a session baseline, not ppm**, and belong to this exact setup.

## Setup

- Institute lab, not a mine.
- Heaters at about 4.65 V (about 86 % of nominal), steady within 0.02 V. Controller supply 3340 mV, spread 11 mV.
- 612 minutes of hands-off idle logs over four sessions (12 to 13 Dec). 
- Tools: multimeter, saved UART logs, blood-pressure machine, underarm thermometer, a borrowed fingertip oximeter, a weather website [https://roomtemperaturecalculator.com/]
## Tests

| Test | What it proves | What it does not prove |
|---|---|---|
| Divider check (expected ADC 2458, read 2457) | divider and ADC chain are correct | one channel at a time |
| Idle logs (hands-off, flat, 20 min or more, no event) | noise, drift, warm-up, natural rises; sets thresholds | thresholds come from the same data, so they need gas validation |
| Injected FAKE rise (labelled in every line) | WARN, ALARM, latch and ACK logic and outputs | sensor sensitivity |
| Watchdog (`x` key) | chip resets after a hang | n/a |
| Reference checks | vitals and ambient read plausibly | accuracy (one reference each, few readings); SpO2 is not validated |

## Idle results

The idle level belongs to the **session**, not the sensor: the MQ-4 idled at 311, 343, 500, 40 and 50 mV in different sessions at the same heater voltage (up to 12 times apart). So the firmware measures its own baseline each run, and these logs were used only for noise, drift and worst natural rise.

| Sensor | Noise (sd) | Worst natural rise | WARN / ALARM (mV above baseline) |
|---|---|---|---|
| MQ-4 | 3 to 4 mV | +12 to +41 (+48 once) | 90 / 200 |
| MQ-2 | 2 to 6 mV | +2 to +57 | 100 / 220 |
| MQ-7 | 9 to 12 mV (24 to 32 when wandering) | +110 to +304 | 450 / 900 |

WARN is about 1.5 times the worst natural rise; ALARM is 2 times WARN. Confirmation is 3 of 5 samples; hysteresis 30 mV.

**These thresholds are a no-false-alarm floor, not a detection level.** They say nothing about how much gas triggers them.

Six disturbance events of unknown cause raised all three sensors together, fast, with slow recovery over tens of minutes. Suspects, untested: room vapours, temperature and humidity, supply wiggles.

## Alarm logic

- Host simulation (laptop): warm-up, baseline capture, N-of-M, latch and ACK, exact threshold boundaries (e.g. MQ-7 +449 stays OK, +450 gives WARN), fault detection. Simulated software decision time 2000 ms.
- Bench hardware (15 to 16 Dec): keys, watchdog and OLED worked on v2.2; firmware freeze 1 builds with 0 errors, flashed and works on the bench.
- **Real gas-to-buzzer time is not measured.** 

## Reference checks (14 Dec)

| Check | Result | Status |
|---|---|---|
| Heart rate vs BP machine | agreed; largest difference in bpm=5 | preliminary |
| SpO2 vs borrowed fingertip oximeter | NIRVA read up to 4 % higher | not validated |
| Skin vs underarm thermometer | about 2 degC apart (different body sites) | partial |
| Ambient vs weather site | within about 1 to 2 degC | within sensor band |


## Methane and CO 
Response to a known gas concentration is not proven.

## Not tested
Gas response, real latency, battery operation, long soak on the final build, anything in a mine.
