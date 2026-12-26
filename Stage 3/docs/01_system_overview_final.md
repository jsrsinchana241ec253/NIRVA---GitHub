# 01. System overview

What NIRVA is, what each part does, and why it is built this way.

> Demonstration prototype. Not approved, certified or tested for underground use. See [04_known_limits_and_honest_claims_final.md](04_known_limits_and_honest_claims_final.md).

## The problem

An underground coal miner is exposed to two kinds of danger at the same time: the **air** (methane, carbon monoxide) and the **body's own stress** (heat load, high or low heart rate). Gas detectors and health wearables are normally separate products, and a certified combined unit costs far more than a mine can issue to every worker. There is also no Wi-Fi or cellular coverage underground, so an alarm that depends on a network cannot be relied on.

NIRVA is a bench prototype of a different idea: **one low-cost controller reads the body and the air together and alarms locally with no network.**

## Two zones, one controller

| Zone | Sensors | Why it is separate |
|---|---|---|
| Wrist zone | MAX30102 (heart rate, SpO2), TMP117 (skin temperature), DHT11 (ambient temperature and humidity) | skin sensors need contact; DHT11 is kept away from gas-sensor heat |
| Pod zone | MQ-4 and MQ-2 (methane/combustible), MQ-7 (CO) | heated gas sensors need open air and must stay away from the temperature sensors |

In the Stage 3 prototype both zones sit on solderless breadboards and are wired to the same Blue Pill. A wearable wrist module and a chest or helmet pod joined by a cable is the planned form, not built yet.
In the prototype DHT11 sits with the wrist-zone sensors, on a separate board from the heated gas sensors.

## The five parameters

1. Heart rate (MAX30102)
2. SpO2 (MAX30102), indicative only
3. Skin temperature (TMP117)
4. Combustible and toxic gas: methane / combustible gas (MQ-4 for the low range, MQ-2 for the upper range) and carbon monoxide (MQ-7)
5. Wet-bulb heat stress, computed from DHT11 ambient temperature and humidity (Stull 2011 approximation)

## Hardware blocks

| Block | Part | Role |
|---|---|---|
| Controller | STM32F103C8T6 "Blue Pill" | 72 MHz Cortex-M3, 12-bit ADC, hardware I2C and UART, independent watchdog |
| Vitals | MAX30102 | red and IR photoplethysmography over I2C1 |
| Skin temperature | TMP117 | 16-bit digital sensor, 1/128 degC steps, I2C1 |
| Gas | MQ-4, MQ-7, MQ-2 | analog outputs read by the ADC through 10k/15k dividers |
| Ambient | DHT11 | single-wire, timed with TIM2 at 1 us per tick |
| Display | SSD1306 128x64 OLED | on I2C2 so it does not share a bus with the vitals sensors |
| Outputs | active-low buzzer module, red LED | the local alarm |
| Controls | four push buttons | ACK, PAGE, TEST, ON/OFF |
| Debug | UART1 at 115200 | one log line per second to a terminal |

Pins and wiring: [02_wiring_and_pin_map_final.md](02_wiring_and_pin_map_final.md).

## Firmware in one picture

One cooperative loop, no RTOS. Each pass feeds the watchdog and calls these tasks in order:

```
loop:
  feed watchdog
  ON/OFF button
  if system is ON:
    MAX30102 task      (heart rate, SpO2)
    TMP117 task        (skin temperature, every 100 ms)
    gas task           (once per second: read, baseline, N-of-M levels)
    body/heat alarm task (once per second: HR, skin, wet-bulb, 3 s confirm)
    buttons, PuTTY keys
    log line (once per second)
    outputs (buzzer, LED)
    OLED (twice per second)
    DHT11 task (every 2.5 s)
  delay 10 ms
```

### The gas decision chain

```
raw ADC (16-sample average)
  -> real supply voltage from VREFINT, so mV stay honest if the 3.3 V rail moves
  -> undo the divider (x 10/6) to get the sensor output in mV
  -> warm-up lockout (900 s)
  -> automatic clean-air baseline (60 s average)
  -> delta = mV above that baseline
  -> compare with WARN and ALARM thresholds
  -> N-of-M confirmation: 3 of the last 5 one-second samples
  -> hysteresis: a level drops only after 5 clean samples below (threshold - 30 mV)
  -> latch: ALARM stays until the user presses ACK and every sensor is below ALARM
```

**Why the baseline is measured by the device.** The clean-air level of the same MQ sensor moved a lot between sessions (the MQ-4 idled at 311, 343, 500, 40 and 50 mV in five sessions at the same heater voltage, up to 12 times apart). A baseline typed into the code would either false-alarm at once or never alarm. So the unit measures its own baseline after warm-up. Press `b` to repeat it, never with gas present.

**Why mV and not ppm.** The prototype has not been calibrated against known gas mixtures, so it reports millivolts above baseline. It detects a rise; it cannot name the gas. MQ sensors also respond to alcohols, cleaners, smoke, hydrogen, humidity and temperature.

### The body and heat alarms

Heart rate, skin temperature and wet-bulb temperature are each checked once per second. A level is raised only after **3 consecutive seconds** beyond its limit. Heart-rate and skin limits are demonstration values set by the team, not medical or statutory limits. The wet-bulb numbers come from Coal Mines Regulations 2017, Regulation 153(2)(d): wet-bulb must not exceed 33.5 °C, and above 30.5 °C the air must move at 1 m/s or more. NIRVA uses them as WARN and ALARM levels; its DHT11 estimate is not a statutory measurement.

### The vitals estimator

The firmware assumes an effective MAX30102 sample rate of 26.05 samples per second (`PPG_FS_HZ`). Over a 10 s window the firmware band-pass filters the signal, scans 40 to 180 bpm with a Goertzel filter bank, locks onto the strongest peak, and reports the median of the last 5 estimates. If the signal is poor it says `HOLD STILL` rather than guessing. SpO2 uses a simple ratio-of-ratios formula that is **not calibrated**. The screen and log label it `(cal)`; that label is a mistake.

### Fail-safe behaviour

A fault must be visible, never silent:

- Gas chain fault (ADC at or below 3 counts, at or above 4090, supply read failed, or supply below 3000 mV for 3 s): slow LED blink and a buzzer chirp every 10 s.
- MAX30102 or TMP117 stops answering: `SENSOR FAULT`, then retries (MAX30102 every 2 s, TMP117 every 0.5 s) with an I2C bus recovery.
- DHT11: `STALE`, then `FAULT` after 3 failed reads.
- Independent watchdog: the chip resets if the loop stalls for about 4 s.
- Boot: a failed clock start lights the on-board LED and restarts instead of hanging.

## What the user sees

The OLED shows a 5 s NIRVA splash, then three pages (PAGE button): [1/3] Gas and Air (gas channels, ambient, wet-bulb), [2/3] Vitals (heart rate, SpO2, skin temperature), [3/3] System (supply, uptime, sensor health, warm-up left, baselines, last latency, boot cause).

## Design choices in one list

- One controller, no radio: nothing to fail underground and nothing to pair.
- Local decision and local alarm: works with no network.
- Baseline measured per session instead of a constant.
- Confirmation before alarm (3 of 5) so single spikes do not raise it.
- Latch with acknowledge so an alarm cannot clear itself unseen.
- Every limit and constant in one block at the top of `main.c`, so gas testing changes numbers, not logic.