# 06. Build, flash and use

How to rebuild the firmware, run it, and read what it prints. Hardware first: [02_wiring_and_pin_map_final.md](02_wiring_and_pin_map_final.md).

> Safety: demonstration prototype only. Heaters on only while someone is present, on a non-flammable surface, with no flame near. Never use an uncontrolled gas source.

## What you need

STM32CubeIDE; a Blue Pill (STM32F103C8T6); an ST-Link V2 (a clone is fine; do not update its firmware); a CP2102 USB-serial adapter; a terminal program (PuTTY) at 115200 baud, 8N1; the wired hardware.

## CubeMX settings

| Item | Setting |
|---|---|
| Device | STM32F103C8Tx |
| SYS, Debug | Serial Wire |
| RCC | HSE crystal on; PLL x9 to 72 MHz; APB1 divided by 2; ADC clock 72/6 = 12 MHz |
| USART1 | asynchronous, 115200, 8N1 (PA9 TX, PA10 RX) |
| ADC1 | channels on PA0, PA1, PA3 and the internal reference; the code selects channels itself |
| I2C1 | 100 kHz (PB6 SCL, PB7 SDA) |
| TIM2 | prescaler 71, period 65535 (1 us per tick). The code forces this and warns if it differs. |
| GPIO labels | **PB0 = `Buzzer`, PB1 = `Alarm`**. The code uses `Buzzer_GPIO_Port`, `Buzzer_Pin`, `Alarm_GPIO_Port`, `Alarm_Pin`, so the build fails without these labels. |
| PA8 | output, as generated |
| I2C2 (OLED) | initialised in the code itself; no CubeMX setting needed |
| Watchdog | set by registers in the code; no CubeMX setting needed |

Write code only between the `USER CODE` markers. Some init code sits outside them, so do not regenerate the project carelessly: back up `main.c` first.

## Build and flash

1. Back up the current `Core/Src/main.c`.
2. Paste the firmware file over `Core/Src/main.c`.
3. Check the constants block (below). **A file may carry bench-only values.**
4. Build. Expect 0 errors. Flash size is about 56 kB.
5. Flash with the ST-Link.
6. Open the terminal at 115200 and press RESET.

Power the Blue Pill first and the sensors second.

## Constants (top of `main.c`)

| Constant | Meaning | Production value |
|---|---|---|
| `MQ_BASELINE_MODE` | 0 off, 1 fixed constants, 2 automatic | 2 |
| `MQ_WARMUP_S` | no gas level for this long after power-up | 900 |
| `MQ_BASE_CAPTURE_S` | length of the automatic baseline | 60 |
| `MQ_BASE_DRIFT_MV` | flag DRIFTING if the baseline moved this much | 10 |
| `MQ4/MQ7/MQ2_WARN_MV`, `..._ALARM_MV` | thresholds in mV above baseline | 90/200, 450/900, 100/220 |
| `MQ_N_ON`, `MQ_M_WIN`, `MQ_HYST_MV` | 3 of 5 samples; 30 mV hysteresis | 3, 5, 30 |
| `MQ_VDD_MIN_MV` | supply below this freezes gas levels and counts as a fault | 3000 |
| `MQ_DRIVE_OUTPUTS` | drive buzzer and LED | 1 |
| `MQ_TEST_COMMANDS` | enable fake-gas, ack, self-test and hang keys | 0 for real gas runs |
| `WDG_ENABLE`, `WDG_TIMEOUT_MS` | independent watchdog | 1, 4000 |
| `HR_*`, `SKIN_*`, `WB_*`, `BIO_CONFIRM_S` | body and heat limits, 3 s confirmation | see docs/01 and the file |

**Divider constants** (`MQ*_DIV_NUM`, `MQ*_DIV_DEN`) must match the physical divider: 6 and 10 for the 10k/15k build.

## Buttons

| Button | Pin | Action |
|---|---|---|
| ACK | PB8 | acknowledge a latched alarm (silences the buzzer; the LED stays until the cause clears) |
| PAGE | PB9 | next OLED page (gas and air, vitals, system) |
| TEST | PA4 | self-test: LED 1.5 s and a short beep, plus a status line |
| ON/OFF | PA5 | software standby: OLED off, tasks stopped, outputs off (not a hardware emergency stop) |

## Terminal keys (115200)

| Key | Action | Needs `MQ_TEST_COMMANDS` |
|---|---|---|
| `m` | write a MARK line (use at the moment of a gas exposure) | no |
| `b` | capture a new clean-air baseline. Refused during warm-up, WARN, ALARM or an active capture. **Never press it with gas present.** | no |
| `a` | acknowledge | yes |
| `s` | self-test | yes |
| `x` | hang the loop to test the watchdog | yes |
| `1` `2` `3` | alarm-sized FAKE rise on MQ-4 / MQ-7 / MQ-2 (+400 / +1350 / +420 mV) | yes |
| `4` `5` `6` | warn-sized FAKE rise (+145 / +675 / +160 mV) | yes |
| `0` | remove all FAKE rises | yes |

Pressing a fake key again removes that rise. Every line and the OLED are marked `[FAKE]` or `** FAKE GAS TEST **` while a fake rise is on. A fake rise tests logic, outputs, buttons and logging. **It does not test sensor sensitivity.**

## Reading the log

One line per second:

```
t=123 s | HR=72 bpm SpO2(cal)=97.0% | Skin=33.40 C STABLE | Ambient=26.8 C RH=55.0% WB=20.1 C | Gas=OK MQ4=312(+3) MQ7=1850(-5) MQ2=351(+1) mV
```

(The numbers above are an example of the format, not a measurement.)

| Part | Meaning |
|---|---|
| `HR`, `SpO2(cal)` | heart rate; SpO2 is **not calibrated** even though the label says `(cal)`. `NO FINGER`, `MEASURING`, `HOLD STILL` or `SENSOR FAULT` instead of a guess. |
| `Skin` | wrist skin temperature; `SETTLING` until stable |
| `Ambient`, `RH`, `WB` | DHT11 temperature, humidity, computed wet-bulb; `STALE` or `FAULT` if reads fail |
| `Gas=` | `WARMUP`, `BASELINE`, `OK`, `WARN`, `ALARM` (with `/LATCHED` or `/LATCH-ACK`), `SENSOR FAULT`, `SUPPLY LOW`. Numbers are sensor mV and, in brackets, the change from baseline. |

Other lines: `MQ,t_s,vdd_mv,...` every 5 s (the CSV used for the idle analysis); `MQ1M,...` every minute with mean, min and max; `BASELINE_START`, `BASELINE_SET` (with a `DRIFTING` flag if the readings were still moving), `BASELINE_REFUSED`; `EVT` when a level changes; `LATENCY` (software decision time); `ALARM_LATCHED`, `BUZZER_ON`, `ACK`, `LATCH_CLEAR`; `MARK`; `SELFTEST`; at boot, `Reset flags` and, after a watchdog reset, `*** THIS RESET WAS CAUSED BY THE WATCHDOG ***`.

## Output patterns

| State | LED (PB1) | Buzzer (PB0, active-low) |
|---|---|---|
| WARN | blinks, 250 ms period | silent |
| ALARM latched | solid | 600 ms on, 300 ms off |
| ALARM after ACK | solid | silent |
| Fault | blinks slowly, 1000 ms period | short chirp every 10 s |
| Self-test | solid for 1.5 s | on for 0.3 s |

## No-gas bench checks (do these before any gas run)

1. Boot: banner, `Reset flags`, `MQ ready ... baseline AUTO ... warm-up ... N-of-M 3 of 5`, `Entering main loop`, `Watchdog ON`, then one status line per second.
2. Reading sanity: one analog output on a multimeter within about 3 % of the log; the 3.3 V pin against the logged `vdd`.
3. Keys and buttons: `m` gives `MARK`; `b` during warm-up gives `BASELINE_REFUSED`; TEST gives `SELFTEST`; ACK with no alarm says there is nothing to acknowledge.
4. Watchdog: type `x`; after about 4 s the chip restarts and reports the watchdog.
5. Short-timer build (sensors already warm 60+ min, `MQ_WARMUP_S` shortened): after warm-up `BASELINE_START`, then `BASELINE_SET` without `DRIFTING`, then `Gas=OK` with changes within about 15 mV (MQ-4, MQ-2) and 40 mV (MQ-7).
6. Fake-gas test: key `4` gives WARN after about 3 s, key `1` gives ALARM with a `LATENCY` line, ACK silences the buzzer, key `0` clears and the latch releases.
7. Wire-off: unplug one analog wire; about 3 s later `Gas: SENSOR FAULT` and a slow LED blink; replug recovers.

## Before a real gas run

- Heaters on for at least 60 min (a cold start needs about 35 to 40 min to settle).
- `MQ_WARMUP_S` 900 and `MQ_TEST_COMMANDS` 0 (so fake keys cannot contaminate the data).
- Press `b` just before opening the gas, in clean air, and `m` at the moment of exposure.
- Judge each response as the rise above the level just before that exposure. Allow a long purge: recovery took tens of minutes in our logs.
- Record baseline, peak, rise, seconds to WARN and ALARM, and recovery, with the reference concentration. If the concentration came from dilution, label it approximate.
- Safety: no uncontrolled CO; keep methane far below 1 %; the person who owns the gas handles the valve.

## Troubleshooting

| Symptom | Likely cause | Try |
|---|---|---|
| No output after unplug and replug, but fine after a flash | oscillator start-up timing | power the Blue Pill first; press RESET; the boot-failure handler lights the on-board LED and restarts |
| `TMP117 ... not found` for the first seconds | sensor start-up | wait; it retries every 2 s |
| `Gas: SUPPLY LOW` | 3.3 V rail below `MQ_VDD_MIN_MV` | check the AMS1117 rail and the common ground |
| `Gas: SENSOR FAULT (code 0x01 / 0x02 / 0x04)` | MQ-4 / MQ-7 / MQ-2 analog wire off or shorted | check that wire and its divider |
| `OLED not found at 0x3C` | wiring on PB10 / PB11 or wrong address | check SCL and SDA; the code carries on without the display |
| Build fails on `Buzzer_Pin` | GPIO labels missing | label PB0 `Buzzer` and PB1 `Alarm` in CubeMX |
| Baseline shows `DRIFTING` | sensors still settling | wait and press `b` again in clean air |
