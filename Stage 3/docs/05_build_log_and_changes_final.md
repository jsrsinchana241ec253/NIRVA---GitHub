# 05. Build log and changes

What we built, in order; what went wrong; how it changed from the Stage 2 plan. Dates come from the team's own working logs. Do not edit a date to make the history look neater.

## Timeline

| Date | What happened |
|---|---|
| 26 to 27 Nov | Power test. Divider verified (ADC 2457 against 2458 expected). Supply measured from the internal reference. First MQ-2 baseline (324 mV). First hysteresis alarm driving the buzzer and LED. |
| 29 to 30 Nov | Gas-test planning. Faculty guide's canister works for methane only; no CO route inside the institute. MAX30205 out of stock, TMP117 ordered instead. |
| 4 Dec | TMP117 brought up (wiring, code, reading on the terminal). |
| 5 to 6 Dec | DHT11 tested in its own project, then merged. MAX30102 added and merged with the TMP117 code. Blue Pill 3.3 V pin sagged to about 2.2 V with a single sensor; sensors moved to an external 3.3 V source. |
| 7 Dec | Power setup frozen (adapter, MB102 module, bench USB-serial and ST-Link). MAX30102, TMP117 and DHT11 all working together. MQ readings next. |
| 10 to 11 Dec | Switched to a spare Blue Pill after a 3V3 problem on the old one. Standalone MQ tests on all three gas sensors. The 11 Dec session was later found invalid (heaters starved). |
| 12 to 13 Dec | 612 minutes of hands-off idle logs at about 4.65 V heater supply. Firmware gains 3-of-5 confirmation, latch with acknowledge, watchdog, automatic baseline, fault logic, latency stamps, buttons and OLED (moved to I2C2). |
| 14 Dec | Reference checks: heart rate against a blood-pressure machine, skin against an underarm thermometer, ambient against a weather site. Visited a testing lab that has 250 ppm CO. |
| 15 Dec | Bench stages on firmware v2.2 (flash 49.9 KB): keys, watchdog and OLED work. LED, buzzer and buttons not yet wired. |
| 16 Dec | Firmware freeze 1: heart-rate, skin and wet-bulb alarms, fourth button (ON/OFF), OLED splash and three pages. Builds with 0 errors; flashed; works on the bench. |
| 16 to 17 Dec | Final hardware layout: one 5 V adapter with an AMS1117 for 3.3 V, four breadboards, wire colour code, solid wire in place of jumper leads. Last spare Blue Pill had a damaged on-board regulator (3V3 pin read 4.7 V), so it is powered through its 3V3 pin from the AMS1117. |
| 17 to 18 Dec | Final firmware ("freeze 3": skin-contact blocks added, production constants restored) and the video shoot of the demonstration, which used a separate demo build with shortened constants|
| 19 Dec | CO test at an external lab with certified 250 ppm CO. **No response seen**; the MQ-7 output fell on both exposures. |
| [FILL: date] | Stage 3 deck and video submitted. |

## Problems we hit, and what we did

| # | Problem | What we found | What we did | Status |
|---|---|---|---|---|
| 1 | Blue Pill 3.3 V sagged to about 2.2 to 2.55 V with sensors on, on three boards | load on the board's own regulator; one board's regulator read 4.7 V | all 3.3 V devices moved to an AMS1117 rail; board powered through its 3V3 pin from it | Resolved |
| 2 | Heaters at 3.45 to 3.79 V from a breadboard strip | strip and cable resistance of 3 to 4 ohms | dedicated 5 V 2 A adapter: 4.62 to 4.68 V, steady within 0.02 V | Resolved (5 V target not met, accepted) |
| 3 | A USB cable and a power module refused to power on | probably the cable or a protection fuse | stopped using that cable | Resolved |
| 4 | Program printed after flashing but not after unplug and replug | probably oscillator start-up timing; clock failure handler hung | boot failure now lights the on-board LED, waits and restarts; power the Blue Pill first | Improved|
| 5 | Idle logs showed events of unknown cause | all three sensors rise together, fast rise, slow recovery | recorded and bounded; thresholds placed above the worst one | **Cause not identified** |
| 6 | Idle level jumped between sessions (MQ-4: 311, 343, 500, 40, 50 mV) | surface state, power cycles, supply, humidity | automatic per-session baseline | Resolved by design |
| 7 | A meter reading on 12 Dec evening disagreed with the log | probably heater interruption or a different quantity | noted | **Open** |
| 8 | Wire-off fault needed a raw ADC value of exactly 0 | design weakness found before delivery | fault now at 3 counts or below | Resolved |
| 9 | A fixed baseline would false-alarm (e.g. old MQ-4 value 175 against real values of 480 or 40) | baseline belongs to the session | automatic baseline mode | Resolved |
| 10 | The first version of confirmation counted "consecutive samples", not 3 of 5 | a claim would have been wrong | real N-of-M implemented | Resolved |
| 11 | 10-minute warm-up too short for a cold start | MQ-7 settled about 35 min after a cold start | warm-up 900 s, plus the `b` key for a later baseline | Resolved |
| 12 | TMP117 skin reading differed from an underarm reading by about 2 degC | different body sites | documented as not an accuracy claim | Documented |
| 13 | TMP117 reported "not found" for the first few seconds; skin no-contact detection took about 65 s | sensor start-up and the contact test | retry every 2 s; faster no-contact detection added | [CONFIRM: result on the final build] |
| 14 | STM32F103 two-byte I2C reads are unreliable | known peripheral issue | TMP117 read as 3 bytes, first two used | Resolved |
| 15 | CH4 and CO sensors untested in real/controlled environment  | Couldnt find the gases for testing at required ppm ; Saved it as future plan for finale | Planned for future |

## Changes since the Stage 2 plan

| Item | Stage 2 plan | Stage 3 build | Reason |
|---|---|---|---|
| Skin temperature | LM35 / MAX30205 | **TMP117** (digital, 1/128 degC) | MAX30205 was out of stock; TMP117 is better in resolution |
| Methane | MQ-2 stand-in | **MQ-4 fitted**, MQ-2 kept for the upper range | MQ-4 covers the low end but cannot reach the upper levels |
| Power | power bank | **USB 5 V 2 A adapter plus AMS1117** | the bank-powered rail could not feed the heaters |
| Divider | 10k/20k and 10k/15k both appeared | **10k/15k** only | ADC pin must stay at or below 3.3 V |
| Display and controls | planned | **OLED with three pages, four buttons** | needed for a visible local alarm and acknowledgement |
| Alarms | gas only | **plus heart rate, skin temperature, wet-bulb** | five-parameter claim |
| Gas logic | threshold | **automatic baseline, 3-of-5, hysteresis, latch, watchdog, fault logic** | session-to-session drift and silent-failure risk |
| Kalman filter | planned | **not implemented** | kept as a stretch item; not claimed |
| LoRa and MQTT, dust and NH3 sensing | planned | **not built** | future work |

## What we would do differently

- Measure the heater supply and the sensor idle level **before** writing alarm logic. We lost most of a week to a starved heater rail.
- Test every sensor against a known stimulus **early**, not at the end. The CO result came with no time left to investigate.
- Keep the gas exposure budget for the diagnosis (control run, dry against humid), not only for the pass attempt.
