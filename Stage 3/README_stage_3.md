# NIRVA: Intelligence Beneath the Surface

A wearable safety monitor for underground coal miners. One STM32 reads **heart rate, SpO2, skin temperature, methane/combustible gas, carbon monoxide and wet-bulb heat stress** together, and raises a **local buzzer and LED alarm with no network**.

Vishwakarma Awards 2026-27 | Application ID **VK26-IITH-SM-0280** | Team: Sinchana R (ECE) and Sanjitha LP (Mining Engineering), NITK Surathkal

> **Breadboard demonstration prototype. Not approved, certified or tested for underground use.** A heated MQ sensor can ignite methane. Heart rate and SpO2 are indicative, not diagnostic. Gas readings are mV above a baseline, not ppm.

## How it works

- Sensors: MAX30102 (heart rate, SpO2), TMP117 (skin temperature), MQ-4 and MQ-2 (methane/combustible), MQ-7 (CO), DHT11 (ambient context), on an STM32F103C8T6 Blue Pill with an OLED and four buttons.
- Each gas channel is judged by its rise above a clean-air baseline that the device measures itself after a 900 s warm-up.
- An alarm needs 3 of 5 one-second samples, latches until acknowledged, and faults are always shown. An independent watchdog resets a stalled chip.

## Honest status

| Item | Status |
|---|---|
| Stable supply and signal chain (612 min of idle logs) | Verified |
| Alarm logic, watchdog | Bench-tested with an injected, labelled FAKE rise |
| Heart rate, ambient temperature and humidity | Agree with references (preliminary) |
| Skin temperature | Partial: about 2 degC from an underarm reading, different body sites |
| SpO2 | Not validated: compared with a borrowed fingertip oximeter, NIRVA read up to 4 % higher |
| CO and methane response | Not proven yet; planned for future |
| Real gas-to-buzzer latency | Not measured |
| Kalman filter, battery, LoRa/MQTT, enclosure, PCB | Planned, not built |


# Where to read more

| File | What it covers |
|---|---|
| [docs/01_system_overview_final.md](docs/01_system_overview_final.md) | what each part does and why |
| [docs/02_wiring_and_pin_map_final.md](docs/02_wiring_and_pin_map_final.md) | pins, divider, power, layout |
| [docs/03_test_methodology_and_results_final.md](docs/03_test_methodology_and_results_final.md) | every test and number |
| [docs/04_known_limits_and_honest_claims_final.md](docs/04_known_limits_and_honest_claims_final.md) | what we do and do not claim |
| [docs/05_build_log_and_changes_final.md](docs/05_build_log_and_changes_final.md) | timeline, problems, changes since Stage 2 |
| [docs/06_build_flash_and_use_final.md](docs/06_build_flash_and_use_final.md) | build, flash, keys, log format |

Folders: `firmware/` (code), `testlogs/` (raw logs), `media/` (photos, videos).

## Real-Time (1x Speed) Demo Proof
**[Watch Unedited 1x-Speed Test Clips in Browser (Google Drive Folder)](https://drive.google.com/drive/folders/1F4EE5IInuE_FqvhYGMp_cg3HgQAgVCK2?usp=sharing)**  
*Parts of our submitted videos were sped up to fit competition time limits; this folder holds the normal-speed recordings for clear inspection of the OLED, buzzer/LED latching, and PuTTY logs.*

## Quick start

STM32CubeIDE, device STM32F103C8Tx, SYS Debug = Serial Wire. Replace `Core/Src/main.c` with the firmware file, check the constants block, build, flash with an ST-Link, open a terminal at 115200 baud. Full steps in docs/06.

## Next

CO and methane tests with known gas concentration in a controlled environment, then battery, PCB and enclosure.

