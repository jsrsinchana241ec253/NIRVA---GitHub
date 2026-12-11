# NIRVA, Stage 3
Mine-safety wearable. STM32F103 (Blue Pill), sensors: MAX30102, TMP117, DHT11, MQ-4, MQ-7, MQ-2.

## What is in this folder
- firmware/NIRVA_main: the combined wearable firmware
- firmware/NIRVA_MQ_standalone: gas-sensor logger used for baselines
- test_logs: raw logs from the bench
- docs: wiring and power notes
- media: photos and the video link

## Status
| Item | Status | Evidence |
| MAX30102 + TMP117 + DHT11 | working | firmware/NIRVA_main |
| MQ sensors, baseline | done 11 Dec | test_logs/mq_baseline |
| Gas response (canister) | planned 14 to 17 Dec | |

## How to build
Open the project in STM32CubeIDE, build, flash with ST-Link.