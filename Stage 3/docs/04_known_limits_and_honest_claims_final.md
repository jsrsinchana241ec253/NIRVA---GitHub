# 04. Known limits and honest claims

What this prototype does and does not claim. If another document in this repository disagrees with this one, this one wins.

## Read this first

NIRVA is a **demonstration prototype**. It is **not approved, certified or tested for underground use**. A heated MQ sensor can ignite flammable gas. It is not a medical device, and it is not a substitute for approved mine gas detectors. It is an extra awareness layer.

## Claims we make, with the evidence

| Claim | Evidence | Where |
|---|---|---|
| The supply and signal chain are stable | controller supply 3340 mV, spread 11 mV over 612 min, no resets; heaters steady within 0.02 V | docs/03 |
| Gas noise and drift are small inside a session | MQ-4 3 to 4 mV, MQ-2 2 to 6 mV, MQ-7 9 to 12 mV | docs/03 |
| A per-session baseline is necessary | MQ-4 idle level varied by up to 12 times between sessions | docs/03 |
| The alarm logic works (confirmation, hysteresis, latch, ACK) | host simulation and bench tests with an injected, labelled FAKE rise | docs/03 |
| The watchdog resets a stalled chip | hang key, boot line reports the watchdog | docs/03 |
| Faults are visible | wire-off, supply and sensor-fault handling | docs/01 |
| Heart rate agrees with a reference (preliminary) | blood-pressure machine | docs/03 |
| Ambient readings agree with a reference | weather site, within about 1 to 2 degC | docs/03 |

## Claims we do **not** make

- Any detection of methane or carbon monoxide at **any concentration**.
- Any SpO2 accuracy. The on-screen `(cal)` label is a mistake: the formula is not calibrated, and in our logs most values are 98 % or higher.
- Any ppm value. There is no calibrated mV-to-ppm relation.
- Any measured gas-to-buzzer latency. Only the software decision time (about 2 s with an injected rise) is known.
- A skin-temperature accuracy. The wrist skin reading differs from an underarm reading by about 2 degC because they are different body sites.
- That the alarm thresholds are detection levels. They are a no-false-alarm floor set from idle data.
- A Kalman filter. It was planned and is **not implemented**.
- Battery operation, an enclosure, a PCB, LoRa or MQTT, dust or NH3 sensing. All are planned, none are built.
- Compliance with any standard. IS 5571:2009, IEC 60079-11, IEC 60529, IEC 62133-2 and IS 16046 were *considered in design*; nothing is certified.
- Novelty of the idea. A similar STM32 mine-wristband system research exists (Wang et al., IEEE CACRE 2025).

## Technical limits

1. **mV above a session baseline, not ppm.** Thresholds are provisional until a gas test sets them.
2. **The device detects a rise; it cannot identify the gas.** MQ sensors respond to alcohols, cleaners, smoke, hydrogen, humidity and temperature.
3. **Heater supply is about 4.65 V (about 86 % of nominal power)**, not 5 V. The MQ-7 runs a constant heater, not its datasheet 5 V / 1.4 V cycle, so datasheet curves are not directly valid.
4. **The baseline assumes clean air at capture.** Gas present during capture hides itself. The baseline is lost on reset and needs a warm-up and capture again.
5. **No slow drift tracker.** The MQ-7 wanders 100 to 300 mV in steps.
6. **Idle events of unknown cause** raised all three sensors together by up to +304 mV (MQ-7).
7. **Cold start is slow.** The MQ-7 needed about 35 min to settle after a cold start; recovery after an event took tens of minutes.
8. **Power is a mains USB adapter.** The battery chain is planned.
9. **SpO2 and heart rate are indicative only**, from a photoplethysmography sensor on a breadboard, and are sensitive to motion and finger pressure.
10. **Boot reliability.** On earlier builds the boot sometimes hung until a replug, and the TMP117 reported "not found" for the first few seconds. A boot-failure restart and a retry were added. The hang improved after the power-supply fix.
11. **Breadboard wiring** is not a vibration- or dust-safe assembly.
12. **Alarm limits for heart rate and skin temperature are team demonstration values**, not medical limits. The wet-bulb numbers follow CMR 2017 Regulation 153(2)(d), but the DHT11-based estimate is not a statutory measurement.

## Constants: production values against bench-only values

Some firmware files in this repository were built for bench testing and carry temporary constants. Always check the constants block at the top of `main.c` before reading any log or making any claim.

| Constant | Production value | Bench-only value that may appear in a file |
|---|---|---|
| `MQ_WARMUP_S` | 900 | 5 |
| `MQ_BASE_CAPTURE_S` | 60 | 10 |
| `MQ_VDD_MIN_MV` | 3000 | 2000 (used with a board whose 3.3 V rail read about 2.54 V) |
| `MQ_TEST_COMMANDS` | 0 for real gas runs | 1 (fake-gas keys on) |


## Safety rules we followed when testing

- Heaters powered only while someone is present and awake, on a non-flammable surface, with no flame nearby.
- No uncontrolled CO: no smoke, combustion, incense, engine exhaust or burning.
- Gas only in tiny, short, supervised exposures, handled by the person who owns the gas. We never opened a gas valve ourselves.
- Methane would be kept far below 1 % (20 % of the lower explosive limit).

## What would change these limits

A gas test with known mixtures, a heater drive that follows the datasheet, a second MQ-7 as a control, a reference oximeter, and certified-grade sensing for any real mine use. See "Next" in the Stage 3 README.
