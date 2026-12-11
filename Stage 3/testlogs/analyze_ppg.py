import numpy as np
import matplotlib.pyplot as plt
from scipy.signal import butter, filtfilt, find_peaks

LOG_FILE = "cap2_good.txt"
START_IDX = 250  # Skip no-finger baseline and initial finger settling

# 1. Parse the PuTTY log
idx, tick, red, ir = [], [], [], []
with open(LOG_FILE, "r") as f:
    for line in f:
        if line.startswith("S,"):
            parts = line.strip().split(",")
            if len(parts) == 5:
                idx.append(int(parts[1]))
                tick.append(int(parts[2]))
                red.append(int(parts[3]))
                ir.append(int(parts[4]))

idx = np.array(idx)
tick = np.array(tick)
red = np.array(red, dtype=float)
ir = np.array(ir, dtype=float)

# 2. Compute actual sample rate from the log
fs = (idx[-1] - idx[0]) / ((tick[-1] - tick[0]) / 1000.0)
print(f"Loaded {len(idx)} samples | Actual sample rate: {fs:.2f} Hz")

# 3. Auto-trim to steady finger-on region (skip 2s after placing and 2s before lifting)
on_indices = np.where(ir > 50000)[0]
margin = int(2.0 * fs)
if len(on_indices) <= 2 * margin:
    raise ValueError("Not enough steady finger-on data in this log.")

start_i = on_indices[0] + margin
end_i   = on_indices[-1] - margin

t = (idx[start_i:end_i] - idx[start_i]) / fs
red_s = red[start_i:end_i]
ir_s  = ir[start_i:end_i]

# 4. Tighter bandpass filter (0.8 - 3.5 Hz) to reject slow finger-pressure drift
b, a = butter(2, [0.8 / (0.5 * fs), 3.5 / (0.5 * fs)], btype="band")
ir_ac = filtfilt(b, a, ir_s)
red_ac = filtfilt(b, a, red_s)
ppg = -ir_ac

# Invert so each heartbeat absorption dip becomes an upward peak
ppg = -ir_ac

# 5. Detect heartbeat peaks (minimum 0.4 s between beats -> max 150 BPM)
peaks, _ = find_peaks(ppg, distance=int(0.4 * fs), prominence=np.std(ppg) * 0.5)
ibi_sec = np.diff(t[peaks])  # Inter-beat intervals in seconds
bpm_list = 60.0 / ibi_sec
bpm_median = np.median(bpm_list)

# 6. Compute SpO2 in 4-second windows and take the median (ignores motion twitches)
win = int(4.0 * fs)
r_vals = []
for start in range(0, len(ir_s) - win, win // 2):
    r_ac = np.std(red_ac[start:start + win])
    i_ac = np.std(ir_ac[start:start + win])
    r_dc = np.mean(red_s[start:start + win])
    i_dc = np.mean(ir_s[start:start + win])
    if i_ac > 0 and r_dc > 0 and i_dc > 0:
        r_vals.append((r_ac / r_dc) / (i_ac / i_dc))

R = float(np.median(r_vals))
spo2 = -45.060 * (R ** 2) + 30.354 * R + 94.845

# 7. Plot raw signal + filtered PPG with detected peaks
fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12, 7), sharex=True)

ax1.plot(t, ir_s, label="IR (raw)", color="tab:blue")
ax1.plot(t, red_s, label="RED (raw)", color="tab:red", alpha=0.8)
ax1.set_ylabel("Raw ADC counts")
ax1.set_title("MAX30102 Raw Signal (Finger-On Steady Region)")
ax1.legend()
ax1.grid(True, alpha=0.3)

ax2.plot(t, ppg, label="Filtered IR PPG (inverted)", color="tab:green")
ax2.plot(t[peaks], ppg[peaks], "ro", label=f"Detected Beats ({bpm_median:.1f} BPM)")
ax2.set_xlabel("Time (seconds)")
ax2.set_ylabel("AC amplitude")
ax2.set_title(f"Filtered Heartbeat Wave | BPM = {bpm_median:.1f} | SpO2 = {spo2:.1f}%")
ax2.legend()
ax2.grid(True, alpha=0.3)

plt.tight_layout()
plt.show()