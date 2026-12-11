#!/usr/bin/env python3
"""
NIRVA MAX30102 capture analyser.

Reads a PuTTY log made with LOG_MODE 1 (lines like  S,idx,tick,RED,IR),
prints ONE short summary, and saves the same text to <capture>_summary.txt.
Paste that summary back into the chat. Nothing else is needed.

Install once:   pip install numpy scipy matplotlib
Run:            python analyze_cap.py cap2_good.txt --omron 84 --stopwatch 60.5
Optional:       --oximeter 98      (a borrowed oximeter's SpO2, if you have one)
                --from 12 --to 55  (analyse only these seconds of the capture)
                --plot             (also save <capture>_plot.png)

HR from this script is "indicative". SpO2 numbers are UNCALIBRATED formula
outputs, never a verified result.
"""
import re
import sys
import argparse
import numpy as np
from scipy.signal import butter, filtfilt

THR = 30000          # same finger threshold as the firmware
SAT = 262143         # 18-bit maximum


# ----------------------------------------------------------------- loading
def load(path):
    pat = re.compile(r'^S,(\d+),(\d+),(\d+),(\d+)\s*$')
    rows = {}
    for line in open(path, errors='ignore'):
        m = pat.match(line.strip())
        if m:
            i, t, r, ir = map(int, m.groups())
            rows[i] = (t, r, ir)
    if len(rows) < 100:
        sys.exit("Fewer than 100 valid 'S,idx,tick,RED,IR' lines found. "
                 "Was LOG_MODE 1 on?")
    idx = np.array(sorted(rows))
    arr = np.array([(i,) + rows[i] for i in idx], dtype=float)
    # keep the longest run of consecutive sample numbers
    breaks = np.where(np.diff(arr[:, 0]) != 1)[0]
    gaps = len(breaks)
    edges = np.concatenate(([0], breaks + 1, [len(arr)]))
    k = np.argmax(np.diff(edges))
    arr = arr[edges[k]:edges[k + 1]]
    return arr, gaps


# ---------------------------------------------------------------- helpers
def bandpass(x, fs, lo, hi):
    b, a = butter(2, [lo / (fs / 2), hi / (fs / 2)], btype='band')
    return filtfilt(b, a, x)


def stats(v):
    v = np.asarray(v, dtype=float)
    if len(v) == 0:
        return "n/a"
    return f"{np.median(v):6.1f}  ({v.min():.1f} to {v.max():.1f}, n={len(v)})"


def spo2_quad(R):
    return min(-45.060 * R * R + 30.354 * R + 94.845, 100.0)


def spo2_lin(R):
    return 110.0 - 25.0 * R


def trailing_ma(x, n):
    c = np.cumsum(np.insert(x, 0, 0.0))
    out = np.empty_like(x)
    for i in range(len(x)):
        lo = max(0, i - n + 1)
        out[i] = (c[i + 1] - c[lo]) / (i + 1 - lo)
    return out


# ------------------------------------------------------- HR method A: FFT
def hr_spectral(sig, fs, win=15, step=5, lo=0.9, hi=2.8):
    f = bandpass(sig, fs, 0.7, 3.5)
    w = int(win * fs)
    F = np.fft.rfftfreq(16384, 1 / fs)
    m = (F >= lo) & (F <= hi)
    out = []
    for s in range(0, len(f) - w + 1, int(step * fs)):
        S = np.abs(np.fft.rfft(f[s:s + w] * np.hanning(w), 16384))
        out.append(60 * F[m][np.argmax(S[m])])
    return np.array(out)


# ------------------------------------------- HR method B: autocorrelation
def acorr_bpm(seg, fs, lo_bpm=42, hi_bpm=156):
    seg = seg - seg.mean()
    n = len(seg)
    ac = np.correlate(seg, seg, 'full')[n - 1:]
    if ac[0] <= 0:
        return None, 0.0
    ac = ac / ac[0]
    lmin = max(2, int(np.floor(fs * 60 / hi_bpm)))
    lmax = min(int(np.ceil(fs * 60 / lo_bpm)), n - 2)
    if lmax <= lmin + 2:
        return None, 0.0
    kbest = lmin + int(np.argmax(ac[lmin:lmax + 1]))
    peak = ac[kbest]
    cand = [k for k in range(lmin, lmax + 1)
            if ac[k] >= ac[k - 1] and ac[k] >= ac[k + 1] and ac[k] >= 0.8 * peak]
    k = cand[0] if cand else kbest       # smallest lag: avoids half-rate errors
    y0, y1, y2 = ac[k - 1], ac[k], ac[k + 1]
    den = y0 - 2 * y1 + y2
    d = 0.5 * (y0 - y2) / den if den < 0 else 0.0
    d = max(-0.5, min(0.5, d))
    return 60 * fs / (k + d), float(ac[k])


def hr_acorr(sig, fs, win=15, step=5):
    f = bandpass(sig, fs, 0.7, 3.5)
    w = int(win * fs)
    out = []
    for s in range(0, len(f) - w + 1, int(step * fs)):
        b, _ = acorr_bpm(f[s:s + w], fs)
        if b:
            out.append(b)
    return np.array(out)


# -------------------------------- HR method C: replay of firmware v3 (as is)
def firmware_v3(red, ir, fs_const=26.09):
    WIN, SETTLE = 104, 12
    start = np.argmax(ir > THR)
    pos = start + WIN
    hb, hs, last, hold = [], [], None, 0
    shown, valid = [], 0
    total = 0

    def compute(r, i):
        n = WIN
        x = np.arange(n) - (n - 1) / 2
        dcr, dci = r.mean(), i.mean()
        if dci < THR:
            return None
        slr = (x * r).sum() / (x * x).sum()
        sli = (x * i).sum() / (x * x).sum()
        hr_ = hi_ = lr_ = li_ = 0.0
        ra = np.zeros(n)
        ia = np.zeros(n)
        for k in range(n):
            dr = r[k] - (dcr + slr * x[k])
            di = i[k] - (dci + sli * x[k])
            if k == 0:
                pr, pi_ = dr, di
            hr_ = 0.85 * (hr_ + dr - pr)
            hi_ = 0.85 * (hi_ + di - pi_)
            pr, pi_ = dr, di
            lr_ += 0.55 * (hr_ - lr_)
            li_ += 0.55 * (hi_ - li_)
            ra[k], ia[k] = lr_, li_
        v = n - SETTLE
        sr = np.sqrt((ra[SETTLE:] ** 2).sum() / v)
        si = np.sqrt((ia[SETTLE:] ** 2).sum() / v)
        if si < 20 or sr < 5:
            return None
        corr = (ra[SETTLE:] * ia[SETTLE:]).sum() / (
            np.sqrt((ra[SETTLE:] ** 2).sum() * (ia[SETTLE:] ** 2).sum()) + 1e-6)
        if corr < 0.70:
            return None
        thr = si * 0.45
        pk = []
        for k in range(SETTLE + 1, n - 2):
            if len(pk) >= 16:
                break
            vv = -ia[k]
            if vv > thr and vv > -ia[k - 1] and vv >= -ia[k + 1]:
                if not pk or k - pk[-1] >= 11:
                    pk.append(k)
                elif vv > -ia[pk[-1]]:
                    pk[-1] = k
        if len(pk) < 3:
            return None
        ibi = [pk[k + 1] - pk[k] for k in range(len(pk) - 1)]
        med = sorted(ibi)[len(ibi) // 2]
        bpm = 60 * fs_const / med
        if bpm < 45 or bpm > 150:
            return None
        R = (sr / dcr) / (si / dci)
        if R < 0.1 or R > 1.2:
            return None
        sp = spo2_quad(R)
        if sp < 70:
            return None
        return int(bpm + 0.5), int(sp * 10 + 0.5)

    while pos <= len(ir):
        total += 1
        r = compute(red[pos - WIN:pos], ir[pos - WIN:pos])
        if r:
            valid += 1
            hb = (hb + [r[0]])[-5:]
            hs = (hs + [r[1]])[-5:]
            last = (sorted(hb)[len(hb) // 2], sorted(hs)[len(hs) // 2])
            hold = 0
            shown.append(last)
        elif last and hold < 2:
            hold += 1
            shown.append(last)
        pos += 26
    return shown, valid, total


# ---------------- HR method D: candidate v4 (firmware-friendly)
# 10 s window, simple moving-average filters, DFT scan 45-150 bpm on a 1 bpm
# grid (a Goertzel/DFT scan is cheap in integer maths on the Blue Pill),
# R taken from the red and IR strength AT the heart-rate frequency.
def candidate_v4(red, ir, fs, win_s=10):
    w = int(win_s * fs)
    step = int(round(fs))
    ma = int(round(0.5 * fs))            # 0.5 s moving average = high-pass
    start = int(np.argmax(ir > THR))
    r = red[start:].astype(float)
    i = ir[start:].astype(float)

    def hp_lp(x):
        h = x - trailing_ma(x, ma)
        return trailing_ma(h, 3)

    ra, ia = hp_lp(r), hp_lp(i)
    bpms = np.arange(45, 151, 1.0)
    hb, rs, shown, Rs_out = [], [], [], []
    lock, miss = None, 0
    warm = int(3 * fs)                    # ignore the first 3 s after finger-on
    for e in range(w + ma + warm, len(i) + 1, step):
        sr_, si_ = ra[e - w:e], ia[e - w:e]
        dcr, dci = r[e - w:e].mean(), i[e - w:e].mean()
        if dci < THR or si_.std() < 20 or sr_.std() < 5:
            continue
        if np.corrcoef(sr_, si_)[0, 1] < 0.70:
            continue
        h1, h2 = i[e - w:e - w // 2].mean(), i[e - w // 2:e].mean()
        if abs(h2 - h1) / dci > 0.05:     # DC level still moving: skip window
            continue
        t = np.arange(w) / fs
        win = np.hanning(w)
        E = np.exp(-2j * np.pi * np.outer(bpms / 60.0, t))
        Xi = E @ (si_ * win)
        P = np.abs(Xi) ** 2
        allowed = np.ones(len(P), bool) if lock is None else (
            np.abs(bpms - lock) <= 12)             # track: stay near last answer
        k = int(np.argmax(np.where(allowed, P, -1)))
        quality = P[k] / (P.mean() + 1e-9)
        need = 6.0 if lock is None else 4.0
        if quality < need:
            miss += 1
            if miss >= 8:
                lock, hb, rs = None, [], []
            continue
        miss = 0
        if 0 < k < len(P) - 1:
            den = P[k - 1] - 2 * P[k] + P[k + 1]
            d = 0.5 * (P[k - 1] - P[k + 1]) / den if den < 0 else 0.0
            d = max(-0.5, min(0.5, d))
        else:
            d = 0.0
        bb = bpms[k] + d
        Xr = E[k] @ (sr_ * win)
        R = (abs(Xr) / dcr) / (abs(Xi[k]) / dci)
        hb = (hb + [bb])[-5:]
        rs = (rs + [R])[-5:]
        lock = float(np.median(hb))
        shown.append(lock)
        Rs_out.append(float(np.mean(rs)))
    return np.array(shown), np.array(Rs_out)


# --------------------------------------------------------------- main run
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("capture")
    ap.add_argument("--omron", type=float, help="Omron PULSE reading (bpm)")
    ap.add_argument("--stopwatch", type=float,
                    help="seconds on the stopwatch when you stopped logging")
    ap.add_argument("--oximeter", type=float, help="borrowed oximeter SpO2, in percent")
    ap.add_argument("--from", dest="t0", type=float)
    ap.add_argument("--to", dest="t1", type=float)
    ap.add_argument("--plot", action="store_true")
    a = ap.parse_args()

    arr, gaps = load(a.capture)
    idx, tick, red, ir = arr.T
    N = len(arr)
    span_s = (tick[-1] - tick[0]) / 1000.0
    fs = (N - 1) / span_s
    out = []
    P = out.append
    P(f"=== {a.capture} ===")
    P(f"samples {N}, sample-number gaps {gaps}, duration {span_s:.1f} s, "
      f"rate by Blue Pill clock {fs:.2f} Hz")

    fs_real = fs
    if a.stopwatch:
        # stopwatch must run from the FIRST S line to the LAST S line
        factor = a.stopwatch / span_s
        fs_real = (N - 1) / a.stopwatch
        P(f"stopwatch {a.stopwatch:.1f} s vs first-to-last tick {span_s:.1f} s -> "
          f"clock factor {factor:.3f}, real rate {fs_real:.2f} Hz "
          f"(human timing error about +/-0.3 s = +/-0.5 %)")

    dup = (((ir.astype(int) >> 8) & 0xFF) == (ir.astype(int) & 0xFF))
    fing = ir > THR
    P(f"dupIR {100 * dup[fing].mean() if fing.any() else 0:.2f} % "
      f"(chance is 0.4 %), saturated samples: "
      f"{int(((red >= SAT) | (ir >= SAT)).sum())}")
    if not fing.any():
        P("No finger samples (IR never above 30000). Stopping.")
        finish(out, a)
        return

    # settled segment
    first = int(np.argmax(fing))
    last = len(fing) - 1 - int(np.argmax(fing[::-1]))
    s0 = first + int(5 * fs)
    s1 = last - int(1.5 * fs)
    if a.t0 is not None:
        s0 = int(a.t0 * fs)
    if a.t1 is not None:
        s1 = int(a.t1 * fs)
    s0, s1 = max(s0, 0), min(s1, N)
    if s1 - s0 < int(20 * fs):
        P(f"Settled segment is only {(s1 - s0) / fs:.1f} s (need 20 s+). "
          "Capture a longer still finger.")
        finish(out, a)
        return
    rseg, iseg = red[s0:s1], ir[s0:s1]
    P(f"settled segment {s0 / fs:.1f} s to {s1 / fs:.1f} s | "
      f"IR mean {iseg.mean():.0f}, RED mean {rseg.mean():.0f}")

    fi = bandpass(iseg, fs, 0.7, 3.5)
    fr = bandpass(rseg, fs, 0.7, 3.5)
    corr_all = np.corrcoef(fi, fr)[0, 1]
    P(f"ripple/DC: IR {100 * fi.std() / iseg.mean():.2f} %, "
      f"RED {100 * fr.std() / rseg.mean():.2f} % | red-IR correlation {corr_all:.2f}")

    # ---- heart rate
    A = hr_spectral(iseg, fs)
    B = hr_acorr(iseg, fs)
    C, validC, totC = firmware_v3(red[first:], ir[first:], fs)
    Cb = np.array([c[0] for c in C]) if C else np.array([])
    D, Rd = candidate_v4(red, ir, fs)
    scale = fs_real / fs
    P("")
    P(f"HEART RATE, bpm, using rate {fs:.2f} Hz   median (min to max, n)")
    P(f"  A FFT 15 s windows        {stats(A)}")
    P(f"  B autocorrelation 15 s    {stats(B)}")
    P(f"  C firmware v3 replay      {stats(Cb)}   valid {validC}/{totC} windows")
    P(f"  D candidate v4 (10 s DFT, tracking){stats(D)}")
    if abs(scale - 1) > 0.005:
        P(f"  with the stopwatch-corrected rate ({fs_real:.2f} Hz) multiply by "
          f"{scale:.3f}:  A {np.median(A) * scale:.1f}  B {np.median(B) * scale:.1f}  "
          f"D {np.median(D) * scale:.1f}")
    if a.omron:
        P(f"  vs Omron pulse {a.omron:.0f}: "
          + "  ".join(f"{n} {100 * (np.median(v) - a.omron) / a.omron:+.1f}%"
                      for n, v in (("A", A), ("B", B), ("C", Cb), ("D", D))
                      if len(v)))
        for n, v in (("C", Cb), ("D", D)):
            if len(v):
                worst = np.max(np.abs(v - a.omron)) / a.omron * 100
                P(f"  {n} worst single reading error vs Omron: {worst:.1f} %")

    # ---- R and SpO2 (uncalibrated)
    f0 = np.median(A) / 60.0 if len(A) else 1.4
    lo, hi = max(0.6, f0 - 0.4), min(3.5, f0 + 0.4)
    rf, irf = bandpass(rseg, fs, lo, hi), bandpass(iseg, fs, lo, hi)
    w = int(20 * fs)
    Rs = []
    for s in range(0, len(rf) - w + 1, int(10 * fs)):
        x, y = irf[s:s + w], rf[s:s + w]
        slope = np.dot(x, y) / np.dot(x, x)
        Rs.append(slope * iseg[s:s + w].mean() / rseg[s:s + w].mean())
    P("")
    P("SpO2 (UNCALIBRATED formula output, not a measurement)")
    if Rs:
        Rm = float(np.mean(Rs))
        P(f"  R (20 s windows, band {lo:.2f}-{hi:.2f} Hz) = {Rm:.2f} +/- "
          f"{np.std(Rs):.2f}  (n={len(Rs)})")
        P(f"  generic quadratic {spo2_quad(Rm):.1f} %, linear 110-25R "
          f"{spo2_lin(Rm):.1f} %")
        if a.oximeter:
            P(f"  reference oximeter {a.oximeter:.0f} % -> offset "
              f"{spo2_quad(Rm) - a.oximeter:+.1f} points (ONE point only: an "
              "offset, not a calibration)")
    if C:
        sv = np.array([c[1] for c in C]) / 10.0
        P(f"  firmware v3 replay SpO2 {stats(sv)}")
    if len(Rd):
        P(f"  candidate v4 R {np.median(Rd):.2f} (range {Rd.min():.2f} to "
          f"{Rd.max():.2f}, lock-in at heart-rate frequency)")

    finish(out, a)
    if a.plot:
        plot(a, arr, fs, s0, s1, fi)


def finish(out, a):
    txt = "\n".join(out)
    print(txt)
    name = a.capture.rsplit('.', 1)[0] + "_summary.txt"
    with open(name, "w") as f:
        f.write(txt + "\n")
    print(f"\n[saved to {name}: paste that text into the chat]")


def plot(a, arr, fs, s0, s1, fi):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    idx, tick, red, ir = arr.T
    t = idx / fs
    fig, ax = plt.subplots(2, 1, figsize=(11, 6))
    ax[0].plot(t, ir, label="IR")
    ax[0].plot(t, red, label="RED")
    ax[0].legend()
    ax[0].set_title("raw")
    ax[1].plot(t[s0:s1], fi)
    ax[1].set_title("IR heartbeat ripple (drift removed)")
    ax[1].set_xlabel("seconds")
    plt.tight_layout()
    name = a.capture.rsplit('.', 1)[0] + "_plot.png"
    plt.savefig(name, dpi=80)
    print(f"[plot saved to {name}]")


if __name__ == "__main__":
    main()
