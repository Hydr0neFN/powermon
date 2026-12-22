#!/usr/bin/env python3
"""Draw docs/img/threshold.png: the src/pulse.h detector run on a synthetic signal.

python3 docs/img/make_figures.py
"""
import random
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = Path(__file__).resolve().parent
D = json.loads((HERE / "figures.json").read_text(encoding="utf-8"))

# Palette shared by all repos. OURS = our result; STOCK = baseline.
OURS, OURS_LIGHT, OURS_PALE = "#f47230", "#f9a77e", "#fcd3be"
STOCK, STOCK_DARK = "#8c8c8c", "#555555"
BLUE, SKY, GREEN, PURPLE = "#0072b2", "#56b4e9", "#009e73", "#cc79a7"
INK, MUTED = "#222222", "#666666"

plt.rcParams.update({
    "font.size": 11, "axes.titlesize": 12, "axes.labelsize": 11,
    "axes.edgecolor": "#cccccc", "axes.labelcolor": MUTED, "text.color": INK,
    "xtick.color": MUTED, "ytick.color": INK, "figure.dpi": 150, "savefig.dpi": 150,
    "axes.spines.top": False, "axes.spines.right": False, "axes.spines.left": False,
    "font.family": "DejaVu Sans",
})


def clean(ax, grid="x"):
    ax.grid(axis=grid, color="#e6e6e6", lw=0.8)
    ax.set_axisbelow(True)
    ax.tick_params(length=0)


def finish(fig, name, source, y=-0.06):
    fig.text(0.01, y, source, fontsize=8.5, color=MUTED, ha="left", va="top")
    fig.savefig(HERE / name, bbox_inches="tight", pad_inches=0.2, facecolor="white")
    plt.close(fig)

P, S = D["detector"], D["signal"]
dt = P["sampleMs"]
END_MS = 36000


def run(ramp_ms):
    """Same steps as PulseDetector::update in src/pulse.h."""
    random.seed(3)
    baseline, peak = S["dark"], S["dark"] + P["kMinSwing"]
    high_state, last, sent = False, -10**9, 0
    sig, B, HI, pulses = [], [], [], []
    for i in range(END_MS // dt):
        now = i * dt
        f = 0.0 if now < 8000 else min(1.0, (now - 8000) / ramp_ms)
        on = now > 1000 and now % S["period_ms"] < S["flash_ms"]
        sent += bool(on and now % S["period_ms"] == 0)
        raw = int(S["dark"] + S["rise"] * f + (S["flash"] if on else 0) + random.gauss(0, 1.5))
        swing = max(P["kMinSwing"], peak - baseline)
        if raw < baseline + swing * P["low"]:
            baseline += (raw - baseline) * P["alpha"]
        if raw > peak:
            peak = raw
        else:
            peak -= (peak - baseline) * P["decay"]
        swing = max(P["kMinSwing"], peak - baseline)
        hi, lo = baseline + swing * P["high"], baseline + swing * P["low"]
        armed = int(peak - baseline) >= P["kArmSwing"]
        if armed and not high_state and raw > hi and now - last >= P["minGapMs"]:
            high_state, last = True, now
            pulses.append((now / 1000, raw))
        elif high_state and raw < lo:
            high_state = False
        sig.append(raw)
        B.append(baseline)
        HI.append(hi if armed else float("nan"))
    return sig, B, HI, pulses, sent


fig, axes = plt.subplots(1, 2, figsize=(10, 3.6), sharey=True, gridspec_kw={"wspace": 0.06})
for ax, ramp, title in ((axes[0], 25000, "Light creeps up over 25 s"),
                        (axes[1], 1, "Light jumps up at once")):
    sig, B, HI, pulses, sent = run(ramp)
    t = [i * dt / 1000 for i in range(len(sig))]
    ax.plot(t, sig, color=STOCK, lw=0.8, label="photodiode reading")
    ax.plot(t, B, color=BLUE, lw=1.6, label="baseline (dark level)")
    ax.plot(t, HI, color=OURS_LIGHT, lw=1.6, label="count above this")
    ax.plot([p[0] for p in pulses], [p[1] + 25 for p in pulses], "v", color=OURS, ms=7, label="pulse counted")
    ax.set_title(f"{title}: {len(pulses)} of {sent} counted", loc="left", fontsize=11.5)
    ax.set_xlabel("seconds")
    ax.set_ylim(150, 680)
    clean(ax, "y")
    print(title, len(pulses), sent)
axes[0].set_ylabel("ADC counts")
axes[0].legend(ncol=2, fontsize=9, frameon=False, loc="upper left")
finish(fig, "threshold.png", "Simulation: the detector of src/pulse.h on a synthetic signal (200-count flash, 150-count rise). Not a recording from the meter.", y=-0.04)
