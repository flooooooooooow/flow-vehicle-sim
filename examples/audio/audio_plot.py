#!/usr/bin/env python3
"""Spectrograms of the rendered example clips, written to docs/media.

Usage (from the repository root): python3 examples/audio/audio_plot.py [name ...]
Each clip is a 22.05 kHz WAV written by the Flow examples. The colour scale is dB re the
loudest bin of the clip, 70 dB range. Overlays mark the engine orders (firing frequency and its
harmonics) from the engine speed that the example wrote to its CSV or from the sweep law.
"""
import sys, wave, csv, os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import mlab

OUT = "examples/audio/out"
MEDIA = "docs/media"
FS_PA = 2.0


def load(name):
    w = wave.open(os.path.join(OUT, name))
    n = w.getnframes()
    ch = w.getnchannels()
    x = np.frombuffer(w.readframes(n), dtype=np.int16).astype(float) / 32767.0 * FS_PA
    x = x.reshape(-1, ch)
    return x, w.getframerate()


def spec(ax, x, fs, title, fmax=5000):
    mono = x.mean(axis=1) if x.ndim == 2 else x
    S, f, t = mlab.specgram(mono, NFFT=4096, Fs=fs, noverlap=3584, window=mlab.window_hanning)
    db = 10 * np.log10(S + 1e-20)
    db -= db.max()
    im = ax.imshow(db, origin="lower", aspect="auto", extent=[t[0], t[-1], f[0], f[-1]], vmin=-70, vmax=0, cmap="magma")
    ax.set_ylim(0, fmax)
    ax.set_xlabel("time (s)")
    ax.set_ylabel("frequency (Hz)")
    ax.set_title(title)
    return im, t


def orders(ax, t, rpm_of_t, per_rev, hs=(1, 2, 3, 4), color="c"):
    rpm = np.array([rpm_of_t(tt) for tt in t])
    for h in hs:
        ax.plot(t, h * per_rev * rpm / 60.0, color=color, lw=0.6, alpha=0.7, ls="--")


def sweep_rpm(t):
    idle, ramp = 0.7, 5.0
    if t <= idle:
        return 800.0
    u = min(1.0, (t - idle) / ramp)
    if t > idle + ramp:
        return 6480.0
    return 800.0 + 5700.0 * u * u * (3 - 2 * u)


def plot_sweep(name, title, per_rev, png):
    x, fs = load(name)
    fig, ax = plt.subplots(figsize=(9, 4.5))
    im, t = spec(ax, x, fs, title)
    orders(ax, t, sweep_rpm, per_rev)
    fig.colorbar(im, ax=ax, label="dB re peak bin")
    fig.tight_layout()
    fig.savefig(os.path.join(MEDIA, png), dpi=110)
    plt.close(fig)


def read_csv(path):
    with open(path) as f:
        r = csv.reader(f)
        hdr = next(r)
        rows = np.array([[float(v) for v in row] for row in r])
    return hdr, rows


def plot_csv_clip(name, csvname, title, per_rev, png):
    x, fs = load(name)
    hdr, rows = read_csv(os.path.join(OUT, csvname))
    fig, axs = plt.subplots(2, 1, figsize=(9, 6.5), gridspec_kw={"height_ratios": [3, 1]}, sharex=True)
    im, t = spec(axs[0], x, fs, title)
    tt, rpm = rows[:, 0], rows[:, 1]
    for h in (1, 2, 3, 4):
        axs[0].plot(tt, h * per_rev * rpm / 60.0, color="c", lw=0.6, alpha=0.7, ls="--")
    axs[0].set_xlim(0, tt[-1])
    axs[1].plot(tt, rpm, color="k", lw=0.9)
    axs[1].set_ylabel("engine rpm")
    ax2 = axs[1].twinx()
    ax2.plot(tt, rows[:, 2], color="tab:orange", lw=0.9, drawstyle="steps-post")
    ax2.set_ylabel("gear", color="tab:orange")
    ax2.set_ylim(0, 7)
    axs[1].set_xlabel("time (s)")
    fig.colorbar(im, ax=axs, label="dB re peak bin", pad=0.02)
    fig.savefig(os.path.join(MEDIA, png), dpi=110)
    plt.close(fig)


def plot_driveby(name, png):
    x, fs = load(name)
    fig, axs = plt.subplots(2, 1, figsize=(9, 6.5), sharex=True, gridspec_kw={"height_ratios": [3, 1]})
    im, t = spec(axs[0], x, fs, "Drive-by, 20 m/s past a listener 7.5 m from the line, inline four in 4th gear", fmax=3000)
    c, v, f0 = 343.2, 20.0, None
    # expected firing frequency with Doppler (the vehicle passes x = 0 at the clip midpoint)
    tm = t[-1] / 2
    rpm = 20.0 / 0.315 * 1.14 * 3.9 * 60 / (2 * np.pi)
    ff = 2 * rpm / 60.0
    d = 7.5
    for h in (1, 2, 3):
        xs = v * (t - tm)
        vr = -v * (-xs) / np.sqrt(xs ** 2 + d ** 2 + 1e-9)  # radial speed, positive when approaching
        axs[0].plot(t, h * ff * c / (c - np.where(xs < 0, 1, -1) * v * np.abs(xs) / np.sqrt(xs ** 2 + d ** 2)), color="c", lw=0.6, ls="--", alpha=0.7)
    left, right = x[:, 0], x[:, 1]
    tt = np.arange(len(left)) / fs
    axs[1].plot(tt, 20 * np.log10(np.abs(left) + 1e-6), lw=0.3, color="tab:blue", label="left")
    axs[1].plot(tt, 20 * np.log10(np.abs(right) + 1e-6), lw=0.3, color="tab:red", label="right")
    axs[1].set_ylabel("|p| (dB re 1 Pa)")
    axs[1].set_ylim(-70, 10)
    axs[1].legend(loc="lower center", ncol=2)
    axs[1].set_xlabel("time (s)")
    fig.colorbar(im, ax=axs, label="dB re peak bin", pad=0.02)
    fig.savefig(os.path.join(MEDIA, png), dpi=110)
    plt.close(fig)


JOBS = {
    "sweep_i4": lambda: plot_sweep("audio_sweep_i4.wav", "Inline four, idle to rev limiter, full throttle (exterior 7.5 m)", 2, "audio_sweep_i4.png"),
    "sweep_i6": lambda: plot_sweep("audio_sweep_i6.wav", "Inline six, idle to 6500 rpm, full throttle (exterior 7.5 m)", 3, "audio_sweep_i6.png"),
    "sweep_v6": lambda: plot_sweep("audio_sweep_v6_uneven.wav", "V6 uneven firing, idle to 6500 rpm (exterior 7.5 m); dashes at 3 orders", 3, "audio_sweep_v6_uneven.png"),
    "gear": lambda: plot_csv_clip("audio_gear_pull.wav", "audio_gear_pull.csv", "Full-throttle gear pull with upshifts (interior), inline four", 2, "audio_gear_pull.png"),
    "decel": lambda: plot_csv_clip("audio_decel.wav", "audio_decel.csv", "Deceleration with engine braking (interior), inline four", 2, "audio_decel.png"),
    "driveby": lambda: plot_driveby("audio_driveby.wav", "audio_driveby.png"),
}

if __name__ == "__main__":
    os.makedirs(MEDIA, exist_ok=True)
    names = sys.argv[1:] or list(JOBS)
    for n in names:
        try:
            JOBS[n]()
            print("wrote", n)
        except FileNotFoundError as e:
            print("skip", n, e)
