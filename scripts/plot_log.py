import argparse

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

import cartpole_params


def zero_phase_theta_dot(t, theta_raw, window_s=0.05, polyorder=2):
    """Zero-phase local polynomial derivative of the measured angle.

    The fit window is symmetric in time, so the estimate has no phase lag.
    Fitting at the real timestamps keeps dropped samples from being treated
    as if they were evenly spaced.
    """
    theta = np.unwrap(theta_raw)
    t = np.asarray(t, dtype=float)
    half_window = 0.5 * window_s
    min_points = polyorder + 1
    theta_dot = np.empty_like(theta)
    for i, t_i in enumerate(t):
        start = max(t[0], min(t_i - half_window, t[-1] - window_s))
        stop = min(t[-1], start + window_s)
        lo = np.searchsorted(t, start, side="left")
        hi = np.searchsorted(t, stop, side="right")
        if hi - lo < min_points:
            lo = max(0, i - min_points // 2)
            hi = min(len(t), lo + min_points)
            lo = max(0, hi - min_points)
        x = t[lo:hi] - t_i
        theta_dot[i] = np.polyfit(x, theta[lo:hi], polyorder)[-2]
    return theta_dot


def read_metadata(path):
    metadata = {}
    with open(path, encoding="utf-8", errors="replace") as handle:
        for line in handle:
            if not line.startswith("#"):
                break
            body = line[1:].strip()
            if body.startswith("params:"):
                for token in body[len("params:"):].split():
                    key, separator, value = token.partition("=")
                    if separator:
                        metadata[key] = value
    return metadata


def load_log(path):
    metadata = read_metadata(path)
    df = pd.read_csv(path, comment="#")
    if "t_us" not in df.columns:
        raise SystemExit("log has no t_us column")
    t_us = pd.to_numeric(df["t_us"], errors="coerce").to_numpy(dtype=float)
    valid = np.isfinite(t_us)
    df = df[valid].reset_index(drop=True)
    t_us = t_us[valid]
    if len(t_us) < 3:
        raise SystemExit("not enough samples in log")
    t = (t_us - t_us[0]) * 1e-6
    return df, t, metadata


def plot_angle(df, t, ticks_per_rev):
    theta = np.unwrap(
        df["raw_angle"].to_numpy(dtype=float) * 2 * np.pi / ticks_per_rev,
        period=2 * np.pi,
    )
    fig, ax = plt.subplots(figsize=(10, 4))
    ax.plot(t, theta)
    ax.set_xlabel("time [s]")
    ax.set_ylabel("theta [rad]")
    ax.grid(True, alpha=0.3)
    return fig


def plot_balance(df, t):
    t_us = df["t_us"].to_numpy(dtype=float)
    theta_raw = df["theta_raw_rad"].to_numpy(dtype=float)
    theta = df["theta_rad"].to_numpy(dtype=float)
    theta_dot = df["theta_dot_rad_s"].to_numpy(dtype=float)
    x_cm = df["x_m"].to_numpy(dtype=float) * 100
    x_dot_cm_s = df["x_dot_m_s"].to_numpy(dtype=float) * 100
    u = df["u_m_s2"].to_numpy(dtype=float)
    accel_steps = df["accel_steps_s2"].to_numpy(dtype=float)
    log_gap_ms = np.r_[np.nan, np.diff(t_us) * 1e-3]
    if "dt_us" in df.columns:
        dt_ms = df["dt_us"].to_numpy(dtype=float) * 1e-3
    else:
        dt_ms = log_gap_ms

    valid = (
        np.isfinite(t)
        & np.isfinite(theta_raw)
        & np.isfinite(theta)
        & np.isfinite(theta_dot)
        & np.isfinite(x_cm)
        & np.isfinite(x_dot_cm_s)
        & np.isfinite(u)
        & np.isfinite(accel_steps)
    )
    t = t[valid]
    theta_raw = theta_raw[valid]
    theta = theta[valid]
    theta_dot = theta_dot[valid]
    x_cm = x_cm[valid]
    x_dot_cm_s = x_dot_cm_s[valid]
    u = u[valid]
    accel_steps = accel_steps[valid]
    dt_ms = dt_ms[valid]
    log_gap_ms = log_gap_ms[valid]
    t_us = t_us[valid]
    t0_us = t_us[0]
    theta_dot_zero_phase = zero_phase_theta_dot(t, theta_raw)

    fig, axes = plt.subplots(6, 1, sharex=True, figsize=(12, 13))

    ax = axes[0]
    ax.plot(
        t,
        np.rad2deg(theta_raw),
        label="theta raw [deg] (CSV rad x 180/pi)",
        color="C0",
        alpha=0.3,
    )
    ax.plot(
        t,
        np.rad2deg(theta),
        label="theta [deg] (CSV rad x 180/pi)",
        color="C0",
    )
    ax.axhline(0, color="C0", linewidth=0.8, linestyle="--", alpha=0.6)
    ax.set_ylabel("theta [deg]")
    ax.grid(True, alpha=0.3)
    ax.legend(loc="upper right")

    ax = axes[1]
    ax.plot(
        t,
        theta_dot_zero_phase,
        label="theta_dot [rad/s] (zero-phase SG of theta raw)",
        color="C5",
        linewidth=1.2,
    )
    ax.plot(
        t,
        theta_dot,
        label="theta_dot [rad/s] (CSV estimate)",
        color="C1",
    )
    ax.axhline(0, color="C1", linewidth=0.8, linestyle="--", alpha=0.6)
    ax.set_ylabel("theta_dot [rad/s]")
    ax.grid(True, alpha=0.3)
    ax.legend(loc="upper right")

    ax = axes[2]
    ax.plot(t, x_cm, label="x [cm] (CSV m x 100)", color="C2")
    ax.axhline(0, color="C2", linewidth=0.8, linestyle="--", alpha=0.6)
    ax.set_ylabel("x [cm]")
    ax.grid(True, alpha=0.3)
    ax.legend(loc="upper right")

    ax = axes[3]
    ax.plot(
        t,
        x_dot_cm_s,
        label="x_dot [cm/s] (CSV m/s x 100)",
        color="C3",
    )

    ax.axhline(0, color="C3", linewidth=0.8, linestyle="--", alpha=0.6)
    ax.set_ylabel("x_dot [cm/s]")
    ax.grid(True, alpha=0.3)
    ax.legend(loc="upper right")

    ax = axes[4]
    ax.plot(t, u, label="u [m/s^2]", color="C4")
    ax.set_ylabel("u [m/s^2]")
    ax.grid(True, alpha=0.3)

    ax = axes[5]
    ax.plot(t, dt_ms, label="control dt [ms] (dt_us)", color="C6")
    ax.set_xlabel(
        f"time since first captured sample [s] "
        f"(CSV t_us/1e6 - {t0_us * 1e-6:.6f})"
    )
    ax.set_ylabel("dt [ms]")
    ax.grid(True, alpha=0.3)
    ax.legend(loc="upper right")

    missing = np.sum(np.maximum(np.diff(t_us) - np.nanmedian(dt_ms) * 1e3, 0))
    summary = [
        f"t0={t0_us * 1e-6:.6f} s (CSV t_us/1e6) | "
        f"samples={len(t)} duration={t[-1] - t[0]:.2f} s | "
        f"theta peak={np.rad2deg(np.max(np.abs(theta))):.2f} deg, "
        f"rms={np.rad2deg(np.sqrt(np.mean(theta**2))):.2f} deg | "
        f"theta_dot rms err vs zero-phase="
        f"{np.sqrt(np.mean((theta_dot - theta_dot_zero_phase)**2)):.3f} rad/s",
        f"min={np.min(x_dot_cm_s):.2f} cm/s | "
        f"max |u|={np.max(np.abs(u)):.2f} m/s^2 | "
        f"control dt median={np.nanmedian(dt_ms):.3f} ms, "
        f"max={np.nanmax(dt_ms):.3f} ms | "
        f"log gap median={np.nanmedian(log_gap_ms):.3f} ms, "
        f"max={np.nanmax(log_gap_ms):.3f} ms, "
        f"~{missing / (np.nanmedian(dt_ms) * 1e3):.0f} samples missing",
    ]

    fig.suptitle("\n".join(summary), fontsize=9)
    fig.tight_layout()
    return fig


def main():
    parser = argparse.ArgumentParser(
        description="Plot a cartpole CSV log (angle-only or balance)."
    )
    parser.add_argument("logfile")
    parser.add_argument(
        "--save",
        help="save the plot to this path instead of showing it",
    )
    args = parser.parse_args()

    df, t, metadata = load_log(args.logfile)

    if "theta_rad" in df.columns:
        fig = plot_balance(df, t)
    elif "raw_angle" in df.columns:
        ticks_per_rev = metadata.get("encoder_ticks_per_revolution")
        if ticks_per_rev is None:
            ticks_per_rev = cartpole_params.load(
            )["hardware"]["encoder_ticks_per_revolution"]
        fig = plot_angle(df, t, float(ticks_per_rev))
    else:
        columns = ", ".join(str(column) for column in df.columns)
        raise SystemExit(f"unrecognized columns: {columns}")

    if args.save:
        fig.savefig(args.save, dpi=150)
        print(f"Wrote {args.save}")
    else:
        plt.show()


if __name__ == "__main__":
    main()
