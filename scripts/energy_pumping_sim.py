import numpy as np
import matplotlib.pyplot as plt

import cartpole_params

PARAMS = cartpole_params.load()
PHYS = cartpole_params.pendulum(PARAMS)
GAINS = cartpole_params.swingup_gains(PARAMS)
SIM = PARAMS["sim"]
CONTROL = PARAMS["control"]
HARDWARE = PARAMS["hardware"]

kx = GAINS["kx"]
kv = GAINS["kv"]
kE = GAINS["kE"]
w = GAINS["w"]
alpha = GAINS["alpha"]
target_energy_scale = GAINS["target_energy_scale"]

g = PHYS.g
m = PHYS.m_eff
l = PHYS.l_eff
mu = PHYS.mu
rail_halflength = HARDWARE["rail_half_length_m"]
x_soft_limit = GAINS["x_limit"]
umax = CONTROL["max_accel_m_s2"]
x_handoff = CONTROL["handover_x_m"]
theta_handoff = CONTROL["handover_angle_deg"]
dt = SIM["dt_s"]
t_end = SIM["t_end_s"]
x0 = SIM["x0_m"]
th0 = SIM["theta0_rad"]


# ----------------------- control -----------------------


def control(s):
    x, v, th, thd = s
    c = np.cos(th)
    E = (0.5*m*l**2*thd**2 + m*g*l*(1 - c))
    E_TARGET = 2*m*g*l * target_energy_scale
    u_cmd = kE*(E - E_TARGET)*thd*c - kx*x - kv*v

    return cbf(u_cmd, x, v), u_cmd


def cbf(u_cmd, x, v):
    # optimize |u_cmd-u|^2 when a*u >= b and |u|<=umax
    # barrier function h:
    # h(x, v) = x_soft^2 - x^2 - v^2/w^2    (w is tuning constant)
    # h'(x, v) = - 2*x*v - 2*v*u/w^2
    # h' >= -alpha*h  ->                    (alpha is tuning constant)
    # -(2/w^2)*v*u >= 2*x*v - alpha*h(x, v)
    # (    a    )u >= (        b          )
    a = -2.0*v / w**2
    h = x_soft_limit**2 - x**2 - v**2/w**2

    if abs(v) < 1e-4:
        return np.clip(u_cmd, -umax, umax)

    b = 2.0*x*v - alpha*h
    u_cbf = b / a

    lo, hi = -umax, umax
    if a > 0.0:
        lo = max(lo, u_cbf)
    else:
        hi = min(hi, u_cbf)

    if lo > hi:  # infeasible: hard brake
        return -umax if v > 0.0 else umax

    return np.clip(u_cmd, lo, hi)


# ----------------------- simulation -----------------------


def acceleration(s, u):
    x, v, th, thd = s
    sn, cs = np.sin(th), np.cos(th)
    vd = u
    fric = mu * np.tanh(thd / 1e-3)
    # same form as point‑mass with l = l_eff
    thdd = -(g*sn + u*cs) / l - fric
    return np.array([v, vd, thd, thdd])


def simulate():
    s = np.array([x0, 0.0, th0, 0.0])
    hits = 0
    N = int(t_end/dt)
    H = np.empty((N+1, 7))  # t, x, v, th, thd, u, u_cmd
    for k in range(N):
        u, u_cmd = control(s)
        # buffer saturation (acceleration command)
        if (s[0] >= rail_halflength and u > 0) or (s[0] <= -rail_halflength and u < 0):
            u = 0.0

        # --- RK4 with acceleration input ---
        k1 = acceleration(s,           u)
        k2 = acceleration(s + 0.5*dt*k1, u)
        k3 = acceleration(s + 0.5*dt*k2, u)
        k4 = acceleration(s + dt*k3, u)
        s = s + dt*(k1 + 2*k2 + 2*k3 + k4)/6

        # inelastic end stop: kill outward cart velocity
        if abs(s[0]) > rail_halflength:
            hits += 1
            v = s[1]
            s[0] = np.sign(s[0])*rail_halflength
            if (s[0] > 0 and v > 0) or (s[0] < 0 and v < 0):
                s[1] = 0.0
                # angular momentum about pivot: Δω = v·cosθ / l_eff
                s[3] += v*np.cos(s[2])/l

        H[k] = (k*dt, *s, u, u_cmd)
    H[N] = (N*dt, *s, np.nan, np.nan)

    return H


# ----------------------- plots -----------------------


def plot(H):
    t, x, v, th, thd, u, u_cmd = H.T
    E = 0.5*m*l**2*thd**2 + m*g*l*(1 - np.cos(th))
    fig, ax = plt.subplots(4, 1, sharex=True, figsize=(9, 9))
    ax[0].plot(t, x)
    ax[0].axhline(rail_halflength, ls="--", c="r")
    ax[0].axhline(-rail_halflength, ls="--", c="r")
    ax[0].axhline(x_soft_limit, ls="--", c="y")
    ax[0].axhline(-x_soft_limit, ls="--", c="y")
    ax[0].axhline(x_handoff, ls="--", c="g")
    ax[0].axhline(-x_handoff, ls="--", c="g")
    ax[0].set_ylabel("x [m]")
    w = np.where(np.abs(x) >= rail_halflength - 1e-12)[0]
    if len(w):
        ax[0].plot(t[w], x[w], "rx", ms=4)          # wall kisses
    ax[1].plot(t, th)
    ax[1].plot(t, (th + np.pi) % (2*np.pi) - np.pi, alpha=0.3)
    ax[1].axhline(np.pi, ls="--", c="g")
    ax[1].axhline(-np.pi, ls="--", c="g")
    ax[1].axhline(np.pi - np.deg2rad(theta_handoff), ls="--", c="b")
    ax[1].axhline(-np.pi + np.deg2rad(theta_handoff), ls="--", c="b")
    ax[1].axhline(0, ls=":", c="k")
    ax[1].set_ylabel(r"$\theta$ [rad]")
    ax[2].plot(t, E)
    ax[2].axhline(2*m*g*l, ls="--", c="g")
    ax[2].set_ylabel("pole energy")
    ax[3].plot(t, u_cmd, label="u_cmd [m/s^2]", alpha=0.5)
    ax[3].plot(t, u, label="u [m/s^2]")
    ax[3].legend()
    ax[3].set_ylabel("command")
    ax[3].set_xlabel("t [s]")
    plt.tight_layout()
    plt.show()


# ----------------------- main -----------------------
if __name__ == "__main__":
    H = simulate()
    plot(H)
