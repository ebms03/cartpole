from __future__ import annotations

import math
import tomllib
from dataclasses import dataclass
from pathlib import Path

PARAMS_PATH = Path(__file__).resolve().parents[1] / "params.toml"


def load(path: Path | str | None = None) -> dict:
    params_path = Path(path) if path is not None else PARAMS_PATH
    with params_path.open("rb") as handle:
        return tomllib.load(handle)


@dataclass(frozen=True)
class Pendulum:
    g: float
    mu: float
    length: float
    offset: float
    inertia: float
    l_eff: float
    m_eff: float
    wn: float


def pendulum(params: dict | None = None) -> Pendulum:
    if params is None:
        params = load()
    physical = params["physical"]
    l0 = physical["l0_m"]
    l1 = physical["l1_m"]
    g = physical["g_m_s2"]
    mu = physical["mu"]
    length = l0 + l1
    offset = (l0 - l1) / 2
    inertia = length**2 / 12 + offset**2
    l_eff = inertia / offset
    m_eff = inertia / l_eff**2
    wn = math.sqrt(g / l_eff)
    return Pendulum(g, mu, length, offset, inertia, l_eff, m_eff, wn)


def swingup_gains(params: dict | None = None) -> dict:
    if params is None:
        params = load()
    swingup = params["control"]["swingup"]
    cbf = params["control"]["cbf"]
    return {
        "kE": swingup["k_e"],
        "kx": swingup["k_x"],
        "kv": swingup["k_x_dot"],
        "w": cbf["w"],
        "alpha": cbf["alpha"],
        "x_limit": cbf["x_limit_m"],
        "target_energy_scale": swingup["target_energy_scale"],
    }
