import argparse
import re
from pathlib import Path

import numpy as np
from scipy.linalg import solve_continuous_are, solve

import cartpole_params


def compute_gain(params):
    phys = cartpole_params.pendulum(params)
    design = params["design"]["lqr"]
    q = np.diag(design["q_diag"])
    r = np.array([[design["r"]]])

    a = np.array([
        [0, 1,     0, 0],
        [0, 0,     0, 0],
        [0, 0,     0, 1],
        [0, 0, phys.wn**2, 0],
    ])

    b = np.array([
        [0],
        [1],
        [0],
        [-phys.wn**2 / phys.g],
    ])

    p = solve_continuous_are(a, b, q, r)
    k = solve(r, b.T @ p)
    return -k.ravel()


def write_gain(path, gain):
    text = path.read_text(encoding="utf-8")
    values = ", ".join(f"{value:.10f}" for value in gain)
    header = "[control.lqr]"
    start = text.find(header)
    if start == -1:
        raise SystemExit(f"could not find {header} in {path}")
    start += len(header)
    pattern = re.compile(r"^(\s*gain\s*=\s*)\[[^\]]*\](.*)$", re.MULTILINE)

    def replace(match):
        return f"{match.group(1)}[{values}]{match.group(2)}"

    tail, count = pattern.subn(replace, text[start:], count=1)
    if count != 1:
        raise SystemExit(f"could not find gain in {header} in {path}")
    path.write_text(text[:start] + tail, encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(
        description="Compute the balancing LQR gain from shared parameters."
    )
    parser.add_argument("--params", type=Path,
                        default=cartpole_params.PARAMS_PATH)
    group = parser.add_mutually_exclusive_group()
    group.add_argument(
        "--write",
        action="store_true",
        help="write the computed gain back to the params file",
    )

    args = parser.parse_args()

    params = cartpole_params.load(args.params)
    gain = compute_gain(params)
    print(gain.tolist())

    if args.write:
        write_gain(args.params, gain)
        print(f"wrote {args.params}")
    else:
        print("run with --write to update the params file")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
