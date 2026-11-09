#!/usr/bin/env python3
"""Verify the Gazebo cylinder position against an expected target.

Usage:
    check_cylinder_pose.py EXPECTED_X EXPECTED_Y [--z EXPECTED_Z] [--tolerance M]

Reads the pose with `ign model --pose -m cylinder_object`, parses the first
numeric [x y z] triple and compares it with the expected position. Exits 0 on
success, 1 on mismatch or read failure.
"""

import argparse
import re
import subprocess
import sys

MODEL_NAME = "cylinder_object"
POSE_LINE = re.compile(
    r"\[\s*(-?\d+(?:\.\d+)?(?:[eE][-+]?\d+)?)"
    r"\s+(-?\d+(?:\.\d+)?(?:[eE][-+]?\d+)?)"
    r"\s+(-?\d+(?:\.\d+)?(?:[eE][-+]?\d+)?)\s*\]"
)


def read_pose() -> tuple[float, float, float]:
    result = subprocess.run(
        ["ign", "model", "--pose", "-m", MODEL_NAME],
        capture_output=True,
        text=True,
        timeout=15,
        check=False,
    )
    if result.returncode != 0:
        raise RuntimeError(
            f"`ign model` failed (exit {result.returncode}): "
            f"{result.stderr.strip() or result.stdout.strip()}"
        )

    for line in result.stdout.splitlines():
        match = POSE_LINE.search(line)
        if match:
            return tuple(float(value) for value in match.groups())

    raise RuntimeError(f"Could not parse a pose from:\n{result.stdout}")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("expected_x", type=float)
    parser.add_argument("expected_y", type=float)
    parser.add_argument("--z", type=float, default=None)
    parser.add_argument("--tolerance", type=float, default=0.05)
    args = parser.parse_args()

    try:
        x, y, z = read_pose()
    except (RuntimeError, subprocess.TimeoutExpired) as exc:
        print(f"FAIL: {exc}", file=sys.stderr)
        return 1

    print(f"Cylinder pose: x={x:.6f} y={y:.6f} z={z:.6f}")
    print(
        f"Expected     : x={args.expected_x:.6f} y={args.expected_y:.6f}"
        + (f" z={args.z:.6f}" if args.z is not None else "")
        + f" (tolerance {args.tolerance:.3f} m)"
    )

    errors = [abs(x - args.expected_x), abs(y - args.expected_y)]
    if args.z is not None:
        errors.append(abs(z - args.z))

    if max(errors) > args.tolerance:
        print("FAIL: cylinder is outside the expected tolerance.", file=sys.stderr)
        return 1

    print("PASS: cylinder reached the expected target.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
