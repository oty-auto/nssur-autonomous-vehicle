"""Compile the offline C++ program and compare it to the archived Python core."""

import argparse
import math
import os
from pathlib import Path
import random
import subprocess
import tempfile
from zipfile import ZipFile


HERE = Path(__file__).resolve().parent
PARAMETERS = {
    "lookahead_m": 3.0,
    "minimum_points": 3,
    "wheelbase_m": 1.2,
    "steering_sign": 1.0,
    "max_steer_deg": 55.0,
    "steering_actuator_gain": 4.0,
    "steering_positive_gain": 0.0,
    "steering_negative_gain": 0.0,
    "curve_lookahead_m": 0.0,
    "curve_steering_gain": 0.0,
}
FIELDS = (
    "steering_deg", "saturated", "target_x_m", "target_y_m",
    "curvature_inv_m", "raw_pp_deg", "applied_gain", "unclamped_actuator_deg",
)


def test_cases():
    straight = [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0), (4.0, 0.0)]
    left = [(0.5 * i, 0.02 * i * i) for i in range(18)]
    right = [(x, -y) for x, y in left]
    curved = {"curve_lookahead_m": 5.0, "curve_steering_gain": 4.7}
    tail = [(1.0, 0.0), (2.0, 1.0)]
    yield "straight interpolation", straight, {}, 0, None
    yield "left curve preview", left, curved, 0, None
    yield "right curve preview", right, curved, 0, None
    yield "curve override by directional gain", left, {**curved, "steering_positive_gain": 3}, 0, None
    yield "unbracketed fallback", [(0.2, 0.0), (1.0, 0.2), (2.0, 0.1)], {}, 0, None
    yield "fallback tie follows input order", [(4.0, 0.0), (4.0, 0.0), (0.0, 0.0), (4.0, 0.0)], {}, 0, None
    yield "interpolated guide shift", straight, {}, 0.3, None
    yield "sample guide shift", straight, {"lookahead_m": 2.0}, -0.2, None
    yield "saturation", [(0.2, 0.0), (1.0, 2.0), (2.0, 3.0)], {}, 0, None
    yield "sign changes directional gain", left, {"steering_sign": -1, "steering_negative_gain": 2}, 0, None
    yield "short path", straight[:2], {}, 0, None
    yield "bad point behind vehicle", [(-1.0, math.nan), *straight], {}, 0, None
    yield "zero radius", straight, {"lookahead_m": 0}, 0, None
    yield "invalid gain", straight, {"steering_actuator_gain": -1}, 0, None
    yield "nonfinite limit", straight, {"max_steer_deg": math.inf}, 0, None
    yield "terminal fallback", tail, curved, 0, tail[-1]
    yield "terminal mismatch", tail, {}, 0, (2.0, 0.9)
    yield "terminal out of range", tail, {"lookahead_m": 1}, 0, tail[-1]
    yield "terminal reversed segment", list(reversed(tail)), {}, 0, tail[0]
    yield "forward cutoff", [(0.05, 0.0), (1.0, 0.0), (2.0, 0.0)], {}, 0, None

    rng = random.Random(20261202)
    for i in range(1000):
        step = rng.uniform(0.25, 0.8)
        bend = rng.uniform(-0.06, 0.06)
        lateral = rng.uniform(-0.7, 0.7)
        path = [(step * j, lateral + bend * j * j) for j in range(rng.randint(1, 26))]
        if i % 13 == 0:
            path.insert(0, (-0.4, rng.uniform(-1, 1)))
        if i % 19 == 0:
            path.insert(len(path) // 2, (0.0, 0.0))
        params = {
            "lookahead_m": rng.uniform(1, 4.5),
            "minimum_points": rng.randint(2, 5),
            "steering_sign": rng.choice((-1, 1)),
            "max_steer_deg": rng.choice((15, 55, 90)),
        }
        if i % 3:
            params.update(curved)
        if i % 7 == 0:
            params.update(steering_positive_gain=2.6, steering_negative_gain=3.1)
        shift = rng.uniform(-0.4, 0.4) if i % 2 else 0.0
        endpoint = path[-1] if i % 11 == 0 else None
        yield f"seeded case {i}", path, params, shift, endpoint


def load_reference(archive):
    with ZipFile(archive) as bundle:
        paths = [
            name for name in bundle.namelist()
            if name == "scripts/path_steering_core.py"
            or name.endswith("/scripts/path_steering_core.py")
        ]
        if len(paths) != 1:
            raise ValueError("Expected exactly one archived path_steering_core.py")
        source = bundle.read(paths[0])
    reference = {"__name__": "archived_path_steering_core"}
    exec(compile(source, paths[0], "exec"), reference)
    return reference


def verify(archive):
    reference = load_reference(archive)
    inputs = []
    expectations = []
    for label, path, overrides, shift, endpoint in test_cases():
        params = {**PARAMETERS, **overrides}
        args = [len(path), *params.values(), shift]
        if endpoint is None:
            expected = reference["calculate_steering"](path, params, lateral_shift_m=shift)
        else:
            args.extend(endpoint)
            target = reference["select_terminal_target"](
                path, lookahead_m=params["lookahead_m"], terminal_endpoint_xy=endpoint
            )
            expected = reference["steering_for_target"](target, params)
        args.extend(coordinate for point in path for coordinate in point)
        inputs.append(("path" if endpoint is None else "terminal") + " " + " ".join(map(str, args)))
        expectations.append((label, expected))

    with tempfile.TemporaryDirectory(prefix="nssur-cpp-check-") as temporary:
        executable = Path(temporary) / "pure_pursuit"
        subprocess.run([
            os.environ.get("CXX", "c++"), "-std=c++17", "-Wall", "-Wextra",
            "-Wpedantic", "-Werror", "-O2", str(HERE / "pure_pursuit.cpp"), "-o", str(executable),
        ], check=True)
        output = subprocess.run(
            [str(executable)], input="\n".join(inputs) + "\n", text=True,
            capture_output=True, check=True,
        ).stdout.splitlines()

    if len(output) != len(expectations):
        raise AssertionError(f"Expected {len(expectations)} results, received {len(output)}")
    valid_count = 0
    for (label, expected), row in zip(expectations, output):
        status, *values = row.split()
        if not expected["valid"]:
            if (status, values) != ("invalid", ["0", "0"]):
                raise AssertionError(f"{label}: expected invalid zero output, received {row}")
            continue
        valid_count += 1
        if status != "valid" or len(values) != len(FIELDS):
            raise AssertionError(f"{label}: expected valid result, received {row}")
        for key, value in zip(FIELDS, values):
            if key == "saturated":
                matches = value == str(int(expected[key]))
            else:
                matches = math.isclose(float(value), expected[key], rel_tol=1e-9, abs_tol=1e-9)
            if not matches:
                raise AssertionError(f"{label}: {key}: expected {expected[key]}, received {value}")
    print(f"{len(output)} cases matched ({valid_count} valid, {len(output) - valid_count} invalid).")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", nargs="?", type=Path, default=HERE / "nssur-autonomous-vehicle-source.zip")
    verify(parser.parse_args().archive)
