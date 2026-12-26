#!/usr/bin/env python3
"""Convert compact extrinsics YAML entries to rotation-matrix + translation format.

Input entry example:
  T_base_imu0:
    x: 0.65
    y: 0.0
    z: 0.65
    roll: 0.0
    pitch: -1.54
    yaw: 0.0

Output entry example:
  T_base_imu:
    rotation:
      [
        0.030791459, 0.000000000, -0.999525831,
        0.000000000, 1.000000000, 0.000000000,
        0.999525831, 0.000000000, 0.030791459,
      ]
    translation: [0.650000000, 0.000000000, 0.650000000]

Optional derived transforms section in input:
  derived_transforms:
    T_base_lidar0:
      expression: "T_base_imu0 * T_imu0_lidar0"
    T_lidar0_base:
      expression: "inv(T_base_lidar0)"
"""

from __future__ import annotations

import argparse
import math
import re
import sys
from pathlib import Path
from typing import Dict, List, Tuple

import yaml


def normalize_transform_name(name: str, strip_trailing_digits: bool) -> str:
    """Normalize transform key, optionally stripping trailing digits per frame token."""
    if not strip_trailing_digits:
        return name

    if not name.startswith("T_"):
        return name

    parts = name.split("_")
    if len(parts) < 3:
        return name

    prefix = parts[0]
    frame_tokens = parts[1:]
    cleaned_tokens = [re.sub(r"\d+$", "", token) or token for token in frame_tokens]
    return "_".join([prefix, *cleaned_tokens])


def quat_to_rotation_matrix(qw: float, qx: float, qy: float, qz: float) -> Tuple[float, ...]:
    """Convert quaternion (w,x,y,z) to 3x3 matrix in row-major order."""
    norm = math.sqrt(qw * qw + qx * qx + qy * qy + qz * qz)
    if norm <= 0.0:
        raise ValueError("Quaternion has zero norm.")

    w = qw / norm
    x = qx / norm
    y = qy / norm
    z = qz / norm

    xx = x * x
    yy = y * y
    zz = z * z
    xy = x * y
    xz = x * z
    yz = y * z
    wx = w * x
    wy = w * y
    wz = w * z

    return (
        1.0 - 2.0 * (yy + zz),
        2.0 * (xy - wz),
        2.0 * (xz + wy),
        2.0 * (xy + wz),
        1.0 - 2.0 * (xx + zz),
        2.0 * (yz - wx),
        2.0 * (xz - wy),
        2.0 * (yz + wx),
        1.0 - 2.0 * (xx + yy),
    )


def rpy_to_rotation_matrix(roll: float, pitch: float, yaw: float) -> Tuple[float, ...]:
    """Convert RPY (rad) to 3x3 matrix using Rz(yaw)*Ry(pitch)*Rx(roll)."""
    cr = math.cos(roll)
    sr = math.sin(roll)
    cp = math.cos(pitch)
    sp = math.sin(pitch)
    cy = math.cos(yaw)
    sy = math.sin(yaw)

    return (
        cy * cp,
        cy * sp * sr - sy * cr,
        cy * sp * cr + sy * sr,
        sy * cp,
        sy * sp * sr + cy * cr,
        sy * sp * cr - cy * sr,
        -sp,
        cp * sr,
        cp * cr,
    )


def extract_rotation_matrix(entry: Dict[str, float]) -> Tuple[float, ...]:
    """Extract rotation matrix from quaternion if present, otherwise from roll/pitch/yaw."""
    has_quat = all(key in entry for key in ("qw", "qx", "qy", "qz"))
    if has_quat:
        return quat_to_rotation_matrix(
            float(entry["qw"]),
            float(entry["qx"]),
            float(entry["qy"]),
            float(entry["qz"]),
        )

    has_rpy = all(key in entry for key in ("roll", "pitch", "yaw"))
    if has_rpy:
        return rpy_to_rotation_matrix(
            float(entry["roll"]),
            float(entry["pitch"]),
            float(entry["yaw"]),
        )

    raise ValueError("Entry must contain either (qw,qx,qy,qz) or (roll,pitch,yaw).")


def convert_transforms(
    data: Dict[str, Dict[str, float]], strip_trailing_digits: bool
) -> Dict[str, Dict[str, list]]:
    """Convert all transforms to output format."""
    converted: Dict[str, Dict[str, list]] = {}
    for raw_name, raw_entry in data.items():
        if not isinstance(raw_entry, dict):
            raise ValueError(f"Transform '{raw_name}' must map to a dictionary.")

        if not all(axis in raw_entry for axis in ("x", "y", "z")):
            raise ValueError(f"Transform '{raw_name}' missing translation components x/y/z.")

        transform_name = normalize_transform_name(raw_name, strip_trailing_digits)
        if transform_name in converted:
            raise ValueError(
                f"Name collision after normalization: '{raw_name}' -> '{transform_name}' already exists."
            )

        rotation = extract_rotation_matrix(raw_entry)
        translation = [float(raw_entry["x"]), float(raw_entry["y"]), float(raw_entry["z"])]
        converted[transform_name] = {"rotation": list(rotation), "translation": translation}
    return converted


def _to_matrix3(rotation_flat: List[float]) -> List[List[float]]:
    return [
        [rotation_flat[0], rotation_flat[1], rotation_flat[2]],
        [rotation_flat[3], rotation_flat[4], rotation_flat[5]],
        [rotation_flat[6], rotation_flat[7], rotation_flat[8]],
    ]


def _flatten_matrix3(rotation_matrix: List[List[float]]) -> List[float]:
    return [
        rotation_matrix[0][0],
        rotation_matrix[0][1],
        rotation_matrix[0][2],
        rotation_matrix[1][0],
        rotation_matrix[1][1],
        rotation_matrix[1][2],
        rotation_matrix[2][0],
        rotation_matrix[2][1],
        rotation_matrix[2][2],
    ]


def _matmul3(a: List[List[float]], b: List[List[float]]) -> List[List[float]]:
    return [
        [
            a[0][0] * b[0][0] + a[0][1] * b[1][0] + a[0][2] * b[2][0],
            a[0][0] * b[0][1] + a[0][1] * b[1][1] + a[0][2] * b[2][1],
            a[0][0] * b[0][2] + a[0][1] * b[1][2] + a[0][2] * b[2][2],
        ],
        [
            a[1][0] * b[0][0] + a[1][1] * b[1][0] + a[1][2] * b[2][0],
            a[1][0] * b[0][1] + a[1][1] * b[1][1] + a[1][2] * b[2][1],
            a[1][0] * b[0][2] + a[1][1] * b[1][2] + a[1][2] * b[2][2],
        ],
        [
            a[2][0] * b[0][0] + a[2][1] * b[1][0] + a[2][2] * b[2][0],
            a[2][0] * b[0][1] + a[2][1] * b[1][1] + a[2][2] * b[2][1],
            a[2][0] * b[0][2] + a[2][1] * b[1][2] + a[2][2] * b[2][2],
        ],
    ]


def _matvec3(a: List[List[float]], v: List[float]) -> List[float]:
    return [
        a[0][0] * v[0] + a[0][1] * v[1] + a[0][2] * v[2],
        a[1][0] * v[0] + a[1][1] * v[1] + a[1][2] * v[2],
        a[2][0] * v[0] + a[2][1] * v[1] + a[2][2] * v[2],
    ]


def _transpose3(a: List[List[float]]) -> List[List[float]]:
    return [
        [a[0][0], a[1][0], a[2][0]],
        [a[0][1], a[1][1], a[2][1]],
        [a[0][2], a[1][2], a[2][2]],
    ]


def compose_transform(first: Dict[str, list], second: Dict[str, list]) -> Dict[str, list]:
    r1 = _to_matrix3(first["rotation"])
    r2 = _to_matrix3(second["rotation"])
    t1 = first["translation"]
    t2 = second["translation"]
    r = _flatten_matrix3(_matmul3(r1, r2))
    rt2 = _matvec3(r1, t2)
    t = [t1[0] + rt2[0], t1[1] + rt2[1], t1[2] + rt2[2]]
    return {"rotation": r, "translation": t}


def invert_transform(transform: Dict[str, list]) -> Dict[str, list]:
    r = _to_matrix3(transform["rotation"])
    t = transform["translation"]
    r_inv = _transpose3(r)
    t_inv_vec = _matvec3(r_inv, [-t[0], -t[1], -t[2]])
    return {"rotation": _flatten_matrix3(r_inv), "translation": t_inv_vec}


def evaluate_expression(
    expression: str, available_transforms: Dict[str, Dict[str, list]], strip_trailing_digits: bool
) -> Dict[str, list]:
    factors = [item.strip() for item in expression.split("*")]
    if not factors or any(not factor for factor in factors):
        raise ValueError(f"Invalid expression '{expression}'.")

    result = None
    for raw_factor in factors:
        inverse_match = re.fullmatch(r"inv\(([^)]+)\)", raw_factor)
        if inverse_match:
            symbol = normalize_transform_name(inverse_match.group(1).strip(), strip_trailing_digits)
            if symbol not in available_transforms:
                raise KeyError(symbol)
            current = invert_transform(available_transforms[symbol])
        else:
            symbol = normalize_transform_name(raw_factor, strip_trailing_digits)
            if symbol not in available_transforms:
                raise KeyError(symbol)
            current = available_transforms[symbol]

        result = current if result is None else compose_transform(result, current)

    if result is None:
        raise ValueError(f"Expression '{expression}' resolved to empty result.")
    return result


def apply_derived_transforms(
    converted: Dict[str, Dict[str, list]], derived: Dict[str, object], strip_trailing_digits: bool
) -> Dict[str, Dict[str, list]]:
    if not derived:
        return converted

    unresolved: Dict[str, str] = {}
    for raw_name, spec in derived.items():
        if isinstance(spec, str):
            expression = spec
        elif isinstance(spec, dict) and isinstance(spec.get("expression"), str):
            expression = spec["expression"]
        else:
            raise ValueError(
                f"Derived transform '{raw_name}' must be a string expression or a mapping with key 'expression'."
            )
        name = normalize_transform_name(raw_name, strip_trailing_digits)
        if name in converted:
            raise ValueError(f"Derived transform '{raw_name}' collides with existing transform name '{name}'.")
        if name in unresolved:
            raise ValueError(f"Duplicate derived transform name after normalization: '{name}'.")
        unresolved[name] = expression

    available = dict(converted)
    while unresolved:
        progress = False
        pending_names = list(unresolved.keys())
        for name in pending_names:
            expression = unresolved[name]
            try:
                available[name] = evaluate_expression(expression, available, strip_trailing_digits)
                del unresolved[name]
                progress = True
            except KeyError:
                # Dependency not yet available, try in next pass.
                continue

        if not progress:
            unresolved_details = ", ".join([f"{name}: '{expr}'" for name, expr in unresolved.items()])
            raise ValueError(
                "Could not resolve derived transforms (missing dependencies or cyclic expressions): "
                + unresolved_details
            )

    return available


def format_output(converted: Dict[str, Dict[str, list]]) -> str:
    """Render output with the desired matrix/translation formatting."""
    lines = []
    for name, transform in converted.items():
        r = transform["rotation"]
        t = transform["translation"]
        lines.append(f"{name}:")
        lines.append("  rotation:")
        lines.append("    [")
        lines.append(f"      {r[0]:.9f}, {r[1]:.9f}, {r[2]:.9f},")
        lines.append(f"      {r[3]:.9f}, {r[4]:.9f}, {r[5]:.9f},")
        lines.append(f"      {r[6]:.9f}, {r[7]:.9f}, {r[8]:.9f},")
        lines.append("    ]")
        lines.append(f"  translation: [{t[0]:.9f}, {t[1]:.9f}, {t[2]:.9f}]")
    return "\n".join(lines) + "\n"


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Convert compact extrinsics YAML to matrix/translation format.")
    parser.add_argument("input", type=Path, help="Input YAML path")
    parser.add_argument("-o", "--output", type=Path, help="Output YAML path (stdout if omitted)")
    parser.add_argument(
        "--strip-trailing-digits",
        action="store_true",
        help="Strip trailing digits from frame tokens (e.g. imu0 -> imu). Default keeps original names.",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    try:
        with args.input.open("r", encoding="utf-8") as f:
            parsed = yaml.safe_load(f) or {}
        if not isinstance(parsed, dict):
            raise ValueError("Input YAML root must be a mapping of transforms.")

        derived = parsed.get("derived_transforms", {}) if isinstance(parsed.get("derived_transforms", {}), dict) else {}
        raw_transforms = {k: v for k, v in parsed.items() if k != "derived_transforms"}
        converted = convert_transforms(raw_transforms, strip_trailing_digits=args.strip_trailing_digits)
        converted = apply_derived_transforms(converted, derived, strip_trailing_digits=args.strip_trailing_digits)
        rendered = format_output(converted)

        if args.output is None:
            sys.stdout.write(rendered)
        else:
            args.output.write_text(rendered, encoding="utf-8")
    except Exception as exc:  # pylint: disable=broad-except
        print(f"Error: {exc}", file=sys.stderr)
        return 1

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
