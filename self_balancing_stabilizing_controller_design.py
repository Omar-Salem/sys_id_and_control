#!/usr/bin/env python3
"""
Stabilizing controller design for the CAD-sized self-balancing robot.

Purpose
-------
Design a near-upright state-feedback controller for holding a symmetric
two-wheeled self-balancing robot upright near zero wheel speed.

This script consumes the JSON output from:

    self_balancing_cad_sizing_solver.py --json

The controller is intentionally a stabilizer, not a path-following or
velocity-tracking controller.

State order
-----------
    x = [
        position_m,
        velocity_m_per_s,
        pitch_rad,
        pitch_rate_rad_per_s,
    ]

Input
-----
    u = total_motor_torque_nm

Control law
-----------
    u = -K x
"""

from __future__ import annotations

import argparse
import cmath
import json
import math
from dataclasses import asdict, dataclass
from pathlib import Path


G = 9.80665
DEFAULT_FIRMWARE_OUTPUT_RELATIVE_PATH = (
    "firmware/plants/self_balancing/self_balancing_closed_loop/src/"
    "generated_stabilizing_controller"
)
GENERATED_CONTROLLER_HEADER_NAME = (
    "self_balancing_stabilizing_controller_generated.h"
)
GENERATED_CONTROLLER_SOURCE_NAME = (
    "self_balancing_stabilizing_controller_generated.cpp"
)

# Conservative first-pass LQR state limits used by Bryson-style weights.
MAX_POSITION_M = 0.25
MAX_VELOCITY_M_PER_S = 1.0
MAX_PITCH_RAD = math.radians(8.0)
MAX_PITCH_RATE_RAD_PER_S = math.radians(120.0)

TORQUE_CHECK_PITCH_DEG = [1.0, 3.0, 5.0, 8.0, 10.0]
RICCATI_TOLERANCE = 1e-10
RICCATI_MAX_ITERATIONS = 10_000
ZOH_SERIES_TERMS = 24
POLE_IMAGINARY_ZERO_TOLERANCE = 1e-12


Matrix = list[list[float]]
Vector = list[float]


@dataclass(frozen=True)
class CadSizing:
    source_path: str
    wheel_radius: float
    body_mass: float
    body_com_height: float
    maximum_total_torque: float
    minimum_total_torque: float
    linear_mass_matrix_m11: float
    linear_mass_matrix_m12: float
    linear_mass_matrix_m22: float


@dataclass(frozen=True)
class LinearModel:
    continuous_a: Matrix
    continuous_b: Matrix
    discrete_a: Matrix
    discrete_b: Matrix
    sample_rate_hz: float
    sample_time_seconds: float


@dataclass(frozen=True)
class Pole:
    real: float
    imag: float
    magnitude: float


@dataclass(frozen=True)
class TorqueCheck:
    pitch_deg: float
    pitch_rad: float
    demanded_total_torque_nm: float
    maximum_total_torque_nm: float
    usage_fraction: float
    within_limit: bool


@dataclass(frozen=True)
class ControllerDesign:
    cad_sizing_source: str
    config_source: str
    state_order: list[str]
    input_name: str
    control_law: str
    sample_rate_hz: float
    sample_time_seconds: float
    continuous_a: Matrix
    continuous_b: Matrix
    discrete_a: Matrix
    discrete_b: Matrix
    q_diagonal: Vector
    r: float
    gain_k: Vector
    closed_loop_poles: list[Pole]
    closed_loop_is_stable: bool
    torque_checks: list[TorqueCheck]
    maximum_total_torque_nm: float
    minimum_total_torque_nm: float
    riccati_iteration_count: int
    riccati_converged: bool


@dataclass(frozen=True)
class FirmwareExport:
    output_dir: str
    header_path: str
    source_path: str


def identity(size: int) -> Matrix:
    return [
        [1.0 if row == column else 0.0 for column in range(size)]
        for row in range(size)
    ]


def zeros(row_count: int, column_count: int) -> Matrix:
    return [
        [0.0 for _ in range(column_count)]
        for _ in range(row_count)
    ]


def transpose(matrix: Matrix) -> Matrix:
    return [
        [matrix[row][column] for row in range(len(matrix))]
        for column in range(len(matrix[0]))
    ]


def matrix_add(left: Matrix, right: Matrix) -> Matrix:
    return [
        [
            left[row][column] + right[row][column]
            for column in range(len(left[0]))
        ]
        for row in range(len(left))
    ]


def matrix_subtract(left: Matrix, right: Matrix) -> Matrix:
    return [
        [
            left[row][column] - right[row][column]
            for column in range(len(left[0]))
        ]
        for row in range(len(left))
    ]


def matrix_scale(matrix: Matrix, scalar: float) -> Matrix:
    return [
        [scalar * value for value in row]
        for row in matrix
    ]


def matrix_multiply(left: Matrix, right: Matrix) -> Matrix:
    row_count = len(left)
    column_count = len(right[0])
    shared_count = len(right)
    result = zeros(row_count, column_count)

    for row in range(row_count):
        for column in range(column_count):
            result[row][column] = sum(
                left[row][shared] * right[shared][column]
                for shared in range(shared_count)
            )

    return result


def matrix_trace(matrix: Matrix) -> float:
    return sum(matrix[index][index] for index in range(len(matrix)))


def diagonal(values: Vector) -> Matrix:
    matrix = zeros(len(values), len(values))
    for index, value in enumerate(values):
        matrix[index][index] = value
    return matrix


def max_abs_difference(left: Matrix, right: Matrix) -> float:
    return max(
        abs(left[row][column] - right[row][column])
        for row in range(len(left))
        for column in range(len(left[0]))
    )


def symmetrize(matrix: Matrix) -> Matrix:
    return matrix_scale(
        matrix_add(matrix, transpose(matrix)),
        0.5,
    )


def row_vector_from_matrix(matrix: Matrix) -> Vector:
    if len(matrix) != 1:
        raise ValueError("Expected a 1-row matrix")
    return [float(value) for value in matrix[0]]


def dot(left: Vector, right: Vector) -> float:
    return sum(left[index] * right[index] for index in range(len(left)))


def discretize_zero_order_hold(
    continuous_a: Matrix,
    continuous_b: Matrix,
    sample_time_seconds: float,
) -> tuple[Matrix, Matrix]:
    state_count = len(continuous_a)
    discrete_a = identity(state_count)
    discrete_b = zeros(state_count, 1)
    a_power = identity(state_count)
    factorial = 1.0

    for term_index in range(1, ZOH_SERIES_TERMS + 1):
        a_power = matrix_multiply(a_power, continuous_a)
        factorial *= term_index
        coefficient = sample_time_seconds**term_index / factorial
        discrete_a = matrix_add(
            discrete_a,
            matrix_scale(a_power, coefficient),
        )

    a_power = identity(state_count)
    factorial = 1.0

    for term_index in range(ZOH_SERIES_TERMS):
        if term_index > 0:
            a_power = matrix_multiply(a_power, continuous_a)
            factorial *= term_index

        coefficient = (
            sample_time_seconds ** (term_index + 1)
            / (factorial * (term_index + 1))
        )
        discrete_b = matrix_add(
            discrete_b,
            matrix_scale(
                matrix_multiply(a_power, continuous_b),
                coefficient,
            ),
        )

    return discrete_a, discrete_b


def solve_discrete_lqr(
    discrete_a: Matrix,
    discrete_b: Matrix,
    q: Matrix,
    r: float,
) -> tuple[Vector, Matrix, int, bool]:
    p = q
    a_t = transpose(discrete_a)
    b_t = transpose(discrete_b)

    for iteration_index in range(1, RICCATI_MAX_ITERATIONS + 1):
        p_b = matrix_multiply(p, discrete_b)
        b_t_p_b = matrix_multiply(b_t, p_b)[0][0]
        denominator = r + b_t_p_b

        if denominator <= 0.0:
            raise ValueError("LQR effort denominator must be positive")

        a_t_p = matrix_multiply(a_t, p)
        a_t_p_a = matrix_multiply(a_t_p, discrete_a)
        a_t_p_b = matrix_multiply(a_t_p, discrete_b)
        b_t_p_a = matrix_multiply(matrix_multiply(b_t, p), discrete_a)
        correction = matrix_scale(
            matrix_multiply(a_t_p_b, b_t_p_a),
            1.0 / denominator,
        )
        next_p = symmetrize(
            matrix_add(
                matrix_subtract(a_t_p_a, correction),
                q,
            )
        )

        if max_abs_difference(next_p, p) <= RICCATI_TOLERANCE:
            return (
                calculate_lqr_gain(discrete_a, discrete_b, next_p, r),
                next_p,
                iteration_index,
                True,
            )

        p = next_p

    return (
        calculate_lqr_gain(discrete_a, discrete_b, p, r),
        p,
        RICCATI_MAX_ITERATIONS,
        False,
    )


def calculate_lqr_gain(
    discrete_a: Matrix,
    discrete_b: Matrix,
    p: Matrix,
    r: float,
) -> Vector:
    b_t = transpose(discrete_b)
    denominator = r + matrix_multiply(
        matrix_multiply(b_t, p),
        discrete_b,
    )[0][0]
    gain = matrix_scale(
        matrix_multiply(
            matrix_multiply(b_t, p),
            discrete_a,
        ),
        1.0 / denominator,
    )
    return row_vector_from_matrix(gain)


def characteristic_coefficients(matrix: Matrix) -> list[float]:
    size = len(matrix)
    b_matrix = identity(size)
    coefficients = [1.0]

    for order in range(1, size + 1):
        a_b = matrix_multiply(matrix, b_matrix)
        coefficient = -matrix_trace(a_b) / order
        coefficients.append(coefficient)
        b_matrix = matrix_add(
            a_b,
            matrix_scale(identity(size), coefficient),
        )

    return coefficients


def polynomial_value(coefficients: list[float], value: complex) -> complex:
    result = complex(0.0, 0.0)
    for coefficient in coefficients:
        result = result * value + coefficient
    return result


def polynomial_roots(coefficients: list[float]) -> list[complex]:
    order = len(coefficients) - 1
    radius = 1.0 + max(abs(coefficient) for coefficient in coefficients[1:])
    roots = [
        radius * cmath.exp(2j * math.pi * index / order)
        for index in range(order)
    ]

    for _ in range(200):
        largest_change = 0.0
        next_roots = roots[:]

        for root_index, root in enumerate(roots):
            denominator = complex(1.0, 0.0)
            for other_index, other_root in enumerate(roots):
                if other_index != root_index:
                    denominator *= root - other_root

            if abs(denominator) < 1e-18:
                denominator = complex(1e-18, 0.0)

            correction = polynomial_value(coefficients, root) / denominator
            next_roots[root_index] = root - correction
            largest_change = max(largest_change, abs(correction))

        roots = next_roots
        if largest_change <= 1e-12:
            break

    return sorted(
        roots,
        key=lambda root: (abs(root), root.real, root.imag),
    )


def closed_loop_poles(
    discrete_a: Matrix,
    discrete_b: Matrix,
    gain: Vector,
) -> list[Pole]:
    gain_matrix = [gain]
    closed_loop_a = matrix_subtract(
        discrete_a,
        matrix_multiply(discrete_b, gain_matrix),
    )
    roots = polynomial_roots(characteristic_coefficients(closed_loop_a))
    return [
        pole_from_root(root)
        for root in roots
    ]


def pole_from_root(root: complex) -> Pole:
    real = root.real
    imag = root.imag

    if abs(imag) <= POLE_IMAGINARY_ZERO_TOLERANCE:
        imag = 0.0

    return Pole(
        real=real,
        imag=imag,
        magnitude=math.hypot(real, imag),
    )


def load_json(path: Path) -> dict:
    with path.open(encoding="utf-8") as stream:
        payload = json.load(stream)

    if not isinstance(payload, dict):
        raise ValueError(f"{path} must contain a JSON object")

    return payload


def load_config_json(path: Path) -> dict:
    return load_config_json_with_stack(path.resolve(), [])


def load_config_json_with_stack(path: Path, config_stack: list[Path]) -> dict:
    if path in config_stack:
        raise ValueError(f"Config extends cycle includes: {path}")

    payload = load_json(path)
    extends_path = payload.pop("extends", None)
    if extends_path is None:
        return payload

    base_path = resolve_config_extends_path(path, extends_path)
    base_payload = load_config_json_with_stack(
        base_path,
        [*config_stack, path],
    )
    return merge_config_payload(base_payload, payload)


def resolve_config_extends_path(path: Path, extends_path: object) -> Path:
    if not isinstance(extends_path, str) or not extends_path.strip():
        raise ValueError(f"{path}: extends must be a nonempty path")

    resolved_path = Path(extends_path.strip())
    if not resolved_path.is_absolute():
        resolved_path = path.parent / resolved_path

    return resolved_path.resolve()


def merge_config_payload(base_payload: dict, overlay_payload: dict) -> dict:
    merged_payload = dict(base_payload)
    for key, value in overlay_payload.items():
        base_value = merged_payload.get(key)
        if isinstance(base_value, dict) and isinstance(value, dict):
            merged_payload[key] = merge_config_payload(base_value, value)
        else:
            merged_payload[key] = value

    return merged_payload


def read_sample_rate_hz(config_path: Path) -> float:
    payload = load_config_json(config_path)
    sample_rate_hz = payload.get("mcu", {}).get("sampleRateHz")
    return require_positive_float(
        "config.mcu.sampleRateHz",
        sample_rate_hz,
    )


def load_cad_sizing(cad_sizing_json_path: Path) -> CadSizing:
    payload = load_json(cad_sizing_json_path)
    solver = payload.get("solver", payload)

    if not isinstance(solver, dict):
        raise ValueError(
            f"{cad_sizing_json_path} must contain a solver object"
        )

    wheel_radius = read_wheel_radius(solver)

    return CadSizing(
        source_path=str(cad_sizing_json_path),
        wheel_radius=wheel_radius,
        body_mass=read_positive_field(solver, "body_mass"),
        body_com_height=read_positive_field(solver, "body_com_height"),
        maximum_total_torque=read_positive_field(
            solver,
            "maximum_total_torque",
        ),
        minimum_total_torque=read_positive_field(
            solver,
            "minimum_total_torque",
        ),
        linear_mass_matrix_m11=read_positive_field(
            solver,
            "linear_mass_matrix_M11",
        ),
        linear_mass_matrix_m12=read_finite_field(
            solver,
            "linear_mass_matrix_M12",
        ),
        linear_mass_matrix_m22=read_positive_field(
            solver,
            "linear_mass_matrix_M22",
        ),
    )


def read_wheel_radius(solver: dict) -> float:
    if "wheel_radius" in solver:
        return read_positive_field(solver, "wheel_radius")

    maximum_total_torque = read_positive_field(
        solver,
        "maximum_total_torque",
    )
    maximum_ideal_drive_force = read_positive_field(
        solver,
        "maximum_ideal_drive_force",
    )
    return maximum_total_torque / maximum_ideal_drive_force


def read_positive_field(payload: dict, field_name: str) -> float:
    return require_positive_float(field_name, payload.get(field_name))


def read_finite_field(payload: dict, field_name: str) -> float:
    value = payload.get(field_name)
    if not is_number(value) or not math.isfinite(value):
        raise ValueError(f"{field_name} must be a finite number")
    return float(value)


def require_positive_float(name: str, value: object) -> float:
    if not is_number(value) or not math.isfinite(value) or value <= 0.0:
        raise ValueError(f"{name} must be a finite positive number")
    return float(value)


def is_number(value: object) -> bool:
    return type(value) in (int, float)


def build_linear_model(cad: CadSizing, sample_rate_hz: float) -> LinearModel:
    determinant = (
        cad.linear_mass_matrix_m11 * cad.linear_mass_matrix_m22
        - cad.linear_mass_matrix_m12**2
    )

    if determinant <= 0.0:
        raise ValueError("CAD sizing mass matrix must be positive definite")

    inv_m11 = cad.linear_mass_matrix_m22 / determinant
    inv_m12 = -cad.linear_mass_matrix_m12 / determinant
    inv_m21 = inv_m12
    inv_m22 = cad.linear_mass_matrix_m11 / determinant
    gravity_coefficient = cad.body_mass * G * cad.body_com_height

    theta_to_x_accel = inv_m12 * gravity_coefficient
    theta_to_pitch_accel = inv_m22 * gravity_coefficient
    torque_to_x_accel = inv_m11 / cad.wheel_radius - inv_m12
    torque_to_pitch_accel = inv_m21 / cad.wheel_radius - inv_m22

    continuous_a = [
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, theta_to_x_accel, 0.0],
        [0.0, 0.0, 0.0, 1.0],
        [0.0, 0.0, theta_to_pitch_accel, 0.0],
    ]
    continuous_b = [
        [0.0],
        [torque_to_x_accel],
        [0.0],
        [torque_to_pitch_accel],
    ]
    sample_time_seconds = 1.0 / sample_rate_hz
    discrete_a, discrete_b = discretize_zero_order_hold(
        continuous_a,
        continuous_b,
        sample_time_seconds,
    )

    return LinearModel(
        continuous_a=continuous_a,
        continuous_b=continuous_b,
        discrete_a=discrete_a,
        discrete_b=discrete_b,
        sample_rate_hz=sample_rate_hz,
        sample_time_seconds=sample_time_seconds,
    )


def design_controller(
    cad: CadSizing,
    config_source: str,
    sample_rate_hz: float,
) -> ControllerDesign:
    model = build_linear_model(cad, sample_rate_hz)
    q_diagonal = [
        1.0 / MAX_POSITION_M**2,
        1.0 / MAX_VELOCITY_M_PER_S**2,
        1.0 / MAX_PITCH_RAD**2,
        1.0 / MAX_PITCH_RATE_RAD_PER_S**2,
    ]
    q = diagonal(q_diagonal)
    r = 1.0 / cad.maximum_total_torque**2
    gain, _, iteration_count, converged = solve_discrete_lqr(
        model.discrete_a,
        model.discrete_b,
        q,
        r,
    )
    poles = closed_loop_poles(
        model.discrete_a,
        model.discrete_b,
        gain,
    )
    torque_checks = build_torque_checks(gain, cad.maximum_total_torque)

    return ControllerDesign(
        cad_sizing_source=cad.source_path,
        config_source=config_source,
        state_order=[
            "position_m",
            "velocity_m_per_s",
            "pitch_rad",
            "pitch_rate_rad_per_s",
        ],
        input_name="total_motor_torque_nm",
        control_law="total_motor_torque_nm = -K * state",
        sample_rate_hz=model.sample_rate_hz,
        sample_time_seconds=model.sample_time_seconds,
        continuous_a=model.continuous_a,
        continuous_b=model.continuous_b,
        discrete_a=model.discrete_a,
        discrete_b=model.discrete_b,
        q_diagonal=q_diagonal,
        r=r,
        gain_k=gain,
        closed_loop_poles=poles,
        closed_loop_is_stable=all(pole.magnitude < 1.0 for pole in poles),
        torque_checks=torque_checks,
        maximum_total_torque_nm=cad.maximum_total_torque,
        minimum_total_torque_nm=cad.minimum_total_torque,
        riccati_iteration_count=iteration_count,
        riccati_converged=converged,
    )


def build_torque_checks(
    gain: Vector,
    maximum_total_torque: float,
) -> list[TorqueCheck]:
    checks: list[TorqueCheck] = []
    for pitch_deg in TORQUE_CHECK_PITCH_DEG:
        pitch_rad = math.radians(pitch_deg)
        demanded_total_torque = abs(dot(gain, [0.0, 0.0, pitch_rad, 0.0]))
        checks.append(
            TorqueCheck(
                pitch_deg=pitch_deg,
                pitch_rad=pitch_rad,
                demanded_total_torque_nm=demanded_total_torque,
                maximum_total_torque_nm=maximum_total_torque,
                usage_fraction=demanded_total_torque / maximum_total_torque,
                within_limit=demanded_total_torque <= maximum_total_torque,
            )
        )
    return checks


def design_to_json_payload(design: ControllerDesign) -> dict:
    return asdict(design)


def export_firmware_controller(
    design: ControllerDesign,
    output_dir: Path,
) -> FirmwareExport:
    output_dir.mkdir(parents=True, exist_ok=True)
    header_path = output_dir / GENERATED_CONTROLLER_HEADER_NAME
    source_path = output_dir / GENERATED_CONTROLLER_SOURCE_NAME

    header_path.write_text(
        "\n".join(firmware_header_lines()) + "\n",
        encoding="utf-8",
    )
    source_path.write_text(
        "\n".join(firmware_source_lines(design)) + "\n",
        encoding="utf-8",
    )

    return FirmwareExport(
        output_dir=str(output_dir),
        header_path=str(header_path),
        source_path=str(source_path),
    )


def firmware_header_lines() -> list[str]:
    return [
        "#pragma once",
        "",
        "namespace self_balancing {",
        "",
        "struct StabilizingControllerState {",
        "  float positionM;",
        "  float velocityMps;",
        "  float pitchRad;",
        "  float pitchRateRadps;",
        "};",
        "",
        "struct StabilizingControllerGains {",
        "  float position;",
        "  float velocity;",
        "  float pitch;",
        "  float pitchRate;",
        "};",
        "",
        "struct StabilizingControllerOutput {",
        "  float requestedTotalTorqueNm;",
        "  float saturatedTotalTorqueNm;",
        "  float leftMotorTorqueNm;",
        "  float rightMotorTorqueNm;",
        "  float normalizedTorqueCommand;",
        "};",
        "",
        "const StabilizingControllerGains& stabilizingControllerGains();",
        "float stabilizingControllerSampleRateHz();",
        "float stabilizingControllerSampleTimeSeconds();",
        "float stabilizingControllerMinimumTotalTorqueNm();",
        "float stabilizingControllerMaximumTotalTorqueNm();",
        "float computeRequestedTotalTorqueNm(",
        "  const StabilizingControllerState& state);",
        "float clampTotalTorqueNm(float totalTorqueNm);",
        "StabilizingControllerOutput updateStabilizingController(",
        "  const StabilizingControllerState& state);",
        "",
        "}  // namespace self_balancing",
    ]


def firmware_source_lines(design: ControllerDesign) -> list[str]:
    gain = design.gain_k

    return [
        "// Generated by self_balancing_stabilizing_controller_design.py.",
        "// Do not edit by hand.",
        "//",
        "// State order:",
        "//   position_m, velocity_m_per_s, pitch_rad, pitch_rate_rad_per_s",
        "// Control law:",
        "//   total_motor_torque_nm = -K * state",
        "//",
        "// This controller outputs torque. Convert torque to PWM in the",
        "// motor-drive layer using the measured motor characterization.",
        "",
        f"#include \"{GENERATED_CONTROLLER_HEADER_NAME}\"",
        "",
        "namespace {",
        f"constexpr float kSampleRateHz = {cpp_float_literal(design.sample_rate_hz)};",
        f"constexpr float kSampleTimeSeconds = {cpp_float_literal(design.sample_time_seconds)};",
        f"constexpr float kMinimumTotalTorqueNm = {cpp_float_literal(design.minimum_total_torque_nm)};",
        f"constexpr float kMaximumTotalTorqueNm = {cpp_float_literal(design.maximum_total_torque_nm)};",
        "",
        "const self_balancing::StabilizingControllerGains kGains = {",
        f"  {cpp_float_literal(gain[0])},",
        f"  {cpp_float_literal(gain[1])},",
        f"  {cpp_float_literal(gain[2])},",
        f"  {cpp_float_literal(gain[3])}",
        "};",
        "",
        "float clampValue(float value, float lowerLimit, float upperLimit) {",
        "  if (value < lowerLimit) {",
        "    return lowerLimit;",
        "  }",
        "",
        "  if (value > upperLimit) {",
        "    return upperLimit;",
        "  }",
        "",
        "  return value;",
        "}",
        "}  // namespace",
        "",
        "namespace self_balancing {",
        "",
        "const StabilizingControllerGains& stabilizingControllerGains() {",
        "  return kGains;",
        "}",
        "",
        "float stabilizingControllerSampleRateHz() {",
        "  return kSampleRateHz;",
        "}",
        "",
        "float stabilizingControllerSampleTimeSeconds() {",
        "  return kSampleTimeSeconds;",
        "}",
        "",
        "float stabilizingControllerMinimumTotalTorqueNm() {",
        "  return kMinimumTotalTorqueNm;",
        "}",
        "",
        "float stabilizingControllerMaximumTotalTorqueNm() {",
        "  return kMaximumTotalTorqueNm;",
        "}",
        "",
        "float computeRequestedTotalTorqueNm(",
        "    const StabilizingControllerState& state) {",
        "  return -(",
        "    kGains.position * state.positionM +",
        "    kGains.velocity * state.velocityMps +",
        "    kGains.pitch * state.pitchRad +",
        "    kGains.pitchRate * state.pitchRateRadps);",
        "}",
        "",
        "float clampTotalTorqueNm(float totalTorqueNm) {",
        "  return clampValue(",
        "    totalTorqueNm,",
        "    -kMaximumTotalTorqueNm,",
        "    kMaximumTotalTorqueNm);",
        "}",
        "",
        "StabilizingControllerOutput updateStabilizingController(",
        "    const StabilizingControllerState& state) {",
        "  const float requestedTotalTorqueNm =",
        "    computeRequestedTotalTorqueNm(state);",
        "  const float saturatedTotalTorqueNm =",
        "    clampTotalTorqueNm(requestedTotalTorqueNm);",
        "  const float oneMotorTorqueNm = 0.5f * saturatedTotalTorqueNm;",
        "",
        "  StabilizingControllerOutput output;",
        "  output.requestedTotalTorqueNm = requestedTotalTorqueNm;",
        "  output.saturatedTotalTorqueNm = saturatedTotalTorqueNm;",
        "  output.leftMotorTorqueNm = oneMotorTorqueNm;",
        "  output.rightMotorTorqueNm = oneMotorTorqueNm;",
        "  output.normalizedTorqueCommand =",
        "    saturatedTotalTorqueNm / kMaximumTotalTorqueNm;",
        "  return output;",
        "}",
        "",
        "}  // namespace self_balancing",
    ]


def cpp_float_literal(value: float) -> str:
    if not math.isfinite(value):
        raise ValueError("Generated firmware values must be finite")

    literal = f"{value:.9g}"
    if "." not in literal and "e" not in literal.lower():
        literal = f"{literal}.0"
    return f"{literal}f"


def print_firmware_export(export: FirmwareExport) -> None:
    print()
    print("FIRMWARE EXPORT")
    print("-" * 78)
    print(f"  Output dir:                     {export.output_dir}")
    print(f"  Header:                         {export.header_path}")
    print(f"  Source:                         {export.source_path}")
    print()


def print_report(design: ControllerDesign) -> None:
    print()
    print("=" * 78)
    print("SELF-BALANCING STABILIZING CONTROLLER DESIGN")
    print("=" * 78)
    print()
    print("SOURCES")
    print("-" * 78)
    print(f"  CAD sizing JSON:                {design.cad_sizing_source}")
    print(f"  Config JSON:                    {design.config_source}")
    print()
    print("MODEL")
    print("-" * 78)
    print(f"  Sample rate:                    {design.sample_rate_hz:.6g} Hz")
    print(f"  Sample time:                    {design.sample_time_seconds:.6g} s")
    print("  State order:                    " + ", ".join(design.state_order))
    print(f"  Input:                          {design.input_name}")
    print()
    print("LQR")
    print("-" * 78)
    print("  Control law:                    " + design.control_law)
    print("  K:                              " + format_vector(design.gain_k))
    print(f"  Riccati iterations:             {design.riccati_iteration_count}")
    print(f"  Riccati converged:              {design.riccati_converged}")
    print(f"  Closed-loop stable:             {design.closed_loop_is_stable}")
    print()
    print("DISCRETE CLOSED-LOOP POLES")
    print("-" * 78)
    for pole in design.closed_loop_poles:
        print(
            "  "
            f"{pole.real:+.6f}{pole.imag:+.6f}j"
            f" |z|={pole.magnitude:.6f}"
        )
    print()
    print("TORQUE SANITY CHECK")
    print("-" * 78)
    print(
        f"  Max total torque:               "
        f"{design.maximum_total_torque_nm:.6g} N.m"
    )
    for check in design.torque_checks:
        status = "OK" if check.within_limit else "LIMIT"
        print(
            f"  {check.pitch_deg:>4.1f} deg pitch:              "
            f"{check.demanded_total_torque_nm:.6g} N.m "
            f"({100.0 * check.usage_fraction:.1f}% max) {status}"
        )
    print()
    print("=" * 78)


def format_vector(values: Vector) -> str:
    return "[" + ", ".join(f"{value:.9g}" for value in values) + "]"


def default_config_path() -> Path:
    return (
        Path(__file__).resolve().parents[5]
        / "firmware"
        / "plants"
        / "self_balancing"
        / "config.json"
    )


def parser() -> argparse.ArgumentParser:
    argument_parser = argparse.ArgumentParser(
        description=(
            "Design a near-upright stabilizing LQR controller from the "
            "self-balancing CAD sizing JSON."
        )
    )
    argument_parser.add_argument(
        "--cad-sizing-json",
        type=str,
        required=True,
        metavar="JSON",
        help=(
            "JSON output from self_balancing_cad_sizing_solver.py --json."
        ),
    )
    argument_parser.add_argument(
        "--config-json",
        type=str,
        default=str(default_config_path()),
        metavar="JSON",
        help=(
            "Shared self-balancing plant config JSON containing "
            "mcu.sampleRateHz. Defaults to firmware/plants/self_balancing/"
            "config.json."
        ),
    )
    argument_parser.add_argument(
        "--json",
        action="store_true",
        help="Print machine-readable controller design JSON.",
    )
    argument_parser.add_argument(
        "--firmware-output-dir",
        type=str,
        default="",
        metavar="DIR",
        help=(
            "Optional directory where generated self-balancing controller "
            "C++ files are written. Suggested target: " +
            DEFAULT_FIRMWARE_OUTPUT_RELATIVE_PATH
        ),
    )
    return argument_parser


def main() -> None:
    argument_parser = parser()
    args = argument_parser.parse_args()
    cad_sizing_json_path = Path(args.cad_sizing_json)
    config_json_path = Path(args.config_json)
    firmware_output_dir = Path(args.firmware_output_dir) if (
        args.firmware_output_dir
    ) else None

    try:
        cad = load_cad_sizing(cad_sizing_json_path)
        sample_rate_hz = read_sample_rate_hz(config_json_path)
        design = design_controller(
            cad,
            str(config_json_path),
            sample_rate_hz,
        )
        firmware_export = None
        if firmware_output_dir is not None:
            firmware_export = export_firmware_controller(
                design,
                firmware_output_dir,
            )
    except (OSError, ValueError) as exc:
        argument_parser.error(str(exc))

    if args.json:
        payload = design_to_json_payload(design)
        if firmware_export is not None:
            payload["firmware_export"] = asdict(firmware_export)
        print(json.dumps(payload, indent=2))
    else:
        print_report(design)
        if firmware_export is not None:
            print_firmware_export(firmware_export)


if __name__ == "__main__":
    main()
