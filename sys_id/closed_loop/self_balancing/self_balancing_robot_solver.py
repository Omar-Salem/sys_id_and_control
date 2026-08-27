#!/usr/bin/env python3
"""
First-pass geometry and dynamics solver for a symmetric two-wheel
self-balancing robot.

UNITS
-----
Dimensions : metres
Masses     : kilograms
Torque     : N.m
Inertia    : kg.m^2


LAYOUT
------
* Two identical wheels.
* Two identical coaxial motors.
* Motor centres lie on the wheel axle.
* Battery is centred above the axle.
* Battery is parallel to the axle.
* Chassis/frame is above the wheels/axle.
* Ground contact is ideal rolling without slip.
* Chassis/frame is optional.
* If chassis mass is omitted, the frame is treated as negligible.


BATTERY
-------
The battery is always centred above the axle and parallel to it.

The solver calculates:

    Battery lower side above axle

as:

    motor radius + battery/motor clearance

The battery COM is:

    battery lower side + battery height / 2


CHASSIS / FRAME
---------------
The chassis/frame is above the axle.

If chassis mass is omitted, the frame is treated as negligible.

If chassis mass is supplied, both:

    --chassis-above-axle
    --chassis-com-height

must be supplied.

Definitions:

    chassis-above-axle
        Distance from the axle centreline UP to the chassis
        reference plane.

    chassis-com-height
        Height of the chassis COM ABOVE that reference plane.

Therefore:

    chassis COM above axle =
        chassis-above-axle + chassis-com-height


TRACK WIDTH
-----------
Track width is calculated as:

    max(
        2 * motor_length,
        battery_length
    ) + TRACK_PADDING

Battery length is assumed to be the dimension parallel to the axle.

TRACK_PADDING is currently 6 mm total.


WHEEL INERTIA
-------------
Wheel inertia is optional.

If --wheel-inertia is omitted, each wheel is treated as a solid
cylinder:

    I = 0.5 * m * r^2


MOTOR TORQUE
------------
motor-torque-min and motor-torque-max refer to ONE motor.

The solver automatically calculates the combined torque from both motors.

Alternatively, pass a measured torque-speed characterization fits CSV from
the open-loop self-balancing torque experiment. The solver derives the
one-motor torque range from the selected PWM tiers at the selected wheel
speed.


IMPORTANT
---------
This is a first-pass geometry and dynamics solver.

It is not a CAD optimiser and does not model detailed chassis
geometry, motor mounting structure, bearings, tyre compliance,
gearbox losses, controller limits, or electrical power limits.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
from dataclasses import asdict, dataclass
from pathlib import Path


# ============================================================================
# CONSTANTS
# ============================================================================

G = 9.80665

# Packaging clearances.
WHEEL_BODY_CLEARANCE = 0.003
BATTERY_MOTOR_CLEARANCE = 0.003
MOTOR_CENTRE_CLEARANCE = 0.002

# Total extra width added to the track-width envelope.
#
# 6 mm total = 3 mm each side.
TRACK_PADDING = 0.006


# ============================================================================
# INPUTS
# ============================================================================

@dataclass(frozen=True)
class RobotInputs:

    # ------------------------------------------------------------------------
    # Wheels
    # ------------------------------------------------------------------------

    wheel_radius: float
    wheel_width: float
    wheel_mass: float

    # Optional.
    #
    # If omitted:
    #
    #     I = 0.5 * m * r^2
    #
    wheel_inertia: float | None

    # ------------------------------------------------------------------------
    # Motors
    # ------------------------------------------------------------------------

    motor_length: float
    motor_diameter: float
    motor_mass: float

    # Torque of ONE motor.
    motor_torque_min: float
    motor_torque_max: float

    # ------------------------------------------------------------------------
    # Battery
    # ------------------------------------------------------------------------

    # Battery length is the dimension PARALLEL TO THE AXLE.
    battery_length: float

    # Battery width is the fore-aft dimension.
    battery_width: float

    battery_height: float
    battery_mass: float

    # ------------------------------------------------------------------------
    # Optional chassis / frame
    # ------------------------------------------------------------------------

    # None means frame is treated as negligible.
    chassis_mass: float | None

    # Height of frame COM above frame reference plane.
    chassis_com_height: float | None

    # Distance from axle UP to frame reference plane.
    chassis_above_axle: float | None


@dataclass(frozen=True)
class TorqueSpeedFit:

    signed_pwm_percent: float
    no_load_speed_rad_per_sec: float
    slope_rad_per_sec_per_nm: float
    stall_torque_nm: float


@dataclass(frozen=True)
class BidirectionalTorqueTier:

    pwm_percent: float
    motor_torque_nm: float
    positive_motor_torque_nm: float
    negative_motor_torque_nm: float


@dataclass(frozen=True)
class TorqueEnvelopeSelection:

    csv_path: str
    speed_rad_per_sec: float
    bidirectional_tiers: list[BidirectionalTorqueTier]
    minimum_pwm_percent: float
    minimum_motor_torque_nm: float
    minimum_positive_motor_torque_nm: float
    minimum_negative_motor_torque_nm: float
    maximum_pwm_percent: float
    maximum_motor_torque_nm: float
    maximum_positive_motor_torque_nm: float
    maximum_negative_motor_torque_nm: float
    valid_bidirectional_tier_count: int


# ============================================================================
# OUTPUTS
# ============================================================================

@dataclass(frozen=True)
class SolverResults:

    # ------------------------------------------------------------------------
    # Geometry
    # ------------------------------------------------------------------------

    track_width: float
    overall_width: float

    # Battery geometry.
    battery_lower_side_above_axle: float
    battery_com_above_axle: float

    # Frame geometry.
    chassis_above_axle: float
    chassis_com_above_axle: float

    # Combined body COM.
    body_com_height: float

    # ------------------------------------------------------------------------
    # Mass
    # ------------------------------------------------------------------------

    chassis_mass: float
    battery_mass: float
    motor_mass_total: float

    body_mass: float
    total_robot_mass: float

    # ------------------------------------------------------------------------
    # Inertia
    # ------------------------------------------------------------------------

    wheel_inertia_each: float

    body_pitch_inertia_com: float
    body_pitch_inertia_axle: float

    # ------------------------------------------------------------------------
    # Torque / force
    # ------------------------------------------------------------------------

    minimum_total_torque: float
    maximum_total_torque: float

    minimum_ideal_drive_force: float
    maximum_ideal_drive_force: float

    # ------------------------------------------------------------------------
    # Dynamics
    # ------------------------------------------------------------------------

    effective_translational_mass: float

    approximate_open_loop_falling_rate: float
    approximate_open_loop_falling_time: float

    # ------------------------------------------------------------------------
    # Linear mass matrix
    # ------------------------------------------------------------------------

    linear_mass_matrix_M11: float
    linear_mass_matrix_M12: float
    linear_mass_matrix_M22: float


# ============================================================================
# VALIDATION
# ============================================================================

def _require_positive(name: str, value: float) -> None:
    """Require a finite value greater than zero."""

    if not math.isfinite(value) or value <= 0.0:
        raise ValueError(
            f"{name} must be a finite value greater than zero"
        )


# ============================================================================
# TORQUE-SPEED ENVELOPE
# ============================================================================

def read_torque_speed_fits(csv_path: str) -> list[TorqueSpeedFit]:
    """Read valid torque-speed fits from the MATLAB characterization CSV."""

    path = Path(csv_path)

    required_columns = {
        "SignedPwmPercent",
        "IsFitValid",
        "SlopeRadPerSecPerNm",
        "NoLoadSpeedRadPerSec",
        "StallTorqueNm",
    }

    with path.open(newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream)
        fieldnames = set(reader.fieldnames or [])
        missing_columns = sorted(required_columns - fieldnames)

        if missing_columns:
            raise ValueError(
                f"{csv_path} is missing required columns: "
                f"{', '.join(missing_columns)}"
            )

        fits: list[TorqueSpeedFit] = []

        for row in reader:
            if not _read_csv_bool(
                row["IsFitValid"],
                "IsFitValid",
                reader.line_num,
            ):
                continue

            fit = TorqueSpeedFit(
                signed_pwm_percent=_read_csv_float(
                    row["SignedPwmPercent"],
                    "SignedPwmPercent",
                    reader.line_num,
                ),
                no_load_speed_rad_per_sec=_read_csv_float(
                    row["NoLoadSpeedRadPerSec"],
                    "NoLoadSpeedRadPerSec",
                    reader.line_num,
                ),
                slope_rad_per_sec_per_nm=_read_csv_float(
                    row["SlopeRadPerSecPerNm"],
                    "SlopeRadPerSecPerNm",
                    reader.line_num,
                ),
                stall_torque_nm=_read_csv_float(
                    row["StallTorqueNm"],
                    "StallTorqueNm",
                    reader.line_num,
                ),
            )

            _validate_torque_speed_fit(
                fit,
                csv_path,
                reader.line_num,
            )

            fits.append(fit)

    if not fits:
        raise ValueError(
            f"{csv_path} contains no valid torque-speed fit rows"
        )

    return fits


def select_motor_torque_range_from_envelope(
    csv_path: str,
    speed_rad_per_sec: float,
    minimum_pwm_percent: float | None,
    maximum_pwm_percent: float | None,
) -> TorqueEnvelopeSelection:
    """Select one-motor torque from measured bidirectional PWM tiers."""

    if not math.isfinite(speed_rad_per_sec):
        raise ValueError(
            "torque-envelope-speed-rad-per-sec must be finite"
        )

    tiers = build_bidirectional_torque_tiers(
        read_torque_speed_fits(csv_path),
        abs(speed_rad_per_sec),
    )

    if not tiers:
        raise ValueError(
            "Measured torque-speed envelope contains no valid "
            "bidirectional PWM tiers"
        )

    minimum_tier = select_torque_tier(
        tiers,
        minimum_pwm_percent,
        tiers[0],
        "motor-torque-min-pwm",
    )

    maximum_tier = select_torque_tier(
        tiers,
        maximum_pwm_percent,
        tiers[-1],
        "motor-torque-max-pwm",
    )

    if maximum_tier.pwm_percent < minimum_tier.pwm_percent:
        raise ValueError(
            "motor-torque-max-pwm must be greater than or equal to "
            "motor-torque-min-pwm"
        )

    return TorqueEnvelopeSelection(
        csv_path=csv_path,
        speed_rad_per_sec=abs(speed_rad_per_sec),
        bidirectional_tiers=tiers,
        minimum_pwm_percent=minimum_tier.pwm_percent,
        minimum_motor_torque_nm=minimum_tier.motor_torque_nm,
        minimum_positive_motor_torque_nm=(
            minimum_tier.positive_motor_torque_nm
        ),
        minimum_negative_motor_torque_nm=(
            minimum_tier.negative_motor_torque_nm
        ),
        maximum_pwm_percent=maximum_tier.pwm_percent,
        maximum_motor_torque_nm=maximum_tier.motor_torque_nm,
        maximum_positive_motor_torque_nm=(
            maximum_tier.positive_motor_torque_nm
        ),
        maximum_negative_motor_torque_nm=(
            maximum_tier.negative_motor_torque_nm
        ),
        valid_bidirectional_tier_count=len(tiers),
    )


def build_bidirectional_torque_tiers(
    fits: list[TorqueSpeedFit],
    speed_rad_per_sec: float,
) -> list[BidirectionalTorqueTier]:
    """Build conservative torque tiers from paired positive/negative fits."""

    fits_by_pwm: dict[float, dict[int, TorqueSpeedFit]] = {}

    for fit in fits:
        direction = pwm_direction(fit.signed_pwm_percent)
        pwm_percent = abs(fit.signed_pwm_percent)
        fits_by_pwm.setdefault(pwm_percent, {})[direction] = fit

    tiers: list[BidirectionalTorqueTier] = []

    for pwm_percent in sorted(fits_by_pwm):
        directional_fits = fits_by_pwm[pwm_percent]

        if 1 not in directional_fits or -1 not in directional_fits:
            continue

        positive_torque_nm = torque_at_speed(
            directional_fits[1],
            speed_rad_per_sec,
        )

        negative_torque_nm = torque_at_speed(
            directional_fits[-1],
            speed_rad_per_sec,
        )

        motor_torque_nm = min(
            positive_torque_nm,
            negative_torque_nm,
        )

        if motor_torque_nm <= 0.0:
            continue

        tiers.append(
            BidirectionalTorqueTier(
                pwm_percent=pwm_percent,
                motor_torque_nm=motor_torque_nm,
                positive_motor_torque_nm=positive_torque_nm,
                negative_motor_torque_nm=negative_torque_nm,
            )
        )

    return tiers


def torque_at_speed(
    fit: TorqueSpeedFit,
    speed_rad_per_sec: float,
) -> float:
    """Invert speed = no_load_speed + slope * torque."""

    torque_nm = (
        speed_rad_per_sec
        - fit.no_load_speed_rad_per_sec
    ) / fit.slope_rad_per_sec_per_nm

    return min(
        fit.stall_torque_nm,
        max(0.0, torque_nm),
    )


def select_torque_tier(
    tiers: list[BidirectionalTorqueTier],
    pwm_percent: float | None,
    default_tier: BidirectionalTorqueTier,
    argument_name: str,
) -> BidirectionalTorqueTier:
    """Select a measured PWM tier."""

    if pwm_percent is None:
        return default_tier

    selected_pwm_percent = abs(pwm_percent)

    for tier in tiers:
        if math.isclose(
            tier.pwm_percent,
            selected_pwm_percent,
            rel_tol=0.0,
            abs_tol=1e-9,
        ):
            return tier

    valid_pwm_values = ", ".join(
        f"{tier.pwm_percent:g}"
        for tier in tiers
    )

    raise ValueError(
        f"{argument_name}={pwm_percent:g} is not present as a valid "
        f"bidirectional measured tier. Valid tiers: {valid_pwm_values}"
    )


def pwm_direction(signed_pwm_percent: float) -> int:
    """Return the command direction for a signed PWM tier."""

    if signed_pwm_percent > 0.0:
        return 1

    if signed_pwm_percent < 0.0:
        return -1

    raise ValueError(
        "SignedPwmPercent must be non-zero in the torque envelope"
    )


def _validate_torque_speed_fit(
    fit: TorqueSpeedFit,
    csv_path: str,
    line_number: int,
) -> None:
    """Validate one fitted PWM tier from the measured envelope."""

    if not math.isfinite(fit.signed_pwm_percent):
        raise ValueError(
            f"{csv_path}:{line_number}: SignedPwmPercent must be finite"
        )

    pwm_direction(fit.signed_pwm_percent)

    _require_positive(
        f"{csv_path}:{line_number}: NoLoadSpeedRadPerSec",
        fit.no_load_speed_rad_per_sec,
    )

    if (
        not math.isfinite(fit.slope_rad_per_sec_per_nm)
        or fit.slope_rad_per_sec_per_nm >= 0.0
    ):
        raise ValueError(
            f"{csv_path}:{line_number}: SlopeRadPerSecPerNm must be "
            "finite and negative"
        )

    _require_positive(
        f"{csv_path}:{line_number}: StallTorqueNm",
        fit.stall_torque_nm,
    )


def _read_csv_float(
    value: str,
    column_name: str,
    line_number: int,
) -> float:
    """Read one finite floating-point CSV value."""

    try:
        parsed_value = float(value)
    except ValueError as exc:
        raise ValueError(
            f"CSV line {line_number}: {column_name} must be numeric"
        ) from exc

    if not math.isfinite(parsed_value):
        raise ValueError(
            f"CSV line {line_number}: {column_name} must be finite"
        )

    return parsed_value


def _read_csv_bool(
    value: str,
    column_name: str,
    line_number: int,
) -> bool:
    """Read a MATLAB/Python-style boolean CSV value."""

    normalized_value = value.strip().lower()

    if normalized_value in ("true", "1"):
        return True

    if normalized_value in ("false", "0"):
        return False

    raise ValueError(
        f"CSV line {line_number}: {column_name} must be true or false"
    )


# ============================================================================
# SOLVER
# ============================================================================

def solve_geometry(spec: RobotInputs) -> SolverResults:
    """
    Calculate geometry, COM and first-pass dynamics.

    Battery:

        centred above axle
        parallel to axle

    Chassis:

        above axle

    Frame COM:

        chassis_above_axle + chassis_com_height
    """

    # ========================================================================
    # VALIDATE REQUIRED INPUTS
    # ========================================================================

    positive_inputs = {
        "wheel_radius": spec.wheel_radius,
        "wheel_width": spec.wheel_width,
        "wheel_mass": spec.wheel_mass,

        "motor_length": spec.motor_length,
        "motor_diameter": spec.motor_diameter,
        "motor_mass": spec.motor_mass,
        "motor_torque_min": spec.motor_torque_min,
        "motor_torque_max": spec.motor_torque_max,

        "battery_length": spec.battery_length,
        "battery_width": spec.battery_width,
        "battery_height": spec.battery_height,
        "battery_mass": spec.battery_mass,
    }

    for name, value in positive_inputs.items():
        _require_positive(name, value)

    if spec.motor_torque_max < spec.motor_torque_min:
        raise ValueError(
            "motor_torque_max must be greater than or equal to "
            "motor_torque_min"
        )

    # ========================================================================
    # MOTOR GEOMETRY
    # ========================================================================

    motor_radius = 0.5 * spec.motor_diameter

    # ========================================================================
    # OPTIONAL CHASSIS / FRAME
    # ========================================================================

    if spec.chassis_mass is None:

        # No frame information supplied.
        # Treat frame as negligible.

        chassis_mass = 0.0
        chassis_com_height = 0.0
        chassis_above_axle = 0.0
        chassis_com_above_axle = 0.0

    else:

        _require_positive(
            "chassis_mass",
            spec.chassis_mass,
        )

        if spec.chassis_com_height is None:
            raise ValueError(
                "chassis_com_height is required when chassis_mass "
                "is supplied."
            )

        if spec.chassis_above_axle is None:
            raise ValueError(
                "chassis_above_axle is required when chassis_mass "
                "is supplied."
            )

        _require_positive(
            "chassis_com_height",
            spec.chassis_com_height,
        )

        _require_positive(
            "chassis_above_axle",
            spec.chassis_above_axle,
        )

        chassis_mass = spec.chassis_mass
        chassis_com_height = spec.chassis_com_height
        chassis_above_axle = spec.chassis_above_axle

        # Frame COM above axle.
        chassis_com_above_axle = (
            chassis_above_axle
            + chassis_com_height
        )

    # ========================================================================
    # WHEEL INERTIA
    # ========================================================================

    if spec.wheel_inertia is None:

        # Solid-cylinder approximation:
        #
        #     I = 0.5 * m * r^2

        wheel_inertia_each = (
            0.5
            * spec.wheel_mass
            * spec.wheel_radius**2
        )

    else:

        _require_positive(
            "wheel_inertia",
            spec.wheel_inertia,
        )

        wheel_inertia_each = spec.wheel_inertia

    # ========================================================================
    # BATTERY POSITION
    # ========================================================================

    # Battery sits immediately above the motor envelope.

    battery_lower_side_above_axle = (
        motor_radius
        + BATTERY_MOTOR_CLEARANCE
    )

    battery_com_above_axle = (
        battery_lower_side_above_axle
        + 0.5 * spec.battery_height
    )

    # ========================================================================
    # TRACK WIDTH
    # ========================================================================

    # User-defined geometry:
    #
    #     track width =
    #         max(
    #             2 * motor length,
    #             battery length
    #         )
    #         + padding
    #
    # Battery length is parallel to axle.

    track_width = (
        max(
            2.0 * spec.motor_length,
            spec.battery_length,
        )
        + TRACK_PADDING
    )

    # Overall width includes both wheel widths.
    #
    # Assuming track width is the centre-to-centre distance between
    # the wheels:

    overall_width = (
        track_width
        + spec.wheel_width
    )

    # ========================================================================
    # MASS
    # ========================================================================

    motor_mass_total = (
        2.0 * spec.motor_mass
    )

    body_mass = (
        chassis_mass
        + spec.battery_mass
        + motor_mass_total
    )

    total_robot_mass = (
        body_mass
        + 2.0 * spec.wheel_mass
    )

    # ========================================================================
    # COM
    # ========================================================================

    # Motors are centred on the axle, therefore their COM height is zero.
    #
    # Wheels are not included in body COM because their centres lie at
    # the axle.
    #
    # Chassis and battery contribute according to their vertical positions.

    body_com_height = (
        chassis_mass * chassis_com_above_axle
        + spec.battery_mass * battery_com_above_axle
    ) / body_mass

    # ========================================================================
    # BATTERY PITCH INERTIA
    # ========================================================================

    # Rectangular cuboid.
    #
    # Pitch axis is the lateral / axle direction.
    #
    # Battery dimensions:
    #
    #     length = axle direction
    #     width  = fore-aft
    #     height = vertical
    #
    # For pitch about lateral axis:
    #
    #     I = m/12 * (width^2 + height^2)

    battery_pitch_inertia = (
        spec.battery_mass
        * (
            spec.battery_width**2
            + spec.battery_height**2
        )
        / 12.0
    )

    # ========================================================================
    # MOTOR PITCH INERTIA
    # ========================================================================

    motor_pitch_inertia_each = (
        0.5
        * spec.motor_mass
        * motor_radius**2
    )

    # ========================================================================
    # CHASSIS PITCH INERTIA
    # ========================================================================

    # Detailed chassis shape is not known.
    #
    # Therefore intrinsic chassis pitch inertia is approximated as zero.
    #
    # Its positional inertia is still included using the parallel-axis
    # theorem.

    chassis_pitch_inertia_com = 0.0

    # ========================================================================
    # BODY PITCH INERTIA ABOUT BODY COM
    # ========================================================================

    body_pitch_inertia_com = (

        # Chassis
        chassis_pitch_inertia_com
        + chassis_mass
        * (
            chassis_com_above_axle
            - body_com_height
        )**2

        # Battery
        + battery_pitch_inertia
        + spec.battery_mass
        * (
            battery_com_above_axle
            - body_com_height
        )**2

        # Two motors
        + 2.0
        * (
            motor_pitch_inertia_each
            + spec.motor_mass
            * (
                0.0 - body_com_height
            )**2
        )
    )

    # ========================================================================
    # BODY PITCH INERTIA ABOUT AXLE
    # ========================================================================

    body_pitch_inertia_axle = (
        body_pitch_inertia_com
        + body_mass * body_com_height**2
    )

    # ========================================================================
    # EFFECTIVE TRANSLATIONAL MASS
    # ========================================================================

    total_wheel_mass = (
        2.0 * spec.wheel_mass
    )

    total_wheel_inertia = (
        2.0 * wheel_inertia_each
    )

    effective_mass = (
        body_mass
        + total_wheel_mass
        + total_wheel_inertia
        / spec.wheel_radius**2
    )

    # ========================================================================
    # LINEAR MASS MATRIX
    # ========================================================================

    # q = [axle translation, body pitch]
    #
    # M =
    #
    #     [ M11  M12 ]
    #     [ M12  M22 ]

    m11 = effective_mass

    m12 = (
        body_mass
        * body_com_height
    )

    m22 = body_pitch_inertia_axle

    determinant = (
        m11 * m22
        - m12**2
    )

    if determinant <= 0.0:
        raise ValueError(
            "Calculated mass matrix is not positive definite. "
            "Check the supplied dimensions and masses."
        )

    # ========================================================================
    # OPEN-LOOP FALLING DYNAMICS
    # ========================================================================

    gravity_coefficient = (
        body_mass
        * G
        * body_com_height
    )

    if body_com_height <= 0.0:

        falling_rate = 0.0
        falling_time = math.inf

    else:

        falling_rate = math.sqrt(
            m11
            * gravity_coefficient
            / determinant
        )

        falling_time = (
            1.0 / falling_rate
        )

    # ========================================================================
    # TOTAL MOTOR TORQUE
    # ========================================================================

    minimum_total_torque = (
        2.0 * spec.motor_torque_min
    )

    maximum_total_torque = (
        2.0 * spec.motor_torque_max
    )

    # ========================================================================
    # IDEAL DRIVE FORCE
    # ========================================================================

    minimum_ideal_drive_force = (
        minimum_total_torque
        / spec.wheel_radius
    )

    maximum_ideal_drive_force = (
        maximum_total_torque
        / spec.wheel_radius
    )

    # ========================================================================
    # RESULTS
    # ========================================================================

    return SolverResults(

        # Geometry
        track_width=track_width,
        overall_width=overall_width,

        battery_lower_side_above_axle=(
            battery_lower_side_above_axle
        ),

        battery_com_above_axle=(
            battery_com_above_axle
        ),

        chassis_above_axle=(
            chassis_above_axle
        ),

        chassis_com_above_axle=(
            chassis_com_above_axle
        ),

        body_com_height=body_com_height,

        # Mass
        chassis_mass=chassis_mass,
        battery_mass=spec.battery_mass,
        motor_mass_total=motor_mass_total,

        body_mass=body_mass,
        total_robot_mass=total_robot_mass,

        # Inertia
        wheel_inertia_each=wheel_inertia_each,

        body_pitch_inertia_com=(
            body_pitch_inertia_com
        ),

        body_pitch_inertia_axle=(
            body_pitch_inertia_axle
        ),

        # Torque
        minimum_total_torque=(
            minimum_total_torque
        ),

        maximum_total_torque=(
            maximum_total_torque
        ),

        # Force
        minimum_ideal_drive_force=(
            minimum_ideal_drive_force
        ),

        maximum_ideal_drive_force=(
            maximum_ideal_drive_force
        ),

        # Dynamics
        effective_translational_mass=(
            effective_mass
        ),

        approximate_open_loop_falling_rate=(
            falling_rate
        ),

        approximate_open_loop_falling_time=(
            falling_time
        ),

        # Mass matrix
        linear_mass_matrix_M11=m11,
        linear_mass_matrix_M12=m12,
        linear_mass_matrix_M22=m22,
    )


# ============================================================================
# NONLINEAR DYNAMICS
# ============================================================================

def nonlinear_acceleration(
    spec: RobotInputs,
    result: SolverResults,
    theta: float,
    theta_dot: float,
    total_motor_torque: float,
) -> tuple[float, float]:
    """
    Return:

        (axle_acceleration, pitch_acceleration)

    for the nonlinear equations of motion.

    theta:
        Body pitch angle from upright, radians.

    theta_dot:
        Body pitch rate, rad/s.

    total_motor_torque:
        Sum of left and right motor torque, N.m.
    """

    coupling = (
        result.body_mass
        * result.body_com_height
        * math.cos(theta)
    )

    gravity_arm = (
        result.body_mass
        * result.body_com_height
        * math.sin(theta)
    )

    rhs_translation = (
        total_motor_torque
        / spec.wheel_radius
        + gravity_arm * theta_dot**2
    )

    rhs_pitch = (
        G * gravity_arm
        - total_motor_torque
    )

    determinant = (
        result.effective_translational_mass
        * result.body_pitch_inertia_axle
        - coupling**2
    )

    axle_acceleration = (
        result.body_pitch_inertia_axle
        * rhs_translation
        - coupling * rhs_pitch
    ) / determinant

    pitch_acceleration = (
        result.effective_translational_mass
        * rhs_pitch
        - coupling * rhs_translation
    ) / determinant

    return (
        axle_acceleration,
        pitch_acceleration,
    )


# ============================================================================
# FORMATTING
# ============================================================================

def _millimetres(value_m: float) -> str:
    """Convert metres to millimetres."""

    return f"{1000.0 * value_m:.2f} mm"


# ============================================================================
# REPORT
# ============================================================================

def print_report(
    result: SolverResults,
    frame_was_supplied: bool,
    torque_envelope_selection: TorqueEnvelopeSelection | None,
) -> None:

    print()
    print("=" * 78)
    print("SELF-BALANCING ROBOT SOLVER")
    print("=" * 78)

    # ------------------------------------------------------------------------
    # GEOMETRY
    # ------------------------------------------------------------------------

    print()
    print("GEOMETRY")
    print("-" * 78)

    print(
        f"  Track width:                    "
        f"{_millimetres(result.track_width)}"
    )

    print(
        f"  Overall width:                  "
        f"{_millimetres(result.overall_width)}"
    )

    # ------------------------------------------------------------------------
    # BATTERY
    # ------------------------------------------------------------------------

    print()
    print("BATTERY POSITION")
    print("-" * 78)

    print(
        "  Layout:                         "
        "centred above axle, parallel to axle"
    )

    print(
        f"  >>> Lower side above axle:      "
        f"{_millimetres(result.battery_lower_side_above_axle)}"
    )

    print(
        f"  Battery COM above axle:         "
        f"{_millimetres(result.battery_com_above_axle)}"
    )

    # ------------------------------------------------------------------------
    # CHASSIS
    # ------------------------------------------------------------------------

    print()
    print("CHASSIS / FRAME")
    print("-" * 78)

    if frame_was_supplied:

        print(
            f"  Frame mass:                     "
            f"{result.chassis_mass:.5g} kg"
        )

        print(
            f"  Reference plane above axle:    "
            f"{_millimetres(result.chassis_above_axle)}"
        )

        print(
            f"  Frame COM above axle:           "
            f"{_millimetres(result.chassis_com_above_axle)}"
        )

    else:

        print(
            "  Frame mass:                     "
            "not supplied -> treated as negligible"
        )

    # ------------------------------------------------------------------------
    # COM
    # ------------------------------------------------------------------------

    print()
    print("COM")
    print("-" * 78)

    print(
        f"  Combined body COM above axle:   "
        f"{_millimetres(result.body_com_height)}"
    )

    # ------------------------------------------------------------------------
    # MASS
    # ------------------------------------------------------------------------

    print()
    print("MASS PROPERTIES")
    print("-" * 78)

    print(
        f"  Chassis/frame mass:             "
        f"{result.chassis_mass:.5g} kg"
    )

    print(
        f"  Battery mass:                   "
        f"{result.battery_mass:.5g} kg"
    )

    print(
        f"  Motor mass, two motors:         "
        f"{result.motor_mass_total:.5g} kg"
    )

    print(
        f"  Body mass:                      "
        f"{result.body_mass:.5g} kg"
    )

    print(
        f"  Total robot mass:               "
        f"{result.total_robot_mass:.5g} kg"
    )

    # ------------------------------------------------------------------------
    # INERTIA
    # ------------------------------------------------------------------------

    print()
    print("INERTIA")
    print("-" * 78)

    print(
        f"  Wheel inertia, each:            "
        f"{result.wheel_inertia_each:.6g} kg.m^2"
    )

    print(
        f"  Body pitch inertia at COM:      "
        f"{result.body_pitch_inertia_com:.6g} kg.m^2"
    )

    print(
        f"  Body pitch inertia at axle:     "
        f"{result.body_pitch_inertia_axle:.6g} kg.m^2"
    )

    # ------------------------------------------------------------------------
    # MOTOR
    # ------------------------------------------------------------------------

    print()
    print("IDEAL MOTOR / DRIVE")
    print("-" * 78)

    if torque_envelope_selection is not None:

        print(
            "  Torque source:                  "
            "measured torque-speed envelope"
        )

        print(
            f"  Envelope speed:                 "
            f"{torque_envelope_selection.speed_rad_per_sec:.5g} rad/s"
        )

        print(
            f"  Valid bidirectional tiers:      "
            f"{torque_envelope_selection.valid_bidirectional_tier_count}"
        )

        print(
            f"  Minimum tier, one motor:        "
            f"{torque_envelope_selection.minimum_pwm_percent:.5g}% PWM -> "
            f"{torque_envelope_selection.minimum_motor_torque_nm:.5g} N.m"
        )

        print(
            f"  Maximum tier, one motor:        "
            f"{torque_envelope_selection.maximum_pwm_percent:.5g}% PWM -> "
            f"{torque_envelope_selection.maximum_motor_torque_nm:.5g} N.m"
        )

    print(
        f"  Total motor torque range:       "
        f"{result.minimum_total_torque:.5g}"
        f" to "
        f"{result.maximum_total_torque:.5g} N.m"
    )

    print(
        f"  Ideal drive force range:        "
        f"{result.minimum_ideal_drive_force:.5g}"
        f" to "
        f"{result.maximum_ideal_drive_force:.5g} N"
    )

    # ------------------------------------------------------------------------
    # DYNAMICS
    # ------------------------------------------------------------------------

    print()
    print("IDEAL DYNAMICS")
    print("-" * 78)

    print(
        f"  Effective translational mass:   "
        f"{result.effective_translational_mass:.5g} kg"
    )

    if math.isfinite(
        result.approximate_open_loop_falling_time
    ):

        print(
            f"  Open-loop falling rate:         "
            f"{result.approximate_open_loop_falling_rate:.5g} 1/s"
        )

        print(
            f"  Open-loop falling time:         "
            f"{result.approximate_open_loop_falling_time:.5g} s"
        )

    else:

        print(
            "  Open-loop falling rate:         "
            "0 1/s"
        )

        print(
            "  Open-loop falling time:         "
            "not unstable about axle"
        )

    # ------------------------------------------------------------------------
    # MASS MATRIX
    # ------------------------------------------------------------------------

    print()
    print("LINEAR UPRIGHT MASS MATRIX")
    print("-" * 78)

    print(
        f"    [[{result.linear_mass_matrix_M11:.6g}, "
        f"{result.linear_mass_matrix_M12:.6g}],"
    )

    print(
        f"     [{result.linear_mass_matrix_M12:.6g}, "
        f"{result.linear_mass_matrix_M22:.6g}]]"
    )

    print()
    print("=" * 78)


# ============================================================================
# ARGUMENT PARSER
# ============================================================================

def _parser() -> argparse.ArgumentParser:

    parser = argparse.ArgumentParser(
        description=(
            "First-pass geometry and dynamics solver for a "
            "symmetric two-wheel self-balancing robot."
        ),
        epilog=(
            "\n"
            "UNITS\n"
            "-----\n"
            "Dimensions : metres\n"
            "Masses     : kilograms\n"
            "Torque     : N.m\n"
            "Inertia    : kg.m^2\n"
            "\n"
            "TRACK WIDTH\n"
            "-----------\n"
            "Track width is calculated as:\n"
            "\n"
            "    max(2 * motor_length, battery_length) + 6 mm\n"
            "\n"
            "battery_length is the dimension parallel to the axle.\n"
            "\n"
            "BATTERY\n"
            "-------\n"
            "The battery is centred above the axle and parallel to it.\n"
            "\n"
            "The battery lower side is calculated automatically from\n"
            "the motor radius plus the motor/battery clearance.\n"
            "\n"
            "CHASSIS / FRAME\n"
            "---------------\n"
            "Frame information is optional.\n"
            "\n"
            "If --chassis-mass is omitted, the frame is treated as\n"
            "negligible.\n"
            "\n"
            "If --chassis-mass is supplied, BOTH of these are required:\n"
            "\n"
            "    --chassis-above-axle\n"
            "    --chassis-com-height\n"
            "\n"
            "chassis-above-axle:\n"
            "    Distance from axle UP to the chassis reference plane.\n"
            "\n"
            "chassis-com-height:\n"
            "    Frame COM height above that reference plane.\n"
            "\n"
            "Therefore:\n"
            "\n"
            "    frame COM above axle =\n"
            "        chassis-above-axle + chassis-com-height\n"
            "\n"
            "WHEEL INERTIA\n"
            "-------------\n"
            "wheel-inertia is optional.\n"
            "\n"
            "If omitted, each wheel is approximated as a solid cylinder:\n"
            "\n"
            "    I = 0.5 * m * r^2\n"
            "\n"
            "MOTOR TORQUE\n"
            "------------\n"
            "motor-torque-min and motor-torque-max are for ONE motor.\n"
            "The solver automatically doubles these for two motors.\n"
            "\n"
            "A measured torque-speed envelope can be supplied instead:\n"
            "\n"
            "    --motor-torque-envelope-csv path/to/fits.csv\n"
            "\n"
            "The CSV is the self_balancing_torque_characterization_fits\n"
            "output from the open-loop torque experiment. The solver\n"
            "uses bidirectional PWM tiers only and chooses the lower\n"
            "torque from the positive and negative directions.\n"
            "\n"
            "EXAMPLE WITHOUT FRAME\n"
            "---------------------\n"
            "python3 self_balancing_robot_solver.py \\\n"
            "  --wheel-radius 0.10 \\\n"
            "  --wheel-width 0.04 \\\n"
            "  --wheel-mass 0.50 \\\n"
            "  --motor-length 0.08 \\\n"
            "  --motor-diameter 0.04 \\\n"
            "  --motor-mass 0.30 \\\n"
            "  --motor-torque-min 1.0 \\\n"
            "  --motor-torque-max 2.0 \\\n"
            "  --battery-length 0.10 \\\n"
            "  --battery-width 0.08 \\\n"
            "  --battery-height 0.03 \\\n"
            "  --battery-mass 0.60\n"
            "\n"
            "EXAMPLE WITH FRAME\n"
            "------------------\n"
            "python3 self_balancing_robot_solver.py \\\n"
            "  --wheel-radius 0.10 \\\n"
            "  --wheel-width 0.04 \\\n"
            "  --wheel-mass 0.50 \\\n"
            "  --motor-length 0.08 \\\n"
            "  --motor-diameter 0.04 \\\n"
            "  --motor-mass 0.30 \\\n"
            "  --motor-torque-min 1.0 \\\n"
            "  --motor-torque-max 2.0 \\\n"
            "  --battery-length 0.10 \\\n"
            "  --battery-width 0.08 \\\n"
            "  --battery-height 0.03 \\\n"
            "  --battery-mass 0.60 \\\n"
            "  --chassis-mass 0.80 \\\n"
            "  --chassis-above-axle 0.020 \\\n"
            "  --chassis-com-height 0.010\n"
            "\n"
            "EXAMPLE WITH MEASURED TORQUE ENVELOPE\n"
            "-------------------------------------\n"
            "python3 self_balancing_robot_solver.py \\\n"
            "  --wheel-radius 0.10 \\\n"
            "  --wheel-width 0.04 \\\n"
            "  --wheel-mass 0.50 \\\n"
            "  --motor-length 0.08 \\\n"
            "  --motor-diameter 0.04 \\\n"
            "  --motor-mass 0.30 \\\n"
            "  --motor-torque-envelope-csv path/to/fits.csv \\\n"
            "  --torque-envelope-speed-rad-per-sec 0 \\\n"
            "  --battery-length 0.10 \\\n"
            "  --battery-width 0.08 \\\n"
            "  --battery-height 0.03 \\\n"
            "  --battery-mass 0.60\n"
        ),
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )

    # =========================================================================
    # WHEELS
    # =========================================================================

    wheel = parser.add_argument_group("wheel")

    wheel.add_argument(
        "--wheel-radius",
        type=float,
        required=True,
        metavar="M",
        help="Wheel radius in metres.",
    )

    wheel.add_argument(
        "--wheel-width",
        type=float,
        required=True,
        metavar="M",
        help="Width of one wheel in metres.",
    )

    wheel.add_argument(
        "--wheel-mass",
        type=float,
        required=True,
        metavar="KG",
        help="Mass of one wheel in kg.",
    )

    wheel.add_argument(
        "--wheel-inertia",
        type=float,
        default=None,
        metavar="KG_M2",
        help=(
            "Optional rotational inertia of one wheel about its axle "
            "in kg.m^2. If omitted, solid-cylinder approximation "
            "I = 0.5*m*r^2 is used."
        ),
    )

    # =========================================================================
    # MOTORS
    # =========================================================================

    motor = parser.add_argument_group("motor")

    motor.add_argument(
        "--motor-length",
        type=float,
        required=True,
        metavar="M",
        help="Length of one motor along the axle in metres.",
    )

    motor.add_argument(
        "--motor-diameter",
        type=float,
        required=True,
        metavar="M",
        help="Diameter of one motor in metres.",
    )

    motor.add_argument(
        "--motor-mass",
        type=float,
        required=True,
        metavar="KG",
        help="Mass of one motor in kg.",
    )

    motor.add_argument(
        "--motor-torque-min",
        type=float,
        default=None,
        metavar="N_M",
        help=(
            "Minimum/continuous torque of one motor in N.m. Required "
            "unless --motor-torque-envelope-csv is supplied."
        ),
    )

    motor.add_argument(
        "--motor-torque-max",
        type=float,
        default=None,
        metavar="N_M",
        help=(
            "Maximum/peak torque of one motor in N.m. Required unless "
            "--motor-torque-envelope-csv is supplied."
        ),
    )

    motor.add_argument(
        "--motor-torque-envelope-csv",
        type=str,
        default=None,
        metavar="CSV",
        help=(
            "Measured one-motor torque-speed characterization fits CSV "
            "from the open-loop self-balancing torque experiment."
        ),
    )

    motor.add_argument(
        "--torque-envelope-speed-rad-per-sec",
        type=float,
        default=0.0,
        metavar="RAD_PER_SEC",
        help=(
            "Wheel speed at which to evaluate the measured torque-speed "
            "envelope. Defaults to stall torque at 0 rad/s."
        ),
    )

    motor.add_argument(
        "--motor-torque-min-pwm",
        type=float,
        default=None,
        metavar="PERCENT",
        help=(
            "Measured PWM tier used as the minimum one-motor torque. "
            "Defaults to the lowest valid bidirectional tier."
        ),
    )

    motor.add_argument(
        "--motor-torque-max-pwm",
        type=float,
        default=None,
        metavar="PERCENT",
        help=(
            "Measured PWM tier used as the maximum one-motor torque. "
            "Defaults to the highest valid bidirectional tier."
        ),
    )

    # =========================================================================
    # BATTERY
    # =========================================================================

    battery = parser.add_argument_group("battery")

    battery.add_argument(
        "--battery-length",
        type=float,
        required=True,
        metavar="M",
        help=(
            "Battery dimension parallel to the axle, in metres. "
            "Used in track-width calculation."
        ),
    )

    battery.add_argument(
        "--battery-width",
        type=float,
        required=True,
        metavar="M",
        help=(
            "Battery fore-aft dimension in metres."
        ),
    )

    battery.add_argument(
        "--battery-height",
        type=float,
        required=True,
        metavar="M",
        help="Battery height in metres.",
    )

    battery.add_argument(
        "--battery-mass",
        type=float,
        required=True,
        metavar="KG",
        help="Battery mass in kg.",
    )

    # =========================================================================
    # OPTIONAL CHASSIS
    # =========================================================================

    frame = parser.add_argument_group(
        "optional chassis / frame"
    )

    frame.add_argument(
        "--chassis-mass",
        type=float,
        default=None,
        metavar="KG",
        help=(
            "Optional chassis/frame mass in kg. "
            "If omitted, frame is treated as negligible. "
            "If supplied, both --chassis-above-axle and "
            "--chassis-com-height are required."
        ),
    )

    frame.add_argument(
        "--chassis-above-axle",
        type=float,
        default=None,
        metavar="M",
        help=(
            "Distance from axle UP to chassis reference plane, "
            "in metres. Required with --chassis-mass."
        ),
    )

    frame.add_argument(
        "--chassis-com-height",
        type=float,
        default=None,
        metavar="M",
        help=(
            "Chassis/frame COM height above the chassis reference "
            "plane, in metres. Required with --chassis-mass."
        ),
    )

    # =========================================================================
    # OUTPUT
    # =========================================================================

    parser.add_argument(
        "--json",
        action="store_true",
        help="Print results as machine-readable JSON.",
    )

    return parser


# ============================================================================
# MAIN
# ============================================================================

def main() -> None:

    parser = _parser()

    args = parser.parse_args()

    # ------------------------------------------------------------------------
    # Optional chassis arguments must be supplied together.
    # ------------------------------------------------------------------------

    chassis_values = [
        args.chassis_mass,
        args.chassis_above_axle,
        args.chassis_com_height,
    ]

    supplied_count = sum(
        value is not None
        for value in chassis_values
    )

    if supplied_count not in (0, 3):

        parser.error(
            "Chassis information must be supplied as a complete set: "
            "--chassis-mass, --chassis-above-axle, and "
            "--chassis-com-height."
        )

    # ------------------------------------------------------------------------
    # Motor torque source.
    # ------------------------------------------------------------------------

    torque_envelope_selection = None
    motor_torque_min = args.motor_torque_min
    motor_torque_max = args.motor_torque_max

    if args.motor_torque_envelope_csv is not None:

        try:

            torque_envelope_selection = (
                select_motor_torque_range_from_envelope(
                    args.motor_torque_envelope_csv,
                    args.torque_envelope_speed_rad_per_sec,
                    args.motor_torque_min_pwm,
                    args.motor_torque_max_pwm,
                )
            )

        except ValueError as exc:

            parser.error(str(exc))

        motor_torque_min = (
            torque_envelope_selection.minimum_motor_torque_nm
        )

        motor_torque_max = (
            torque_envelope_selection.maximum_motor_torque_nm
        )

    elif motor_torque_min is None or motor_torque_max is None:

        parser.error(
            "Supply either --motor-torque-envelope-csv or both "
            "--motor-torque-min and --motor-torque-max."
        )

    # ------------------------------------------------------------------------
    # Build input specification.
    # ------------------------------------------------------------------------

    spec = RobotInputs(

        # Wheels
        wheel_radius=args.wheel_radius,
        wheel_width=args.wheel_width,
        wheel_mass=args.wheel_mass,
        wheel_inertia=args.wheel_inertia,

        # Motors
        motor_length=args.motor_length,
        motor_diameter=args.motor_diameter,
        motor_mass=args.motor_mass,
        motor_torque_min=motor_torque_min,
        motor_torque_max=motor_torque_max,

        # Battery
        battery_length=args.battery_length,
        battery_width=args.battery_width,
        battery_height=args.battery_height,
        battery_mass=args.battery_mass,

        # Optional frame
        chassis_mass=args.chassis_mass,
        chassis_com_height=args.chassis_com_height,
        chassis_above_axle=args.chassis_above_axle,
    )

    # ------------------------------------------------------------------------
    # Solve.
    # ------------------------------------------------------------------------

    try:

        result = solve_geometry(spec)

    except ValueError as exc:

        parser.error(str(exc))

    # ------------------------------------------------------------------------
    # Output.
    # ------------------------------------------------------------------------

    if args.json:

        json_payload = asdict(result)

        if torque_envelope_selection is not None:
            json_payload = {
                "solver": asdict(result),
                "torque_envelope": asdict(torque_envelope_selection),
            }

        print(
            json.dumps(
                json_payload,
                indent=2,
            )
        )

    else:

        print_report(
            result,
            frame_was_supplied=(
                args.chassis_mass is not None
            ),
            torque_envelope_selection=torque_envelope_selection,
        )


# ============================================================================
# ENTRY POINT
# ============================================================================

if __name__ == "__main__":
    main()
