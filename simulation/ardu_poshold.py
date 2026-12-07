#!/usr/bin/env python3
"""
ArduPilot Copter SITL flight & obstacle avoidance test script (`ardu_poshold.py`).

Supports three modes of operation:
  1. `guided` (default):
     - Connects via pymavlink on `udpin:0.0.0.0:14540` (configurable via `--port`).
     - Waits for a vehicle heartbeat (MAVProxy's GCS heartbeat is ignored) and
       for EKF GPS readiness.
     - Switches to `GUIDED`, arms, and takes off to `--altitude` (default 5.0 m).
     - Holds that position in `GUIDED` for `--hold` seconds, then `LAND` and disarm.

  2. `poshold`:
     - Same takeoff, then RC3 throttle override and `POSHOLD` for `--hold` seconds.

  3. `guided-forward` (or when `--target-north N` is passed with another mode):
     - Takes off in `GUIDED` to `--altitude` (default 5.0 m).
     - Commands a forward position setpoint `(north=target_north, east=0, down=-altitude)`
       past the obstacle at `--obstacle-north` (default 5.0 m).
     - Logs `LOCAL_POSITION_NED` and any `OBSTACLE_DISTANCE_3D` / `OBSTACLE_DISTANCE`
       telemetry, verifying that ArduPilot's Simple Avoidance stops the vehicle at
       `AVOID_MARGIN` (default 2.0 m) in front of the obstacle before landing.

  4. `loiter-forward`:
     - Takes off in `GUIDED`, then switches to `LOITER` and holds the pitch stick
       forward. This is the Issue #4 avoidance check: Loiter with simple
       avoidance (`AVOID_BEHAVE` stop), not an Auto mission with BendyRuler.
     - The scene boards are the three faces from `zed_setup.OBSTACLE_POSES_M`.
       The first face is on the nose at north 3 m, so a correct stop is about
       2 m short of that face, near north 1 m.
     - Pass: the vehicle moves forward, stops while the stick is still forward,
       never comes within 0.5 m of a board, and settles within `--avoid-margin`
       ± 0.25 m of the nearest board.

Usage:
  # GUIDED takeoff, 30 s hover, land:
  python3 ~/go_aero/ardu_poshold.py --altitude 5 --hold 30

  # Obstacle avoidance forward stop test (target 8m north toward 5m obstacle):
  python3 ~/go_aero/ardu_poshold.py --mode guided-forward --target-north 8 --altitude 2.5 --hold 20

  # Issue #4 check. Altitude defaults to the board face (1.2 m):
  python3 simulation/ardu_poshold.py --mode loiter-forward --hold 90
"""
from __future__ import annotations

import argparse
import math
import sys
import time
from typing import Any

from zed_setup import OBSTACLE_POSES_M

# Standard ArduCopter custom_mode mapping
ARDUCOPTER_MODES: dict[str, int] = {
    'STABILIZE': 0,
    'ACRO': 1,
    'ALT_HOLD': 2,
    'AUTO': 3,
    'GUIDED': 4,
    'LOITER': 5,
    'RTL': 6,
    'CIRCLE': 7,
    'LAND': 9,
    'DRIFT': 11,
    'SPORT': 13,
    'FLIP': 14,
    'AUTOTUNE': 15,
    'POSHOLD': 16,
    'BRAKE': 17,
    'THROW': 18,
    'AVOID_ADSB': 19,
    'GUIDED_NOGPS': 20,
    'SMART_RTL': 21,
}

# SET_POSITION_TARGET_LOCAL_NED type_mask:
# Bit 9 (FORCE_SET = 0x0200) MUST be 0; ignore vel (0x0038), accel (0x01C0),
# and yaw_rate (0x0800), while using position (X, Y, Z) + yaw -> 0x09F8 = 2552.
POSITION_TARGET_TYPEMASK_POS_ONLY = 0b0000_1001_1111_1000

# Faces authored by zed_setup.OBSTACLE_POSES_M: 1.2 m wide, constant North.
# (east_m, north_m) is the center of each face. The first face is on the nose.
OBSTACLE_BOARDS_NE_M = tuple((float(east), float(north)) for east, north, _alt in OBSTACLE_POSES_M)
OBSTACLE_BOARD_HALF_WIDTH_M = 0.6
# Mesh Z is 0..1.2 on top of a 0.6 m translate, so the face center is 1.2 m.
OBSTACLE_BOARD_ALT_M = 1.2
OBSTACLE_BOARD_TOP_M = 1.8
# RC2 below trim pitches the nose down when RC2_REVERSED is 0.
# LOIT_SPEED is 12.5 m/s at a full 500 µs deflection. 40 µs is 1.0 m/s.
# At AVOID_ACCEL_MAX 3 m/s² that speed stops in about 0.17 m, inside the
# 1 m between a board first seen near 3 m and the 2 m margin.
LOITER_PITCH_FORWARD_PWM = 1460
BODY_CLEARANCE_M = 0.5
# Close-range depth error on the nose board was about 0.11 m. A 0.75 m
# band treated a 1.28 m stop as a 2 m margin.
LOITER_MARGIN_TOLERANCE_M = 0.25


def throttle_pct_to_pwm(
    throttle_pct: float,
    pwm_min: int = 1000,
    pwm_max: int = 2000,
) -> int:
    """Convert a throttle percentage [0, 100] to RC PWM microseconds [1000, 2000]."""
    if pwm_min > pwm_max:
        pwm_min, pwm_max = pwm_max, pwm_min
    val = float(throttle_pct)
    pct = max(0.0, min(100.0, val)) if math.isfinite(val) else 0.0
    pwm = int(round(pwm_min + (pct / 100.0) * (pwm_max - pwm_min)))
    return max(pwm_min, min(pwm_max, pwm))


def evaluate_obstacle_stopping_margin(
    current_north_m: float,
    obstacle_north_m: float = 5.0,
    avoid_margin_m: float = 2.0,
    tolerance_m: float = 0.75,
) -> dict[str, float | bool]:
    """
    Evaluate whether the vehicle stopped at `avoid_margin_m` in front of an obstacle
    at `obstacle_north_m` along the North (+X NED) axis.
    """
    dist_to_obstacle = float(obstacle_north_m) - float(current_north_m)
    expected_stop_north = float(obstacle_north_m) - float(avoid_margin_m)
    stopped_before_collision = (
        dist_to_obstacle > 0.0
        and dist_to_obstacle >= (float(avoid_margin_m) - float(tolerance_m))
    )
    near_expected_margin = abs(float(current_north_m) - expected_stop_north) <= float(tolerance_m)
    return {
        'current_north_m': float(current_north_m),
        'obstacle_north_m': float(obstacle_north_m),
        'avoid_margin_m': float(avoid_margin_m),
        'distance_to_obstacle_m': dist_to_obstacle,
        'expected_stop_north_m': expected_stop_north,
        'stopped_before_collision': stopped_before_collision,
        'passed': bool(stopped_before_collision and near_expected_margin),
    }


def horizontal_distance_to_board(
    east_m: float,
    north_m: float,
    board_east_m: float,
    board_north_m: float,
    half_width_m: float = OBSTACLE_BOARD_HALF_WIDTH_M,
) -> float:
    """Horizontal distance from a vehicle position to one board face.

    Each face is a north-constant segment, ``half_width_m`` either side of
    its east center.
    """
    near_east = min(max(float(east_m), float(board_east_m) - half_width_m), float(board_east_m) + half_width_m)
    return math.hypot(float(east_m) - near_east, float(north_m) - float(board_north_m))


def nearest_board_distance(
    east_m: float,
    north_m: float,
    boards: tuple[tuple[float, float], ...] = OBSTACLE_BOARDS_NE_M,
) -> tuple[float, tuple[float, float]]:
    """Return the distance to the closest board and that board's center."""
    best_dist = float('inf')
    best_board = boards[0]
    for board_east, board_north in boards:
        dist = horizontal_distance_to_board(east_m, north_m, board_east, board_north)
        if dist < best_dist:
            best_dist = dist
            best_board = (board_east, board_north)
    return best_dist, best_board


def evaluate_loiter_avoidance(
    start_north_m: float,
    max_north_m: float,
    settled_east_m: float,
    settled_north_m: float,
    settled_speed_mps: float,
    min_board_distance_m: float,
    avoid_margin_m: float = 2.0,
    tolerance_m: float = LOITER_MARGIN_TOLERANCE_M,
    pos_received: bool = True,
) -> dict[str, float | bool | tuple[float, float]]:
    """Score a Loiter pitch-forward run against the scene boards.

    A pass moves forward, stops while the stick is still held, stays more
    than ``BODY_CLEARANCE_M`` from every board, and finishes within
    ``tolerance_m`` of ``avoid_margin_m`` from the nearest face.
    """
    settled_dist, nearest = nearest_board_distance(settled_east_m, settled_north_m)
    moved_forward = bool((float(max_north_m) - float(start_north_m)) >= 0.5)
    no_contact = bool(float(min_board_distance_m) > BODY_CLEARANCE_M)
    stopped = bool(abs(float(settled_speed_mps)) < 0.3)
    near_margin = bool(abs(settled_dist - float(avoid_margin_m)) <= float(tolerance_m))
    return {
        'start_north_m': float(start_north_m),
        'max_north_m': float(max_north_m),
        'settled_east_m': float(settled_east_m),
        'settled_north_m': float(settled_north_m),
        'settled_speed_mps': float(settled_speed_mps),
        'min_board_distance_m': float(min_board_distance_m),
        'settled_board_distance_m': float(settled_dist),
        'nearest_board_east_m': float(nearest[0]),
        'nearest_board_north_m': float(nearest[1]),
        'avoid_margin_m': float(avoid_margin_m),
        'pos_received': bool(pos_received),
        'moved_forward': moved_forward,
        'no_contact': no_contact,
        'stopped': stopped,
        'near_margin': near_margin,
        'passed': bool(pos_received and moved_forward and no_contact and stopped and near_margin),
    }


def build_arg_parser() -> argparse.ArgumentParser:
    """Create the CLI argument parser for `ardu_poshold.py`."""
    parser = argparse.ArgumentParser(
        description='ArduPilot Copter SITL PosHold & GUIDED Obstacle Avoidance flight script'
    )
    parser.add_argument(
        '--altitude',
        type=float,
        default=None,
        help='Target takeoff altitude in meters (default: 5.0, or 1.2 for loiter-forward)',
    )
    parser.add_argument(
        '--throttle-pct',
        type=float,
        default=50.0,
        help='RC3 throttle override percentage during POSHOLD (default: 50 -> 1500 PWM)',
    )
    parser.add_argument(
        '--hold',
        type=float,
        default=30.0,
        help='Duration in seconds to hold after takeoff (default: 30.0)',
    )
    parser.add_argument(
        '--port',
        type=int,
        default=14540,
        help='MAVLink UDP input port (default: 14540)',
    )
    parser.add_argument(
        '--mode',
        choices=('guided', 'poshold', 'guided-forward', 'loiter-forward'),
        default='guided',
        help='Flight test: guided hover (default), poshold, guided-forward, or loiter-forward',
    )
    parser.add_argument(
        '--target-north',
        type=float,
        default=None,
        help='Target North position (m) in GUIDED mode (implies --mode guided-forward; default 8.0m)',
    )
    parser.add_argument(
        '--obstacle-north',
        type=float,
        default=5.0,
        help='North position (m) of the obstacle in the scene (default: 5.0)',
    )
    parser.add_argument(
        '--avoid-margin',
        type=float,
        default=2.0,
        help='Expected ArduPilot AVOID_MARGIN in meters (default: 2.0)',
    )
    return parser


def _is_autopilot_heartbeat(msg: Any, system: int, component: int) -> bool:
    """True for a heartbeat from the addressed autopilot."""
    return msg.get_srcSystem() == system and msg.get_srcComponent() == component


def wait_for_vehicle_heartbeat(mav: Any, mavutil_mod: Any, timeout: float = 30.0):
    """Return the ArduCopter heartbeat.

    UDP 14540 also carries MAVProxy (system 255) and MAVROS (system 1,
    component 191). Arm and takeoff have to be addressed to the autopilot,
    which is component 1.
    """
    autopilot = mavutil_mod.mavlink.MAV_COMP_ID_AUTOPILOT1
    deadline = time.time() + timeout
    while time.time() < deadline:
        remaining = max(0.0, deadline - time.time())
        hb = mav.recv_match(type='HEARTBEAT', blocking=True, timeout=min(1.0, remaining))
        if hb is None:
            continue
        if hb.type == mavutil_mod.mavlink.MAV_TYPE_GCS:
            continue
        if hb.get_srcComponent() != autopilot:
            continue
        mav.target_system = hb.get_srcSystem()
        mav.target_component = autopilot
        return hb
    return None


def send_gcs_heartbeat(mav: Any, mavutil_mod: Any) -> None:
    """Send a GCS HEARTBEAT to keep ArduPilot's GCS link active."""
    mav.mav.heartbeat_send(
        mavutil_mod.mavlink.MAV_TYPE_GCS,
        mavutil_mod.mavlink.MAV_AUTOPILOT_INVALID,
        0, 0, 0,
    )


def _param_id(raw: Any) -> str:
    if isinstance(raw, bytes):
        raw = raw.decode('utf-8', errors='ignore')
    return str(raw).strip('\x00').strip()


def set_param(mav: Any, mavutil_mod: Any, name: str, value: float, timeout: float = 3.0) -> bool:
    """Set one parameter and wait for the PARAM_VALUE echo."""
    mav.mav.param_set_send(
        mav.target_system,
        mav.target_component,
        name.encode('utf-8'),
        float(value),
        mavutil_mod.mavlink.MAV_PARAM_TYPE_INT32,
    )
    deadline = time.time() + timeout
    while time.time() < deadline:
        msg = mav.recv_match(type='PARAM_VALUE', blocking=True, timeout=0.5)
        if msg is None or _param_id(msg.param_id) != name:
            continue
        print(f'[INFO] {name}={float(msg.param_value):g}', flush=True)
        return abs(float(msg.param_value) - float(value)) < 0.5
    print(f'[WARN] {name} was not acknowledged', flush=True)
    return False


def relax_sitl_arming(mav: Any, mavutil_mod: Any) -> None:
    """Turn off the checks that the JSON bridge cannot pass.

    ArduCopter 4.8 ignores ARMING_CHECK and reads ARMING_SKIPCHK. A value
    of -1 skips the accel-calibration and main-loop-rate checks. GUIDED
    still requires an EKF home, which is not one of those checks.
    """
    print('[INFO] Skipping non-mandatory arming checks (ARMING_SKIPCHK=-1)...', flush=True)
    skipped = set_param(mav, mavutil_mod, 'ARMING_SKIPCHK', -1)
    # Older firmware still honors this name. A 4.8 build has nothing to set.
    set_param(mav, mavutil_mod, 'ARMING_CHECK', 0)
    if not skipped:
        print(
            '[WARN] ARMING_SKIPCHK did not stick. The zero accel offsets and the '
            '250 Hz lockstep loop will keep refusing the arm.',
            flush=True,
        )


def set_copter_mode(mav: Any, mavutil_mod: Any, mode_name: str, timeout: float = 10.0) -> bool:
    """Switch ArduCopter to `mode_name` and wait for HEARTBEAT confirmation."""
    mapping = mav.mode_mapping() or ARDUCOPTER_MODES
    mode_id = mapping.get(mode_name, ARDUCOPTER_MODES.get(mode_name))
    if mode_id is None:
        raise ValueError(f'Unknown ArduCopter mode: {mode_name}')

    print(f'[INFO] Switching mode to {mode_name} (mode_id={mode_id})...', flush=True)
    deadline = time.time() + timeout
    while time.time() < deadline:
        mav.mav.set_mode_send(
            mav.target_system,
            mavutil_mod.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            mode_id,
        )
        hb = mav.recv_match(type='HEARTBEAT', blocking=True, timeout=0.5)
        if hb is not None and _is_autopilot_heartbeat(hb, mav.target_system, mav.target_component):
            if hb.custom_mode == mode_id:
                print(f'[INFO] Mode confirmed: {mode_name}', flush=True)
                return True
    print(f'[WARN] Timed out waiting for mode {mode_name} confirmation', flush=True)
    return False


def wait_for_ekf_gps(mav: Any, mavutil_mod: Any, timeout: float = 120.0) -> None:
    """Wait until the EKF is using GPS. GUIDED will not arm before that."""
    print('[INFO] Waiting for EKF + 3D GPS readiness...', flush=True)
    for msg_id, hz in (
        (mavutil_mod.mavlink.MAVLINK_MSG_ID_GPS_RAW_INT, 5),
        (mavutil_mod.mavlink.MAVLINK_MSG_ID_EKF_STATUS_REPORT, 5),
        (mavutil_mod.mavlink.MAVLINK_MSG_ID_HOME_POSITION, 1),
    ):
        mav.mav.command_long_send(
            mav.target_system,
            mav.target_component,
            mavutil_mod.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
            0,
            float(msg_id),
            float(1_000_000 // hz),
            0, 0, 0, 0, 0,
        )

    deadline = time.time() + timeout
    gps_ok = False
    ekf_ok = False

    while time.time() < deadline:
        msg = mav.recv_match(
            type=['GPS_RAW_INT', 'EKF_STATUS_REPORT', 'HOME_POSITION', 'STATUSTEXT'],
            blocking=True,
            timeout=1.0,
        )
        if msg is None:
            continue

        mtype = msg.get_type()
        if mtype == 'STATUSTEXT':
            text = getattr(msg, 'text', '')
            if text:
                print(f'[AUTOPILOT] {text}', flush=True)
            if 'using GPS' in text:
                ekf_ok = True
        elif mtype == 'GPS_RAW_INT':
            if msg.fix_type >= 3:
                gps_ok = True
        elif mtype == 'EKF_STATUS_REPORT':
            # A home position exists before position_ok() is true, and GUIDED
            # then refuses to arm with "Need Position Estimate". Absolute
            # horizontal position without constant-position mode is the same
            # gate as "EKF3 IMU0 is using GPS".
            # EKF_POS_HORIZ_ABS = 0x10 (16), EKF_CONST_POS_MODE = 0x80 (128)
            if (msg.flags & 0x10) != 0 and (msg.flags & 0x80) == 0:
                ekf_ok = True

        if gps_ok and ekf_ok:
            print('[INFO] EKF and 3D GPS fix ready.', flush=True)
            return

    raise RuntimeError(
        "EKF has no home yet, so GUIDED will not arm. Wait until SITL prints "
        "'EKF3 IMU0 is using GPS' before starting this script."
    )


def arm_and_takeoff(mav: Any, mavutil_mod: Any, target_alt_m: float, timeout: float = 180.0) -> None:
    """Arm ArduCopter in GUIDED mode and climb to `target_alt_m`."""
    set_copter_mode(mav, mavutil_mod, 'GUIDED')

    print('[INFO] Arming motors...', flush=True)
    arm_deadline = time.time() + 30.0
    armed = False
    last_hb = 0.0
    while time.time() < arm_deadline and not armed:
        now = time.time()
        if now - last_hb >= 1.0:
            last_hb = now
            send_gcs_heartbeat(mav, mavutil_mod)

        mav.mav.command_long_send(
            mav.target_system,
            mav.target_component,
            mavutil_mod.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,
            1, 0, 0, 0, 0, 0, 0,
        )
        t_wait = time.time() + 2.0
        while time.time() < t_wait:
            msg = mav.recv_match(type=['HEARTBEAT', 'COMMAND_ACK', 'STATUSTEXT'], blocking=True, timeout=0.5)
            if msg is None:
                continue
            if msg.get_type() == 'STATUSTEXT':
                print(f'[AUTOPILOT] {msg.text}', flush=True)
                if 'Arming motors' in getattr(msg, 'text', ''):
                    arm_deadline = max(arm_deadline, time.time() + 8.0)
            elif msg.get_type() == 'HEARTBEAT' and _is_autopilot_heartbeat(
                msg, mav.target_system, mav.target_component
            ):
                if (msg.base_mode & mavutil_mod.mavlink.MAV_MODE_FLAG_SAFETY_ARMED) != 0:
                    armed = True
                    break

    if not armed:
        raise RuntimeError('Failed to arm ArduCopter within 30s (check EKF/pre-arm status)')
    print('[INFO] Motors ARMED.', flush=True)

    # Send MAV_CMD_NAV_TAKEOFF and check COMMAND_ACK (retrying if needed)
    takeoff_accepted = False
    for attempt in range(1, 6):
        print(
            f'[INFO] Sending MAV_CMD_NAV_TAKEOFF to {target_alt_m:.1f} m (attempt {attempt}/5)...',
            flush=True,
        )
        send_gcs_heartbeat(mav, mavutil_mod)
        mav.mav.command_long_send(
            mav.target_system,
            mav.target_component,
            mavutil_mod.mavlink.MAV_CMD_NAV_TAKEOFF,
            0,
            0, 0, 0, 0, 0, 0,
            float(target_alt_m),
        )
        ack_deadline = time.time() + 2.0
        while time.time() < ack_deadline:
            ack = mav.recv_match(type=['COMMAND_ACK', 'STATUSTEXT'], blocking=True, timeout=0.5)
            if ack is None:
                continue
            if ack.get_type() == 'STATUSTEXT':
                print(f'[AUTOPILOT] {ack.text}', flush=True)
            elif (
                ack.get_type() == 'COMMAND_ACK'
                and ack.command == mavutil_mod.mavlink.MAV_CMD_NAV_TAKEOFF
            ):
                if ack.result == mavutil_mod.mavlink.MAV_RESULT_ACCEPTED:
                    takeoff_accepted = True
                    print('[INFO] MAV_CMD_NAV_TAKEOFF accepted.', flush=True)
                else:
                    print(f'[WARN] MAV_CMD_NAV_TAKEOFF ACK result={ack.result}', flush=True)
                break
        if takeoff_accepted:
            break

    if not takeoff_accepted:
        raise RuntimeError(
            f'MAV_CMD_NAV_TAKEOFF to {target_alt_m:.1f} m was not accepted'
        )

    climb_deadline = time.time() + timeout
    last_log = 0.0
    last_hb = 0.0
    while time.time() < climb_deadline:
        now = time.time()
        if now - last_hb >= 1.0:
            last_hb = now
            send_gcs_heartbeat(mav, mavutil_mod)

        msg = mav.recv_match(
            type=['LOCAL_POSITION_NED', 'GLOBAL_POSITION_INT'],
            blocking=True,
            timeout=1.0,
        )
        if msg is None:
            continue

        if msg.get_type() == 'LOCAL_POSITION_NED':
            alt_m = -float(msg.z)
        else:
            alt_m = float(msg.relative_alt) / 1000.0

        now = time.time()
        if now - last_log >= 1.5:
            last_log = now
            print(f'[TAKEOFF] altitude={alt_m:.2f}m / {target_alt_m:.2f}m', flush=True)

        if alt_m >= target_alt_m - 0.4:
            print(f'[INFO] Reached target altitude ({alt_m:.2f} m).', flush=True)
            return

    print(f'[WARN] Takeoff timeout reached before {target_alt_m:.1f} m; continuing.', flush=True)


def send_rc_override(
    mav: Any,
    roll_pwm: int = 1500,
    pitch_pwm: int = 1500,
    throttle_pwm: int = 1500,
    yaw_pwm: int = 1500,
) -> None:
    """Send RC_CHANNELS_OVERRIDE for channels 1..4."""
    mav.mav.rc_channels_override_send(
        mav.target_system,
        mav.target_component,
        int(roll_pwm),
        int(pitch_pwm),
        int(throttle_pwm),
        int(yaw_pwm),
        0, 0, 0, 0,
    )


def send_guided_position_ned(
    mav: Any,
    mavutil_mod: Any,
    north_m: float,
    east_m: float,
    down_m: float,
    yaw_rad: float = 0.0,
) -> None:
    """Command a local NED position target in ArduCopter GUIDED mode."""
    mav.mav.set_position_target_local_ned_send(
        0,  # time_boot_ms
        mav.target_system,
        mav.target_component,
        mavutil_mod.mavlink.MAV_FRAME_LOCAL_NED,
        POSITION_TARGET_TYPEMASK_POS_ONLY,
        float(north_m),
        float(east_m),
        float(down_m),
        0.0, 0.0, 0.0,  # vx, vy, vz
        0.0, 0.0, 0.0,  # afx, afy, afz
        float(yaw_rad),
        0.0,            # yaw_rate
    )


def run_guided_hold(
    mav: Any,
    mavutil_mod: Any,
    altitude_m: float,
    hold_s: float,
) -> None:
    """Hold the post-takeoff north/east position at `altitude_m` in GUIDED."""
    north = 0.0
    east = 0.0
    sample_deadline = time.time() + 2.0
    while time.time() < sample_deadline:
        msg = mav.recv_match(type='LOCAL_POSITION_NED', blocking=True, timeout=0.5)
        if msg is not None:
            north = float(msg.x)
            east = float(msg.y)
            break

    down_m = -abs(float(altitude_m))
    print(
        f'[GUIDED] Holding N={north:+.2f}m E={east:+.2f}m at {altitude_m:.1f} m '
        f'for {hold_s:.0f}s',
        flush=True,
    )
    start_t = time.time()
    last_cmd = 0.0
    last_log = 0.0
    alt_m = altitude_m
    while time.time() - start_t < hold_s:
        now = time.time()
        if now - last_cmd >= 0.2:
            last_cmd = now
            send_guided_position_ned(mav, mavutil_mod, north, east, down_m, 0.0)
            send_gcs_heartbeat(mav, mavutil_mod)

        msg = mav.recv_match(type='LOCAL_POSITION_NED', blocking=True, timeout=0.1)
        if msg is not None:
            alt_m = -float(msg.z)

        elapsed = time.time() - start_t
        if elapsed - last_log >= 2.0:
            last_log = elapsed
            print(
                f'[GUIDED] t={elapsed:4.1f}/{hold_s:.0f}s  '
                f'N={north:+.2f}m E={east:+.2f}m Alt={alt_m:+.2f}m',
                flush=True,
            )


def run_poshold_phase(mav: Any, mavutil_mod: Any, throttle_pct: float, hold_s: float) -> None:
    """Set RC3 override, switch to POSHOLD, maintain hover for `hold_s` seconds,
    then switch to LAND mode BEFORE clearing RC overrides.
    """
    rc3_pwm = throttle_pct_to_pwm(throttle_pct)
    print(
        f'[POSHOLD] Setting RC3 throttle override to {throttle_pct:.1f}% ({rc3_pwm} PWM)',
        flush=True,
    )
    send_rc_override(mav, 1500, 1500, rc3_pwm, 1500)
    set_copter_mode(mav, mavutil_mod, 'POSHOLD')

    start_t = time.time()
    last_log = 0.0
    pos_ned = [0.0, 0.0, 0.0]

    while time.time() - start_t < hold_s:
        # Keep RC override and GCS heartbeat alive at 10 Hz
        send_rc_override(mav, 1500, 1500, rc3_pwm, 1500)
        send_gcs_heartbeat(mav, mavutil_mod)

        msg = mav.recv_match(
            type=['LOCAL_POSITION_NED', 'GLOBAL_POSITION_INT', 'OBSTACLE_DISTANCE_3D'],
            blocking=True,
            timeout=0.1,
        )
        if msg is not None and msg.get_type() == 'LOCAL_POSITION_NED':
            pos_ned = [float(msg.x), float(msg.y), float(msg.z)]

        elapsed = time.time() - start_t
        if elapsed - last_log >= 2.0:
            last_log = elapsed
            print(
                f'[POSHOLD] t={elapsed:4.1f}/{hold_s:.0f}s  '
                f'N={pos_ned[0]:+.2f}m E={pos_ned[1]:+.2f}m Alt={-pos_ned[2]:+.2f}m  '
                f'RC3={rc3_pwm}',
                flush=True,
            )

    # Switch to LAND mode BEFORE clearing RC overrides so POSHOLD never sees a
    # sudden zero/default throttle jump while still active.
    set_copter_mode(mav, mavutil_mod, 'LAND')
    send_rc_override(mav, 0, 0, 0, 0)


def run_guided_forward_obstacle_phase(
    mav: Any,
    mavutil_mod: Any,
    altitude_m: float,
    target_north_m: float,
    obstacle_north_m: float,
    avoid_margin_m: float,
    hold_s: float,
) -> dict[str, float | bool]:
    """
    Command a forward position target (`target_north_m` North) in GUIDED mode and
    verify that ArduPilot's Simple Avoidance stops at `avoid_margin_m` in front
    of the obstacle at `obstacle_north_m`.
    """
    # Record initial North position before commanding forward motion
    start_north = 0.0
    pos_received = False
    init_deadline = time.time() + 2.0
    while time.time() < init_deadline:
        msg = mav.recv_match(type='LOCAL_POSITION_NED', blocking=True, timeout=0.5)
        if msg is not None:
            start_north = float(msg.x)
            pos_received = True
            break

    print(
        f'[AVOID-TEST] start_north={start_north:+.2f}m -> Commanding GUIDED position target: '
        f'North={target_north_m:.1f}m (obstacle at {obstacle_north_m:.1f}m, '
        f'AVOID_MARGIN={avoid_margin_m:.1f}m)',
        flush=True,
    )
    down_m = -abs(float(altitude_m))
    start_t = time.time()
    last_cmd = 0.0
    last_log = 0.0

    current_north = start_north
    current_east = 0.0
    current_alt = altitude_m
    current_vx = 0.0
    max_north = start_north
    min_obs_3d_m: float | None = None

    while time.time() - start_t < hold_s:
        now = time.time()
        if now - last_cmd >= 0.2:
            last_cmd = now
            send_guided_position_ned(mav, mavutil_mod, target_north_m, 0.0, down_m, 0.0)
            send_gcs_heartbeat(mav, mavutil_mod)

        msg = mav.recv_match(
            type=['LOCAL_POSITION_NED', 'OBSTACLE_DISTANCE_3D', 'OBSTACLE_DISTANCE', 'STATUSTEXT'],
            blocking=True,
            timeout=0.1,
        )
        if msg is not None:
            mtype = msg.get_type()
            if mtype == 'LOCAL_POSITION_NED':
                pos_received = True
                current_north = float(msg.x)
                current_east = float(msg.y)
                current_alt = -float(msg.z)
                current_vx = float(msg.vx)
                max_north = max(max_north, current_north)
            elif mtype == 'OBSTACLE_DISTANCE_3D':
                d3 = math.sqrt(float(msg.x) ** 2 + float(msg.y) ** 2 + float(msg.z) ** 2)
                if min_obs_3d_m is None or d3 < min_obs_3d_m:
                    min_obs_3d_m = d3
            elif mtype == 'OBSTACLE_DISTANCE':
                valid = [d / 100.0 for d in msg.distances if 10 < d < 65535]
                if valid:
                    dmin = min(valid)
                    if min_obs_3d_m is None or dmin < min_obs_3d_m:
                        min_obs_3d_m = dmin
            elif mtype == 'STATUSTEXT':
                print(f'[AUTOPILOT] {msg.text}', flush=True)

        elapsed = now - start_t
        if elapsed - last_log >= 1.0:
            last_log = elapsed
            dist_to_obs = obstacle_north_m - current_north
            obs_str = f'{min_obs_3d_m:.2f}m' if min_obs_3d_m is not None else 'n/a'
            print(
                f'[AVOID-TEST] t={elapsed:4.1f}s  N={current_north:+.2f}m '
                f'E={current_east:+.2f}m Alt={current_alt:+.2f}m  '
                f'vx={current_vx:+.2f}m/s  dist_to_obstacle={dist_to_obs:.2f}m  '
                f'OBSTACLE_DISTANCE_3D_min={obs_str}',
                flush=True,
            )

    if not pos_received:
        print('[ERROR] No LOCAL_POSITION_NED telemetry received during forward phase!', flush=True)

    # Evaluate settled stopping margin and also verify max_north never collided
    settled_eval = evaluate_obstacle_stopping_margin(
        current_north_m=current_north,
        obstacle_north_m=obstacle_north_m,
        avoid_margin_m=avoid_margin_m,
    )
    peak_eval = evaluate_obstacle_stopping_margin(
        current_north_m=max_north,
        obstacle_north_m=obstacle_north_m,
        avoid_margin_m=avoid_margin_m,
    )
    no_collision = bool(max_north < obstacle_north_m and peak_eval['stopped_before_collision'])
    moved_forward = bool((max_north - start_north) >= 0.5)
    passed = bool(
        pos_received
        and moved_forward
        and no_collision
        and settled_eval['passed']
    )

    result: dict[str, float | bool] = {
        **settled_eval,
        'start_north_m': float(start_north),
        'max_north_m': float(max_north),
        'settled_north_m': float(current_north),
        'pos_received': pos_received,
        'no_collision': no_collision,
        'passed': passed,
    }
    status = 'PASS' if result['passed'] else 'FAIL'
    print(
        f'[{status}] Obstacle stop result: start_north={start_north:.2f}m, '
        f'settled_north={current_north:.2f}m, max_north={max_north:.2f}m, '
        f'distance_to_obstacle={result["distance_to_obstacle_m"]:.2f}m '
        f'(expected ~{avoid_margin_m:.2f}m margin before {obstacle_north_m:.2f}m obstacle)',
        flush=True,
    )
    return result


def run_loiter_forward_obstacle_phase(
    mav: Any,
    mavutil_mod: Any,
    altitude_m: float,
    avoid_margin_m: float,
    hold_s: float,
) -> dict[str, float | bool | tuple[float, float]]:
    """Pitch forward in Loiter and score simple avoidance against the scene boards.

    Takeoff has already happened in GUIDED. Sticks stay centered until Loiter
    is confirmed, then RC2 holds a modest nose-down pitch for ``hold_s``
    seconds of wall time. The stick is centered again before return.
    """
    if float(altitude_m) > OBSTACLE_BOARD_TOP_M - 0.2:
        print(
            f'[WARN] Altitude {altitude_m:.1f} m is above the board faces '
            f'(top {OBSTACLE_BOARD_TOP_M:.1f} m). The nose will clear them.',
            flush=True,
        )

    print(
        '[AVOID-TEST] Loiter simple avoidance, AVOID_BEHAVE stop. '
        f'Pitch PWM {LOITER_PITCH_FORWARD_PWM}. Pass is a stop within {LOITER_MARGIN_TOLERANCE_M:.2f} m of '
        f'AVOID_MARGIN={avoid_margin_m:.1f} m from the nearest board, and no contact.',
        flush=True,
    )

    send_rc_override(mav, 1500, 1500, 1500, 1500)
    set_copter_mode(mav, mavutil_mod, 'LOITER')

    start_north = 0.0
    pos_received = False
    init_deadline = time.time() + 2.0
    while time.time() < init_deadline:
        send_rc_override(mav, 1500, 1500, 1500, 1500)
        send_gcs_heartbeat(mav, mavutil_mod)
        msg = mav.recv_match(type='LOCAL_POSITION_NED', blocking=True, timeout=0.2)
        if msg is not None:
            start_north = float(msg.x)
            pos_received = True
            break

    print(
        f'[AVOID-TEST] Loiter at N={start_north:+.2f} m, altitude target {altitude_m:.1f} m. '
        'Holding pitch forward.',
        flush=True,
    )

    start_t = time.time()
    last_log = 0.0
    stable_since: float | None = None
    current_north = start_north
    current_east = 0.0
    current_alt = altitude_m
    current_speed = 0.0
    max_north = start_north
    min_board_distance = float('inf')
    min_obs_3d_m: float | None = None

    while time.time() - start_t < hold_s:
        send_rc_override(mav, 1500, LOITER_PITCH_FORWARD_PWM, 1500, 1500)
        send_gcs_heartbeat(mav, mavutil_mod)

        msg = mav.recv_match(
            type=['LOCAL_POSITION_NED', 'OBSTACLE_DISTANCE_3D', 'OBSTACLE_DISTANCE', 'STATUSTEXT'],
            blocking=True,
            timeout=0.1,
        )
        if msg is not None:
            mtype = msg.get_type()
            if mtype == 'LOCAL_POSITION_NED':
                pos_received = True
                current_north = float(msg.x)
                current_east = float(msg.y)
                current_alt = -float(msg.z)
                current_speed = math.hypot(float(msg.vx), float(msg.vy))
                max_north = max(max_north, current_north)
                board_dist, _board = nearest_board_distance(current_east, current_north)
                min_board_distance = min(min_board_distance, board_dist)
            elif mtype == 'OBSTACLE_DISTANCE_3D':
                d3 = math.sqrt(float(msg.x) ** 2 + float(msg.y) ** 2 + float(msg.z) ** 2)
                if min_obs_3d_m is None or d3 < min_obs_3d_m:
                    min_obs_3d_m = d3
            elif mtype == 'OBSTACLE_DISTANCE':
                valid = [d / 100.0 for d in msg.distances if 10 < d < 65535]
                if valid:
                    dmin = min(valid)
                    if min_obs_3d_m is None or dmin < min_obs_3d_m:
                        min_obs_3d_m = dmin
            elif mtype == 'STATUSTEXT':
                print(f'[AUTOPILOT] {msg.text}', flush=True)

        elapsed = time.time() - start_t
        if elapsed - last_log >= 1.0:
            last_log = elapsed
            board_dist, board = nearest_board_distance(current_east, current_north)
            obs_str = f'{min_obs_3d_m:.2f}m' if min_obs_3d_m is not None else 'n/a'
            print(
                f'[AVOID-TEST] t={elapsed:4.1f}s  N={current_north:+.2f}m '
                f'E={current_east:+.2f}m Alt={current_alt:+.2f}m  '
                f'speed={current_speed:.2f}m/s  nearest_board={board_dist:.2f}m '
                f'at E={board[0]:+.1f} N={board[1]:.1f}  '
                f'OBSTACLE_DISTANCE_3D_min={obs_str}',
                flush=True,
            )

        snapshot = evaluate_loiter_avoidance(
            start_north_m=start_north,
            max_north_m=max_north,
            settled_east_m=current_east,
            settled_north_m=current_north,
            settled_speed_mps=current_speed,
            min_board_distance_m=min_board_distance if math.isfinite(min_board_distance) else 0.0,
            avoid_margin_m=avoid_margin_m,
            pos_received=pos_received,
        )
        if snapshot['passed']:
            if stable_since is None:
                stable_since = time.time()
            elif time.time() - stable_since >= 3.0:
                print('[AVOID-TEST] Stop held for 3 s. Ending the pitch-forward run.', flush=True)
                break
        else:
            stable_since = None

    send_rc_override(mav, 1500, 1500, 1500, 1500)

    if not pos_received:
        print('[ERROR] No LOCAL_POSITION_NED telemetry received during the Loiter run.', flush=True)
    if not math.isfinite(min_board_distance):
        min_board_distance = 0.0

    result = evaluate_loiter_avoidance(
        start_north_m=start_north,
        max_north_m=max_north,
        settled_east_m=current_east,
        settled_north_m=current_north,
        settled_speed_mps=current_speed,
        min_board_distance_m=min_board_distance,
        avoid_margin_m=avoid_margin_m,
        pos_received=pos_received,
    )
    status = 'PASS' if result['passed'] else 'FAIL'
    print(
        f'[{status}] Loiter avoidance: start_north={start_north:.2f}m, '
        f'settled N={current_north:.2f}m E={current_east:.2f}m, '
        f'max_north={max_north:.2f}m, speed={current_speed:.2f}m/s, '
        f'nearest_board={float(result["settled_board_distance_m"]):.2f}m '
        f'(margin {avoid_margin_m:.2f}m), '
        f'closest_approach={min_board_distance:.2f}m',
        flush=True,
    )
    return result


def land_and_disarm(mav: Any, mavutil_mod: Any, timeout: float = 240.0) -> None:
    """Switch to LAND mode, clear RC overrides, wait for touchdown/disarm, and disarm cleanly."""
    set_copter_mode(mav, mavutil_mod, 'LAND')
    send_rc_override(mav, 0, 0, 0, 0)
    print('[INFO] Waiting for landing...', flush=True)

    deadline = time.time() + timeout
    last_hb = 0.0
    while time.time() < deadline:
        now = time.time()
        if now - last_hb >= 1.0:
            last_hb = now
            send_gcs_heartbeat(mav, mavutil_mod)

        msg = mav.recv_match(
            type=['LOCAL_POSITION_NED', 'GLOBAL_POSITION_INT', 'HEARTBEAT'],
            blocking=True,
            timeout=1.0,
        )
        if msg is None:
            continue

        mtype = msg.get_type()
        if mtype == 'HEARTBEAT' and _is_autopilot_heartbeat(
            msg, mav.target_system, mav.target_component
        ):
            if (msg.base_mode & mavutil_mod.mavlink.MAV_MODE_FLAG_SAFETY_ARMED) == 0:
                print('[INFO] Landed and auto-disarmed.', flush=True)
                return
        elif mtype == 'LOCAL_POSITION_NED':
            if -float(msg.z) < 0.25 and abs(float(msg.vz)) < 0.2:
                break
        elif mtype == 'GLOBAL_POSITION_INT':
            if float(msg.relative_alt) / 1000.0 < 0.25:
                break

    print('[INFO] Disarming motors...', flush=True)
    mav.mav.command_long_send(
        mav.target_system,
        mav.target_component,
        mavutil_mod.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
        0,
        0, 0, 0, 0, 0, 0, 0,
    )
    time.sleep(1.0)
    print('[INFO] Flight complete.', flush=True)


def main() -> None:
    parser = build_arg_parser()
    args = parser.parse_args()

    from pymavlink import mavutil

    if args.mode == 'loiter-forward':
        effective_mode = 'loiter-forward'
    elif args.target_north is not None or args.mode == 'guided-forward':
        effective_mode = 'guided-forward'
    else:
        effective_mode = args.mode
    if args.altitude is None:
        args.altitude = OBSTACLE_BOARD_ALT_M if effective_mode == 'loiter-forward' else 5.0
    target_north = args.target_north if args.target_north is not None else 8.0

    print(f'[INFO] Connecting to ArduPilot on udpin:0.0.0.0:{args.port}...', flush=True)
    mav = mavutil.mavlink_connection(f'udpin:0.0.0.0:{args.port}', source_system=255)

    print('[INFO] Waiting for ArduPilot vehicle heartbeat...', flush=True)
    hb = wait_for_vehicle_heartbeat(mav, mavutil, timeout=30)
    if hb is None:
        print('[ERROR] No vehicle heartbeat received within 30s.', flush=True)
        sys.exit(1)
    print(
        f'[INFO] Connected to system {mav.target_system}, component {mav.target_component}',
        flush=True,
    )

    mav.mav.request_data_stream_send(
        mav.target_system,
        mav.target_component,
        mavutil.mavlink.MAV_DATA_STREAM_ALL,
        20,
        1,
    )

    result: dict[str, float | bool | tuple[float, float]] | None = None
    flight_error: Exception | None = None
    try:
        relax_sitl_arming(mav, mavutil)
        wait_for_ekf_gps(mav, mavutil)
        arm_and_takeoff(mav, mavutil, args.altitude)

        if effective_mode == 'loiter-forward':
            result = run_loiter_forward_obstacle_phase(
                mav=mav,
                mavutil_mod=mavutil,
                altitude_m=args.altitude,
                avoid_margin_m=args.avoid_margin,
                hold_s=args.hold,
            )
        elif effective_mode == 'guided-forward':
            result = run_guided_forward_obstacle_phase(
                mav=mav,
                mavutil_mod=mavutil,
                altitude_m=args.altitude,
                target_north_m=target_north,
                obstacle_north_m=args.obstacle_north,
                avoid_margin_m=args.avoid_margin,
                hold_s=args.hold,
            )
        elif effective_mode == 'poshold':
            run_poshold_phase(
                mav=mav,
                mavutil_mod=mavutil,
                throttle_pct=args.throttle_pct,
                hold_s=args.hold,
            )
        else:
            run_guided_hold(
                mav=mav,
                mavutil_mod=mavutil,
                altitude_m=args.altitude,
                hold_s=args.hold,
            )
    except KeyboardInterrupt:
        print('\n[INFO] Interrupted! Switching to LAND and clearing overrides...', flush=True)
    except Exception as exc:
        flight_error = exc
    finally:
        try:
            land_and_disarm(mav, mavutil)
        except Exception as exc:
            print(f'[WARN] Landing cleanup error: {exc}', flush=True)

    if flight_error is not None:
        print(f'[ERROR] {flight_error}', flush=True)
        sys.exit(1)
    if result is not None and not result.get('passed', False):
        sys.exit(1)


if __name__ == '__main__':
    main()
