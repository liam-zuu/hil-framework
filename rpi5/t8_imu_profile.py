"""
t8_imu_profile.py: IMU values the RPi5 sends for the S06 T8 type I runs (fault injection, spec S06 v3.7 row T8,
L7-16, L7-17, V4-3; fault design 03_CODE/docs/2026-11-14_Thiet_ke_bom_loi_dot1_v1.md section 8.2).

The spec asks for wz and ax that are MONOTONIC ramps over the injected windows, so a value tells its time (IMU delay
and inconsistency cases: every report is matched to its source frame, the delay d shows as a value shift r * d).
This profile is a triangle wave: wz goes linearly from -WZ_PEAK to +WZ_PEAK in SEG_S seconds, then back, and so on;
ax does the same between -AX_PEAK and +AX_PEAK, in phase; ay = 0, az = 9.81 m/s^2, yaw = integral of wz from 0,
wrapped to [-pi, pi). Every segment [n * SEG_S, (n + 1) * SEG_S) is strictly monotonic in wz and ax; a fault window,
widened by 1 s on each side (the report set of L7-16 (iii)), must lie inside one segment (t8_schedule.check_t8).

Numbers [ĐỀ XUẤT CODE_S06 04/12, not locked by THESIS; spec: "khóa cùng hồ sơ kích thích, trước lượt chấm"]:
  WZ_RATE 0.5 rad/s^2 (r): with u_can 0.5 ms (the spec's example), r * u_can = 2.5e-4 rad/s, below one gz step
    q = 34.906585 / 32767 = 1.065e-3 rad/s (HIL_IMU_GYRO_MAX, protocol.IMU_RANGES), as the spec asks (r * u_can <= q);
    the smallest delay surely seen is then a > 2 B / r with B = q + r * u_can, about 5.3 ms.
  SEG_S 60 s: one segment covers a type I IMU run; WZ_PEAK = r * SEG_S / 2 = 15 rad/s, inside +-34.9 rad/s.
  AX_RATE 0.2 m/s^2 -> AX_PEAK 6 m/s^2, inside +-39.24 m/s^2.

    sample(t) -> (gz, ax, ay, az, yaw)    t in s from the first frame (same signature as t4_imu_profile)
"""
from __future__ import annotations

import math
from typing import Tuple

SEG_S = 60.0
WZ_RATE = 0.5                       # rad/s^2
AX_RATE = 0.2                       # m/s^2 per s
WZ_PEAK = WZ_RATE * SEG_S / 2       # 15 rad/s
AX_PEAK = AX_RATE * SEG_S / 2       # 6 m/s^2
AZ = 9.81


def wrap_pi(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def segment(t: float) -> int:
    """Index of the monotonic segment holding t (even: rising, odd: falling)."""
    return int(math.floor(t / SEG_S))


def _tri(t: float, peak: float) -> float:
    n = segment(t)
    u = (t - n * SEG_S) / SEG_S                     # 0..1 inside the segment
    v = -peak + 2.0 * peak * u
    return v if n % 2 == 0 else -v


def _yaw(t: float) -> float:
    """Integral of wz from 0. Each whole segment integrates to 0 (-peak * S + r S^2 / 2 = 0, peak = r S / 2), so
    only the part of the current segment counts: rising wz = -peak + r tau, falling wz = +peak - r tau."""
    n = segment(t)
    tau = t - n * SEG_S
    part = -WZ_PEAK * tau + 0.5 * WZ_RATE * tau * tau
    return wrap_pi(-part if n % 2 else part)


def sample(t: float) -> Tuple[float, float, float, float, float]:
    return _tri(t, WZ_PEAK), _tri(t, AX_PEAK), 0.0, AZ, _yaw(t)


def gz(t: float) -> float:
    return _tri(t, WZ_PEAK)
