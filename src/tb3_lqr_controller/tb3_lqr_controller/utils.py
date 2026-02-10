from __future__ import annotations

import math
from typing import Tuple

import numpy as np


def wrap_to_pi(angle: float) -> float:
    """Wrap angle to [-pi, pi]."""
    a = (angle + math.pi) % (2.0 * math.pi) - math.pi
    # handle edge case at -pi -> pi for continuity
    if a <= -math.pi:
        a += 2.0 * math.pi
    return a


def quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
    """Convert quaternion to yaw (Z axis rotation)."""
    # yaw (z-axis rotation)
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def solve_dare(Ad: np.ndarray, Bd: np.ndarray, Q: np.ndarray, R: np.ndarray,
               max_iters: int = 200, eps: float = 1e-10) -> np.ndarray:
    """Solve Discrete-time Algebraic Riccati Equation (DARE) by iteration.

    This avoids scipy dependency and is sufficient for small matrices.
    """
    P = Q.copy()
    for _ in range(max_iters):
        BT_P = Bd.T @ P
        S = R + BT_P @ Bd
        # Numerical safety
        try:
            S_inv = np.linalg.inv(S)
        except np.linalg.LinAlgError:
            S_inv = np.linalg.pinv(S)

        P_next = (Ad.T @ P @ Ad) - (Ad.T @ P @ Bd @ S_inv @ BT_P @ Ad) + Q
        if np.max(np.abs(P_next - P)) < eps:
            P = P_next
            break
        P = P_next
    return P


def dlqr(Ad: np.ndarray, Bd: np.ndarray, Q: np.ndarray, R: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """Discrete-time LQR controller.

    Returns:
        K: state feedback gain
        P: solution to DARE
    """
    P = solve_dare(Ad, Bd, Q, R)
    S = R + Bd.T @ P @ Bd
    try:
        S_inv = np.linalg.inv(S)
    except np.linalg.LinAlgError:
        S_inv = np.linalg.pinv(S)
    K = S_inv @ (Bd.T @ P @ Ad)
    return K, P


def clamp(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, value))
