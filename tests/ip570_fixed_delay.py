# Last modified: 2026-11-08 12:21:33 UTC+8.
"""Derive the IP570 drive configuration for a 10 ms actuation delay."""
from copy import deepcopy

import numpy as np
from scipy.linalg import expm, solve_discrete_are
from scipy.signal import place_poles

QUIET_TRIAL_PROFILE = 0x49504439


def with_effective_motor(plant, damping, drive):
    adjusted = deepcopy(plant)
    ac, bc = [np.asarray(plant["matrices"][name]) for name in ("Ac", "Bc")]
    damping_scale = damping / -ac[1, 1]
    drive_scale = drive / bc[1, 0]
    ac[[1, 3], 1] *= damping_scale
    bc *= drive_scale
    continuous = np.block([[ac, bc], [np.zeros((1, 5))]])
    transition = expm(continuous * (plant["period_us"] / 1e6))
    adjusted["matrices"].update(Ac=ac.tolist(), Bc=bc.tolist(),
        Ap=transition[:4, :4].tolist(), Bp=transition[:4, 4:].tolist())
    # Equivalent scales for the nonlinear simulator, not motor constants.
    adjusted["vendor_parameters"]["Km"] *= drive_scale
    adjusted["vendor_parameters"]["Ke"] *= damping_scale / drive_scale
    return adjusted


def build_quiet_trial(plant):
    damping, drive = 24.93356, 1.74938
    design = build_fixed_delay(with_effective_motor(plant, damping, drive),
        lqr_q=(22000, 0, 800, 0, 0), lqr_r=3.0, voltage_change_weight=6.0,
        observer_decay=(48, 60))
    return dict(design, transport_profile=QUIET_TRIAL_PROFILE,
                effective_velocity_damping_per_s=damping,
                effective_drive_accel_per_v=drive)


def build_fixed_delay(plant, *, lqr_q=(12000, 0, 4000, 0, 0), lqr_r=1.,
                      observer_decay=(40, 35), voltage_change_weight=0.):
    ac, bc, ap, bp, cp = (np.array(plant["matrices"][name])
                          for name in ("Ac", "Bc", "Ap", "Bp", "Cp"))
    delay_us = 10000
    period_us = plant["period_us"]
    continuous = np.block([[ac, bc], [np.zeros((1, 5))]])
    b_new = expm(continuous * ((period_us - delay_us) / 1e6))[:4, 4:]
    b_old = bp - b_new
    augmented = np.block([[ap, b_old], [np.zeros((1, 5))]])
    input_column = np.vstack((b_new, [[1.]]))
    q = np.diag(lqr_q)
    if voltage_change_weight < 0:
        raise ValueError("Voltage change weight must be nonnegative")
    r = np.array([[lqr_r + voltage_change_weight]])
    cross = None
    if voltage_change_weight:
        # S*(u-r_previous)^2 introduces a state-input cross term.
        q = q.astype(float)
        q[-1, -1] += voltage_change_weight
        cross = np.zeros((5, 1))
        cross[-1, 0] = -voltage_change_weight
    riccati = solve_discrete_are(augmented, input_column, q, r, s=cross)
    feedback = input_column.T @ riccati @ augmented
    if cross is not None:
        feedback += cross.T
    k = np.linalg.solve(r + input_column.T @ riccati @ input_column, feedback)[0]

    y, v = [0, 2], [1, 3]
    ayy, ayv = ap[np.ix_(y, y)], ap[np.ix_(y, v)]
    avy, avv = ap[np.ix_(v, y)], ap[np.ix_(v, v)]
    poles = np.exp(-period_us / 1e6 * np.array(observer_decay))
    j = place_poles(avv.T, ayv.T, poles).gain_matrix.T
    f = avv - j @ ayv
    g = avy - j @ ayy + f @ j
    obs_old = b_old[v] - j @ b_old[y]
    obs_new = b_new[v] - j @ b_new[y]
    request = np.r_[-k[v], -k[-1], 0, -k[y] - k[v] @ j]
    observer = np.column_stack((f, obs_old, np.zeros(2), g)) + obs_new @ request[None, :]
    joint = np.vstack((observer, request, np.zeros(6), request))
    matrix_q16 = np.rint(joint * 2**16).astype(int)
    aq, bq = matrix_q16[:4, :4] / 2**16, matrix_q16[:4, 4:] / 2**16
    cq, dq = matrix_q16[4:, :4] / 2**16, matrix_q16[4:, 4:] / 2**16
    old_voltage = np.zeros((1, 4))
    old_voltage[0, 2] = 1
    transition = np.block([[ap + b_new @ dq @ cp, b_new @ cq + b_old @ old_voltage],
                           [bq @ cp, aq]])
    return {
        "apply_delay_us": delay_us,
        "lqr_q_diagonal": list(lqr_q), "lqr_r": lqr_r, "observer_decay_per_second": list(observer_decay),
        "angle_sample_interval_us": 150, "angle_average_count": 10,
        "supply_sample_interval_us": 1000, "supply_average_count": 8,
        "matrix_q16": matrix_q16.tolist(),
        "prearm_predict_q16": np.rint(ap * 2**16).astype(int).tolist(),
        "observer_j_q16": np.rint(j * 2**16).astype(int).tolist(),
        "drive_correction_q30": np.rint(np.r_[obs_new[:, 0], 1, 0] * 2**30).astype(int).tolist(),
        "observer_poles": poles.tolist(),
        "quantized_closed_loop_radius": float(max(abs(np.linalg.eigvals(transition)))),
        **({"voltage_change_weight": voltage_change_weight} if voltage_change_weight else {}),
    }
