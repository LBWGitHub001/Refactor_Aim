#!/usr/bin/env python3
"""Two-stage camera-IMU delay & EKF/IMM R calibration:
Stage 1: Stationary target locked coarse calibration (reuses `calibrate_imu_delay_and_r.py`).
Stage 2: Dynamic closed-loop stationary-spin (跟头小陀螺) fine calibration using a
         multi-plate rigid-body kinematic model with analytical Jacobian & Huber IRLS.

Usage examples:
  # Explicit two-stage run
  python3 scripts/calibrate_spin_delay_and_r.py \\
      --coarse logs/static_wave.rlog \\
      --fine logs/spin_track.rlog \\
      --plot /tmp/spin_calib_diag.png --json /tmp/spin_calib_report.json

  # Auto-classify mixed logs (static vs stationary-spin)
  python3 scripts/calibrate_spin_delay_and_r.py logs/a.rlog logs/b.rlog

  # Interactive menu
  python3 scripts/calibrate_spin_delay_and_r.py -i
"""

import argparse
from datetime import datetime
import json
import math
import os
import re
import sys
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

import calibrate_imu_delay_and_r as cal  # noqa: E402

TWO_PI = 2.0 * math.pi
DIST_ANCHOR_SCALE = 0.05  # Soft radial scale weight (50 mrad per 1 m) on near-facing plates


def oblique_dist_factor(abs_da_rad: np.ndarray) -> np.ndarray:
    """Matches `tasks/auto_aim/target.cpp`: clamp(1 / cos^4(|da|), 1.0, 25.0)."""
    cos_a = np.maximum(0.25, np.cos(abs_da_rad))
    return np.clip(1.0 / (cos_a ** 4), 1.0, 25.0)


def oblique_ang_factor(abs_da_rad: np.ndarray) -> np.ndarray:
    """Matches `tasks/auto_aim/target.cpp`: clamp(1 / cos^2(|da|), 1.0, 6.0)."""
    cos_a = np.maximum(0.25, np.cos(abs_da_rad))
    return np.clip(1.0 / (cos_a ** 2), 1.0, 6.0)


def wrap_rad_arr(a: np.ndarray) -> np.ndarray:
    return np.arctan2(np.sin(a), np.cos(a))


def linear_detrend_std(t: np.ndarray, y: np.ndarray) -> float:
    """Residual std after removing a linear time trend (absorbs slow IMU drift)."""
    if len(t) < 5:
        return float("inf")
    tc = t - np.mean(t)
    denom = float(np.dot(tc, tc))
    slope = float(np.dot(tc, y - np.mean(y)) / denom) if denom > 1e-9 else 0.0
    res = (y - np.mean(y)) - slope * tc
    return float(np.std(res))


def infer_armor_num(target_name: str, override: int) -> int:
    if override in (3, 4):
        return override
    if target_name in ("outpost", "base"):
        return 3
    return 4


def parse_rlog_arrays(path: str) -> Dict[str, Any]:
    raw = cal.load_rlog(path)
    frames = raw["frames"]
    if len(frames) < 20:
        return {"raw": raw, "ok": False, "reason": f"only {len(frames)} frames"}

    ts_all = np.array([fr["t"] for fr in frames], dtype=float)
    quats_all = np.array([fr["gimbal_q"] for fr in frames], dtype=float)
    gy_all = cal.unwrap_rad([fr["gimbal_ypr"][0] for fr in frames])
    gp_all = np.array([fr["gimbal_ypr"][1] for fr in frames], dtype=float)
    dt_med = max(1e-4, float(np.median(np.diff(ts_all))))
    dt_prev_all = np.r_[dt_med, np.diff(ts_all)]
    dt_next_all = np.r_[np.diff(ts_all), dt_med]
    dgy_all = np.gradient(gy_all, ts_all)
    dgp_all = np.gradient(gp_all, ts_all)
    d2gy_all = np.gradient(dgy_all, ts_all)

    return {
        "raw": raw,
        "ok": True,
        "frames": frames,
        "ts_all": ts_all,
        "t0": float(ts_all[0]),
        "quats_all": quats_all,
        "gy_all": gy_all,
        "gp_all": gp_all,
        "dt_prev_all": dt_prev_all,
        "dt_next_all": dt_next_all,
        "dgy_all": dgy_all,
        "dgp_all": dgp_all,
        "d2gy_all": d2gy_all,
    }


def _estimate_chunk_omega(frames: List[Dict[str, Any]], f_idxs: np.ndarray, ts_all: np.ndarray) -> Tuple[float, float, bool]:
    """Estimate median |omega|, signed median omega, and relative MAD."""
    w_vals = [float(frames[int(i)]["ekf_vyaw"]) for i in f_idxs if "ekf_vyaw" in frames[int(i)]]
    if len(w_vals) >= 15:
        wa = np.asarray(w_vals, dtype=float)
        med = float(np.median(wa))
        mad = float(1.4826 * np.median(np.abs(wa - med)))
        rel_mad = mad / max(1e-6, abs(med))
        return abs(med), med, True if rel_mad < 0.15 else False

    # Fallback when ekf_vyaw is absent: approximate from consecutive armor yaw changes
    uniq = np.unique(f_idxs)
    yaws = []
    ts_u = []
    for i in uniq:
        fr = frames[int(i)]
        tn = fr.get("target_name")
        for a in (fr.get("armors") or []):
            if a.get("solved") and a.get("name") == tn and a.get("ypr"):
                yaws.append(float(a["ypr"][0]))
                ts_u.append(float(ts_all[int(i)]))
                break
    if len(yaws) < 15:
        return 0.0, 0.0, False
    rates = []
    for k in range(1, len(yaws)):
        dt = ts_u[k] - ts_u[k - 1]
        if 0.002 < dt < 0.05:
            dy = cal.limit_rad(yaws[k] - yaws[k - 1])
            if abs(dy) < 0.5:
                rates.append(dy / dt)
    if len(rates) < 10:
        return 0.0, 0.0, False
    ra = np.asarray(rates, dtype=float)
    med = float(np.median(ra))
    mad = float(1.4826 * np.median(np.abs(ra - med)))
    return abs(med), med, (mad / max(1e-6, abs(med)) < 0.25)


def _check_chunk_stationary_center(
    frames: List[Dict[str, Any]],
    f_idxs: np.ndarray,
    ts_all: np.ndarray,
    max_center_std: float,
) -> Tuple[bool, float, float, float, Tuple[float, float, float]]:
    uniq = np.unique(f_idxs)
    has_ekf = sum(1 for i in uniq if "ekf_x" in frames[int(i)] and "ekf_y" in frames[int(i)]) >= 15
    if not has_ekf:
        return True, 0.0, 0.0, 0.0, (0.0, 0.0, 0.0)
    ti = np.array([ts_all[int(i)] for i in uniq if "ekf_x" in frames[int(i)]], dtype=float)
    cx = np.array([float(frames[int(i)]["ekf_x"]) for i in uniq if "ekf_x" in frames[int(i)]], dtype=float)
    cy = np.array([float(frames[int(i)]["ekf_y"]) for i in uniq if "ekf_x" in frames[int(i)]], dtype=float)
    cz = np.array([float(frames[int(i)].get("ekf_z", 0.0)) for i in uniq if "ekf_x" in frames[int(i)]], dtype=float)
    sx = linear_detrend_std(ti, cx)
    sy = linear_detrend_std(ti, cy)
    sz = linear_detrend_std(ti, cz)
    ok = (sx <= max_center_std) and (sy <= max_center_std) and (sz <= 0.05)
    return ok, sx, sy, sz, (float(np.median(cx)), float(np.median(cy)), float(np.median(cz)))


def find_stationary_spin_chunks(
    parsed: Dict[str, Any],
    chunk_sec: float = 8.0,
    min_spin_rad_s: float = 2.5,
    max_center_std: float = 0.08,
    armor_num_override: int = 0,
    t_min: Optional[float] = None,
    t_max: Optional[float] = None,
) -> Tuple[List[Dict[str, Any]], Dict[str, int]]:
    """Extract contiguous stationary-spin chunks with all solved armors matching target_name."""
    frames = parsed["frames"]
    ts_all = parsed["ts_all"]
    t0 = parsed["t0"]

    # Collect per-observation records grouped into raw runs (break on gap > 0.5 s or target_name change)
    raw_runs: List[List[Tuple[int, np.ndarray, float, str]]] = []
    cur_run: List[Tuple[int, np.ndarray, float, str]] = []
    prev_t: Optional[float] = None
    prev_name: Optional[str] = None

    for i, fr in enumerate(frames):
        if fr.get("state") != "tracking":
            continue
        tr = float(ts_all[i] - t0)
        if t_min is not None and tr < t_min:
            continue
        if t_max is not None and tr > t_max:
            continue
        tname = str(fr.get("target_name") or "")
        matched = []
        for a in (fr.get("armors") or []):
            if not a.get("solved") or "xyz_gimbal" not in a:
                continue
            if tname and a.get("name") != tname:
                continue
            ypr = a.get("ypr")
            yaw_raw = float(ypr[0]) if (ypr and len(ypr) > 0) else 0.0
            matched.append((i, np.asarray(a["xyz_gimbal"], dtype=float), yaw_raw, tname))
        if not matched:
            continue
        cur_t = float(ts_all[i])
        if cur_run and ((cur_t - (prev_t or cur_t) > 0.5) or (tname != prev_name)):
            raw_runs.append(cur_run)
            cur_run = []
        cur_run.extend(matched)
        prev_t = cur_t
        prev_name = tname
    if cur_run:
        raw_runs.append(cur_run)

    # Split raw runs into chunks of <= chunk_sec
    cand_chunks: List[List[Tuple[int, np.ndarray, float, str]]] = []
    for run in raw_runs:
        if not run:
            continue
        start_idx = 0
        t_start = float(ts_all[run[0][0]])
        for pos, item in enumerate(run):
            if float(ts_all[item[0]]) - t_start > chunk_sec:
                if pos > start_idx:
                    cand_chunks.append(run[start_idx:pos])
                start_idx = pos
                t_start = float(ts_all[item[0]])
        if start_idx < len(run):
            cand_chunks.append(run[start_idx:])

    stats = {
        "candidates": len(cand_chunks),
        "rejected_short": 0,
        "rejected_low_spin": 0,
        "rejected_unstable_spin": 0,
        "rejected_moving_center": 0,
    }
    accepted: List[Dict[str, Any]] = []

    for ch in cand_chunks:
        f_idxs = np.array([x[0] for x in ch], dtype=int)
        t_obs = ts_all[f_idxs]
        dur = float(t_obs[-1] - t_obs[0])
        if len(ch) < 60 or dur < 3.0:
            stats["rejected_short"] += 1
            continue

        abs_w, med_w, w_stable = _estimate_chunk_omega(frames, f_idxs, ts_all)
        if abs_w < min_spin_rad_s:
            stats["rejected_low_spin"] += 1
            continue
        if not w_stable:
            stats["rejected_unstable_spin"] += 1
            continue

        ctr_ok, sx, sy, sz, ctr_med = _check_chunk_stationary_center(
            frames, f_idxs, ts_all, max_center_std=max_center_std
        )
        if not ctr_ok:
            stats["rejected_moving_center"] += 1
            continue

        tname = ch[0][3]
        n_plates = infer_armor_num(tname, armor_num_override)
        t_mean = float(np.mean(t_obs))
        tc = t_obs - t_mean

        # Build initial parameter vector: [cx, cy, cz, vcx, vcy, th0, w, alpha, c_gy, r_0..r_{N-1}, h_1..h_{N-1}]
        uniq = np.unique(f_idxs)
        mid_i = int(uniq[len(uniq) // 2])
        if "ekf_x" in frames[mid_i]:
            cx0, cy0, cz0 = ctr_med
            th0_init = float(frames[mid_i].get("ekf_yaw", 0.0)) - med_w * float(ts_all[mid_i] - t_mean)
            r_init_vals = [float(frames[mid_i].get(f"ekf_r{k}", 0.25)) for k in range(n_plates)]
            r_init_vals = [float(np.clip(v, 0.14, 0.40)) for v in r_init_vals]
            h_init_vals = [float(np.clip(float(frames[mid_i].get(f"ekf_h{k}", 0.0)), -0.20, 0.20)) for k in range(1, n_plates)]
        else:
            cx0, cy0, cz0 = 4.0, 0.0, 0.0
            th0_init = 0.0
            r_init_vals = [0.25] * n_plates
            h_init_vals = [0.0] * (n_plates - 1)

        p0 = np.array(
            [cx0, cy0, cz0, 0.0, 0.0, th0_init, med_w, 0.0, 0.0] + r_init_vals + h_init_vals,
            dtype=float,
        )
        xyz_g = np.array([x[1] for x in ch], dtype=float)
        wa_raw = np.array([x[2] for x in ch], dtype=float)

        # Compute observation gimbal speed / acceleration flags
        gy_obs = parsed["gy_all"][f_idxs]
        gy_mean = float(np.mean(gy_obs))
        gy_c = gy_obs - gy_mean
        dgy_obs = parsed["dgy_all"][f_idxs]
        d2gy_obs = parsed["d2gy_all"][f_idxs]
        dgp_obs = parsed["dgp_all"][f_idxs]
        no_gap = (parsed["dt_prev_all"][f_idxs] < 0.035) & (parsed["dt_next_all"][f_idxs] < 0.035)

        accepted.append(
            {
                "target_name": tname,
                "armor_num": n_plates,
                "t_rel_start": float(t_obs[0] - t0),
                "t_rel_end": float(t_obs[-1] - t0),
                "duration_s": dur,
                "n_obs": int(len(ch)),
                "n_frames": int(len(uniq)),
                "omega_med": med_w,
                "cx_std": sx,
                "cy_std": sy,
                "cz_std": sz,
                "f_idxs": f_idxs,
                "t_obs": t_obs,
                "tc": tc,
                "xyz_g": xyz_g,
                "wa_raw": wa_raw,
                "gy_obs": gy_obs,
                "gy_c": gy_c,
                "dgy_obs": dgy_obs,
                "dgp_obs": dgp_obs,
                "d2gy_obs": d2gy_obs,
                "no_gap": no_gap,
                "p_init": p0,
            }
        )

    return accepted, stats


def _transform_chunk_obs(parsed: Dict[str, Any], chunk: Dict[str, Any], dtau_ms: float) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    ts_all = parsed["ts_all"]
    quats_all = parsed["quats_all"]
    t_query = chunk["t_obs"] - dtau_ms * 1e-3
    qs = cal.interp_quats(ts_all, quats_all, t_query)
    # Vectorized quaternion-to-rotation transform for all obs in chunk
    w = qs[:, 0]
    x = qs[:, 1]
    y = qs[:, 2]
    z = qs[:, 3]
    vg = chunk["xyz_g"]
    # v' = v + 2*w*(q_vec x v) + 2*(q_vec x (q_vec x v))
    qv = qs[:, 1:4]
    t_vec = 2.0 * np.cross(qv, vg)
    xyz_w = vg + w[:, None] * t_vec + np.cross(qv, t_vec)

    wy = np.arctan2(xyz_w[:, 1], xyz_w[:, 0])
    rxy = np.hypot(xyz_w[:, 0], xyz_w[:, 1])
    wp = np.arctan2(xyz_w[:, 2], np.maximum(rxy, 1e-6))
    wd = np.sqrt(np.sum(xyz_w * xyz_w, axis=1))

    gy_del = cal.interp_scalar(ts_all, parsed["gy_all"], t_query)
    wa = chunk["wa_raw"] + (gy_del - chunk["gy_obs"])
    return wy, wp, wd, wa


def _assign_plates(
    pvec: np.ndarray,
    tc: np.ndarray,
    gy_c: np.ndarray,
    wy: np.ndarray,
    wp: np.ndarray,
    n_plates: int,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Assign each observation to the best front-facing armor plate id."""
    cx, cy, cz, vcx, vcy, th0, w, alpha, c_gy = pvec[:9]
    rs = pvec[9 : 9 + n_plates]
    hs = np.concatenate([[0.0], pvec[9 + n_plates :]])
    m = len(tc)
    best_cost = np.full(m, 1e18, dtype=float)
    best_k = np.zeros(m, dtype=int)
    best_ry = np.zeros(m, dtype=float)
    best_rp = np.zeros(m, dtype=float)
    best_da = np.zeros(m, dtype=float)

    base_ang = th0 + w * tc + 0.5 * alpha * tc * tc
    for k in range(n_plates):
        ang = base_ang + k * (TWO_PI / n_plates)
        px = (cx + vcx * tc) - rs[k] * np.cos(ang)
        py = (cy + vcy * tc) - rs[k] * np.sin(ang)
        pz = cz + hs[k]
        pyaw0 = np.arctan2(py, px)
        pyaw = pyaw0 + c_gy * gy_c
        ppit = np.arctan2(pz, np.maximum(np.hypot(px, py), 1e-6))
        ry = wrap_rad_arr(wy - pyaw)
        rp = wp - ppit
        da = wrap_rad_arr(ang - pyaw0)
        cost = ry * ry + rp * rp + np.where(np.cos(da) > -0.05, 0.0, 10.0)
        better = cost < best_cost
        best_cost = np.where(better, cost, best_cost)
        best_k = np.where(better, k, best_k)
        best_ry = np.where(better, ry, best_ry)
        best_rp = np.where(better, rp, best_rp)
        best_da = np.where(better, da, best_da)
    return best_k, best_ry, best_rp, best_da, best_cost


def fit_spin_chunk(
    chunk: Dict[str, Any],
    wy: np.ndarray,
    wp: np.ndarray,
    wd: np.ndarray,
    wa: np.ndarray,
    p_init: Optional[np.ndarray] = None,
    n_iter: int = 8,
) -> Dict[str, Any]:
    """Fit multi-plate rigid-body model with vectorized analytical Jacobian & Huber IRLS."""
    tc = chunk["tc"]
    gy_c = chunk["gy_c"]
    n_plates = int(chunk["armor_num"])
    m = len(tc)
    n_params = 9 + 2 * n_plates - 1

    pvec = (p_init if p_init is not None else chunk["p_init"]).astype(float).copy()
    plate_offsets = np.arange(n_plates, dtype=float) * (TWO_PI / n_plates)
    half_t2 = 0.5 * tc * tc

    # Mild Tikhonov regularization for numerical conditioning (keeps c_gy / alpha / vcx,vcy sane)
    prior_diag = np.full(n_params, 1e-3, dtype=float)
    prior_diag[3:5] = 1e-2   # vcx, vcy
    prior_diag[7] = 1e-2     # alpha
    prior_diag[8] = 0.5      # c_gy
    prior_diag[9 + n_plates :] = 1e-2  # h_1..h_{N-1}
    p_prior_ref = np.zeros(n_params, dtype=float)
    p_prior_ref[9 : 9 + n_plates] = pvec[9 : 9 + n_plates]

    row_arange = np.arange(m, dtype=int)
    max_da_anchor = math.radians(20.0)

    for it in range(n_iter):
        bk, _, _, da_cur, _ = _assign_plates(pvec, tc, gy_c, wy, wp, n_plates)
        cx, cy, cz, vcx, vcy, th0, w, alpha, c_gy = pvec[:9]
        rs = pvec[9 : 9 + n_plates]
        hs = np.concatenate([[0.0], pvec[9 + n_plates :]])

        rk = rs[bk]
        hk = hs[bk]
        ang = th0 + w * tc + alpha * half_t2 + plate_offsets[bk]
        ca = np.cos(ang)
        sa = np.sin(ang)

        px = (cx + vcx * tc) - rk * ca
        py = (cy + vcy * tc) - rk * sa
        pz = cz + hk
        rho2 = np.maximum(px * px + py * py, 1e-8)
        rho = np.sqrt(rho2)
        d2 = np.maximum(rho2 + pz * pz, 1e-8)
        dist = np.sqrt(d2)

        pyaw = np.arctan2(py, px) + c_gy * gy_c
        ppit = np.arctan2(pz, rho)

        ry = wrap_rad_arr(wy - pyaw)
        rp = wp - ppit
        rd_raw = wd - dist
        rd = DIST_ANCHOR_SCALE * rd_raw

        # Huber weights on bearings; distance anchor ONLY on near-facing plates (|da| < 20 deg)
        mad_y = max(2e-4, float(1.4826 * np.median(np.abs(ry))))
        wy_w = np.where(np.abs(ry) <= 2.5 * mad_y, 1.0, np.sqrt(2.5 * mad_y / np.maximum(np.abs(ry), 1e-12)))
        mad_p = max(2e-4, float(1.4826 * np.median(np.abs(rp))))
        wp_w = np.where(np.abs(rp) <= 2.5 * mad_p, 1.0, np.sqrt(2.5 * mad_p / np.maximum(np.abs(rp), 1e-12)))
        near_m = np.abs(da_cur) < max_da_anchor
        wd_w = np.where(near_m, 1.0, 0.0)
        if int(np.sum(near_m)) < 15:
            wd_w[:] = 0.25

        # Analytical Jacobian J = d(residual) / d(pvec) = -d(pred) / d(pvec)
        J = np.zeros((3 * m, n_params), dtype=float)

        # Common partials of (pyaw, ppit, dist) w.r.t. (px, py, pz, ang, r_k)
        # ry block [0:m]
        dry_dpx = py / rho2
        dry_dpy = -px / rho2
        dry_dang = -rk * (py * sa - px * ca) / rho2
        dry_drk = -(py * ca - px * sa) / rho2

        J[0:m, 0] = dry_dpx
        J[0:m, 1] = dry_dpy
        J[0:m, 3] = dry_dpx * tc
        J[0:m, 4] = dry_dpy * tc
        J[0:m, 5] = dry_dang
        J[0:m, 6] = dry_dang * tc
        J[0:m, 7] = dry_dang * half_t2
        J[0:m, 8] = -gy_c
        J[row_arange, 9 + bk] = dry_drk

        # rp block [m:2m]
        inv_d2_rho = 1.0 / (d2 * rho)
        drp_dpx = px * pz * inv_d2_rho
        drp_dpy = py * pz * inv_d2_rho
        drp_dpz = -rho / d2
        drp_dang = pz * (px * rk * sa - py * rk * ca) * inv_d2_rho
        drp_drk = pz * (-px * ca - py * sa) * inv_d2_rho

        J[m : 2 * m, 0] = drp_dpx
        J[m : 2 * m, 1] = drp_dpy
        J[m : 2 * m, 2] = drp_dpz
        J[m : 2 * m, 3] = drp_dpx * tc
        J[m : 2 * m, 4] = drp_dpy * tc
        J[m : 2 * m, 5] = drp_dang
        J[m : 2 * m, 6] = drp_dang * tc
        J[m : 2 * m, 7] = drp_dang * half_t2
        J[m + row_arange, 9 + bk] = drp_drk
        nz_h = bk > 0
        if np.any(nz_h):
            J[m + row_arange[nz_h], 9 + n_plates + bk[nz_h] - 1] = drp_dpz[nz_h]

        # rd block [2m:3m]
        s_inv_d = -DIST_ANCHOR_SCALE / dist
        drd_dpx = s_inv_d * px
        drd_dpy = s_inv_d * py
        drd_dpz = s_inv_d * pz
        drd_dang = s_inv_d * rk * (px * sa - py * ca)
        drd_drk = s_inv_d * (-px * ca - py * sa)

        J[2 * m : 3 * m, 0] = drd_dpx
        J[2 * m : 3 * m, 1] = drd_dpy
        J[2 * m : 3 * m, 2] = drd_dpz
        J[2 * m : 3 * m, 3] = drd_dpx * tc
        J[2 * m : 3 * m, 4] = drd_dpy * tc
        J[2 * m : 3 * m, 5] = drd_dang
        J[2 * m : 3 * m, 6] = drd_dang * tc
        J[2 * m : 3 * m, 7] = drd_dang * half_t2
        J[2 * m + row_arange, 9 + bk] = drd_drk
        if np.any(nz_h):
            J[2 * m + row_arange[nz_h], 9 + n_plates + bk[nz_h] - 1] = drd_dpz[nz_h]

        w_all = np.concatenate([wy_w, wp_w, wd_w])
        r_all = np.concatenate([ry, rp, rd])
        Jw = J * w_all[:, None]
        rw = r_all * w_all

        H = Jw.T @ Jw + np.diag(prior_diag)
        g = Jw.T @ rw + prior_diag * (pvec - p_prior_ref)
        try:
            step = -np.linalg.solve(H, g)
        except np.linalg.LinAlgError:
            break

        # Backtracking line step capped for physical stability
        step_norm = float(np.linalg.norm(step))
        if step_norm > 0.5:
            step *= 0.5 / step_norm
        pvec = pvec + step
        pvec[8] = float(np.clip(pvec[8], -0.15, 0.15))
        pvec[9 : 9 + n_plates] = np.clip(pvec[9 : 9 + n_plates], 0.12, 0.45)
        pvec[9 + n_plates :] = np.clip(pvec[9 + n_plates :], -0.25, 0.25)

        if step_norm < 1e-6 and it >= 2:
            break

    # Final residual evaluation
    bk, ry, rp, da, _ = _assign_plates(pvec, tc, gy_c, wy, wp, n_plates)
    cx, cy, cz, vcx, vcy, th0, w, alpha, c_gy = pvec[:9]
    rs = pvec[9 : 9 + n_plates]
    hs = np.concatenate([[0.0], pvec[9 + n_plates :]])
    ang = th0 + w * tc + alpha * half_t2 + plate_offsets[bk]
    px = (cx + vcx * tc) - rs[bk] * np.cos(ang)
    py = (cy + vcy * tc) - rs[bk] * np.sin(ang)
    pz = cz + hs[bk]
    dist_pred = np.sqrt(px * px + py * py + pz * pz)
    rd_m = wd - dist_pred
    ra_rad = wrap_rad_arr(wa - ang)

    return {
        "pvec": pvec,
        "bk": bk,
        "ry": ry,
        "rp": rp,
        "rd": rd_m,
        "ra": ra_rad,
        "da": da,
        "dist_pred": dist_pred,
    }


def _balanced_huber_loss(ry_pool: np.ndarray, dgy_pool: np.ndarray) -> float:
    pos_m = dgy_pool > 0.0
    neg_m = dgy_pool < 0.0
    if int(np.sum(pos_m)) >= 15 and int(np.sum(neg_m)) >= 15:
        return 0.5 * (
            cal.huber_loss(ry_pool[pos_m], k_sigma=3.0)
            + cal.huber_loss(ry_pool[neg_m], k_sigma=3.0)
        )
    return cal.huber_loss(ry_pool, k_sigma=3.0)


def calibrate_spin_delay(
    parsed: Dict[str, Any],
    chunks: List[Dict[str, Any]],
    coarse_shift_ms: float,
    search_range_ms: float,
    min_yaw_vel_deg: float,
    max_yaw_vel_deg: float,
    max_yaw_acc_deg: float,
) -> Dict[str, Any]:
    """Coarse-to-fine delta_tau sweep across stationary-spin chunks."""
    if not chunks:
        return {"ok": False, "reason": "no valid stationary-spin chunks", "quality": "LOW", "n_active": 0}

    # Select active gimbal-tracking frames across chunks with sweet-spot -> relaxed fallback
    dgy_all_c = np.concatenate([c["dgy_obs"] for c in chunks])
    d2gy_all_c = np.concatenate([c["d2gy_obs"] for c in chunks])
    nogap_all_c = np.concatenate([c["no_gap"] for c in chunks])

    def build_masks(v_lo: float, v_hi: float, a_hi: float) -> List[np.ndarray]:
        return [
            c["no_gap"]
            & (np.abs(c["dgy_obs"]) >= math.radians(v_lo))
            & (np.abs(c["dgy_obs"]) <= math.radians(v_hi))
            & (np.abs(c["d2gy_obs"]) <= math.radians(a_hi))
            for c in chunks
        ]

    gate_tier = f"sweet({min_yaw_vel_deg:.0f}..{max_yaw_vel_deg:.0f}deg/s,|a|<={max_yaw_acc_deg:.0f})"
    masks = build_masks(min_yaw_vel_deg, max_yaw_vel_deg, max_yaw_acc_deg)
    n_active = sum(int(np.sum(m)) for m in masks)

    if n_active < 60:
        masks = build_masks(min(10.0, min_yaw_vel_deg), max(150.0, max_yaw_vel_deg), max(1800.0, max_yaw_acc_deg))
        gate_tier = "relaxed(10..150deg/s,|a|<=1800)"
        n_active = sum(int(np.sum(m)) for m in masks)
    if n_active < 30:
        masks = [c["no_gap"] & (np.abs(c["dgy_obs"]) >= math.radians(min(10.0, min_yaw_vel_deg))) for c in chunks]
        gate_tier = "fallback(>=10deg/s)"
        n_active = sum(int(np.sum(m)) for m in masks)

    if n_active < 30:
        dgy_p95 = float(np.degrees(np.percentile(np.abs(dgy_all_c[nogap_all_c]), 95.0))) if np.any(nogap_all_c) else 0.0
        return {
            "ok": False,
            "reason": f"stationary gimbal (only {n_active} active obs >=10deg/s, p95={dgy_p95:.1f}deg/s)",
            "quality": "LOW",
            "n_active": int(n_active),
        }

    # Filter active chunks (must have enough active obs to contribute cleanly)
    active_pairs = [(c, m) for c, m in zip(chunks, masks) if int(np.sum(m)) >= 15]
    if not active_pairs:
        active_pairs = [(c, m) for c, m in zip(chunks, masks) if int(np.sum(m)) > 0]

    warm_params: List[Optional[np.ndarray]] = [c["p_init"].copy() for c, _ in active_pairs]

    def eval_delta(dtau_ms: float, update_warm: bool = True) -> Dict[str, Any]:
        ry_act_list = []
        dgy_act_list = []
        ry_all_list = []
        per_chunk_ry: List[np.ndarray] = []
        per_chunk_dgy: List[np.ndarray] = []
        for idx, (c, m) in enumerate(active_pairs):
            wy, wp, wd, wa = _transform_chunk_obs(parsed, c, dtau_ms)
            fit = fit_spin_chunk(
                c, wy, wp, wd, wa, p_init=warm_params[idx], n_iter=(6 if update_warm else 8)
            )
            if update_warm:
                warm_params[idx] = fit["pvec"].copy()
            ry_all_list.append(fit["ry"])
            ry_act_list.append(fit["ry"][m])
            dgy_act_list.append(c["dgy_obs"][m])
            per_chunk_ry.append(fit["ry"][m])
            per_chunk_dgy.append(c["dgy_obs"][m])
        ry_act = np.concatenate(ry_act_list)
        dgy_act = np.concatenate(dgy_act_list)
        ry_all = np.concatenate(ry_all_list)
        loss_val = _balanced_huber_loss(ry_act, dgy_act)
        st_act = cal.robust_stats(ry_act)
        st_all = cal.robust_stats(ry_all)
        corr = float(np.corrcoef(ry_act, dgy_act)[0, 1]) if (len(ry_act) > 5 and np.std(ry_act) > 1e-9 and np.std(dgy_act) > 1e-9) else 0.0
        return {
            "dtau_ms": float(dtau_ms),
            "loss": float(loss_val),
            "t98_mrad": st_act["t98"] * 1e3,
            "mad_mrad": st_act["mad"] * 1e3,
            "rms_mrad": st_act["rms"] * 1e3,
            "t98_all_mrad": st_all["t98"] * 1e3,
            "corr": corr,
            "res_rad": ry_act,
            "dgy_rad": dgy_act,
            "per_chunk_ry": per_chunk_ry,
            "per_chunk_dgy": per_chunk_dgy,
        }

    lo_bound = coarse_shift_ms - search_range_ms
    hi_bound = coarse_shift_ms + search_range_ms
    coarse_grid = np.linspace(lo_bound, hi_bound, int(round((hi_bound - lo_bound) / 0.5)) + 1)
    coarse_evals = [eval_delta(float(d), update_warm=True) for d in coarse_grid]
    best_c = min(coarse_evals, key=lambda e: e["loss"])

    # Fine sweep (+/- 1.0 ms around coarse best, 0.1 ms step)
    f_lo = max(lo_bound, best_c["dtau_ms"] - 1.0)
    f_hi = min(hi_bound, best_c["dtau_ms"] + 1.0)
    fine_grid = np.linspace(f_lo, f_hi, int(round((f_hi - f_lo) / 0.1)) + 1)
    fine_evals = [eval_delta(float(d), update_warm=True) for d in fine_grid]
    best_i = int(np.argmin([e["loss"] for e in fine_evals]))
    best_f = fine_evals[best_i]

    best_delta = best_f["dtau_ms"]
    if 0 < best_i < len(fine_evals) - 1:
        y1 = fine_evals[best_i - 1]["loss"]
        y2 = fine_evals[best_i]["loss"]
        y3 = fine_evals[best_i + 1]["loss"]
        denom = 2.0 * (y1 - 2.0 * y2 + y3)
        if denom > 1e-18:
            step = fine_grid[1] - fine_grid[0]
            shift = np.clip((y1 - y3) / denom, -0.5, 0.5) * step
            best_delta = float(best_f["dtau_ms"] + shift)

    eval_zero = eval_delta(0.0, update_warm=False)
    eval_best = eval_delta(best_delta, update_warm=False)

    min_loss = float(eval_best["loss"])
    basin_pts = [e["dtau_ms"] for e in coarse_evals if e["loss"] <= 1.10 * min_loss]
    basin_w10_ms = float(max(basin_pts) - min(basin_pts)) if basin_pts else float(2.0 * search_range_ms)
    rms_dgy = float(np.sqrt(np.mean(eval_best["dgy_rad"] ** 2)))
    sigma_y_rad = float(eval_best["mad_mrad"] * 1e-3)
    n_eff = max(1.0, len(eval_best["res_rad"]) / 3.0)
    se_ms = float((sigma_y_rad / max(1e-6, math.sqrt(n_eff) * rms_dgy)) * 1e3)
    pos_vel_frac = float(np.mean(eval_best["dgy_rad"] > 0.0))

    # Per-chunk residual-slope timing shift around best_delta
    chunk_deltas: List[float] = []
    for ry_c, dgy_c in zip(eval_best["per_chunk_ry"], eval_best["per_chunk_dgy"]):
        if len(ry_c) >= 30 and float(np.std(dgy_c)) > 0.15:
            A_c = np.column_stack([np.ones(len(ry_c)), dgy_c])
            b_c, _ = cal.huber_irls_fit(A_c, ry_c, n_iter=3, k_sigma=2.5)
            # d(ry)/d(dgy) = -delta_tau_err => local shift = best_delta - b_c[1]*1000
            chunk_deltas.append(float(best_delta - b_c[1] * 1e3))
    chunk_std_ms = float(np.std(chunk_deltas)) if len(chunk_deltas) >= 2 else 0.0

    if se_ms <= 0.30 and basin_w10_ms <= 2.5 and n_active >= 150 and 0.25 <= pos_vel_frac <= 0.75:
        quality = "HIGH"
    elif se_ms <= 0.75 and basin_w10_ms <= 5.0 and n_active >= 60 and 0.15 <= pos_vel_frac <= 0.85:
        quality = "MED"
    else:
        quality = "LOW"

    return {
        "ok": True,
        "gate_tier": gate_tier,
        "quality": quality,
        "n_active": int(n_active),
        "n_chunks": len(active_pairs),
        "best_delta_ms": float(best_delta),
        "se_ms": se_ms,
        "basin_w10_ms": basin_w10_ms,
        "pos_vel_frac": pos_vel_frac,
        "chunk_std_ms": chunk_std_ms,
        "chunk_deltas_ms": chunk_deltas,
        "before_t98_mrad": float(eval_zero["t98_mrad"]),
        "after_t98_mrad": float(eval_best["t98_mrad"]),
        "after_t98_all_mrad": float(eval_best["t98_all_mrad"]),
        "corr_before": float(eval_zero["corr"]),
        "corr_after": float(eval_best["corr"]),
        "coarse_curve": [(e["dtau_ms"], e["t98_mrad"], e["loss"]) for e in coarse_evals],
        "eval_zero": eval_zero,
        "eval_best": eval_best,
    }


def calibrate_spin_r(
    parsed: Dict[str, Any],
    chunks: List[Dict[str, Any]],
    delta_tau_ms: float,
    r_margin: float,
) -> Dict[str, Any]:
    """Estimate dynamic EKF/IMM R parameters and empirical oblique-angle error table."""
    ry_all, rp_all, rd_all, ra_all, da_all, d_all, dgy_all, dgp_all = [], [], [], [], [], [], [], []
    fit_summaries = []
    for c in chunks:
        wy, wp, wd, wa = _transform_chunk_obs(parsed, c, delta_tau_ms)
        fit = fit_spin_chunk(c, wy, wp, wd, wa, p_init=c["p_init"], n_iter=10)
        ry_all.append(fit["ry"])
        rp_all.append(fit["rp"])
        rd_all.append(fit["rd"])
        ra_all.append(fit["ra"])
        da_all.append(fit["da"])
        d_all.append(fit["dist_pred"])
        dgy_all.append(c["dgy_obs"])
        dgp_all.append(c["dgp_obs"])
        n_p = int(c["armor_num"])
        fit_summaries.append(
            {
                "t0": c["t_rel_start"],
                "t1": c["t_rel_end"],
                "n_obs": c["n_obs"],
                "w": float(fit["pvec"][6]),
                "c_gy_pct": float(fit["pvec"][8] * 100.0),
                "radii_cm": (fit["pvec"][9 : 9 + n_p] * 100.0).round(2).tolist(),
                "heights_cm": (fit["pvec"][9 + n_p :] * 100.0).round(2).tolist(),
            }
        )

    ry = np.concatenate(ry_all)
    rp = np.concatenate(rp_all)
    rd = np.concatenate(rd_all)
    ra = np.concatenate(ra_all)
    da_abs = np.abs(np.concatenate(da_all))
    dist_pred = np.maximum(0.2, np.concatenate(d_all))
    dgy = np.concatenate(dgy_all)
    dgp = np.concatenate(dgp_all)
    spd = np.hypot(dgy, dgp)

    # Bearing R on active tracking frames [10, 75] deg/s (fallback: all)
    act_m = (spd >= math.radians(10.0)) & (spd <= math.radians(75.0))
    if int(np.sum(act_m)) < 40:
        act_m = np.ones(len(ry), dtype=bool)
        ang_mode = "all-frames"
    else:
        ang_mode = "active(10..75deg/s)"

    st_y = cal.robust_stats(ry[act_m])
    st_p = cal.robust_stats(rp[act_m])
    r_yaw_t98 = st_y["t98"] ** 2
    r_pitch_t98 = st_p["t98"] ** 2

    # Optional blur_ang_k diagnostic: compare quiet (<10 deg/s) vs fast whip (>=35 deg/s)
    q_m = spd < math.radians(10.0)
    f_m = np.abs(dgy) >= math.radians(35.0)
    blur_ang_k_est = float("nan")
    if int(np.sum(q_m)) >= 30 and int(np.sum(f_m)) >= 30:
        var_q = cal.robust_stats(ry[q_m])["t98"] ** 2
        var_f = cal.robust_stats(ry[f_m])["t98"] ** 2
        w_f_rms = float(np.sqrt(np.mean(dgy[f_m] ** 2)))
        if var_f > var_q and w_f_rms > 0.2:
            blur_ang_k_est = math.sqrt(var_f - var_q) / w_f_rms

    # Normalized distance residual matching target.cpp: r_dist_base * dist_scale * oblique_dist
    dist_scale = np.maximum(1.0, (dist_pred / 1.5) ** 2)
    ob_d = oblique_dist_factor(da_abs)
    ob_a = oblique_ang_factor(da_abs)

    rd_norm = rd / np.sqrt(dist_scale * ob_d)
    near_m = da_abs < math.radians(20.0)
    rd_near_norm = (rd[near_m] / np.sqrt(dist_scale[near_m])) if int(np.sum(near_m)) >= 30 else rd_norm

    st_d_norm = cal.robust_stats(rd_norm)
    st_d_near = cal.robust_stats(rd_near_norm)
    st_d_near_raw = cal.robust_stats(rd[near_m]) if int(np.sum(near_m)) >= 30 else cal.robust_stats(rd)

    # Normalized armor yaw residual matching target.cpp: (r_angle_base + log(d+1)/200) * oblique_ang
    ra_norm = ra / np.sqrt(ob_a)
    st_a_norm = cal.robust_stats(ra_norm)
    ang_off_med = float(np.median(np.log(dist_pred + 1.0) / 200.0))
    r_dist_norm_t98 = st_d_norm["t98"] ** 2
    r_dist_near_t98 = st_d_near["t98"] ** 2
    r_ang_norm_t98 = max(0.0, st_a_norm["t98"] ** 2 - ang_off_med)

    r_yaw_rec = max(5.0e-7, r_margin * r_yaw_t98)
    gpit_ptp_deg = float(np.degrees(np.ptp(np.concatenate([parsed["gp_all"][c["f_idxs"]] for c in chunks]))))
    if gpit_ptp_deg >= 3.0:
        r_pitch_rec = max(5.0e-7, r_margin * r_pitch_t98)
        pitch_note = "measured under pitch motion"
    else:
        r_pitch_rec = max(r_margin * r_pitch_t98, 1.5 * r_yaw_rec)
        pitch_note = f"floor 1.5*r_yaw (pitch span {gpit_ptp_deg:.1f}deg < 3.0deg)"
    r_dist_rec = max(5.0e-4, r_margin * max(r_dist_norm_t98, r_dist_near_t98))
    r_ang_rec = max(2.0e-3, r_margin * r_ang_norm_t98)

    # Empirical oblique-angle bin table
    da_deg = np.degrees(da_abs)
    bins = [(0, 10), (10, 20), (20, 30), (30, 40), (40, 50), (50, 60), (60, 75)]
    oblique_table = []
    base_d_var = None
    base_a_var = None
    for lo, hi in bins:
        bm = (da_deg >= lo) & (da_deg < hi)
        cnt = int(np.sum(bm))
        if cnt < 20:
            continue
        db_cm = float(np.median(rd[bm]) * 100.0)
        ds_cm = float(cal.robust_stats(rd[bm])["t98"] * 100.0)
        dr_cm = float(math.sqrt(np.mean(rd[bm] ** 2)) * 100.0)
        ar_deg = float(math.degrees(math.sqrt(np.mean(ra[bm] ** 2))))
        if base_d_var is None:
            base_d_var = max(1e-6, dr_cm * dr_cm)
            base_a_var = max(1e-6, ar_deg * ar_deg)
        mid_rad = math.radians(0.5 * (lo + hi))
        cos_m = max(0.25, math.cos(mid_rad))
        oblique_table.append(
            {
                "lo_deg": lo,
                "hi_deg": hi,
                "n": cnt,
                "dist_bias_cm": db_cm,
                "dist_std_cm": ds_cm,
                "dist_rms_cm": dr_cm,
                "dist_var_ratio": float((dr_cm * dr_cm) / base_d_var),
                "model_cos4": float(min(25.0, max(1.0, 1.0 / (cos_m ** 4)))),
                "model_log": float(math.log(mid_rad + 1.0) + 1.0),
                "ang_rms_deg": ar_deg,
                "ang_var_ratio": float((ar_deg * ar_deg) / base_a_var),
                "model_cos2": float(min(6.0, max(1.0, 1.0 / (cos_m ** 2)))),
            }
        )

    return {
        "n_obs": int(len(ry)),
        "n_chunks": len(chunks),
        "ang_mode": ang_mode,
        "dist_med_m": float(np.median(dist_pred)),
        "blur_ang_k_est": None if math.isnan(blur_ang_k_est) else float(blur_ang_k_est),
        "measured": {
            "r_yaw_t98": r_yaw_t98,
            "sigma_yaw_mrad": st_y["t98"] * 1e3,
            "r_pitch_t98": r_pitch_t98,
            "sigma_pitch_mrad": st_p["t98"] * 1e3,
            "r_dist_norm_t98": r_dist_norm_t98,
            "r_dist_near_t98": r_dist_near_t98,
            "sigma_dist_near_cm": st_d_near_raw["t98"] * 100.0,
            "r_angle_norm_t98": r_ang_norm_t98,
            "sigma_angle_norm_deg": float(math.degrees(st_a_norm["t98"])),
        },
        "recommended": {
            "r_yaw": r_yaw_rec,
            "r_pitch": r_pitch_rec,
            "r_dist_base": r_dist_rec,
            "r_angle_base": r_ang_rec,
        },
        "pitch_note": pitch_note,
        "oblique_table": oblique_table,
        "fit_summaries": fit_summaries,
        "res_arrays": {
            "ry_mrad": ry[act_m] * 1e3,
            "rp_mrad": rp[act_m] * 1e3,
            "rd_near_cm": rd[near_m] * 100.0 if int(np.sum(near_m)) >= 20 else rd * 100.0,
            "ra_deg": np.degrees(ra),
        },
    }


def analyze_spin_file(
    path: str,
    args: argparse.Namespace,
    coarse_fixed_ms: Optional[float] = None,
    parsed: Optional[Dict[str, Any]] = None,
    chunks: Optional[List[Dict[str, Any]]] = None,
    chunk_stats: Optional[Dict[str, int]] = None,
) -> Dict[str, Any]:
    if parsed is None:
        parsed = parse_rlog_arrays(path)
    bn = os.path.basename(path)
    if not parsed["ok"]:
        return {"path": path, "name": bn, "ok": False, "reason": parsed["reason"]}

    raw = parsed["raw"]
    if chunks is None or chunk_stats is None:
        chunks, chunk_stats = find_stationary_spin_chunks(
            parsed,
            chunk_sec=args.chunk_sec,
            min_spin_rad_s=args.min_spin_rad_s,
            max_center_std=args.max_center_std,
            armor_num_override=args.armor_num,
            t_min=args.t_min,
            t_max=args.t_max,
        )
    if not chunks:
        return {
            "path": path,
            "name": bn,
            "ok": False,
            "reason": f"no valid stationary-spin chunks ({chunk_stats})",
            "chunk_stats": chunk_stats,
        }

    base_fixed_ms, offset_source, exposure_ms, exposure_source, _ = (
        cal.resolve_base_fixed_offset_ms(
            raw, getattr(args, "base_fixed_ms", None), args.exposure_ms
        )
    )

    search_range = args.search_range
    if search_range is None:
        search_range = 8.0 if coarse_fixed_ms is not None else 12.0
    coarse_shift_ms = (coarse_fixed_ms - base_fixed_ms) if coarse_fixed_ms is not None else 0.0

    delay_res = calibrate_spin_delay(
        parsed,
        chunks,
        coarse_shift_ms=coarse_shift_ms,
        search_range_ms=search_range,
        min_yaw_vel_deg=args.min_yaw_vel,
        max_yaw_vel_deg=args.max_yaw_vel,
        max_yaw_acc_deg=args.max_yaw_acc,
    )
    used_delta_ms = delay_res["best_delta_ms"] if delay_res["ok"] else coarse_shift_ms
    rec_fixed_ms = (base_fixed_ms + delay_res["best_delta_ms"]) if delay_res["ok"] else None

    r_res = calibrate_spin_r(parsed, chunks, delta_tau_ms=used_delta_ms, r_margin=args.r_margin)

    return {
        "path": path,
        "name": bn,
        "ok": True,
        "base_fixed_ms": float(base_fixed_ms),
        "offset_source": offset_source,
        "exposure_ms": float(exposure_ms) if exposure_ms is not None else None,
        "exposure_source": exposure_source,
        "recommended_fixed_ms": rec_fixed_ms,
        "chunk_stats": chunk_stats,
        "n_chunks": len(chunks),
        "total_obs": sum(c["n_obs"] for c in chunks),
        "omega_med": float(np.median([c["omega_med"] for c in chunks])),
        "delay": delay_res,
        "r": r_res,
    }


def make_spin_diagnostic_plot(
    coarse_results: List[Dict[str, Any]],
    fine_results: List[Dict[str, Any]],
    out_path: str,
) -> None:
    os.environ.setdefault("MPLCONFIGDIR", "/tmp/matplotlib")
    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError as exc:
        print(f"[WARN] matplotlib unavailable, skipping --plot ({exc})", file=sys.stderr)
        return

    valid_fine = [r for r in fine_results if r["ok"]]
    if not valid_fine:
        return

    fig, axes = plt.subplots(2, 2, figsize=(13.5, 8.8), dpi=130)
    ax_curve, ax_vel, ax_ob, ax_hist = axes.ravel()

    # 1. Delay sweep curves (Stage 1 coarse + Stage 2 fine)
    has_curve = False
    for r in coarse_results:
        if r.get("ok") and r.get("delay", {}).get("ok"):
            has_curve = True
            xs = [pt[0] + r["base_fixed_ms"] for pt in r["delay"]["coarse_curve"]]
            ys = [pt[1] for pt in r["delay"]["coarse_curve"]]
            ax_curve.plot(xs, ys, "--", alpha=0.75, lw=1.4, label=f"S1 {r['name'][:14]} ({r['recommended_fixed_ms']:.2f}ms)")
    for r in valid_fine:
        if r["delay"]["ok"]:
            has_curve = True
            xs = [pt[0] + r["base_fixed_ms"] for pt in r["delay"]["coarse_curve"]]
            ys = [pt[1] for pt in r["delay"]["coarse_curve"]]
            ax_curve.plot(
                xs, ys, "-o", markersize=2.8, lw=1.8,
                label=f"S2 {r['name'][:14]} [{r['delay']['quality']}] ({r['recommended_fixed_ms']:.2f}ms)"
            )
    ax_curve.set_title("Two-Stage Delay Sweep (imu_fixed_offset_ms)")
    ax_curve.set_xlabel("imu_fixed_offset_ms [ms]")
    ax_curve.set_ylabel("Yaw Residual t98 [mrad]")
    ax_curve.grid(True, alpha=0.3)
    if has_curve:
        ax_curve.legend(fontsize=8)
    else:
        ax_curve.text(0.5, 0.5, "No active-gimbal delay sweeps", transform=ax_curve.transAxes, ha="center", va="center")

    # 2. Bearing residual vs gimbal speed (before / after)
    q_rank = {"HIGH": 3, "MED": 2, "LOW": 1}
    rep = max(
        valid_fine,
        key=lambda r: (q_rank.get(r["delay"].get("quality", "LOW"), 0) if r["delay"]["ok"] else 0, r["delay"].get("n_active", 0)),
    )
    if rep["delay"]["ok"]:
        e0 = rep["delay"]["eval_zero"]
        eb = rep["delay"]["eval_best"]
        vx_deg = np.degrees(e0["dgy_rad"])
        ax_vel.scatter(vx_deg, e0["res_rad"] * 1e3, s=8, alpha=0.3, label=f"Before (r={e0['corr']:+.2f})")
        ax_vel.scatter(vx_deg, eb["res_rad"] * 1e3, s=8, alpha=0.45, label=f"After {rep['recommended_fixed_ms']:.2f}ms (r={eb['corr']:+.2f})")
        ax_vel.axhline(0.0, color="gray", lw=0.8, ls="--")
        ax_vel.set_title(f"Spin Yaw Residual vs Gimbal Speed ({rep['name'][:16]})")
        ax_vel.set_xlabel("Gimbal Yaw Velocity [deg/s]")
        ax_vel.set_ylabel("Rigid-Body Yaw Residual [mrad]")
        ax_vel.grid(True, alpha=0.3)
        ax_vel.legend(fontsize=8)
    else:
        ax_vel.set_title(f"Spin Yaw Residual ({rep['name'][:16]})")
        ax_vel.text(0.5, 0.5, rep["delay"].get("reason", "Skipped"), transform=ax_vel.transAxes, ha="center", va="center", fontsize=8.5)

    # 3. Empirical distance variance ratio vs |delta_angle|
    tbl = rep["r"]["oblique_table"]
    if tbl:
        angs = [0.5 * (row["lo_deg"] + row["hi_deg"]) for row in tbl]
        vr = [row["dist_var_ratio"] for row in tbl]
        c4 = [row["model_cos4"] for row in tbl]
        lg = [row["model_log"] for row in tbl]
        ax_ob.plot(angs, vr, "o-", lw=2.0, label="Measured dist var ratio")
        ax_ob.plot(angs, c4, "s--", lw=1.6, label="Model: clamp(1/cos^4(a), 1, 25)")
        ax_ob.plot(angs, lg, "^:", lw=1.4, label="Old: log(|a|+1)+1")
        ax_ob.set_title("Oblique-Angle Distance Variance Ratio")
        ax_ob.set_xlabel("|delta_angle| [deg]")
        ax_ob.set_ylabel("Variance Ratio vs [0,10) deg")
        ax_ob.grid(True, alpha=0.3)
        ax_ob.legend(fontsize=8)
    else:
        ax_ob.text(0.5, 0.5, "Insufficient angle bins", transform=ax_ob.transAxes, ha="center", va="center")

    # 4. Residual histograms (bearing + near-facing distance)
    ra = rep["r"]["res_arrays"]
    ax_hist.hist(ra["ry_mrad"], bins=40, alpha=0.65, label="yaw [mrad]", color="#059669")
    ax_hist.hist(ra["rp_mrad"], bins=40, alpha=0.65, label="pitch [mrad]", color="#d97706")
    ax_hist.set_title(f"Dynamic Bearing Residual Dist. (near dist σ={rep['r']['measured']['sigma_dist_near_cm']:.1f}cm)")
    ax_hist.set_xlabel("Residual [mrad]")
    ax_hist.set_ylabel("Count")
    ax_hist.grid(True, alpha=0.3)
    ax_hist.legend(fontsize=8)

    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)
    print(f"[INFO] Diagnostic plot saved to: {out_path}")


def print_two_stage_report(
    coarse_results: List[Dict[str, Any]],
    fine_results: List[Dict[str, Any]],
    manual_coarse_fixed: Optional[float],
    r_margin: float,
) -> Dict[str, Any]:
    summary: Dict[str, Any] = {}
    coarse_fixed: Optional[float] = manual_coarse_fixed
    coarse_se: Optional[float] = None

    # ---- Stage 1 ----
    print("=" * 96)
    print("STAGE 1: 静止锁定粗标 (Stationary Target Coarse Calibration)")
    print("-" * 96)
    if coarse_results:
        c_valid = [r for r in coarse_results if r.get("ok") and r.get("stationary", True)]
        for r in coarse_results:
            if not r.get("ok"):
                print(f"  [SKIP] {r['name']}: {r.get('reason','')}")
                continue
            d = r["delay"]
            if d["ok"]:
                print(
                    f"  FILE: {r['name']} [{d['quality']}] | imu_fixed_offset_ms={r['recommended_fixed_ms']:.2f} ± {d['se_ms']:.2f} ms "
                    f"| active={d['n_active']} | yaw t98: {d['before_t98_mrad']:.2f}->{d['after_t98_mrad']:.2f} mrad"
                )
            else:
                print(f"  FILE: {r['name']} [DELAY SKIP] {d['reason']}")
        c_delays = [r for r in c_valid if r["delay"]["ok"]]
        c_hi = [r for r in c_delays if r["delay"].get("quality") in ("HIGH", "MED")]
        c_use = c_hi if c_hi else c_delays
        if c_use and manual_coarse_fixed is None:
            offs = np.array([r["recommended_fixed_ms"] for r in c_use], dtype=float)
            ses = np.array([max(0.10, float(r["delay"]["se_ms"])) for r in c_use], dtype=float)
            ws = 1.0 / (ses * ses)
            coarse_fixed = float(np.sum(offs * ws) / np.sum(ws))
            coarse_se = float(math.sqrt(1.0 / np.sum(ws)))
            print(f"  => Stage 1 coarse imu_fixed_offset_ms = {coarse_fixed:.2f} ± {coarse_se:.2f} ms (n={len(c_use)})")
    elif manual_coarse_fixed is not None:
        print(f"  => Manual coarse imu_fixed_offset_ms = {manual_coarse_fixed:.2f} ms")
    else:
        print("  (未提供静止粗标 log，Stage 2 将直接以 on-car imu_fixed_offset_ms 为中心搜索)")

    # ---- Stage 2 ----
    print("\n" + "=" * 96)
    print("STAGE 2: 动态跟头小陀螺精细标定 (Stationary-Spin Rigid-Body Fine Calibration)")
    print("-" * 96)
    fine_valid = [r for r in fine_results if r["ok"]]
    for r in fine_results:
        print(f"  FILE: {r['name']}")
        if not r["ok"]:
            print(f"    [SKIP] {r['reason']}")
            continue
        d = r["delay"]
        print(
            f"    Chunks: {r['n_chunks']} valid (obs={r['total_obs']}, omega_med={r['omega_med']:+.2f} rad/s)"
        )
        if d["ok"]:
            imp = 100.0 * (1.0 - d["after_t98_mrad"] / max(1e-9, d["before_t98_mrad"]))
            print(
                f"    [Delay] [{d['quality']}] base_fixed={r['base_fixed_ms']:.2f}ms ({r['offset_source']}) "
                f"| delta={d['best_delta_ms']:+.2f}ms => imu_fixed_offset_ms = {r['recommended_fixed_ms']:.2f} ± {d['se_ms']:.2f} ms"
            )
            print(
                f"            active={d['n_active']} [{d['gate_tier']}, {d['n_chunks']} chunks, +vel={d['pos_vel_frac']*100:.0f}%] "
                f"| basin10%={d['basin_w10_ms']:.1f}ms | chunk_std={d['chunk_std_ms']:.2f}ms"
            )
            print(
                f"            yaw t98(act): {d['before_t98_mrad']:.2f} -> {d['after_t98_mrad']:.2f} mrad ({imp:+.1f}%) "
                f"| corr(ry,dgy): {d['corr_before']:+.3f} -> {d['corr_after']:+.3f}"
            )
        else:
            print(f"    [Delay] [SKIP] {d['reason']}")

        rr = r["r"]
        m = rr["measured"]
        rec = rr["recommended"]
        blur_str = f", blur_ang_k~{rr['blur_ang_k_est']:.4f}s" if rr.get("blur_ang_k_est") is not None else ""
        print(
            f"    [R est] n_obs={rr['n_obs']} ({rr['ang_mode']}), dist_med={rr['dist_med_m']:.2f}m{blur_str}"
        )
        print(f"            r_yaw       : meas={m['r_yaw_t98']:.2e} (σ={m['sigma_yaw_mrad']:.2f}mrad) => rec={rec['r_yaw']:.2e}")
        print(f"            r_pitch     : meas={m['r_pitch_t98']:.2e} (σ={m['sigma_pitch_mrad']:.2f}mrad) => rec={rec['r_pitch']:.2e} [{rr['pitch_note']}]")
        print(f"            r_dist_base : norm={m['r_dist_norm_t98']:.2e}, near(<20°)={m['r_dist_near_t98']:.2e} (σ={m['sigma_dist_near_cm']:.1f}cm) => rec={rec['r_dist_base']:.2e}")
        print(f"            r_angle_base: norm={m['r_angle_norm_t98']:.2e} (σ={m['sigma_angle_norm_deg']:.2f}deg) => rec={rec['r_angle_base']:.2e}")

        if rr["oblique_table"]:
            print("    [Oblique-Angle Empirical Table]")
            print("      Bin(deg)    N   bias(cm)  std(cm)  rms(cm)  var_rat  1/cos^4  log+1  ang_rms  a_var  1/cos^2")
            for row in rr["oblique_table"]:
                print(
                    f"      [{row['lo_deg']:2d},{row['hi_deg']:2d})  {row['n']:4d}   {row['dist_bias_cm']:+6.1f}    {row['dist_std_cm']:5.1f}    {row['dist_rms_cm']:5.1f}    "
                    f"{row['dist_var_ratio']:5.2f}x    {row['model_cos4']:5.2f}   {row['model_log']:4.2f}   {row['ang_rms_deg']:5.2f}deg  {row['ang_var_ratio']:4.2f}x   {row['model_cos2']:4.2f}"
                )

    # ---- Fusion & Consistency ----
    print("\n" + "=" * 96)
    print(f"FUSED SUMMARY (coarse_logs={len(coarse_results)}, fine_spin_logs={len(fine_valid)}, r_margin={r_margin:.2f}):")

    fine_delays = [r for r in fine_valid if r["delay"]["ok"]]
    fine_hi = [r for r in fine_delays if r["delay"]["quality"] in ("HIGH", "MED")]
    use_fine = fine_hi if fine_hi else fine_delays

    final_fixed = None
    final_se = None
    if use_fine:
        offs = np.array([r["recommended_fixed_ms"] for r in use_fine], dtype=float)
        ses = np.array([max(0.08, float(r["delay"]["se_ms"])) for r in use_fine], dtype=float)
        ws = 1.0 / (ses * ses)
        final_fixed = float(np.sum(offs * ws) / np.sum(ws))
        final_se = float(math.sqrt(1.0 / np.sum(ws)))
        q_tags = "/".join(sorted({r["delay"]["quality"] for r in use_fine}))
        print(f"  imu_fixed_offset_ms (Stage 2 fine): {final_fixed:.2f} ± {final_se:.2f} ms (n={len(use_fine)} [{q_tags}])")
        if coarse_fixed is not None:
            diff_ms = final_fixed - coarse_fixed
            print(f"  Stage 1 vs Stage 2 consistency    : diff = {diff_ms:+.2f} ms (coarse={coarse_fixed:.2f} ms)")
            if abs(diff_ms) > 2.0:
                print("  [WARN] 粗标与细标相差 > 2.0 ms，请检查静止 log 是否有目标漂移或曝光时间差异。")
        summary["imu_fixed_offset_ms"] = round(final_fixed, 2)
        summary["imu_fixed_offset_se_ms"] = round(final_se, 2)
    elif coarse_fixed is not None:
        final_fixed = coarse_fixed
        final_se = coarse_se
        print(f"  imu_fixed_offset_ms (Stage 1 only): {final_fixed:.2f} ms (Stage 2 无有效云台跟头运动)")
        summary["imu_fixed_offset_ms"] = round(final_fixed, 2)

    r_source = fine_valid if fine_valid else [r for r in coarse_results if r.get("ok") and r.get("stationary", True)]
    if r_source:
        med_ry = float(np.median([r["r"]["recommended"]["r_yaw"] for r in r_source]))
        med_rp = float(np.median([r["r"]["recommended"]["r_pitch"] for r in r_source]))
        med_rd = float(np.median([r["r"]["recommended"]["r_dist_base"] for r in r_source]))
        med_ra = float(np.median([r["r"]["recommended"]["r_angle_base"] for r in r_source]))
        summary.update(
            {
                "r_yaw": float(f"{med_ry:.2e}"),
                "r_pitch": float(f"{med_rp:.2e}"),
                "r_dist_base": float(f"{med_rd:.2e}"),
                "r_angle_base": float(f"{med_ra:.2e}"),
            }
        )
        print("\n--- Copy-paste YAML snippet (configs/*.yaml) ---")
        print("ekf:")
        print(f"  r_yaw: {med_ry:.2e}")
        print(f"  r_pitch: {med_rp:.2e}")
        print(f"  r_dist_base: {med_rd:.2e}")
        print(f"  r_angle_base: {med_ra:.2e}")
        if "imu_fixed_offset_ms" in summary:
            print(f"\nimu_fixed_offset_ms: {summary['imu_fixed_offset_ms']:.2f}")
            print("imu_auto_half_exposure: true")
    print("=" * 96)
    return summary


def to_json_safe(obj: Any) -> Any:
    if isinstance(obj, dict):
        return {
            k: to_json_safe(v)
            for k, v in obj.items()
            if k not in ("res_rad", "dgy_rad", "res_arrays", "per_chunk_ry", "per_chunk_dgy")
        }
    if isinstance(obj, list):
        return [to_json_safe(v) for v in obj]
    if isinstance(obj, np.ndarray):
        return obj.tolist()
    if isinstance(obj, (np.floating, np.integer)):
        return obj.item()
    return obj


def _prompt_pick_rlogs(shown: List[str], prompt_text: str, allow_empty: bool = False) -> Optional[List[str]]:
    while True:
        try:
            raw = input(prompt_text).strip()
        except (KeyboardInterrupt, EOFError):
            print("\n[INFO] 已退出。")
            return None
        low = raw.lower()
        if low in ("q", "quit", "exit"):
            return None
        if raw == "":
            return [] if allow_empty else ([shown[0]] if shown else [])
        tokens = [t for t in re.split(r"[\s,]+", raw) if t]
        if tokens and all(t.isdigit() for t in tokens):
            picked = []
            bad = False
            for t in tokens:
                idx = int(t)
                if 1 <= idx <= len(shown):
                    picked.append(shown[idx - 1])
                else:
                    print(f"[提示] 编号 {idx} 超出范围（1..{len(shown)}）")
                    bad = True
                    break
            if not bad:
                return cal.collect_paths(picked)
            continue
        cand = os.path.expanduser(raw)
        if os.path.exists(cand):
            found = cal.collect_paths([cand])
            if found:
                return found
        print(f"[提示] 无效输入或路径不存在: {raw}")


def interactive_prompt(args: argparse.Namespace) -> Tuple[List[str], List[str]]:
    print("\n======== 两阶段延迟 & R 标定工具（静止粗标 -> 小陀螺跟头精标）========")
    rlogs = cal.find_rlogs_newest_first(cal.DEFAULT_LOGS_DIR)
    shown = rlogs[:15]
    if shown:
        for i, p in enumerate(shown, 1):
            rel = os.path.relpath(p, cal.DEFAULT_LOGS_DIR)
            try:
                st = os.stat(p)
                sz = st.st_size / (1024.0 * 1024.0)
                mt = datetime.fromtimestamp(st.st_mtime).strftime("%Y-%m-%d %H:%M:%S")
            except OSError:
                sz, mt = 0.0, "unknown"
            print(f"  [{i:2d}] {rel:<42s} {sz:6.2f} MB  {mt}")
    else:
        print(f"[INFO] {cal.DEFAULT_LOGS_DIR} 下无 .rlog，可直接输入文件路径。")

    coarse = _prompt_pick_rlogs(shown, "\nStage 1 静止粗标 log（编号/路径，回车跳过）: ", allow_empty=True)
    if coarse is None:
        return [], []
    if not coarse and args.coarse_fixed_ms is None:
        try:
            raw_co = input("或手动输入粗标 imu_fixed_offset_ms（回车跳过）: ").strip()
            if raw_co:
                args.coarse_fixed_ms = float(raw_co)
        except (ValueError, KeyboardInterrupt, EOFError):
            pass
    fine = _prompt_pick_rlogs(shown, "Stage 2 小陀螺跟头精标 log（编号/路径，回车退出）: ", allow_empty=True)
    if fine is None:
        return [], []
    return coarse, fine


def make_stage1_args(args: argparse.Namespace) -> argparse.Namespace:
    return argparse.Namespace(
        base_fixed_ms=args.base_fixed_ms,
        exposure_ms=args.exposure_ms,
        calib_extrinsic=False,
        config=None,
        search_range=15.0,
        min_yaw_vel=20.0,
        max_yaw_vel=80.0,
        max_yaw_acc=600.0,
        allow_moving=False,
        chunk_sec=30.0,
        t_min=None,
        t_max=None,
        r_margin=args.r_margin,
        include_temp_lost=False,
    )


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Two-stage camera-IMU delay & EKF/IMM R calibration: stationary coarse + dynamic spin fine."
    )
    parser.add_argument("inputs", nargs="*", help="Auto-classified .rlog files or directories")
    parser.add_argument("--coarse", nargs="*", default=None, help="Stage 1 stationary-target .rlog file(s)/dir(s)")
    parser.add_argument("--fine", nargs="*", default=None, help="Stage 2 stationary-spin .rlog file(s)/dir(s)")
    parser.add_argument("-i", "--interactive", action="store_true", help="Interactive terminal picker")
    parser.add_argument(
        "--coarse-fixed-ms",
        "--coarse-offset-ms",
        dest="coarse_fixed_ms",
        type=float,
        default=None,
        help="Manual Stage 1 coarse imu_fixed_offset_ms [ms] (without half-exposure)",
    )
    parser.add_argument(
        "--base-fixed-ms",
        "--base-offset-ms",
        dest="base_fixed_ms",
        type=float,
        default=None,
        help="Override auto-detected on-car imu_fixed_offset_ms [ms] (without half-exposure)",
    )
    parser.add_argument(
        "--exposure-ms",
        type=float,
        default=None,
        help="Override camera exposure time [ms] (used only for legacy logs without imu_fixed_offset_ms)",
    )
    parser.add_argument("--search-range", type=float, default=None, help="Half-width [ms] of delay sweep (default 8.0 with coarse, 12.0 without)")
    parser.add_argument("--chunk-sec", type=float, default=8.0, help="Max chunk length [s] for rigid-body fitting (default 8.0)")
    parser.add_argument("--min-spin-rad-s", type=float, default=2.5, help="Min |omega| [rad/s] to accept a spin chunk (default 2.5)")
    parser.add_argument("--max-center-std", type=float, default=0.08, help="Max detrended center std [m] for stationary-spin chunks (default 0.08)")
    parser.add_argument("--min-yaw-vel", type=float, default=15.0, help="Min |d(gyaw)/dt| [deg/s] for Stage 2 delay frames (default 15.0)")
    parser.add_argument("--max-yaw-vel", type=float, default=120.0, help="Max |d(gyaw)/dt| [deg/s] for Stage 2 delay frames (default 120.0)")
    parser.add_argument("--max-yaw-acc", type=float, default=1200.0, help="Max |d2(gyaw)/dt2| [deg/s^2] for Stage 2 delay frames (default 1200.0)")
    parser.add_argument("--armor-num", type=int, default=0, help="Force armor plate count (0=auto, 3 or 4)")
    parser.add_argument("--r-margin", type=float, default=1.8, help="Safety multiplier for recommended R (default 1.8)")
    parser.add_argument("--t-min", type=float, default=None, help="Optional relative start time [s] for Stage 2")
    parser.add_argument("--t-max", type=float, default=None, help="Optional relative end time [s] for Stage 2")
    parser.add_argument("--plot", type=str, default=None, help="Output PNG path for 4-panel diagnostic plot")
    parser.add_argument("--json", type=str, default=None, help="Output JSON path for structured results")
    args = parser.parse_args()

    coarse_paths: List[str] = []
    fine_paths: List[str] = []
    auto_paths: List[str] = []

    if args.interactive or (not args.inputs and args.coarse is None and args.fine is None and sys.stdin.isatty()):
        coarse_paths, fine_paths = interactive_prompt(args)
        if not coarse_paths and not fine_paths:
            return 0
    else:
        if args.coarse:
            coarse_paths = cal.collect_paths(args.coarse)
        if args.fine:
            fine_paths = cal.collect_paths(args.fine)
        if args.inputs:
            auto_paths = cal.collect_paths(args.inputs)

    s1_args = make_stage1_args(args)
    coarse_results: List[Dict[str, Any]] = []
    fine_queue: List[Tuple[str, Optional[Dict[str, Any]], Optional[List[Dict[str, Any]]], Optional[Dict[str, int]]]] = []

    # Explicit Stage 1 coarse logs
    for p in coarse_paths:
        try:
            coarse_results.append(cal.analyze_file(p, s1_args))
        except Exception as exc:
            coarse_results.append({"path": p, "name": os.path.basename(p), "ok": False, "reason": str(exc)})

    # Auto-classify positional inputs into Stage 1 (stationary) vs Stage 2 (stationary-spin)
    for p in auto_paths:
        try:
            parsed = parse_rlog_arrays(p)
            if not parsed["ok"]:
                print(f"[WARN] Skip {os.path.basename(p)}: {parsed['reason']}")
                continue
            chunks, cstats = find_stationary_spin_chunks(
                parsed,
                chunk_sec=args.chunk_sec,
                min_spin_rad_s=args.min_spin_rad_s,
                max_center_std=args.max_center_std,
                armor_num_override=args.armor_num,
                t_min=args.t_min,
                t_max=args.t_max,
            )
            if chunks:
                print(f"[INFO] Auto-classified {os.path.basename(p)} -> STAGE 2 (spin, {len(chunks)} chunks)")
                fine_queue.append((p, parsed, chunks, cstats))
            else:
                res1 = cal.analyze_file(p, s1_args)
                if res1.get("ok") and res1.get("stationary", True):
                    print(f"[INFO] Auto-classified {os.path.basename(p)} -> STAGE 1 (stationary)")
                else:
                    print(f"[WARN] Auto-classified {os.path.basename(p)} -> neither stationary nor valid spin")
                coarse_results.append(res1)
        except Exception as exc:
            coarse_results.append({"path": p, "name": os.path.basename(p), "ok": False, "reason": str(exc)})

    for p in fine_paths:
        fine_queue.append((p, None, None, None))

    # Determine Stage 1 coarse fixed delay to center Stage 2 fine sweep
    coarse_fixed_ms = args.coarse_fixed_ms
    if coarse_fixed_ms is None:
        c_delays = [r for r in coarse_results if r.get("ok") and r.get("stationary", True) and r.get("delay", {}).get("ok")]
        c_hi = [r for r in c_delays if r["delay"].get("quality") in ("HIGH", "MED")]
        c_use = c_hi if c_hi else c_delays
        if c_use:
            offs = np.array([r["recommended_fixed_ms"] for r in c_use], dtype=float)
            ses = np.array([max(0.10, float(r["delay"]["se_ms"])) for r in c_use], dtype=float)
            ws = 1.0 / (ses * ses)
            coarse_fixed_ms = float(np.sum(offs * ws) / np.sum(ws))

    # Run Stage 2 fine calibration
    fine_results: List[Dict[str, Any]] = []
    for p, parsed, chunks, cstats in fine_queue:
        try:
            fine_results.append(
                analyze_spin_file(p, args, coarse_fixed_ms=coarse_fixed_ms, parsed=parsed, chunks=chunks, chunk_stats=cstats)
            )
        except Exception as exc:
            fine_results.append({"path": p, "name": os.path.basename(p), "ok": False, "reason": f"analysis error: {exc}"})

    summary = print_two_stage_report(coarse_results, fine_results, args.coarse_fixed_ms, args.r_margin)

    if args.plot:
        make_spin_diagnostic_plot(coarse_results, fine_results, args.plot)
    if args.json:
        payload = {
            "summary": summary,
            "coarse": to_json_safe(coarse_results),
            "fine": to_json_safe(fine_results),
        }
        with open(args.json, "w", encoding="utf-8") as fp:
            json.dump(payload, fp, indent=2, ensure_ascii=False)
        print(f"[INFO] JSON report saved to: {args.json}")

    any_ok = any(r.get("ok") for r in coarse_results) or any(r.get("ok") for r in fine_results)
    return 0 if any_ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
