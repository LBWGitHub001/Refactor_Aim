#!/usr/bin/env python3
"""2D 4-DOF BA camera-to-gimbal extrinsic (pitch, roll) calibration & verification.

Recovers rigid camera-to-gimbal pitch & roll offsets directly from existing `.rlog`
(RLG2) files by minimizing the exact 4-DOF Bundle Adjustment reprojection error
matching `tasks/auto_aim/solver.cpp::optimize_pose_ba` (fixed armor pitch = +15 deg,
outpost = -15 deg, roll = 0 deg).

Important:
  - Observes ONLY 2-DOF (`pitch`, `roll`). Camera `yaw` offset and translation
    `t_camera2gimbal` still require `./build/calibrate --handeye` with a checkerboard.
  - Idempotent by default: optimizes residual (dp, dr) relative to the YAML's current
    `R_camera2gimbal` and decomposes absolute angles relative to the ideal matrix.
    Running on an already-calibrated YAML yields dp ~ 0 deg, dr ~ 0 deg.

Usage examples:
  # Check / refine against current configs/sentry.yaml
  python3 scripts/calibrate_extrinsic_ba.py logs/*.rlog --config configs/sentry.yaml

  # Solve from ideal [0,0,1,-1,0,0,0,-1,0] with diagnostic plot & JSON
  python3 scripts/calibrate_extrinsic_ba.py logs/*.rlog --from-ideal \\
      --plot /tmp/extrinsic_ba.png --json /tmp/extrinsic_ba.json

  # Interactive menu
  python3 scripts/calibrate_extrinsic_ba.py -i
"""

import argparse
from datetime import datetime
import json
import math
import os
import re
import sys
from typing import Any, Dict, List, Optional, Tuple

import cv2
import numpy as np

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.dirname(SCRIPT_DIR)
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

import calibrate_imu_delay_and_r as cal  # noqa: E402

try:
    import yaml as _yaml  # type: ignore
except ImportError:
    _yaml = None

R_IDEAL = np.array(
    [[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]], dtype=float
)

LIGHTBAR_LENGTH = 56e-3
BIG_ARMOR_WIDTH = 230e-3
SMALL_ARMOR_WIDTH = 135e-3

SMALL_OBJ = np.array(
    [
        [0.0, SMALL_ARMOR_WIDTH / 2.0, LIGHTBAR_LENGTH / 2.0],
        [0.0, -SMALL_ARMOR_WIDTH / 2.0, LIGHTBAR_LENGTH / 2.0],
        [0.0, -SMALL_ARMOR_WIDTH / 2.0, -LIGHTBAR_LENGTH / 2.0],
        [0.0, SMALL_ARMOR_WIDTH / 2.0, -LIGHTBAR_LENGTH / 2.0],
    ],
    dtype=np.float64,
)
BIG_OBJ = np.array(
    [
        [0.0, BIG_ARMOR_WIDTH / 2.0, LIGHTBAR_LENGTH / 2.0],
        [0.0, -BIG_ARMOR_WIDTH / 2.0, LIGHTBAR_LENGTH / 2.0],
        [0.0, -BIG_ARMOR_WIDTH / 2.0, -LIGHTBAR_LENGTH / 2.0],
        [0.0, BIG_ARMOR_WIDTH / 2.0, -LIGHTBAR_LENGTH / 2.0],
    ],
    dtype=np.float64,
)

BALANCE_NAMES = {"three", "four", "five"}
SKIP_NAMES = {"base"}


def limit_rad(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def limit_rad_arr(a: np.ndarray) -> np.ndarray:
    return np.arctan2(np.sin(a), np.cos(a))


def rot_x(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]], dtype=float)


def rot_y(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]], dtype=float)


def reorthogonalize_so3(R: np.ndarray) -> np.ndarray:
    u, _, vt = np.linalg.svd(R)
    R_out = u @ vt
    if np.linalg.det(R_out) < 0.0:
        u[:, -1] *= -1.0
        R_out = u @ vt
    return R_out


def rmat_to_zyx_deg(R: np.ndarray) -> Tuple[float, float, float]:
    """Extract (yaw, pitch, roll) in degrees for R = Rz(yaw) * Ry(pitch) * Rx(roll)."""
    pitch = math.asin(max(-1.0, min(1.0, float(-R[2, 0]))))
    roll = math.atan2(float(R[2, 1]), float(R[2, 2]))
    yaw = math.atan2(float(R[1, 0]), float(R[0, 0]))
    return math.degrees(yaw), math.degrees(pitch), math.degrees(roll)


def _prerotate_obj(obj: np.ndarray, pitch_deg: float) -> np.ndarray:
    ap = math.radians(pitch_deg)
    sp, cp = math.sin(ap), math.cos(ap)
    return np.column_stack(
        [
            cp * obj[:, 0] + sp * obj[:, 2],
            obj[:, 1],
            -sp * obj[:, 0] + cp * obj[:, 2],
        ]
    )


Q_SMALL_POS = _prerotate_obj(SMALL_OBJ, 15.0)
Q_SMALL_OUTPOST = _prerotate_obj(SMALL_OBJ, -15.0)
Q_BIG_POS = _prerotate_obj(BIG_OBJ, 15.0)


def _parse_yaml_list_regex(text: str, key: str, expected_len: int) -> Optional[np.ndarray]:
    m = re.search(rf"^\s*{re.escape(key)}\s*:\s*\[([^\]]+)\]", text, re.MULTILINE)
    if not m:
        return None
    vals = [float(x.strip()) for x in m.group(1).split(",") if x.strip()]
    if len(vals) != expected_len:
        return None
    return np.asarray(vals, dtype=float)


def _parse_yaml_scalar_regex(text: str, key: str) -> Optional[float]:
    m = re.search(rf"^\s*{re.escape(key)}\s*:\s*([-+]?\d+(?:\.\d+)?(?:[eE][-+]?\d+)?)", text, re.MULTILINE)
    return float(m.group(1)) if m else None


def load_camera_config(config_path: str) -> Dict[str, Any]:
    with open(config_path, "r", encoding="utf-8") as fp:
        text = fp.read()

    if _yaml is not None:
        cfg = _yaml.safe_load(text) or {}
        K = np.asarray(cfg["camera_matrix"], dtype=float).reshape(3, 3)
        D = np.asarray(cfg["distort_coeffs"], dtype=float).reshape(1, -1)
        R_c2g = np.asarray(cfg.get("R_camera2gimbal", R_IDEAL.reshape(-1)), dtype=float).reshape(3, 3)
        t_c2g = np.asarray(cfg.get("t_camera2gimbal", [0.0, 0.0, 0.0]), dtype=float).reshape(3)
        pitch_offset = float(cfg["pitch_offset"]) if "pitch_offset" in cfg else None
    else:
        k_arr = _parse_yaml_list_regex(text, "camera_matrix", 9)
        d_arr = _parse_yaml_list_regex(text, "distort_coeffs", 5)
        if k_arr is None or d_arr is None:
            raise ValueError(f"Failed to parse camera_matrix/distort_coeffs from {config_path}")
        K = k_arr.reshape(3, 3)
        D = d_arr.reshape(1, -1)
        r_arr = _parse_yaml_list_regex(text, "R_camera2gimbal", 9)
        t_arr = _parse_yaml_list_regex(text, "t_camera2gimbal", 3)
        R_c2g = r_arr.reshape(3, 3) if r_arr is not None else R_IDEAL.copy()
        t_c2g = t_arr.reshape(3) if t_arr is not None else np.zeros(3, dtype=float)
        pitch_offset = _parse_yaml_scalar_regex(text, "pitch_offset")

    return {
        "path": config_path,
        "K": K,
        "D": D,
        "R_camera2gimbal": R_c2g,
        "t_camera2gimbal": t_c2g,
        "pitch_offset": pitch_offset,
    }


def extract_ba_samples(
    path: str,
    cam_cfg: Dict[str, Any],
    R_base: np.ndarray,
    max_samples: int = 240,
    max_gimbal_vel_deg: float = 60.0,
    t_min: Optional[float] = None,
    t_max: Optional[float] = None,
) -> Dict[str, Any]:
    raw = cal.load_rlog(path)
    frames = raw["frames"]
    if len(frames) < 20:
        return {"ok": False, "reason": f"only {len(frames)} frames"}

    ts_all = np.array([fr["t"] for fr in frames], dtype=float)
    t0 = float(ts_all[0])
    gy_all = cal.unwrap_rad([fr["gimbal_ypr"][0] for fr in frames])
    dgy_deg = np.degrees(np.gradient(gy_all, ts_all)) if len(ts_all) >= 3 else np.zeros(len(ts_all))

    K = cam_cfg["K"]
    D = cam_cfg["D"]
    t_c2g = cam_cfg["t_camera2gimbal"]
    R_yaml = cam_cfg["R_camera2gimbal"]

    def collect_candidates(use_vel_gate: bool) -> List[Dict[str, Any]]:
        out: List[Dict[str, Any]] = []
        for i, fr in enumerate(frames):
            if fr.get("state") != "tracking":
                continue
            tr = float(ts_all[i] - t0)
            if t_min is not None and tr < t_min:
                continue
            if t_max is not None and tr > t_max:
                continue
            if use_vel_gate and abs(float(dgy_deg[i])) > max_gimbal_vel_deg:
                continue
            q = fr.get("gimbal_q")
            if not q or len(q) != 4:
                continue
            R_g2w = cal.quat_to_rot(np.asarray(q, dtype=float))
            gy_d, gp_d, gr_d = [math.degrees(float(v)) for v in fr["gimbal_ypr"]]
            for a in fr.get("armors") or []:
                if not a.get("solved"):
                    continue
                pts = a.get("points")
                if not pts or len(pts) != 4:
                    continue
                atype = str(a.get("type") or "small")
                aname = str(a.get("name") or "")
                if aname in SKIP_NAMES:
                    continue
                if atype == "big" and aname in BALANCE_NAMES:
                    continue
                if atype == "big":
                    q_obj = Q_BIG_POS
                elif aname == "outpost":
                    q_obj = Q_SMALL_OUTPOST
                else:
                    q_obj = Q_SMALL_POS

                xg_raw = a.get("xyz_gimbal")
                ypr_raw = a.get("ypr")
                if xg_raw is None or ypr_raw is None or len(ypr_raw) < 1:
                    continue
                xg = np.asarray(xg_raw, dtype=float)
                if not np.all(np.isfinite(xg)):
                    continue
                # Back out original camera-frame translation using YAML extrinsics
                tc0 = R_yaml.T @ (xg - t_c2g)
                if not np.all(np.isfinite(tc0)) or tc0[2] <= 0.1:
                    continue
                yw0 = float(ypr_raw[0])
                if not math.isfinite(yw0):
                    continue
                xw = R_g2w @ xg
                view_yaw = math.atan2(float(xw[1]), float(xw[0]))
                da_deg = math.degrees(limit_rad(yw0 - view_yaw))
                out.append(
                    {
                        "R_g2w": R_g2w,
                        "pts": np.asarray(pts, dtype=np.float64),
                        "q_obj": q_obj,
                        "tc0": tc0,
                        "yw0": yw0,
                        "view_yaw": view_yaw,
                        "da_deg": da_deg,
                        "gy_deg": gy_d,
                        "gp_deg": gp_d,
                        "gr_deg": gr_d,
                    }
                )
        return out

    vel_gated = True
    cands = collect_candidates(use_vel_gate=True)
    if len(cands) < 40:
        vel_gated = False
        cands = collect_candidates(use_vel_gate=False)
    if len(cands) < 25:
        return {"ok": False, "reason": f"insufficient armor samples ({len(cands)} < 25)"}

    # Stratified subsampling across oblique-angle bins for balanced +/- coverage
    bins: List[List[int]] = [[], [], [], [], []]
    for idx, c in enumerate(cands):
        da = c["da_deg"]
        if da < -35.0:
            bins[0].append(idx)
        elif da < -15.0:
            bins[1].append(idx)
        elif da <= 15.0:
            bins[2].append(idx)
        elif da <= 35.0:
            bins[3].append(idx)
        else:
            bins[4].append(idx)

    selected: List[int] = []
    if len(cands) <= max_samples:
        selected = list(range(len(cands)))
    else:
        target_per_bin = max(1, max_samples // 5)
        leftover: List[int] = []
        for b in bins:
            if not b:
                continue
            if len(b) <= target_per_bin:
                selected.extend(b)
            else:
                pick_pos = np.linspace(0, len(b) - 1, target_per_bin, dtype=int)
                pick_set = set(pick_pos.tolist())
                for pos, val in enumerate(b):
                    if pos in pick_set:
                        selected.append(val)
                    else:
                        leftover.append(val)
        if len(selected) < max_samples and leftover:
            need = max_samples - len(selected)
            if len(leftover) <= need:
                selected.extend(leftover)
            else:
                extra_pos = np.linspace(0, len(leftover) - 1, need, dtype=int)
                selected.extend(leftover[p] for p in extra_pos)
    selected.sort()

    sel = [cands[i] for i in selected]
    m = len(sel)
    pts_raw = np.stack([c["pts"] for c in sel], axis=0).reshape(-1, 1, 2)
    pts_u = cv2.undistortPoints(pts_raw, K, D, P=K).reshape(m, 4, 2)

    da_arr = np.array([c["da_deg"] for c in sel], dtype=float)
    n_pos = int(np.sum(da_arr > 25.0))
    n_neg = int(np.sum(da_arr < -25.0))

    return {
        "ok": True,
        "n_total_cands": len(cands),
        "n": m,
        "n_pos": n_pos,
        "n_neg": n_neg,
        "vel_gated": vel_gated,
        "R_g2w": np.stack([c["R_g2w"] for c in sel], axis=0),
        "pts_u": pts_u,
        "q_obj": np.stack([c["q_obj"] for c in sel], axis=0),
        "tc0": np.stack([c["tc0"] for c in sel], axis=0),
        "yw0": np.array([c["yw0"] for c in sel], dtype=float),
        "view_yaw": np.array([c["view_yaw"] for c in sel], dtype=float),
        "da_deg": da_arr,
        "gy_med_deg": float(np.median([c["gy_deg"] for c in sel])),
        "gp_med_deg": float(np.median([c["gp_deg"] for c in sel])),
        "gr_med_deg": float(np.median([c["gr_deg"] for c in sel])),
        "duration_s": float(ts_all[-1] - ts_all[0]),
    }


def _eval_residual_batch(
    t: np.ndarray,
    yaw: np.ndarray,
    R_w2c: np.ndarray,
    q_obj: np.ndarray,
    pts_u: np.ndarray,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    need_jac: bool,
    huber_delta: float = 3.0,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, Optional[np.ndarray], Optional[np.ndarray]]:
    """Evaluate Huber cost, corner Euclidean mean error [px], valid mask, and optional H, g."""
    cos_y = np.cos(yaw)[:, None]
    sin_y = np.sin(yaw)[:, None]
    qx = q_obj[:, :, 0]
    qy = q_obj[:, :, 1]
    qz = q_obj[:, :, 2]

    pw_x = cos_y * qx - sin_y * qy
    pw_y = sin_y * qx + cos_y * qy
    pw = np.stack([pw_x, pw_y, qz], axis=-1)  # (M, 4, 3)

    pc = np.einsum("mij,mkj->mki", R_w2c, pw) + t[:, None, :]  # (M, 4, 3)
    pz = pc[:, :, 2]
    valid = np.all(np.isfinite(pc), axis=(1, 2)) & np.all(pz > 1e-3, axis=1)
    pz_safe = np.where(valid[:, None], np.maximum(pz, 1e-3), 1.0)
    inv_z = 1.0 / pz_safe
    inv_z2 = inv_z * inv_z

    px = pc[:, :, 0]
    py = pc[:, :, 1]
    u_pred = fx * px * inv_z + cx
    v_pred = fy * py * inv_z + cy
    rx = u_pred - pts_u[:, :, 0]
    ry = v_pred - pts_u[:, :, 1]
    err2 = rx * rx + ry * ry
    err = np.sqrt(err2)

    is_in = err <= huber_delta
    rho = np.where(is_in, err2, 2.0 * huber_delta * err - huber_delta * huber_delta)
    cost = np.sum(rho, axis=1)
    cost = np.where(valid & np.isfinite(cost), cost, 1e18)
    mean_px = np.mean(err, axis=1)
    mean_px = np.where(valid & np.isfinite(mean_px), mean_px, 1e6)

    if not need_jac:
        return cost, mean_px, valid, None, None

    w = np.where(is_in, 1.0, huber_delta / np.maximum(err, 1e-12))
    dpw = np.stack([-pw_y, pw_x, np.zeros_like(qz)], axis=-1)
    dpc_dyaw = np.einsum("mij,mkj->mki", R_w2c, dpw)

    m = t.shape[0]
    J = np.zeros((m, 4, 2, 4), dtype=float)
    fx_iz = fx * inv_z
    fy_iz = fy * inv_z
    J[:, :, 0, 0] = fx_iz
    J[:, :, 0, 2] = -fx * px * inv_z2
    J[:, :, 0, 3] = fx_iz * dpc_dyaw[:, :, 0] + J[:, :, 0, 2] * dpc_dyaw[:, :, 2]
    J[:, :, 1, 1] = fy_iz
    J[:, :, 1, 2] = -fy * py * inv_z2
    J[:, :, 1, 3] = fy_iz * dpc_dyaw[:, :, 1] + J[:, :, 1, 2] * dpc_dyaw[:, :, 2]

    r_vec = np.stack([rx, ry], axis=-1)  # (M, 4, 2)
    H = np.einsum("mk,mkai,mkaj->mij", w, J, J)
    g = np.einsum("mk,mkai,mka->mi", w, J, r_vec)
    return cost, mean_px, valid, H, g


def _run_lm_seed(
    t_init: np.ndarray,
    yaw_init: np.ndarray,
    R_w2c: np.ndarray,
    q_obj: np.ndarray,
    pts_u: np.ndarray,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    n_iter: int,
) -> Tuple[np.ndarray, np.ndarray]:
    """Vectorized Marquardt-damped 4-DOF LM matching solver.cpp::optimize_pose_ba."""
    m = t_init.shape[0]
    t = t_init.copy()
    yaw = yaw_init.copy()
    lam = np.full(m, 1e-2, dtype=float)
    active = np.ones(m, dtype=bool)
    diag_idx = np.arange(4)

    cost, mean_px, valid, H, g = _eval_residual_batch(
        t, yaw, R_w2c, q_obj, pts_u, fx, fy, cx, cy, need_jac=True
    )
    active &= valid
    eye4 = np.eye(4, dtype=float)[None, :, :]

    for _ in range(n_iter):
        if not np.any(active):
            break
        H_d = H.copy()
        d_scale = np.maximum(H[:, diag_idx, diag_idx], 1e-6)
        H_d[:, diag_idx, diag_idx] += lam[:, None] * d_scale + 1e-9
        # Keep inactive slots nonsingular
        H_d = np.where(active[:, None, None], H_d, eye4)
        rhs = np.where(active[:, None], -g, 0.0)
        try:
            dx = np.linalg.solve(H_d, rhs[:, :, None])[:, :, 0]
        except np.linalg.LinAlgError:
            break

        dt_norm = np.linalg.norm(dx[:, :3], axis=1)
        dy_abs = np.abs(dx[:, 3])
        fin_dx = np.all(np.isfinite(dx), axis=1)
        converged = active & fin_dx & (dt_norm < 1e-4) & (dy_abs < 1e-5)
        active &= ~converged

        step_ok = active & fin_dx & (dt_norm <= 2.0) & (dy_abs <= 0.5 * math.pi)
        t_try = t + np.where(step_ok[:, None], dx[:, :3], 0.0)
        yaw_try = limit_rad_arr(yaw + np.where(step_ok, dx[:, 3], 0.0))

        cost_try, mean_px_try, valid_try, H_try, g_try = _eval_residual_batch(
            t_try, yaw_try, R_w2c, q_obj, pts_u, fx, fy, cx, cy, need_jac=True
        )
        accept = step_ok & valid_try & (cost_try < cost)
        reject = active & ~accept

        t = np.where(accept[:, None], t_try, t)
        yaw = np.where(accept, yaw_try, yaw)
        cost = np.where(accept, cost_try, cost)
        mean_px = np.where(accept, mean_px_try, mean_px)
        H = np.where(accept[:, None, None], H_try, H)
        g = np.where(accept[:, None], g_try, g)
        lam = np.where(accept, np.maximum(lam / 3.0, 1e-7), lam)
        lam = np.where(reject, np.minimum(lam * 5.0, 1e7), lam)
        active &= lam < 1e7

    return cost, mean_px


def eval_ba_batch(
    R_c2g: np.ndarray,
    samples: Dict[str, Any],
    K: np.ndarray,
    n_iter: int = 12,
    use_mirror_seed: bool = True,
) -> Tuple[float, np.ndarray]:
    """Return robust mean Huber loss and per-sample mean corner Euclidean error [px]."""
    fx, fy = float(K[0, 0]), float(K[1, 1])
    cx, cy = float(K[0, 2]), float(K[1, 2])
    R_w2c = np.einsum("ij,mkj->mik", R_c2g.T, samples["R_g2w"])
    tc0 = samples["tc0"]
    yw0 = samples["yw0"]

    cost, mean_px = _run_lm_seed(
        tc0, yw0, R_w2c, samples["q_obj"], samples["pts_u"], fx, fy, cx, cy, n_iter=n_iter
    )

    if use_mirror_seed:
        # Second mirror seed prevents IPPE flip traps (matches solver.cpp:549-550)
        hi_mask = mean_px > 1.5
        if np.any(hi_mask):
            yw_mir = limit_rad_arr(2.0 * samples["view_yaw"][hi_mask] - yw0[hi_mask])
            cost_m, px_m = _run_lm_seed(
                tc0[hi_mask],
                yw_mir,
                R_w2c[hi_mask],
                samples["q_obj"][hi_mask],
                samples["pts_u"][hi_mask],
                fx,
                fy,
                cx,
                cy,
                n_iter=n_iter,
            )
            better = cost_m < cost[hi_mask]
            idx_hi = np.where(hi_mask)[0][better]
            mean_px[idx_hi] = px_m[better]

    # Robust outer Huber-like trimming at 2.5 px on per-armor corner mean error
    ok = np.isfinite(mean_px) & (mean_px < 1e5)
    if not np.any(ok):
        return 1e6, mean_px
    e = mean_px[ok]
    loss = float(np.mean(np.where(e <= 2.5, e, 2.5 + 0.5 * (e - 2.5))))
    return loss, mean_px


def summarize_errors(mean_px: np.ndarray, da_deg: np.ndarray) -> Dict[str, float]:
    ok = np.isfinite(mean_px) & (mean_px < 1e5)
    pos_m = ok & (da_deg > 25.0)
    neg_m = ok & (da_deg < -25.0)
    pos_med = float(np.median(mean_px[pos_m])) if np.any(pos_m) else float("nan")
    neg_med = float(np.median(mean_px[neg_m])) if np.any(neg_m) else float("nan")
    asym = abs(neg_med - pos_med) if (not math.isnan(pos_med) and not math.isnan(neg_med)) else float("nan")
    return {
        "med_px": float(np.median(mean_px[ok])) if np.any(ok) else float("nan"),
        "mean_px": float(np.mean(mean_px[ok])) if np.any(ok) else float("nan"),
        "pos_med_px": pos_med,
        "neg_med_px": neg_med,
        "asym_px": asym,
    }


def optimize_extrinsic_for_file(
    path: str,
    cam_cfg: Dict[str, Any],
    R_base: np.ndarray,
    args: argparse.Namespace,
) -> Dict[str, Any]:
    bn = os.path.basename(path)
    samples = extract_ba_samples(
        path,
        cam_cfg,
        R_base=R_base,
        max_samples=args.max_samples,
        max_gimbal_vel_deg=args.max_gimbal_vel,
        t_min=args.t_min,
        t_max=args.t_max,
    )
    if not samples["ok"]:
        return {"path": path, "name": bn, "ok": False, "reason": samples["reason"]}

    K = cam_cfg["K"]

    def score_pair(dp_d: float, dr_d: float, n_iter: int = 10, mirror: bool = False) -> Tuple[float, np.ndarray]:
        R_cand = rot_y(math.radians(dp_d)) @ rot_x(math.radians(dr_d)) @ R_base
        return eval_ba_batch(R_cand, samples, K, n_iter=n_iter, use_mirror_seed=mirror)

    # Baseline (dp=0, dr=0 relative to R_base)
    loss0, px0 = score_pair(0.0, 0.0, n_iter=14, mirror=True)
    stats0 = summarize_errors(px0, samples["da_deg"])

    # Stage 1: Coarse 2D grid (0.5 deg step)
    dp_step = 0.5
    dr_step = 0.5
    dp_grid = np.linspace(
        -args.dp_range, args.dp_range, int(round(2.0 * args.dp_range / dp_step)) + 1
    )
    dr_grid = np.linspace(
        -args.dr_range, args.dr_range, int(round(2.0 * args.dr_range / dr_step)) + 1
    )
    grid_loss = np.zeros((len(dp_grid), len(dr_grid)), dtype=float)
    best_loss = float("inf")
    best_dp = 0.0
    best_dr = 0.0
    for i, dp_d in enumerate(dp_grid):
        for j, dr_d in enumerate(dr_grid):
            lv, _ = score_pair(float(dp_d), float(dr_d), n_iter=8, mirror=False)
            grid_loss[i, j] = lv
            if lv < best_loss:
                best_loss = lv
                best_dp = float(dp_d)
                best_dr = float(dr_d)

    # Stage 2: Refined local grid (+/-0.6 deg, 0.1 deg step)
    dp_f1 = np.linspace(best_dp - 0.6, best_dp + 0.6, 13)
    dr_f1 = np.linspace(best_dr - 0.6, best_dr + 0.6, 13)
    for dp_d in dp_f1:
        for dr_d in dr_f1:
            lv, _ = score_pair(float(dp_d), float(dr_d), n_iter=10, mirror=False)
            if lv < best_loss:
                best_loss = lv
                best_dp = float(dp_d)
                best_dr = float(dr_d)

    # Stage 3: Ultra-fine grid (+/-0.12 deg, 0.02 deg step)
    dp_f2 = np.linspace(best_dp - 0.12, best_dp + 0.12, 13)
    dr_f2 = np.linspace(best_dr - 0.12, best_dr + 0.12, 13)
    for dp_d in dp_f2:
        for dr_d in dr_f2:
            lv, _ = score_pair(float(dp_d), float(dr_d), n_iter=12, mirror=False)
            if lv < best_loss:
                best_loss = lv
                best_dp = float(dp_d)
                best_dr = float(dr_d)

    loss1, px1 = score_pair(best_dp, best_dr, n_iter=14, mirror=True)
    stats1 = summarize_errors(px1, samples["da_deg"])

    R_new = reorthogonalize_so3(rot_y(math.radians(best_dp)) @ rot_x(math.radians(best_dr)) @ R_base)
    _, dp_abs_deg, dr_abs_deg = rmat_to_zyx_deg(R_new @ R_IDEAL.T)

    # Quality classification based on oblique-angle balance
    n_pos = samples["n_pos"]
    n_neg = samples["n_neg"]
    if n_pos >= 20 and n_neg >= 20:
        quality = "HIGH"
    elif (n_pos + n_neg) >= 20:
        quality = "MED"
    else:
        quality = "LOW"

    return {
        "path": path,
        "name": bn,
        "ok": True,
        "quality": quality,
        "duration_s": samples["duration_s"],
        "n_samples": samples["n"],
        "n_total_cands": samples["n_total_cands"],
        "n_pos": n_pos,
        "n_neg": n_neg,
        "vel_gated": samples["vel_gated"],
        "gy_med_deg": samples["gy_med_deg"],
        "gp_med_deg": samples["gp_med_deg"],
        "gr_med_deg": samples["gr_med_deg"],
        "dp_deg": float(best_dp),
        "dr_deg": float(best_dr),
        "dp_abs_deg": float(dp_abs_deg),
        "dr_abs_deg": float(dr_abs_deg),
        "loss_before": float(loss0),
        "loss_after": float(loss1),
        "before": stats0,
        "after": stats1,
        "_plot": {
            "dp_grid": dp_grid,
            "dr_grid": dr_grid,
            "grid_loss": grid_loss,
            "da_deg": samples["da_deg"],
            "px_before": px0,
            "px_after": px1,
        },
    }


def make_diagnostic_plot(
    results: List[Dict[str, Any]],
    summary: Dict[str, Any],
    out_path: str,
    from_ideal: bool,
) -> None:
    os.environ.setdefault("MPLCONFIGDIR", "/tmp/matplotlib")
    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError as exc:
        print(f"[WARN] matplotlib unavailable, skipping --plot ({exc})", file=sys.stderr)
        return

    valid = [r for r in results if r.get("ok")]
    if not valid:
        return

    q_rank = {"HIGH": 3, "MED": 2, "LOW": 1}
    rep = max(valid, key=lambda r: (q_rank.get(r["quality"], 0), r["n_samples"]))
    pd = rep["_plot"]

    fig, axes = plt.subplots(2, 2, figsize=(13.2, 8.6), dpi=130)
    ax_map, ax_ob, ax_hist, ax_scat = axes.ravel()

    # 1. 2D (dp, dr) reprojection loss surface
    im = ax_map.imshow(
        pd["grid_loss"],
        origin="lower",
        aspect="auto",
        extent=[pd["dr_grid"][0], pd["dr_grid"][-1], pd["dp_grid"][0], pd["dp_grid"][-1]],
        cmap="viridis_r",
    )
    fig.colorbar(im, ax=ax_map, label="Huber corner error [px]")
    ax_map.plot(0.0, 0.0, "wo", markersize=7, markeredgecolor="k", label="Base (0, 0)")
    ax_map.plot(rep["dr_deg"], rep["dp_deg"], "r*", markersize=12, label=f"Best ({rep['dp_deg']:+.2f}, {rep['dr_deg']:+.2f})")
    base_lbl = "R_ideal" if from_ideal else "YAML R_camera2gimbal"
    ax_map.set_title(f"2D BA Loss Surface ({rep['name'][:16]}, vs {base_lbl})")
    ax_map.set_xlabel("delta_roll [deg]")
    ax_map.set_ylabel("delta_pitch [deg]")
    ax_map.legend(fontsize=8)

    # 2. Corner error vs oblique angle (before / after)
    da = pd["da_deg"]
    e0 = pd["px_before"]
    e1 = pd["px_after"]
    ok = np.isfinite(e0) & np.isfinite(e1) & (e0 < 20.0) & (e1 < 20.0)
    ax_ob.scatter(da[ok], e0[ok], s=10, alpha=0.35, label=f"Before (med={rep['before']['med_px']:.2f}px)")
    ax_ob.scatter(da[ok], e1[ok], s=10, alpha=0.45, label=f"After (med={rep['after']['med_px']:.2f}px)")
    ax_ob.axvline(0.0, color="gray", lw=0.8, ls="--")
    ax_ob.set_title(f"Corner Mean Reproj Error vs Oblique Angle ({rep['name'][:16]})")
    ax_ob.set_xlabel("Plate Facing Angle delta_angle [deg]")
    ax_ob.set_ylabel("Mean Corner Error [px]")
    ax_ob.grid(True, alpha=0.3)
    ax_ob.legend(fontsize=8)

    # 3. Error histogram before / after
    bins = np.linspace(0.0, min(6.0, float(np.percentile(e0[ok], 99)) + 0.5) if np.any(ok) else 5.0, 32)
    ax_hist.hist(e0[ok], bins=bins, alpha=0.55, label=f"Before (med={rep['before']['med_px']:.2f}px)", color="#d97706")
    ax_hist.hist(e1[ok], bins=bins, alpha=0.6, label=f"After (med={rep['after']['med_px']:.2f}px)", color="#059669")
    ax_hist.set_title("Reprojection Error Distribution")
    ax_hist.set_xlabel("Mean Corner Error [px]")
    ax_hist.set_ylabel("Count")
    ax_hist.grid(True, alpha=0.3)
    ax_hist.legend(fontsize=8)

    # 4. Per-log (dp, dr) consistency scatter
    for q_tag, color in (("HIGH", "#059669"), ("MED", "#2563eb"), ("LOW", "#dc2626")):
        sub = [r for r in valid if r["quality"] == q_tag]
        if sub:
            ax_scat.scatter(
                [r["dr_deg"] for r in sub],
                [r["dp_deg"] for r in sub],
                s=38,
                alpha=0.85,
                color=color,
                label=f"{q_tag} (n={len(sub)})",
            )
    if "dp_med_deg" in summary:
        ax_scat.plot(
            summary["dr_med_deg"],
            summary["dp_med_deg"],
            "r*",
            markersize=14,
            label=f"Median ({summary['dp_med_deg']:+.2f}, {summary['dr_med_deg']:+.2f})",
        )
    ax_scat.axhline(0.0, color="gray", lw=0.7, ls="--")
    ax_scat.axvline(0.0, color="gray", lw=0.7, ls="--")
    ax_scat.set_title(f"Per-Log Consistency (n={len(valid)})")
    ax_scat.set_xlabel("delta_roll [deg]")
    ax_scat.set_ylabel("delta_pitch [deg]")
    ax_scat.grid(True, alpha=0.3)
    ax_scat.legend(fontsize=8)

    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)
    print(f"[INFO] Diagnostic plot saved to: {out_path}")


def print_report(
    results: List[Dict[str, Any]],
    cam_cfg: Dict[str, Any],
    R_base: np.ndarray,
    from_ideal: bool,
) -> Dict[str, Any]:
    base_label = "R_ideal [0,0,1,-1,0,0,0,-1,0]" if from_ideal else f"YAML ({os.path.basename(cam_cfg['path'])})"
    print("=" * 98)
    print(f"2D 4-DOF BA 外参反演标定报告 (基准: {base_label})")
    print("说明: 仅可观测 pitch / roll 两轴；yaw 偏角与 t_camera2gimbal 仍需 ./build/calibrate --handeye")
    print("-" * 98)

    for r in results:
        if not r.get("ok"):
            print(f"  [SKIP] {r['name']}: {r.get('reason', '')}")
            continue
        b, a = r["before"], r["after"]
        imp_pct = 100.0 * (1.0 - a["med_px"] / max(1e-9, b["med_px"]))
        vg = "" if r["vel_gated"] else " [no-vel-gate]"
        print(
            f"  FILE: {r['name']} [{r['quality']}] n={r['n_samples']:3d} (+ob={r['n_pos']:2d}, -ob={r['n_neg']:2d}){vg} "
            f"| gy={r['gy_med_deg']:+5.1f} gp={r['gp_med_deg']:+5.1f} gr={r['gr_med_deg']:+4.1f}"
        )
        print(
            f"        delta: dp={r['dp_deg']:+5.2f}°, dr={r['dr_deg']:+5.2f}° "
            f"(vs ideal: p={r['dp_abs_deg']:+5.2f}°, r={r['dr_abs_deg']:+5.2f}°)"
        )
        print(
            f"        reproj(corner mean): {b['med_px']:.3f} -> {a['med_px']:.3f} px ({imp_pct:+.1f}%) "
            f"| +ob/-ob: {b['pos_med_px']:.2f}/{b['neg_med_px']:.2f} -> {a['pos_med_px']:.2f}/{a['neg_med_px']:.2f} px"
        )

    valid = [r for r in results if r.get("ok")]
    summary: Dict[str, Any] = {}
    if not valid:
        print("=" * 98)
        return summary

    hi_med = [r for r in valid if r["quality"] in ("HIGH", "MED")]
    pool = hi_med if hi_med else valid
    if not hi_med:
        print("\n  [WARN] 所有日志均缺少足够的斜角样本 (|da|>25°)，置信度偏低，建议补录小陀螺或大角度转动日志。")

    dps = np.array([r["dp_deg"] for r in pool], dtype=float)
    drs = np.array([r["dr_deg"] for r in pool], dtype=float)
    dp_med = float(np.median(dps))
    dr_med = float(np.median(drs))
    dp_mean, dp_std = float(np.mean(dps)), float(np.std(dps))
    dr_mean, dr_std = float(np.mean(drs)), float(np.std(drs))
    dp_iqr = float(np.percentile(dps, 75) - np.percentile(dps, 25))
    dr_iqr = float(np.percentile(drs, 75) - np.percentile(drs, 25))

    R_new = reorthogonalize_so3(rot_y(math.radians(dp_med)) @ rot_x(math.radians(dr_med)) @ R_base)
    _, dp_abs_med, dr_abs_med = rmat_to_zyx_deg(R_new @ R_IDEAL.T)
    det_val = float(np.linalg.det(R_new))
    ortho_err = float(np.max(np.abs(R_new.T @ R_new - np.eye(3))))

    summary = {
        "n_used": len(pool),
        "n_total_ok": len(valid),
        "from_ideal": bool(from_ideal),
        "dp_med_deg": round(dp_med, 3),
        "dr_med_deg": round(dr_med, 3),
        "dp_mean_deg": round(dp_mean, 3),
        "dp_std_deg": round(dp_std, 3),
        "dr_mean_deg": round(dr_mean, 3),
        "dr_std_deg": round(dr_std, 3),
        "dp_abs_deg": round(dp_abs_med, 3),
        "dr_abs_deg": round(dr_abs_med, 3),
        "R_camera2gimbal": [round(float(v), 8) for v in R_new.reshape(-1)],
        "det": det_val,
        "ortho_err": ortho_err,
    }

    print("\n" + "=" * 98)
    print(f"FUSED SUMMARY (used {len(pool)}/{len(valid)} logs):")
    print(f"  增量残差 (vs base) : dp = {dp_med:+.2f}° (mean {dp_mean:+.2f} ± {dp_std:.2f}°, IQR {dp_iqr:.2f}°) | "
          f"dr = {dr_med:+.2f}° (mean {dr_mean:+.2f} ± {dr_std:.2f}°, IQR {dr_iqr:.2f}°)")
    print(f"  绝对偏角 (vs ideal): pitch = {dp_abs_med:+.2f}°, roll = {dr_abs_med:+.2f}° | "
          f"det={det_val:.10f}, max|R^T R - I|={ortho_err:.2e}")

    if not from_ideal and abs(dp_med) < 0.35 and abs(dr_med) < 0.25:
        print("  [OK] 当前 YAML 的 R_camera2gimbal 已与日志高度一致，无需重复修改。")
    elif not from_ideal and cam_cfg.get("pitch_offset") is not None and abs(dp_med) >= 0.20:
        po_old = float(cam_cfg["pitch_offset"])
        po_new = round(po_old + dp_med, 2)
        summary["pitch_offset_suggested"] = po_new
        print(
            f"  [联动提示] 若更新 R_camera2gimbal，建议同步调整 pitch_offset: "
            f"{po_old:.2f} -> {po_new:.2f} (补偿 {dp_med:+.2f}° 以维持原弹着点)"
        )

    print("\n--- Copy-paste YAML snippet (configs/*.yaml) ---")
    print(f"# 相机相对云台偏角: pitch={dp_abs_med:+.2f}°, roll={dr_abs_med:+.2f}°, yaw=0.00° (2D 4-DOF BA 反演)")
    print(f"# R_camera2gimbal = R_y({dp_abs_med:+.2f}°) * R_x({dr_abs_med:+.2f}°) * [0,0,1,-1,0,0,0,-1,0]")
    print("R_camera2gimbal: [" + ", ".join(f"{v:.8f}" for v in R_new.reshape(-1)) + "]")
    if "pitch_offset_suggested" in summary:
        print(f"# 联动建议: pitch_offset: {summary['pitch_offset_suggested']:.2f}")
    print("=" * 98)
    return summary


def interactive_prompt(args: argparse.Namespace) -> Optional[List[str]]:
    print("\n======== 2D 4-DOF BA 相机-云台外参 (pitch/roll) 反演工具 ========")
    rlogs = cal.find_rlogs_newest_first(cal.DEFAULT_LOGS_DIR)
    shown = rlogs[:15]
    if shown:
        print(f"项目 logs 目录: {cal.DEFAULT_LOGS_DIR}")
        for idx, p in enumerate(shown, 1):
            rel = os.path.relpath(p, cal.DEFAULT_LOGS_DIR)
            try:
                st = os.stat(p)
                sz_mb = st.st_size / (1024.0 * 1024.0)
                mt = datetime.fromtimestamp(st.st_mtime).strftime("%Y-%m-%d %H:%M:%S")
            except OSError:
                sz_mb, mt = 0.0, "unknown"
            tag = "  <-- (最新 / 默认)" if idx == 1 else ""
            print(f"  [{idx:2d}] {rel:<42s} {sz_mb:6.2f} MB  {mt}{tag}")
    else:
        print(f"[INFO] {cal.DEFAULT_LOGS_DIR} 下未找到 .rlog，请直接输入文件或目录路径。")

    while True:
        try:
            raw = input("\n请选择 log (编号 / all / 路径, 回车=最新, q=退出): ").strip()
        except (KeyboardInterrupt, EOFError):
            print("\n[INFO] 已退出。")
            return None
        low = raw.lower()
        if low in ("q", "quit", "exit"):
            return None
        if raw == "":
            if shown:
                return [shown[0]]
            print("[提示] 当前无默认 log，请输入有效路径。")
            continue
        if low == "all" and shown:
            return list(shown)
        tokens = [t for t in re.split(r"[\s,]+", raw) if t]
        if tokens and all(t.isdigit() for t in tokens):
            picked = []
            bad = False
            for t in tokens:
                num = int(t)
                if 1 <= num <= len(shown):
                    picked.append(shown[num - 1])
                else:
                    print(f"[提示] 编号 {num} 超出范围（1..{len(shown)}）。")
                    bad = True
                    break
            if not bad and picked:
                return cal.collect_paths(picked)
            continue
        cand = os.path.expanduser(raw)
        if os.path.exists(cand):
            found = cal.collect_paths([cand])
            if found:
                return found
        print(f"[提示] 无效输入或路径不存在: {raw}")


def to_json_safe(obj: Any) -> Any:
    if isinstance(obj, dict):
        return {k: to_json_safe(v) for k, v in obj.items() if k != "_plot"}
    if isinstance(obj, list):
        return [to_json_safe(v) for v in obj]
    if isinstance(obj, np.ndarray):
        return obj.tolist()
    if isinstance(obj, (np.floating, np.integer)):
        return obj.item()
    return obj


def main() -> int:
    default_cfg = os.path.join(REPO_ROOT, "configs", "sentry.yaml")
    parser = argparse.ArgumentParser(
        description="Calibrate / verify camera-to-gimbal pitch & roll offsets via 2D 4-DOF BA on .rlog files."
    )
    parser.add_argument("inputs", nargs="*", help=".rlog files or directories containing *.rlog")
    parser.add_argument("--config", type=str, default=default_cfg, help="YAML config path (default: configs/sentry.yaml)")
    parser.add_argument("--from-ideal", action="store_true", help="Optimize relative to ideal [0,0,1,-1,0,0,0,-1,0] instead of YAML R_camera2gimbal")
    parser.add_argument("--latest", nargs="?", const=1, type=int, default=None, metavar="N", help="Select N newest .rlog file(s)")
    parser.add_argument("-i", "--interactive", action="store_true", help="Open interactive terminal picker")
    parser.add_argument("--max-samples", type=int, default=240, help="Max stratified armor observations per log (default: 240)")
    parser.add_argument("--max-gimbal-vel", type=float, default=60.0, help="Max |d(gyaw)/dt| [deg/s] to reject heavy motion smear (default: 60.0)")
    parser.add_argument("--dp-range", type=float, default=5.0, help="Half-width [deg] of delta_pitch search grid (default: 5.0)")
    parser.add_argument("--dr-range", type=float, default=3.0, help="Half-width [deg] of delta_roll search grid (default: 3.0)")
    parser.add_argument("--t-min", type=float, default=None, help="Optional relative start time [s]")
    parser.add_argument("--t-max", type=float, default=None, help="Optional relative end time [s]")
    parser.add_argument("--plot", type=str, default=None, help="Output PNG path for 4-panel diagnostic plot")
    parser.add_argument("--json", type=str, default=None, help="Output JSON path for structured results")
    args = parser.parse_args()

    if args.interactive or (not args.inputs and args.latest is None and sys.stdin.isatty()):
        paths = interactive_prompt(args)
        if not paths:
            return 0
    elif not args.inputs:
        all_rlogs = cal.find_rlogs_newest_first(cal.DEFAULT_LOGS_DIR)
        if not all_rlogs:
            print(f"[ERROR] No .rlog files found in default directory: {cal.DEFAULT_LOGS_DIR}", file=sys.stderr)
            return 1
        paths = all_rlogs[: max(1, args.latest if args.latest is not None else 1)]
    else:
        paths = cal.collect_paths(args.inputs)
        if args.latest is not None and paths:
            paths = sorted(
                paths,
                key=lambda p: (os.path.getmtime(p) if os.path.exists(p) else 0.0, p),
                reverse=True,
            )[: max(1, args.latest)]

    if not paths:
        print("[ERROR] No .rlog files found.", file=sys.stderr)
        return 1

    cam_cfg = load_camera_config(args.config)
    R_base = R_IDEAL.copy() if args.from_ideal else reorthogonalize_so3(cam_cfg["R_camera2gimbal"])

    results: List[Dict[str, Any]] = []
    for p in paths:
        try:
            results.append(optimize_extrinsic_for_file(p, cam_cfg, R_base, args))
        except Exception as exc:
            results.append({"path": p, "name": os.path.basename(p), "ok": False, "reason": str(exc)})

    summary = print_report(results, cam_cfg, R_base, args.from_ideal)

    if args.plot:
        make_diagnostic_plot(results, summary, args.plot, args.from_ideal)
    if args.json:
        payload = {"summary": summary, "files": to_json_safe(results)}
        with open(args.json, "w", encoding="utf-8") as fp:
            json.dump(payload, fp, indent=2, ensure_ascii=False)
        print(f"[INFO] JSON report saved to: {args.json}")

    return 0 if any(r.get("ok") for r in results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
