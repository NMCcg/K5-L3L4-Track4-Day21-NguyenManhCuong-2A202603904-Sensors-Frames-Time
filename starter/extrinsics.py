"""CP4 · Chẩn đoán lệch khi đứng yên (slide 37–39, 52).

Khi robot đứng yên, độ trễ thời gian không gây lệch, nên mọi lệch giữa LiDAR và camera ở đoạn S0 đều do
sai số lắp đặt. Từ dữ liệu chỉ đo được ᶜT_L, nên lab quy ước coi ᴮT_C là đúng và sửa ᴮT_L (docs/FRAMES.md):
    ᴮT_L_mới = make_T(rot_z(theta) @ R_cũ, t_cũ + (0, d, 0))
"""
from __future__ import annotations

import numpy as np

from lib.poles import scan_centers

from . import camera, frames


def pole_residuals(log, calib: dict, segment: str = "S0") -> dict:
    """Độ lệch pixel giữa tâm cọc từ LiDAR (đã chiếu lên ảnh) và vị trí cọc camera phát hiện, trung bình theo từng cọc.

    Các bước:
      1. Lấy tâm cọc trong {L} (lib.poles.scan_centers) ở các vòng quét có scan_stamp thuộc đoạn;
         lấy trung bình theo từng cọc.
      2. Lấy (u, v) của camera có t_meas thuộc đoạn; lấy trung bình theo từng cọc.
      3. Đưa tâm LiDAR sang {C} bằng frames.lidar_to_camera_T(calib["T_B_L"], calib["T_B_C"]).
      4. Chiếu lên ảnh bằng camera.project.
    Chỉ giữ các cọc có ở cả hai nguồn.

    Trả dict các mảng (theo pole_id tăng dần): pole_id, Z (độ sâu trong {C}, m), du, dv (px, LiDAR − camera),
    c_L (n, 3) tâm trung bình trong {L}, uv_cam (n, 2).
    """
    t0, t1 = log.segment(segment)
    cen = scan_centers(log.lidar, calib["pole_radius"])
    scan_t = log.lidar["scan_stamp"][cen["scan_id"]]
    m_l = (scan_t >= t0) & (scan_t <= t1)

    lidar_means: dict[int, np.ndarray] = {}
    for pid in np.unique(cen["pole_id"][m_l]):
        pm = m_l & (cen["pole_id"] == pid)
        lidar_means[int(pid)] = cen["c_L"][pm].mean(axis=0)

    cam = log.camera
    m_c = (cam["t_meas"] >= t0) & (cam["t_meas"] <= t1)
    cam_means: dict[int, np.ndarray] = {}
    for pid in np.unique(cam["pole_id"][m_c]):
        pm = m_c & (cam["pole_id"] == pid)
        cam_means[int(pid)] = np.array([cam["u"][pm].mean(), cam["v"][pm].mean()], dtype=float)

    common = sorted(lidar_means.keys() & cam_means.keys())
    if not common:
        return {
            "pole_id": np.zeros(0, dtype=int),
            "Z": np.zeros(0, dtype=float),
            "du": np.zeros(0, dtype=float),
            "dv": np.zeros(0, dtype=float),
            "c_L": np.zeros((0, 3), dtype=float),
            "uv_cam": np.zeros((0, 2), dtype=float),
        }

    c_L = np.vstack([lidar_means[pid] for pid in common])
    uv_cam = np.vstack([cam_means[pid] for pid in common])
    T_C_L = frames.lidar_to_camera_T(calib["T_B_L"], calib["T_B_C"])
    p_C = frames.transform(T_C_L, c_L)
    uv_lidar, _ = camera.project(calib["K"], p_C)
    return {
        "pole_id": np.asarray(common, dtype=int),
        "Z": p_C[:, 2],
        "du": uv_lidar[:, 0] - uv_cam[:, 0],
        "dv": uv_lidar[:, 1] - uv_cam[:, 1],
        "c_L": c_L,
        "uv_cam": uv_cam,
    }


def classify_offset(Z, du, f: float) -> dict:
    """Phép thử slide 38: fit du = a + b/Z (bình phương tối thiểu).

    Lệch xoay θ cho Δu ≈ f·tanθ không đổi theo khoảng cách (số hạng a); lệch tịnh tiến d cho Δu ≈ f·d/Z (số hạng b).
    Trả {"a_px", "b_px_m", "theta_deg" = degrees(atan(a/f)), "d_m" = b/f,
         "kind": "rotation" nếu |d| < 0,01 m, "translation" nếu |a| < 1 px, ngược lại "both"}.
    Cần ít nhất 2 khoảng cách khác nhau; ít hơn thì ném ValueError.
    """
    Z_arr = np.asarray(Z, float).reshape(-1)
    du_arr = np.asarray(du, float).reshape(-1)
    m = np.isfinite(Z_arr) & np.isfinite(du_arr) & (Z_arr > 0.0)
    Z_arr, du_arr = Z_arr[m], du_arr[m]
    if Z_arr.size < 2 or float(np.ptp(Z_arr)) < 1e-6:
        raise ValueError("Cần ít nhất 2 khoảng cách Z khác nhau")
    A = np.column_stack([np.ones_like(Z_arr), 1.0 / Z_arr])
    (a, b), *_ = np.linalg.lstsq(A, du_arr, rcond=None)
    a, b = float(a), float(b)
    f = float(f)
    theta_deg = float(np.degrees(np.arctan(a / f)))
    d_m = float(b / f)
    if abs(d_m) < 0.01:
        kind = "rotation"
    elif abs(a) < 1.0:
        kind = "translation"
    else:
        kind = "both"
    return {
        "a_px": a,
        "b_px_m": b,
        "theta_deg": theta_deg,
        "d_m": d_m,
        "kind": kind,
    }


def refine_extrinsics(log, calib: dict, init: dict | None = None,
                      span_deg: float = 0.3, span_m: float = 0.03) -> tuple[dict, dict]:
    """Ước lượng (theta, d) bằng quét lưới, cực tiểu RMS pixel trên đoạn S0.

    init: kết quả classify_offset (dùng theta_deg, d_m làm tâm lưới); None thì tự gọi pole_residuals + classify_offset.
    Lưới thô: theta trong [theta_init − span_deg, theta_init + span_deg], d trong [d_init − span_m, d_init + span_m],
    mỗi chiều 31 điểm. Sau đó quét lưới mịn 31×31 quanh điểm tốt nhất, với bước bằng 1/10 bước của lưới thô.
    Trả (calib_mới, info) với calib_mới là bản sao calib có T_B_L đã sửa theo quy ước đầu tệp,
    info = {"theta_deg", "d_m", "rms_before_px", "rms_after_px"}.
    """
    res = pole_residuals(log, calib, segment="S0")
    c_L = res["c_L"]
    uv_cam = res["uv_cam"]
    K = np.asarray(calib["K"], float)
    rms_before = float(np.sqrt(np.mean(res["du"] ** 2 + res["dv"] ** 2)))

    if init is None:
        init = classify_offset(res["Z"], res["du"], float(K[0, 0]))
    theta_init = float(init["theta_deg"])
    d_init = float(init["d_m"])

    R_old = np.asarray(calib["T_B_L"], float)[:3, :3]
    t_old = np.asarray(calib["T_B_L"], float)[:3, 3]
    T_C_B = frames.inv_T(calib["T_B_C"])

    def eval_rms(theta_deg: float, d_m: float) -> float:
        T_B_L_cand = frames.make_T(
            frames.rot_z(np.radians(theta_deg)) @ R_old,
            t_old + np.array([0.0, d_m, 0.0]),
        )
        p_C = frames.transform(frames.chain(T_C_B, T_B_L_cand), c_L)
        uv_hat, _ = camera.project(K, p_C)
        return camera.reprojection_rmse(uv_cam, uv_hat)

    def search_grid(t_center: float, d_center: float, t_half: float, d_half: float) -> tuple[float, float, float]:
        best_t, best_d, best_rms = t_center, d_center, float("inf")
        for th in np.linspace(t_center - t_half, t_center + t_half, 31):
            for dm in np.linspace(d_center - d_half, d_center + d_half, 31):
                r = eval_rms(float(th), float(dm))
                if r < best_rms:
                    best_t, best_d, best_rms = float(th), float(dm), r
        return best_t, best_d, best_rms

    best_theta, best_d, _ = search_grid(theta_init, d_init, span_deg, span_m)
    best_theta, best_d, best_rms = search_grid(best_theta, best_d, span_deg / 10.0, span_m / 10.0)

    calib_new = dict(calib)
    calib_new["T_B_L"] = frames.make_T(
        frames.rot_z(np.radians(best_theta)) @ R_old,
        t_old + np.array([0.0, best_d, 0.0]),
    )
    info = {
        "theta_deg": float(best_theta),
        "d_m": float(best_d),
        "rms_before_px": rms_before,
        "rms_after_px": float(best_rms),
    }
    return calib_new, info
