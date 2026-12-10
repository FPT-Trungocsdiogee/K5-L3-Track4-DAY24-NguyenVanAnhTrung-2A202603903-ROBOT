"""Lời giải hợp nhất cảm biến và dự đoán trong mô phỏng 2D.

Đơn vị: mét, giây, radian. Mỗi thân hàm trong khối TODO được thay bằng
``NotImplementedError`` khi tạo bản học viên; các hàm vẫn nhập được độc lập.
"""
from __future__ import annotations

import numpy as np

from .world import hungarian_numpy, odom_cov, wrap

__all__ = [
    "ekf_predict", "beacon_update", "nis_statistic", "nees_statistic", "fuse_gyro",
    "interpolate_pose", "estimate_time_offset", "gate_and_associate", "predict_cv",
    "estimate_turn_rate", "predict_ctrv", "predict_static", "prediction_metrics",
    "innovation_whiteness", "cusum", "diagnose", "ci_heading", "retrodict", "cusum_delay",
]


def ekf_predict(x, P, ds, dtheta, cov=None):
    """Dự đoán pose Euler: tịnh tiến theo hướng đầu bước, sau đó quay.

    ``cov`` là hiệp phương sai 2×2 của (Δs, Δθ); mặc định dùng mô hình
    phương sai tăng theo quãng đường và góc quay trong ``world.odom_cov``.
    Trả pose và hiệp phương sai mới, không thay đổi đầu vào.
    """
    # BEGIN TODO 1

    # Bước 1: sao chép đầu vào để không làm thay đổi dữ liệu odometry gốc.
    x = np.asarray(x, float).copy()
    P = np.asarray(P, float).copy()
    ds, dtheta = float(ds), float(dtheta)

    # Bước 2: kiểm tra kích thước và tính hữu hạn trước khi tính toán.
    if x.shape != (3,) or P.shape != (3, 3):
        raise ValueError("pose và hiệp phương sai phải có dạng (3,) và (3, 3)")
    if not np.all(np.isfinite(x)) or not np.all(np.isfinite(P)):
        raise ValueError("pose và hiệp phương sai phải hữu hạn")
    if not np.isfinite(ds) or not np.isfinite(dtheta):
        raise ValueError("gia số odometry phải hữu hạn")
    cov = odom_cov(ds, dtheta) if cov is None else np.asarray(cov, float).copy()
    if cov.shape != (2, 2) or not np.all(np.isfinite(cov)):
        raise ValueError("hiệp phương sai odometry phải có dạng (2, 2)")

    # Bước 3: tính toán tọa độ mới từ gia số quãng đường và góc quay.
    theta = float(x[2]) #Tính góc hiện tại của robot
    c, s = np.cos(theta), np.sin(theta) #Tính cos và sin của góc hiện tại
    xp = x + np.array([ds * c, ds * s, dtheta]) #Tính pose mới
    xp[2] = float(wrap(xp[2]))

    # Bước 4: nhân hiệp phương sai bằng Jacobian chuyển động và nhiễu odometry.
    F = np.array([[1.0, 0.0, -ds * s],
                  [0.0, 1.0, ds * c],
                  [0.0, 0.0, 1.0]])
    G = np.array([[c, 0.0], [s, 0.0], [0.0, 1.0]])
    Pp = F @ P @ F.T + G @ cov @ G.T #Tính hiệp phương sai mới
    Pp = (Pp + Pp.T) / 2.0 #Đảm bảo hiệp phương sai đối xứng

    return xp, Pp
    # END TODO 1


def beacon_update(x, P, z, beacon, R):
    """Cập nhật range–bearing tới beacon, wrap innovation và dùng dạng Joseph.

    Trả ``(x_mới, P_mới, innovation, S)``; không thực hiện gating để NIS
    còn phản ánh cả các innovation lớn. Beacon trùng pose không có bearing.
    """
    # BEGIN TODO 2
    # Bước 1: chuyển dữ liệu đầu vào sang mảng NumPy độc lập.
    x = np.asarray(x, float).copy()
    P = np.asarray(P, float).copy()
    z = np.asarray(z, float)
    beacon = np.asarray(beacon, float)
    R = np.asarray(R, float)

    # Kiểm tra kích thước và tính hữu hạn của các đầu vào.
    if x.shape != (3,) or P.shape != (3, 3) or z.shape != (2,) or beacon.shape != (2,) or R.shape != (2, 2):
        raise ValueError("kích thước pose, đo beacon hoặc hiệp phương sai không hợp lệ")
    if not all(np.all(np.isfinite(v)) for v in (x, P, z, beacon, R)):
        raise ValueError("thành phần EKF beacon phải hữu hạn")

    # Bước 2: tính khoảng cách và bearing dự kiến tới beacon.
    dx, dy = beacon - x[:2]
    q = float(dx * dx + dy * dy)
    r = float(np.sqrt(q))
    if r < 1e-9:
        nu = np.zeros(2)
        S = R.copy()
        return x.copy(), P.copy(), nu, S
    zhat = np.array([r, wrap(np.arctan2(dy, dx) - x[2])])
    nu = np.array([z[0] - zhat[0], float(wrap(z[1] - zhat[1]))])

    # Bước 3: xây ma trận quan sát và hiệp phương sai innovation.
    H = np.array([[-dx / r, -dy / r, 0.0],
                  [dy / q, -dx / q, -1.0]])
    S = H @ P @ H.T + R
    S = (S + S.T) / 2.0

    # Bước 4: tính gain Kalman và cập nhật pose.
    K = np.linalg.solve(S, H @ P).T
    xm = x + K @ nu
    xm[2] = float(wrap(xm[2]))

    # Bước 5: cập nhật hiệp phương sai bằng công thức Joseph.
    I_KH = np.eye(3) - K @ H
    Pm = I_KH @ P @ I_KH.T + K @ R @ K.T
    Pm = (Pm + Pm.T) / 2.0

    return xm, Pm, nu, S
    # END TODO 2


def nis_statistic(nu, S):
    """Tính νᵀS⁻¹ν; bearing của innovation đã được wrap ở bước cập nhật."""
    # BEGIN TODO 2

    # Bước 1: chuyển đổi innovation và covariance sang mảng NumPy.
    nu = np.asarray(nu, float)
    S = np.asarray(S, float)

    # Kiểm tra kích thước và tính hữu hạn của innovation và covariance.
    if nu.ndim != 1 or S.shape != (len(nu), len(nu)):
        raise ValueError("innovation và hiệp phương sai không khớp")
    if not np.all(np.isfinite(nu)) or not np.all(np.isfinite(S)):
        raise ValueError("NIS cần dữ liệu hữu hạn")
    
    # Bước 2: tính khoảng cách Mahalanobis dùng toàn bộ covariance.
    return float(nu @ np.linalg.solve(S, nu))
    # END TODO 2


def nees_statistic(error, P):
    """Tính NEES pose ba chiều sau khi đưa sai số hướng về [−π, π)."""
    # BEGIN TODO 2
    # Bước 1: wrap sai số hướng vào chu kỳ góc chuẩn.
    error = np.asarray(error, float).copy()
    P = np.asarray(P, float)

    # Kiểm tra kích thước và tính hữu hạn của sai số và hiệp phương sai.
    if error.shape != (3,) or P.shape != (3, 3):
        raise ValueError("sai số và hiệp phương sai NEES phải có dạng (3,) và (3, 3)")
    error[2] = float(wrap(error[2]))
    
    # Bước 2: tính NEES bằng Mahalanobis ba chiều.
    return float(error @ np.linalg.solve(P, error))
    # END TODO 2


def fuse_gyro(odom, gyro, use_gyro=True):
    """Giữ Δs bánh xe, tích phân gyro nội suy trên mỗi khoảng [t−dt, t].

    Tích phân hình thang dùng các mẫu ở trong khoảng và hai đầu nội suy.
    Phương sai được truyền qua trọng số của chính các mẫu gyro độc lập,
    kể cả khi hai đầu dùng chung một mẫu. ``use_gyro=False`` sao chép odometry.
    """
    # BEGIN TODO 3
    # Bước 1: sao chép và kiểm tra dữ liệu odometry, gyro.
    out = []
    gyro_t = np.asarray(gyro["t"], float)
    gyro_rate = np.asarray(gyro["rate"], float)
    variance = float(gyro["variance"])
    if gyro_t.ndim != 1 or gyro_rate.shape != gyro_t.shape or len(gyro_t) == 0:
        raise ValueError("mẫu gyro không hợp lệ")
    if not np.all(np.isfinite(gyro_t)) or not np.all(np.isfinite(gyro_rate)) or not np.isfinite(variance) or variance < 0:
        raise ValueError("dữ liệu gyro phải hữu hạn")
    
    # Bước 2: xử lý từng khoảng odometry.
    for old in odom:
        new = dict(old) #Sao chép dữ liệu odometry cũ sang mới
        new["cov"] = np.array(old["cov"], float).copy() 
        if not use_gyro:
            out.append(new)
            continue
        # Bước 3: dựng lưới thời gian gồm hai đầu và các mẫu gyro bên trong.
        t1 = float(old["t"])
        dt = float(old["dt"])
        t0 = t1 - dt
        grid = np.unique(np.r_[t0, gyro_t[(gyro_t > t0) & (gyro_t < t1)], t1])
        rates = np.interp(grid, gyro_t, gyro_rate)
        # Bước 4: tính trọng số hình thang cho từng mẫu.
        trapezoid = np.zeros(len(grid))
        if len(grid) >= 2:
            for k in range(len(grid) - 1):
                trapezoid[k] += (grid[k + 1] - grid[k]) / 2.0
                trapezoid[k + 1] += (grid[k + 1] - grid[k]) / 2.0
        weights = np.zeros(len(gyro_t))
        for k, point in enumerate(grid):
            exact = np.flatnonzero(gyro_t == point)
            if exact.size:
                weights[exact[0]] += trapezoid[k]
                continue
            right = int(np.searchsorted(gyro_t, point))
            if right == 0:
                weights[0] += trapezoid[k]
            elif right == len(gyro_t):
                weights[-1] += trapezoid[k]
            else:
                left = right - 1
                span = gyro_t[right] - gyro_t[left]
                alpha = (point - gyro_t[left]) / span if span != 0 else 0.0
                weights[left] += trapezoid[k] * (1.0 - alpha)
                weights[right] += trapezoid[k] * alpha
        # Bước 5: tích phân góc và truyền phương sai qua trọng số gyro.
        new["dtheta"] = float(np.dot(weights, gyro_rate))
        cov = new["cov"]
        if cov.shape != (2, 2):
            raise ValueError("hiệp phương sai odometry phải có dạng (2, 2)")
        cov[1, 1] += float(variance * np.dot(weights, weights))
        cov = (cov + cov.T) / 2.0
        new["cov"] = cov
        out.append(new)
    return out
    # END TODO 3


def interpolate_pose(times, poses, t, nearest=False):
    """Nội suy vị trí tuyến tính, hướng theo cung ngắn; kẹp ngoài miền.

    ``nearest=True`` chọn mẫu gần nhất; khi bằng nhau chọn mẫu trước.
    """
    # BEGIN TODO 4
    # Bước 1: kiểm tra dữ liệu thời gian, pose và thời điểm truy vấn.
    times = np.asarray(times, float)
    poses = np.asarray(poses, float)
    t = float(t)
    if times.ndim != 1 or poses.ndim != 2 or poses.shape[0] != len(times) or poses.shape[1] != 3:
        raise ValueError("thời gian và pose không khớp")
    if len(times) == 0 or not np.all(np.isfinite(times)) or not np.all(np.isfinite(poses)) or not np.isfinite(t):
        raise ValueError("dữ liệu nội suy pose phải hữu hạn")
    if np.any(np.diff(times) < 0):
        raise ValueError("thời gian pose phải tăng hoặc không giảm")
    # Bước 2: xử lý trường hợp một mẫu duy nhất.
    if len(times) == 1:
        return poses[0].copy()
    # Bước 3: nếu yêu cầu mẫu gần nhất, so khoảng cách hai biên.
    if nearest:
        right = int(np.searchsorted(times, t, side="left"))
        if right == 0:
            index = 0
        elif right == len(times):
            index = len(times) - 1
        else:
            left = right - 1
            index = left if t - times[left] <= times[right] - t else right
        return poses[index].copy()
    # Bước 4: kẹp thời điểm ra ngoài miền dữ liệu.
    if t <= times[0]:
        return poses[0].copy()
    if t >= times[-1]:
        return poses[-1].copy()
    # Bước 5: nội suy tuyến tính vị trí và nội suy heading theo cung ngắn.
    right = int(np.searchsorted(times, t, side="right"))
    left = right - 1
    span = times[right] - times[left]
    alpha = (t - times[left]) / span if span > 0 else 0.0
    out = poses[left].copy()
    out[:2] = poses[left, :2] + alpha * (poses[right, :2] - poses[left, :2])
    out[2] = float(wrap(poses[left, 2] + alpha * wrap(poses[right, 2] - poses[left, 2])))
    return out
    # END TODO 4


def estimate_time_offset(data, taus=None):
    """Quét τ từ 0 đến 200 ms, trừ τ khỏi timestamp LiDAR và chấm NIS.

    Chỉ dùng odometry, beacon đã biết và số đo trước giây 18 của lượt 60 s,
    trước cửa sổ lỗi giữa lượt chạy và gồm lượt rẽ đầu để nhận dạng offset.
    Mỗi ứng viên chạy lại EKF tại thời điểm scan,
    chọn NIS trung bình nhỏ nhất (không gating). NIS/dof gần 1 dùng để
    kiểm nhất quán; chọn theo khoảng cách tới 1 có thể chọn sai offset khi
    nhiễu hữu hạn làm mọi ứng viên có NIS/dof dưới 1. Khác cách chọn
    «bản đồ sắc nét nhất» của ``time_offset.py`` đếm ô bị chiếm, cách này
    cần beacon và mô hình hiệp phương sai nhưng không cần dựng bản đồ.
    Không đọc ground truth, nhãn lỗi hoặc offset ẩn.
    """
    # BEGIN TODO 4
    # Bước 1: tạo và kiểm tra các ứng viên offset.
    candidates = np.linspace(0.0, 0.2, 21) if taus is None else np.asarray(taus, float)
    candidates = candidates.reshape(-1)
    if len(candidates) == 0 or not np.all(np.isfinite(candidates)) or np.any(candidates < 0) or np.any(candidates > 0.2):
        raise ValueError("ứng viên offset phải thuộc [0; 0,2] giây")
    odom = data["odom"]
    initial_x = np.asarray(data["initial_pose"], float)
    initial_P = np.asarray(data["initial_cov"], float)
    beacons = np.asarray(data["beacons"], float)
    scans = data["scans"]
    best_tau, best_nis = None, float("inf")
    # Bước 2: chạy lại EKF cho từng ứng viên offset.
    for tau in candidates:
        x, P = initial_x.copy(), initial_P.copy()
        cursor = 0.0
        odom_index = 0
        nis_values = []
        adjusted = sorted(((float(scan["t"]) - float(tau), j, scan)
                           for j, scan in enumerate(scans)), key=lambda item: (item[0], item[1]))
        for st, _, scan in adjusted:
            if st < cursor - 1e-12 or st > 18.0:
                continue
            # Bước 3: chia bước odometry tới thời điểm scan hiện tại.
            while odom_index < len(odom) and float(odom[odom_index]["t"] - odom[odom_index]["dt"]) + 1e-12 < st:
                o = odom[odom_index]
                start = float(o["t"] - o["dt"])
                fraction = max(0.0, (o["t"] - max(cursor, start)) / o["dt"])
                if fraction > 0:
                    x, P = ekf_predict(x, P, float(o["ds"]) * fraction,
                                       float(o["dtheta"]) * fraction, np.asarray(o["cov"], float) * fraction)
                cursor = float(o["t"])
                odom_index += 1
            while odom_index < len(odom):
                o = odom[odom_index]
                start = float(o["t"] - o["dt"])
                end = float(o["t"])
                if st > end + 1e-12:
                    fraction = max(0.0, (end - max(cursor, start)) / o["dt"])
                    if fraction > 0:
                        x, P = ekf_predict(x, P, float(o["ds"]) * fraction,
                                           float(o["dtheta"]) * fraction, np.asarray(o["cov"], float) * fraction)
                    cursor = end
                    odom_index += 1
                    continue
                fraction = max(0.0, (st - max(cursor, start)) / o["dt"])
                if fraction > 0:
                    x, P = ekf_predict(x, P, float(o["ds"]) * fraction,
                                       float(o["dtheta"]) * fraction, np.asarray(o["cov"], float) * fraction)
                cursor = st
                break
            # Bước 4: cập nhật mỗi beacon có trong scan.
            for bid, z in zip(scan["beacon_ids"], scan["z"]):
                x, P, nu, S = beacon_update(x, P, z, beacons[int(bid)], scan["R"])
                nis_values.append(nis_statistic(nu, S))
        # Bước 5: so NIS trung bình để chọn offset tốt nhất.
        mean_nis = float(np.mean(nis_values)) if nis_values else float("inf")
        if mean_nis < best_nis:
            best_nis, best_tau = mean_nis, float(tau)
    if best_tau is None:
        return float(candidates[0])
    return best_tau
    # END TODO 4


def gate_and_associate(cost, gate=9.21):
    """Ghép track–detection bằng chi bình phương rồi Hungarian.

    ``cost`` là NIS; chỉ giá trị hữu hạn, không âm và ≤ ``gate`` được ghép.
    Dummy riêng cho mỗi hàng giúp tối đa số cặp hợp lệ trước khi giảm chi phí.
    Trả danh sách cặp chỉ số và hai danh sách chưa ghép, kể cả ma trận rỗng.
    """
    # BEGIN TODO 5
    # Bước 1: kiểm tra ma trận chi phí và kích thước kết quả.
    c = np.asarray(cost, float)
    if c.ndim != 2:
        raise ValueError("chi phí phải là ma trận hai chiều")
    n, m = c.shape
    rows = list(range(n))
    cols = list(range(m))
    if n == 0 or m == 0:
        return [], rows, cols
    if not np.isfinite(gate) or gate < 0:
        raise ValueError("ngưỡng gate không hợp lệ")

    # Bước 2: loại các chi phí âm, vô hạn hoặc vượt gate.
    masked = np.where(np.isfinite(c) & (c >= 0) & (c <= gate), c, 1e6)
    # Bước 3: ghép cặp toàn cục bằng Hungarian.
    er, ec = hungarian_numpy(masked)
    pairs = []
    matched_rows, matched_cols = set(), set()
    # Bước 4: giữ lại chỉ các cặp hợp lệ và thu thập phần tử chưa ghép.
    for i, j in zip(er, ec):
        if i < n and j < m:
            value = c[i, j]
            if np.isfinite(value) and value >= 0 and value <= gate:
                pairs.append((int(i), int(j)))
                matched_rows.add(int(i))
                matched_cols.add(int(j))
    unmatched_rows = [i for i in range(n) if i not in matched_rows]
    unmatched_cols = [j for j in range(m) if j not in matched_cols]
    return pairs, unmatched_rows, unmatched_cols
    # END TODO 5


def predict_cv(x4, times):
    """Dự đoán vị trí với trạng thái [x, y, vx, vy] và horizon tính bằng giây."""
    # BEGIN TODO 6
    # Bước 1: kiểm tra trạng thái và các horizon dự đoán.
    x4 = np.asarray(x4, float)
    times = np.asarray(times, float)
    if x4.shape != (4,) or not np.all(np.isfinite(x4)):
        raise ValueError("trạng thái CV phải có dạng (4,) và hữu hạn")
    if times.ndim != 1 or not np.all(np.isfinite(times)):
        raise ValueError("horizon CV phải là vector hữu hạn")
    # Bước 2: nội suy tuyến tính vị trí theo vận tốc hằng.
    return x4[:2][None, :] + times[:, None] * x4[2:][None, :]
    # END TODO 6


def estimate_turn_rate(history):
    """Ước lượng ω bằng hồi quy góc vận tốc đã unwrap của lịch sử track.

    Bỏ các mẫu đứng yên vì hướng của vận tốc gần không không xác định.
    """
    # BEGIN TODO 6
    # Bước 1: loại lịch sử rỗng hoặc lịch sử không xác định hướng.
    if not history:
        return 0.0
    times, angles = [], []
    for item in history:
        if not isinstance(item, (tuple, list)) or len(item) != 2:
            continue
        t, state = float(item[0]), np.asarray(item[1], float)
        if state.size < 4:
            continue
        vx, vy = float(state[2]), float(state[3])
        if np.hypot(vx, vy) < 1e-6 or not np.isfinite(t):
            continue
        times.append(t)
        angles.append(float(np.arctan2(vy, vx)))
    # Bước 2: unwrap góc và sắp xếp theo thời gian.
    if len(times) < 2:
        return 0.0
    t = np.asarray(times, float)
    a = np.unwrap(np.asarray(angles, float))
    order = np.argsort(t)
    t, a = t[order], a[order]
    if len(np.unique(t)) < 2:
        return 0.0
    # Bước 3: hồi quy tuyến tính để lấy vận tốc góc.
    design = np.vstack([np.ones(len(t)), t]).T
    slope = np.linalg.lstsq(design, a, rcond=None)[0][1]
    return float(slope) if np.isfinite(slope) else 0.0
    # END TODO 6


def predict_ctrv(x4, times, omega=0.0):
    """Dự đoán quay đều; giới hạn ω→0 liên tục với mô hình CV."""
    # BEGIN TODO 6
    # Bước 1: kiểm tra trạng thái, horizon và vận tốc góc.
    x4 = np.asarray(x4, float)
    times = np.asarray(times, float)
    omega = float(omega)
    if x4.shape != (4,) or not np.all(np.isfinite(x4)):
        raise ValueError("trạng thái CTRV phải có dạng (4,) và hữu hạn")
    if times.ndim != 1 or not np.all(np.isfinite(times)) or not np.isfinite(omega):
        raise ValueError("horizon hoặc vận tốc góc CTRV không hợp lệ")
    # Bước 2: giới hạn gần 0 bằng mô hình CV liên tục.
    if abs(omega) < 1e-8:
        return predict_cv(x4, times)
    # Bước 3: tính cung chuyển động quay đều ở từng horizon.
    a = omega * times
    vx, vy = x4[2], x4[3]
    px = x4[0] + (vx * np.sin(a) + vy * (np.cos(a) - 1.0)) / omega
    py = x4[1] + (vx * (1.0 - np.cos(a)) + vy * np.sin(a)) / omega
    return np.column_stack((px, py))
    # END TODO 6


def predict_static(x4, times):
    """Baseline giữ nguyên vị trí hiện tại ở mọi horizon."""
    # BEGIN TODO 6
    # Bước 1: kiểm tra trạng thái và các mốc thời gian.
    x4 = np.asarray(x4, float)
    times = np.asarray(times, float)
    if x4.shape != (4,) or times.ndim != 1:
        raise ValueError("trạng thái hoặc horizon static không hợp lệ")
    if not np.all(np.isfinite(x4)) or not np.all(np.isfinite(times)):
        raise ValueError("dữ liệu static phải hữu hạn")
    # Bước 2: nhân bản vị trí hiện tại cho toàn bộ horizon.
    return np.tile(x4[:2], (len(times), 1))
    # END TODO 6


def prediction_metrics(pred, gt, miss_threshold=0.5):
    """Trả ADE, FDE và miss theo sai số cuối quỹ đạo vượt ngưỡng mét.

    Chấp nhận một quỹ đạo N×2 hoặc một lô B×N×2; kết quả lấy trung bình lô.
    """
    # BEGIN TODO 6
    # Bước 1: chuẩn hoá và kiểm tra dữ liệu dự đoán/ground truth.
    pred = np.asarray(pred, float)
    gt = np.asarray(gt, float)
    if pred.ndim not in (2, 3) or gt.shape != pred.shape or pred.shape[-1] != 2:
        raise ValueError("dự đoán và ground truth phải có dạng N×2 hoặc B×N×2")
    if not np.all(np.isfinite(pred)) or not np.all(np.isfinite(gt)):
        raise ValueError("metric dự đoán cần dữ liệu hữu hạn")
    if not np.isfinite(miss_threshold) or miss_threshold < 0:
        raise ValueError("ngưỡng miss không hợp lệ")
    if pred.ndim == 2:
        pred, gt = pred[None, ...], gt[None, ...]
    # Bước 2: tính khoảng cách từng mẫu và trung bình ADE/FDE.
    errors = np.linalg.norm(pred - gt, axis=-1)
    ade = float(np.mean(errors))
    fde = float(np.mean(errors[:, -1]))
    miss = bool(np.mean(errors[:, -1] > miss_threshold) > 0.5)
    return {"ade": ade, "fde": fde, "miss": miss}
    # END TODO 6


def innovation_whiteness(nu, max_lag=20):
    """Tự tương quan chuẩn hoá sau trừ trung bình, không gồm lag 0.

    Với vector innovation, mỗi kênh được chuẩn hoá riêng rồi lấy trung bình
    tương quan. Dải tham chiếu ±1,96/√N; FAIL khi ít nhất 4/20 lag vượt dải.
    Chuỗi hằng có tương quan bằng 0. Đây là kiểm tra mô phỏng, không là chứng
    minh độc lập thống kê cho dữ liệu đã qua gating.
    """
    # BEGIN TODO 7
    # Bước 1: chuẩn hoá chuỗi thành vector hoặc nhiều kênh.
    nu = np.asarray(nu, float)
    max_lag = int(max_lag)
    if nu.ndim == 1:
        nu = nu[:, None]
    if nu.ndim != 2 or nu.shape[0] == 0 or max_lag < 1:
        raise ValueError("chuỗi innovation không hợp lệ")
    if not np.all(np.isfinite(nu)):
        raise ValueError("innovation phải hữu hạn")
    n = nu.shape[0]
    max_lag = min(max_lag, n - 1)
    if max_lag < 1:
        return {"autocorrelation": np.zeros(0), "outside": 0, "fraction_outside": 0.0,
                "fail": False, "band": 1.96 / np.sqrt(n)}
    # Bước 2: trừ trung bình và chuẩn hoá từng kênh độc lập.
    normalized = []
    for j in range(nu.shape[1]):
        channel = nu[:, j]
        channel = channel - np.mean(channel)
        scale = float(np.dot(channel, channel))
        normalized.append(channel / np.sqrt(scale) if scale > 1e-15 else np.zeros(n))
    # Bước 3: tính tương quan cho từng lag từ 1 đến max_lag.
    corr = np.zeros(max_lag)
    for lag in range(1, max_lag + 1):
        lag_values = []
        for channel in normalized:
            lag_values.append(float(np.dot(channel[:-lag], channel[lag:])))
        corr[lag - 1] = float(np.mean(lag_values))
    # Bước 4: đếm lag vượt dải tham chiếu ±1,96/√N.
    band = 1.96 / np.sqrt(n)
    outside = int(np.count_nonzero(np.abs(corr) > band))
    return {"autocorrelation": corr, "outside": outside,
            "fraction_outside": float(outside / max_lag),
            "fail": bool(outside >= 4), "band": float(band)}
    # END TODO 7


def cusum(scores, nu=0.5, h=4.5):
    """CUSUM một phía g←max(0,g+s−ν); báo động tại mọi mẫu g>h."""
    # BEGIN TODO 7
    # Bước 1: kiểm tra điểm đầu vào và tham số CUSUM.
    scores = np.asarray(scores, float)
    if scores.ndim != 1 or not np.all(np.isfinite(scores)):
        raise ValueError("điểm CUSUM phải là vector hữu hạn")
    if not np.isfinite(nu) or not np.isfinite(h):
        raise ValueError("tham số CUSUM phải hữu hạn")
    g = np.zeros(len(scores))
    alarms = np.zeros(len(scores), dtype=bool)
    current = 0.0
    # Bước 2: cập nhật tích luỹ CUSUM từng mẫu.
    for i, score in enumerate(scores):
        current = max(0.0, current + float(score) - float(nu))
        g[i] = current
        alarms[i] = bool(current > h)
    return {"g": g, "alarms": alarms}
    # END TODO 7


def diagnose(diag, method="cusum", h=4.5, window=20, return_trace=False):
    """Phân loại lỗi từ residual quan sát, không đọc nhãn hoặc ground truth.

    Ước lượng mức nền bằng median/MAD trong 10 giây đầu (tối đa 1/3 lượt).
    NIS cửa sổ dùng NIS beacon hai bậc tự do để báo động, rồi dùng residual
    chuẩn hoá để định vị cảm biến. CUSUM tích luỹ từng kênh residual.
    Onset là thời điểm báo động, không phải thời điểm lỗi thật.
    ``return_trace=True`` thêm các lần chuyển từ không báo sang báo của
    từng kênh, phục vụ đếm sự kiện báo giả thay vì chỉ đếm báo đầu tiên.
    """
    # BEGIN TODO 7
    # Bước 1: kiểm tra phương pháp và kích thước toàn bộ tín hiệu.
    # Runner thí nghiệm C gọi NIS cửa sổ bằng tên "window".
    if method == "window":
        method = "nis"
    if method not in ("cusum", "nis"):
        raise ValueError("phương pháp chẩn đoán phải là cusum, nis hoặc window")
    t = np.asarray(diag["t"], float)
    if t.ndim != 1 or len(t) == 0 or not np.all(np.isfinite(t)):
        raise ValueError("thời gian chẩn đoán không hợp lệ")
    nis = np.asarray(diag["nis"], float)
    channels = ("wheel_residual", "gyro_residual", "time_residual")
    values = {key: np.asarray(diag[key], float) for key in channels}
    if nis.shape != t.shape or any(values[key].shape != t.shape for key in channels):
        raise ValueError("tín hiệu chẩn đoán phải cùng kích thước")
    if not np.all(np.isfinite(nis)) or any(not np.all(np.isfinite(values[key])) for key in channels):
        raise ValueError("tín hiệu chẩn đoán phải hữu hạn")

    # Bước 2: xác định cửa sổ nền ban đầu theo thời gian.
    duration = float(t[-1] - t[0]) if len(t) > 1 else 0.0
    base_limit = min(10.0, duration / 3.0)
    base_mask = t <= t[0] + base_limit + 1e-12
    if not np.any(base_mask):
        base_mask = np.ones(len(t), dtype=bool)

    # Bước 3: chuẩn hoá residual bằng median/MAD của nền.
    standardized = {}
    for key in channels:
        base = values[key][base_mask]
        median = float(np.median(base))
        mad = float(np.median(np.abs(base - median)))
        scale = 1.4826 * mad
        if scale < 1e-12:
            scale = max(float(np.std(base)), 1e-6)
        standardized[key] = (values[key] - median) / scale

    mapping = {"wheel_residual": "wheel_slip",
               "gyro_residual": "gyro_drift",
               "time_residual": "lidar_jump"}
    window = max(1, int(window))
    alarms = []
    events = []
    # Bước 4: áp dụng CUSUM hoặc NIS cửa sổ.
    if method == "cusum":
        nis_mean = np.full(len(t), np.nan)
        for i in range(len(t)):
            lo = max(0, i - window + 1)
            nis_mean[i] = np.mean(nis[lo:i + 1])
        nis_indices = np.flatnonzero(nis_mean > h)
        if len(nis_indices):
            i = int(nis_indices[0])
            key = max(channels, key=lambda name: abs(float(standardized[name][i])))
            alarms.append((float(t[i]), key))
        channel_alarm = {}
        if not len(nis_indices):
            for key in channels:
                post_base = standardized[key].copy()
                post_base[base_mask] = 0.0
                positive = cusum(np.maximum(0.0, post_base), h=h)
                negative = cusum(np.maximum(0.0, -post_base), h=h)
                alarm_mask = positive["alarms"] | negative["alarms"]
                alarm_mask &= np.abs(standardized[key]) >= 3.0
                channel_alarm[key] = alarm_mask
                indices = np.flatnonzero(alarm_mask)
                if len(indices):
                    onset = float(t[indices[0]])
                    alarms.append((onset, key))
        if return_trace:
            events = []
            if len(nis_indices):
                i = int(nis_indices[0])
                key = max(channels, key=lambda name: abs(float(standardized[name][i])))
                events.append({"fault": mapping[key], "onset": float(t[i])})
            else:
                for key in channels:
                    mask = channel_alarm[key]
                    transitions = np.flatnonzero(mask & np.r_[True, ~mask[:-1]])
                    for index in transitions:
                        events.append({"fault": mapping[key], "onset": float(t[index])})
    else:
        # Bước 5: định vị kênh residual có lệch lớn nhất tại báo động.
        nis_mean = np.full(len(t), np.nan)
        for i in range(len(t)):
            lo = max(0, i - window + 1)
            nis_mean[i] = np.mean(nis[lo:i + 1])
        alarm_mask = nis_mean > h
        for i in np.flatnonzero(alarm_mask):
            residual_strength = {key: abs(float(standardized[key][i])) for key in channels}
            key = max(channels, key=lambda name: residual_strength[name])
            alarms.append((float(t[i]), key))
            if return_trace:
                events.append({"fault": mapping[key], "onset": float(t[i])})

    if not alarms:
        result = {"fault": "none", "onset": None}
    else:
        # Bước 6: chọn báo động sớm nhất làm kết quả phân loại.
        onset, key = min(alarms, key=lambda item: item[0])
        result = {"fault": mapping[key], "onset": float(onset)}
    if return_trace:
        result["events"] = sorted(events, key=lambda event: event["onset"])
    return result
    # END TODO 7


def ci_heading(theta_a, var_a, theta_b, var_b):
    """Covariance intersection hai heading có tương quan chưa biết.

    Tối thiểu phương sai CI vô hướng chọn nguồn chính xác hơn; khi phương
    sai bằng nhau chọn trọng số 1/2. Nội suy góc theo cung ngắn qua ±π.
    """
    # BEGIN BONUS
    # Bước 1: kiểm tra phương sai đầu vào và khoảng hợp lệ.
    theta_a, theta_b = float(theta_a), float(theta_b)
    var_a, var_b = float(var_a), float(var_b)
    if not np.all(np.isfinite([theta_a, var_a, theta_b, var_b])):
        raise ValueError("đầu vào covariance intersection phải hữu hạn")
    if var_a < 0 or var_b < 0:
        raise ValueError("phương sai heading phải không âm")
    # Bước 2: chọn trọng số CI và tính phương sai tối thiểu.
    if var_a == var_b:
        w = 0.5
    else:
        w = var_b / (var_a + var_b)
    combined_variance = 1.0 / (w / var_a + (1.0 - w) / var_b) if var_a > 0 and var_b > 0 else min(var_a, var_b)
    difference = float(wrap(theta_b - theta_a))
    theta = float(wrap(theta_a + w * difference))
    return theta, float(combined_variance)
    # END BONUS


def retrodict(x, P, z, H, R, F, Q):
    """Cập nhật số đo trễ của mô hình tuyến tính x_hiện=F x_cũ+w.

    Khôi phục moment cũ từ F,Q; dùng hiệp phương sai chéo F P_cũ Hᵀ
    để cập nhật trực tiếp trạng thái hiện tại. Cần F khả nghịch và P−Q PSD.
    """
    # BEGIN BONUS
    # Bước 1: chuyển toàn bộ tham số sang ma trận NumPy.
    x = np.asarray(x, float)
    P = np.asarray(P, float)
    z = np.asarray(z, float)
    H = np.asarray(H, float)
    R = np.asarray(R, float)
    F = np.asarray(F, float)
    Q = np.asarray(Q, float)
    n = F.shape[0]
    if F.shape != (n, n) or P.shape != (n, n) or Q.shape != (n, n):
        raise ValueError("F, P và Q phải là các ma trận vuông cùng kích thước")
    if z.ndim != 1 or H.shape != (len(z), n) or R.shape != (len(z), len(z)):
        raise ValueError("đo trễ và ma trận quan sát không khớp")
    if not all(np.all(np.isfinite(v)) for v in (x, P, z, H, R, F, Q)):
        raise ValueError("đầu vào retrodict phải hữu hạn")
    # Bước 2: nghịch đảo F để khôi phục trạng thái và covariance cũ.
    try:
        Finv = np.linalg.inv(F)
    except np.linalg.LinAlgError as exc:
        raise ValueError("F phải khả nghịch") from exc
    Pold = Finv @ (P - Q) @ Finv.T
    Pold = (Pold + Pold.T) / 2.0
    eigenvalues = np.linalg.eigvalsh(Pold)
    if np.min(eigenvalues) < -1e-10:
        raise ValueError("P−Q phải là nửa xác định dương")
    # Bước 3: tính innovation và gain Kalman của đo trễ.
    xold = Finv @ x
    S = H @ Pold @ H.T + R
    S = (S + S.T) / 2.0
    K = np.linalg.solve(S, H @ Pold).T
    # Bước 4: cập nhật trạng thái cũ bằng Joseph rồi chiếu trở lại hiện tại.
    xold_updated = xold + K @ (z - H @ xold)
    A = np.eye(n) - K @ H
    Pold_updated = A @ Pold @ A.T + K @ R @ K.T
    Pold_updated = (Pold_updated + Pold_updated.T) / 2.0
    x_current = F @ xold_updated
    P_current = F @ Pold_updated @ F.T + Q
    P_current = (P_current + P_current.T) / 2.0
    return x_current, P_current
    # END BONUS


def cusum_delay(slopes, seed=0):
    """Đo độ trễ CUSUM trên mô phỏng residual chuẩn hoá trôi tuyến tính.

    Lỗi bắt đầu ở 10 s, lấy mẫu 10 Hz trong 120 s; dùng chung nhiễu cho
    các dốc để so sánh công bằng. Không phát hiện trả độ trễ vô cực.
    """
    # BEGIN BONUS
    # Bước 1: kiểm tra các dốc trôi và tạo nhiễu chung tái lập.
    slopes = np.asarray(slopes, float)
    if slopes.ndim != 1 or not np.all(np.isfinite(slopes)):
        raise ValueError("dốc CUSUM phải là vector hữu hạn")
    rng = np.random.default_rng(int(seed))
    t = np.arange(0.0, 120.0 + 0.1, 0.1)
    noise = rng.normal(0.0, 1.0, len(t))
    delay = np.zeros(len(slopes), dtype=float)
    # Bước 2: mô phỏng từng dốc, dùng cùng chuỗi nhiễu.
    for i, slope in enumerate(slopes):
        residual = slope * np.maximum(0.0, t - 10.0) + noise
        result = cusum(residual, nu=0.5, h=4.5)
        indices = np.flatnonzero(result["alarms"])
        if len(indices):
            delay[i] = max(0.0, float(t[indices[0]] - 10.0))
        else:
            delay[i] = float(t[-1] - 10.0)
    return {"slopes": slopes.copy(), "delay": delay}
    # END BONUS
