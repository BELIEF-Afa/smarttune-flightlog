"""PX4 .ulg 适配层。

把 ULog 里的数据整理成 analyze.py 期望的消息结构（沿用 ArduPilot 的列名），
这样质量门、振动、速率环、延迟、阶跃、PSD、事件这些通用分析可以直接复用。
所有换算（rad/s → deg/s、四元数 → 欧拉角、控制量 → 1000–2000 的 PWM 刻度）都在这里做完，
分析层不知道自己在读 PX4 日志，只有少数几处（参数表、EKF 新息定义、悬停油门口径）按 flavor 分支。

列名对照（PX4 源 → 本项目用的列名）：
    vehicle_rates_setpoint / vehicle_angular_velocity → RATE  (RDes/R/PDes/P/YDes/Y, deg/s)
    vehicle_attitude / vehicle_attitude_setpoint      → ATT   (Roll/DesRoll/Pitch/DesPitch/Yaw/DesYaw)
    vehicle_imu_status.accel_vibration_metric         → VIBE  (VibeX/Y/Z，削顶取 accel_clipping)
    actuator_motors.control[0..3]                     → RCOU  (1000+1000*c，8 路)
    battery_status                                    → BAT   (Volt/Curr/CurrTot)
    sensor_combined                                   → IMU   (GyrX/Y/Z deg/s)
    logged_messages + actuator_armed                  → MSG
    vehicle_status.nav_state                          → MODE
"""
import collections
import os
from types import SimpleNamespace

import numpy as np

from . import config

# PX4 nav_state 枚举（msg/versioned/VehicleStatus.msg，v1.18）
PX4_MODE_NAMES = {
    0: 'Manual 手动', 1: 'Altitude 定高', 2: 'Position 定点', 3: 'Mission 任务',
    4: 'Loiter 悬停', 5: 'RTL 返航', 6: 'Position Slow', 7: 'Guided Course',
    8: 'Altitude Cruise', 9: 'FREE3', 10: 'Acro 特技', 12: 'Descend 下降',
    13: 'Termination 终止', 14: 'Offboard 外部', 15: 'Stabilized 自稳',
    17: 'Takeoff 起飞', 18: 'Land 降落', 19: 'Follow 跟随', 20: 'Precision Land',
    21: 'Orbit 绕圈', 22: 'VTOL Takeoff',
}
for _i in range(8):
    PX4_MODE_NAMES[23 + _i] = f'External{_i + 1}'

VEHICLE_TYPES = {0: '未指定', 1: '多旋翼', 2: '固定翼', 3: '车船', 4: '地面站', 5: '飞艇',
                 6: '直升机', 7: '扑翼', 8: '飞艇气囊', 9: '火箭', 10: '地面履带',
                 11: 'VTOL 垂起', 12: '飞艇刚性', 13: '相机', 14: '充电桩', 15: 'FLARM',
                 16: '伺服', 17: 'ODID', 18: 'Decar', 19: '云台', 20: 'ADSB'}

# 失效保护里真正要提的位（failsafe_flags），mode_req_* 那类只是模式需求位，不算
FAILSAFE_NAMES = {
    'manual_control_signal_lost': '遥控信号丢失', 'gcs_connection_lost': '地面站断连',
    'battery_warning': '电池低电警告', 'battery_low_remaining_time': '电池剩余时间不足',
    'battery_unhealthy': '电池不健康', 'fd_critical_failure': '关键故障检测',
    'fd_esc_arming_failure': '电调解锁失败', 'fd_imbalanced_prop': '动力不平衡',
    'fd_motor_failure': '电机故障', 'fd_alt_loss': '高度丢失',
    'geofence_breached': '电子围栏越界', 'mission_failure': '任务失败',
    'wind_limit_exceeded': '风速超限', 'position_accuracy_low': '定位精度低',
    'navigator_failure': '航点导航故障', 'gnss_lost': 'GPS 丢失',
    'offboard_control_signal_lost': '外部控制信号丢失', 'home_position_invalid': '原点无效',
    'local_position_invalid': '本地位置无效', 'local_velocity_invalid': '本地速度无效',
    'global_position_invalid': '全局位置无效', 'auto_mission_missing': '任务未加载',
    'angular_velocity_invalid': '角速度无效', 'attitude_invalid': '姿态无效',
}

MSG_NOTES_PX4 = [
    ('Takeoff detected', '检测到起飞'),
    ('Landing detected', '检测到接地'),
    ('Armed by', '解锁'),
    ('Disarmed by', '上锁'),
    ('Kill engaged', 'Kill 开关被触发，动力被切断'),
    ('Flight termination', '飞行终止（Flight termination）被激活'),
    ('Failsafe', '失效保护触发'),
    ('Preflight Fail', '预检未通过（地面阶段常见）'),
    ('GPS Glitch', 'GPS 跳变'),
    ('EKF', 'EKF 解算提示'),
]


def _ds(u, name, inst=0):
    """取一个数据集的所有字段为 numpy 数组；没有就 None。"""
    for d in u.data_list:
        if d.name == name and d.multi_id == inst:
            return {k: np.asarray(v, dtype=float) for k, v in d.data.items()}
    return None


def _decode_version(rel):
    rel = int(rel or 0)
    major = (rel >> 24) & 0xFF
    minor = (rel >> 16) & 0xFF
    patch = (rel >> 8) & 0xFF
    if major == 0:
        return ''
    return f'v{major}.{minor}.{patch}'


def _q2euler(w, x, y, z):
    roll = np.degrees(np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)))
    pitch = np.degrees(np.arcsin(np.clip(2 * (w * y - z * x), -1, 1)))
    yaw = np.degrees(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
    return roll, pitch, yaw


def _runs(ts, flags):
    """把布尔序列里为真的连续段合并成 [(t0, t1)]。"""
    out = []
    on = None
    for i, f in enumerate(flags):
        if f and on is None:
            on = i
        elif not f and on is not None:
            out.append((float(ts[on]), float(ts[i - 1])))
            on = None
    if on is not None:
        out.append((float(ts[on]), float(ts[len(flags) - 1])))
    return out


def _fft_bands(F, S):
    """把有效峰频聚成若干峰簇（share/hz/p5/p95/snr）。F/S 为空返回 []。"""
    if len(F) < 10:
        return []
    F = np.asarray(F, float)
    S = np.asarray(S, float)
    lo, hi = float(F.min()), float(F.max())
    if hi - lo < 6.0:
        return [dict(hz=round(float(np.median(F)), 1), p5=round(float(np.percentile(F, 5)), 1),
                     p95=round(float(np.percentile(F, 95)), 1), share=1.0,
                     snr=round(float(np.median(S)), 1))]
    binw = 2.0
    edges = np.arange(lo - binw, hi + 2 * binw, binw)
    hist, _ = np.histogram(F, bins=edges)
    sm = np.convolve(hist.astype(float), np.array([0.25, 0.5, 0.25]), mode='same')
    centers = 0.5 * (edges[:-1] + edges[1:])
    cand = [i for i in range(1, len(sm) - 1) if sm[i] >= sm[i - 1] and sm[i] >= sm[i + 1] and sm[i] > 0]
    cand.sort(key=lambda i: -sm[i])
    peaks = []
    for i in cand:
        f = float(centers[i])
        if all(abs(f - p) >= 12.0 for p in peaks):
            peaks.append(f)
        if len(peaks) >= 5:
            break
    assign = np.full(len(F), -1)
    for j, p in enumerate(peaks):
        tol = max(8.0, 0.07 * p)
        m = (np.abs(F - p) <= tol) & (assign < 0)
        assign[m] = j
    bands = []
    for j, p in enumerate(peaks):
        m = assign == j
        if m.sum() < max(5, 0.03 * len(F)):
            continue
        fv, sv = F[m], S[m]
        bands.append(dict(hz=round(float(np.median(fv)), 1),
                          p5=round(float(np.percentile(fv, 5)), 1),
                          p95=round(float(np.percentile(fv, 95)), 1),
                          share=round(float(m.sum() / len(F)), 2),
                          snr=round(float(np.median(sv)), 1)))
    bands.sort(key=lambda b: -b['share'])
    if not bands:
        bands = [dict(hz=round(float(np.median(F)), 1), p5=round(float(np.percentile(F, 5)), 1),
                      p95=round(float(np.percentile(F, 95)), 1), share=1.0,
                      snr=round(float(np.median(S)), 1))]
    return bands


def gyro_fft_summary(u):
    """sensor_gyro_fft 的峰频 / SNR 汇总。

    PX4 在机做 FFT（IMU_GYRO_FFT_EN=1 才有）才看得到 100 Hz 以上的谐振——日志里的
    sensor_combined 只有 200 Hz，100 Hz 以上全是混叠，靠它判不出桨频峰。
    每轴取第 1 个峰（PX4 按 SNR 排序），要求 SNR ≥ 6 dB 才算数。
    """
    d = None
    for x in u.data_list:
        if x.name == 'sensor_gyro_fft':
            d = x.data
            break
    if not d or not len(d.get('timestamp', [])):
        return None
    n = len(d['timestamp'])
    freqs, snrs, allf, alls = [], [], [], []
    n_sample = 0
    for ax in 'xyz':
        k, ks = f'peak_frequencies_{ax}[0]', f'peak_snr_{ax}[0]'
        if k not in d:
            continue
        f = np.asarray(d[k], float)
        sr = np.asarray(d.get(ks, np.ones(n)), float)
        n_sample += n
        m = (f > 1.0) & (sr >= 6.0)
        m &= np.isfinite(f) & np.isfinite(sr)
        allf.append(f[m])
        alls.append(sr[m])
        if m.sum() >= max(5, n // 20):
            freqs.append(float(np.median(f[m])))
            snrs.append(float(np.median(sr[m])))
    if not freqs:
        return None
    # ---- 峰频聚类：所有轴的有效峰合在一起，2 Hz 直方图 + 平滑找峰，再归簇 ----
    # （同一架机可能同时有 ~77 Hz 与 ~142 Hz 两个家族，各轴主峰不同→只看各轴中位会误判）
    F = np.concatenate(allf) if allf else np.zeros(0)
    S = np.concatenate(alls) if alls else np.zeros(0)
    band_list = _fft_bands(F, S)
    if not band_list:
        return None
    hz_dom = band_list[0]['hz'] if band_list else float(np.median(freqs))
    return dict(n=int(n), axis_hz=[round(x, 1) for x in freqs],
                hz=round(float(hz_dom), 1),
                bands=band_list,
                valid_frac=round(float(len(F) / max(n_sample, 1)), 3),
                snr_db=round(float(np.median(S)) if len(S) else float(np.median(snrs)), 1),
                sample_rate_hz=round(float(np.median(np.asarray(d.get('sensor_sample_rate_hz', [0]), float)))),
                resolution_hz=round(float(np.median(np.asarray(d.get('resolution_hz', [0]), float))), 2))


class Log:
    """和 analyze.Log 同样的鸭子接口：by / idx / parm / t / raw / formats / t0 / t1 / duration。"""

    is_px4 = True

    def __init__(self, path):
        try:
            from pyulog import ULog
        except ImportError as e:                     # pragma: no cover
            raise RuntimeError('读 .ulg 需要 pyulog，先 pip install pyulog') from e
        self.path = path
        self.size = os.path.getsize(path)
        try:
            u = ULog(path)
        except Exception as e:                       # noqa: BLE001
            raise ValueError(f'读不了这份 .ulg：{e}') from e
        if not u.data_list:
            raise ValueError('日志里没有任何数据集')
        self.ulog = u                              # 教学页要拿全部原始数据集（含未进白名单的）
        info = dict(u.msg_info_dict or {})
        self.info = info
        self.ver = _decode_version(info.get('ver_sw_release'))
        self.sys_name = info.get('sys_name', 'PX4')
        self.firmware = f'{self.sys_name} {self.ver}'.strip() if self.ver else f'{self.sys_name}（版本未知）'
        self.board = info.get('ver_hw') or 'PX4 飞控'
        self.sys_uuid = info.get('sys_uuid', '')
        self.corruption = bool(getattr(u, 'file_corruption', False))
        self.dropouts = len(getattr(u, 'dropouts', []) or [])

        # ---- 参数 ----
        self.parm = {}
        for k, v in (u.initial_parameters or {}).items():
            try:
                self.parm[k] = float(v)
            except (TypeError, ValueError):
                self.parm[k] = v
        for ch in (getattr(u, 'changed_parameters', None) or []):
            if isinstance(ch, (tuple, list)) and len(ch) >= 3:
                try:
                    self.parm[ch[1]] = float(ch[2])
                except (TypeError, ValueError):
                    pass

        self.by = collections.defaultdict(list)
        self.col_index = {}
        self.formats = {}
        self.raw = []
        self._nrec = 0
        self.ds = {}

        # ---- 姿态（20 Hz） ----
        att = _ds(u, 'vehicle_attitude')
        if att is not None and len(att['timestamp']):
            t = att['timestamp']
            r, p, yaw = _q2euler(att['q[0]'], att['q[1]'], att['q[2]'], att['q[3]'])
            sp = _ds(u, 'vehicle_attitude_setpoint')
            if sp is not None and len(sp['timestamp']):
                ts = sp['timestamp']
                rs, ps, ys = _q2euler(sp['q_d[0]'], sp['q_d[1]'], sp['q_d[2]'], sp['q_d[3]'])
                rd = np.interp(t, ts, rs)
                pd_ = np.interp(t, ts, ps)
                yd = np.interp(t, ts, np.unwrap(np.radians(ys)) * 180 / np.pi)
            else:
                rd, pd_, yd = r, p, yaw
            rows = [(float(t[i]), 0, float(r[i]), float(rd[i]), 0.0,
                     float(p[i]), float(pd_[i]), 0.0, float(yaw[i]), float(yd[i]), 0.0)
                    for i in range(len(t))]
            self._add('ATT', ['TimeUS', 'I', 'Roll', 'DesRoll', 'RollErr', 'Pitch', 'DesPitch',
                              'PitchErr', 'Yaw', 'DesYaw', 'YawErr'], rows)

        # ---- 角速率（50 Hz） ----
        rsp = _ds(u, 'vehicle_rates_setpoint')
        gyr = _ds(u, 'vehicle_angular_velocity')
        if rsp is not None and gyr is not None and len(rsp['timestamp']):
            t = rsp['timestamp']
            tg = gyr['timestamp']
            rad2deg = 180.0 / np.pi
            rdes = rsp['roll'] * rad2deg
            pdes = rsp['pitch'] * rad2deg
            ydes = rsp['yaw'] * rad2deg
            r = np.interp(t, tg, gyr['xyz[0]']) * rad2deg
            p = np.interp(t, tg, gyr['xyz[1]']) * rad2deg
            y = np.interp(t, tg, gyr['xyz[2]']) * rad2deg
            rows = [(float(t[i]), float(rdes[i]), float(r[i]), float(pdes[i]), float(p[i]),
                     float(ydes[i]), float(y[i])) for i in range(len(t))]
            self._add('RATE', ['TimeUS', 'RDes', 'R', 'PDes', 'P', 'YDes', 'Y'], rows)

        # ---- 振动（vehicle_imu_status，1 Hz，每颗 IMU 一条；accel_vibration_metric 是标量不是三轴） ----
        rows = []
        n_imu = 0
        for inst in range(4):
            st = _ds(u, 'vehicle_imu_status', inst)
            if st is None or not len(st.get('timestamp', [])) or 'accel_vibration_metric' not in st:
                continue
            n_imu += 1
            t = st['timestamp']
            acc_v = st['accel_vibration_metric']
            clip = sum(st.get(f'accel_clipping[{i}]', np.zeros(len(t))) for i in range(3))
            rows += [(float(t[i]), inst, float(acc_v[i]), float(acc_v[i]), float(acc_v[i]), float(clip[i]))
                     for i in range(len(t))]
            self.ds.setdefault('imu_status', {})[inst] = st
        if rows:
            self._add('VIBE', ['TimeUS', 'I', 'VibeX', 'VibeY', 'VibeZ', 'Clip'], rows)
            self.n_imu = n_imu

        # ---- 在机 FFT 峰频（sensor_gyro_fft，只在 IMU_GYRO_FFT_EN=1 时写） ----
        self.ds['gyro_fft'] = gyro_fft_summary(u)

        # ---- 电机输出（actuator_motors，10 Hz → 1000–2000 伪 PWM） ----
        mot = _ds(u, 'actuator_motors')
        if mot is not None and len(mot['timestamp']):
            t = mot['timestamp']
            ctrl = []
            for i in range(12):
                k = f'control[{i}]'
                if k in mot:
                    ctrl.append(mot[k])
            if ctrl:
                arr = np.vstack(ctrl).T                     # (N, n)
                n = min(8, arr.shape[1])
                pwm = 1000.0 + 1000.0 * np.where(np.isfinite(arr[:, :n]), arr[:, :n], 0.0)
                rows = [tuple([float(t[i])] + [float(v) for v in pwm[i]]) for i in range(len(t))]
                cols = ['TimeUS'] + [f'C{j + 1}' for j in range(n)]
                self._add('RCOU', cols, rows)
                self.ds['motors'] = mot

        # ---- 电池（5 Hz） ----
        bat = _ds(u, 'battery_status')
        if bat is not None and len(bat['timestamp']):
            t = bat['timestamp']
            rows = [(float(t[i]), 0, float(bat['voltage_v'][i]), 0.0, float(bat['current_a'][i]),
                     float(bat['discharged_mah'][i])) for i in range(len(t))]
            self._add('BAT', ['TimeUS', 'I', 'Volt', 'VoltR', 'Curr', 'CurrTot'], rows)

        # ---- IMU（sensor_combined，200 Hz） ----
        sc = _ds(u, 'sensor_combined')
        if sc is not None and len(sc['timestamp']):
            t = sc['timestamp']
            g = [sc.get(f'gyro_rad[{i}]', np.zeros(len(t))) for i in range(3)]
            a = [sc.get(f'accelerometer_m_s2[{i}]', np.zeros(len(t))) for i in range(3)]
            k = 180.0 / np.pi
            rows = [(float(t[i]), 0, float(g[0][i] * k), float(g[1][i] * k), float(g[2][i] * k),
                     float(a[0][i]), float(a[1][i]), float(a[2][i])) for i in range(len(t))]
            self._add('IMU', ['TimeUS', 'I', 'GyrX', 'GyrY', 'GyrZ', 'AccX', 'AccY', 'AccZ'], rows)

        # ---- 解锁/上锁事件 → MSG ----
        arm = _ds(u, 'actuator_armed')
        if arm is not None and len(arm['timestamp']):
            t = arm['timestamp']
            st_ = (arm['armed'] > 0.5).astype(int)
            prev = None
            for i in range(len(t)):
                if prev is not None and st_[i] != prev:
                    self.by['MSG'].append((float(t[i]), 'Armed' if st_[i] else 'Disarmed'))
                prev = st_[i]
            self.ds['armed'] = arm

        # ---- 飞控打印的日志信息 → MSG ----
        for m in (u.logged_messages or []):
            txt = (getattr(m, 'message', '') or '').strip().rstrip('\x00').strip()
            if txt:
                self.by['MSG'].append((float(getattr(m, 'timestamp', 0)), txt))
        self.by['MSG'].sort(key=lambda r: r[0])

        # ---- 模式切换 → MODE（行里存 PX4 nav_state） ----
        vs = _ds(u, 'vehicle_status')
        if vs is not None and len(vs['timestamp']):
            t = vs['timestamp']
            ns = vs['nav_state'].astype(int)
            self.by['MODE'].append((float(t[0]), int(ns[0])))
            for i in range(1, len(t)):
                if ns[i] != ns[i - 1]:
                    self.by['MODE'].append((float(t[i]), int(ns[i])))
            self.ds['vehicle_status'] = vs

        # ---- 其它可能要用的原始数据 ----
        for nm in ('estimator_innovation_test_ratios', 'estimator_status', 'estimator_status_flags',
                   'hover_thrust_estimate', 'vehicle_local_position',
                   'vehicle_local_position_setpoint', 'failsafe_flags',
                   'manual_control_setpoint', 'rate_ctrl_status',
                   'autotune_attitude_control_status', 'vehicle_thrust_setpoint',
                   'trajectory_setpoint', 'vehicle_land_detected', 'vehicle_attitude',
                   'vehicle_angular_velocity'):
            d = _ds(u, nm)
            if d is not None:
                self.ds[nm] = d

        # ---- 时间基准 ----
        stamps = [rows[0][0] for rows in self.by.values() if rows]
        self.t0 = min(stamps) if stamps else 0.0
        for nm in ('RATE', 'ATT', 'IMU', 'VIBE'):
            if self.by.get(nm):
                self.t1 = self.by[nm][-1][0]
                break
        else:
            self.t1 = max(rows[-1][0] for rows in self.by.values() if rows) if stamps else 0.0
        self.time_resets = 0

        # 伪格式表：让 cmd_inspect / parse_coverage 能照常用
        for nm in self.by:
            cols = self.col_index.get(nm, [])
            self.formats[nm] = SimpleNamespace(name=nm, columns=cols, length=0)
        self.raw = [(nm, (), 0) for nm in self.by]
        if self.raw:
            last = self.raw[-1]
            self.raw[-1] = (last[0], last[1], max(0, self.size - 1))
        self._nrec = sum(len(v) for v in self.by.values())

    # ---- 和 analyze.Log 相同的接口 ----
    def _add(self, name, cols, rows):
        self.by[name] = rows
        self.formats[name] = SimpleNamespace(name=name, columns=cols, length=0)
        self.col_index[name] = {c: i for i, c in enumerate(cols)}

    def idx(self, msg, col, default=None):
        return self.col_index.get(msg, {}).get(col, default)

    def t(self, tus):
        return (tus - self.t0) / 1e6

    @property
    def duration(self):
        return (self.t1 - self.t0) / 1e6

    @property
    def mode_names(self):
        return PX4_MODE_NAMES

    # ---- 元信息 ----
    def frame_text(self):
        vt = ''
        vs = self.ds.get('vehicle_status')
        if vs is not None and len(vs.get('vehicle_type', [])):
            vt = VEHICLE_TYPES.get(int(vs['vehicle_type'][0]), str(int(vs['vehicle_type'][0])))
        auto = self.parm.get('SYS_AUTOSTART')
        bits = [b for b in (vt, f'SYS_AUTOSTART {int(auto)}' if isinstance(auto, (int, float)) else '') if b]
        return ' · '.join(bits) or '未知机型'

    def hover_estimate_valid_pct(self):
        """EKF 悬停推力估计 valid 的时间占比（%）；没有数据集返回 0。"""
        h = self.ds.get('hover_thrust_estimate')
        if h is None or not len(h.get('timestamp', [])):
            return 0.0
        v = h.get('valid')
        if v is None or not len(v):
            return 100.0
        return float(np.mean(np.asarray(v) > 0.5) * 100.0)

    def hover_estimate(self):
        """hover_thrust_estimate 里 valid=1 的中位数；没有就 None。"""
        h = self.ds.get('hover_thrust_estimate')
        if h is None or not len(h.get('timestamp', [])):
            return None
        v = h.get('hover_thrust')
        valid = h.get('valid', np.ones(len(v)))
        m = valid > 0.5
        if m.sum() < 5:
            m = np.ones(len(v), bool)
        vals = v[m]
        vals = vals[np.isfinite(vals)]
        return float(np.median(vals)) if len(vals) else None


# ───────────────────────── PX4 专用的检查 / 建议 / 结论 ─────────────────────────

def ekf_health(log):
    """用 estimator_innovation_test_ratios（PX4 的检验比，>1 表示超过闸门、该观测被拒）。"""
    d = log.ds.get('estimator_innovation_test_ratios')
    if d is None or not len(d.get('timestamp', [])):
        return None
    def _norm(keys):
        arrs = [d[k] for k in keys if k in d]
        if not arrs:
            return None
        a = np.vstack(arrs)
        return np.sqrt(np.sum(a ** 2, axis=0)) if len(arrs) > 1 else np.abs(arrs[0])
    res = {}
    for name, keys in (('vel', ('gps_hvel[0]', 'gps_hvel[1]')), ('pos', ('gps_hpos[0]', 'gps_hpos[1]')),
                       ('mag', ('mag_field[0]', 'mag_field[1]', 'mag_field[2]')),
                       ('hgt', ('baro_vpos',)), ('rng', ('rng_vpos',)),
                       ('grav', ('gravity[0]', 'gravity[1]', 'gravity[2]'))):
        a = _norm(keys)
        if a is None:
            continue
        a = a[np.isfinite(a)]
        if not len(a):
            continue
        res[f'{name}_p95'] = round(float(np.percentile(a, 95)), 2)
        res[f'{name}_over1'] = round(float(100 * np.mean(a > 1.0)), 1)
    if not res:
        return None
    fl = log.ds.get('estimator_status_flags')
    if fl is not None:
        for key, lab in (('cs_mag_hdg', 'mag_hdg'), ('cs_mag_3d', 'mag_3d'), ('cs_mag', 'mag')):
            if key in fl and len(fl[key]):
                res[f'{lab}_on'] = round(float(np.mean(fl[key] > 0.5)) * 100, 0)
    worst = max(res.get(f'{k}_p95', 0) for k in ('vel', 'pos', 'mag', 'hgt'))
    healthy = all(res.get(f'{k}_p95', 0) < 1.0 for k in ('vel', 'pos', 'mag', 'hgt'))
    grav_bad = res.get('grav_p95', 0) >= 1.0 or res.get('grav_over1', 0) > 5
    if healthy and not grav_bad:
        res['verdict'] = 'EKF 检验比都在 1 以内：GPS/磁力计/气压的观测基本都被接受，没有解算异常的证据'
    elif healthy and grav_bad:
        res['verdict'] = (f'GNSS/磁力计/气压的检验比都正常，但加速度计（gravity）检验比 p95 '
                          f'{res.get("grav_p95")}、{res.get("grav_over1")}% 的时间 >1：'
                          f'重力观测被拒多与机身振动/加速度噪声有关，先看振动与陷波')
    else:
        bits = []
        if res.get('mag_p95', 0) >= 1.0 or res.get('mag_over1', 0) > 5:
            bits.append(f'磁力计检验比 p95 {res.get("mag_p95")}，{res.get("mag_over1")}% 的时间超过闸门'
                        + (f'（罗盘航向被用了 {res.get("mag_hdg_on")}% 的时间）' if 'mag_hdg_on' in res else ''))
        if res.get('vel_p95', 0) >= 1.0 or res.get('pos_p95', 0) >= 1.0:
            bits.append(f'GPS 检验比 vel {res.get("vel_p95")} / pos {res.get("pos_p95")}')
        if res.get('hgt_p95', 0) >= 1.0 or res.get('rng_p95', 0) >= 1.0:
            bits.append(f'高度检验比 baro {res.get("hgt_p95")} / rng {res.get("rng_p95")}')
        if grav_bad:
            bits.append(f'加速度计（gravity）检验比 p95 {res.get("grav_p95")}、'
                        f'{res.get("grav_over1")}% 的时间 >1（多与振动有关）')
        res['verdict'] = ('有观测的检验比超过 1（>1 = 超过闸门、该观测被拒）：' + '；'.join(bits or [f'最大 {worst}']))
    res['kind'] = 'px4_test_ratio'
    return res


def reset_summary(log):
    """EKF 姿态/位置的重置（vehicle_attitude.quat_reset_counter、vehicle_local_position.*_reset_counter）。

    起飞/落地各重置一次是正常的；已经在天上还重置才值得报（多半是观测跳变、lane switch、
    高度源切换）。只报空中的那几次，总次数也记下来。
    """
    lp = log.ds.get('vehicle_local_position')
    if lp is None or not len(lp.get('timestamp', [])):
        return None
    ld = log.ds.get('vehicle_land_detected')
    tl = np.asarray(lp['timestamp'], float) / 1e6
    z = np.asarray(lp.get('z', np.zeros(len(tl))), float)
    tlo, lo = tl, np.zeros(len(tl))
    if ld is not None and 'landed' in ld and len(ld['timestamp']):
        tlo = np.asarray(ld['timestamp'], float) / 1e6
        lo = np.asarray(ld['landed'], float)
    out = dict(total=0, inflight=0, events=[])
    for nm, ds in (('姿态', log.ds.get('vehicle_attitude')), ('位置', lp)):
        if ds is None or not len(ds.get('timestamp', [])):
            continue
        t = np.asarray(ds['timestamp'], float) / 1e6
        for f in ('quat_reset_counter', 'xy_reset_counter', 'z_reset_counter',
                  'heading_reset_counter'):
            if f not in ds:
                continue
            v = np.asarray(ds[f]).astype(int)
            for i in np.where(np.diff(v) != 0)[0]:
                zz = float(np.interp(t[i], tl, z))
                landed = float(np.interp(t[i], tlo, lo))
                out['total'] += 1
                if landed < 0.5 and zz < -0.5:          # 已经在天上（>0.5 m）还重置
                    out['inflight'] += 1
                    out['events'].append(dict(t=round(float(t[i] - log.t0 / 1e6), 1),
                                              what=f'{nm} {f}', n=int(np.diff(v)[i]),
                                              z=round(zz, 2)))
    return out


def failsafe_events(log):
    """真正触发的失效保护：vehicle_status.failsafe 的置位区间 + 由 0 变 1 且持续 ≥1 s 的 failsafe_flags。

    注意 failsafe_flags 里 offboard_control_signal_lost / auto_mission_missing / global_position_invalid
    这类位在“根本没进过对应模式”时会一直为 1，那是“若要用就会失效”，不是失效保护被触发——
    所以只报日志里曾经是 0、后来变 1 的位。
    """
    out = []
    vs = log.ds.get('vehicle_status')
    if vs is not None and 'failsafe' in vs and len(vs['failsafe']):
        t = vs['timestamp']
        for a, b in _runs(t, vs['failsafe'] > 0.5):
            if (b - a) / 1e6 >= 0.5:
                out.append(dict(name='failsafe', label='vehicle_status.failsafe 置位',
                                t0=round(log.t(a), 1), t1=round(log.t(b), 1)))
    d = log.ds.get('failsafe_flags')
    if d is None or not len(d.get('timestamp', [])):
        return out
    t = d['timestamp']
    for k, label in FAILSAFE_NAMES.items():
        if k not in d:
            continue
        f = d[k] > 0.5
        if not f.any() or f.all():
            continue            # 一直为 1 = 该模式需求从未满足，不是新发生的失效保护
        for a, b in _runs(t, f):
            if (b - a) / 1e6 >= 1.0:
                out.append(dict(name=k, label=label, t0=round(log.t(a), 1), t1=round(log.t(b), 1)))
    return out


def hover_metrics(log):
    """静悬段指标：摇杆回中、机体基本水平的窗口里，量速率环 RMS、姿态跟踪、高度跟踪。

    判据和 ArduPilot 那套一致：速率环 RMS < 5 deg/s、姿态跟踪 < 2 deg、高度误差 < 0.1 m。
    静悬的判定优先用 manual_control_setpoint（摇杆回中 ±0.08、油门 ±0.15），没有就退回“姿态小 + 速度小”。
    """
    if getattr(log, '_hover_cache', 'unset') != 'unset':
        return log._hover_cache
    if not log.by.get('RATE') or not log.by.get('ATT'):
        log._hover_cache = None
        return None
    rate = np.array(log.by['RATE'], float)
    att = np.array(log.by['ATT'], float)
    t = rate[:, 0]
    roll = np.interp(t, att[:, 0], att[:, 2])
    pitch = np.interp(t, att[:, 0], att[:, 5])
    rdes, r = rate[:, 1], rate[:, 2]
    pdes, p = rate[:, 3], rate[:, 4]
    ok = (np.abs(roll) < 10) & (np.abs(pitch) < 10)
    mcs = log.ds.get('manual_control_setpoint')
    if mcs is not None and len(mcs.get('timestamp', [])):
        mt = mcs['timestamp']
        ok &= (np.abs(np.interp(t, mt, mcs['roll'])) < 0.08)
        ok &= (np.abs(np.interp(t, mt, mcs['pitch'])) < 0.08)
        ok &= (np.abs(np.interp(t, mt, mcs['throttle'])) < 0.15)
    else:
        ok &= (np.abs(roll) < 5) & (np.abs(pitch) < 5)
        lp = log.ds.get('vehicle_local_position')
        if lp is not None and len(lp.get('timestamp', [])):
            vz = np.interp(t, lp['timestamp'], lp['vz'])
            spd = np.hypot(np.interp(t, lp['timestamp'], lp['vx']), np.interp(t, lp['timestamp'], lp['vy']))
            ok &= (np.abs(vz) < 0.15) & (spd < 0.2)
    armed = log.ds.get('armed')
    if armed is not None and len(armed.get('timestamp', [])):
        ok &= np.interp(t, armed['timestamp'], armed['armed']) > 0.5
    ok &= (np.abs(rdes) < 15) & (np.abs(pdes) < 15)
    n = int(ok.sum())
    if n < 50:                       # 不到 1 s 的静悬，不给数
        log._hover_cache = None
        return None
    dur = float(n * np.median(np.diff(t)) / 1e6)
    out = dict(samples=n, seconds=round(dur, 1),
               rate_roll_rms=round(float(np.sqrt(np.mean((rdes[ok] - r[ok]) ** 2))), 2),
               rate_pitch_rms=round(float(np.sqrt(np.mean((pdes[ok] - p[ok]) ** 2))), 2))
    # 姿态跟踪：同一批时间点上（把静悬掩码插到 20 Hz 姿态序列）
    at_ok = (np.interp(att[:, 0], t, ok.astype(float)) > 0.5) & (np.abs(att[:, 2]) < 10) & (np.abs(att[:, 5]) < 10)
    if at_ok.sum() >= 30:
        out['att_roll_rms'] = round(float(np.sqrt(np.mean((att[at_ok, 3] - att[at_ok, 2]) ** 2))), 2)
        out['att_pitch_rms'] = round(float(np.sqrt(np.mean((att[at_ok, 6] - att[at_ok, 5]) ** 2))), 2)
    lp = log.ds.get('vehicle_local_position')
    lps = log.ds.get('vehicle_local_position_setpoint')
    if lp is not None and lps is not None and len(lps.get('timestamp', [])) and len(lp.get('timestamp', [])):
        lt = lp['timestamp']
        in_hover = np.interp(lt, t, ok.astype(float)) > 0.5
        if 'vz' in lp:
            quiet = (np.abs(lp['vz']) < 0.1) & (np.hypot(lp['vx'], lp['vy']) < 0.1)
            in_hover &= quiet
        dz = lp['z'] - np.interp(lt, lps['timestamp'], lps['z'])
        mz = in_hover & (np.abs(dz) < 1.0) & np.isfinite(dz)
        if mz.sum() > 10:
            out['alt_err_rms'] = round(float(np.sqrt(np.mean(dz[mz] ** 2))), 3)
    log._hover_cache = out
    return out


def _notch_verify_text(cutoff_info, verify_default):
    """陷波验收句：只有日志里真有高率陀螺（记录率 ≥150 Hz 且量到了 hf_max）才说能直接量剩余幅值。

    47 Hz 之类低率记录奈奎斯特只有 24 Hz，看不到 77/141 Hz 的峰，不能写「已含高率陀螺」。
    """
    _hr = (cutoff_info or {}).get('high_rate') or {}
    fs = float(_hr.get('fs') or 0)
    if fs >= 150.0 and _hr.get('hf_max') is not None:
        return (f'本日志已含高率陀螺（{fs:.0f} Hz）：陷波后的 vehicle_angular_velocity '
                f'直接量到各峰簇的剩余幅值（见上）；accel_vibration_metric 是加速度侧指标、'
                f'在机 FFT 峰是原始陀螺算的，两者都不随陀螺陷波变化，别拿它们验收')
    return verify_default


def audit(log, th, defs):
    p = log.parm
    out = []
    for ax in ('ROLL', 'PITCH'):
        P = p.get(f'MC_{ax}RATE_P'); D = p.get(f'MC_{ax}RATE_D')
        if P and D:
            ratio = D / P
            if ratio > 0.04:
                out.append(dict(level='warn',
                                text=f'MC_{ax}RATE_D / MC_{ax}RATE_P = {ratio:.3f}（默认量级 0.020）：'
                                     f'D 相对 P 偏大，会放大高频振动进入电机输出'))
    ff = p.get('MC_REF_FF')
    if ff and ff >= 0.6:
        out.append(dict(level='info',
                        text=f'MC_REF_FF = {ff:.2f}（默认 0）：≥0.6 属偏硬区间；是否真放大抖动按本日志静悬实测判'
                             f'（见参数体检「姿态环（外环）」MC_REF_FF 行 / 建议表），不按阈值一刀切'))
    alt = p.get('MPC_ALT_MODE'); ref = p.get('EKF2_HGT_REF')
    if alt is not None and ref is not None and int(alt) == 2 and int(ref) == 1:
        out.append(dict(level='info',
                        text='MPC_ALT_MODE = 2（贴地保持）+ EKF2_HGT_REF = 1（GNSS 高度）：'
                             '定高会跟着 GPS 高度和相对地面高度走，容易出现“油门回中还往上爬”'))
    if log.corruption:
        out.append(dict(level='warn', text='ULog 报文件损坏（file_corruption）：指标只覆盖能读出来的那部分时长'))
    if log.dropouts:
        out.append(dict(level='info', text=f'日志有 {log.dropouts} 次丢包（dropout）'))
    return out


def suggestions(log, th, vib, mot, att, rate, prev=None, defs=None, ranges=None, pm_version='', delay=None):
    from .analyze import vib_worst, vib_inst
    from . import px4calc
    p = log.parm
    out = []
    vw = vib_worst(vib)
    vib_bad = bool(vw) and (vw['p95'][2] > th['vibe_warn'] or vw['clip_sum'] > 0)

    if vib_bad:
        out.append(dict(param='（所有 PID 增益）', current='—', suggested='暂不改',
                        reason=f'振动指标 p95 {vw["p95"][2]:.1f} m/s²（最差 IMU{vib_inst(vib)}，'
                               f'阈值 {th["vibe_warn"]:g}）、削顶 {vw["clip_sum"]} 次；'
                               f'先把陷波/桨/电机/减震处理好再谈增益', confidence='高'))
    # ---- 数据驱动「算参数」：MPC_ACC_HOR / MPC_JERK_MAX / MPC_THR_HOVER / 陷波 ----
    csug, cinfo = px4calc.compute(log, vib=vib, mot=mot)
    log._calc_info = cinfo
    out.extend(csug)
    # 实测悬停推力（四路电机 control 均值中位）留给 px4gain 的 jerk 换算用
    if vib is not None and (mot or {}).get('hover_throttle'):
        log._hover_meas = mot['hover_throttle']
    # 速率环增益校核：辨识 → 模型设计 → （有则）autotune 校核
    sugs, info = gain_check(log, th, vib, rate, delay)
    log._gain_info = info
    # 同一参数两边都给了可执行数值：取更保守（更小）的那个，理由合并
    # （例：MPC_JERK_MAX —— px4calc 按水平轨迹 jerk p99 给一档，px4gain 按回杆推力斜率给一档；斜率判据更严时用它的）
    idx = {g['param']: k for k, g in enumerate(out) if isinstance(g.get('suggested'), (int, float))}
    for g in sugs:
        k = idx.get(g['param'])
        if k is not None and isinstance(g.get('suggested'), (int, float)):
            c = out[k]
            if float(g['suggested']) < float(c['suggested']):
                g = dict(g)
                g['reason'] = (f'{g.get("reason", "")}。另：按水平轨迹 jerk 分位（px4calc）本可给 '
                               f'{c["suggested"]:g}（见参数体检 MPC_JERK_MAX 行），取更保守的 {g["suggested"]:g}')
                out[k] = g
            continue
        out.append(g)

    return out


def gain_check(log, th, vib, rate, delay=None):
    """包一层缓存：px4gain.suggest 只跑一次（roll+pitch 辨识各要 2 段窗口，约 4 s）。"""
    if getattr(log, '_gain_cache', None) is not None:
        return log._gain_cache
    from . import px4gain
    hv = hover_metrics(log)
    from .analyze import vib_worst
    vw = vib_worst(vib)
    vib_bad = bool(vw) and (vw['p95'][2] > th['vibe_warn'] or vw['clip_sum'] > 0)
    sugs, info = px4gain.suggest(log, hv, rate, delay, th, vib_bad)
    try:
        info['extra'] = px4gain.extra_metrics(log, hv)
    except Exception:                                    # noqa: BLE001
        pass
    log._gain_cache = (sugs, info)
    return log._gain_cache


def findings(log, meta_, vib, mot, bat, att, audit_, th, rate=None, delay=None, defs=None):
    from . import analyze
    p = log.parm
    out = analyze.findings_common(log, meta_, vib, att, th, rate=rate, delay=delay)
    try:
        from . import px4gain as _g
        jm = _g.jerk_metrics(log)
    except Exception:                                   # noqa: BLE001
        jm = None
    if jm and jm.get('slew_med') is not None and jm.get('slew_med', 0) > _g.SLEW_LIMIT:
        j = p.get('MPC_JERK_MAX')
        hov, _src = _g._hover_thr(log)
        exp = (j or 0) * hov / _g.G_ACC
        _opt = jm['slew_med'] < 1.5 * _g.SLEW_LIMIT
        if jm['slew_med'] >= 0.55 * exp:
            out.append(dict(level=('info' if _opt else 'warn'),
                            title=('（可选）油门回杆推力斜率略超经验线：MPC_JERK_MAX ' + f'{j:.0f}'
                                   if _opt else '油门回杆瞬间竖向跳：MPC_JERK_MAX 放行太快'),
                            evidence=f'回杆 0.4 s 窗内推力设定最大变化率中位 {jm["slew_med"]:.2f} /s'
                                     f'（p95 {jm["slew_p95"]:.2f}），理论 jerk×hover/g = '
                                     f'{j:.0f}×{hov:.2f}/9.81 = {exp:.2f} /s；回杆推力峰峰 '
                                     f'{jm["swing_med"]:.2f} 在 {jm["swing_med"] / jm["slew_med"]:.2f} s 内走完'
                                     + (f'；松杆→开始减速 {jm["brake_onset"]:.2f} s（偏快）' if jm.get('brake_onset') is not None else '')
                                     + '。判据 2.0 /s 是本工具设的经验线，不是 PX4 规范',
                            action=('可选项：嫌回杆顿再按建议表把 MPC_JERK_MAX 降一档；'
                                    '它排在振动/陷波之后，不是这次的首要问题' if _opt else
                                    '按建议表把 MPC_JERK_MAX 降下来（它同时管竖向油门和水平刹车）；'
                                    '降到预算值后松杆刹车会稍慢一点，属正常代价')))
    elif jm and jm.get('brake_onset') is not None and jm['brake_onset'] > _g.BRAKE_ONSET_LIMIT:
        out.append(dict(level='warn', title='松杆后刹车启动偏迟',
                        evidence=f'水平松杆→开始减速的延迟中位 {jm["brake_onset"]:.2f} s（{jm["n_h"]} 次有效，判据 ≤0.4 s）；'
                                 f'回杆推力斜率仅 {jm["slew_med"]:.2f} /s，MPC_JERK_MAX={p.get("MPC_JERK_MAX", float("nan")):.0f}',
                        action='按建议表把 MPC_JERK_MAX 提一档（单步最多一倍），升完看回杆推力斜率不超过 2 /s'))
    # 陀螺陷波：按 px4calc.filters 的峰簇/覆盖判定给结论（多峰簇时不再拿「主峰」一刀切）
    calc_info = getattr(log, '_calc_info', None)
    if calc_info is None:
        try:
            from . import px4calc
            _, calc_info = px4calc.compute(log, vib=vib, mot=mot)
            log._calc_info = calc_info
        except Exception:                               # noqa: BLE001
            calc_info = {}
    gfft = log.ds.get('gyro_fft')
    fc = (calc_info or {}).get('filters') or {}
    bands = fc.get('bands') or []
    if gfft and gfft.get('hz'):
        hz0 = float(max(b['hz'] for b in bands)) if bands else float(gfft['hz'])
        _dnf = int(p.get('IMU_GYRO_DNF_EN', 0) or 0)
        _nf0 = float(p.get('IMU_GYRO_NF0_FRQ', 0) or 0)
        _nbw = float(p.get('IMU_GYRO_NF0_BW', 20) or 20)
        _nf1 = float(p.get('IMU_GYRO_NF1_FRQ', 0) or 0)
        _nbw1 = float(p.get('IMU_GYRO_NF1_BW', 20) or 20)
        verify = (f'验证方式：SDLOG_PROFILE 加高率位复飞一小段，看高率记录的 vehicle_angular_velocity '
                  f'在 {hz0:.0f} Hz 处是否被压下去；accel_vibration_metric 是加速度侧指标、'
                  f'在机 FFT 峰是原始陀螺算的，两者都不随陀螺陷波变化，别拿它们验收')
        band_s = '、'.join(f'{b["hz"]:.0f} Hz（p5–p95 {b["p5"]:.0f}–{b["p95"]:.0f}，占总峰 {100 * b["share"]:.0f}%'
                           + (f'，{b["by"]} 覆盖' if b.get('by') else '，未覆盖') + '）' for b in bands[:3])
        ev_fft = (f'sensor_gyro_fft {gfft["n"]} 个采样、SNR 中位 {gfft["snr_db"]:.0f} dB、'
                  f'有效峰占比 {100 * float(fc.get("valid_frac") or 0):.0f}%' + ('；峰簇：' + band_s if band_s else ''))
        verdict = fc.get('verdict')
        if verdict in ('suggest_static', 'suggest_dnf'):
            act = ('按建议表开静态陷波（NF0_FRQ/NF0_BW）——峰稳定但 FFT 有效峰/SNR 对动态跟踪不宽裕，'
                   '静态更可靠；' if verdict == 'suggest_static' else
                   '按建议表开动态陷波 IMU_GYRO_DNF_EN 0→2（bit1=用在机 FFT 找峰）；')
            out.append(dict(level='warn', title='陀螺有谐振峰但陷波没开（在机 FFT 实测）',
                            evidence=ev_fft + f'；IMU_GYRO_FFT_EN={int(p.get("IMU_GYRO_FFT_EN", 0) or 0)}（在算峰）但 '
                                              f'IMU_GYRO_DNF_EN={_dnf}、IMU_GYRO_NF0_FRQ={_nf0:g} —— 峰没被压',
                            action=act + verify))
        elif verdict == 'suggest_nf1':
            out.append(dict(level='warn', title='陀螺陷波只覆盖了主峰簇，第二个峰簇没压',
                            evidence=ev_fft + f'；当前 IMU_GYRO_NF0_FRQ={_nf0:g}（BW {_nbw:g}）、NF1={_nf1:g}',
                            action='按建议表加第二个静态陷波 IMU_GYRO_NF1_FRQ/NF1_BW；' + verify))
        else:
            on = '、'.join(x for x in [
                (f'IMU_GYRO_DNF_EN={_dnf}' if _dnf > 0 else ''),
                (f'IMU_GYRO_NF0_FRQ={_nf0:g} Hz（BW {_nbw:g} Hz）' if _nf0 > 0 else ''),
                (f'IMU_GYRO_NF1_FRQ={_nf1:g} Hz（BW {_nbw1:g} Hz）' if _nf1 > 0 else '')] if x)
            notes = '；'.join(fc.get('notes') or [])
            _weak = next((b for b in bands if b.get('by') is None and b.get('amp_post') is not None), None) \
                if verdict == 'ok_secondary_weak' else None
            verify_hr = _notch_verify_text(fc.get('cutoff_info'), verify)
            out.append(dict(level='info',
                            title='陀螺陷波已开，与在机 FFT 峰簇对照'
                                  + (f'（未覆盖峰簇 {_weak["hz"]:.0f} Hz 陷波后仅 {_weak["amp_post"]:.2f} deg/s，不必加 NF1）'
                                     if _weak else ''),
                            evidence=ev_fft + f'；当前已启用：{on or "无"}' + (f'；{notes}' if notes else ''),
                            action='陀螺陷波这一格不用再动。' + verify_hr))
    hv_calc = (calc_info or {}).get('hover') or {}
    hov = p.get('MPC_THR_HOVER')
    if hv_calc.get('verdict') == 'diff' and hov:
        out.append(dict(level='info', title='MPC_THR_HOVER（初值）与实测悬停推力有差，不是主因',
                        evidence=f'参数写 {hov:.2f}；实测中位 {hv_calc.get("measured"):.3f}'
                                 f'（EKF {hv_calc.get("he")}、推力设定 {hv_calc.get("tsp")}、电机均值 {hv_calc.get("motor")}）；'
                                 f'v1.18 在 EKF 估计有效（{log.hover_estimate_valid_pct():.0f}% 时间）时'
                                 f'直接拿它当悬停推力，参数只当收敛前的初值',
                        action='次要项：想对齐可按建议表改（把握 低），不改不影响定高/定点的稳；'
                               '不要把它当成手感问题的原因'))
    hv = hover_metrics(log)
    if hv:
        rr, rp = hv.get('rate_roll_rms', 0), hv.get('rate_pitch_rms', 0)
        if max(rr, rp) > 5.0:
            ff = p.get('MC_REF_FF') or 0
            if ff >= 0.6:
                act = (f'MC_REF_FF={ff:.2f} 偏大（默认 0）：姿态目标的抖动被参考模型前馈放大后灌进速率环，'
                       f'先把 MC_REF_FF 降到 0.35 复飞（见建议表），再重新分析这一条')
            elif hv.get('att_roll_rms') is not None and max(hv.get('att_roll_rms') or 0, hv.get('att_pitch_rms') or 0) > 2.0:
                act = '姿态跟踪也超 2°：先看速率环增益（见建议表）和延迟，别动位置环'
            else:
                _gate = []
                try:
                    _s, _gi = gain_check(log, th, vib, rate, delay)
                    _gate = list(_gi.get('gate_fail') or [])
                except Exception:                       # noqa: BLE001
                    _gate = []
                if _gate:
                    act = ('速率环增益辨识被硬门槛拦住（' + '；'.join(_gate) + '），本趟不给 P/D 候选值；'
                           '先按“发现与结论”里的振动/陷波项处理，复飞后再看这一条')
                else:
                    act = ('看建议表里速率环 P/D 的候选值（辨识+模型设计给出），按单步走；'
                           '若表里写「暂不改」是两段窗口辨识对不上，先按「下一步采集清单」重飞一段再分析')
            out.append(dict(level='warn', title='静悬段速率环跟踪偏大',
                            evidence=f'静悬 {hv["seconds"]} s（摇杆回中、姿态 <10°）：速率环 RMS 横滚 {rr:.1f} / '
                                     f'俯仰 {rp:.1f} deg/s（判据 <5）',
                            action=act))
        ar, ap_ = hv.get('att_roll_rms'), hv.get('att_pitch_rms')
        if ar is not None and max(ar, ap_) > 2.0:
            out.append(dict(level='warn', title='静悬段姿态跟踪误差偏大',
                            evidence=f'期望姿态与实际姿态之差 RMS：横滚 {ar}° / 俯仰 {ap_}°（判据 <2°）',
                            action='姿态环跟不上先查速率环和延迟，再看 MC_ROLL_P / MC_PITCH_P'))
        az = hv.get('alt_err_rms')
        if az is not None and az > 0.1:
            out.append(dict(level='warn', title='静悬段高度跟踪误差偏大',
                            evidence=f'静悬段时间里 本地 z − 设定 z 的 RMS = {az} m（判据 <0.1 m）',
                            action='先确认高度基准：EKF2_HGT_REF（1=GNSS 高度会漂）与 MPC_ALT_MODE（2=贴地保持会跟地形起伏）'))
    e = log.ds.get('estimator_innovation_test_ratios')
    if e is not None and len(e.get('timestamp', [])) and 'mag_field[0]' in e:
        a = np.sqrt(sum(e[f'mag_field[{i}]'] ** 2 for i in range(3)))
        ov = float(np.mean(a > 1.0)) * 100
        p95 = float(np.percentile(a, 95))
        if p95 >= 1.0 or ov > 5:
            out.append(dict(level='warn', title='磁力计检验比经常超闸门',
                            evidence=f'mag_field 检验比 p95 {p95:.2f}，{ov:.0f}% 的时间 >1（被拒）；'
                                     f'estimator_status_flags 里 cs_mag_hdg 只有 '
                                     f'{float(np.mean(log.ds["estimator_status_flags"]["cs_mag_hdg"] > 0.5)) * 100:.0f}% 的时间为 1'
                                     if log.ds.get('estimator_status_flags') is not None else
                                     f'mag_field 检验比 p95 {p95:.2f}，{ov:.0f}% 的时间 >1（被拒）',
                            action='室内/金属环境下常见，也可能是罗盘受电流干扰；航向被拒时 EKF 靠 GSF 用 GPS 速度撑，'
                                   '地面静止时航向会漂。先用日志里的磁模长~0.5 G 自检，再考虑室外重标'))
    for fs in failsafe_events(log):
        out.append(dict(level='warn', title=f'失效保护触发：{fs["label"]}',
                        evidence=f'{fs["t0"]:.0f}–{fs["t1"]:.0f} s（持续 {fs["t1"] - fs["t0"]:.0f} s）',
                        action='对照这段时间的遥控/电池/定位状态，确认是真实失效还是测试时手动切的'))
    for a in (audit_ or []):
        if a.get('level') not in ('warn', 'major'):
            continue                      # 只把要动手的项进结论；提示类留在参数体检表里
        head = a['text'].split('：')[0][:30]
        out.append(dict(level='warn',
                        title='参数体检：' + head,
                        evidence=a['text'],
                        action='按上表建议处理；这一条来自参数与日志实测的对照，不是通用规则'))
    if log.corruption:
        out.append(dict(level='warn', title='ULog 文件损坏',
                        evidence='pyulog 报 file_corruption，能读到的只是其中一部分',
                        action='用 QGC 或 MAVFTP 从 SD 卡重新拷一次原始 .ulg；SDLOG_MODE/SDLOG_BACKEND 是否写满'))
    return out
