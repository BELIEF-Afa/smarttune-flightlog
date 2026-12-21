"""PX4 数据驱动「算参数」：从日志直接算出参数建议值（公式 + 证据）。

和 px4gain（速率环闭环辨识 + 模型设计）分开：这里只做「有明确公式或统计判据」的参数，
算得出才出数，算不出就写算不出（绝不猜）：

  MPC_ACC_HOR / MPC_ACC_HOR_MAX  倾斜角上限 → 可达水平加速度 g·tan(TILTMAX_AIR)；a_h 触限比例
  MPC_JERK_MAX                   轨迹加速度设定差分出的 jerk 分位 vs 限值是否真在起作用
  MPC_THR_HOVER                  悬停推力实测（EKF 估计 / 推力设定 / 四路电机均值）
  IMU_GYRO_NF0_FRQ / NF0_BW      在机 FFT 峰频聚类 → 中心频率 / 带宽；已被静态陷波覆盖就不动
  IMU_GYRO_NF1_FRQ / NF1_BW      第二个峰簇；有高率陀螺时先看陷波后该频段能量，噪声量级就不加
  IMU_GYRO_DNF_EN / IMU_GYRO_NF0_*  有效峰占比 & SNR 决定走静态还是动态陷波
  IMU_GYRO_CUTOFF                高率陀螺 20 Hz 以上能量 + 2 阶巴特沃斯衰减/相位代价 → 保持或可降

CA_ROTOR 几何、桨平衡、减震垫需要实测（臂长/夹角/重心），不在这里算。
"""

import numpy as np

G_ACC = 9.80665


def _round(v, step):
    return float(round(float(v) / step) * step)


def _armed_mask(log, t):
    a = (getattr(log, 'ds', None) or {}).get('armed')
    if a is None or not len(a.get('timestamp', [])):
        return np.ones(len(t), bool)
    ts = np.asarray(a['timestamp'], float) / 1e6
    return np.interp(t, ts, np.asarray(a['armed'], float)) > 0.5


def trajectory(log):
    """trajectory_setpoint → armed 段的水平/垂向加速度与 jerk（加速度设定差分 + 中值滤波）。"""
    ts = (getattr(log, 'ds', None) or {}).get('trajectory_setpoint')
    if ts is None or not len(ts.get('timestamp', [])):
        return None
    need = ('acceleration[0]', 'acceleration[1]', 'acceleration[2]')
    if any(k not in ts for k in need):
        return None
    t = np.asarray(ts['timestamp'], float) / 1e6
    ax = np.asarray(ts['acceleration[0]'], float)
    ay = np.asarray(ts['acceleration[1]'], float)
    az = np.asarray(ts['acceleration[2]'], float)
    m = np.isfinite(ax) & np.isfinite(ay) & np.isfinite(az) & _armed_mask(log, t)
    if m.sum() < 20:
        return None
    t, ax, ay, az = t[m], ax[m], ay[m], az[m]
    ah = np.hypot(ax, ay)
    dt = np.diff(t)
    ok = (dt > 1e-4) & (dt < 0.5)
    if ok.sum() < 10:
        return None
    jx = np.diff(ax)[ok] / dt[ok]
    jy = np.diff(ay)[ok] / dt[ok]
    jz = np.diff(az)[ok] / dt[ok]
    j = np.sqrt(jx * jx + jy * jy + jz * jz)
    if len(j) >= 5:                                   # 3 点中值滤波，压掉单点毛刺
        j = np.median(np.stack([j[:-2], j[1:-1], j[2:]]), axis=0)
    return dict(t=t, ah=ah, az=az, jerk=j, n=int(len(t)))


# ─────────────────────── 1) MPC_ACC_HOR：和倾斜角上限对齐 ───────────────────────

def acc_hor(log, traj):
    cur = log.parm.get('MPC_ACC_HOR')
    tilt = log.parm.get('MPC_TILTMAX_AIR')
    if cur is None or tilt is None or traj is None:
        return None, None
    cur, tilt = float(cur), float(tilt)
    lim = G_ACC * np.tan(np.radians(tilt))
    clamp = float(np.mean(traj['ah'] >= 0.995 * lim))
    p95 = float(np.percentile(traj['ah'], 95))
    mx = float(traj['ah'].max())
    info = dict(current=cur, tiltmax=tilt, limit=round(float(lim), 2), clamp_pct=round(100 * clamp, 1),
                p95=round(p95, 2), mx=round(mx, 2), n=traj['n'])
    if cur <= 1.05 * lim:
        info['verdict'] = 'ok'
        info['suggested'] = cur
        return None, info
    target = _round(min(cur, 0.88 * lim), 0.5)
    if target >= cur:
        target = cur
    info['suggested'] = target
    if clamp >= 0.03:
        info['verdict'] = 'clamp'
        conf = '高'
        why = (f'MPC_ACC_HOR={cur:g} 比倾斜角能给的还大：MPC_TILTMAX_AIR={tilt:g}° → 可达水平加速度 '
               f'g·tan{tilt:g}° = {lim:.2f} m/s²。armed 段 {traj["n"]} 个轨迹点里 {100 * clamp:.1f}% '
               f'的 a_h 正顶在 {lim:.2f}（被倾斜角削顶，p95={p95:.2f}、max={mx:.2f}）：规划按 {cur:g} 算、'
               f'实际只能给 {lim:.2f}，到点/刹车会超调。建议 {cur:g}→{target:g}'
               f'（0.88×{lim:.2f}，留 12% 推力余量）')
    else:
        info['verdict'] = 'above_limit'
        conf = '中'
        why = (f'MPC_ACC_HOR={cur:g} 超过倾斜角上限 g·tan({tilt:g}°)={lim:.2f} m/s²；'
               f'本趟 {traj["n"]} 个轨迹点里只有 {100 * clamp:.1f}% 顶到上限（没飞到满杆，a_h p95={p95:.2f}、'
               f'max={mx:.2f}）。参数高于物理上限，仍建议对齐到 0.88×上限≈{target:g}，'
               f'免得一靠近满杆就出现规划/实际不一致')
    sug = dict(param='MPC_ACC_HOR', current=round(cur, 2), suggested=target, reason=why, confidence=conf)
    return sug, info


# ─────────────────────── 2) MPC_JERK_MAX：限值有没有在起作用 ───────────────────────

def jerk(log, traj):
    cur = log.parm.get('MPC_JERK_MAX')
    if cur is None or traj is None or len(traj['jerk']) < 10:
        return None, None
    cur = float(cur)
    j = traj['jerk']
    p50, p95, p99 = (float(np.percentile(j, q)) for q in (50, 95, 99))
    mx = float(j.max())
    bind = float(np.mean(j >= 0.9 * cur))
    info = dict(current=cur, p50=round(p50, 1), p95=round(p95, 1), p99=round(p99, 1),
                mx=round(mx, 1), bind_pct=round(100 * bind, 1), n=int(len(j)))
    if float(np.mean(traj['ah'] >= 2.0)) < 0.02:
        # 几乎没机动的日志（轻悬停）：测不到 jerk 需求，不下结论
        info['verdict'] = 'insufficient'
        return None, info
    if bind <= 0.02 and p99 < 0.85 * cur:
        info['verdict'] = 'not_binding'
        target = max(5.0, _round(p99, 5.0))
        info['suggested'] = target
        if cur - target < 2.5:
            return None, info
        why = (f'MPC_JERK_MAX={cur:g} 基本没在约束这份日志：armed 段由 trajectory_setpoint 加速度差分'
               f'算出的 jerk p50={p50:.1f}、p95={p95:.1f}、p99={p99:.1f}、max={mx:.1f} m/s³，'
               f'碰到 0.9×限值的时间只占 {100 * bind:.1f}%（都是尖刺）。'
               f'按 p99≈{p99:.0f} 取 5 的倍数 → {target:g}（只在最陡的 ~1% 斜坡上起作用，正常飞行无感；'
               f'更保守可按 p95≈{p95:.0f} 取 {max(5.0, _round(p95, 5.0)):g}）。嫌机动肉回 {cur:g}')
        sug = dict(param='MPC_JERK_MAX', current=cur, suggested=target, reason=why, confidence='中')
        return sug, info
    info['verdict'] = 'binding' if bind > 0.02 else 'near'
    # 触限时不在这里降/升：交给 px4gain.jerk_suggest（回杆推力斜率 / 刹车延迟判据）
    return None, info


# ─────────────────────── 3) MPC_THR_HOVER：悬停推力实测中位 ───────────────────────

def hover_thrust(log, mot, traj):
    cur = log.parm.get('MPC_THR_HOVER')
    if cur is None:
        return None, None
    cur = float(cur)
    vals = []
    he = None
    try:
        vp = log.hover_estimate_valid_pct() if hasattr(log, 'hover_estimate_valid_pct') else 0.0
        he_ = log.hover_estimate() if hasattr(log, 'hover_estimate') else None
        if he_ is not None and vp >= 20.0:
            he = float(he_)
            vals.append(('EKF hover_thrust_estimate', he, vp))
    except Exception:                                   # noqa: BLE001
        he = None
    tsp = None
    ts = (getattr(log, 'ds', None) or {}).get('vehicle_thrust_setpoint')
    if ts is not None and len(ts.get('timestamp', [])) and 'xyz[2]' in ts:
        tt = np.asarray(ts['timestamp'], float) / 1e6
        tz = np.abs(np.asarray(ts['xyz[2]'], float))
        m = _armed_mask(log, tt) & np.isfinite(tz)
        if traj is not None:
            ah_i = np.interp(tt, traj['t'], traj['ah'])
            m &= ah_i < 0.5
        if m.sum() >= 20:
            tsp = float(np.median(tz[m]))
            vals.append(('vehicle_thrust_setpoint 悬停中位', tsp, None))
    mv = (mot or {}).get('hover_throttle')
    if mv:
        vals.append(('四路电机均值中位', float(mv), None))
    if not vals:
        return None, None
    med = float(np.median([v for _, v, _ in vals]))
    target = round(med, 2)
    info = dict(current=cur, measured=round(med, 3),
                he=None if he is None else round(he, 3),
                tsp=None if tsp is None else round(tsp, 3),
                motor=None if not mv else round(float(mv), 3), n_src=len(vals),
                verdict='ok', suggested=target)
    if abs(target - cur) <= 0.03:
        return None, info
    info['verdict'] = 'diff'
    src = '、'.join(f'{n} {v:.3f}' for n, v, _ in vals)
    why = (f'本日志悬停推力实测：{src}；中位 {med:.3f}，参数写 {cur:.2f}（差 {target - cur:+.2f}）。'
           f'v1.18 里 EKF 估计有效后由 hover_thrust_estimate 接管，MPC_THR_HOVER 只是收敛前的初值——'
           f'改它只让起飞最初几秒更准；按本日志取 {target:.2f}（跨日志中位约 0.55）')
    sug = dict(param='MPC_THR_HOVER', current=round(cur, 2), suggested=target, reason=why, confidence='低')
    return sug, info


# ─────────────────────── 4) 滤波：陷波 / 截止频率 ───────────────────────

def _butter2(f, fc):
    """2 阶巴特沃斯：返回 (幅值衰减 dB, 相位滞后 deg)。"""
    x = f / fc
    att = -10.0 * np.log10(1.0 + x ** 4)
    ph = (-np.degrees(np.arctan2(np.sqrt(2) * x, 1 - x * x)) if x < 1
          else -180.0 + np.degrees(np.arctan2(np.sqrt(2) * x, x * x - 1)))
    return float(att), float(ph)


def _high_rate_gyro(log):
    """高率 vehicle_angular_velocity（>150 Hz）→ 陷波+低通之后的真实频段能量。"""
    g = (getattr(log, 'ds', None) or {}).get('vehicle_angular_velocity')
    if g is None or not len(g.get('timestamp', [])) or 'xyz[0]' not in g:
        return None
    t = np.asarray(g['timestamp'], float) / 1e6
    m = _armed_mask(log, t)
    if m.sum() < 300:
        return None
    t = t[m]
    dt = float(np.median(np.diff(t)))
    if dt <= 0:
        return None
    fs = 1.0 / dt
    if fs < 150.0:                                    # 奈奎斯特 75 Hz 以下，看不到 20 Hz 以上的真实频段
        return dict(fs=round(fs, 1), ok=False)
    fs_u = float(min(fs, 400.0))
    grid = np.arange(t[0], t[-1], 1.0 / fs_u)
    if len(grid) < 400:
        return None
    out = dict(fs=round(fs, 1), fs_u=round(fs_u, 1), ok=True, axes={})
    for i, nm in enumerate(('roll', 'pitch', 'yaw')):
        x = np.degrees(np.interp(grid, t, np.asarray(g[f'xyz[{i}]'], float)[m]))
        x = x - x.mean()
        X = np.fft.rfft(x)
        f = np.fft.rfftfreq(len(x), 1.0 / fs_u)

        def band(a, b):
            Y = np.zeros_like(X)
            mk = (f >= a) & (f < b)
            Y[mk] = X[mk]
            return float(np.std(np.fft.irfft(Y, len(x))))

        out['axes'][nm] = dict(std=round(float(np.std(x)), 2), lo=round(band(0, 5), 2),
                               mid=round(band(5, 20), 2), hf=round(band(20, 0.45 * fs_u), 2))
    return out


def _tone_amp_deg(log, f_hz, fs_min=2.3):
    """高率陀螺在 f_hz 的单频幅值（deg/s，各轴取最大）；无高率数据返回 None。"""
    g = (getattr(log, 'ds', None) or {}).get('vehicle_angular_velocity')
    if g is None or not len(g.get('timestamp', [])) or 'xyz[0]' not in g:
        return None
    t = np.asarray(g['timestamp'], float) / 1e6
    m = _armed_mask(log, t)
    if m.sum() < 300:
        return None
    t = t[m]
    fs = 1.0 / float(np.median(np.diff(t)))
    if fs < fs_min * f_hz:
        return None
    fs_u = float(min(fs, 400.0))
    grid = np.arange(t[0], t[-1], 1.0 / fs_u)
    best = 0.0
    for i in range(3):
        x = np.degrees(np.interp(grid, t, np.asarray(g[f'xyz[{i}]'], float)[m]))
        x = x - x.mean()
        amp = 2.0 * abs(np.sum(x * np.exp(-2j * np.pi * f_hz * grid))) / len(x)
        best = max(best, float(amp))
    return best


def _covered(band, frq, bw):
    if not frq or float(frq) <= 0:
        return False
    lo = float(frq) - float(bw or 20.0) / 2.0
    hi = float(frq) + float(bw or 20.0) / 2.0
    return float(band['p5']) >= lo - 1e-6 and float(band['p95']) <= hi + 1e-6


def filters(log, vib=None):
    p = log.parm
    gfft = (getattr(log, 'ds', None) or {}).get('gyro_fft') or {}
    n = gfft.get('n') or 0
    bands = list(gfft.get('bands') or [])
    hz = gfft.get('hz')
    valid_frac = gfft.get('valid_frac')
    snr = gfft.get('snr_db')
    if not bands and hz:
        bands = [dict(hz=hz, p5=hz, p95=hz, share=1.0, snr=snr)]
    nf0, nf0bw = p.get('IMU_GYRO_NF0_FRQ'), p.get('IMU_GYRO_NF0_BW')
    nf1, nf1bw = p.get('IMU_GYRO_NF1_FRQ'), p.get('IMU_GYRO_NF1_BW')
    dnf = p.get('IMU_GYRO_DNF_EN')
    cut = p.get('IMU_GYRO_CUTOFF')
    info = dict(n=int(n), hz=hz, bands=bands, valid_frac=valid_frac, snr_db=snr,
                nf0=nf0, nf0_bw=nf0bw, nf1=nf1, nf1_bw=nf1bw, dnf=dnf, cutoff=cut,
                suggested=[], verdict='ok', notes=[])
    sugs = []
    prefer_static = True
    if valid_frac is not None:
        prefer_static = (float(valid_frac) < 0.85) or (snr is not None and float(snr) < 15.0)
    info['prefer_static'] = bool(prefer_static)
    if not bands:
        info['verdict'] = 'no_fft'
        info['notes'].append('日志里没有 sensor_gyro_fft（IMU_GYRO_FFT_EN 关着或没写这个数据集），定不了谐振频率')
    else:
        dnf_on = dnf is not None and int(dnf) != 0
        uncovered = []
        for b in bands:
            ok0 = _covered(b, nf0, nf0bw)
            ok1 = _covered(b, nf1, nf1bw)
            b = dict(b)
            b['by'] = 'NF0' if ok0 else ('NF1' if ok1 else None)
            b['amp_post'] = None if ok0 or ok1 else None
            uncovered.append(b)
        # 未覆盖的峰簇
        miss = [b for b in uncovered if b['by'] is None]
        if dnf_on:
            info['verdict'] = 'dnf_on'
        elif not miss:
            info['verdict'] = 'covered'
            info['covered'] = True
        elif nf0 is None or float(nf0 or 0) <= 0:
            # 一个静态陷波都没开：按稳定度决定静态 or 动态
            b = miss[0]
            frq = round(float(b['hz']))
            span = float(b['p95']) - float(b['p5'])
            bw = max(15.0, _round(span * 1.2 + 5.0, 5.0)) if span > 0 else 25.0
            if prefer_static:
                why = (f'sensor_gyro_fft {n} 个采样、主峰簇 {b["hz"]:.0f} Hz（p5–p95 {b["p5"]:.0f}–{b["p95"]:.0f}，'
                       f'占总峰 {100 * float(b["share"]):.0f}%），有效峰占比 {100 * float(valid_frac or 0):.0f}%、'
                       f'SNR 中位 {snr} dB —— 峰稳定但有效峰/SNR 不算宽裕（动态陷波会间歇失锁）。'
                       f'建议静态陷波：IMU_GYRO_NF0_FRQ={frq}（主峰簇中位）、IMU_GYRO_NF0_BW={bw:g}'
                       f'（覆盖 p5–p95 再留余量）')
                if abs(float(frq) - float(nf0 or 0)) >= 0.5:
                    sugs.append(dict(param='IMU_GYRO_NF0_FRQ', current=round(float(nf0 or 0), 1),
                                     suggested=float(frq), reason=why, confidence='高'))
                    info['suggested'].append(('IMU_GYRO_NF0_FRQ', float(frq)))
                if abs(float(bw) - float(nf0bw or 20)) >= 2.5:
                    sugs.append(dict(param='IMU_GYRO_NF0_BW', current=round(float(nf0bw or 20), 1),
                                     suggested=float(bw), reason=f'带宽 = (p95−p5)×1.2+5 取 5 的倍数（本次 p5–p95 '
                                     f'{b["p5"]:.0f}–{b["p95"]:.0f} → {bw:g}）；再窄了转速漂移会漏，再宽了白吃附近频段',
                                     confidence='高'))
                    info['suggested'].append(('IMU_GYRO_NF0_BW', float(bw)))
                others = [x for x in miss[1:] if x['share'] >= 0.05]
                if others:
                    info['notes'].append('另有峰簇 ' + '、'.join(f'{x["hz"]:.0f} Hz（占 {100 * float(x["share"]):.0f}%）' for x in others)
                                         + '；本次只治主峰簇，它们要不要加 NF1 要看陷波后陀螺能量（高率日志才判得了）')
                info['verdict'] = 'suggest_static'
            else:
                why = (f'sensor_gyro_fft {n} 个采样、主峰 {b["hz"]:.0f} Hz（p5–p95 {b["p5"]:.0f}–{b["p95"]:.0f}），'
                       f'有效峰占比 {100 * float(valid_frac or 0):.0f}%、SNR 中位 {snr} dB 够宽裕；'
                       f'而 IMU_GYRO_DNF_EN={dnf:g}、IMU_GYRO_NF0_FRQ={float(nf0 or 0):g} —— 陷波一个都没开，'
                       f'这根谐振原样进了速率环。建议 IMU_GYRO_DNF_EN 0→2（bit1=用在机 FFT 找峰）')
                sugs.append(dict(param='IMU_GYRO_DNF_EN', current=float(dnf or 0), suggested=2,
                                 reason=why, confidence='高'))
                info['suggested'] = [('IMU_GYRO_DNF_EN', 2)]
                info['verdict'] = 'suggest_dnf'
        else:
            # NF0 已开，还有没覆盖的峰簇：考虑 NF1（先看陷波后该频段能量）
            b = miss[0]
            amp = _tone_amp_deg(log, float(b['hz']))
            b['amp_post'] = None if amp is None else round(amp, 2)
            if amp is None:
                info['notes'].append(
                    f'未覆盖的峰簇 {b["hz"]:.0f} Hz（占总峰 {100 * float(b["share"]):.0f}%）不在 NF0 带宽内；'
                    f'日志没有高率陀螺（>150 Hz）可确认陷波后该频点还剩多少能量，先不加 NF1；'
                    f'要判需 SDLOG_PROFILE 高率位短飞一次')
                info['verdict'] = 'secondary_unknown'
            elif amp < 0.5:
                info['notes'].append(
                    f'未覆盖的峰簇 {b["hz"]:.0f} Hz（占总峰 {100 * float(b["share"]):.0f}%）不在 NF0 带宽内，'
                    f'但高率陀螺（陷波后）在该频点只有 {amp:.2f} deg/s（控制噪声量级）→ 不必加 NF1')
                info['verdict'] = 'ok_secondary_weak'
            elif nf1 is not None and float(nf1 or 0) <= 0:
                frq = round(float(b['hz']))
                span = float(b['p95']) - float(b['p5'])
                bw = max(10.0, _round(span * 1.2 + 3.0, 5.0)) if span > 0 else 15.0
                why = (f'NF0={float(nf0):g} Hz 没覆盖峰簇 {b["hz"]:.0f} Hz'
                       f'（p5–p95 {b["p5"]:.0f}–{b["p95"]:.0f}，占总峰 {100 * float(b["share"]):.0f}%）；'
                       + (f'高率陀螺在它上面还有 {amp:.2f} deg/s。' if amp is not None else '日志没有高率陀螺可确认能量。')
                       + f'建议加第二个静态陷波 IMU_GYRO_NF1_FRQ={frq}、IMU_GYRO_NF1_BW={bw:g}')
                sugs.append(dict(param='IMU_GYRO_NF1_FRQ', current=round(float(nf1 or 0), 1),
                                 suggested=float(frq), reason=why, confidence='中'))
                sugs.append(dict(param='IMU_GYRO_NF1_BW', current=round(float(nf1bw or 20), 1),
                                 suggested=float(bw), reason='带宽 = (p95−p5)×1.2+3，10–15 Hz 量级即可',
                                 confidence='中'))
                info['suggested'] = [('IMU_GYRO_NF1_FRQ', float(frq)), ('IMU_GYRO_NF1_BW', float(bw))]
                info['verdict'] = 'suggest_nf1'
            else:
                info['verdict'] = 'secondary_uncovered'
    info['bands'] = uncovered if bands else bands

    # ---- 截止频率：有高率陀螺才算得出高频能量 ----
    hr = _high_rate_gyro(log)
    ci = dict(cutoff=None if cut is None else float(cut), high_rate=None, verdict='unjudged')
    if hr is not None and hr.get('ok') and cut:
        cut = float(cut)
        hf_max = max(v['hf'] for v in hr['axes'].values())
        mid_max = max(v['mid'] for v in hr['axes'].values())
        tot_max = max(v['std'] for v in hr['axes'].values())
        dom = max(b['hz'] for b in bands) if bands else 140.0
        band_att = [(float(b['hz']), *_butter2(float(b['hz']), cut), *_butter2(float(b['hz']), cut - 10.0))
                    for b in bands[:3]]
        att_now, ph_now = _butter2(dom, cut)
        att_lo, ph_lo = _butter2(dom, cut - 10.0)
        att_at10, ph_at10 = _butter2(10.0, cut)
        _, ph_at10_lo = _butter2(10.0, cut - 10.0)
        ci.update(high_rate=dict(fs=hr['fs'], hf_max=round(hf_max, 2), mid_max=round(mid_max, 2),
                                 tot_max=round(tot_max, 2)),
                  band_att=[[round(float(x), 1) for x in row] for row in band_att],
                  dom_hz=round(float(dom), 0), att_now=round(att_now, 1), att_lo=round(att_lo, 1),
                  phase_now=round(ph_now, 1), phase_lo=round(ph_lo, 1),
                  phase10_now=round(ph_at10, 1), phase10_lo=round(ph_at10_lo, 1))
        if hf_max < 1.0:
            ci['verdict'] = 'keep'
            ci['note'] = (f'陷波+低通之后（高率陀螺 {hr["fs"]:.0f} Hz 记录）：20 Hz 以上合计只有 '
                          f'{hf_max:.2f} deg/s（5–20 Hz {mid_max:.2f}、总 std {tot_max:.2f}）。'
                          f'IMU_GYRO_CUTOFF {cut:g}→{cut - 10:g} Hz 在 {dom:.0f} Hz 只多压 '
                          f'{abs(att_lo) - abs(att_now):.1f} dB（{att_now:.1f}→{att_lo:.1f}），'
                          f'却让 10 Hz 相位滞后从 {ph_at10:.1f}° 增到 {ph_at10_lo:.1f}° → 保持 {cut:g}')
        elif hf_max > 2.0 and cut > 30.0:
            ci['verdict'] = 'lower'
            ci['suggested'] = cut - 5.0
            ci['note'] = (f'高率陀螺 20 Hz 以上合计 {hf_max:.2f} deg/s（总 std {tot_max:.2f}）偏大；'
                          f'可试 IMU_GYRO_CUTOFF {cut:g}→{cut - 5:g} Hz（{dom:.0f} Hz 多压 '
                          f'{abs(_butter2(dom, cut - 5.0)[0]) - abs(att_now):.1f} dB），复飞看跟踪/延迟')
            sugs.append(dict(param='IMU_GYRO_CUTOFF', current=cut, suggested=cut - 5.0,
                             reason=ci['note'], confidence='低'))
            info['suggested'].append(('IMU_GYRO_CUTOFF', cut - 5.0))
        else:
            ci['verdict'] = 'ok'
            ci['note'] = (f'高率陀螺 20 Hz 以上 {hf_max:.2f} deg/s（总 std {tot_max:.2f}）：有一点点但不到要降截止的'
                          f'程度（判据 >2 deg/s 才建议降）；保持 {cut:g} Hz')
    elif hr is not None and hr.get('ok') is False:
        ci['high_rate'] = dict(fs=hr['fs'])
        ci['verdict'] = 'unjudged'
        ci['note'] = (f'陀螺记录率 {hr["fs"]:.0f} Hz（奈奎斯特 {hr["fs"] / 2:.0f} Hz）看不到 20 Hz 以上的真实频段；'
                      f'要保持 {cut:g} Hz 还是降，需 SDLOG_PROFILE 高率位短飞一次')
    else:
        ci['verdict'] = 'unjudged'
        ci['note'] = ('没有高率 vehicle_angular_velocity，判不了 20 Hz 以上有没有能量；'
                      + (f'当前 {float(cut):g} Hz 先保持' if cut else '没有该参数'))
    info['cutoff_info'] = ci
    return sugs, info


# ─────────────────────── 入口 ───────────────────────

def compute(log, vib=None, mot=None):
    """返回 (suggestions, info)。suggestions 的字段与 px4log.suggestions 的条目一致。"""
    out = []
    info = {}
    p = getattr(log, 'parm', {}) or {}
    traj = None
    try:
        traj = trajectory(log)
    except Exception:                                   # noqa: BLE001
        traj = None
    info['traj_n'] = 0 if traj is None else traj['n']

    for key, fn in (('acc_hor', lambda: acc_hor(log, traj)),
                    ('jerk', lambda: jerk(log, traj)),
                    ('hover', lambda: hover_thrust(log, mot, traj)),
                    ('filters', lambda: filters(log, vib))):
        try:
            s, i = fn()
        except Exception as e:                          # noqa: BLE001
            info[key] = dict(error=str(e))
            continue
        info[key] = i
        if s:
            out.extend(s if isinstance(s, list) else [s])

    # MPC_POS_MODE=4 下 MPC_ACC_HOR_MAX 不生效；若和算出来的 ACC_HOR 不一致，给出「同步」的低把握建议
    ah = info.get('acc_hor') or {}
    pos_mode = p.get('MPC_POS_MODE')
    hmax = p.get('MPC_ACC_HOR_MAX')
    if ah.get('suggested') is not None and hmax is not None and pos_mode is not None \
            and int(pos_mode) == 4 and abs(float(hmax) - float(ah['suggested'])) > 0.05:
        info['acc_hor_max'] = dict(current=float(hmax), note='MPC_POS_MODE=4 下不生效（用 MPC_ACC_HOR）')
        out.append(dict(param='MPC_ACC_HOR_MAX', current=round(float(hmax), 2),
                        suggested=float(ah['suggested']), confidence='低',
                        reason=(f'MPC_POS_MODE=4（加速度模式）下 MPC_ACC_HOR_MAX 不生效（PX4 文档：mode 4 '
                                f'用 MPC_ACC_HOR）；现值 {float(hmax):g} 与算出的 MPC_ACC_HOR='
                                f'{ah["suggested"]:g} 不一致，同步只为配置一致、防止切到别的模式时又是旧值')))
    return out, info
