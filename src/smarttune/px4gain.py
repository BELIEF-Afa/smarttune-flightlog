"""PX4 速率环增益建议：闭环辨识 → 对照模型设计 → （有则）autotune 校核。

三源缺一不出数值（缺 autotune 数据时只给「候选 + 把握=中」并注明未过第三方校核）：
  1) 辨识  identify_axis()  用日志里真实打杆数据闭环拟合被控对象 K/(s(1+τs))（R² 门槛 0.85）
  2) 设计  design_axis()    用辨识模型 + PX4 速率环控制律（P + I/s + D·s/(1+s·Td)，2 ms 延迟）
                            在 PM≥55°、灵敏度峰≤1.4、阶跃超调≤5% 下取 ITAE 最小的 P/I/D
  3) 校核  autotune 数据集 autotune_attitude_control_status 的 kc/ki/kd（若日志里有）偏差 >30% 不出数值

门（任一不过 = 现在不该动增益）：振动没超标、静悬速率 RMS<5 deg/s、姿态跟踪<2°、延迟<80 ms。
"""

import numpy as np

DT_SIM = 0.002          # 闭环仿真步长（和 1 kHz 控制周期比够细，日志 50 Hz）
T_DELAY = 0.002         # 一个控制周期延迟
STEP_DT = 0.001
STEP_T = 0.5

# 设计约束
PM_MIN = 55.0
SMAX_MAX = 1.4
OS_MAX = 5.0
R2_MIN = 0.85


def _axis_param_names(axis):
    ax = 'ROLL' if axis == 'roll' else 'PITCH'
    return f'MC_{ax}RATE_P', f'MC_{ax}RATE_I', f'MC_{ax}RATE_D', \
           ('rollspeed_integ' if axis == 'roll' else 'pitchspeed_integ')


def _sim_closed_loop(sp, w_meas, T, P, Ig, D, K, tau, i0):
    """用给定模型(R K, tau) + 真实 PID 增益 闭环仿真，返回模拟角速率（rad/s）。"""
    n = len(sp)
    W = np.empty(n)
    A = 0.0
    I = i0
    W[0] = w_meas[0]
    a_k = DT_SIM / tau
    d_lim = np.radians(400.0)
    for k in range(1, n):
        e = sp[k - 1] - W[k - 1]
        u = P * e + I - D * A
        f = 1.0 - (e / d_lim) ** 2
        if f < 0.0:
            f = 0.0
        I += Ig * f * e * DT_SIM
        A += a_k * (K * u - A)
        W[k] = W[k - 1] + DT_SIM * A
        if not np.isfinite(W[k]) or abs(W[k]) > 1e4:
            return np.full(n, np.nan)      # 候选模型不稳定，交给 cost 判罚
    return W


def _fit_kt(sp, w_meas, P, Ig, D, i0, K0, tau0, fixed=None):
    """K, tau 两参数寻优（网格粗搜 + 坐标收敛），返回 (K, tau, rms_err, r2)。"""
    def cost(K, tau):
        W = _sim_closed_loop(sp, w_meas, None, P, Ig, D, K, tau, i0)
        if not np.isfinite(W).all():
            return 1e18
        return float(np.mean((W - w_meas) ** 2))

    if fixed == 'K':
        K = K0
        best_tau, best_c = tau0, cost(K, tau0)
        step = tau0 * 0.5
        for _ in range(40):
            improved = False
            for cand in (tau0 * 0.7, tau0 * 1.4, best_tau - step, best_tau + step):
                if cand <= 0.002 or cand > 0.25:
                    continue
                c = cost(K, cand)
                if c < best_c:
                    best_c, best_tau, improved = c, cand, True
            step *= 0.6
            if not improved and step < 0.001:
                break
        tau = best_tau
    else:
        K, tau = K0, tau0
        best_c = cost(K, tau)
        stepk, stept = K * 0.4, tau * 0.4
        for _ in range(50):
            improved = False
            for dk, dt_ in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (-1, -1)):
                ck = K + dk * stepk
                ct = tau + dt_ * stept
                if ck <= 5.0 or ct <= 0.002 or ct >= 0.3:
                    continue
                c = cost(ck, ct)
                if c < best_c:
                    best_c, K, tau, improved = c, ck, ct, True
            if not improved:
                stepk *= 0.5
                stept *= 0.5
                if stepk < 0.5 and stept < 0.0005:
                    break
    W = _sim_closed_loop(sp, w_meas, None, P, Ig, D, K, tau, i0)
    sse = float(np.sum((W - w_meas) ** 2))
    sst = float(np.sum((w_meas - np.mean(w_meas)) ** 2))
    r2 = 1.0 - sse / sst if sst > 0 else 0.0
    return K, tau, float(np.sqrt(sse / len(W))), r2


def _pick_windows(t, sp, k=3, min_len=6.0, max_len=14.0):
    """挑 k 段互不重叠、有打杆的数据（std(sp) 大、|sp| 大的时段），各返回 (i0, i1)。"""
    if len(t) < 100:
        return [(0, len(t))]
    dt = float(np.median(np.diff(t)))
    win = int(min(max_len, max(min_len, len(t) * dt)) / dt)
    win = min(win, len(t))
    step = max(1, int(1.0 / dt))
    scored = []
    for i in range(0, len(t) - win, step):
        seg = sp[i:i + win]
        act = float(np.mean(np.abs(seg) > 0.3))     # rad/s
        scored.append((float(np.std(seg)) * (0.2 + act), i))
    scored.sort(reverse=True)
    picked = []
    for _, i in scored:
        if all(abs(i - j) >= win for j, _ in picked):
            picked.append((i, i + win))
        if len(picked) >= k:
            break
    return picked or [(0, win)]


def _fit_window(log, axis, tse, sps, ws, P, Ig, D, integ, integ_name):
    grid = np.arange(tse[0], tse[-1], DT_SIM)
    spg = np.interp(grid, tse, sps)
    wg = np.interp(grid, tse, ws)
    if integ is not None and integ_name in integ:
        it = integ['timestamp'] / 1e6
        i_init = float(np.interp(grid[0], it, integ[integ_name]))
    else:
        i_init = 0.0
    best = None
    for K0 in (60.0, 120.0, 250.0, 400.0, 600.0, 900.0):
        for tau0 in (0.01, 0.03, 0.05):
            W = _sim_closed_loop(spg, wg, None, P, Ig, D, K0, tau0, i_init)
            if not np.isfinite(W).all():
                continue
            c = float(np.mean((W - wg) ** 2))
            if best is None or c < best[0]:
                best = (c, K0, tau0)
    if best is None:
        return None
    K, tau, rms, r2 = _fit_kt(spg, wg, P, Ig, D, i_init, best[1], best[2])
    return dict(K=K, tau=tau, rms=rms, r2=r2)


def _saturated(log, t0, t1):
    """窗口内电机是否顶到上下限（饱和会破坏辨识）。RCOU 列是 1000–2000 的伪 PWM。"""
    rows = log.by.get('RCOU')
    if not rows:
        return False
    a = np.array(rows, dtype=float)
    tt = a[:, 0] / 1e6
    m = (tt >= t0) & (tt <= t1)
    if m.sum() < 5:
        return False
    motors = a[m, 1:]
    active = motors.max(axis=0) > 1010.0          # 未接的通道恒 1000，不算饱和
    if not active.any():
        return False
    motors = motors[:, active]
    hits = (motors <= 1002.0) | (motors >= 1970.0)
    return bool(hits.mean() > 0.02)      # 超过 2% 的采样点顶限才算饱和段（零星碰一下不算）


def identify_axis(log, axis, rate=None):
    """闭环辨识一个轴：最多 3 段独立窗口各拟合一次，K 极差 / 中位 ≤25% 才算稳定。
    返回 dict(K, tau, r2, rms, P, I, D, spread, stable, windows) 或 None。"""
    Pn, In, Dn, integ_name = _axis_param_names(axis)
    P = log.parm.get(Pn)
    Ig = log.parm.get(In)
    D = log.parm.get(Dn)
    if not P or Ig is None or D is None:
        return None
    rows = np.array(log.by.get('RATE', []), dtype=float)
    if len(rows) < 200:
        return None
    # 列：0 TimeUS, 1 RDes, 2 R, 3 PDes, 4 P, 5 YDes, 6 Y
    sp_d = rows[:, 1] if axis == 'roll' else rows[:, 3]
    w_d = rows[:, 2] if axis == 'roll' else rows[:, 4]
    t = rows[:, 0] / 1e6
    rad = np.pi / 180.0
    sp = sp_d * rad
    w = w_d * rad
    integ = log.ds.get('rate_ctrl_status')
    fits = []
    for i0, i1 in _pick_windows(t, sp):
        tse, sps, ws = t[i0:i1], sp[i0:i1], w[i0:i1]
        if len(tse) < 150:
            continue
        if _saturated(log, tse[0], tse[-1]):
            continue
        r = _fit_window(log, axis, tse, sps, ws, P, Ig, D, integ, integ_name)
        if r:
            r['t0'], r['t1'] = float(tse[0]), float(tse[-1])
            fits.append(r)
    if not fits:
        return None
    good = [f for f in fits if f['r2'] >= R2_MIN]
    if len(good) >= 2:
        good.sort(key=lambda x: -x['r2'])
        ref = good[0]
        keep = [ref] + [f for f in good[1:] if abs(f['K'] - ref['K']) / ref['K'] <= 0.25]
        if len(keep) >= 2:
            ks = [f['K'] for f in keep]
            med = float(np.median(ks))
            spread = (max(ks) - min(ks)) / med if med > 0 else 1.0
            return dict(axis=axis, K=med, tau=float(np.median([f['tau'] for f in keep])),
                        r2=ref['r2'], rms=float(np.median([f['rms'] for f in keep])),
                        P=P, I=Ig, D=D, spread=spread, stable=spread < 0.25,
                        windows=[[round(x['t0'], 1), round(x['t1'], 1)] for x in keep])
        # 只有 R² 最高那段自说自话：不稳
        return dict(axis=axis, K=ref['K'], tau=ref['tau'], r2=ref['r2'], rms=ref['rms'],
                    P=P, I=Ig, D=D, spread=1.0, stable=False,
                    windows=[[round(x['t0'], 1), round(x['t1'], 1)] for x in good])
    if len(good) == 1:
        f = good[0]
        return dict(axis=axis, K=f['K'], tau=f['tau'], r2=f['r2'], rms=f['rms'],
                    P=P, I=Ig, D=D, spread=1.0, stable=False,
                    windows=[[round(f['t0'], 1), round(f['t1'], 1)]])
    f = max(fits, key=lambda x: x['r2'])
    return dict(axis=axis, K=f['K'], tau=f['tau'], r2=f['r2'], rms=f['rms'],
                P=P, I=Ig, D=D, spread=1.0, stable=False,
                windows=[[round(x['t0'], 1), round(x['t1'], 1)] for x in fits])


def _loop_metrics(K, tau, P, I, D, td):
    """频域指标：穿越频率、相位裕度、增益裕度、灵敏度峰。"""
    w = np.logspace(-1, 4, 20000)
    s = 1j * w
    plant = K / (s * (1 + tau * s))
    C = P + I / s + D * s / (1 + s * td)
    L = plant * C * np.exp(-s * T_DELAY)
    mag = np.abs(L)
    ph = np.unwrap(np.angle(L))
    idx = np.where((mag[:-1] - 1) * (mag[1:] - 1) < 0)[0]
    if len(idx):
        i = idx[0]
        wc = w[i]
        pm = 180 + np.degrees(ph[i])
    else:
        wc, pm = 0.0, 0.0
    cross = np.where(np.diff(np.sign(ph + np.pi)) != 0)[0]
    gm = -20 * np.log10(mag[cross[0]]) if len(cross) else 99.0
    smax = float(np.max(np.abs(1 / (1 + L))))
    return wc, pm, gm, smax


def _step_metrics(K, tau, P, I, D, td):
    """闭环阶跃（1 rad/s）响应：过冲%、t50、t90、稳定时间、ITAE。"""
    n = int(STEP_T / STEP_DT)
    y = np.zeros(n)
    a = 0.0
    af = 0.0
    integ = 0.0
    alpha = STEP_DT / (STEP_DT + td) if td > 0 else 0.0
    for k in range(1, n):
        e = 1.0 - y[k - 1]
        integ += I * e * STEP_DT
        u = P * e + integ - D * af
        a += STEP_DT / tau * (K * u - a)
        af += alpha * (a - af)
        y[k] = y[k - 1] + STEP_DT * a
    t = np.arange(n) * STEP_DT
    final = y[-1]
    if final <= 0:
        return dict(over=99.0, t50=9.0, t90=9.0, settle=9.0, itae=99.0)
    over = (float(np.max(y)) / final - 1.0) * 100
    t50 = float(t[np.argmax(y >= 0.5 * final)])
    t90 = float(t[np.argmax(y >= 0.9 * final)])
    dev = np.where(np.abs(y - final) > 0.05 * final)[0]
    settle = float(t[dev[-1]]) if len(dev) else 0.0
    itae = float(np.sum(t * np.abs(1.0 - y)) * STEP_DT)
    return dict(over=over, t50=t50, t90=t90, settle=settle, itae=itae)


def _design(K, tau, I_ratio, td, p_cur, d_cur):
    """在 PM/Smax/超调约束下找 ITAE 最小的 (P, D)，I = P·I_ratio。"""
    def evaluate(P, D):
        I = P * I_ratio
        if P <= 0.02 or D < 0:
            return 1e9, None
        st = _step_metrics(K, tau, P, I, D, td)
        wc, pm, gm, smax = _loop_metrics(K, tau, P, I, D, td)
        pen = (300.0 * max(0.0, PM_MIN - pm) ** 2 + 300.0 * max(0.0, smax - SMAX_MAX) ** 2
               + 80.0 * max(0.0, st['over'] - OS_MAX) ** 2)
        m = dict(P=P, I=I, D=D, over=st['over'], t50=st['t50'], t90=st['t90'],
                 settle=st['settle'], wc=wc / (2 * np.pi), pm=pm, gm=gm, smax=smax,
                 itae=st['itae'],
                 feasible=(pm >= PM_MIN - 1.0 and smax <= SMAX_MAX + 0.05 and st['over'] <= OS_MAX + 0.2))
        return st['itae'] * 1000 + pen, m

    p_grid = p_cur * np.array([0.6, 0.75, 0.9, 1.0, 1.15, 1.3, 1.5])
    d_grid = np.unique(np.concatenate([[0.0, 0.001, 0.002], np.linspace(0.003, 0.008, 6), [d_cur]]))
    best = None
    for P in p_grid:
        for D in d_grid:
            c, m = evaluate(float(P), float(D))
            if best is None or c < best[0]:
                best = (c, float(P), float(D), m)
    # 局部收敛
    P, D = best[1], best[2]
    for _ in range(3):
        sp_, sd_ = P * 0.08, max(0.0003, D * 0.2)
        improved = True
        while improved:
            improved = False
            for dP, dD in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                cP, cD = P + dP * sp_, D + dD * sd_
                c, m = evaluate(cP, cD)
                if c < best[0] - 1e-9:
                    best = (c, cP, cD, m)
                    P, D, improved = cP, cD, True
        sp_, sd_ = sp_ * 0.5, sd_ * 0.5
    return best[3]


def _autotune_gains(log):
    """日志里若跑过 autotune，取它算出的 kc/ki/kd（理想型增益）。"""
    d = log.ds.get('autotune_attitude_control_status')
    if d is None or not len(d.get('timestamp', [])):
        return None
    st = d.get('state')
    kc, ki, kd = d.get('kc'), d.get('ki'), d.get('kd')
    if kc is None or not len(kc):
        return None
    ok = np.isfinite(kc) & (kc > 0)
    if st is not None:
        ok &= (st > 0)
    if not ok.any():
        return None
    i = np.where(ok)[0][-1]
    return dict(kc=float(kc[i]), ki=float(ki[i]) if ki is not None else None,
                kd=float(kd[i]) if kd is not None else None)



# ─────────────────── MPC_JERK_MAX 校核（"太激进 / 回杆跳 / 刹车延迟"） ───────────────────

SLEW_LIMIT = 2.0        # 回杆时推力设定最大变化率判据（/s）：0.2 s 内变化 ~0.4 = 悬停推力的 70%
BRAKE_ONSET_LIMIT = 0.40  # 松杆→开始减速的延迟判据（s）
G_ACC = 9.81


def _events(t, stick, thr_on=0.10, thr_off=0.04, sep=0.8):
    """摇杆从「推着」回到中位的事件下标（取回落沿）。"""
    a = np.abs(stick)
    idx = np.where((a[:-1] > thr_on) & (a[1:] < thr_off))[0]
    ev = []
    for i in idx:
        if not ev or t[i] - t[ev[-1]] > sep:
            ev.append(i)
    return ev


def takeoff_time(log):
    """第一次落地→起飞的时刻（vehicle_land_detected.landed 1→0）；拿不到返回 None。"""
    ld = log.ds.get('vehicle_land_detected')
    if ld is None or 'landed' not in ld or not len(ld.get('timestamp', [])):
        return None
    t = np.asarray(ld['timestamp'], float) / 1e6
    a = np.asarray(ld['landed'], float) > 0.5
    for i in range(1, len(a)):
        if a[i - 1] and not a[i]:
            return float(t[i])
    return None


def throttle_events(log):
    """油门回中事件：每次给 (时刻 t, 0.4 s 窗内推力设定最大斜率 slew, 推力摆幅 swing)。

    统计只收「真在飞」的事件：起飞后 3 s 内的、在落地状态（landed=1）的、推力几乎没动的
    （摆幅 <0.02）都不算——它们不是「飞行中收油门」的样本，混进来会把中位数和 p95 一起带偏。
    """
    mcs = log.ds.get('manual_control_setpoint')
    tset = log.ds.get('vehicle_thrust_setpoint')
    if mcs is None or not len(mcs.get('timestamp', [])):
        return None
    t = mcs['timestamp'] / 1e6
    out = []
    if tset is None or len(tset.get('timestamp', [])) <= 10 or 'xyz[2]' not in tset:
        return out
    tt = tset['timestamp'] / 1e6
    tz = tset['xyz[2]']
    tko = takeoff_time(log)
    ld = log.ds.get('vehicle_land_detected')
    tld = np.asarray(ld['timestamp'], float) / 1e6 if ld is not None and 'landed' in ld else None
    for i in _events(t, mcs['throttle']):
        e = float(t[i])
        e_rel = e - log.t0 / 1e6
        if e_rel < 2 or e_rel > (t[-1] - log.t0 / 1e6) - 1:
            continue
        if tko is not None and e < tko + 3.0:
            continue
        if tld is not None and float(np.interp(e, tld, ld['landed'])) > 0.5:
            continue
        m = (tt >= e - 0.05) & (tt <= e + 0.35)
        if m.sum() < 5:
            continue
        w = tt[m]
        z = tz[m]
        if w[-1] <= w[0]:
            continue
        swing = float(z.max() - z.min())
        if swing < 0.02:                       # 推力几乎没动（地面待机/误触发），不算样本
            continue
        out.append(dict(t=e,
                        slew=float(np.max(np.abs(np.diff(z) / np.diff(w)))),
                        swing=swing))
    return out


def brake_events(log):
    """松杆刹车事件：往前飞（>1 m/s）后把杆松回中，加速度设定沿速度方向由正转负的延迟 onset(s)。"""
    mcs = log.ds.get('manual_control_setpoint')
    lp = log.ds.get('vehicle_local_position')
    lps = log.ds.get('vehicle_local_position_setpoint')
    if mcs is None or not len(mcs.get('timestamp', [])):
        return None
    if lp is None or lps is None or not len(lps.get('timestamp', [])) or not len(lp.get('timestamp', [])):
        return []
    t = mcs['timestamp'] / 1e6
    tl = lp['timestamp'] / 1e6
    ta = lps['timestamp'] / 1e6
    vx, vy = lp.get('vx'), lp.get('vy')
    ax, ay = lps.get('acceleration[0]'), lps.get('acceleration[1]')
    if vx is None or vy is None or ax is None or ay is None:
        return []
    spd = np.hypot(vx, vy)
    stick = np.hypot(mcs.get('roll', np.zeros(len(t))), mcs.get('pitch', np.zeros(len(t))))
    out = []
    for i in _events(t, stick, sep=1.2):
        e = float(t[i])
        v0 = float(np.interp(e, tl, spd))
        if v0 < 1.0:
            continue
        dx = float(np.interp(e, tl, vx)) / v0
        dy = float(np.interp(e, tl, vy)) / v0
        m = (ta >= e - 0.5) & (ta <= e + 1.5)
        tt2 = ta[m] - e
        ah = ax[m] * dx + ay[m] * dy
        at_rel = tt2 >= 0
        if not at_rel.any():
            continue
        first = float(ah[at_rel][0])
        if first <= 0.5:                    # 松杆那一刻还在加速，才谈得上「刹车启动延迟」
            continue
        neg = tt2[at_rel & (ah < 0)]
        if len(neg):
            out.append(dict(t=e, v0=v0, onset=float(neg[0]), ah0=first))
    return out


def jerk_metrics(log, hover_thrust=None):
    """量两件事：① 油门回杆瞬间竖向推力设定的变化率（jerk 限幅在管）② 水平松杆后开始减速的延迟。"""
    out = dict(n=0, slew_med=None, slew_p95=None, swing_med=None, n_h=0, brake_onset=None)
    te = throttle_events(log)
    if te is None:
        return None
    if len(te) >= 3:
        r = np.array([[e['slew'], e['swing']] for e in te])
        out.update(n=len(te), slew_med=float(np.median(r[:, 0])),
                   slew_p95=float(np.percentile(r[:, 0], 95)), swing_med=float(np.median(r[:, 1])))
    be = brake_events(log) or []
    if len(be) >= 3:
        out.update(n_h=len(be), brake_onset=float(np.median([e['onset'] for e in be])))
    return out


def _hover_thr(log):
    """悬停归一化推力：实测（四路电机 control 均值中位）> EKF hover_thrust_estimate > 参数。"""
    meas = getattr(log, '_hover_meas', None)
    if meas:
        return float(meas), '实测悬停推力（四路电机 control 均值中位）'
    he = log.hover_estimate() if hasattr(log, 'hover_estimate') else None
    if he:
        return float(he), 'EKF hover_thrust_estimate'
    v = log.parm.get('MPC_THR_HOVER')
    if v:
        return float(v), 'MPC_THR_HOVER'
    return 0.5, '默认'


def jerk_suggest(log, hover_thrust=None, slews=None):
    """MPC_JERK_MAX 的判读与建议。返回 (suggestions, info)。"""
    out = []
    J = log.parm.get('MPC_JERK_MAX')
    jm = jerk_metrics(log, hover_thrust) if slews is None else slews
    if jm is None or J is None:
        return out, None
    hov, hov_src = _hover_thr(log) if hover_thrust is None else (hover_thrust, '实测')
    expected = float(J) * hov / G_ACC
    info = dict(current=float(J), expected=round(expected, 2), hover=round(hov, 3), hover_src=hov_src,
                slew_med=None if jm['slew_med'] is None else round(jm['slew_med'], 2),
                slew_p95=None if jm['slew_p95'] is None else round(jm['slew_p95'], 2),
                swing=None if jm['swing_med'] is None else round(jm['swing_med'], 3),
                n=jm['n'], n_h=jm['n_h'],
                brake_onset=None if jm['brake_onset'] is None else round(jm['brake_onset'], 2))
    slew = jm['slew_med']
    brake = jm['brake_onset']
    if slew is None or jm['n'] < 4:
        return out, info
    # ① 回杆跳：斜率超判据，且确实顶到 jerk 限（实测 ≥ 0.55×理论）
    if slew > SLEW_LIMIT and slew >= 0.55 * expected:
        over = slew / SLEW_LIMIT                  # 超判据多少倍
        optional = over < 1.5                     # 超得不多（<1.5×）→ 只算「可选」，不抢在振动/滤波前面
        target = J * SLEW_LIMIT / slew
        if optional:
            # 可选档走半步：只按比例回到判据线，不额外砍一半
            new_j = int(max(5, round(target / 5.0) * 5))
            if new_j >= J:
                new_j = int(max(5, J - 5))
        else:
            target = min(target, J * 0.5)         # 单步最多降一半
            new_j = int(max(5, round(target / 5.0) * 5))
            if new_j >= J:
                new_j = int(max(5, J - 5))
        info['verdict'] = 'lower'
        info['optional'] = bool(optional)
        evid = (f'油门回中 {jm["n"]} 次（已剔除起飞 3 s 内、落地状态、推力摆幅 <0.02 的事件），'
                f'回杆 0.4 s 窗内推力设定最大变化率中位 {slew:.2f} /s、p95 {jm["slew_p95"]:.2f} /s；'
                f'理论 jerk×hover/g = {J:.0f}×{hov:.2f}/9.81 = {expected:.2f} /s'
                f'（hover 取{hov_src}），实测是理论的 {slew / max(expected, 1e-6):.2f} 倍'
                f'{"（差值主要是 10 Hz 推力设定的离散量化）" if slew >= 0.8 * expected else ""}。'
                f'超判据 {over:.2f} 倍——判据 ≤{SLEW_LIMIT:.1f} /s（0.2 s 内推力变化不超过悬停推力的 ~70%）'
                f'是本工具设的经验线，不是 PX4 规范。'
                f'回杆一次推力峰峰变化中位 {jm["swing_med"]:.3f}（悬停推力的 {100 * jm["swing_med"] / hov:.0f}%）'
                f'在 {jm["swing_med"] / max(slew, 1e-6):.2f} s 内走完')
        if brake is not None:
            evid += f'。代价：降到 {new_j} 后松杆→开始减速会从 {brake:.2f} s 回到约 {brake * J / new_j:.2f} s（按 ∝1/jerk 外推，不是实测）'
        tail = (f'；可选：嫌回杆顿就 {J:.0f}→{new_j}（竖向推力斜率回到 ~{expected * new_j / J:.1f} /s）。'
                f'它排在振动/滤波之后，不是这次的首要问题；嫌刹车又变迟滞可回 {J:.0f}'
                if optional else
                f'；建议 {J:.0f}→{new_j}（竖向推力斜率回到 ~{expected * new_j / J:.1f} /s，'
                f'单步不超过一半）。嫌刹车又变迟滞可回 {new_j + 5 if new_j < J else new_j}')
        out.append(dict(param='MPC_JERK_MAX', current=float(J), suggested=new_j,
                        reason=evid + tail, optional=bool(optional),
                        confidence='低' if optional else '高'))
    # ② 刹车延迟：开始减速的延迟超判据，且 jerk 偏低
    elif brake is not None and brake > BRAKE_ONSET_LIMIT and slew < 0.8 * SLEW_LIMIT:
        target = J * brake / 0.25                    # 延迟 ∝ 1/jerk，目标 0.25 s
        target = min(target, J * 2.0)                # 单步最多升一倍
        new_j = int(min(500, max(5, round(target / 5.0) * 5)))
        if new_j > J:
            info['verdict'] = 'raise'
            out.append(dict(param='MPC_JERK_MAX', current=float(J), suggested=new_j,
                            reason=f'松杆→开始减速的延迟中位 {brake:.2f} s（{jm["n_h"]} 次有效，判据 ≤{BRAKE_ONSET_LIMIT:.1f} s），'
                                   f'集中在加速度设定翻转被 MPC_JERK_MAX={J:.0f} 限速：'
                                   f'回杆时推力斜率只有 {slew:.2f} /s（理论 {expected:.2f} /s）；'
                                   f'建议 {J:.0f}→{new_j}（单步最多升一倍）。升完看回杆推力斜率 ≤{SLEW_LIMIT:.1f} /s，'
                                   f'超过就别再加',
                            confidence='中'))
    else:
        info['verdict'] = 'ok'
    return out, info


def suggest(log, hover, rate, delay, th, vib_bad, max_step=0.10):
    """速率环 P/I/D 保守单步建议 + 相关参数（MC_REF_FF）。

    硬门槛（结构性原因，不动增益）：振动超标、环路延迟 >80 ms、没有速率环数据。
    软门槛（静悬 RMS / 姿态跟踪超线、无静悬段）：不再一票否决——这正是要治的症状，
    照常辨识+设计给建议，confidence 降一档并在理由里写明超线数字。
    返回 (suggestions, info)。
    """
    info = dict(gate_fail=[], soft=[], axes={})
    out = []
    # 先做与速率环无关的项：MPC_JERK_MAX（回杆跳 / 刹车延迟）——不受速率环门槛影响
    js, jinfo = jerk_suggest(log)
    info['jerk'] = jinfo
    out.extend(js)
    # ---- 参考模型前馈 MC_REF_FF：独立于速率环辨识/振动门，按本日志静悬实测判是否真在放大抖动 ----
    ref_ff = log.parm.get('MC_REF_FF')
    if ref_ff is not None and float(ref_ff) >= 0.6:
        rr = ar = None
        if hover and hover.get('rate_roll_rms') is not None:
            rr = max(hover.get('rate_roll_rms') or 0, hover.get('rate_pitch_rms') or 0)
            if hover.get('att_roll_rms') is not None:
                ar = max(hover.get('att_roll_rms') or 0, hover.get('att_pitch_rms') or 0)
        ev = f'MC_REF_FF={float(ref_ff):.2f}（默认 0，≥0.6 属偏硬区间）'
        att_txt = (f'姿态跟踪 {hover.get("att_roll_rms", 0):.2f}/{hover.get("att_pitch_rms", 0):.2f}°（判据 ≤2）'
                   if ar is not None else '姿态跟踪未量到（缺 ATT 数据）')
        if rr is not None and rr <= 5.0 and (ar is None or ar <= 2.0):
            out.append(dict(param='MC_REF_FF', current=round(float(ref_ff), 2), suggested='保持',
                            reason=f'{ev}；但本日志静悬实测速率环 RMS '
                                   f'{hover.get("rate_roll_rms", 0):.1f}/{hover.get("rate_pitch_rms", 0):.1f} deg/s（判据 ≤5）、'
                                   f'{att_txt}——没看到被放大，证据不支持为此降它。'
                                   f'嫌手感发硬/位置模式抖可试 0.35，复飞对比同一组指标',
                            confidence='中'))
        else:
            evid = (f'{ev}：参考模型前馈把目标角加速度直接灌进速率环，0.5–2 Hz 的指令抖动会被放大；'
                    + (f'本日志静悬速率 RMS {hover.get("rate_roll_rms", 0):.1f}/{hover.get("rate_pitch_rms", 0):.1f} deg/s、'
                       f'{att_txt}，超经验线（5 deg/s 或 2°）。'
                       if rr is not None else '本日志没有静悬段，量不到静悬抖动。')
                    + '建议先降到 0.35 复飞看抖动；还嫌硬再 0.2')
            out.append(dict(param='MC_REF_FF', current=round(float(ref_ff), 2), suggested=0.35,
                            reason=evid, confidence='中' if rr is not None else '低'))
    if not rate:
        info['gate_fail'].append('没有速率环数据')
        return out, info
    # ---- 硬门槛 ----
    if vib_bad:
        info['gate_fail'].append('振动超标，先治振动')
    if delay:
        for ax in ('roll', 'pitch'):
            d = delay.get(ax)
            if d and d.get('usable') and d.get('delay_ms', 0) > 80:
                info['gate_fail'].append(f'{ax} 环路延迟 {d["delay_ms"]:.0f} ms > 80')
    if info['gate_fail']:
        return out, info
    # ---- 软门槛（记录，不拦） ----
    if hover:
        rr = max(hover.get('rate_roll_rms', 0), hover.get('rate_pitch_rms', 0))
        if rr > 5.0:
            info['soft'].append(f'静悬速率环 RMS {rr:.1f} deg/s > 5')
        ar = max(hover.get('att_roll_rms') or 0, hover.get('att_pitch_rms') or 0)
        if ar > 2.0:
            info['soft'].append(f'静悬姿态跟踪 {ar:.1f}° > 2')
    else:
        info['soft'].append('没有静悬段')

    td = 1.0 / (2 * np.pi * float(log.parm.get('IMU_DGYRO_CUTOFF', 20.0) or 20.0))
    at = _autotune_gains(log)
    soft_note = ('（静悬指标超线：' + '；'.join(info['soft']) + '，所以先按下面值走一步复飞）'
                 if info['soft'] else '')
    for axis in ('roll', 'pitch'):
        idt = identify_axis(log, axis, rate)
        if idt is None:
            info['axes'][axis] = dict(error='辨识失败')
            continue
        P, Ig, D = idt['P'], idt['I'], idt['D']
        info['axes'][axis] = dict(K=round(idt['K'], 1), tau_ms=round(idt['tau'] * 1000, 1),
                                  r2=round(idt['r2'], 3), rms_dps=round(np.degrees(idt['rms']), 2),
                                  windows=idt.get('windows'), k_spread=round(idt['spread'] * 100, 1),
                                  stable=idt['stable'])
        axname = 'MC_ROLLRATE' if axis == 'roll' else 'MC_PITCHRATE'
        if idt['r2'] < R2_MIN:
            info['axes'][axis]['skip'] = '辨识 R² 低于门槛，模型不可信'
            continue
        if not idt['stable']:
            info['axes'][axis]['skip'] = (f'两段独立窗口辨识的 K 相差 {idt["spread"] * 100:.0f}%'
                                          f'（>25%），模型不稳定，不出增益数值')
            out.append(dict(param=f'{axname}_P', current=round(P, 4), suggested='暂不改',
                            reason=f'{axis} 轴窗口辨识的 K 极差 {idt["spread"] * 100:.0f}%（>25%），'
                                   f'模型不稳定（可能某段有饱和/风扰/记录器丢包），不出增益数值；'
                                   f'先看波形里有没有输出饱和', confidence='—'))
            continue

        ratio = Ig / P if P else 1.0
        cur = _loop_metrics(idt['K'], idt['tau'], P, Ig, D, td)
        cur_st = _step_metrics(idt['K'], idt['tau'], P, Ig, D, td)
        des = _design(idt['K'], idt['tau'], ratio, td, P, D)
        info['axes'][axis].update(cur=dict(pm=round(float(cur[1]), 1), smax=round(float(cur[3]), 2),
                                           wc_hz=round(float(cur[0]) / (2 * np.pi), 1),
                                           t90_ms=round(cur_st['t90'] * 1000),
                                           over=round(float(cur_st['over']), 1)),
                                  design=dict(P=round(float(des['P']), 4), I=round(float(des['I']), 4),
                                              D=round(float(des['D']), 5), pm=round(float(des['pm']), 1),
                                              smax=round(float(des['smax']), 2),
                                              t90_ms=round(float(des['t90']) * 1000),
                                              over=round(float(des['over']), 1)))
        cur_ok = (cur[1] >= PM_MIN - 1.0 and cur[3] <= SMAX_MAX + 0.05 and cur_st['over'] <= OS_MAX + 0.2)

        # 第三方校核
        check = ''
        conf = '中'
        if at is not None:
            ref = at['kc']
            rel = abs(des['P'] - ref) / ref if ref else 0
            info['axes'][axis]['autotune'] = dict(kc=round(at['kc'], 4), ki=at['ki'],
                                                  kd=at['kd'], rel=round(rel * 100, 1))
            check = f'；与 autotune 的 kc={at["kc"]:.3f} 差 {rel * 100:.0f}%'
            conf = '高'
        else:
            info['axes'][axis]['autotune'] = None
            check = '；日志里没有 autotune 记录（未过第三方校核；要校核可飞一次 MC_AT_EN=1、MC_AT_APPLY=0）'
        if info['soft'] and conf == '高':
            conf = '中'
        elif info['soft']:
            conf = '低' if cur_ok else '中'

        if cur_ok:
            out.append(dict(param=f'{axname}_P', current=round(P, 4), suggested='保持',
                            reason=f'辨识 {axis} 轴 K={idt["K"]:.0f} rad/s²/unit、τ={idt["tau"] * 1000:.0f} ms'
                                   f'（R²={idt["r2"]:.3f}，窗口 {idt["windows"]}）；'
                                   f'按模型现值 PM {cur[1]:.0f}°、灵敏度峰 {cur[3]:.2f}、阶跃过冲 '
                                   f'{cur_st["over"]:.1f}%、t90 {cur_st["t90"] * 1000:.0f} ms，三条都过'
                                   f'（PM≥{PM_MIN:.0f}°、Smax≤{SMAX_MAX}、过冲≤{OS_MAX:.0f}%），别动'
                                   f'{soft_note}{check}',
                            confidence=conf))
            info['axes'][axis]['verdict'] = 'hold'
            continue

        des_ok = (des['pm'] >= PM_MIN - 1.0 and des['smax'] <= SMAX_MAX + 0.05 and des['over'] <= OS_MAX + 0.2)
        info['axes'][axis]['verdict'] = 'suggest' if des_ok else 'infeasible'
        if not des_ok:
            out.append(dict(param=f'{axname}_P', current=round(P, 4), suggested='暂不改',
                            reason=f'现值 PM {cur[1]:.0f}°、Smax {cur[3]:.2f}、过冲 {cur_st["over"]:.1f}% 没过判据，'
                                   f'但在当前模型（K={idt["K"]:.0f}、τ={idt["tau"] * 1000:.0f} ms）下找不到'
                                   f'同时满足三条的 P/D，先查延迟、滤波或机架，别动增益',
                            confidence='—'))
            continue

        def _step_to(cur_v, new_v, lo, hi):
            target = min(hi, max(lo, new_v))
            step = max_step * abs(cur_v) if cur_v else max_step * (hi - lo)
            return max(min(cur_v - step, target), min(cur_v + step, target))

        Pn = _step_to(P, des['P'], 0.01, 0.5)
        In = _step_to(Ig, des['I'], 0.0, 1.0)
        Dn = _step_to(D, des['D'], 0.0, 0.01)
        # P 的候选离现值不到 5% 就只写「保持」；D 同理
        p_close = abs(des['P'] - P) / P < 0.05
        d_close = D > 1e-6 and abs(des['D'] - D) / D < 0.05
        why = (f'辨识 {axis} 轴 K={idt["K"]:.0f} rad/s²/unit、τ={idt["tau"] * 1000:.0f} ms'
               f'（R²={idt["r2"]:.3f}）；现值 PM {cur[1]:.0f}°、Smax {cur[3]:.2f}、过冲 {cur_st["over"]:.1f}%、'
               f't90 {cur_st["t90"] * 1000:.0f} ms 没过判据；模型最优 P={des["P"]:.3f}、D={des["D"]:.5f}'
               f'（PM {des["pm"]:.0f}°、Smax {des["smax"]:.2f}、过冲 {des["over"]:.1f}%、'
               f't90 {des["t90"] * 1000:.0f} ms）。单步只走 {max_step * 100:.0f}%{soft_note}{check}')
        if p_close:
            out.append(dict(param=f'{axname}_P', current=round(P, 4), suggested='保持',
                            reason=why + '；模型最优 P 与现值差不到 5%，P 不动', confidence=conf))
        else:
            out.append(dict(param=f'{axname}_P', current=round(P, 4), suggested=round(Pn, 4),
                            reason=why, confidence=conf))
        if d_close:
            out.append(dict(param=f'{axname}_D', current=round(D, 4), suggested='保持',
                            reason=f'模型最优 D={des["D"]:.5f} 与现值差不到 5%；D 项滤波 '
                                   f'{1 / td / (2 * np.pi):.0f} Hz', confidence=conf))
        else:
            out.append(dict(param=f'{axname}_D', current=round(D, 4), suggested=round(Dn, 4),
                            reason=f'模型最优 D={des["D"]:.5f}（D 项滤波 {1 / td / (2 * np.pi):.0f} Hz）；'
                                   f'单步 {max_step * 100:.0f}%。嫌抖回 {D:.4f}，还不够收再往 {des["D"]:.5f} 走',
                            confidence=conf))
        if abs(In - Ig) / Ig > 0.05 if Ig else False:
            out.append(dict(param=f'{axname}_I', current=round(Ig, 4), suggested=round(In, 4),
                            reason=f'按当前 I/P 比例 {ratio:.2f} 随 P 同调（模型最优 I={des["I"]:.3f}）；'
                                   f'I 只压常值误差，不求跟手可不改',
                            confidence='中'))
        else:
            out.append(dict(param=f'{axname}_I', current=round(Ig, 4), suggested='保持',
                            reason=f'I/P 比例 {ratio:.2f} 与模型一致（模型最优 I={des["I"]:.3f}）；I 不动',
                            confidence='中'))
    return out, info


# ─────────────────── 参数覆盖审计（判了什么 / 没判什么） ───────────────────

COVERAGE = [
    ('振动 / 加速度计削顶 / 电机饱和', '质量门 + 振动卡', 'checked',
     'accel_vibration_metric p95、削顶、电机顶限时间占比'),
    ('速率环 P / I / D（横滚、俯仰）', '闭环辨识 + 模型设计', 'checked',
     'K、τ、PM、Smax、阶跃过冲；现值三条都过就「保持」'),
    ('MC_REF_FF（参考模型前馈）', '规则 + 静悬实测', 'checked', '≥0.6 时按本日志静悬速率 RMS（≤5 deg/s）与姿态跟踪（≤2°）判：未超线→保持；超线→降到 0.35'),
    ('MPC_JERK_MAX（竖向油门 + 水平刹车）', '斜率 / 刹车延迟', 'checked',
     '回杆推力斜率判据 ≤2.0 /s；松杆→开始减速判据 ≤0.4 s'),
    ('MPC_THR_HOVER', '实测悬停推力', 'checked',
     'v1.18 EKF 有效时直接接管，只当收敛前初值 → 把握 低'),
    ('MPC_MAN_TILT_MAX / MPC_TILTMAX_AIR', '倾角与推力余量指标', 'partial',
     '量最大倾角、按 hover/cos(tilt) 算所需推力与实测推力指令的比值；给建议只在余量 <5% 时'),
    ('MPC_MAN_Y_TAU / MC_YAWRATE_P/I / MC_YAW_TQ_CUTOFF', '偏航滞后指标', 'partial',
     '量 |偏航速率指令|>15 deg/s 段的滞后（互相关）与误差 RMS；不给增益建议'),
    ('MC_ROLL_P / MC_PITCH_P / MC_MAN_TILT_TAU', '姿态跟踪 RMS', 'partial',
     '静悬姿态跟踪 <2° 即合格；不给角度环增益建议（角度环单独调要另做阶跃测试）'),
    ('MPC_Z_VEL_MAX_UP/DN、MPC_ACC_UP_MAX/DOWN_MAX', '未判', 'gap',
     '需要可靠的「下降—松杆」切段（lps.vz 有 NaN 段、且与实测对不齐），工具尚未建；10-17 那次下降超调 30–47% 是手算的，工具不会自己下结论'),
    ('MPC_ACC_HOR / MPC_ACC_HOR_MAX', '算参数（px4calc.acc_hor）', 'checked',
     'trajectory_setpoint 的 a_h 分布与顶限占比（≥99.5%·g·tan(MPC_TILTMAX_AIR)）；参数高于物理上限就对齐到 0.88×上限'),
    ('MPC_XY_P / MPC_XY_VEL_*', '未判', 'gap',
     '位置/速度环增益要看定点巡航与松杆刹车的速度跟踪，本工具未做'),
    ('IMU_GYRO_CUTOFF / IMU_DGYRO_CUTOFF', '算参数（px4calc.filters）', 'partial',
     '有高率 vehicle_angular_velocity（>150 Hz）时算 20 Hz 以上能量 + 2 阶巴特沃斯衰减/相位代价；只有 47 Hz 记录时判不了'),
    ('陷波 IMU_GYRO_NF0/NF1/DNF（在机 FFT）', '算参数（px4calc.filters）', 'checked',
     'sensor_gyro_fft 峰频聚类（中心/p5–p95/占比/SNR/有效峰占比）→ 静态或动态、中心/带宽、是否已覆盖、未覆盖峰簇在陷波后陀螺上的能量'),
    ('EKF2_*（高度源、磁力计门限等）', '新息检验比 + 高度源组合', 'partial',
     'estimator_innovation_test_ratios 的 vel/pos/mag/height p95；EKF2_HGT_REF + MPC_ALT_MODE 组合体检'),
]


def extra_metrics(log, hover=None):
    """覆盖审计里 partial 那几项能实测的数：倾角余量、偏航滞后。"""
    out = {}
    att = log.by.get('ATT')
    if att:
        a = np.array(att, dtype=float)
        roll = a[:, 2]
        pitch = a[:, 5]
        tilt = np.degrees(np.arccos(np.clip(np.cos(np.radians(roll)) * np.cos(np.radians(pitch)), -1, 1)))
        hov = (hover or {}).get('hover') if isinstance(hover, dict) else None
        if hov is None:
            try:
                hov = log.hover_estimate()
            except Exception:                               # noqa: BLE001
                hov = None
        if hov is None:
            hov = log.parm.get('MPC_THR_HOVER')
        ts = log.ds.get('vehicle_thrust_setpoint')
        thrust_max = None
        if ts is not None and len(ts.get('timestamp', [])):
            thrust_max = float(np.max(np.abs(ts.get('xyz[2]', [0.0]))))
        if hov:
            ti = np.interp(a[:, 0] / 1e6, ts['timestamp'] / 1e6, np.abs(ts['xyz[2]'])) if ts is not None and len(ts.get('timestamp', [])) else None
            sel = tilt > 5
            need = hov / np.cos(np.radians(tilt))
            out['tilt_max'] = round(float(tilt.max()), 1)
            out['tilt_limit_air'] = log.parm.get('MPC_TILTMAX_AIR')
            out['tilt_limit_man'] = log.parm.get('MPC_MAN_TILT_MAX')
            out['thrust_max'] = None if thrust_max is None else round(thrust_max, 3)
            out['tilt_need_max'] = round(float(need.max()), 3) if sel.any() else None
            thr_lim = log.parm.get('MPC_THR_MAX') or 1.0
            if sel.any():
                out['tilt_margin_pct'] = round(100.0 * (1.0 - float(need.max()) / thr_lim), 1)
                out['thr_max_param'] = thr_lim
    rows = log.by.get('RATE')
    if rows:
        r = np.array(rows, dtype=float)
        t = r[:, 0] / 1e6
        ydes = r[:, 5]
        y = r[:, 6]
        fs = 1.0 / float(np.median(np.diff(t)))
        sel = np.abs(ydes) > 15
        if sel.sum() > 40:
            idx = np.where(sel)[0]
            runs = []
            s0 = idx[0]
            prev = idx[0]
            for i in idx[1:]:
                if i - prev > int(fs * 0.5):
                    runs.append((s0, prev))
                    s0 = i
                prev = i
            runs.append((s0, prev))
            runs = [x for x in runs if x[1] - x[0] > int(fs * 0.8)]
            lags = []
            for a0, b0 in runs[:6]:
                a_ = ydes[a0:b0 + 1] - ydes[a0:b0 + 1].mean()
                b_ = y[a0:b0 + 1] - y[a0:b0 + 1].mean()
                den = float(np.std(a_) * np.std(b_) * len(a_))
                if den <= 0:
                    continue
                n = int(0.4 * fs)
                best, lag = -1e9, 0
                for k in range(0, n + 1):
                    c = float(np.dot(a_[:len(a_) - k], b_[k:])) / den if k else float(np.dot(a_, b_)) / den
                    if c > best:
                        best, lag = c, k
                lags.append(lag / fs * 1000.0)
            if lags:
                out['yaw_lag_ms'] = round(float(np.median(lags)), 0)
                out['yaw_err_rms'] = round(float(np.sqrt(np.mean((ydes[sel] - y[sel]) ** 2))), 1)
                out['yaw_n'] = int(sel.sum())
    return out
