# -*- coding: utf-8 -*-
"""参数体检（专业版）：以参数为主维度。

输入 analyze.collect() 的 summary（PX4 / ArduPilot 通用），输出逐参数一行：
    参数 | 含义（量纲 / 默认值） | 当前 | 判定 | 依据（本日志实测） | 建议值 / 退路

判定只有五种：合格 / 建议调整 / 注意 / 未判 / 不适用。
「未判」必须写出为什么未判（缺什么数据），不能沉默——沉默会被当成没问题。
"""
from . import config

STATUS = {
    'ok': ('合格', '#2e7d32'),
    'adjust': ('建议调整', '#c62828'),
    'warn': ('注意', '#ef6c00'),
    'unjudged': ('未判', '#78909c'),
    'na': ('不适用', '#90a4ae'),
}
STATUS_ORDER = ['adjust', 'warn', 'unjudged', 'ok', 'na']

GROUP_ORDER = [
    '速率环（内环）', '姿态环（外环）', '偏航', '位置与高度环', '垂直通道',
    '悬停推力', '高度源与估计器', '滤波', '日志与采集',
]


def _sug(s, name):
    for g in (s.get('suggestions') or []):
        if g.get('param') == name:
            return g
    return None


def _dev(cur, dflt):
    """偏离默认多少 %（默认值缺失或为 0 时返回 None）。"""
    try:
        cur = float(cur); dflt = float(dflt)
    except (TypeError, ValueError):
        return None
    if dflt == 0:
        return None
    return 100.0 * (cur - dflt) / abs(dflt)


def _row(group, name, meaning, cur, dflt, status, evidence, suggested='', confidence='',
         fallback='', unit=''):
    dev = _dev(cur, dflt)
    return dict(group=group, name=name, meaning=meaning, unit=unit,
                current=cur, default=dflt,
                dev=None if dev is None else round(dev, 0),
                status=status, evidence=evidence, suggested=suggested,
                confidence=confidence, fallback=fallback)


def _fmt(v):
    if v is None:
        return '—'
    try:
        f = float(v)
        return f'{f:.4g}'
    except (TypeError, ValueError):
        return str(v)


def _emit(out, group, names, params, defs, status, ev, meaning=None, **kw):
    """同一状态/同一依据的一组参数，逐个出列（省掉重复的 _row 样板）。"""
    m = PX4_MEANING if meaning is None else meaning
    for n in names:
        out.append(_row(group, n, m.get(n, ''), params.get(n), defs.get(n), status, ev, **kw))


# ═══════════════════════════ PX4 ═══════════════════════════

PX4_MEANING = {
    'MC_ROLLRATE_P': '速率环内环 P（s/rad）：角速度误差 → 力矩，按比例。',
    'MC_ROLLRATE_I': '速率环内环 I（1/rad）：把长期误差积成力矩，抗常值扰动。',
    'MC_ROLLRATE_D': '速率环内环 D（s²/rad）：角加速度反馈，压过冲；放大陀螺噪声。',
    'MC_PITCHRATE_P': '俯仰速率环 P（s/rad）。',
    'MC_PITCHRATE_I': '俯仰速率环 I（1/rad）。',
    'MC_PITCHRATE_D': '俯仰速率环 D（s²/rad）。',
    'MC_YAWRATE_P': '偏航速率环 P（s/rad）：偏航靠反扭矩，响应天生慢。',
    'MC_YAWRATE_I': '偏航速率环 I（1/rad）：抗反扭矩与侧风。',
    'MC_YAW_P': '航向外环 P（1/s）：角度误差 → 偏航角速度。',
    'MC_ROLL_P': '横滚姿态外环 P（1/s）：角度误差 → 角速度指令；τ≈1/P。',
    'MC_PITCH_P': '俯仰姿态外环 P（1/s）：τ≈1/P。',
    'MC_REF_FF': '参考模型前馈（0–1）：姿态目标角加速度按比例前馈进速率环；放大 0.5–2 Hz 抖动。',
    'MC_MAN_TILT_TAU': '摇杆→姿态指令一阶滤波 τ（s）：越大越肉。',
    'MPC_ACC_HOR': '定点模式满杆水平加速度（m/s²）：a_des = 2·stick·ACC_HOR。',
    'MPC_ACC_HOR_MAX': '水平加速度上限（m/s²）：ACC_HOR 被它截断。',
    'MPC_JERK_MAX': '加加速度上限（m/s³）：竖向油门与水平刹车共用，限制加速度变化率。',
    'MPC_MAN_TILT_MAX': '手动模式最大倾角（°）：全手动模式共用。',
    'MPC_TILTMAX_AIR': '自动模式最大倾角（°）。',
    'MPC_THR_HOVER': '悬停归一化推力（0–1）：EKF 估计有效后被 hover_thrust_estimate 接管。',
    'MPC_Z_VEL_MAX_UP': '手动上升最大速度（m/s）。',
    'MPC_Z_VEL_MAX_DN': '手动下降最大速度（m/s）。',
    'MPC_ACC_UP_MAX': '上升加速度上限（m/s²）。',
    'MPC_ACC_DOWN_MAX': '下降加速度上限（m/s²）：受 jerk 限速，决定松杆续坠。',
    'MPC_MAN_Y_TAU': '偏航杆→偏航速率指令滤波 τ（s）。',
    'MC_YAW_TQ_CUTOFF': '偏航力矩输低通截止频率（Hz）。',
    'EKF2_HGT_REF': 'EKF 高度基准枚举：0 气压 / 1 GNSS / 2 测距仪 / 3 视觉。',
    'EKF2_RNG_CTRL': '测距仪高度融合：0 关 / 1 开 / 2 条件开。',
    'MPC_ALT_MODE': '定高方式：0 EKF 高度 / 2 贴地保持（跟随地形）。',
    'MC_AIRMODE': '气动模型（0 多旋翼 / 1 带桨罩）。',
    'IMU_GYRO_CUTOFF': '陀螺总低通截止频率（Hz）。',
    'IMU_DGYRO_CUTOFF': '角加速度（D 项）低通截止频率（Hz），二阶巴特沃斯。',
    'IMU_GYRO_DNF_EN': '陀螺动态陷波开关（位掩码）：1=用 ESC 转速，2=用在机 FFT 找峰，0=关。',
    'IMU_GYRO_NF0_FRQ': '陀螺静态陷波中心频率（Hz）：0=关，填测到的谐振频率。',
    'IMU_GYRO_NF0_BW': '陀螺静态陷波带宽（Hz）：默认 20。',
    'IMU_GYRO_NF1_FRQ': '陀螺静态陷波 2 的中心频率（Hz）：0=关，用于第二个峰簇。',
    'IMU_GYRO_NF1_BW': '陀螺静态陷波 2 的带宽（Hz）：默认 20。',
    'IMU_GYRO_FFT_EN': '在机陀螺 FFT 开关（默认 1）：开它才有 sensor_gyro_fft 峰频。',
}

def _px4_rate_rows(s):
    out = []
    g = s.get('gain_analysis') or {}
    axes = g.get('axes') or {}
    gate = '；'.join((g.get('gate_fail') or []) + (g.get('soft') or []))
    params = s.get('params') or {}
    defs = s.get('defaults') or {}
    for axis, pfx in (('roll', 'MC_ROLLRATE'), ('pitch', 'MC_PITCHRATE')):
        ax = axes.get(axis) or {}
        cur = ax.get('cur') or {}
        des = ax.get('design') or {}
        for suf in ('P', 'I', 'D'):
            name = f'{pfx}_{suf}'
            mean = PX4_MEANING.get(name, '')
            pv = params.get(name)
            dv = defs.get(name)
            if not cur:
                why = ax.get('skip') or ax.get('error') or (gate and f'门槛未过：{gate}') or '无辨识结果'
                out.append(_row('速率环（内环）', name, mean, pv, dv, 'unjudged',
                                f'未辨识出该轴对象模型：{why}'))
                continue
            base = (f'K={ax.get("K"):.0f} rad/s²·unit，τ={ax.get("tau_ms"):.0f} ms，R²={ax.get("r2"):.3f}，'
                    f'窗口 K 极差 {ax.get("k_spread"):.1f}%；现值 PM {cur.get("pm")}°，灵敏度峰 {cur.get("smax")}，'
                    f'阶跃过冲 {cur.get("over")}%，t90 {cur.get("t90_ms")} ms'
                    f'（判据 PM≥55°，Smax≤1.4，过冲≤5%）')
            sg = _sug(s, name)
            if ax.get('verdict') == 'suggest':
                sugtxt = f'{_fmt(sg["suggested"])}' if sg else ''
                out.append(_row('速率环（内环）', name, mean, pv, dv, 'adjust',
                                base + f'。模型最优 P={des.get("P")} D={des.get("D")}',
                                suggested=sugtxt or f'P→{des.get("P")}',
                                confidence=(sg or {}).get('confidence', '中'),
                                fallback=f'模型最优 P={des.get("P")} / D={des.get("D")}；单步 ≤10%'))
            else:
                ev = base + '。三条判据都过 → 保持'
                if suf == 'D' and des.get('D') is not None:
                    ev += f'（模型 ITAE 最优 D={des.get("D")}，现值仍在判据内，不动）'
                if suf == 'I' and des.get('I') is not None:
                    ev += f'（模型最优 I={des.get("I")}，按 I/P 比例随 P）'
                if ax.get('verdict') == 'infeasible':
                    out.append(_row('速率环（内环）', name, mean, pv, dv, 'warn',
                                    base + '。模型下找不到同时满足三条的 P/D，先查延迟/滤波/机架', suggested='暂不改'))
                else:
                    out.append(_row('速率环（内环）', name, mean, pv, dv, 'ok', ev))
    return out


def _px4_yaw_rows(s):
    out = []
    params = s.get('params') or {}
    defs = s.get('defaults') or {}
    ex = (s.get('gain_analysis') or {}).get('extra') or {}
    lag = ex.get('yaw_lag_ms')
    err = ex.get('yaw_err_rms')
    if lag is not None:
        ev = (f'|偏航速率指令|>15 deg/s 的段 {ex.get("yaw_n")} 个采样：实际滞后 {lag:.0f} ms，'
              f'跟随误差 RMS {err} deg/s（判据：滞后 ≤100 ms）')
        st = 'ok' if lag <= 100 else 'warn'
    else:
        ev = '日志里没有足够大的偏航指令段（|YDes|>15 deg/s），未量到滞后'
        st = 'unjudged'
    _emit(out, '偏航', ('MC_YAWRATE_P', 'MC_YAWRATE_I', 'MPC_MAN_Y_TAU', 'MC_YAW_TQ_CUTOFF', 'MC_YAW_P'),
          params, defs, st, ev,
          suggested='' if st != 'warn' else '看滞后来源：MPC_MAN_Y_TAU↓ / MC_YAWRATE_P↑ / MC_YAW_TQ_CUTOFF↑')
    return out


def _px4_att_rows(s):
    out = []
    params = s.get('params') or {}
    defs = s.get('defaults') or {}
    hv = s.get('hover') or {}
    ar, ap = hv.get('att_roll_rms'), hv.get('att_pitch_rms')
    if ar is not None:
        ev = (f'静悬 {hv.get("seconds")} s 姿态跟踪误差 RMS：横滚 {ar}° / 俯仰 {ap}°（判据 <2°）')
        st = 'ok' if max(ar, ap) <= 2.0 else 'warn'
    else:
        ev = '没有静悬段（摇杆回中窗口），未量到姿态跟踪误差'
        st = 'unjudged'
    _emit(out, '姿态环（外环）', ('MC_ROLL_P', 'MC_PITCH_P'), params, defs, st,
          ev + ('；τ≈1/P' if any(params.get(n) for n in ('MC_ROLL_P', 'MC_PITCH_P')) else ''))
    ff = params.get('MC_REF_FF')
    sg = _sug(s, 'MC_REF_FF')
    if sg is not None:
        if isinstance(sg.get('suggested'), str):
            out.append(_row('姿态环（外环）', 'MC_REF_FF', PX4_MEANING['MC_REF_FF'], ff, defs.get('MC_REF_FF'),
                            'ok', sg.get('reason', ''), confidence=sg.get('confidence', '')))
        else:
            out.append(_row('姿态环（外环）', 'MC_REF_FF', PX4_MEANING['MC_REF_FF'], ff, defs.get('MC_REF_FF'),
                            'adjust', sg.get('reason', ''), suggested=_fmt(sg.get('suggested')),
                            confidence=sg.get('confidence', ''), fallback='嫌硬再 0.2；还嫌肉回 0.5'))
    else:
        out.append(_row('姿态环（外环）', 'MC_REF_FF', PX4_MEANING['MC_REF_FF'], ff, defs.get('MC_REF_FF'),
                        'ok' if ff is not None and float(ff) < 0.6 else 'warn',
                        f'当前 {_fmt(ff)}（默认 0）：<0.6 视为安全范围，静悬速率环 RMS 见速率环各行；≥0.6 会放大抖动'))
    out.append(_row('姿态环（外环）', 'MC_MAN_TILT_TAU', PX4_MEANING['MC_MAN_TILT_TAU'],
                    params.get('MC_MAN_TILT_TAU'), defs.get('MC_MAN_TILT_TAU'),
                    'ok' if st == 'ok' else ('unjudged' if st == 'unjudged' else 'warn'),
                    '杆→姿态指令一阶滤波 τ 只通过静悬姿态跟踪体现：' + ev
                    if st in ('ok', 'warn') else '没有静悬段数据，无法判 τ'))
    return out


def _px4_pos_rows(s):
    out = []
    params = s.get('params') or {}
    defs = s.get('defaults') or {}
    g = s.get('gain_analysis') or {}
    ex = g.get('extra') or {}
    calc = s.get('calc') or {}

    # ---- ACC_HOR / ACC_HOR_MAX：倾斜角上限 → 可达水平加速度（px4calc.acc_hor） ----
    ah = calc.get('acc_hor') or {}
    sg = _sug(s, 'MPC_ACC_HOR')
    if sg is not None:
        out.append(_row('位置与高度环', 'MPC_ACC_HOR', PX4_MEANING.get('MPC_ACC_HOR', ''),
                        params.get('MPC_ACC_HOR'), defs.get('MPC_ACC_HOR'), 'adjust',
                        sg.get('reason', ''), suggested=_fmt(sg.get('suggested')),
                        confidence=sg.get('confidence', '中'),
                        fallback='想更保守再降 0.5；嫌机动肉回原值'))
    elif ah and ah.get('limit') is not None:
        out.append(_row('位置与高度环', 'MPC_ACC_HOR', PX4_MEANING.get('MPC_ACC_HOR', ''),
                        params.get('MPC_ACC_HOR'), defs.get('MPC_ACC_HOR'), 'ok',
                        f'倾斜角上限 g·tan(MPC_TILTMAX_AIR={ah.get("tiltmax"):g}°) = {ah.get("limit"):g} m/s² ≥ '
                        f'MPC_ACC_HOR={_fmt(params.get("MPC_ACC_HOR"))}；armed 段 a_h p95={ah.get("p95")}、'
                        f'顶限（≥99.5% 上限）占 {ah.get("clamp_pct")}%（n={ah.get("n")}）'))
    else:
        out.append(_row('位置与高度环', 'MPC_ACC_HOR', PX4_MEANING.get('MPC_ACC_HOR', ''),
                        params.get('MPC_ACC_HOR'), defs.get('MPC_ACC_HOR'), 'unjudged',
                        f'没有 trajectory_setpoint 或 MPC_TILTMAX_AIR，算不了 a_h 顶限占比；'
                        f'当前 {_fmt(params.get("MPC_ACC_HOR"))}（默认 {_fmt(defs.get("MPC_ACC_HOR"))}）'))
    sg2 = _sug(s, 'MPC_ACC_HOR_MAX')
    pm = params.get('MPC_POS_MODE')
    mode4 = pm is not None and int(pm) == 4
    if sg2 is not None:
        out.append(_row('位置与高度环', 'MPC_ACC_HOR_MAX', PX4_MEANING.get('MPC_ACC_HOR_MAX', ''),
                        params.get('MPC_ACC_HOR_MAX'), defs.get('MPC_ACC_HOR_MAX'), 'warn',
                        sg2.get('reason', ''), suggested=_fmt(sg2.get('suggested')),
                        confidence=sg2.get('confidence', '低')))
    elif mode4:
        out.append(_row('位置与高度环', 'MPC_ACC_HOR_MAX', PX4_MEANING.get('MPC_ACC_HOR_MAX', ''),
                        params.get('MPC_ACC_HOR_MAX'), defs.get('MPC_ACC_HOR_MAX'), 'ok',
                        f'MPC_POS_MODE=4（加速度模式）下不生效（PX4 文档：mode 4 用 MPC_ACC_HOR），'
                        f'当前 {_fmt(params.get("MPC_ACC_HOR_MAX"))} 只影响切到其它模式时'))
    else:
        out.append(_row('位置与高度环', 'MPC_ACC_HOR_MAX', PX4_MEANING.get('MPC_ACC_HOR_MAX', ''),
                        params.get('MPC_ACC_HOR_MAX'), defs.get('MPC_ACC_HOR_MAX'), 'unjudged',
                        f'当前 {_fmt(params.get("MPC_ACC_HOR_MAX"))}（默认 {_fmt(defs.get("MPC_ACC_HOR_MAX"))}）'))

    # ---- JERK：px4calc.jerk 先判「限值有没有在起作用」；触限/接近时退回 px4gain 的回杆斜率判据 ----
    jk = calc.get('jerk') or {}
    jv = g.get('jerk') or {}
    sg = _sug(s, 'MPC_JERK_MAX')
    jd = params.get('MPC_JERK_MAX')
    if sg is not None:
        opt = bool(sg.get('optional'))
        out.append(_row('位置与高度环', 'MPC_JERK_MAX', PX4_MEANING['MPC_JERK_MAX'], jd, defs.get('MPC_JERK_MAX'),
                        'warn' if opt else 'adjust', sg.get('reason', ''),
                        suggested=('可选 ' if opt else '') + _fmt(sg.get('suggested')) + ('（不是首要问题）' if opt else ''),
                        confidence=sg.get('confidence', ''),
                        fallback='嫌刹车迟可回原值' if jk.get('verdict') == 'lower' else '嫌回杆跳回原值'))
    elif jk.get('verdict') == 'not_binding':
        out.append(_row('位置与高度环', 'MPC_JERK_MAX', PX4_MEANING['MPC_JERK_MAX'], jd, defs.get('MPC_JERK_MAX'),
                        'ok',
                        f'限值 {_fmt(jd)} 未触限：armed 段 jerk（trajectory_setpoint 加速度差分）'
                        f'p50={jk.get("p50")}、p95={jk.get("p95")}、p99={jk.get("p99")}、max={jk.get("mx")} m/s³，'
                        f'触到 0.9×限值占 {jk.get("bind_pct")}%；按 p99 取整后与现值差不到 2.5 → 保持'))
    elif jk.get('verdict') == 'insufficient':
        out.append(_row('位置与高度环', 'MPC_JERK_MAX', PX4_MEANING['MPC_JERK_MAX'], jd, defs.get('MPC_JERK_MAX'),
                        'unjudged',
                        f'本趟几乎没机动（轨迹水平加速度 ≥2 m/s² 的时间不到 2%；jerk p95={jk.get("p95")}），'
                        f'测不到 jerk 需求；要判需飞一段带杆量/松杆刹车的定点轨迹'))
    elif jk.get('verdict') in ('binding', 'near'):
        out.append(_row('位置与高度环', 'MPC_JERK_MAX', PX4_MEANING['MPC_JERK_MAX'], jd, defs.get('MPC_JERK_MAX'),
                        'ok',
                        f'jerk（加速度设定差分）p50={jk.get("p50")}、p95={jk.get("p95")}、p99={jk.get("p99")}、'
                        f'max={jk.get("mx")} m/s³，触到 0.9×限值占 {jk.get("bind_pct")}% —— '
                        + ('限值在起作用' if jk.get('verdict') == 'binding' else '限值接近但基本没顶住')))
    elif jv.get('verdict') == 'ok' and jv.get('slew_med') is not None:
        out.append(_row('位置与高度环', 'MPC_JERK_MAX', PX4_MEANING['MPC_JERK_MAX'], jd, defs.get('MPC_JERK_MAX'),
                        'ok',
                        f'回杆推力斜率中位 {jv.get("slew_med")} /s（理论 {jv.get("expected")} /s，n={jv.get("n")}）'
                        + (f'，松杆→减速 {jv.get("brake_onset")} s' if jv.get('brake_onset') is not None else '')
                        + '（判据 ≤2.0 /s，刹车 ≤0.4 s）'))
    else:
        out.append(_row('位置与高度环', 'MPC_JERK_MAX', PX4_MEANING['MPC_JERK_MAX'], jd, defs.get('MPC_JERK_MAX'),
                        'unjudged', '日志里没有足够的轨迹/油门回杆事件，判不了 jerk 限值'))

    # ---- TILT（倾角与推力余量，沿用 px4gain.extra） ----
    tm = ex.get('tilt_max')
    for name in ('MPC_MAN_TILT_MAX', 'MPC_TILTMAX_AIR'):
        if tm is None:
            ev = '没有姿态数据'
            st = 'unjudged'
        elif ex.get('tilt_need_max') is None:
            ev = (f'实测最大倾角 {tm}°（≤5°：本趟没有大倾角机动），算不出 hover/cos(倾角) 的推力余量；'
                  f'当前 {_fmt(params.get(name))}（默认 {_fmt(defs.get(name))}）')
            st = 'unjudged'
        else:
            margin = ex.get('tilt_margin_pct')
            thr_lim = ex.get('thr_max_param')
            ev = (f'实测最大倾角 {tm}°；按 hover/cos(倾角) 需推力 {_fmt(ex.get("tilt_need_max"))}，'
                  f'上限 MPC_THR_MAX={_fmt(thr_lim)} → 余量 {_fmt(margin)}%（判据 ≥5%）')
            st = 'ok' if (margin is not None and margin >= 5) else 'warn'
        out.append(_row('位置与高度环', name, PX4_MEANING.get(name, ''), params.get(name), defs.get(name),
                        st, ev))
    return out


def _px4_vert_rows(s):
    out = []
    params = s.get('params') or {}
    defs = s.get('defaults') or {}
    for name in ('MPC_Z_VEL_MAX_UP', 'MPC_Z_VEL_MAX_DN', 'MPC_ACC_UP_MAX', 'MPC_ACC_DOWN_MAX'):
        out.append(_row('垂直通道', name, PX4_MEANING.get(name, ''), params.get(name), defs.get(name),
                        'unjudged',
                        '需要可靠的「下降—松杆」切段（lps.vz 有 NaN 段、与实测对不齐），工具未建；'
                        f'当前 {_fmt(params.get(name))} vs 默认 {_fmt(defs.get(name))}'))
    return out


def _px4_hover_rows(s):
    out = []
    params = s.get('params') or {}
    defs = s.get('defaults') or {}
    mot = s.get('motor') or {}
    calc = s.get('calc') or {}
    hv = calc.get('hover') or {}
    sg = _sug(s, 'MPC_THR_HOVER')
    pv = params.get('MPC_THR_HOVER')
    if sg is not None:
        out.append(_row('悬停推力', 'MPC_THR_HOVER', PX4_MEANING['MPC_THR_HOVER'], pv, defs.get('MPC_THR_HOVER'),
                        'warn', sg.get('reason', ''), suggested=_fmt(sg.get('suggested')),
                        confidence=sg.get('confidence', '低'), fallback='EKF 有效后自动接管，可不动'))
    elif hv and hv.get('measured') is not None:
        out.append(_row('悬停推力', 'MPC_THR_HOVER', PX4_MEANING['MPC_THR_HOVER'], pv, defs.get('MPC_THR_HOVER'),
                        'ok', f'悬停推力实测：EKF 估计 {_fmt(hv.get("he"))}、推力设定悬停中位 {_fmt(hv.get("tsp"))}、'
                              f'四路电机均值中位 {_fmt(hv.get("motor"))} → 中位 {hv["measured"]:.3f}，'
                              f'与参数差 ≤0.03（v1.18 由 hover_thrust_estimate 接管，参数只是初值）'))
    elif mot.get('hover_throttle'):
        out.append(_row('悬停推力', 'MPC_THR_HOVER', PX4_MEANING['MPC_THR_HOVER'], pv, defs.get('MPC_THR_HOVER'),
                        'ok', f'实测悬停推力 {mot.get("hover_throttle"):.3f} 与参数差 ≤0.04'))
    else:
        out.append(_row('悬停推力', 'MPC_THR_HOVER', PX4_MEANING['MPC_THR_HOVER'], pv, defs.get('MPC_THR_HOVER'),
                        'unjudged', '没有悬停段电机数据'))
    return out


def _px4_ekf_rows(s):
    out = []
    params = s.get('params') or {}
    defs = s.get('defaults') or {}
    hv = s.get('hover') or {}
    az = hv.get('alt_err_rms')
    alt_mode = params.get('MPC_ALT_MODE')
    hgt_ref = params.get('EKF2_HGT_REF')
    bad_combo = (alt_mode is not None and int(alt_mode) == 2 and hgt_ref is not None and int(hgt_ref) == 1)
    if bad_combo:
        st = 'warn'
        ev = 'MPC_ALT_MODE=2（贴地保持）+ EKF2_HGT_REF=1（GNSS 高度）叠加：定高会跟 GPS 高度与地形走'
    elif az is not None:
        st = 'ok' if az <= 0.1 else 'warn'
        ev = f'静悬段高度跟踪 RMS {az} m（判据 <0.1 m）'
    else:
        st = 'unjudged'
        ev = '没有静悬段高度数据'
    _emit(out, '高度源与估计器', ('EKF2_HGT_REF', 'MPC_ALT_MODE', 'EKF2_RNG_CTRL'), params, defs, st, ev)
    e = s.get('ekf') or {}
    if e.get('kind') == 'px4_test_ratio':
        mp = e.get('mag_p95')
        st2 = 'ok' if (mp is not None and mp < 1.0) else 'warn'
        gv = e.get('grav_p95')
        st_grav = 'ok' if (gv is None or (gv < 1.0 and (e.get('grav_over1') or 0) <= 5)) else 'warn'
        ev2 = (f'EKF 检验比 p95：GPS vel {e.get("vel_p95")} / pos {e.get("pos_p95")}、'
               f'磁力计 {mp}（{e.get("mag_over1")}% 时刻 >1）、气压 {e.get("hgt_p95")}、'
               f'加速度计(gravity) {gv}（{e.get("grav_over1")}% 时刻 >1）；'
               f'cs_mag_hdg 为 1 的时间占比 {e.get("mag_hdg_on", "—")}%')
        rs = e.get('resets') or {}
        if rs.get('total'):
            ev2 += (f'；EKF 重置共 {rs["total"]} 次，其中飞行中 {rs.get("inflight", 0)} 次'
                    + ('（' + '、'.join(f'{x["t"]} s {x["what"]}' for x in rs.get('events', [])[:2]) + '）'
                       if rs.get('inflight') else '（全在起降段）'))
        out.append(_row('高度源与估计器', '（非参数）EKF 检验比', '创新检验：检验比 >1 = 该观测被拒', '—', '—',
                        st2 if st_grav == 'ok' else 'warn', ev2,
                        suggested=('' if st2 == 'ok' and st_grav == 'ok' else
                                   ('加速度计检验比超线多与振动/加速度噪声有关，先看陷波（见滤波组）' if st_grav == 'warn'
                                    and st2 == 'ok' else '室外重标罗盘 / 查磁干扰，不是 PID 问题'))))
    return out


def _px4_filter_rows(s):
    out = []
    params = s.get('params') or {}
    defs = s.get('defaults') or {}
    vib = s.get('vibration') or {}
    gfft = vib.get('frequency') or {}
    hz = gfft.get('hz')
    calc = s.get('calc') or {}
    fc = calc.get('filters') or {}
    bands = fc.get('bands') or []
    fft_txt = (f'sensor_gyro_fft：{gfft.get("n")} 个采样（采样率 {gfft.get("sample_rate_hz", 0):.0f} Hz），'
               f'主峰 {hz:.0f} Hz（各轴 {gfft.get("axis_hz")}）、SNR {gfft.get("snr_db")} dB'
               if hz else 'sensor_gyro_fft：没有（IMU_GYRO_FFT_EN 没开或日志里没写）')
    band_txt = ''
    if bands:
        band_txt = '；峰簇：' + '、'.join(
            f'{b["hz"]:.0f} Hz（p5–p95 {b["p5"]:.0f}–{b["p95"]:.0f}，占总峰 {100 * b["share"]:.0f}%'
            + (f'，{b["by"]} 覆盖' if b.get('by') else '，未覆盖') + '）' for b in bands[:3])

    def _add(name, status, ev, sug=None, conf='', fallback=''):
        out.append(_row('滤波', name, PX4_MEANING.get(name, ''), params.get(name), defs.get(name),
                        status, ev, suggested='' if sug is None else _fmt(sug), confidence=conf,
                        fallback=fallback))

    # ---- 在机 FFT 开关 ----
    fe = params.get('IMU_GYRO_FFT_EN')
    if gfft.get('n'):
        _add('IMU_GYRO_FFT_EN', 'ok', f'在跑：{fft_txt}')
    else:
        _add('IMU_GYRO_FFT_EN', 'warn' if fe is not None and int(fe or 0) == 0 else 'unjudged',
             '日志里没有 sensor_gyro_fft：IMU_GYRO_FFT_EN 关着或没写这个数据集；开着它才有峰频，动态陷波也靠它找峰')

    # ---- 陷波：由 px4calc.filters 决定走静态 / 动态 / 已覆盖 / 不必加 NF1 ----
    verdict = fc.get('verdict') or ('no_fft' if not hz else '')
    notes = '；'.join(fc.get('notes') or [])
    dnf = params.get('IMU_GYRO_DNF_EN')
    nf0 = params.get('IMU_GYRO_NF0_FRQ')
    if verdict == 'suggest_dnf':
        sg_ = _sug(s, 'IMU_GYRO_DNF_EN')
        if sg_ is not None:
            _add('IMU_GYRO_DNF_EN', 'adjust', sg_.get('reason', '') + band_txt, sg_.get('suggested'),
                 sg_.get('confidence', '高'),
                 fallback=f'不想用动态：静态 IMU_GYRO_NF0_FRQ={hz:.0f}、NF0_BW=25 也等效' if hz else '')
        else:
            _add('IMU_GYRO_DNF_EN', 'ok', '已开动态陷波' + band_txt)
        _emit(out, '滤波', ('IMU_GYRO_NF0_FRQ', 'IMU_GYRO_NF0_BW', 'IMU_GYRO_NF1_FRQ', 'IMU_GYRO_NF1_BW'),
              params, defs, 'na', '这次建议走动态陷波（DNF_EN 0→2），静态陷波这几格不用动')
    elif verdict == 'suggest_static':
        g_ = _sug(s, 'IMU_GYRO_NF0_FRQ') or _sug(s, 'IMU_GYRO_NF0_BW')
        _add('IMU_GYRO_DNF_EN', 'na',
             f'这次走静态陷波（峰稳定，但 FFT 有效峰占比/SNR 对动态跟踪不算宽裕）；IMU_GYRO_DNF_EN 保持 '
             f'{_fmt(dnf)}。' + ((g_ or {}).get('reason', '')) + band_txt,
             fallback='以后换桨 / 转速范围变化大再考虑 DNF_EN=2（位掩码 bit1=在机 FFT）')
        band_txt_p = band_txt.replace('，未覆盖）', '，将由 NF0 覆盖）', 1)
        for nm in ('IMU_GYRO_NF0_FRQ', 'IMU_GYRO_NF0_BW', 'IMU_GYRO_NF1_FRQ', 'IMU_GYRO_NF1_BW'):
            sg_ = _sug(s, nm)
            if sg_ is not None:
                _add(nm, 'adjust', sg_.get('reason', '') + '；' + band_txt_p.lstrip('；'), sg_.get('suggested'),
                     sg_.get('confidence', '高'))
            elif nm.startswith('IMU_GYRO_NF0'):
                _add(nm, 'ok', '本趟取值与建议一致' + band_txt_p)
            elif float(params.get('IMU_GYRO_NF1_FRQ') or 0) > 0:
                _add(nm, 'ok', '已开' + band_txt_p)
            else:
                _add(nm, 'ok', '未启用（本次只治主峰簇，次峰簇要不要加 NF1 需高率陀螺确认能量）' + band_txt_p)
    elif verdict in ('covered', 'ok_secondary_weak', 'secondary_unknown', 'secondary_uncovered', 'dnf_on', 'ok'):
        on = (dnf is not None and int(dnf or 0) != 0) or (nf0 is not None and float(nf0 or 0) > 0)
        ev = (f'IMU_GYRO_DNF_EN={_fmt(dnf)}、NF0={_fmt(params.get("IMU_GYRO_NF0_FRQ"))}/'
              f'{_fmt(params.get("IMU_GYRO_NF0_BW"))}、NF1={_fmt(params.get("IMU_GYRO_NF1_FRQ"))}/'
              f'{_fmt(params.get("IMU_GYRO_NF1_BW"))}' + band_txt
              + ((f'；{notes}') if notes else ''))
        _add('IMU_GYRO_DNF_EN', 'ok' if on else 'warn', ev)
        cov0 = any(b.get('by') == 'NF0' for b in bands)
        main = bands[0] if bands else None
        cov0_main = bool(main and main.get('by') == 'NF0')
        c0 = next((b for b in bands if b.get('by') == 'NF0'), None)
        if cov0_main:
            nf0_txt = '已开、覆盖主峰簇'
        elif cov0:
            nf0_txt = (f'已开、覆盖 {c0["hz"]:.0f} Hz 簇（{100 * c0["share"]:.0f}%）；'
                       f'主峰簇 {main["hz"]:.0f} Hz（{100 * main["share"]:.0f}%）未覆盖'
                       + (f'，陷波后高率陀螺在该频点仅 {main["amp_post"]:.2f} deg/s（噪声量级）→ 不必加 NF1'
                          if main.get('amp_post') is not None else '，缺高率陀螺判不了要不要加 NF1'))
        else:
            nf0_txt = '已开' if (nf0 and float(nf0) > 0) else '未开'
        for nm in ('IMU_GYRO_NF0_FRQ', 'IMU_GYRO_NF0_BW'):
            _add(nm, 'ok' if (cov0 or (nf0 and float(nf0) > 0)) else 'warn', nf0_txt + band_txt)
        cov1 = any(b.get('by') == 'NF1' for b in bands)
        for nm in ('IMU_GYRO_NF1_FRQ', 'IMU_GYRO_NF1_BW'):
            if float(params.get('IMU_GYRO_NF1_FRQ') or 0) > 0:
                _add(nm, 'ok', ('已开、覆盖第二个峰簇' if cov1 else '已开') + band_txt)
            else:
                _add(nm, 'ok', '未启用：' + (notes or '没有需要 NF1 的未覆盖峰簇') + band_txt)
    elif verdict == 'suggest_nf1':
        _add('IMU_GYRO_DNF_EN', 'ok',
             f'IMU_GYRO_DNF_EN={_fmt(dnf)}、NF0={_fmt(nf0)} 已覆盖主峰簇；另有未覆盖峰簇' + band_txt)
        for nm in ('IMU_GYRO_NF0_FRQ', 'IMU_GYRO_NF0_BW'):
            _add(nm, 'ok', '已覆盖主峰簇' + band_txt)
        for nm in ('IMU_GYRO_NF1_FRQ', 'IMU_GYRO_NF1_BW'):
            sg_ = _sug(s, nm)
            if sg_ is not None:
                _add(nm, 'adjust', sg_.get('reason', '') + band_txt, sg_.get('suggested'),
                     sg_.get('confidence', '中'))
            else:
                _add(nm, 'ok', '已开' + band_txt)
    else:
        _emit(out, '滤波', ('IMU_GYRO_DNF_EN', 'IMU_GYRO_NF0_FRQ', 'IMU_GYRO_NF0_BW',
                            'IMU_GYRO_NF1_FRQ', 'IMU_GYRO_NF1_BW'), params, defs,
              'unjudged', '日志里没有 sensor_gyro_fft 也没有高率陀螺，定不了谐振频率，陷波无从下手')

    # ---- 总低通：有高率陀螺时由 px4calc.filters 算衰减/相位代价；否则照旧「未判」 ----
    ci = fc.get('cutoff_info') or {}
    for name in ('IMU_GYRO_CUTOFF', 'IMU_DGYRO_CUTOFF'):
        cur_v, dflt = params.get(name), defs.get(name)
        if name == 'IMU_GYRO_CUTOFF' and ci and ci.get('verdict') in ('keep', 'ok', 'lower'):
            v = ci.get('verdict')
            _add(name, 'ok' if v in ('keep', 'ok') else 'warn', ci.get('note', ''),
                 ci.get('suggested') if v == 'lower' else None, conf='低' if v == 'lower' else '')
        elif name == 'IMU_GYRO_CUTOFF' and ci and ci.get('note'):
            _add(name, 'unjudged', ci.get('note', ''))
        else:
            _add(name, 'unjudged',
                 '截止频率是否合适要看原始高频 PSD（log 里的 sensor_combined 只有 200 Hz）；'
                 + (f'本日志有在机 FFT 峰频 {hz:.0f} Hz 可作旁证，但 PSD 才定得了截止频率。' if hz else
                    '本日志既没有高频 IMU 也没有 sensor_gyro_fft。')
                 + f'当前 {_fmt(cur_v)} Hz（默认 {_fmt(dflt)}）')
    return out


AP_MEANING = {
    'ATC_RAT_RLL_P': '横滚速率环 P（s/rad）。',
    'ATC_RAT_RLL_I': '横滚速率环 I（1/rad）。',
    'ATC_RAT_RLL_D': '横滚速率环 D（s²/rad），放大陀螺噪声。',
    'ATC_RAT_PIT_P': '俯仰速率环 P（s/rad）。',
    'ATC_RAT_PIT_I': '俯仰速率环 I（1/rad）。',
    'ATC_RAT_RLL_FLTD': '速率环 D 项低通截止频率（Hz）。',
    'ATC_RAT_RLL_FLTE': '速率环误差低通（Hz），0=关闭。',
    'ATC_ANG_RLL_P': '横滚角度环 P（1/s）。',
    'ATC_RAT_YAW_P': '偏航速率环 P（s/rad）。',
    'ATC_RAT_YAW_I': '偏航速率环 I（1/rad）。',
    'ATC_RAT_YAW_D': '偏航速率环 D（s²/rad）。',
    'INS_GYRO_FILTER': '陀螺总低通截止频率（Hz）。',
    'INS_HNTCH_ENABLE': '谐波陷波器总开关（0 关），压机架/桨谐振。',
    'INS_LOG_BAT_MASK': '高频 IMU 批量采样开关，打开才能做 FFT。',
    'ATC_RAT_RLL_SMAX': 'P+D 输出压摆率上限（0=不限）。',
    'MOT_THST_HOVER': '悬停油门比例（0–1）。',
}


def _ap_rows(s):
    out = []
    params = s.get('params') or {}
    defs = s.get('defaults') or {}
    rate = s.get('rate') or {}
    vib = s.get('vibration') or {}
    mot = s.get('motor') or {}
    audit = s.get('audit') or []
    finds = s.get('findings') or []
    hv = s.get('hover') or {}
    st_vib = (vib.get('p95') or [0, 0, 0])[2] > 30
    # 速率环 P/I/D
    for pfx, ax in (('ATC_RAT_RLL', 'roll'), ('ATC_RAT_PIT', 'pitch')):
        for suf in ('P', 'I', 'D'):
            name = f'{pfx}_{suf}'
            pv, dv = params.get(name), defs.get(name)
            sg = _sug(s, name)
            rms = rate.get(f'{ax}_rms')
            if st_vib:
                out.append(_row('速率环（内环）', name, AP_MEANING.get(name, ''), pv, dv, 'unjudged',
                                '振动超标（p95>30），先治振动再谈增益；相位裕度/超调无从可信辨识'))
            elif sg is not None and isinstance(sg.get('suggested'), (int, float)):
                out.append(_row('速率环（内环）', name, AP_MEANING.get(name, ''), pv, dv, 'adjust',
                                sg.get('reason', ''), suggested=_fmt(sg.get('suggested')),
                                confidence=sg.get('confidence', '中')))
            elif rms is not None:
                d = None
                try:
                    d = float(params.get(f'{pfx}_D')) / float(params.get(f'{pfx}_P'))
                except Exception:
                    pass
                ev = f'整段速率跟踪 RMS {rms:.2f} deg/s（判据 <5）；' + (
                    f'D/P={d:.3f}（默认量级 0.020，>0.04 会放大振动）' if d else '')
                out.append(_row('速率环（内环）', name, AP_MEANING.get(name, ''), pv, dv,
                                'warn' if rms > 5 else 'ok', ev))
    _emit(out, '滤波', ('ATC_RAT_RLL_FLTD', 'ATC_RAT_RLL_FLTE'), params, defs, 'unjudged',
          '需要 D/P 项分项数据与振动谱（开 INS_LOG_BAT_MASK 后才判）', AP_MEANING)
    _emit(out, '姿态环（外环）', ('ATC_ANG_RLL_P',), params, defs, 'unjudged',
          '没有静悬姿态跟踪误差的独立统计（本机未算）', AP_MEANING)
    _emit(out, '偏航', ('ATC_RAT_YAW_P', 'ATC_RAT_YAW_I', 'ATC_RAT_YAW_D'), params, defs, 'unjudged',
          '没有偏航阶跃段，未量到滞后', AP_MEANING)
    for name in ('INS_GYRO_FILTER', 'INS_HNTCH_ENABLE', 'INS_LOG_BAT_MASK', 'ATC_RAT_RLL_SMAX'):
        hit = next((a for a in audit if name in a.get('text', '')), None)
        fh = next((f for f in finds if name in (f.get('title', '') + f.get('evidence', ''))), None)
        sg = _sug(s, name)
        if sg is not None or hit or fh:
            txt = (sg or {}).get('reason') or (hit or {}).get('text') or (fh or {}).get('evidence', '')
            st = 'adjust' if sg is not None and not isinstance(sg.get('suggested'), str) else 'warn'
            out.append(_row('滤波' if name != 'ATC_RAT_RLL_SMAX' else '速率环（内环）', name,
                            AP_MEANING.get(name, ''), params.get(name), defs.get(name), st, txt,
                            suggested=_fmt((sg or {}).get('suggested', '')) if sg else '',
                            confidence=(sg or {}).get('confidence', '')))
        else:
            out.append(_row('滤波', name, AP_MEANING.get(name, ''), params.get(name), defs.get(name),
                            'unjudged', '日志里没有这一项的实测依据'))
    hvth = mot.get('hover_throttle')
    sg = _sug(s, 'MOT_THST_HOVER')
    if sg is not None:
        out.append(_row('悬停推力', 'MOT_THST_HOVER', AP_MEANING['MOT_THST_HOVER'], params.get('MOT_THST_HOVER'),
                        defs.get('MOT_THST_HOVER'), 'adjust', sg.get('reason', ''),
                        suggested=_fmt(sg.get('suggested')), confidence=sg.get('confidence', '')))
    elif hvth:
        _emit(out, '悬停推力', ('MOT_THST_HOVER',), params, defs, 'ok',
              f'实测悬停油门 {hvth:.3f} 与参数一致', AP_MEANING)
    else:
        _emit(out, '悬停推力', ('MOT_THST_HOVER',), params, defs, 'unjudged',
              '没有悬停段电机数据', AP_MEANING)
    return out


# ═══════════════════════════ 汇总 ═══════════════════════════

def build_rows(s):
    """返回 rows（按 GROUP_ORDER 排序、组内按 STATUS_ORDER 优先级稳定）。"""
    if s.get('flavor') == 'px4':
        rows = (_px4_rate_rows(s) + _px4_att_rows(s) + _px4_yaw_rows(s) + _px4_pos_rows(s)
                + _px4_vert_rows(s) + _px4_hover_rows(s) + _px4_ekf_rows(s) + _px4_filter_rows(s))
    else:
        rows = _ap_rows(s)
    return rows


def counts(rows):
    c = {k: 0 for k in STATUS}
    for r in rows:
        c[r['status']] = c.get(r['status'], 0) + 1
    return c


def summary_line(rows):
    c = counts(rows)
    parts = [f'{STATUS[k][0]} {c[k]}' for k in STATUS_ORDER if c.get(k)]
    return '共 %d 个参数：' % len(rows) + ' / '.join(parts)


def render_html(s, rows=None):
    """参数体检卡片（专业版）：按组表格。"""
    rows = rows if rows is not None else build_rows(s)
    out = []
    for grp in GROUP_ORDER:
        grp_rows = [r for r in rows if r['group'] == grp]
        if not grp_rows:
            continue
        tr = ''
        for r in grp_rows:
            label, color = STATUS[r['status']]
            cur = _fmt(r['current'])
            dflt = _fmt(r['default'])
            dev = '' if r['dev'] is None else f'（{r["dev"]:+.0f}%）'
            sug = r.get('suggested') or ''
            if sug:
                sug_html = (f'<b style="color:#c62828">{_esc(sug)}</b>'
                            + (f' <span class="foot">把握 {_esc(r["confidence"])}</span>' if r['confidence'] else ''))
            elif r['status'] == 'ok':
                sug_html = '保持'
            else:
                sug_html = '—'
            meaning = _esc(r['meaning'])
            ev = _esc(r.get('evidence', ''))
            out_row = (f'<tr><td><code>{_esc(r["name"])}</code></td><td>{meaning}</td>'
                       f'<td style="white-space:nowrap">{_esc(cur)}</td>'
                       f'<td style="white-space:nowrap">{_esc(dflt)}{_esc(dev)}</td>'
                       f'<td style="white-space:nowrap"><span class="pill" style="background:{color}">{label}</span></td>'
                       f'<td>{ev}</td><td>{sug_html}</td></tr>')
            tr += out_row
            if r.get('fallback'):
                tr += (f'<tr class="desc"><td></td><td colspan="6" class="foot">退路：{_esc(r["fallback"])}</td></tr>')
        out.append(f'''<div class="card"><h2>参数体检 · {grp}</h2>
        <table><tr><th style="width:150px">参数</th><th>含义（量纲）</th><th style="width:64px">当前</th>
        <th style="width:96px">默认（偏离）</th><th style="width:64px">判定</th><th>依据（本日志实测）</th>
        <th style="width:130px">建议 / 退路</th></tr>{tr}</table></div>''')
    return '\n'.join(out)


def _esc(x):
    return str(x).replace('&', '&amp;').replace('<', '&lt;').replace('>', '&gt;')


def text_table(s, rows=None):
    """CLI 用：按组输出纯文本表。"""
    rows = rows if rows is not None else build_rows(s)
    lines = []
    lines.append(summary_line(rows))
    for grp in GROUP_ORDER:
        grp_rows = [r for r in rows if r['group'] == grp]
        if not grp_rows:
            continue
        lines.append(f'[{grp}]')
        for r in grp_rows:
            label = STATUS[r['status']][0]
            dev = '' if r['dev'] is None else f' ({r["dev"]:+.0f}%)'
            cur = _fmt(r['current'])
            sug = r.get('suggested') or ''
            sug_txt = f' → {sug}' if sug else ''
            lines.append(f'  {r["name"]:20s} {cur:>8s}{dev:>8s}  [{label}]  {r["evidence"][:110]}')
            if sug_txt:
                lines.append(f'  {"":20s} 建议{sug_txt}  {r["meaning"][:60]}')
    return '\n'.join(lines)
