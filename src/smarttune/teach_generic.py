# -*- coding: utf-8 -*-
"""系统化教学模块（独立功能）：`smarttune teach <log>`

不是报告——是一份「看懂一份 PX4 / ArduPilot 日志 + 会调参」的课程，
示例数字与曲线全部来自当前日志（没有假数据）。

章节：
    1 怎么用这份手册
    2 控制层级（信号从哪到哪）
    3 一份日志的时间轴与模式
    4 逐信号（是什么 / 单位 / 好长什么样 / 判据 / 当前日志的数 + 曲线）
    5 参数逐个学（含义、量纲、默认、判据、当前值 + 当前判定）
    6 调参流程（9 步 + 记录模板）
    7 常见误判 12 条
    8 当前日志诊断
    9 小词典
"""
import math

import numpy as np

from . import config, paramcheck, svgplot

COL = {'blue': '#1565c0', 'green': '#2e7d32', 'red': '#c62828', 'orange': '#ef6c00',
       'purple': '#6a1b9a', 'gray': '#90a4ae', 'ink': '#37474f'}

TEACH_CSS = """
.step{display:flex;gap:12px;margin:10px 0;padding:10px 12px;background:#f8fafc;border-radius:8px;border:1px solid #e3e8ee}
.stepnum{flex:0 0 64px;font-size:13px;font-weight:700;color:#1565c0;padding-top:2px}
details.card>summary{cursor:pointer;font-size:15px;font-weight:600;color:#37474f}
.chart{margin:10px 0 4px;border:1px solid #e3e8ee;border-radius:8px;padding:6px 6px 4px;background:#fff}
.legend{font-size:12px;color:#6b7785;padding:0 4px 2px}
.lg{margin-right:14px;white-space:nowrap}
.lg i{display:inline-block;width:14px;height:3px;vertical-align:middle;margin-right:5px;border-radius:2px}
.modebar{display:flex;height:34px;border-radius:6px;overflow:hidden;margin:8px 0 2px;font-size:12.5px;color:#fff}
.modebar div{display:flex;align-items:center;justify-content:center;white-space:nowrap}
"""


def _esc(x):
    return str(x).replace('&', '&amp;').replace('<', '&lt;').replace('>', '&gt;')


def _down(t, y, n=1200):
    if len(t) <= n:
        return list(t), list(y)
    step = int(math.ceil(len(t) / n))
    return list(t[::step]), list(y[::step])


def _chart(series, xlim, ylim, ylabel='', hlines=(), xlabel='日志时间 (s)'):
    s2 = []
    for s in series:
        x, y = _down(np.asarray(s['x'], float), np.asarray(s['y'], float))
        s2.append(dict(label=s.get('label', ''), x=x, y=y, color=s.get('color', COL['blue']),
                       width=s.get('width', 1.4), dash=s.get('dash', '')))
    svg = svgplot.line_chart(s2, w=880, h=232, xlim=xlim, ylim=ylim, xlabel=xlabel,
                             ylabel=ylabel, hlines=hlines, pad=(66, 16, 42, 36))
    return f'<div class="chart">{svg}</div>'


# ═══════════════════ 取数（PX4 / ArduPilot 通用） ═══════════════════

def _rows(log, msg):
    r = log.by.get(msg)
    if not r:
        return None
    try:
        return np.array(r, dtype=float)
    except (TypeError, ValueError):
        return None


def _t(log, msg, t0):
    r = _rows(log, msg)
    if r is None:
        return None
    return r[:, 0] / 1e6 - t0


def extract(log):
    """把各信号整理成 dict：{'stick': {...}, 'att': {...}, ...}；缺失的键不出现。"""
    out = {}
    t0 = log.t0 / 1e6
    out['dur'] = float(log.duration)
    if getattr(log, 'is_px4', False):
        mcs = log.ds.get('manual_control_setpoint')
        if mcs is not None and len(mcs.get('timestamp', [])):
            out['stick'] = dict(t=mcs['timestamp'] / 1e6 - t0, roll=mcs['roll'],
                                pitch=mcs['pitch'], thr=mcs['throttle'])
        att = _rows(log, 'ATT')
        if att is not None and att.shape[1] >= 7:
            out['att'] = dict(t=_t(log, 'ATT', t0), roll=att[:, 2], des_roll=att[:, 3],
                              pitch=att[:, 5], des_pitch=att[:, 6])
        rt = _rows(log, 'RATE')
        if rt is not None and rt.shape[1] >= 7:
            out['rate'] = dict(t=_t(log, 'RATE', t0), rdes=rt[:, 1], r=rt[:, 2], pdes=rt[:, 3],
                               p=rt[:, 4], ydes=rt[:, 5], y=rt[:, 6])
        rc = _rows(log, 'RCOU')
        if rc is not None and rc.shape[1] > 2:
            out['rcou'] = dict(t=_t(log, 'RCOU', t0),
                               m=[rc[:, i] for i in range(1, min(5, rc.shape[1]))])
        ts = log.ds.get('vehicle_thrust_setpoint')
        if ts is not None and 'xyz[2]' in ts and len(ts['timestamp']):
            out['thrust'] = dict(t=ts['timestamp'] / 1e6 - t0, y=-np.asarray(ts['xyz[2]'], float))
        lp = log.ds.get('vehicle_local_position')
        if lp is not None and len(lp.get('timestamp', [])):
            out['lp'] = dict(t=lp['timestamp'] / 1e6 - t0, z=-np.asarray(lp['z'], float),
                             vz=np.asarray(lp.get('vz', np.full(len(lp['z']), np.nan)), float),
                             x=np.asarray(lp.get('x', np.full(len(lp['z']), np.nan)), float),
                             y=np.asarray(lp.get('y', np.full(len(lp['z']), np.nan)), float))
        lps = log.ds.get('vehicle_local_position_setpoint')
        if lps is not None and len(lps.get('timestamp', [])):
            out['lps'] = dict(t=lps['timestamp'] / 1e6 - t0, z=-np.asarray(lps['z'], float),
                              vz=np.asarray(lps.get('vz', np.full(len(lps['z']), np.nan)), float),
                              x=np.asarray(lps.get('x', np.full(len(lps['z']), np.nan)), float),
                              y=np.asarray(lps.get('y', np.full(len(lps['z']), np.nan)), float))
        vb = _rows(log, 'VIBE')
        if vb is not None and vb.shape[1] >= 5:
            out['vibe'] = dict(t=_t(log, 'VIBE', t0), z=vb[:, 4])
        bat = _rows(log, 'BAT')
        if bat is not None and bat.shape[1] >= 5:
            out['bat'] = dict(t=_t(log, 'BAT', t0), volt=bat[:, 2], curr=bat[:, 4])
        vs = log.ds.get('vehicle_status')
        if vs is not None and len(vs.get('timestamp', [])):
            out['mode'] = dict(t=vs['timestamp'] / 1e6 - t0, nav=vs['nav_state'].astype(int))
        he = log.ds.get('hover_thrust_estimate')
        if he is not None and len(he.get('timestamp', [])):
            v = he.get('valid', np.ones(len(he['hover_thrust']))) > 0.5
            if v.any():
                out['hover_est'] = float(np.median(he['hover_thrust'][v]))
        it = log.ds.get('estimator_innovation_test_ratios')
        if it is not None and 'mag_field[0]' in it and len(it['timestamp']):
            tt = it['timestamp'] / 1e6 - t0
            mag = np.sqrt(it['mag_field[0]'] ** 2 + it['mag_field[1]'] ** 2 + it['mag_field[2]'] ** 2)
            ghv = np.sqrt(it['gps_hvel[0]'] ** 2 + it['gps_hvel[1]'] ** 2)
            ghp = np.sqrt(it['gps_hpos[0]'] ** 2 + it['gps_hpos[1]'] ** 2)
            out['innov'] = dict(t=tt, mag=mag, gvel=ghv, gpos=ghp)
    else:
        rt = _rows(log, 'RATE')
        if rt is not None and rt.shape[1] >= 7:
            out['rate'] = dict(t=_t(log, 'RATE', t0), rdes=rt[:, 1], r=rt[:, 2], pdes=rt[:, 3],
                               p=rt[:, 4], ydes=rt[:, 5], y=rt[:, 6])
        att = _rows(log, 'ATT')
        if att is not None and att.shape[1] >= 7:
            out['att'] = dict(t=_t(log, 'ATT', t0), roll=att[:, 2], des_roll=att[:, 3],
                              pitch=att[:, 5], des_pitch=att[:, 6])
        vb = _rows(log, 'VIBE')
        if vb is not None and vb.shape[1] >= 5:
            out['vibe'] = dict(t=_t(log, 'VIBE', t0), z=vb[:, 4])
        rc = _rows(log, 'RCOU')
        if rc is not None and rc.shape[1] > 2:
            out['rcou'] = dict(t=_t(log, 'RCOU', t0),
                               m=[rc[:, i] for i in range(1, min(5, rc.shape[1]))])
        bat = _rows(log, 'BAT')
        if bat is not None and bat.shape[1] >= 5:
            out['bat'] = dict(t=_t(log, 'BAT', t0), volt=bat[:, 2], curr=bat[:, 4])
        rc2 = _rows(log, 'RCIN')
        if rc2 is not None and rc2.shape[1] >= 4:
            out['stick'] = dict(t=_t(log, 'RCIN', t0),
                                roll=(rc2[:, 1] - 1500) / 500.0,
                                pitch=(rc2[:, 2] - 1500) / 500.0,
                                thr=(rc2[:, 3] - 1500) / 500.0)
        ct = _rows(log, 'CTUN')
        if ct is not None:
            ia, ida = log.idx('CTUN', 'Alt'), log.idx('CTUN', 'DAlt')
            if ia is not None:
                out['lp'] = dict(t=_t(log, 'CTUN', t0), z=ct[:, ia],
                                 vz=None, x=None, y=None)
            if ida is not None:
                out['lps'] = dict(t=_t(log, 'CTUN', t0), z=ct[:, ida],
                                  vz=None, x=None, y=None)
        md = _rows(log, 'MODE')
        if md is not None:
            out['mode'] = dict(t=_t(log, 'MODE', t0), nav=md[:, 1].astype(int))
    return out


# ═══════════════════ 页面 ═══════════════════

def _kv_table(rows, head=('项目', '说明')):
    return ('<table><tr><th style="width:200px">' + head[0] + '</th><th>' + head[1] + '</th></tr>'
            + ''.join(f'<tr><td><b>{_esc(a)}</b></td><td>{b}</td></tr>' for a, b in rows)
            + '</table>')


def _sig_card(title, what, how, chart, cur=''):
    return (f'<div class="card"><h3 style="margin-top:0">{_esc(title)}</h3>'
            f'<p><b>是什么</b>：{what}</p>'
            f'<p><b>怎么看</b>：{how}</p>{chart}'
            + (f'<p class="ok-note">{cur}</p>' if cur else '') + '</div>')


def _page_css():
    return ('body{margin:0;background:#f5f7fa;color:#1f2933;font:15px/1.7 -apple-system,"Segoe UI","Noto Sans CJK SC","Microsoft YaHei",sans-serif}'
            '.wrap{max-width:960px;margin:0 auto;padding:26px 18px 70px}'
            'h1{font-size:24px;margin:0 0 4px}.sub{color:#6b7785;font-size:13.5px}'
            '.card{background:#fff;border:1px solid #e3e8ee;border-radius:12px;padding:18px 20px;margin:0 0 16px}'
            'h2{font-size:18px;margin:0 0 8px;padding-left:10px;border-left:4px solid #3949ab}'
            'h3{font-size:15px;margin:0 0 6px;color:#263238}'
            'table{width:100%;border-collapse:collapse;font-size:13.5px;margin-top:8px}'
            'th,td{text-align:left;padding:6px 8px;border-bottom:1px solid #e3e8ee;vertical-align:top}'
            'th{color:#6b7785;font-weight:600;background:#fafbfc}'
            'code{background:#eceff1;padding:1px 5px;border-radius:4px;font-size:12.5px}'
            'p{margin:6px 0}.foot{color:#6b7785;font-size:12.5px}'
            '.ok-note{background:#f1f8f2;border-left:3px solid #2e7d32;padding:6px 10px;border-radius:4px;font-size:13.5px}'
            '.pill{display:inline-block;font-size:12px;padding:0 8px;border-radius:999px;color:#fff}'
            + TEACH_CSS)


MODES_PX4 = {0: 'Manual 手动', 1: 'Altitude 定高', 2: 'Position 定点', 3: 'Mission 任务', 4: 'Loiter 悬停',
             5: 'RTL 返航', 6: 'Position Slow', 7: 'Guided Course', 8: 'Altitude Cruise', 10: 'Acro 特技',
             12: 'Descend 下降', 13: 'Termination', 14: 'Offboard 外部', 15: 'Stabilized 自稳',
             17: 'Takeoff 起飞', 18: 'Land 降落', 19: 'Follow', 20: 'PrecLand', 21: 'Orbit'}
MODES_AP = {0: 'Stabilize 自稳', 1: 'Acro 特技', 2: 'AltHold 定高', 3: 'Auto 任务', 4: 'Guided 引导',
            5: 'Loiter 留待', 6: 'RTL 返航', 7: 'Circle', 9: 'Land 降落', 11: 'Drift', 16: 'PosHold 定点',
            17: 'Brake 刹停'}


def _mode_bar(E, s, status):
    md = E.get('mode')
    if not md or md.get('nav') is None or len(md['nav']) < 2:
        return ''
    t = md['t']; nav = md['nav']
    names = MODES_PX4 if status.get('flavor') == 'px4' else MODES_AP
    ch = [0] + list(np.where(np.diff(nav) != 0)[0] + 1) + [len(nav)]
    colors = ['#5c6bc0', '#26a69a', '#8e24aa', '#ef6c00', '#c62828', '#00838f']
    total = float(t[-1] - t[0]) or 1.0
    bars = ''
    for k in range(len(ch) - 1):
        i0, i1 = ch[k], ch[k + 1] - 1
        dt = float(t[i1] - t[i0])
        if dt <= 0 or dt / total < 0.06:
            continue
        st = int(nav[i0])
        bars += (f'<div style="flex:{dt:.1f};background:{colors[k % len(colors)]}">'
                 f'{_esc(names.get(st, f"模式{st}"))} {t[i0]:.0f}–{t[i1]:.0f} s</div>')
    if not bars:
        return ''
    return f'<div class="modebar">{bars}</div>'


def render(s, log=None):
    """返回教学页完整 HTML。s = analyze.collect()['summary']，log = analyze.open_log(...)。"""
    E = extract(log) if log is not None else {}
    m = s.get('meta') or {}
    dur = E.get('dur') or float(m.get('duration') or 60.0)
    hv = s.get('hover') or {}
    p = []
    p.append('<!doctype html><html lang="zh-CN"><meta charset="utf-8">'
             '<title>日志看图与调参 · 系统教学</title>'
             f'<style>{_page_css()}</style><div class="wrap">')
    p.append(f'<h1>日志看图与调参 · 系统教学</h1>'
             f'<div class="sub">示例数据 = 当前日志：{_esc(m.get("file", ""))} · '
             f'{_esc(m.get("firmware", ""))} · {_esc(m.get("board", ""))} · {dur:.0f} s。'
             f'所有图表与数字都来自这份日志，不是示意假数据。</div>')

    # ── 1 ──
    p.append('<div class="card"><h2>1. 这份手册怎么用</h2>'
             '<p>建议按顺序读一遍（约 20 分钟）；以后调参时回来查第 6、7 节。</p>'
             '<table><tr><th style="width:110px">章节</th><th>读完你能</th></tr>'
             '<tr><td>2–3</td><td>说清「杆 → 姿态 → 速率 → 电机」这条链，知道日志的时间轴和模式怎么分段</td></tr>'
             '<tr><td>4</td><td>拿到任何一份日志，知道该看哪几个信号、每个信号「好」长什么样</td></tr>'
             '<tr><td>5</td><td>知道每个参数管什么、调大调小各会怎样（而不是背数字）</td></tr>'
             '<tr><td>6</td><td>按 9 步流程走完一次调参：从体检到复飞验证</td></tr>'
             '<tr><td>7</td><td>避开 12 个最常见的误判（比如把打杆当抖动）</td></tr>'
             '<tr><td>8–9</td><td>看当前这份日志的诊断结论；查不懂的词</td></tr>'
             '</table></div>')

    # ── 2 ──
    p.append('<div class="card"><h2>2. 控制层级：信号从哪到哪</h2>'
             '<p>飞控是一串「外环套内环」：</p>'
             '<pre style="background:#f7f9fb;border:1px solid #e3e8ee;border-radius:8px;padding:12px;'
             'font-size:13px;line-height:1.7;overflow:auto">'
             '摇杆（杆量 -1…+1）\n'
             '  ↓ 输入映射（expo / 倾角上限 / 加速度系数 / 前馈）\n'
             '姿态环（角度）：要倾多少度 → 「角度误差 → 角速度指令」   [MC_ROLL_P / MC_PITCH_P / MC_REF_FF]\n'
             '  ↓\n'
             '速率环（角速度）：要转多快 → 「角速度误差 → 扭矩」        [MC_*RATE_P / I / D]\n'
             '  ↓\n'
             '力矩 → 混控 → 四路电机推力                                   [MC_AIRMODE / 混控矩阵]\n'
             '\n'
             '位置环：位置误差 → 速度指令    [MPC_XY_P / MPC_XY_VEL_*]\n'
             '速度环：速度误差 → 加速度指令  [MPC_ACC_HOR / MPC_JERK_MAX]\n'
             '推力：加速度 → 归一化推力      [MPC_THR_HOVER]\n'
             '竖向：MPC_Z_VEL_* / MPC_ACC_UP_MAX / MPC_ACC_DOWN_MAX</pre>'
             '<p><b>判读口诀</b>：指令平、实际追不上 → 内环（速率/增益/延迟）；指令在抽 → 上游（外环/前馈/输入映射）；'
             '指令和实际都正常但机器抖 → 振动/机架，不是 PID。</p></div>')

    # ── 3 ──
    p.append('<div class="card"><h2>3. 一份日志的时间轴与模式</h2>'
             '<p>看任何指标前，先确认「这段是什么模式」。<b>定高（Altitude）只看高度；定点（Position）才看位置；'
             '手动/自稳只有姿态。</b>不同模式的判据不同，混在一起算等于白算。</p>')
    mb = _mode_bar(E, s, s)
    if mb:
        p.append(mb)
    p.append('<p class="foot">色块 = 模式切换（PX4: vehicle_status.nav_state；AP: MODE 消息）。'
             '下面的曲线横轴都是「日志开始后的秒数」。</p></div>')

    # ── 4 ──
    p.append('<div class="card"><h2>4. 逐信号：每个信号看什么</h2>'
             '<p>每个信号一张图。<b>只看三件事</b>：①期望线 vs 实际线（差多少）②线抖不抖'
             '（细密快抖=振动；慢晃=控制环）③有没有贴顶/贴底（饱和）。</p></div>')

    titles = []
    stk = E.get('stick')
    if stk:
        sers = [dict(label='横滚杆', x=stk['t'], y=stk['roll'], color=COL['blue']),
                dict(label='俯仰杆', x=stk['t'], y=stk['pitch'], color=COL['green']),
                dict(label='油门杆', x=stk['t'], y=stk['thr'], color=COL['orange'])]
        p.append(_sig_card(
            '4.1 摇杆（输入）',
            '飞手的动作，归一化到 −1…+1（0 = 杆回中）。先看它，才能分清「我在动」和「静悬」——'
            '报告里的静悬指标只用摇杆回中的那段算。',
            '三条线都贴 0 = 没打杆；哪条离开 0 就是在打杆。判据：静悬 = |roll/pitch| &lt; 0.08 且 |油门| &lt; 0.15。',
            _chart(sers, (0, dur), (-1.05, 1.05), ylabel='杆量'),
            (f'当前日志静悬段 {hv.get("seconds", "—")} s（摇杆回中窗口）。' if hv else '')))

    att = E.get('att')
    if att:
        sers = [dict(label='期望横滚 DesRoll', x=att['t'], y=att['des_roll'], color=COL['blue'], dash='stroke-dasharray="5 3"'),
                dict(label='实际横滚 Roll', x=att['t'], y=att['roll'], color=COL['blue'], width=1.8),
                dict(label='期望俯仰 DesPitch', x=att['t'], y=att['des_pitch'], color=COL['green'], dash='stroke-dasharray="5 3"'),
                dict(label='实际俯仰 Pitch', x=att['t'], y=att['pitch'], color=COL['green'], width=1.8)]
        allv = np.r_[att['roll'], att['pitch'], att['des_roll'], att['des_pitch']]
        ymax = float(np.nanmax(np.abs(allv))) if np.isfinite(allv).any() else 30.0
        ymax = min(90.0, max(15.0, ymax * 1.15))
        p.append(_sig_card(
            '4.2 姿态：期望 vs 实际（度）',
            'DesRoll/Roll（虚线/实线）= 飞控想要的倾角 vs 飞机实际倾角，单位度。这是<b>姿态环（外环）</b>的输出。',
            '两条线贴得越紧越好，差值就是姿态跟踪误差，静悬判据 &lt; 2°。打杆时稍有滞后正常（形状要一样）。',
            _chart(sers, (0, dur), (-ymax, ymax), ylabel='度 (°)'),
            (f'当前日志：静悬姿态跟踪 RMS 横滚 {hv.get("att_roll_rms", "—")}° / 俯仰 {hv.get("att_pitch_rms", "—")}°'
             f'（判据 &lt;2°）。' if hv else '当前日志没有静悬段姿态统计。')))

    rt = E.get('rate')
    if rt:
        sers = [dict(label='期望横滚速率 RDes', x=rt['t'], y=rt['rdes'], color=COL['blue'], dash='stroke-dasharray="5 3"'),
                dict(label='实际横滚速率 R', x=rt['t'], y=rt['r'], color=COL['blue'], width=1.8),
                dict(label='期望俯仰速率 PDes', x=rt['t'], y=rt['pdes'], color=COL['green'], dash='stroke-dasharray="5 3"'),
                dict(label='实际俯仰速率 P', x=rt['t'], y=rt['p'], color=COL['green'], width=1.8)]
        rate_s = s.get('rate') or {}
        p.append(_sig_card(
            '4.3 速率：期望 vs 实际（deg/s）',
            'RDes/PDes = 飞控给速率环下的「要转多快」，R/P = 陀螺测到的实际角速度。这是<b>速率环（内环）</b>，'
            '也是唯一直接推电机的那一层。',
            '实线跟着虚线走，误差 RMS 越小越稳，静悬判据 &lt; 5 deg/s。满杆贴到 ±220（MC_ROLLRATE_MAX）是限幅，不是故障。',
            _chart(sers, (0, dur), (-220, 220), ylabel='deg/s'),
            (f'当前日志：静悬速率环 RMS 横滚 {hv.get("rate_roll_rms", "—")} / 俯仰 {hv.get("rate_pitch_rms", "—")} deg/s；'
             f'全段 {rate_s.get("roll_rms", 0):.1f} / {rate_s.get("pitch_rms", 0):.1f} deg/s（含打杆机动）。'
             if hv else '')))

    rc = E.get('rcou')
    if rc and rc.get('m'):
        cols = [COL['red'], COL['blue'], COL['green'], COL['orange'], COL['purple']]
        sers = [dict(label=f'M{i + 1}', x=rc['t'], y=m, color=cols[i % len(cols)]) for i, m in enumerate(rc['m'])]
        mot = s.get('motor') or {}
        p.append(_sig_card(
            '4.4 电机输出（4 路）',
            '四颗电机的推力指令，换算成 1000–2000 的 PWM 刻度（1000 停，2000 满）。悬停在 1500–1700 左右。',
            '四路同升同降（可有一个固定小差）；任一路贴 1000 或 2000 = 饱和，加 PID 无效。饱和判据 &lt;5% 时间。',
            _chart(sers, (0, dur), (1000, 2000), ylabel='PWM', hlines=(1000, 2000)),
            (f'当前日志：饱和 {mot.get("sat_pct", "—")}% 时间；悬停中位 {mot.get("hover_pwm", "—")} μs'
             + (f'（约等于归一化推力 {mot.get("hover_throttle"):.2f}）' if mot.get('hover_throttle') else '') + '。'
             if mot else '')))

    th = E.get('thrust')
    if th:
        thc = s.get('params', {}).get('MPC_THR_HOVER')
        hlines = (float(thc),) if thc else ()
        p.append(_sig_card(
            '4.5 竖向推力（归一化 0–1）',
            'vehicle_thrust_setpoint 的竖向分量（取正）。它直接决定「往上推多远」，比看电机 PWM 更直接。',
            '悬停时贴住 MPC_THR_HOVER（或 EKF 估计值），别突然大幅跳变（跳 = 油门/JERK 参数问题，见 5）。',
            _chart([dict(label='竖向推力指令', x=th['t'], y=th['y'], color=COL['purple'])],
                   (0, dur), (0, max(1.0, float(np.nanmax(th['y'])) * 1.1)), ylabel='推力 (0–1)', hlines=hlines),
            (f'当前日志：EKF 估计悬停推力 {E.get("hover_est"):.3f}；'
             f'参数 MPC_THR_HOVER={paramcheck._fmt(thc)}。' if E.get('hover_est') else '')))

    lp = E.get('lp'); lps = E.get('lps')
    if lp and lp.get('z') is not None and np.isfinite(lp['z']).any():
        sers = [dict(label='高度（m）', x=lp['t'], y=lp['z'], color=COL['blue'], width=1.8)]
        if lps and lps.get('z') is not None:
            sers.append(dict(label='高度设定', x=lps['t'], y=lps['z'], color=COL['blue'], dash='stroke-dasharray="5 3"'))
        hi = float(np.nanmax(lp['z'])) + 0.5
        ech = _chart(sers, (0, dur), (min(-0.2, float(np.nanmin(lp['z'])) - 0.2), hi), ylabel='米 (m)')
        if lp.get('vz') is not None and np.isfinite(lp['vz']).any():
            vz = np.asarray(lp['vz'], float)
            sers2 = [dict(label='垂直速度 vz', x=lp['t'], y=vz, color=COL['green'], width=1.8)]
            if lps and lps.get('vz') is not None:
                sers2.append(dict(label='vz 设定', x=lps['t'], y=lps['vz'], color=COL['green'],
                                  dash='stroke-dasharray="5 3"'))
            a = max(1.0, float(np.nanmax(np.abs(vz))) * 1.15)
            ech += _chart(sers2, (0, dur), (-a, a), ylabel='m/s')
        p.append(_sig_card(
            '4.6 高度与垂直速度',
            '本地 z 向下为负，取负号当「离起飞点高度」（米）；vz 垂直速度（上为正，m/s）。对应高度环。',
            '高度实线贴住设定线；静悬高度误差 &lt; 0.1 m。「定高会窜」先看 z 和 vz 是否同跳：同跳=真动；'
            'z 跳而 vz 不动=高度基准问题（EKF2_HGT_REF / MPC_ALT_MODE）。',
            ech,
            (f'当前日志：静悬高度跟踪 RMS {hv.get("alt_err_rms", "—")} m。' if hv.get('alt_err_rms') is not None else '')))

    if lp and lp.get('x') is not None and np.isfinite(lp['x']).any():
        sers = [dict(label='x（东，m）', x=lp['t'], y=lp['x'], color=COL['blue'], width=1.8)]
        if lps and lps.get('x') is not None:
            sers.append(dict(label='x 设定', x=lps['t'], y=lps['x'], color=COL['blue'], dash='stroke-dasharray="5 3"'))
        sers.append(dict(label='y（北，m）', x=lp['t'], y=lp['y'], color=COL['green'], width=1.8))
        if lps and lps.get('y') is not None:
            sers.append(dict(label='y 设定', x=lps['t'], y=lps['y'], color=COL['green'], dash='stroke-dasharray="5 3"'))
        lo = min(float(np.nanmin(lp['x'])), float(np.nanmin(lp['y']))) - 0.3
        hi = max(float(np.nanmax(lp['x'])), float(np.nanmax(lp['y']))) + 0.3
        p.append(_sig_card(
            '4.7 水平位置 x / y（米）',
            '本地坐标（x 东 / y 北），定点模式里虚线是位置设定。',
            '静悬时实线围设定小幅波动（几十 cm 内）。<b>漂移</b>=两条线一起慢慢走；<b>振荡</b>=实线围着设定来回摆。',
            _chart(sers, (0, dur), (lo, hi), ylabel='米 (m)'),
            '只看定点模式（Position）那一段；定高模式没有位置设定，虚线断开是正常。'))

    vb = E.get('vibe')
    if vb:
        p.append(_sig_card(
            '4.8 振动（accel_vibration_metric）',
            '飞控自己算的加速度计抖动指标（1 Hz 记录），m/s²。它是<b>机器</b>的病，不是控制误差。',
            '全程 &lt; 30 才谈调参；30–60 偏高，&gt;60 严重。削顶（clipping）&gt;0 那段数据不可用。',
            _chart([dict(label='accel_vibration_metric', x=vb['t'], y=vb['z'], color=COL['red'])],
                   (0, dur), (0, 80), ylabel='m/s²', hlines=(30, 60)),
            (f'当前日志：p95 {(s.get("vibration") or {}).get("p95", ["—", "—", "—"])[2]} m/s²。'
             if s.get('vibration') else '')))

    bat = E.get('bat')
    if bat:
        ch1 = _chart([dict(label='电压（V）', x=bat['t'], y=bat['volt'], color=COL['blue'], width=1.8)],
                     (0, dur), (min(12.0, float(np.nanmin(bat['volt'])) - 0.3),
                                float(np.nanmax(bat['volt'])) + 0.3), ylabel='伏 (V)')
        ch2 = _chart([dict(label='电流（A）', x=bat['t'], y=bat['curr'], color=COL['orange'])],
                     (0, dur), (0, max(5.0, float(np.nanmax(bat['curr'])) * 1.1)), ylabel='安 (A)')
        pw = s.get('power') or {}
        p.append(_sig_card(
            '4.9 电池：电压与电流',
            '电压（V）和电流（A）。',
            '电压随油门降、松油门回弹正常（内阻）。看最低点别掉太快：4S 3.5 V/节要留意，3.2 V/节以下报警。',
            ch1 + ch2,
            (f'当前日志：{pw.get("v0", 0):.1f} → {pw.get("v1", 0):.1f} V，最低 {pw.get("vmin", 0):.1f} V，'
             f'峰值电流 {pw.get("imax", 0):.1f} A。' if pw else '')))

    inn = E.get('innov')
    if inn:
        sers = [dict(label='磁力计检验比', x=inn['t'], y=inn['mag'], color=COL['red'], width=1.8),
                dict(label='GPS 速度检验比', x=inn['t'], y=inn['gvel'], color=COL['blue']),
                dict(label='GPS 位置检验比', x=inn['t'], y=inn['gpos'], color=COL['green'])]
        p.append(_sig_card(
            '4.10 EKF 检验比（新息检验）',
            'EKF 把 GPS/磁力计/气压/IMU 融合成位置姿态；每个观测算「预测−实测」，归一化后得到检验比。'
            '超过 1 = 这一帧该观测被拒。',
            '绝大多数点压在 1 以下。偶尔冒过 1 正常；长时间 &gt;1 = 该传感器被拒（航向漂 / 位置漂）。',
            _chart(sers, (0, dur), (0, max(1.5, float(np.nanmax(inn['mag'])) * 1.1)),
                   ylabel='检验比', hlines=(1,)),
            '判据线 1.0；磁力计被拒多半是室内/金属干扰，不是 PID。'))

    if rt and rt.get('ydes') is not None and rt.get('y') is not None:
        sers = [dict(label='期望偏航速率 YDes', x=rt['t'], y=rt['ydes'], color=COL['purple'], dash='stroke-dasharray="5 3"'),
                dict(label='实际偏航速率 Y', x=rt['t'], y=rt['y'], color=COL['purple'], width=1.8)]
        ex = (s.get('gain_analysis') or {}).get('extra') or {}
        p.append(_sig_card(
            '4.11 偏航速率：期望 vs 实际',
            'YDes = 飞控要的偏航角速度，Y = 陀螺实测。偏航靠反扭矩，响应比横滚慢。',
            '实线跟着虚线，滞后 ≤100 ms 算可以；「横滚跟得上、航向肉」查 MPC_MAN_Y_TAU / MC_YAWRATE_P / MC_YAW_TQ_CUTOFF。',
            _chart(sers, (0, dur), (-90, 90), ylabel='deg/s'),
            (f'当前日志：|指令|&gt;15 deg/s 段滞后 {ex.get("yaw_lag_ms", "—")} ms、'
             f'误差 RMS {ex.get("yaw_err_rms", "—")} deg/s。' if ex.get('yaw_lag_ms') is not None else '')))

    # ── 5 参数逐个学 ──
    rows = paramcheck.build_rows(s)
    pr = ''
    for r in rows:
        label, color = paramcheck.STATUS[r['status']]
        pr += (f'<tr><td><code>{_esc(r["name"])}</code></td><td>{_esc(r["meaning"])}</td>'
               f'<td style="white-space:nowrap">{_esc(paramcheck._fmt(r["current"]))}</td>'
               f'<td style="white-space:nowrap">{_esc(paramcheck._fmt(r["default"]))}</td>'
               f'<td style="white-space:nowrap"><span class="pill" style="background:{color}">{label}</span></td>'
               f'<td class="foot">{_esc(r["evidence"][:150])}</td></tr>')
    p.append('<div class="card"><h2>5. 参数逐个学：管什么、怎么判、为什么不动</h2>'
             '<p>每个参数：<b>含义（量纲）</b> + <b>当前值 / 默认值</b> + 当前日志里的判定与依据。'
             '完整判定与建议见「参数体检」报告（<code>smarttune params</code>）。</p>'
             '<table><tr><th style="width:150px">参数</th><th>含义 / 量纲</th><th>当前</th><th>默认</th>'
             '<th>判定</th><th>依据（当前日志）</th></tr>' + pr + '</table>'
             '<p class="foot" style="margin-top:8px">调参原则：一次只改一项；单步不超过 10–20%；'
             '改完存参数快照 → 复飞同一动作 → 跑一遍看变绿了没有。没验证过的改动不算完成。</p></div>')

    # ── 6 调参流程 ──
    p.append('<div class="card"><h2>6. 调参流程（9 步）</h2>'
             + _steps_html() +
             '<p class="foot">记录模板：日期 | 参数 旧→新 | 依据（哪个数） | 复飞结果（哪个数变了） | 保留/回退。</p></div>')

    # ── 7 常见误判 ──
    p.append('<div class="card"><h2>7. 常见误判 12 条</h2>'
             + _kv_table(_misread_table(), ('常见的说法', '真相 / 怎么核')) + '</div>')

    # ── 8 当前日志诊断 ──
    p.append(_current_diag(s, rows))

    # ── 9 小词典 ──
    p.append(_glossary())

    p.append(f'<div class="card foot"><p>SmartTune {config.VERSION} · 教学页 · 数据源 {_esc(m.get("file", ""))}'
             f'（{_esc(m.get("firmware", ""))}）· 本地生成，未上传。</p></div></div></html>')
    return ''.join(p)


def _steps_html():
    steps = [
        ('质量门', '确认日志可信（记录率、削顶、解析率）。不过 → 先重采日志。'),
        ('看振动', 'p95&gt;30 或削顶 → 修机器（桨平衡/轴承/螺丝/减震），不调参数。'),
        ('看静悬指标', '速率环 RMS&lt;5 deg/s、姿态&lt;2°、高度&lt;0.1 m。全过 → 别动速率环增益。'),
        ('看延迟/滞后', '&gt;80 ms 先查原因（滤波/协议/机架），别加 P 去顶。'),
        ('对症状选参数', '回杆跳/刹车迟 → MPC_JERK_MAX；太硬/定点抖 → MC_REF_FF；倾角 → MPC_MAN_TILT_MAX；'
                    '偏航肉 → MPC_MAN_Y_TAU / MC_YAWRATE_*。'),
        ('算/取值', '按模型或公式算，单步 ≤10–20%；同时写下退路（「嫌…就回…」）。'),
        ('改写', 'kill QGC → 写参数 → 回读确认 → 存快照 → 更新进展记录。'),
        ('复飞', '同一动作（如 3 次同样幅度打杆），落地拉新日志。'),
        ('对比', '新日志跑一遍，看同一指标是否变好；变差就回退到上一版参数并记录。'),
    ]
    out = ''
    for k, (a, b) in enumerate(steps, 1):
        out += (f'<div class="step"><div class="stepnum">第 {k} 步</div>'
                f'<div><b>{a}</b>：{b}</div></div>')
    return out


def _misread_table():
    return [
        ('「全段 RMS 大 = 飞机在抖」',
         '打杆机动的误差本来就大。静悬得用摇杆回中那段算（log_29 全段 12.4、静悬 2.67 deg/s，差 5 倍）。核：看摇杆是不是回中。'),
        ('「指令自己在抽 → PID 太猛」',
         '大多数是 <b>MC_REF_FF</b> 前馈太大，把姿态目标的小抖动放大后灌进速率环；掉 MC_REF_FF 就安静。核：看 MC_REF_FF 是否 ≥0.6。'),
        ('「电机贴上限 = PID 不够」',
         '贴 1000/2000 是<b>饱和</b>（推力余量不够/重心偏），不是 P 不够。加增益只会把饱和时间拉长。'),
        ('「悬停推力参数对不上 = 手感差的原因」',
         'v1.18 里 EKF 估出 hover_thrust_estimate 就接管了，MPC_THR_HOVER 只是起飞前几秒的初值。核：看 hover_thrust_estimate 有效时间占比。'),
        ('「罗盘检验比 &gt;1 = 罗盘坏了要调 PID」',
         '那是 EKF 把磁力计观测拒了；室内/金属干扰常见。航向由 GSF 用 GPS 速度撑着，改 PID 没用。'),
        ('「回杆“跳一下” → 改速率环」',
         '竖向跳看的是推力设定斜率 = <b>MPC_JERK_MAX</b> 限幅。核：看 thrust setpoint 在回杆后 0.4 s 内的变化率。'),
        ('「刹车迟 → 加大位置环增益」',
         '多数是 MPC_JERK_MAX 把加速度翻转限慢了，或 MPC_ACC_HOR 太小；加 MPC_XY_P 只会更冲。'),
        ('「振动单点最大值很大 → 机器坏了」',
         '单点最大会被落地冲击/碰撞左右；看 p95 和削顶占比。'),
        ('「延迟大 → 加 P 去顶」',
         '延迟吃相位，加 P 只会让相位裕度更低（更容易振）。先查滤波/电调协议/机架。'),
        ('「下降时超调 → 调高度环 P」',
         '下降超调多是 MPC_ACC_DOWN_MAX 太大 + jerk 限速的结果；ACC_DOWN 2.5→1.5 那次就是这么解决的。'),
        ('「定点飘 → 改 PID」',
         '先看 EKF 高度/位置基准和 GPS 质量；基准在漂（EKF2_HGT_REF=GNSS 或 MPC_ALT_MODE=2）怎么调 PID 都飘。'),
        ('「四路电机前高后低 → 调混控/PID」',
         '悬停四路中位差 50–80 μs 是重心/装机问题（电池位置、桨对调复飞），不是参数。'),
    ]


def _current_diag(s, rows):
    act = [r for r in rows if r['status'] == 'adjust']
    out = ['<div class="card"><h2>8. 当前日志诊断</h2>']
    out.append(f'<p>{_esc(paramcheck.summary_line(rows))}</p>')
    if act:
        out.append('<p><b>要改的参数</b>：</p><ul>')
        for r in act:
            out.append(f'<li><code>{_esc(r["name"])}</code>：{paramcheck._fmt(r["current"])} → '
                       f'<b>{_esc(r["suggested"] or "")}</b> — {_esc(r["meaning"][:70])}'
                       f'<div class="foot">{_esc(r["evidence"][:200])}</div></li>')
        out.append('</ul>')
    else:
        out.append('<p>没有「建议调整」的参数。</p>')
    out.append(f'<p class="foot">完整依据看参数体检报告：<code>smarttune params '
               f'{_esc((s.get("meta") or {}).get("file", ""))}</code>。</p></div>')
    return ''.join(out)


def _glossary():
    rows = [
        ('静悬段', '摇杆回中、飞机停在空中那一段（|roll/pitch|<0.08、|油门|<0.15、姿态<10°）。判断稳不稳只用这段。'),
        ('速率环 / 姿态环', '内环叫速率环（管「转多快」），外环叫姿态环（管「倾多少度」）。外环给内环下指令，内环直接推电机。'),
        ('跟踪误差（RMS）', '「要它的」和「它做到的」差多少的平均大小。速率环 <5 deg/s、姿态 <2° 算合格。'),
        ('相位裕度 / 灵敏度峰', '判断「加增益会不会振」的两个尺子：≥55° / ≤1.4 就够稳。'),
        ('阶跃 / 过冲', '突然打一下杆，看跟多快、会不会冲过头再回来；过冲 ≤5% 合格。'),
        ('延迟 / 滞后', '信号走一圈要多久（ms），>80 ms 先查原因再谈加增益。'),
        ('饱和', '电机/速率贴到上下限；到了上限就再没有余量，加减 PID 都没用。'),
        ('振动指标', '飞控自己算的「机器有多抖」，p95 <30 正常，>60 先修机器。'),
        ('削顶（clipping）', '传感器量程被打满，波形被削平，那段数据不准。'),
        ('EKF 检验比', '预测 vs 实测的归一化偏差，>1 = 这一帧该传感器被拒。'),
        ('MPC_JERK_MAX', '加速度变化率上限：竖向油门和水平刹车共用。太大回杆顿，太小刹车迟。'),
        ('MC_REF_FF', '参考模型前馈：开太大会放大抖动（太硬 / 定点抖）。'),
        ('MPC_THR_HOVER', '悬停归一化推力参数；EKF 估出 hover_thrust_estimate 后会被接管，只是初值。'),
        ('复飞验证', '改完飞一次同动作，新日志再跑一遍，看那个指标有没有变好。没验证的改动不算完成。'),
    ]
    return ('<div class="card"><h2>9. 小词典</h2><table><tr><th style="width:220px">词</th><th>大白话</th></tr>'
            + ''.join(f'<tr><td><code>{_esc(a)}</code></td><td>{_esc(b)}</td></tr>' for a, b in rows)
            + '</table></div>')


# ═══════════════════ 旧接口（cli / 兼容用） ═══════════════════

def _fmt(v):
    if isinstance(v, str):
        return v
    try:
        return f'{v:g}'
    except Exception:
        return str(v)


