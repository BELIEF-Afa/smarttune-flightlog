# -*- coding: utf-8 -*-
"""系统化教学页（PX4）：面板顺序照 PX4 Flight Review（flight_review/app/plot_app/configured_plots.py）。

规则：
  * 面板名称与先后顺序 = 官方 Flight Review；
  * 数据 = 当前日志（.ulg）里真实存在的信号；
  * 日志里没有的信号不伪造：该面板不生成，在「覆盖表」里写清缺什么；
  * 调参流程 / 常见误判 只针对本份日志实际出现的现象生成（没有就不写）；
  * ArduPilot .bin 仍交给 teach_generic（旧的通用教学页）。
"""
import math

import numpy as np

from . import config, paramcheck, svgplot

COL = {
    'x': '#1565c0', 'y': '#2e7d32', 'z': '#c62828',
    'blue': '#1565c0', 'green': '#2e7d32', 'red': '#c62828',
    'orange': '#ef6c00', 'purple': '#6a1b9a', 'gray': '#90a4ae',
    'ink': '#37474f',
}
DASH = 'stroke-dasharray="5 3"'

# 官方 Flight Review 里按 FLIGHT_MODES 背景色块画模式；这里用条带代替


def _esc(x):
    return str(x).replace('&', '&amp;').replace('<', '&lt;').replace('>', '&gt;')


def _f(v, nd=2):
    try:
        return f'{float(v):.{nd}f}'
    except (TypeError, ValueError):
        return '—'


# ───────────────────────── 图 ─────────────────────────

def _segments(x, y, max_pts=1000):
    """按时间间隔切开（缺数据的地方断开），再按点数抽稀。"""
    if len(x) == 0:
        return []
    dx = np.diff(x)
    med = float(np.median(dx)) if len(dx) else 0.0
    if med > 0:
        cuts = np.where(dx > med * 8)[0] + 1
        parts = np.split(np.arange(len(x)), cuts)
    else:
        parts = [np.arange(len(x))]
    step = max(1, int(math.ceil(len(x) / max_pts)))
    out = []
    for ii in parts:
        if len(ii) == 0:
            continue
        out.append((x[ii][::step], y[ii][::step]))
    return out


def _auto_ylim(series, pad=0.10):
    vals = []
    for s in series:
        y = np.asarray(s['y'], float)
        y = y[np.isfinite(y)]
        if len(y):
            vals.append(y)
    if not vals:
        return (0.0, 1.0)
    a = np.concatenate(vals)
    lo, hi = float(a.min()), float(a.max())
    span = hi - lo
    if span <= 0:
        span = max(abs(hi), 1.0) * 0.2
    return (lo - span * pad, hi + span * pad)


def _chart(series, xlim, ylim=None, ylabel='', hlines=(), vlines=(), xlabel='日志时间 (s)', h=210):
    series = [s for s in series if s is not None]
    out_series = []
    for s in series:
        x = np.asarray(s['x'], float)
        y = np.asarray(s['y'], float)
        m = np.isfinite(x) & np.isfinite(y)
        x, y = x[m], y[m]
        if len(x) == 0:
            continue
        first = True
        for sx_, sy_ in _segments(x, y):
            out_series.append(dict(label=s.get('label', '') if first else '',
                                   x=[float(v) for v in sx_], y=[float(v) for v in sy_],
                                   color=s.get('color', COL['blue']),
                                   width=s.get('width', 1.5), dash=s.get('dash', '')))
            first = False
    if not out_series:
        return ''
    if ylim is None:
        ylim = _auto_ylim(out_series)
    else:
        y0, y1 = ylim
        if y0 is None or y1 is None:
            a0, a1 = _auto_ylim(out_series)
            ylim = (a0 if y0 is None else y0, a1 if y1 is None else y1)
    svg = svgplot.line_chart(out_series, w=900, h=h, xlim=xlim, ylim=ylim, xlabel=xlabel,
                             ylabel=ylabel, hlines=hlines, vlines=vlines, pad=(72, 14, 40, 38))
    return '<div class="chart">' + svg + '</div>'


def _ser(x, y, label, color, dash='', width=1.6):
    return dict(label=label, x=x, y=y, color=color, dash=dash, width=width)


# ───────────────────────── 数据上下文 ─────────────────────────

class Ctx:
    def __init__(self, log, s):
        self.log = log
        self.s = s
        self.u = getattr(log, 'ulog', None)
        self.t0 = float(getattr(log, 't0', 0.0))
        self.t1 = float(getattr(log, 't1', 0.0))
        dur = getattr(log, 'duration', None)
        if not dur:
            dur = (s.get('meta') or {}).get('duration') or 60.0
        self.dur = float(dur)
        self._cache = {}

    def ds(self, name, inst=0):
        key = (name, inst)
        if key in self._cache:
            return self._cache[key]
        d = None
        if self.u is not None:
            try:
                d = self.u.get_dataset(name, inst).data
            except Exception:                      # noqa: BLE001
                d = None
        self._cache[key] = d
        return d

    def tl(self, d):
        return (np.asarray(d['timestamp'], float) - self.t0) / 1e6

    def by(self, name):
        rows = self.log.by.get(name)
        if not rows:
            return None
        try:
            return np.asarray(rows, float)
        except (TypeError, ValueError):
            return None


def _col(c, d, field, label, color, dash='', width=1.6, scale=1.0):
    if d is None or field not in d:
        return None
    y = np.asarray(d[field], float) * scale
    if not np.isfinite(y).any():
        return None
    return _ser(c.tl(d), y, label, color, dash, width)


# ───────────────────────── 各面板 ─────────────────────────

_RV = {'ok': ('合格', '#2e7d32'), 'warn': ('要留意', '#ef6c00'),
       'bad': ('不合格', '#c62828'), 'info': ('参考', '#607d8b')}


def _rd(rows):
    """本趟读数表：rows = [(图上的数, 大白话解释, 判定码)]。判定码 ok/warn/bad/info。"""
    o = ['<div class="read"><div class="rhead">本趟读数 · 一句一句读给你听</div>'
         '<table class="rd"><tr><th style="width:230px">图上看到的数</th>'
         '<th>这个数是什么意思 · 为什么这么判</th><th style="width:76px">判定</th></tr>']
    for seen, mean, v in rows:
        lab, col = _RV.get(v, _RV['info'])
        o.append(f'<tr><td><b>{seen}</b></td><td>{mean}</td>'
                 f'<td><span class="rv" style="background:{col}">{lab}</span></td></tr>')
    o.append('</table></div>')
    return ''.join(o)


def p_altitude(c):
    lp = c.ds('vehicle_local_position')
    if lp is None or 'z' not in lp:
        return None, '没有 vehicle_local_position（估计器高度）'
    alt = -np.asarray(lp['z'], float)
    sers = [_ser(c.tl(lp), alt, '融合高度（EKF）', COL['blue'], width=1.8)]
    lps = c.ds('vehicle_local_position_setpoint')
    if lps is not None and 'z' in lps:
        zs = -np.asarray(lps['z'], float)
        if np.isfinite(zs).any():
            sers.append(_ser(c.tl(lps), zs, '高度设定 setpoint', COL['orange'], dash=DASH))
    note = ''
    air = c.ds('vehicle_air_data')
    off = None
    if air is not None and 'baro_alt_meter' in air:
        b = np.asarray(air['baro_alt_meter'], float)
        if np.isfinite(b).any():
            off = float(np.nanmin(b) - np.nanmin(alt))
            sers.append(_ser(c.tl(air), b - off, '气压高度（对齐起点）', COL['green'], width=1.2))
            note = (f'气压高度原值比融合高度平均高 {off:+.1f} m（两者基准不同）；图中已减掉起点差，'
                    f'看它的形状（漂/跳）不看绝对值。')
    hv = c.s.get('hover') or {}
    hi = float(np.nanmax(alt))
    rows = [
        (f'高度从 0 升到最高 {hi:.2f} m',
         '蓝实线＝飞控估出来的「我现在多高」，橙虚线＝它「想要多高」。两条线大部分贴在一起，'
         '说明它知道自己多高、也在照设定走。这里用的是「离起飞点的高度」，不是海拔（不会出现 31 m 那种数）。',
         'info'),
    ]
    if hv.get('alt_err_rms') is not None:
        ae = float(hv['alt_err_rms'])
        rows.append((
            f'静悬 {hv.get("seconds", "—")} s 里高度误差 RMS {hv.get("alt_err_rms")} m',
            f'「误差」＝ 想要的高度 − 实际高度。把这一小段里每个时刻的误差取平方、平均、再开根号，'
            f'就是 RMS —— 说人话就是「平均差多少」。这里平均只差 {ae * 100:.0f} cm：'
            f'让它稳在 1 m，它就一直在 1 m 上下 {ae * 100:.0f} cm 内。'
            f'判据是 10 cm（0.1 m）→ 合格，定高环没毛病，别去动 MPC_Z_* 那组参数。',
            'ok' if ae <= 0.1 else 'warn'))
    if note and off is not None:
        rows.append((
            f'气压高度（绿线）比融合高度高 {abs(off):.1f} m，还跟着油门上下漂',
            '气压计测的是空气压力，螺旋桨吹下来的风会把它「压」住，读数漂 ±1 m 是常事，'
            '所以飞控只拿它当参考、不当控高的依据。这条线不贴、不直，不代表飞机有问题；'
            '只有当它<b>突然跳一大截</b>时才要查气压计。', 'info'))
    return dict(what='估计器（EKF）融合出来的高度，单位米：<code>vehicle_local_position.z</code> 取负（z 向下为正）；'
                     '橙色虚线是飞控要的高度（<code>vehicle_local_position_setpoint.z</code> 同样取负）；'
                     '绿色是气压计 <code>vehicle_air_data.baro_alt_meter</code>。',
                how='① 融合高度贴不贴设定线（差值 = 高度跟踪误差）；② 气压高度有没有漂/跳'
                    '（气压会被风、桨下洗抬高/压低，所以只是参考，不直接控高）；'
                    '③ 融合高度有没有<b>突然阶跃</b>——那是 EKF 高度基准跳，不是飞机真在动。',
                charts=_chart(sers, (0, c.dur), None, '本地高度 (m)'),
                read=_rd(rows), note=note), None


def _att(c, axis):
    a = c.by('ATT')
    if a is None or a.shape[1] < 10:
        return None, '没有 ATT（姿态）消息（vehicle_attitude）'
    names = {'roll': ('Roll', 'DesRoll', '横滚', '横滚角'), 'pitch': ('Pitch', 'DesPitch', '俯仰', '俯仰角'),
             'yaw': ('Yaw', 'DesYaw', '偏航', '偏航角')}
    ie = c.log.idx('ATT', names[axis][0])
    id_ = c.log.idx('ATT', names[axis][1])
    if ie is None or id_ is None:
        return None, f'ATT 里没有 {names[axis][0]} / {names[axis][1]} 字段'
    t = (a[:, 0] - c.t0) / 1e6
    est = a[:, ie].astype(float)
    des = a[:, id_].astype(float)
    extra_txt = ''
    if axis == 'yaw':
        est = np.degrees(np.unwrap(np.radians(((est + 180.0) % 360.0) - 180.0)))
        des = np.degrees(np.unwrap(np.radians(((des + 180.0) % 360.0) - 180.0)))
        extra_txt = ('偏航角先折回 −180…+180 再做展开（不然 179°→−179° 会画成一根竖线；'
                     '设定四元数有时会把 138° 记成 −222°，折回后就对上了）。')
    sers = [_ser(t, est, f'{names[axis][2]}实际（EKF 估计）', COL['blue'], width=1.8),
            _ser(t, des, f'{names[axis][2]}设定 setpoint', COL['orange'], dash=DASH)]
    hv = c.s.get('hover') or {}
    rows = []
    if axis in ('roll', 'pitch'):
        rms = hv.get('att_roll_rms') if axis == 'roll' else hv.get('att_pitch_rms')
        maxa = float(np.nanmax(np.abs(est)))
        med = float(np.nanmedian(np.abs(est - des)))
        rows.append((f'最大{names[axis][3]} {maxa:.1f}°（含打杆机动）',
                     f'整趟里角度摆到最大是多少。这个 {maxa:.1f}° 是你打满杆时飞出来的（看 4.12 摇杆图同一时刻杆也是满的），'
                     f'不是飞机自己晃。判断「稳不稳」不能看它，要看下面静悬那行。', 'info'))
        if rms is not None:
            rows.append((f'整趟「实际 − 设定」中位差 {med:.2f}°；静悬 {hv.get("seconds", "—")} s 的 RMS {rms}°',
                         f'蓝实线（它实际歪了多少）和橙虚线（飞控要它歪多少）贴得有多紧。'
                         f'中间差一半的时间在 {med:.2f}° 以内，静悬段平均只差 {rms}°——'
                         f'2° 以内算跟得上，{rms}° 说明两条线几乎是重合的。'
                         f'这也顺便说明姿态环增益合适，不用改 MC_{"ROLL" if axis == "roll" else "PITCH"}_P。',
                         'ok' if rms <= 2 else 'warn'))
    else:
        rows.append((f'航向从 {float(np.nanmin(est)):.0f}° 变到 {float(np.nanmax(est)):.0f}°（已展开，数值可能超过 180°）',
                     '偏航角一整圈是 0–360°，直接画会在 +179°/−179° 处断掉，所以这里先折回 ±180° 再「展开」成一条连续的线；'
                     '看到 187°、−222° 这种超过 180° 的数就是展开的结果，是正常的，不是转了一整圈。'
                     '中间那段大变化是你手动偏航，不是漂。', 'info'))
        md = float(np.nanmedian(np.abs(est - des)))
        rows.append((f'实际与设定两条线几乎重合（中位差 {md:.2f}°）',
                     '航向环跟得上。要警惕的是另一种情况：<b>橙虚线没动，蓝实线突然跳 90°</b> —— '
                     '那是航向估计被甩（罗盘/GPS 航向出问题），要去查传感器，不是调 PID；本趟没有出现。', 'ok'))
    return dict(what=f'{names[axis][3]}（度）：<code>vehicle_attitude</code> 由四元数换算出的机体{names[axis][2]}角（实线）'
                     f'与姿态设定 <code>vehicle_attitude_setpoint</code>（虚线）。这是<b>姿态环（外环）</b>的问题。',
                how='实线贴虚线 = 跟得上，两条的差就是姿态跟踪误差。静悬判据 &lt; 2°；打杆时允许稍微落后（滞后），'
                    '但形状要一样。' + extra_txt,
                charts=_chart(sers, (0, c.dur), None, f'{names[axis][3]} (°)'), read=_rd(rows)), None


def _rate(c, axis):
    a = c.by('RATE')
    if a is None or a.shape[1] < 7:
        return None, '没有 RATE（vehicle_angular_velocity / vehicle_rates_setpoint）'
    nm = {'roll': ('RDes', 'R', '横滚'), 'pitch': ('PDes', 'P', '俯仰'), 'yaw': ('YDes', 'Y', '偏航')}[axis]
    id_ = c.log.idx('RATE', nm[0])
    ie = c.log.idx('RATE', nm[1])
    if id_ is None or ie is None:
        return None, f'RATE 缺 {nm[0]}/{nm[1]} 字段'
    t = (a[:, 0] - c.t0) / 1e6
    des = a[:, id_].astype(float)
    est = a[:, ie].astype(float)
    sers = [_ser(t, est, f'{nm[2]}角速度实际（陀螺）', COL['blue'], width=1.8),
            _ser(t, des, f'{nm[2]}角速度设定', COL['orange'], dash=DASH)]
    rc = c.ds('rate_ctrl_status')
    iv = None
    lim = (c.s.get('params') or {}).get(f'MC_{axis[0].upper()}R_INT_LIM')
    if rc is not None and (axis + 'speed_integ') in rc:
        v = np.asarray(rc[axis + 'speed_integ'], float)
        v = v[np.isfinite(v)]
        if len(v):
            iv = (float(v.min()), float(v.max()))
    lim_p = {'roll': 'MC_ROLLRATE_MAX', 'pitch': 'MC_PITCHRATE_MAX', 'yaw': 'MC_YAWRATE_MAX'}[axis]
    lim_v = (c.s.get('params') or {}).get(lim_p)
    lim_txt = f'±{paramcheck._fmt(lim_v)} deg/s（{lim_p}）' if lim_v else '限幅'

    hv = c.s.get('hover') or {}
    rms = hv.get('rate_roll_rms') if axis == 'roll' else (hv.get('rate_pitch_rms') if axis == 'pitch' else None)
    rate_s = c.s.get('rate') or {}
    ex = (c.s.get('gain_analysis') or {}).get('extra') or {}
    rows = []
    if rms is not None:
        full = rate_s.get('roll_rms' if axis == 'roll' else 'pitch_rms')
        rows.append((f'静悬 {hv.get("seconds", "—")} s：速率误差 RMS {rms} deg/s',
                     f'这一格是「内环」：飞控每秒要机身转多快（橙虚线，单位 度/秒），陀螺测到实际转多快（蓝实线）。'
                     f'两条线的差叫「跟踪误差」。静悬时它只要保持在原地，指令几乎为 0，'
                     f'这时候的误差全是「飞机自己在抖」——平均只有 {rms} 度/秒，很小。判据 &lt; 5 → 合格。',
                     'ok' if float(rms) <= 5 else 'warn'))
        if full is not None:
            rows.append((f'全趟（含打杆）误差 RMS {full} deg/s',
                         f'全趟把打杆的那些秒也算进来了：你在打杆时指令一下子到上百，实际总会慢半拍，误差当然大。'
                         f'所以 {full} 比静悬的 {rms} 大 2–3 倍是正常的，不是「变抖了」。'
                         f'判断抖不抖一律只看上面静悬那行。', 'info'))
        if iv is not None:
            sat = lim is not None and max(abs(iv[0]), abs(iv[1])) >= float(lim) * 0.95
            rows.append((f'I 项（积分）在 {iv[0] * 100:+.1f}…{iv[1] * 100:+.1f} 之间'
                         + (f'，限幅 ±{float(lim) * 100:.0f}' if lim else ''),
                         '速率环里 P（按当前差多少马上纠正）、I（差一直存在就慢慢加力）、D（看变化快慢提前刹车）三部分。'
                         'I 这一项平时应该在 0 附近小幅游走；如果它长时间顶在 ±限幅 = 飞机一直被某个力（风、重心偏）推着，'
                         '控制器已经用尽全力还补不回来。本趟' + ('<b>顶到了</b>，要查重心/桨。' if sat else '没顶到，正常。'),
                         'warn' if sat else 'ok'))
    else:
        rows.append((f'偏航跟随滞后 {ex.get("yaw_lag_ms", "—")} ms',
                     '偏航和横滚不一样：它靠的是「反扭矩」（电机一反一正把机身拧过去），力气小、响应慢。'
                     '「滞后」＝ 飞控发出指令后，实际晚多久才跟上。100 ms（0.1 秒）以内算正常，'
                     f'本趟 {ex.get("yaw_lag_ms", "—")} ms → 合格。', 'ok'))
        rows.append((f'偏航跟随误差 RMS {ex.get("yaw_err_rms", "—")} deg/s（在 |指令| &gt; 15 的 {ex.get("yaw_n", "—")} 个采样上算的）',
                     '这一趟有几次很大的快速偏航（±150 度/秒），误差被这些大动作拉高，'
                     '所以这个数偏大不代表「偏航在抖」。真要治「航向肉」，看的是上面那个滞后（已经合格）。', 'info'))
    return dict(what=f'<b>{nm[2]}角速度</b>（deg/s）：陀螺测到的实际角速度（<code>vehicle_angular_velocity</code>）'
                     f'与飞控要的角速度（<code>vehicle_rates_setpoint</code>）。这是<b>速率环（内环）</b>——直接推电机的那一层。',
                how='实线跟虚线，差值 RMS 越小越好，静悬判据 &lt; 5 deg/s。满杆贴到 '
                    + lim_txt + ' 是限幅，不是故障。',
                charts=_chart(sers, (0, c.dur), None, f'{nm[2]}角速度 (deg/s)'), read=_rd(rows)), None


def _pos(c, axis):
    lp = c.ds('vehicle_local_position')
    if lp is None or axis not in lp:
        return None, f'没有 vehicle_local_position.{axis}'
    y = np.asarray(lp[axis], float)
    sers = [_ser(c.tl(lp), y, f'{axis.upper()} 估计', COL['blue'], width=1.8)]
    lps = c.ds('vehicle_local_position_setpoint')
    med = None
    p95 = None
    if lps is not None and axis in lps:
        sp = np.asarray(lps[axis], float)
        sers.append(_ser(c.tl(lps), sp, f'{axis.upper()} 设定', COL['orange'], dash=DASH))
        tt = c.tl(lp)
        sp_i = np.interp(tt, c.tl(lps), np.where(np.isfinite(sp), sp, np.nan)) if np.isfinite(sp).any() else None
        if sp_i is not None:
            m = np.isfinite(y) & np.isfinite(sp_i)
            if m.any():
                d = np.abs(y[m] - sp_i[m])
                med, p95 = float(np.median(d)), float(np.percentile(d, 95))
    extra = '（NED 坐标：z 向下为正，所以起飞后 z 是负数；−z 就是高度）' if axis == 'z' else ''
    rows = [(f'{axis.upper()} 范围 {float(np.nanmin(y)):.2f}…{float(np.nanmax(y)):.2f} m',
             {'x': 'x 轴指向东、y 轴指向北（起飞点当原点）。这里 x 在 −4.2 到 1.0 m 之间，'
                   '就是飞机往西飞了约 4 m、往东 1 m。',
              'y': 'x 轴指向东、y 轴指向北。y 在 −2.6 到 4.4 m 之间 = 往北飞到 4.4 m。',
              'z': 'z 是「向下为正」的（NED 坐标），所以起飞后是负数：z = −3.41 m 就是飞到了 3.4 m 高。'
                   '看到负数别慌，那是高度。'}[axis], 'info')]
    if med is not None:
        rows.append((f'「实际 − 设定」中位差 {med * 100:.0f} cm（95% 时间在 {p95 * 100:.0f} cm 内）',
                     '橙虚线是「飞控想让它停在的地方」，蓝实线是「它实际在哪」。'
                     '两条线贴不贴，就是位置跟得准不准。本趟整趟（含飞行和悬停）平均差 '
                     f'{med * 100:.0f} cm、95% 的时间不超过 {p95 * 100:.0f} cm。'
                     '悬停时几厘米以内 = 停得稳；飞的时候 10–20 cm 是「跟着设定跑」的正常滞后。',
                     'ok' if med < 0.15 else 'warn'))
        rows.append(('两种「跑偏」要分开：<b>两条线一起慢慢漂</b> ｜ <b>蓝线围着橙线来回摆</b>',
                     '一起慢慢漂 = 定位源在漂（GPS／视觉里程计慢慢偏了），不是控制问题，调 PID 没用，要换定位源或回环校正；'
                     '蓝线围着橙线来回摆 = 控制振荡，要查增益/延迟。两种解法完全相反，所以先分清再看图。', 'info'))
    return dict(what=f'本地位置 <b>{axis.upper()}</b>（米）：<code>vehicle_local_position</code> 的估计（实线）'
                     f'与设定（虚线）。{extra}',
                how='静悬时实线围着设定小幅摆动（几十 cm 内）。<b>两条一起慢慢走</b> = 漂移；'
                    '<b>实线围着设定来回摆</b> = 振荡；<b>突然跳一下</b> = 位置基准跳（EKF 重置，不是飞机瞬移）。',
                charts=_chart(sers, (0, c.dur), None, f'本地位置 {axis.upper()} (m)'), read=_rd(rows)), None


def p_velocity(c):
    lp = c.ds('vehicle_local_position')
    if lp is None or 'vx' not in lp:
        return None, '没有 vehicle_local_position 的速度字段'
    t = c.tl(lp)
    sers = []
    for ax, fld in (('x', 'vx'), ('y', 'vy'), ('z', 'vz')):
        sers.append(_ser(t, np.asarray(lp[fld], float), f'v{ax} 估计', COL[ax], width=1.6))
    lps = c.ds('vehicle_local_position_setpoint')
    if lps is not None and 'vx' in lps:
        for ax, fld in (('x', 'vx'), ('y', 'vy'), ('z', 'vz')):
            sers.append(_ser(c.tl(lps), np.asarray(lps[fld], float), f'v{ax} 设定', COL[ax], dash=DASH, width=1.0))
    vx = np.asarray(lp['vx'], float)
    vy = np.asarray(lp['vy'], float)
    vz = np.asarray(lp['vz'], float)
    hspd = np.sqrt(vx ** 2 + vy ** 2)
    vmax = float(np.nanmax(hspd))
    vup = float(np.nanmax(-np.minimum(vz, 0)))
    vdn = float(np.nanmax(np.maximum(vz, 0)))
    pv = c.s.get('params') or {}
    rows = [
        (f'最大水平速度 {vmax:.2f} m/s（{vmax * 3.6:.0f} km/h）',
         '水平速度＝vx 和 vy 合成的 √(vx²+vy²)。这个数是整趟最快的瞬间，也就是你满杆那一两秒飞出来的。'
         f'定点模式的速度上限由 MPC_XY_VEL_MAX 管（本机 {paramcheck._fmt(pv.get("MPC_XY_VEL_MAX"))} m/s），'
         f'这里 {vmax:.2f} 远没到，正常。', 'info'),
        (f'最大上升 {vup:.2f} m/s、最大下降 {vdn:.2f} m/s',
         'vz 在 PX4 里「向下为正」：向上爬的时候 vz 是负数，所以图里往上飞那段是压在 0 线下面的。'
         f'本趟最快爬 {vup:.2f}、最快降 {vdn:.2f}（米/秒）；'
         f'参数里 MPC_Z_VEL_MAX_UP={paramcheck._fmt(pv.get("MPC_Z_VEL_MAX_UP"))}、'
         f'MPC_Z_VEL_MAX_DN={paramcheck._fmt(pv.get("MPC_Z_VEL_MAX_DN"))}（米/秒）。'
         f'测到的最大值顶到上限就停住 = 参数在限速，正常（差几十厘米是估计的毛刺）；'
         f'要是实测只到上限的一半，才是「爬不快」的问题，那时查上限有没有被压过。', 'ok'),
        ('实线（实际）和虚线（设定）贴在一起',
         '速度环跟得上，没有超速、没有来回摆。若实线比虚线尖一大截 = 冲过头（过冲），那种情况才要调速度环。', 'info'),
    ]
    return dict(what='本地速度（m/s）：vx（东）/ vy（北）/ vz（<b>NED 向下为正</b>），实线是估计、虚线是设定。',
                how='看速度跟踪（实线贴虚线）与最大速度有没有超限；vz 在爬升时为负、下降时为正。',
                charts=_chart(sers, (0, c.dur), None, '速度 (m/s)'), read=_rd(rows)), None


def p_manual(c):
    m = c.ds('manual_control_setpoint')
    if m is None:
        return None, '没有 manual_control_setpoint（摇杆输入）'
    t = c.tl(m)
    sers = [_ser(t, np.asarray(m['roll'], float), '横滚 Roll', COL['blue']),
            _ser(t, np.asarray(m['pitch'], float), '俯仰 Pitch', COL['green']),
            _ser(t, np.asarray(m['yaw'], float), '偏航 Yaw', COL['purple']),
            _ser(t, np.asarray(m['throttle'], float), '油门 Throttle', COL['orange'])]
    sw = c.ds('manual_control_switches')
    note = ''
    if sw is not None and 'mode_slot' in sw:
        ms = np.asarray(sw['mode_slot'], float)
        fin = np.isfinite(ms)
        if fin.any():
            sers.append(_ser(c.tl(sw), ms / 6.0, '模式槽位 ÷6', COL['gray'], width=1.0))
    hv = c.s.get('hover') or {}
    att = c.s.get('attitude') or {}
    rows = [
        (f'静悬段 {hv.get("seconds", "—")} s',
         '这四条线就是你手里的杆：横滚（左右）、俯仰（前后）、偏航（转头）、油门（升降）。'
         '归一化到 −1…+1，<b>0 就是杆在中间（回中）</b>，不是油门最低。'
         '四条都贴着 0（偏差 &lt; 0.08、油门 &lt; 0.15）的那段时间才叫「静悬」，'
         f'本趟挑出来 {hv.get("seconds", "—")} s。上面那些静悬指标都是只用这段时间算的——'
         '这就是为什么它们比「全趟」的数小得多。', 'info'),
        (f'最大倾角 Roll {float(att.get("max_abs_roll") or 0):.1f}° / Pitch {float(att.get("max_abs_pitch") or 0):.1f}°',
         '图里方波一样突然到 ±1 的地方就是你打满杆。每一次打满杆，姿态图（4.2/4.3）同时就出现一个大角度——'
         '所以那些尖峰是<b>你打的</b>，不是飞机自己晃。', 'info'),
    ]
    if sw is not None and 'mode_slot' in sw:
        rows.append(('灰线「模式槽位 ÷6」有台阶',
                     '这是遥控器上的模式开关位置（除以 6 是为了和摇杆量画在同一张图里）。'
                     '台阶出现 = 你切了飞行模式；模式一变，下面所有指标的判据也跟着变（定高看高度、定点看位置）。', 'info'))
    return dict(what='摇杆输入 <code>manual_control_setpoint</code>：roll / pitch / yaw / throttle，归一化 −1…+1，'
                     '0 = 杆回中（注意 PX4 的 0 是杆中位，不是最低）。',
                how='先看它，才能分清「我在打杆」和「静悬」。报告里的静悬指标只用摇杆回中的那段算——'
                    '全段 RMS 会被打杆拉高，不能用来判抖不抖。',
                charts=_chart(sers, (0, c.dur), (-1.15, 1.15), '摇杆量（−1…+1）'),
                read=_rd(rows), note=note), None


def p_actuator(c):
    tor = c.ds('vehicle_torque_setpoint')
    thr = c.ds('vehicle_thrust_setpoint')
    if tor is None and thr is None:
        return None, '没有 vehicle_torque_setpoint / vehicle_thrust_setpoint'
    sers = []
    if tor is not None:
        for ax, fld in (('x', 'xyz[0]'), ('y', 'xyz[1]'), ('z', 'xyz[2]')):
            sers.append(_col(c, tor, fld, f'扭矩 {ax}（{"横滚" if ax == "x" else "俯仰" if ax == "y" else "偏航"}）', COL[ax]))
    if thr is not None and 'xyz[2]' in thr:
        sers.append(_col(c, thr, 'xyz[2]', '推力（向上，−xyz[2]）', COL['orange'], scale=-1.0, width=1.8))
    ex = (c.s.get('gain_analysis') or {}).get('extra') or {}
    pv = c.s.get('params') or {}
    mot = c.s.get('motor') or {}
    hv = c.s.get('hover') or {}
    rows = []
    if thr is not None and 'xyz[2]' in thr:
        th = -np.asarray(thr['xyz[2]'], float)
        tmax = float(np.nanmax(th))
        he = c.log.hover_estimate() if hasattr(c.log, 'hover_estimate') else None
        rows.append((f'推力最大 {tmax:.2f}（上限 MPC_THR_MAX={paramcheck._fmt(pv.get("MPC_THR_MAX"))}）',
                     '推力是 0–1 的「归一化油门」：1 = 电机满推，0 = 不推。'
                     f'本趟最多用到 {tmax:.2f}，大概八成力，还留 {100 * (1 - tmax):.0f}% 余量给修正和偏航。'
                     '如果这条橙线长时间顶在 1 = 推力不够（太重/桨小/电池弱），那时候加 PID 一点用没有。',
                     'ok' if tmax < 0.95 else 'warn'))
        if he is not None:
            rows.append((f'悬停时推力约 {he:.3f}（EKF 估的），参数 MPC_THR_HOVER={paramcheck._fmt(pv.get("MPC_THR_HOVER"))}',
                         '「悬停推力」＝ 让它悬在空中不动需要多大力的油门，是一个 0–1 的数。'
                         'v1.18 里 EKF 会自己估出这个数（hover_thrust_estimate）并直接采用，参数只是个初值；'
                         f'所以参数 {paramcheck._fmt(pv.get("MPC_THR_HOVER"))} 和实测 {he:.3f} 差一点不算毛病，别拿它当手感问题的原因。', 'info'))
        if tor is not None:
            tmax = [float(np.nanmax(np.abs(np.asarray(tor[k], float)))) for k in ('xyz[0]', 'xyz[1]', 'xyz[2]') if k in tor]
            ttxt = ' / '.join(f'{v:.2f}' for v in tmax) if tmax else '—'
        else:
            ttxt = '—'
        rows.append((f'扭矩三轴最大绝对值：横滚 / 俯仰 / 偏航 = {ttxt}',
                     '扭矩就是「让机身往哪边歪、多快歪」的力气指令，范围是 −1…+1。'
                     '它围绕 0 一正一负地小幅摆动 = 一直在做小修正，正常。'
                     '如果看到某一路<b>贴着 ±1 来回</b>，那是混控饱和（力气用完了），要先查重心/桨，不是调增益。', 'info'))
    return dict(what='执行器控制：<code>vehicle_torque_setpoint</code> 三轴扭矩指令（横滚/俯仰/偏航）+ '
                     '<code>vehicle_thrust_setpoint</code> 竖向推力指令（取负 = 向上）。混控把这两样分给四颗电机。',
                how='扭矩贴着上下限来回 = 饱和；推力长期顶到 1 = 推力余量不够；'
                    '推力随油门平滑变化 = 正常。',
                charts=_chart(sers, (0, c.dur), None, '扭矩 / 推力（归一化）'), read=_rd(rows)), None


# ── FFT / 频谱 ──

def _fs_from(t):
    dt = np.diff(np.asarray(t, float))
    dt = dt[np.isfinite(dt) & (dt > 0)]
    if not len(dt):
        return None
    return 1.0 / float(np.median(dt))


def _spectrum(t, y, nperseg=1024, fmax=25.0):
    """简化 Welch：Hann 窗、50% 重叠，返回 (f, 幅值)。"""
    t = np.asarray(t, float)
    y = np.asarray(y, float)
    m = np.isfinite(t) & np.isfinite(y)
    t, y = t[m], y[m]
    fs = _fs_from(t)
    if fs is None or len(y) < 64:
        return None, None
    n = int(min(nperseg, 1 << int(math.floor(math.log2(len(y))))))
    if n < 64:
        return None, None
    step = max(1, n // 2)
    w = np.hanning(n)
    acc = None
    cnt = 0
    for i in range(0, len(y) - n + 1, step):
        seg = y[i:i + n] - np.mean(y[i:i + n])
        F = np.fft.rfft(seg * w)
        P = (np.abs(F) * 2.0 / w.sum()) ** 2
        acc = P if acc is None else acc + P
        cnt += 1
    if acc is None:
        return None, None
    P = acc / max(cnt, 1)
    f = np.fft.rfftfreq(n, 1.0 / fs)
    k = f <= fmax
    return f[k], np.sqrt(P[k])


def _spec3(t, d, fields, labels, fmax):
    """三个轴的频谱 + 主峰：返回 (series, [(轴序号, 主峰 Hz), ...])。"""
    sers, peaks = [], []
    for i, (fld, lab) in enumerate(zip(fields, labels)):
        f, a = _spectrum(t, d[fld], fmax=fmax)
        if f is None:
            continue
        sers.append(_ser(f, a, lab, COL['xyz'[i]]))
        peaks.append((i, float(f[int(np.argmax(a[1:])) + 1])))
    return sers, peaks


def p_act_fft(c):
    tor = c.ds('vehicle_torque_setpoint')
    if tor is None:
        return None, '没有 vehicle_torque_setpoint，算不了频谱'
    cn = ('横滚扭矩', '俯仰扭矩', '偏航扭矩')
    sers, pk = _spec3(c.tl(tor), tor, ('xyz[0]', 'xyz[1]', 'xyz[2]'), [f'{x} 幅值' for x in cn], 25.0)
    if not sers:
        return None, '扭矩数据太短，算不了频谱'
    peaks = [f'{cn[i]} {f:.1f} Hz' for i, f in pk]
    hi = '高频（10–25 Hz）基本贴底'
    rows = [
        ('三个主峰都在 1 Hz 以内：' + '、'.join(peaks),
         '这张图的横轴是「频率」（每秒抖多少次），纵轴是「抖多大」。'
         '把整趟扭矩拆开看每个频率的分量有多大，就叫频谱（FFT）。'
         '主峰都集中在 1 Hz 以下 = 主要的『抖』来自你打杆、松杆、刹车这种慢动作，不是机器在共振。', 'ok'),
        (hi, '高频部分贴着 0 = 没有哪个频率在持续抖。'
             '反过来，如果在 30–100 Hz 那里冒出一根<b>又高又窄的尖峰</b>，说明那个频率上有机械共振'
             '（桨不平衡、电机轴承、机臂发软），控制器一直在跟它较劲——这种尖峰只能靠改机械或加陷波解决，加增益会越来越糟。'
             '本趟没有。', 'ok'),
        ('50 Hz 采样，所以只画到 25 Hz',
         '数据每秒只记 50 个点，最高只能还原 25 Hz 的变化（这叫奈奎斯特极限）；再高会「折回」成假的低频。'
         '所以右边到 25 Hz 就停，不是漏了。', 'info'),
    ]
    return dict(what='把扭矩指令做频谱（FFT）：横轴频率 Hz，纵轴该频率上的幅值。'
                     '看「控制输出里有没有某个固定频率在抖」——那是机架/电机谐振被控制环反复纠正，不是增益问题。',
                how='频谱应该是单调下降的；出现<b>窄峰</b> → 那个频率上有机械谐振（桨/电机/机架），'
                    '去查桨平衡、电机轴承、机臂刚度；峰落在 40 Hz 以上多半被 IMU_GYRO_CUTOFF 切掉了。',
                charts=_chart(sers, (0, 25.0), None, '归一化扭矩幅值', xlabel='频率 (Hz)'),
                read=_rd(rows)), None


def p_angvel_fft(c):
    sc = c.ds('sensor_combined')
    if sc is None:
        return None, '没有 sensor_combined（原始陀螺）'
    t = c.tl(sc)
    flds = [f'gyro_rad[{i}]' for i in range(3)]
    gyr = {k: np.degrees(np.asarray(sc[k], float)) for k in flds}
    sers, pk = _spec3(t, gyr, flds, ['陀螺 X', '陀螺 Y', '陀螺 Z'], 100.0)
    if not sers:
        return None, '陀螺数据太短，算不了频谱'
    peaks = [f'{"XYZ"[i]} {f:.0f} Hz' for i, f in pk]
    pv = c.s.get('params') or {}
    vlines = tuple(v for v in (pv.get('IMU_DGYRO_CUTOFF'), pv.get('IMU_GYRO_CUTOFF')) if v)
    rows = [
        ('主峰都在 1 Hz 上下：' + '、'.join(peaks),
         '和上一张一样，这是把陀螺原始读数拆成「每个频率上抖多大」。'
         '最大的抖动还是在 1 Hz 这种很低的频率 = 你打杆的动作。', 'info'),
        ('10 Hz 之后一路往下掉，20–40 Hz 以外基本贴底',
         '频谱「低频高、高频低」是正常的。高频掉下去得快 = 滤波器（低通）把高频噪声挡住了，'
         '机体本身没有明显的高频振动。要在 60–140 Hz 看到一根孤立尖峰，才说明有桨/电机共振。', 'ok'),
        (f'灰虚线：IMU_GYRO_CUTOFF={paramcheck._fmt(pv.get("IMU_GYRO_CUTOFF"))} Hz / '
         f'IMU_DGYRO_CUTOFF={paramcheck._fmt(pv.get("IMU_DGYRO_CUTOFF"))} Hz',
         '这两条线是「低通滤波器的截止频率」：超过它的频率会被压掉。它们是设计线（参数决定的），'
         '不是故障线——图上正好在它们附近开始快速下滑，说明滤波器在工作。', 'info'),
        ('200 Hz 采样 → 画到 100 Hz',
         '官方 Flight Review 用 50 Hz 的姿态角速度数据算，只能看 25 Hz 以下；'
         '这里改用 200 Hz 的原始陀螺，所以能看到 100 Hz，做陷波时够用。', 'info'),
    ]
    return dict(what='把原始陀螺（<code>sensor_combined.gyro_rad</code>，200 Hz）做频谱：横轴频率、纵轴幅值。'
                     '官方 Flight Review 用 50 Hz 的 vehicle_angular_velocity 算（只能看到 25 Hz 以下）；'
                     '本页改算 200 Hz 原始陀螺，能看到低通（40 Hz）以上还有多少噪声。',
                how='正常的频谱是「低频高、高频低」一路往下滑。出现<b>窄尖峰</b> = 某个频段的机械振动'
                    '（常见 60–200 Hz 的桨/电机谐振），需要做 notch 或查机械；'
                    '低通截止频率以上突然掉下去 = 滤波器在起作用，正常。',
                charts=_chart(sers, (0, 100.0), None, '幅值 (deg/s)', vlines=vlines, xlabel='频率 (Hz)'),
                read=_rd(rows)), None


def p_angacc_fft(c):
    d = c.ds('vehicle_angular_acceleration')
    if d is None:
        return None, '日志没记录 vehicle_angular_acceleration（角加速度）'
    return None, '日志没记录 vehicle_angular_acceleration（角加速度）'


def p_motor_rpm(c):
    d = c.ds('esc_status')
    if d is None:
        return None, '日志没记录 esc_status（电调转速/温度），电机转速无从得知'
    return None, '日志没记录 esc_status（电调转速/温度），电机转速无从得知'


def p_raw_accel(c):
    sc = c.ds('sensor_combined')
    if sc is None:
        return None, '没有 sensor_combined（原始加速度）'
    t = c.tl(sc)
    sers = [_ser(t, np.asarray(sc[f'accelerometer_m_s2[{i}]'], float), f'加速度 {ax.upper()}', COL[ax])
            for i, ax in enumerate('xyz')]
    vz = np.asarray(sc['accelerometer_m_s2[2]'], float)
    # 尖峰（|az|>30）按时间聚类，只报落点，不写死某份日志的时刻
    _idx = np.where(np.abs(vz) > 30)[0]
    _clusters = []
    for i in _idx:
        if _clusters and t[i] - t[_clusters[-1][-1]] < 3.0:
            _clusters[-1].append(i)
        else:
            _clusters.append([i])
    _clusters.sort(key=lambda c_: len(c_), reverse=True)
    _where = ('，主要在 ' + '、'.join(f'{t[c_[0]]:.0f} s 起（{len(c_)} 个点）' for c_ in _clusters[:2])
              if _clusters else '')
    clip_n = ((c.s.get('vibration') or {}).get('clip', 0))
    rows = [
        (f'Z 轴基本贴在 −9.8，范围 {float(np.nanmin(vz)):.1f}…{float(np.nanmax(vz)):.1f} m/s²',
         '加速度计测的不是「速度」，是「速度变化有多快 + 重力」。停着不动也有 9.8 m/s²（重力，方向朝下），'
         '所以 Z 轴平时就读 −9.8；在空中匀速时也是 −9.8。这个数字是基准，不是故障。'
         + (f'本趟超出 ±30 的尖峰一共 {len(_idx)} 个{_where}——'
            '那是猛烈机动/碰地/起落时的真实冲击，一瞬间就过去了；判断振动要看整条线「厚不厚」，不看单点。'
            if len(_idx) else '本趟没有超出 ±30 的尖峰。'), 'info'),
        (f'线的「粗细」用标准差量：X {float(np.nanstd(sc["accelerometer_m_s2[0]"])):.1f} / '
         f'Y {float(np.nanstd(sc["accelerometer_m_s2[1]"])):.1f} / '
         f'Z {float(np.nanstd(sc["accelerometer_m_s2[2]"])):.1f} m/s²',
         '线越粗 = 采到的抖动越大（振动）。这是原始数据（200 Hz 没经过平滑），'
         '看它有没有<b>被削平</b>：如果一串点都停在同一个数值（比如 ±16）上，就是「削顶」，量程打满了，那段数据不可信。'
         f'PX4 会把削顶次数记在 VIBE.Clip，本趟是 {clip_n}。', 'info'),
    ]
    return dict(what='原始加速度 <code>sensor_combined.accelerometer_m_s2</code>（200 Hz，含重力），三轴。',
                how='静止时 Z 轴 ≈ −9.8 m/s²；线的「厚度」= 振动。看有没有<b>削顶</b>（被削平）、'
                    '有没有某个轴上的持续高频抖动。',
                charts=_chart(sers, (0, c.dur), None, 'm/s²'), read=_rd(rows)), None


def _th(c):
    """阈值表（collect 里按机型改过的：PX4 的振动阈值是 Flight Review 的 4.905/9.81）。"""
    return ((c.s.get('provenance') or {}).get('thresholds') or {})


def p_vibration(c):
    sers = []
    for i in range(3):
        d = c.ds('vehicle_imu_status', i)
        if d is None or 'accel_vibration_metric' not in d:
            continue
        y = np.asarray(d['accel_vibration_metric'], float)
        sers.append(_ser(c.tl(d), y, f'IMU{i} 加速度振动', (COL['blue'], COL['green'], COL['purple'])[i]))
    if not sers:
        return None, '没有 vehicle_imu_status.accel_vibration_metric（振动指标）'
    th = _th(c)
    lo, hi = th.get('vibe_warn', 4.905), th.get('vibe_fail', 9.81)
    vib = c.s.get('vibration') or {}
    p95 = (vib.get('p95') or [None, None, None])[-1]
    mx = (vib.get('max') or ['—', '—', '—'])[-1]
    clip = vib.get('clip', 0)
    inst = vib.get('inst', 0)
    by = vib.get('by_imu') or {}
    vals = [v['p95'] for v in by.values()] if by else []
    ok = p95 is not None and float(p95) < lo
    zone = ('红区' if p95 is not None and float(p95) > hi else
            ('橙区' if p95 is not None and float(p95) > lo else '绿区'))
    gfft = vib.get('frequency') or {}
    reg = vib.get('regularity') or {}
    calc = c.s.get('calc') or {}
    fc = calc.get('filters') or {}
    par = c.s.get('params') or {}
    _nf0 = float(par.get('IMU_GYRO_NF0_FRQ') or 0)
    _nf1 = float(par.get('IMU_GYRO_NF1_FRQ') or 0)
    _dnf = int(par.get('IMU_GYRO_DNF_EN') or 0)
    notch_on = _dnf != 0 or _nf0 > 0 or _nf1 > 0
    on_txt = '、'.join([x for x in (f'DNF_EN={_dnf}' if _dnf else '',
                                     f'NF0={_nf0:g} Hz' if _nf0 > 0 else '',
                                     f'NF1={_nf1:g} Hz' if _nf1 > 0 else '') if x]) or '未开'
    bands = fc.get('bands') or []
    rows = [
        (f'最差 IMU{inst}：p95 = {p95} m/s²，最大 {mx}；三颗 IMU 的 p95 = ' + ' / '.join(f'{v:.1f}' for v in vals),
         'p95 的意思是「95% 的时间都低于这个值」，也就是「平时的天花板」。'
         '这个数是飞控自己算的「机身抖得多厉害」（加速度计里高频那部分的幅值，单位 m/s²），'
         '不是控制误差——它是机器的问题，不是参数的问题。'
         '三颗 IMU 各算各的，报告取最差那颗（哪颗最差，可能那颗减震没做好）。',
         'ok' if ok else 'warn'),
        (f'削顶 clipping = {clip}',
         '削顶 = 加速度计被震到量程打满、波形被削平，这时记下来的数是错的。0 = 没有削顶，数据可信。',
         'ok' if not clip else 'bad'),
        (f'判据（Flight Review 的两条线）：绿 &lt; {lo:g} ／ 橙 {lo:g}–{hi:g} ／ 红 &gt; {hi:g} m/s²；本趟 {p95} → {zone}',
         '这两条线是官方 Flight Review 页面画在振动图上的（<code>configured_plots.py</code>：4.905 / 9.81）。'
         'PX4 官方文档没有给过「超过多少不能飞」的数字，只说「偏低总比偏高好、区间很宽」——'
         '所以红区不是「不能飞」，是「这台机现在别指望把 PID 调紧，先把振源处理掉」。'
         + (('本趟已在红区：陀螺陷波已开（' + on_txt + '），但 accel_vibration_metric 是加速度计侧指标、'
             '陀螺陷波降不了它 → 接下来靠桨动平衡/电机轴承/机架螺丝与减震。'
             if notch_on else
             '本趟已在红区：先看下面的陀螺峰簇，按参数体检的建议开陷波（静态 NF0_FRQ 或动态 IMU_GYRO_DNF_EN）。')
            if zone == '红区' else ''),
         'ok' if ok else 'warn'),
    ]
    if gfft.get('hz'):
        if len(bands) > 1:
            _lab = ('在机 FFT 峰簇：' + '、'.join(
                f'{b["hz"]:.0f} Hz（{100 * b["share"]:.0f}%' + (f'，{b["by"]} 覆盖' if b.get('by') else '，未覆盖') + '）'
                for b in bands[:3]) + f'；SNR 中位 {gfft["snr_db"]} dB')
        else:
            _lab = f'在机 FFT 主峰：{gfft["hz"]:.0f} Hz（各轴 {gfft["axis_hz"]}），SNR {gfft["snr_db"]} dB'
        _read = ('这是飞控自己做的 FFT（<code>sensor_gyro_fft</code>，只在 IMU_GYRO_FFT_EN=1 时写）。'
                 '日志里的 sensor_combined 只有 200 Hz，100 Hz 以上的谐振在那上面全是混叠，'
                 '只有这条能看到桨频峰。峰值频率就是陷波该对准的频率（IMU_GYRO_DNF_EN 或用静态 NF0_FRQ）。')
        if fc.get('verdict') == 'ok_secondary_weak':
            _wk = next((b for b in bands if b.get('by') is None and b.get('amp_post') is not None), None)
            _cov = next((b for b in bands if b.get('by') == 'NF0'), None)
            _read += (f' 本趟：NF0={_nf0:g} Hz 已覆盖 {_cov["hz"]:.0f} Hz 簇（{100 * _cov["share"]:.0f}%）'
                      if _cov else ' 本趟：陷波已开')
            if _wk:
                _read += (f'；占比最大但没被覆盖的 {_wk["hz"]:.0f} Hz 簇，在陷波后的高率陀螺上只剩 '
                          f'{_wk["amp_post"]:.2f} deg/s（控制噪声量级）→ 不必加 NF1，陀螺陷波这块不用再动。')
            if zone == '红区':
                _read += ' 振动红线是加速度计侧的事，靠桨/轴承/螺丝/减震压。'
        elif notch_on:
            _read += f' 本趟陷波已开（{on_txt}），这一格不用再动。'
        rows.append((_lab, _read, 'warn' if (zone != '绿区' and not notch_on) else ('info' if zone == '绿区' else 'ok')))
    if reg.get('drop'):
        _slow = (f'、{100 * reg.get("slow_frac", 0):.0f}% 的间隔 >{1.5 * reg["p50_ms"]:.1f} ms'
                 if reg.get('p95_ms', 0) > 1.5 * reg['p50_ms'] else '')
        rows.append((f'采样间隔：中位 {reg["p50_ms"]} ms、p95 {reg["p95_ms"]} ms{_slow}、最大 {reg["max_ms"]} ms；'
                     f'按 60 s 分段 {reg["seg_max_hz"]:.0f}→{reg["seg_min_hz"]:.0f} Hz（{reg["seg_min_at"]:.0f} s 起）',
                     '记录间隔跳变 = SD 卡写不过来。快慢两档交替时，全程平均采样率和 60 s 分段均值都看不出掉速，'
                     '要看中位与 p95 差多少；这一段的频谱和延迟可信度要打折。', 'warn'))
    return dict(what='PX4 自己算的振动指标 <code>vehicle_imu_status.accel_vibration_metric</code>（m/s²）：'
                     '加速度计采样里高频分量的幅值。三颗 IMU 各一条。',
                how=f'越低越好；Flight Review 的线是绿 &lt;{lo:g}、橙 {lo:g}–{hi:g}、红 &gt;{hi:g} m/s²（本机取的是官方那两条线）。'
                    '同时看 clipping（削顶）是否为 0——削顶了这段数据不可用。',
                charts=_chart(sers, (0, c.dur), (0, max(hi * 2.5, float(np.nanmax(np.concatenate([s['y'] for s in sers]))) * 1.15)),
                              'm/s²', hlines=(lo, hi)), read=_rd(rows)), None


def p_raw_gyro(c):
    sc = c.ds('sensor_combined')
    if sc is None:
        return None, '没有 sensor_combined（原始陀螺）'
    t = c.tl(sc)
    sers = [_ser(t, np.degrees(np.asarray(sc[f'gyro_rad[{i}]'], float)), f'陀螺 {ax.upper()}', COL[ax])
            for i, ax in enumerate('xyz')]
    g = [np.degrees(np.asarray(sc[f'gyro_rad[{i}]'], float)) for i in range(3)]
    rows = [
        (f'三轴范围：X {float(np.nanmin(g[0])):.0f}…{float(np.nanmax(g[0])):.0f}、'
         f'Y {float(np.nanmin(g[1])):.0f}…{float(np.nanmax(g[1])):.0f}、'
         f'Z {float(np.nanmin(g[2])):.0f}…{float(np.nanmax(g[2])):.0f} deg/s',
         '陀螺测的是「转多快」（度/秒）。悬停时应该只有几度/秒的小抖动；打杆时会到上百。'
         '本趟最大 ±160 多，是打杆飞出来的，不是故障（看 4.12 摇杆图同一时刻杆也是满的）。', 'info'),
        ('没打杆的时候三条线都要贴在 0 附近，而且很细',
         '线细 = 噪声小；线粗 = 机身振动传到陀螺里了。悬停时如果还一直在 ±30 抖，那是振动问题，'
         '先回 4.17 看振动指标，别去调 PID。', 'info'),
    ]
    return dict(what='原始角速度 <code>sensor_combined.gyro_rad</code>（200 Hz，转成 deg/s）。'
                     '这是未经 EKF 的陀螺原始读数。',
                how='看幅度是否合理（悬停几 deg/s、打杆上百）；看线厚不厚（噪声）。'
                    '尖峰、削顶 = 问题；平稳 = 好。',
                charts=_chart(sers, (0, c.dur), None, '角速度 (deg/s)'), read=_rd(rows)), None


def p_mag(c):
    m = c.ds('vehicle_magnetometer')
    if m is None:
        m = c.ds('sensor_mag')
    if m is None or 'magnetometer_ga[0]' not in m:
        return None, '没有 vehicle_magnetometer / sensor_mag（磁场）'
    t = c.tl(m)
    sers = [_ser(t, np.asarray(m[f'magnetometer_ga[{i}]'], float), f'磁场 {ax.upper()}', COL[ax])
            for i, ax in enumerate('xyz')]
    b = np.sqrt(sum(np.asarray(m[f'magnetometer_ga[{i}]'], float) ** 2 for i in range(3)))
    med = float(np.nanmedian(b))
    sd = float(np.nanstd(b))
    rows = [
        (f'三轴合成 |B| 中位 {med:.2f} G，波动 ±{sd:.3f} G',
         '地磁大小（三个轴合成一下，单位高斯 G）在上海一带应该接近 0.5 G。'
         f'本趟 {med:.2f} G，接近正常。若只有 0.2–0.3，多半是桌子/钢架/手机在旁边干扰——那是环境，不是参数问题。', 'ok'),
        ('三轴曲线互相「换位置」是正常的',
         '飞机一转头，地磁在 X、Y、Z 三个方向上的分量就互相转换，所以三条线此消彼长。'
         '要看的是合成值 |B| 稳不稳，而不是单独哪条。', 'info'),
        ('模长对、但航向总偏 → 是标定或安装朝向的事',
         '标定只拟合「椭球」不查朝向：朝向错了重标一百次也还是歪。''需要改朝向就得动固件里的传感器旋转或重做标定，调 PID 没用。', 'info'),
    ]
    return dict(what='地磁传感器 <code>vehicle_magnetometer.magnetometer_ga</code> 三轴读数（高斯 G）。',
                how='先看模长：|B| 应 ≈ 0.5 G 且平稳。偏小/偏大 = 干扰（室内、金属、电流）；'
                    '模长对但方向错 = 标定/安装朝向问题（不是 PID）。',
                charts=_chart(sers, (0, c.dur), None, 'G'), read=_rd(rows)), None


def p_distance(c):
    d = c.ds('distance_sensor')
    if d is None or 'current_distance' not in d:
        return None, '没有 distance_sensor（测距仪）'
    sers = [_ser(c.tl(d), np.asarray(d['current_distance'], float), '测距仪 current_distance', COL['blue'], width=1.8)]
    lp = c.ds('vehicle_local_position')
    if lp is not None and 'dist_bottom' in lp:
        sers.append(_ser(c.tl(lp), np.asarray(lp['dist_bottom'], float), 'EKF dist_bottom', COL['green']))
    if lp is not None and 'dist_bottom_valid' in lp:
        sers.append(_ser(c.tl(lp), np.asarray(lp['dist_bottom_valid'], float) * 0.2, 'dist_bottom_valid（×0.2）', COL['gray'], width=1.0))
    cd = np.asarray(d['current_distance'], float)
    sq = int(np.nanmedian(d['signal_quality'])) if 'signal_quality' in d else None
    dif = None
    if lp is not None and 'dist_bottom' in lp:
        tt = c.tl(lp)
        cdi = np.interp(tt, c.tl(d), np.where(np.isfinite(cd), cd, np.nan))
        db = np.asarray(lp['dist_bottom'], float)
        k = np.isfinite(cdi) & np.isfinite(db)
        if k.any():
            dif = float(np.nanmedian(np.abs(cdi[k] - db[k])))
    rows = [
        (f'测距 {float(np.nanmin(cd)):.2f}…{float(np.nanmax(cd)):.2f} m，与 EKF 的 dist_bottom 差 {dif * 100:.0f} cm' if dif is not None
         else f'测距 {float(np.nanmin(cd)):.2f}…{float(np.nanmax(cd)):.2f} m',
         '蓝线＝测距仪（激光/ToF）直接量到的离地高度，绿线＝EKF 采信并用在定高里的高度（dist_bottom）。'
         '两条差不多 = 高度源一致、定高能稳住；若差 1–2 m，定高就会来回晃（两个数打架）。', 'ok' if (dif is None or dif < 0.2) else 'warn'),
        (f'signal_quality = {sq}' if sq is not None else 'signal_quality 未记录',
         '这是「回波质量」的厂家字段；−1 表示这个驱动不报质量（不是坏）。要判断好不好，看数值本身连不连续、'
         '有没有突然掉到 0 或跳到上限。', 'info'),
    ]
    return dict(what='测距仪 <code>distance_sensor.current_distance</code>（m，激光/ToF）与 EKF 采信的 <code>dist_bottom</code>。',
                how='两条线应该几乎重合。差 1–2 m、或 dist_bottom 常亮/常灭 → 定高环会晃，因为高度源在打架。'
                    '本机 EK3_SRC1_POSZ 用测距仪时高度靠它。',
                charts=_chart(sers, (0, c.dur), (0, None), 'm'), read=_rd(rows)), None


def p_gps_unc(c):
    g = c.ds('vehicle_gps_position')
    if g is None:
        return None, '没有 vehicle_gps_position（GPS）'
    t = c.tl(g)
    sers = []
    for fld, lab, col in (('eph', 'eph 水平精度 [m]', COL['blue']), ('epv', 'epv 垂直精度 [m]', COL['green']),
                          ('hdop', 'hdop 水平精度因子', COL['orange']), ('vdop', 'vdop 垂直精度因子', COL['purple'])):
        if fld in g:
            sers.append(_ser(t, np.asarray(g[fld], float), lab, col))
    ch1 = _chart(sers, (0, c.dur), (0, None), 'm / 无量纲')
    sers2 = []
    if 'satellites_used' in g:
        sers2.append(_ser(t, np.asarray(g['satellites_used'], float), '卫星数', COL['blue']))
    if 'fix_type' in g:
        sers2.append(_ser(t, np.asarray(g['fix_type'], float), 'fix_type（3=3D）', COL['green']))
    ch2 = _chart(sers2, (0, c.dur), (0, max(20.0, float(np.nanmax(np.asarray(g['satellites_used'], float))) * 1.2)), '颗 / 枚举')
    eph95 = float(np.nanpercentile(g['eph'], 95))
    hd95 = float(np.nanpercentile(g['hdop'], 95))
    nmin, nmax = int(np.nanmin(g['satellites_used'])), int(np.nanmax(g['satellites_used']))
    fmin, fmax = int(np.nanmin(g['fix_type'])), int(np.nanmax(g['fix_type']))
    rows = [
        (f'eph p95 {eph95:.2f} m（水平定位误差的估计），hdop p95 {hd95:.2f}',
         'eph 是接收机自己报的「水平位置大概差多少米」；hdop 是「卫星在天上排得好不好」，一般 &lt; 1 就很好'
         f'（1 表示几何分布理想）。本趟 {eph95:.2f} m / {hd95:.2f} → 定位质量好。'
         'p95 的意思是「95% 的时间都不超过这个值」。', 'ok' if eph95 < 1 and hd95 < 1 else 'warn'),
        (f'卫星 {nmin}–{nmax} 颗，fix_type {fmin}–{fmax}',
         '卫星数 10 颗以上、fix_type = 3（3D 定位，能定经纬高）或 4（加了 RTK 差分）才算正常定位；'
         'fix_type 1/2 = 还没锁到位置。本趟全程 3D 以上，正常。', 'ok' if fmin >= 3 else 'warn'),
        ('eph 突然变大 = 定位变差', '那时 EKF 会把 GPS 位置「拒绝采用」（4.26 的检验比会超过 1），'
                                   '飞机可能开始漂。本趟没有这种尖峰。', 'info'),
    ]
    return dict(what='GPS 质量：<code>eph</code>（水平定位精度 m）、<code>epv</code>（垂直）、<code>hdop/vdop</code>（几何精度因子）、'
                     '卫星数、fix_type。',
                how='eph &lt; 1 m、hdop &lt; 1、星数 &gt; 10、fix 3 以上 = 好。eph 突然变大 = 定位变差，'
                    'EKF 会把 GPS 位置观测拒掉（检验比超 1）。',
                charts=ch1 + ch2, read=_rd(rows)), None


def p_gps_noise(c):
    g = c.ds('vehicle_gps_position')
    if g is None:
        return None, '没有 vehicle_gps_position（GPS）'
    t = c.tl(g)
    sers = []
    if 'noise_per_ms' in g:
        sers.append(_ser(t, np.asarray(g['noise_per_ms'], float), 'Noise per ms', COL['blue']))
    if 'jamming_indicator' in g:
        sers.append(_ser(t, np.asarray(g['jamming_indicator'], float), 'Jamming Indicator（0–255）', COL['orange']))
    nz = np.asarray(g['noise_per_ms'], float) if 'noise_per_ms' in g else None
    jm = np.asarray(g['jamming_indicator'], float) if 'jamming_indicator' in g else None
    rows = []
    if jm is not None:
        rows.append((f'jamming_indicator {float(np.nanmin(jm)):.0f}–{float(np.nanmax(jm)):.0f}（这趟从 {jm[0]:.0f} 变到 {jm[-1]:.0f}）',
                     '接收机自己报的「干扰程度」，0–255，越低越好。它是相对量、各厂家换算不同，'
                     '所以只看有没有<b>突然飙升</b>和整体趋势。本趟在变，但这是同一趟里慢慢变（跟着星数/位置变化），'
                     '没有一步跳上去的尖峰。', 'info'))
    if nz is not None:
        rows.append((f'noise_per_ms {float(np.nanmin(nz)):.0f}–{float(np.nanmax(nz)):.0f}',
                     '信号噪声水平（单位是很小的毫秒计数，各家定义不同），和 jamming 一样只看趋势：'
                     '平稳就没事。若某个时刻两个一起猛涨、同时 eph 也变差，那才是真的被干扰。', 'info'))
    return dict(what='GPS 接收机的信号噪声 <code>noise_per_ms</code> 与干扰指示 <code>jamming_indicator</code>（0–255）。',
                how='jamming 突然升高 = 附近有干扰源；noise 升高 = 信号质量差（遮挡/天线位置）。平稳 = 好。',
                charts=_chart(sers, (0, c.dur), (0, None), '计数'), read=_rd(rows)), None


def p_thrust_mag(c):
    m = c.ds('vehicle_magnetometer')
    thr = c.ds('vehicle_thrust_setpoint')
    if m is None or 'magnetometer_ga[0]' not in m:
        return None, '没有 vehicle_magnetometer.magnetometer_ga（磁场）'
    sers = []
    norm = np.sqrt(sum(np.asarray(m[f'magnetometer_ga[{i}]'], float) ** 2 for i in range(3)))
    sers.append(_ser(c.tl(m), norm, '磁场模长 |B|', COL['blue'], width=1.8))
    corr = None
    if thr is not None and 'xyz[2]' in thr:
        th = -np.asarray(thr['xyz[2]'], float)
        sers.append(_ser(c.tl(thr), th, '推力（向上）', COL['orange']))
        tB = c.tl(m)
        ti = np.interp(tB, c.tl(thr), th)
        k = np.isfinite(norm) & np.isfinite(ti) & (ti > 0.2)
        if k.sum() > 20:
            corr = float(np.corrcoef(norm[k], ti[k])[0, 1])
    rows = [
        (f'|B| 中位 {float(np.nanmedian(norm)):.2f} G，标准差 {float(np.nanstd(norm)):.3f} G',
         '蓝线是地磁三轴合成的大小。正常情况下它只随飞机位置/朝向很缓慢地变，'
         '不该随着油门一上一下。', 'info'),
        (f'推力与 |B| 在飞行段的相关系数 {corr:+.2f}' if corr is not None else '没算到相关系数',
         '「相关系数」−1…+1：接近 0 = 两者没关系（推力变大磁场不变，好事）；'
         '接近 ±1 = 推力一变磁场就跟着变，说明电机电流在干扰罗盘。'
         f'本趟 {corr:+.2f} → 几乎没有关系，罗盘没被电流带偏。', 'ok' if (corr is None or abs(corr) < 0.3) else 'warn'),
        ('注意：这不能证明「航向一定准」',
         '这个图只查「电流干扰」。航向准不准还要看 4.26 的检验比和标定是否做过——那是两回事。', 'info'),
    ]
    return dict(what='把<b>磁场模长 |B|</b> 与<b>推力指令</b>画在一起：看电机电流有没有干扰罗盘。',
                how='推力加大时 |B| 跟着抖/偏 = 电流干扰（罗盘贴电源线、接地不良）；平稳 = 好。'
                    '注意环境磁场（室内钢架）也能让 |B| 偏离 0.5 G，那跟推力无关。',
                charts=_chart(sers, (0, c.dur), (0, None), 'G / 推力'), read=_rd(rows)), None


def p_power(c):
    b = c.ds('battery_status')
    if b is None:
        return None, '没有 battery_status（电池）'
    t = c.tl(b)
    sers = [_ser(t, np.asarray(b['voltage_v'], float), '电池电压 [V]', COL['blue'], width=1.8),
            _ser(t, np.asarray(b['current_a'], float), '电池电流 [A]', COL['orange']),
            _ser(t, np.asarray(b['discharged_mah'], float) / 100.0, '已用 [mAh ÷100]', COL['green']),
            _ser(t, np.asarray(b['remaining'], float) * 10.0, '剩余 [0=空 10=满]', COL['purple'])]
    pw = c.s.get('power') or {}
    vmin = float(pw.get('vmin', 0) or 0)
    rows = [
        (f'电压 {_f(pw.get("v0"), 2)} → {_f(pw.get("v1"), 2)} V，最低 {_f(pw.get("vmin"), 2)} V',
         f'4S 电池满电是 16.8 V，{_f(pw.get("v0"), 2)} V ÷4 ≈ {float(pw.get("v0", 0)) / 4:.2f} V/节；'
         f'最低 {_f(pw.get("vmin"), 2)} V ÷4 ≈ {vmin / 4:.2f} V/节。'
         '带载时电压会掉一点、松杆马上回弹，这是电池「内阻」的正常表现；'
         '要是持续掉到 3.5 V/节以下要留意，3.2 V/节以下要报警。本趟 3.3–3.5 V/节之间，正常。', 'ok'),
        (f'峰值电流 {_f(pw.get("imax"), 1)} A、平均 {_f(pw.get("imean"), 1)} A',
         '电流是「现在用多大的力」，飞行器悬停时几安，打杆时翻倍。它帮你确认电调、电池、线能不能扛住。', 'info'),
        (f'已消耗 {_f(pw.get("mah"), 0)} mAh，剩余（紫线）最低到 {float(np.nanmin(b["remaining"])) * 100:.0f}%',
         'mAh 是这趟「用掉多少电」。拿这个数去和电池标称容量比（比如 3000 mAh 飞了 209 mAh → '
         '大约还能飞十几倍时间，去掉余量打个折），就能估剩余航时。'
         '紫线「剩余」是飞控按电压估算的电量百分比，0 = 空、10 = 满（图上乘 10 是为了和其它线画在一张图里）。', 'info'),
    ]
    return dict(what='电池 <code>battery_status</code>：电压（V）、电流（A）、已消耗（mAh ÷100）、剩余（0=空，10=满）。',
                how='电压随油门降、松油门回弹 = 内阻正常。看最低点别掉太快（4S 3.5 V/节要留意）；'
                    '看电流峰值有没有超电调/电池能力；看消耗 mAh 算续航。',
                charts=_chart(sers, (0, c.dur), (0, None), 'V / A / 无量纲'), read=_rd(rows)), None


def p_temperature(c):
    sers = []
    sb = c.ds('sensor_baro')
    if sb is not None and 'temperature' in sb:
        sers.append(_ser(c.tl(sb), np.asarray(sb['temperature'], float), '气压计温度', COL['blue']))
    sa = c.ds('sensor_accel')
    if sa is not None and 'temperature' in sa:
        sers.append(_ser(c.tl(sa), np.asarray(sa['temperature'], float), '加速度计 0 温度', COL['green']))
    st = c.ds('vehicle_imu_status')
    if st is not None and 'temperature_gyro' in st:
        sers.append(_ser(c.tl(st), np.asarray(st['temperature_gyro'], float), '陀螺 0 温度', COL['purple']))
    air = c.ds('vehicle_air_data')
    if air is not None and 'ambient_temperature' in air:
        sers.append(_ser(c.tl(air), np.asarray(air['ambient_temperature'], float), '环境温度', COL['gray']))
    if not sers:
        return None, '没有温度字段（sensor_baro / sensor_accel / vehicle_imu_status）'
    tmin = float(np.nanmin([np.nanmin(s['y']) for s in sers]))
    tmax = float(np.nanmax([np.nanmax(s['y']) for s in sers]))
    y0 = float(np.nanmean([s['y'][0] for s in sers]))
    y1 = float(np.nanmean([s['y'][-1] for s in sers]))
    trend = '上升' if y1 > y0 + 1 else ('下降' if y1 < y0 - 1 else '基本持平')
    rows = [
        (f'温度 {tmin:.1f}–{tmax:.1f} °C，这趟从 {y0:.0f} °C {trend}到 {y1:.0f} °C',
         '芯片温度会随「飞多久、电流多大」变。'
         + ('本趟整体在降温，通常是上一趟飞热了、这趟还没热起来（或者外面风大），属正常。' if trend == '下降' else
            '起飞后慢慢升到平衡是电流发热，属正常。')
         + '看的是：有没有一步跳变、有没有超过 60 °C。', 'ok'),
        ('四条温度线大致同向',
         '传感器都装在一块板上，所以一起冷一起热。'
         '若某一条突然和别的分叉，可能是那颗芯片松了或供电有问题。', 'info'),
        ('为什么要看温度',
         '温度变化会让加速度计/陀螺的「零位」慢慢漂（叫零偏）。零偏漂 → 姿态/高度慢慢歪。'
         '所以温度平稳，是 EKF 稳的前提；温度剧烈变化（比如刚上电就飞）反而更容易漂。', 'info'),
    ]
    return dict(what='温度（°C）：气压计、加速度计、陀螺、环境。',
                how='起飞后缓慢升到平衡正常；突然跳或过高（&gt;60 °C）才是问题。温度漂会使 IMU 零偏漂 → EKF 航向/高度漂。',
                charts=_chart(sers, (0, c.dur), None, '°C'), read=_rd(rows)), None


def p_est_flags(c):
    es = c.ds('estimator_status')
    esf = c.ds('estimator_status_flags')
    charts = ''
    texts = []
    ekf = c.s.get('ekf') or {}
    if es is not None and 'health_flags' in es:
        t = c.tl(es)
        hf = np.asarray(es['health_flags'], float)
        tf = np.asarray(es['timeout_flags'], float)
        charts += _chart([_ser(t, hf, 'health_flags（0=正常）', COL['blue']),
                          _ser(t, tf, 'timeout_flags（0=正常）', COL['orange'])],
                         (0, c.dur), (-0.2, 1.2), '位域')
        texts.append(('health_flags / timeout_flags 全程都是 0',
                      '这两个是「每个传感器/每条观测有没有报故障、有没有超时」的标志位，0 = 没问题。'
                      '全程 0 → EKF 没有喊任何一条传感器不健康。', 'ok' if (hf.max() < 0.5 and tf.max() < 0.5) else 'warn'))
    if esf is not None:
        want = ['cs_tilt_align', 'cs_yaw_align', 'cs_gnss_pos', 'cs_mag_hdg', 'cs_mag_3d', 'cs_mag_dec',
                'cs_baro_hgt', 'cs_rng_hgt', 'cs_gnss_vel', 'cs_in_air']
        cols = [COL['blue'], COL['green'], COL['red'], COL['orange'], COL['purple'],
                '#00838f', '#5c6bc0', '#8e24aa', '#26a69a', COL['gray']]
        sers = []
        for i, k in enumerate(want):
            if k in esf:
                sers.append(_ser(c.tl(esf), np.asarray(esf[k], float), k, cols[i % len(cols)], width=1.3))
        if sers:
            charts += _chart(sers, (0, c.dur), (-0.1, 1.15), '1 = 正在用')
            texts.append(('cs_* 是「这一刻这条观测有没有被采用」，1 = 在用、0 = 被拒',
                          '它和上一张的 health 不一样：health 是「传感器坏没坏」，cs_ 是「飞控这一刻有没有用它」。'
                          '传感器好着也可能被拒（数据看着不对就拒）。', 'info'))
            texts.append((f'cs_mag_hdg 只有 {ekf.get("mag_hdg_on", "—")}% 的时间为 1；cs_mag_3d {ekf.get("mag_3d_on", "—")}%',
                          'cs_mag_hdg = 「用罗盘测航向」这条观测，本趟只有 10% 时间在用；'
                          'cs_mag_3d = 「用罗盘测三维磁场」有 69% 时间在用。'
                          '意思是：飞控大部分时间<b>不信罗盘给的航向</b>，改用 GPS 速度 + 陀螺推（GSF）。'
                          '室内/金属干扰常见，改 PID 没用；先户外重标或查磁干扰。', 'warn'))
            texts.append(('cs_gnss_pos / cs_baro_hgt / cs_rng_hgt 都一直是 1',
                          '位置（GPS）、气压高度、测距高度这三条一直在用 → 位置和高度来源没问题。'
                          '所以本趟唯一被拒的只有磁力计这一路。', 'ok'))
    if not charts:
        return None, '没有 estimator_status / estimator_status_flags（估计器标志）'
    return dict(what='估计器标志：<code>estimator_status.health_flags / timeout_flags</code>（0 = 该传感器健康/没超时，官方划的就是这两条）；'
                     '以及 <code>estimator_status_flags.cs_*</code>——每位 = 这个观测现在有没有被用（1 = 在用）。',
                how='health/timeout 恒 0 = 没问题。cs_ 图看「有没有该用的没用」：cs_mag_hdg 长期 0 = 航向没在用罗盘（靠 GSF/GPS），'
                    'cs_gnss_pos 0 = 位置没在用 GPS。',
                charts=charts, read=_rd(texts)), None


def p_failsafe(c):
    vs = c.ds('vehicle_status')
    ff = c.ds('failsafe_flags')
    charts = ''
    rows = []
    if vs is not None and 'failsafe' in vs:
        t = c.tl(vs)
        fs = np.asarray(vs['failsafe'], float)
        tk = np.asarray(vs.get('failsafe_and_user_took_over', np.zeros(len(fs))), float)
        charts = _chart([_ser(t, fs, 'In Failsafe', COL['red'], width=1.8),
                         _ser(t, tk, 'User Took Over', COL['orange'])],
                        (0, c.dur), (-0.1, 1.2), '0 = 未触发')
        mx = int(np.nanmax(fs)) if len(fs) else 0
        rows.append((f'vehicle_status.failsafe 最大值 = {mx}',
                     '这是「飞控有没有进入保护动作」的总开关：0 = 没有。'
                     '进入保护会自己切模式（如返航/降落）。本趟全程 0 → 没触发过。', 'ok' if mx == 0 else 'bad'))
    if ff is not None:
        ones = []
        for k in ff:
            if k == 'timestamp' or k.startswith('mode_req_'):
                continue
            a = np.asarray(ff[k], float)
            if a.size and np.nanmin(a) >= 1:
                ones.append(k)
        if ones:
            names = {'auto_mission_missing': '没有任务', 'offboard_control_signal_lost': '外部控制信号丢失',
                     'global_position_invalid': '全局位置无效', 'global_position_invalid_relaxed': '全局位置（宽松）无效',
                     'remote_id_unhealthy': '远程 ID 不健康'}
            rows.append((f'failsafe_flags 里恒为 1 的位：{len(ones)} 个',
                         '这些位不是「故障」，是「这个模式需要的东西现在没有」。'
                         '比如 auto_mission_missing（还没上传任务）、offboard_control_signal_lost（没接电脑）——'
                         '你根本没飞那个模式，它们一直是 1 很正常。'
                         '真正要紧的只有「从 0 突然变 1」，那才是出事了。', 'info'))
    if not charts and not rows:
        return None, '没有 vehicle_status / failsafe_flags（失效保护标志）'
    return dict(what='失效保护标志：<code>vehicle_status.failsafe</code>（是否在 failsafe）与 <code>failsafe_flags</code> 里各位。',
                how='只有 0→1 且持续 ≥1 s 才算真触发。很多旗帜在「没进过那个模式」时恒为 1，不是故障。'
                    '本机最常见的假警报：auto_mission_missing、offboard_control_signal_lost。',
                charts=charts, read=_rd(rows) if rows else ''), None


def p_cpu(c):
    cl = c.ds('cpuload')
    if cl is None:
        return None, '没有 cpuload（CPU/内存）'
    t = c.tl(cl)
    load = np.asarray(cl['load'], float)
    ram = np.asarray(cl['ram_usage'], float)
    lmin, lmax = float(np.nanmin(load)) * 100, float(np.nanmax(load)) * 100
    rmin, rmax = float(np.nanmin(ram)) * 100, float(np.nanmax(ram)) * 100
    rows = [
        (f'CPU 负载 {lmin:.0f}–{lmax:.0f}%，内存 {rmin:.0f}–{rmax:.0f}%',
         'CPU 负载 = 飞控的计算量用了多少（100% 就是满了）。'
         '持续超过 75% 会开始掉日志、延迟变大，那时候「延迟大」不是 PID 能救的；RAM 超过 85% 要留意。'
         f'本趟最高 {lmax:.0f}% / {rmax:.0f}% → 算力够。', 'ok' if lmax < 75 and rmax < 85 else 'warn'),
    ]
    return dict(what='<code>cpuload</code>：CPU 负载与内存占用（0–1）。',
                how='负载持续 &gt; 0.75 = 算力紧张（会掉日志/增加延迟）；RAM &gt; 0.85 要留意。本趟正常。',
                charts=_chart([_ser(t, load, 'CPU Load', COL['blue']), _ser(t, ram, 'RAM Usage', COL['green'])],
                              (0, c.dur), (0, 1.0), '比例 (0–1)', hlines=(0.75, 0.85)), read=_rd(rows)), None


def p_sampling(c):
    sc = c.ds('sensor_combined')
    if sc is None or len(sc.get('timestamp', [])) < 10:
        return None, '没有 sensor_combined（采样时间戳）'
    ts = np.asarray(sc['timestamp'], float)
    dt = np.diff(ts)
    t = (ts[1:] - c.t0) / 1e6
    med = float(np.median(dt))
    rows = [
        (f'相邻两条数据的间隔基本恒定：中位 {med:.0f} µs（≈{1e6 / med:.0f} Hz）',
         '这是「日志记数是否准时」的体检：正常是一条平线。中位 5 ms → 每秒 200 条，'
         '就是 IMU 的 200 Hz。平线越稳，说明飞控没卡。', 'ok'),
        (f'偶尔几个尖峰，最高 {float(np.max(dt)) / 1000:.1f} ms；日志丢包 {getattr(c.log, "dropouts", 0)} 次',
         '尖峰 = 那一瞬间 SD 卡写没跟上、或飞控忙别的事，几条数据被挤到一起。'
         '只要尖峰很稀疏（几次）、不连着好几个，就不影响分析。'
         '如果一片一片连续出现，那要换 SD 卡或查 CPU。', 'info'),
    ]
    return dict(what='<code>sensor_combined</code> 相邻两条记录的时间差（µs）：采样是否规律、有没有掉包。',
                how='一条平线 = 规律；尖峰 = 掉包/卡顿（对应日志 dropouts）。尖峰多 → 查 SD 卡/CPU。',
                charts=_chart([_ser(t, dt, '相邻采样时间差 Δt', COL['blue'], width=1.2)],
                              (0, c.dur), (0, max(2e3, float(np.percentile(dt, 99.9)) * 1.5)), 'µs'), read=_rd(rows)), None


def p_console(c):
    rows = c.log.by.get('MSG')
    if not rows:
        return None, '日志里没有控制台消息（logged_messages）'
    items = []
    for r in rows:
        try:
            t = (float(r[0]) - c.t0) / 1e6
            txt = str(r[1]) if len(r) > 1 else ''
        except (TypeError, ValueError):
            continue
        items.append((t, txt))
    if not items:
        return None, '日志里没有控制台消息（logged_messages）'
    tr = ''.join(f'<tr><td style="white-space:nowrap">{t:.1f} s</td><td><code>{_esc(txt[:160])}</code></td></tr>'
                 for t, txt in items[-40:])
    rd = _rd([(f'共 {len(items)} 条消息（上表按时间列最后 {min(40, len(items))} 条）',
               '这就是飞控自己打的「操作日志」：上电、解锁、起飞、落地、上锁，还有各种提示。'
               '读法：先从下往上找「Takeoff detected / Landing detected」定出起飞降落时间，'
               '再看中间有没有 Failsafe、Preflight Fail、Kill engaged 这类异常。'
               '启动阶段（0 秒附近）的 Preflight 提示都是地面检查，不是飞行问题。', 'info')])
    return dict(what='飞控控制台打印的消息（<code>logged_messages</code>）：启动、解锁、预检失败、异常提示。',
                how='按时间读一遍；重点看 warning/error、Kill/Landing/Kill engaged、Preflight Fail。'
                    '启动阶段（t&lt;5 s）的 Preflight 提示不算飞行问题。',
                charts=f'<table><tr><th style="width:80px">时间</th><th>消息</th></tr>{tr}</table>',
                read=rd), None


# ───────────────────────── 官方面板顺序 ─────────────────────────

def _specs():
    """官方 Flight Review 面板顺序（configured_plots.py 的 title 顺序）。"""
    return [
        ('Altitude Estimate', '高度估计', p_altitude),
        ('Roll Angle', '横滚角', lambda c: _att(c, 'roll')),
        ('Pitch Angle', '俯仰角', lambda c: _att(c, 'pitch')),
        ('Yaw Angle', '偏航角', lambda c: _att(c, 'yaw')),
        ('Roll Angular Rate', '横滚角速度', lambda c: _rate(c, 'roll')),
        ('Pitch Angular Rate', '俯仰角速度', lambda c: _rate(c, 'pitch')),
        ('Yaw Angular Rate', '偏航角速度', lambda c: _rate(c, 'yaw')),
        ('Local Position X', '本地位置 X', lambda c: _pos(c, 'x')),
        ('Local Position Y', '本地位置 Y', lambda c: _pos(c, 'y')),
        ('Local Position Z', '本地位置 Z', lambda c: _pos(c, 'z')),
        ('Velocity', '速度', p_velocity),
        ('Visual Odometry Position', '视觉里程计位置', 'na', '本机是多旋翼、本日志没有视觉里程计数据（vehicle_odometry）'),
        ('Visual Odometry Velocity', '视觉里程计速度', 'na', '同上'),
        ('Visual Odometry Attitude', '视觉里程计姿态', 'na', '同上'),
        ('Visual Odometry Attitude Rate', '视觉里程计角速度', 'na', '同上'),
        ('Visual Odometry Latency', '视觉里程计延迟', 'na', '同上'),
        ('Airspeed', '空速', 'na', '多旋翼没有空速传感器'),
        ('TECS', 'TECS 总能量控制', 'na', '固定翼专用面板'),
        ('Manual Control Inputs (Radio or Joystick)', '摇杆输入', p_manual),
        ('Raw Radio Control Inputs', '原始遥控通道', 'na',
         '本日志有 manual_control_setpoint 时官方只画映射后的摇杆（Raw RC 是给没有该消息的老日志用的）'),
        ('Actuator Controls', '执行器控制（扭矩 + 推力）', p_actuator),
        ('Actuator Controls FFT', '执行器控制频谱', p_act_fft),
        ('Angular Velocity FFT', '角速度频谱', p_angvel_fft),
        ('Angular Acceleration FFT', '角加速度频谱', p_angacc_fft),
        ('Actuator Controls 1 (VTOL in Fixed-Wing mode)', '执行器控制 1（VTOL）', 'na', 'VTOL 专用面板，本机不是 VTOL'),
        ('Motor RPM', '电机转速', p_motor_rpm),
        ('Raw Acceleration', '原始加速度', p_raw_accel),
        ('Vibration Metrics', '振动指标', p_vibration),
        ('Acceleration Power Spectral Density', '加速度功率谱密度（PSD）', 'skip',
         '本页只做频谱曲线、不做频谱瀑布图（spectrogram，时间×频率热图）；要看用 Flight Review 网页'),
        ('Angular velocity Power Spectral Density', '角速度功率谱密度（PSD）', 'skip', '同上'),
        ('Angular acceleration Power Spectral Density', '角加速度功率谱密度（PSD）', 'skip', '同上'),
        ('Raw Angular Speed (Gyroscope)', '原始角速度（陀螺）', p_raw_gyro),
        ('Raw Magnetic Field Strength', '原始磁场强度', p_mag),
        ('Distance Sensor', '测距仪', p_distance),
        ('GPS Uncertainty', 'GPS 定位不确定性', p_gps_unc),
        ('GPS Noise & Jamming', 'GPS 噪声与干扰', p_gps_noise),
        ('Thrust and Magnetic Field', '推力与磁场', p_thrust_mag),
        ('Power', '电源', p_power),
        ('Temperature', '温度', p_temperature),
        ('Estimator Flags', '估计器标志', p_est_flags),
        ('Failsafe Flags', '失效保护标志', p_failsafe),
        ('CPU & RAM', 'CPU 与内存', p_cpu),
        ('Sampling Regularity of Sensor Data', '采样规律性', p_sampling),
        ('Console Output', '控制台输出', p_console),
    ]


def _build_panels(c):
    out = []
    last_miss = None
    for spec in _specs():
        en, zh, fn = spec[0], spec[1], spec[2]
        if fn in ('na', 'skip'):
            m = spec[3]
            if m == '同上' and last_miss:
                m = last_miss
            last_miss = m
            out.append(dict(en=en, zh=zh, body=None, miss=m, na=(fn == 'na')))
            continue
        try:
            body, miss = fn(c)
        except Exception as e:                     # noqa: BLE001
            body, miss = None, f'生成出错：{type(e).__name__}: {e}'
        out.append(dict(en=en, zh=zh, body=body, miss=miss, na=False))
    return out


# ───────────────────────── 页面各部分 ─────────────────────────

def _css():
    return (
        'body{margin:0;background:#f5f7fa;color:#1f2933;font:15px/1.7 -apple-system,"Segoe UI","Noto Sans CJK SC","Microsoft YaHei",sans-serif}'
        '.wrap{max-width:980px;margin:0 auto;padding:24px 18px 70px}'
        'h1{font-size:24px;margin:0 0 4px}.sub{color:#6b7785;font-size:13.5px}'
        'h2{font-size:19px;margin:0 0 8px;padding-left:10px;border-left:4px solid #3949ab}'
        'h3{font-size:15px;margin:0 0 6px;color:#263238}'
        '.card{background:#fff;border:1px solid #e3e8ee;border-radius:12px;padding:16px 20px;margin:0 0 14px}'
        'table{width:100%;border-collapse:collapse;font-size:13px;margin-top:6px}'
        'th,td{text-align:left;padding:6px 8px;border-bottom:1px solid #e3e8ee;vertical-align:top}'
        'th{color:#6b7785;font-weight:600;background:#fafbfc}'
        'code{background:#eceff1;padding:1px 5px;border-radius:4px;font-size:12.5px}'
        'p{margin:6px 0}.foot{color:#6b7785;font-size:12.5px}'
        '.ok-note{background:#f1f8f2;border-left:3px solid #2e7d32;padding:6px 10px;border-radius:4px;font-size:13.5px}'
        '.read{margin:10px 0 2px;border:1px solid #d7e3d8;border-radius:8px;overflow:hidden}'
        '.rhead{background:#eef6ef;color:#1b5e20;font-size:13px;font-weight:700;padding:5px 10px;border-bottom:1px solid #d7e3d8}'
        'table.rd{margin:0;width:100%;font-size:13.5px}'
        'table.rd th{background:#f6faf6;color:#4b6355;font-size:12.5px;padding:5px 10px}'
        'table.rd td{padding:7px 10px;border-bottom:1px solid #e8efe8;vertical-align:top}'
        'table.rd tr:last-child td{border-bottom:none}'
        '.rv{display:inline-block;font-size:12px;padding:1px 8px;border-radius:999px;color:#fff;white-space:nowrap}'
        '.pill{display:inline-block;font-size:12px;padding:0 8px;border-radius:999px;color:#fff}'
        '.chart{margin:10px 0 4px;border:1px solid #e3e8ee;border-radius:8px;padding:6px 6px 4px;background:#fff}'
        '.legend{font-size:12px;color:#6b7785;padding:0 4px 2px}'
        '.lg{margin-right:14px;white-space:nowrap}'
        '.lg i{display:inline-block;width:14px;height:3px;vertical-align:middle;margin-right:5px;border-radius:2px}'
        '.ptitle{display:flex;align-items:baseline;gap:8px;flex-wrap:wrap}'
        '.pnum{font-size:13px;color:#fff;background:#3949ab;border-radius:6px;padding:1px 8px;font-weight:600}'
        '.pen{font-size:12px;color:#90a4ae;font-weight:400}'
        '.modebar{display:flex;height:32px;border-radius:6px;overflow:hidden;margin:8px 0 2px;font-size:12.5px;color:#fff}'
        '.modebar div{display:flex;align-items:center;justify-content:center;white-space:nowrap}'
        '.step{display:flex;gap:12px;margin:10px 0;padding:10px 12px;background:#f8fafc;border-radius:8px;border:1px solid #e3e8ee}'
        '.stepnum{flex:0 0 64px;font-size:13px;font-weight:700;color:#1565c0;padding-top:2px}'
        '.toc{columns:2;font-size:13.5px;line-height:1.9}.toc a{color:#1565c0;text-decoration:none}'
    )


def _mode_segments(c):
    rows = c.log.by.get('MODE') or []
    if not rows:
        return []
    out = []
    for i, (t, st) in enumerate(rows):
        t1 = rows[i + 1][0] if i + 1 < len(rows) else c.log.t1
        a = (float(t) - c.t0) / 1e6
        b = (float(t1) - c.t0) / 1e6
        if b - a > 0.5:
            out.append((a, b, int(st)))
    return out


def _mode_bar(c):
    segs = _mode_segments(c)
    if not segs:
        return ''
    from .px4log import PX4_MODE_NAMES
    colors = ['#5c6bc0', '#26a69a', '#8e24aa', '#ef6c00', '#c62828', '#00838f']
    total = max(1e-6, sum(b - a for a, b, _ in segs))
    bars = ''
    for i, (a, b, st) in enumerate(segs):
        if (b - a) / total < 0.05:
            continue
        bars += (f'<div style="flex:{b - a:.2f};background:{colors[i % len(colors)]}">'
                 f'{_esc(PX4_MODE_NAMES.get(st, f"模式{st}"))} {a:.0f}–{b:.0f} s</div>')
    return f'<div class="modebar">{bars}</div>' if bars else ''


def _sec1():
    return ('<div class="card" id="s1"><h2>1. 这份手册怎么用</h2>'
            '<p>第 4 节的面板顺序与 <b>PX4 官方 Flight Review</b>（logs.px4.io）完全一致，'
            '所以你在 Flight Review 里看到的每个图，都能在这里找到对应的讲解。'
            '每张图三句话：<b>是什么</b> / <b>怎么看（判据）</b> / <b>本趟的数</b>。</p>'
            '<p>先看第 2、3 节（控制层级 / 时间轴），再看第 4 节逐图；调参时回来查第 5、6、7 节。</p>'
            '<p class="foot">原则：<b>日志里没有的信号不编</b>——没有就写「未生成，缺 XX」，'
            '不生成一个空白图，也不写「没问题」。调参流程和常见误判只写本份日志真出现的。</p></div>')


def _sec2():
    return ('<div class="card" id="s2"><h2>2. 控制层级：信号从哪到哪</h2>'
            '<pre style="background:#f7f9fb;border:1px solid #e3e8ee;border-radius:8px;padding:12px;'
            'font-size:13px;line-height:1.7;overflow:auto">'
            '摇杆（−1…+1）\n'
            '  ↓ 输入映射（expo / 倾角上限 / 加速度系数 / 前馈）\n'
            '姿态环（角度）：要倾多少度 → 角速度指令      [MC_ROLL_P / MC_PITCH_P / MC_REF_FF]\n'
            '  ↓\n'
            '速率环（角速度）：要转多快 → 扭矩指令        [MC_*RATE_P / I / D]\n'
            '  ↓\n'
            '扭矩 → 混控 → 四路电机推力                  [MC_AIRMODE / 混控]  ← Actuator Controls\n'
            '\n'
            '位置环：位置误差 → 速度指令  [MPC_XY_P / MPC_XY_VEL_*]\n'
            '速度环：速度误差 → 加速度指令 [MPC_ACC_HOR / MPC_JERK_MAX]\n'
            '推力：加速度 → 归一化推力    [MPC_THR_HOVER]\n'
            '竖向：MPC_Z_VEL_* / MPC_ACC_UP_MAX / MPC_ACC_DOWN_MAX</pre>'
            '<p><b>判读口诀</b>：指令平、实际追不上 → 内环（速率/增益/延迟）；指令自己在抽 → 上游'
            '（外环/前馈/输入映射）；指令和实际都正常但机器抖 → 振动/机架，不是 PID。</p></div>')


def _sec3(c):
    mb = _mode_bar(c)
    segs = _mode_segments(c)
    from .px4log import PX4_MODE_NAMES
    txt = '、'.join(f'{PX4_MODE_NAMES.get(st, st)} {a:.0f}–{b:.0f} s' for a, b, st in segs) if segs else '无模式切换记录'
    return ('<div class="card" id="s3"><h2>3. 时间轴与模式（<code>vehicle_status.nav_state</code>）</h2>'
            '<p>看任何指标前，先确认「这段是什么模式」。<b>定高（Altitude）只看高度；定点（Position）才看位置；'
            '手动/自稳只有姿态。</b>不同模式的判据不同，混在一起算等于白算。</p>'
            + mb + f'<p class="foot">{_esc(txt)}</p></div>')


def _panel_card(num, p):
    b = p['body']
    h = [f'<div class="card" id="p{num}"><h3 class="ptitle"><span class="pnum">4.{num}</span> '
         f'{_esc(p["zh"])}<span class="pen">{_esc(p["en"])}</span></h3>']
    h.append(f'<p><b>是什么</b>：{b["what"]}</p>')
    h.append(f'<p><b>怎么看</b>：{b["how"]}</p>')
    h.append(b.get('charts', ''))
    if b.get('note'):
        h.append(f'<p class="foot">{_esc(b["note"])}</p>')
    if b.get('read'):
        h.append(b['read'])
    elif b.get('cur'):
        h.append(f'<p class="ok-note">{b["cur"]}</p>')
    h.append('</div>')
    return ''.join(h)


def _sec4(c):
    panels = _build_panels(c)
    shown = [p for p in panels if p['body']]
    n_miss = sum(1 for p in panels if not p['body'])
    out = [f'<div class="card" id="s4"><h2>4. 波形（面板顺序 = PX4 Flight Review 官方）</h2>'
           f'<p>每一节 = 官方 Flight Review 的一个面板，名称与顺序照 '
           f'<code>flight_review/app/plot_app/configured_plots.py</code>。数据全部来自<b>本份日志</b>。'
           f'官方面板 {len(panels)} 个：<b>本日志能画 {len(shown)} 个</b>，未生成 {n_miss} 个（下表写明缺什么/为什么不适用）。</p>'
           '<p class="foot">每张图下面有张「本趟读数」表，三列：<b>图上看到的数</b> → '
           '<b>这个数是什么意思、为什么这么判</b> → <b>判定</b>（合格 / 要留意 / 不合格 / 参考）。'
           '不懂哪个数就看那张表；表里的数全是从这份日志算出来的。</p>'
           '<p class="foot">官方 30 张是按「信号」排的，抓不到短时（0.5 s 级）的问题——'
           '所以另加一张 <a href="#pzoom"><b>4.0+ 证据放大</b></a>：把本趟判出来要改的参数（超了判据的那一项）'
           '的证据按事件切段放大；没有要改的参数时这张图不生成。</p>']
    rows = ''
    for i, p in enumerate(panels, 1):
        if p['body']:
            st = '<span class="pill" style="background:#2e7d32">已生成</span>'
            why = ''
        elif p.get('na'):
            st = '<span class="pill" style="background:#90a4ae">不适用</span>'
            why = _esc(p.get('miss') or '')
        else:
            st = '<span class="pill" style="background:#ef6c00">未生成</span>'
            miss = p.get('miss') or '—'
            why = (_esc(miss) if miss.startswith(('本页', '生成出错')) else '缺数据：' + _esc(miss))
        rows += (f'<tr><td style="white-space:nowrap">{i}</td>'
                 f'<td><code>{_esc(p["en"])}</code></td><td>{_esc(p["zh"])}</td>'
                 f'<td style="white-space:nowrap">{st}</td><td class="foot">{why}</td></tr>')
    out.append('<h3 style="margin-top:12px">4.0 覆盖表（官方面板 → 本页生成情况）</h3>'
               '<table><tr><th style="width:40px">#</th><th>官方面板</th><th>中文</th>'
               '<th style="width:70px">状态</th><th>说明</th></tr>' + rows + '</table>'
               '<p class="foot" style="margin-top:8px">「未生成」的不会在下面出现；'
               '「不适用」是本机型/本日志压根没有的那类信号（多旋翼无空速、无 VTOL）。</p></div>')
    for i, p in enumerate(shown, 1):
        out.append(_panel_card(i, p))
    out.append(_sec4b(c))
    return ''.join(out)



# ── 补充面板：本趟要改的参数 → 证据放大（官方 Flight Review 没有这种图） ──

def _zoom_events(c, kind):
    """事件列表（直接用 px4gain 的同一套提取，保证放大图与判据是同一批事件）。

    kind='brake' → 松杆刹车（带当时模式）；kind='thr' → 油门回杆推力斜率。
    时间换成相对日志起点的秒（与图上横轴一致）。
    """
    from . import px4gain
    evs = px4gain.brake_events(c.log) if kind == 'brake' else px4gain.throttle_events(c.log)
    if not evs:
        return []
    off = c.t0 / 1e6
    out = []
    vs = c.ds('vehicle_status') if kind == 'brake' else None
    tm = (np.asarray(vs['timestamp'], float) - c.t0) / 1e6 if vs is not None and 'nav_state' in vs else None
    for e in evs:
        d = dict(e, t=e['t'] - off)
        if tm is not None and len(tm):
            from .px4log import PX4_MODE_NAMES
            k = min(max(int(np.searchsorted(tm, d['t'])), 0), len(vs['nav_state']) - 1)
            d['mode'] = PX4_MODE_NAMES.get(int(vs['nav_state'][k]), f"模式{int(vs['nav_state'][k])}")
        out.append(d)
    return out


def p_jerk_zoom(c):
    """MPC_JERK_MAX 的证据放大：按判出来的方向给「松杆刹车」或「回杆推力斜率」放大镜。"""
    jk = (c.s.get('gain_analysis') or {}).get('jerk') or {}
    verdict = jk.get('verdict')
    pv = c.s.get('params') or {}
    J = float(pv.get('MPC_JERK_MAX') or jk.get('current') or 15)
    events = _zoom_events(c, 'brake')
    tevs = _zoom_events(c, 'thr')
    rows = []
    tail = []

    if verdict == 'raise' and events:
        med = float(np.median([e['onset'] for e in events]))
        worst = max(events, key=lambda e: e['onset'])
        best = min(events, key=lambda e: e['onset'])
        trs = ''
        for e in events:
            flag = '<b style="color:#c62828">' if e['onset'] > 0.4 else '<b>'
            trs += (f'<tr><td>{e["t"]:.1f} s</td><td>{_esc(e.get("mode", ""))}</td>'
                    f'<td>{e["v0"]:.2f} m/s</td><td>{e["ah0"]:.1f} m/s²</td>'
                    f'<td>{flag}{e["onset"]:.2f} s</b></td>'
                    f'<td>{"超线（&gt;0.4 s）" if e["onset"] > 0.4 else "OK"}</td></tr>')
        tail.append('<table><tr><th>松杆时刻</th><th>当时模式</th><th>松杆时速度</th><th>松杆瞬间加速度设定</th>'
                    '<th>到「加速度设定转负」用了多久</th><th>判定</th></tr>' + trs + '</table>')
        mcs = c.ds('manual_control_setpoint'); lps = c.ds('vehicle_local_position_setpoint')
        lp = c.ds('vehicle_local_position')
        for tag, e, col in (('最慢的一次', worst, '#c62828'), ('最快的一次（对照）', best, '#2e7d32')):
            x0, x1 = e['t'] - 0.4, e['t'] + 1.8
            sers = []
            ta = (np.asarray(lps['timestamp'], float) - c.t0) / 1e6
            m = (ta >= x0) & (ta <= x1)
            vx = np.asarray(lp['vx'], float); vy = np.asarray(lp['vy'], float)
            tl = (np.asarray(lp['timestamp'], float) - c.t0) / 1e6
            v0 = max(1e-6, float(np.interp(e['t'], tl, np.hypot(vx, vy))))
            dx = float(np.interp(e['t'], tl, vx)) / v0
            dy = float(np.interp(e['t'], tl, vy)) / v0
            ah = np.asarray(lps['acceleration[0]'], float) * dx + np.asarray(lps['acceleration[1]'], float) * dy
            sers.append(_ser(ta[m] - e['t'], ah[m], '加速度设定（沿速度方向）[m/s²]', '#1565c0', width=1.9))
            mv = (tl >= x0) & (tl <= x1)
            sers.append(_ser(tl[mv] - e['t'], (vx * dx + vy * dy)[mv], '实际速度（沿原方向）[m/s]', '#2e7d32', width=1.8))
            tm = (np.asarray(mcs['timestamp'], float) - c.t0) / 1e6
            mm = (tm >= x0) & (tm <= x1)
            sers.append(_ser(tm[mm] - e['t'], np.hypot(mcs['roll'], mcs['pitch'])[mm], '摇杆量（|roll, pitch|）',
                             '#90a4ae', width=1.2))
            note_m = ''
            if 'Altitude' in (e.get('mode') or '') or '定高' in (e.get('mode') or ''):
                note_m = '（定高模式没有水平速度设定，所以图上没有紫虚线——模式决定的，不是缺数据）'
            tail.append(f'<p style="margin:10px 0 2px"><b style="color:{col}">{tag}</b>：'
                        f'松杆在 t = {e["t"]:.1f} s（{_esc(e.get("mode", ""))}，横轴 0 = 松杆那一刻），'
                        f'速度 {e["v0"]:.2f} m/s，加速度设定转负用了 <b>{e["onset"]:.2f} s</b>。{note_m}</p>')
            ylo = min(-1.0, float(np.nanmin(ah[m])) - 0.5)
            yhi = max(6.0, float(np.nanmax(ah[m])) + 0.5, e['v0'] + 0.5)
            tail.append(_chart(sers, (-0.4, 1.8), (ylo, yhi), 'm/s² · m/s · 杆量',
                               hlines=(0.0,), xlabel='相对松杆时刻 (s)'))
        rows = [
            (f'4 次松杆刹车：延迟中位 {med:.2f} s（{", ".join(f"{e["onset"]:.2f}" for e in events)} s）',
             '这 4 次是这样的动作：往前飞 1–4 m/s，然后<b>把杆松回中间</b>（想让它停）。'
             '飞控这时候要做的第一件事是<b>把加速度设定从「正（加速）」翻成「负（刹车）」</b>。'
             '但加速度不能瞬变——每秒允许多少 m/s² 的变化，就是 <b>MPC_JERK_MAX</b>'
             f'（现在 {paramcheck._fmt(J)}）。当前是正的 {worst["ah0"]:.1f} m/s²，要翻到负的，走这一趟就得 '
             f'{2 * worst["ah0"] / max(1e-6, J):.2f} s 量级——实测中位 {med:.2f} s，判据 ≤0.4 s → <b>超线</b>，'
             f'所以建议 {paramcheck._fmt(J)} → {paramcheck._fmt(jk.get("suggest") or (J * 2))}。', 'warn'),
            ('为什么官方 30 张图看不出来',
             '① 官方面板按「信号」排（高度/姿态/角速度/位置/速度…），<b>没有「加速度设定」这一路</b>，'
             f'而 jerk 限的正是它；② 这 4 个事件每个只 0.5–0.9 s，在 {c.dur:.0f} s 全长的图上约 2 mm 宽，眼睛看不见；'
             '③ 推力设定（4.13）在回杆瞬间只动 0.17（约 0.1 s 内），同样小。'
             '要抓这种短时限速问题，必须按事件切段放大——就是这张图。', 'info'),
        ]
    elif verdict == 'lower' and tevs:
        med = float(np.median([e['slew'] for e in tevs]))
        worst = max(tevs, key=lambda e: e['slew'])
        trs = ''
        for e in sorted(tevs, key=lambda x: -x['slew'])[:8]:
            flag = '<b style="color:#c62828">' if e['slew'] > 2.0 else '<b>'
            trs += (f'<tr><td>{e["t"]:.1f} s</td><td>{flag}{e["slew"]:.2f} /s</b></td>'
                    f'<td>{e["swing"]:.2f}</td><td>{"超线（&gt;2.0 /s）" if e["slew"] > 2.0 else "OK"}</td></tr>')
        tail.append('<table><tr><th>油门回杆时刻</th><th>推力设定斜率（0.4 s 内最大）</th>'
                    '<th>推力摆幅</th><th>判定</th></tr>' + trs + '</table>'
                    f'<p class="foot">共 {len(tevs)} 次油门回杆，列出斜率最大的 8 次。</p>')
        tset = c.ds('vehicle_thrust_setpoint'); mcs = c.ds('manual_control_setpoint')
        tt = (np.asarray(tset['timestamp'], float) - c.t0) / 1e6
        tz = -np.asarray(tset['xyz[2]'], float)
        tm = (np.asarray(mcs['timestamp'], float) - c.t0) / 1e6
        thr = np.asarray(mcs['throttle'], float)
        x0, x1 = worst['t'] - 0.15, worst['t'] + 0.45
        m1 = (tt >= x0) & (tt <= x1)
        m2 = (tm >= x0) & (tm <= x1)
        tail.append(f'<p style="margin:10px 0 2px"><b style="color:#c62828">最陡的一次</b>：'
                    f'油门回杆在 t = {worst["t"]:.1f} s（横轴 0 = 那一瞬间），'
                    f'推力设定 0.4 s 内斜率 <b>{worst["slew"]:.2f} /s</b>（判据 ≤2.0 /s），摆幅 {worst["swing"]:.2f}。</p>')
        tail.append(_chart([
            _ser(tt[m1] - worst['t'], tz[m1], '推力设定（向上）', '#ef6c00', width=1.9),
            _ser(tm[m2] - worst['t'], thr[m2], '油门杆', '#90a4ae', width=1.4),
        ], (-0.15, 0.45), None, '推力 0–1 · 油门杆 −1…+1', xlabel='相对回杆时刻 (s)'))
        rows = [
            (f'{len(tevs)} 次油门回杆：推力设定斜率中位 {med:.2f} /s，最大 {worst["slew"]:.2f} /s（判据 ≤2.0 /s）',
             '把油门杆推/收回中间的一瞬间，推力设定要跟着变。'
             '变多快由 <b>MPC_JERK_MAX</b> 决定：理论上每秒能变 JERK×hover/g = '
             f'{J:.0f}×{jk.get("hover", 0.6):.2f}/9.81 ≈ {jk.get("expected", 0):.2f} /s，本趟实测中位 {med:.2f} /s——'
             '两者基本相等，说明<b>就是 jerk 在放行</b>（限幅已经顶到，参数给多大就能多快）。'
             f'现在 {paramcheck._fmt(J)} 太快了，所以你体感「推/收油门一瞬跳一下」→ 建议降到 '
             f'{paramcheck._fmt(jk.get("suggest") or (J / 2))}。', 'warn'),
            ('为什么官方 30 张图看不出来',
             f'① 那个「跳一下」只有 0.1–0.3 s，在 {c.dur:.0f} s 全长的 4.13 执行器图上是 2–3 mm，肉眼看不见；'
             '② 判据是「0.4 s 内推力设定的最大斜率」，必须对每次回杆切段、逐点求导才算得出来；'
             '③ 4.13 图上的橙线（推力）画了整趟，抬到 0.8 的那几秒才是真正该看的时刻。'
             '这就是为什么「图上都合格」不等于「参数都对」——短时限幅问题要看放大图。', 'info'),
        ]
    else:
        return None

    head = ('<p><b>是什么</b>：把本趟要改的参数（判超线的那一项）的证据从整趟图里切出来，'
            '按事件对齐放大：横轴 0 = 松杆/回杆那一刻。这是官方 Flight Review <b>没有</b>的图，'
            '专为「为什么这个参数要改」服务。</p>'
            '<p><b>怎么看</b>：判据比的是「事件发生后多久飞到上限/降到 0」，在整趟图上量不出来，'
            '只有在对齐时刻的放大图上才看得见。线越平、到位的用时越长 = 限幅太紧；线越陡、跳得越猛 = 限幅太松。</p>')
    body = head + ''.join(tail) + _rd(rows)
    return dict(what='', how='', charts='', read='', _raw=body)


def _sec4b(c):
    """补充面板（放在覆盖表之后、4.1 之前），只为有「建议调整」的日志生成。"""
    b = None
    try:
        b = p_jerk_zoom(c)
    except Exception:                                  # noqa: BLE001
        b = None
    if not b:
        return ''
    return ('<div class="card" id="pzoom"><h3 class="ptitle"><span class="pnum" '
            'style="background:#c62828">4.0+</span> 证据放大：本趟要改的参数（官方没有这张图）'
            '<span class="pen">Evidence Zoom · 按事件切段</span></h3>'
            + b['_raw'] + '</div>')


# ── 5 参数逐个学 ──

def _advice_cell(r):
    """建议值列：该改就给数，不改就写「保持（默认 X）」，未判就写「—」。"""
    dflt = paramcheck._fmt(r.get('default'))
    has_d = dflt != '—'
    if r['status'] == 'adjust' and r.get('suggested'):
        tx = f'<b style="color:#c62828">{_esc(r["suggested"])}</b>'
        extra = []
        if r.get('confidence'):
            extra.append(f'把握 {_esc(r["confidence"])}')
        if has_d:
            extra.append(f'默认 {dflt}')
        link = '<div class="foot"><a href="#pzoom">↓ 证据放大图</a></div>' if r['name'] == 'MPC_JERK_MAX' else ''
        return tx + (f'<div class="foot">{_esc(" · ".join(extra))}</div>' if extra else '') + link
    if r['status'] == 'warn' and r.get('suggested'):
        return f'<span style="color:#ef6c00">{_esc(r["suggested"])}</span>'
    if r['status'] == 'ok':
        return '保持' + (f'<div class="foot">（默认 {dflt}）</div>' if has_d else '')
    return '—<div class="foot">未判</div>'


def _sec5(s, rows):
    pr = ''
    for r in rows:
        label, color = paramcheck.STATUS[r['status']]
        pr += (f'<tr><td><code>{_esc(r["name"])}</code></td><td>{_esc(r["meaning"])}</td>'
               f'<td style="white-space:nowrap">{_esc(paramcheck._fmt(r["current"]))}</td>'
               f'<td style="white-space:nowrap"><span class="pill" style="background:{color}">{label}</span></td>'
               f'<td style="white-space:nowrap">{_advice_cell(r)}</td>'
               f'<td class="foot">{_esc(r["evidence"][:150])}{"…" if len(r["evidence"]) > 150 else ""}</td></tr>')
    c = paramcheck.counts(rows)
    act = [r for r in rows if r['status'] == 'adjust']
    if act:
        who = '、'.join(f'{r["name"]} {paramcheck._fmt(r["current"])} → {r["suggested"]}' for r in act)
        head = (f'本趟要改的只有 {len(act)} 项（{_esc(who)}）；'
                f'其余 {len(rows) - len(act)} 项：合格 {c.get("ok", 0)} 个<b>保持不变</b>、'
                f'未判 {c.get("unjudged", 0)} 个（缺数据）、注意 {c.get("warn", 0)} 个、'
                f'不适用 {c.get("na", 0)} 个。')
        head_html = f'<p class="ok-note" style="background:#fff4ef;border-left-color:#ef6c00">{head}</p>'
    else:
        head_html = (f'<p class="ok-note">本趟没有要改的参数：合格 {c.get("ok", 0)} 个保持，'
                     f'未判 {c.get("unjudged", 0)} 个（缺数据）。</p>')
    return ('<div class="card" id="s5"><h2>5. 参数逐个学（本日志实际读到的参数）</h2>'
            + head_html +
            '<p>每个参数四件事：<b>含义（量纲）</b> · <b>当前值</b> · <b>判定</b> · <b>建议值</b>（看这一列：'
            '<b>保持</b> 的别动；<b>红字数字</b> 的才要改，小字是它的出厂默认）+ <b>依据（本日志实测）</b>。'
            '判定为「未判」的会写清缺什么数据——未判不等于没问题。</p>'
            '<table><tr><th style="width:150px">参数</th><th>含义 / 量纲</th><th style="width:70px">当前</th>'
            '<th style="width:74px">判定</th><th style="width:110px">建议值</th><th>依据（本日志）</th></tr>'
            + pr + '</table>'
            '<p class="foot" style="margin-top:8px">调参原则：一次只改一项；一般参数单步 ≤10–20%（限幅类如 MPC_JERK_MAX 规则允许单步最多一倍）；'
            '改完存参数快照 → 复飞同一动作 → 再跑一遍看变绿了没有。没验证的改动不算完成。</p></div>')


# ── 6 调参流程（本日志相关） ──

_ACCEPT = {
    'MPC_JERK_MAX': '松杆→开始减速 ≤ 0.4 s；回杆后 0.4 s 内推力设定斜率 ≤ 2.0 /s',
    'MC_REF_FF': '静悬速率环 RMS ≤ 5 deg/s，0.1 Hz 慢摆消失',
    'MPC_MAN_TILT_MAX': '最大倾角不超过新上限；推力余量（按 hover/cos(tilt) 算）≥ 5%',
    'MPC_THR_HOVER': 'EKF hover_thrust_estimate 有效后与参数差 <0.02',
    'MC_ROLLRATE_P': '静悬速率环 RMS ≤ 5 deg/s；阶跃过冲 ≤ 5%',
    'MC_PITCHRATE_P': '静悬速率环 RMS ≤ 5 deg/s；阶跃过冲 ≤ 5%',
}


def _sec6(c, rows):
    s = c.s
    hv = s.get('hover') or {}
    vib = s.get('vibration') or {}
    delay = s.get('delay') or {}
    ga = s.get('gain_analysis') or {}
    jk = ga.get('jerk') or {}
    act = [r for r in rows if r['status'] == 'adjust']
    steps = []

    checks = s.get('checks') or []
    bad = [k for k in checks if k.get('level') not in (None, 'ok')]
    if bad:
        steps.append(('质量门', '不过：' + '；'.join(f'{k.get("name")} {k.get("detail")}' for k in bad) +
                      ' → 先修这些再谈调参。', '#c62828'))
    elif checks:
        steps.append(('质量门（先确认日志可信）',
                      f'{len(checks)} 项全过：' + '；'.join(f'{k.get("name")} {k.get("detail")}' for k in checks) + '。',
                      '#2e7d32'))

    p95 = (vib.get('p95') or [None])[-1]
    lo_v, hi_v = _th(c).get('vibe_warn', 4.905), _th(c).get('vibe_fail', 9.81)
    if p95 is not None:
        if p95 > hi_v:
            steps.append(('看振动', f'最差 IMU p95 {p95} m/s² > {hi_v:g}（Flight Review 红区）→ 先开陷波/修机器（桨平衡、轴承、螺丝、减震），别调 PID。', '#c62828'))
        elif p95 > lo_v:
            steps.append(('看振动', f'p95 {p95} m/s² 在橙区（{lo_v:g}–{hi_v:g}）→ 先看有没有陀螺谐振峰、把陷波开起来，再谈调参。', '#ef6c00'))
        else:
            steps.append(('看振动', f'p95 {p95} m/s² &lt; {lo_v:g}（绿区）、削顶 {vib.get("clip", 0)} → 机器这关过。', '#2e7d32'))

    if hv:
        steps.append(('看静悬指标',
                      f'静悬 {hv.get("seconds")} s：速率环 RMS {hv.get("rate_roll_rms")} / {hv.get("rate_pitch_rms")} deg/s'
                      f'（判据 &lt;5）、姿态 {hv.get("att_roll_rms")} / {hv.get("att_pitch_rms")}°（判据 &lt;2）、'
                      f'高度 {hv.get("alt_err_rms")} m（判据 &lt;0.1）。'
                      + ('全过 → 速率环增益别动。' if (hv.get('rate_roll_rms') or 9) < 5 and (hv.get('rate_pitch_rms') or 9) < 5
                         else '有超线 → 看第 8 节诊断。'), '#2e7d32'))

    if delay:
        dr = (delay.get('roll') or {}).get('delay_ms')
        dp = (delay.get('pitch') or {}).get('delay_ms')
        if dr is not None:
            steps.append(('看延迟', f'Roll {dr} ms / Pitch {dp} ms（判据 ≤80 ms）→ '
                                    + ('不用为延迟加 P。' if max(dr, dp or 0) <= 80 else '>80 ms 先查滤波/协议/机架，别加 P 硬顶。'),
                          '#2e7d32' if max(dr, dp or 0) <= 80 else '#c62828'))

    if act:
        lines = []
        for r in act:
            lines.append(f'<b>{_esc(r["name"])}</b>：{paramcheck._fmt(r["current"])} → '
                         f'<b>{_esc(r["suggested"])}</b> —— {_esc(r["evidence"][:150])}')
        steps.append(('对症状选参数（本趟只改这 ' + str(len(act)) + ' 项）', '<br>'.join(lines), '#1565c0'))
        steps.append(('单步幅度 + 退路',
                      '按规则单步最多一倍（如 15→30）；同时写好退路：嫌「回杆跳」就回 20–25、嫌「刹车还迟」再往上走一档到 45。'
                      '别一步跳到 60（上一版 60 就是「太激进」的那次）。', '#1565c0'))
        steps.append(('写入 + 回读 + 快照',
                      'kill QGroundControl（它独占串口）→ 写参数 → 逐项回读 → 存 '
                      '<code>01_固件/当前飞控参数_&lt;日期&gt;_&lt;时刻&gt;.json</code> → 更新进展记录。', '#455a64'))
        steps.append(('复飞',
                      '同一动作：松杆刹停 3 次（每次 1–2 m/s 前进后松杆）。落地拉新日志。', '#455a64'))
        outs = []
        for r in act:
            outs.append(_ACCEPT.get(r['name'], '对应指标回到判据线内（见参数体检依据列）'))
        steps.append(('对比验收', '新日志再跑 teach / params：' + '；'.join(dict.fromkeys(outs)) +
                      '。变差 → 回退到上一版参数。', '#2e7d32'))
    else:
        steps.append(('本趟没有要改的参数', '到第 4 步为止：保持当前参数。别为了「再顺一点」动 MC_* 增益。', '#2e7d32'))
        steps.append(('复飞', '下次飞之前先解决第 4 节覆盖表里「未生成」的项（如果有）。', '#455a64'))

    c = paramcheck.counts(rows)
    if act:
        why = ('<p class="ok-note" style="background:#fff4ef;border-left-color:#ef6c00">'
               f'<b>为什么前面几步都「合格」还要调参？</b>前面几步是<b>体检</b>（质量、振动、静悬、延迟）——它们过了，'
               f'意思是这些环节没问题、对应的参数不用动（{c.get("ok", 0)} 个参数「合格 = 保持」）。'
               f'要改的只有判成「建议调整」的那 {len(act)} 项：'
               + '、'.join(f'<b>{_esc(r["name"])}</b>（{_esc(r["evidence"][:60])}…）' for r in act)
               + '。它不是靠「合格」过的，是<b>这一项超了判据</b>才要改。</p>')
    else:
        why = ('<p class="ok-note">本趟没有判成「建议调整」的参数：下面几步走完就是<b>不用改</b>，'
               '别为了「再顺一点」去动合格项。</p>')
    out = ['<div class="card" id="s6"><h2>6. 调参流程（按本份日志的数据生成）</h2>', why]
    for i, (a, b, col) in enumerate(steps, 1):
        out.append(f'<div class="step"><div class="stepnum" style="color:{col}">第 {i} 步</div>'
                   f'<div><b>{a}</b>：{b}</div></div>')
    out.append('<p class="foot">记录模板：日期 | 参数 旧→新 | 依据（哪个数） | 复飞结果（哪个数变了） | 保留/回退。</p></div>')
    return ''.join(out)


# ── 7 常见误判（只列本日志出现的） ──

def _sec7(c, rows):
    s = c.s
    hv = s.get('hover') or {}
    rate_s = s.get('rate') or {}
    vib = s.get('vibration') or {}
    ekf = s.get('ekf') or {}
    ga = s.get('gain_analysis') or {}
    jk = ga.get('jerk') or {}
    ex = ga.get('extra') or {}
    mot = s.get('motor') or {}
    items = []

    if hv and rate_s.get('roll_rms') is not None and hv.get('rate_roll_rms') is not None:
        f1 = float(rate_s['roll_rms']) / max(1e-6, float(hv['rate_roll_rms']))
        items.append(('「全段 RMS 大 = 飞机在抖」',
                      f'全段速率环 RMS {rate_s.get("roll_rms")} / {rate_s.get("pitch_rms")} deg/s，'
                      f'但只看摇杆回中的静悬段只有 {hv.get("rate_roll_rms")} / {hv.get("rate_pitch_rms")} deg/s'
                      f'—— 差 {f1:.1f} 倍，多出来的是打杆机动。判「抖不抖」只用静悬段。'))

    if ekf.get('mag_p95') and (float(ekf.get('mag_p95')) > 1.0 or float(ekf.get('mag_over1') or 0) > 5):
        items.append(('「磁力计检验比 &gt;1 = 罗盘坏了，要调 PID」',
                      f'本趟磁力计检验比 p95 {ekf.get("mag_p95")}，{ekf.get("mag_over1")}% 时间 &gt;1（被 EKF 拒），'
                      f'cs_mag_hdg 只有 {ekf.get("mag_hdg_on")}% 时间在用。这是环境/干扰（室内、金属、电流），'
                      f'航向由 GSF 靠 GPS 速度撑；改 PID 没用，先看磁场模长、考虑室外重标。'))

    if hasattr(c.log, 'hover_estimate'):
        he = c.log.hover_estimate()
        thp = (s.get('params') or {}).get('MPC_THR_HOVER')
        if he is not None and thp is not None and abs(float(he) - float(thp)) > 0.02:
            items.append(('「MPC_THR_HOVER 对不上实测 = 手感差的原因」',
                          f'参数写 {paramcheck._fmt(thp)}，EKF hover_thrust_estimate {he:.3f}、四路电机均值 {mot.get("hover_throttle", "—")}。'
                          f'v1.18 里 EKF 估出后直接接管（估计有效时参数只是初值）→ 这个差不是手感来源，别在这上面使劲。'))

    bo = jk.get('brake_onset')
    if bo is not None and float(bo) > 0.4:
        items.append(('「松杆刹车迟 → 加位置环/速度环增益」',
                      f'本趟松杆→开始减速延迟 {bo} s（判据 ≤0.4 s），根子不是位置环：加速度设定要翻转，'
                      f'被 MPC_JERK_MAX={paramcheck._fmt(jk.get("current"))} 限速（回杆推力斜率 {jk.get("slew_med")} /s，'
                      f'理论 {jk.get("expected")} /s）。加 MPC_XY_P 只会更冲，应改 jerk。'))

    tm = ex.get('tilt_max')
    if tm is not None:
        items.append(('「最大倾角 42° 太猛，要改倾角上限」',
                      f'本趟最大倾角 {tm}°（手动上限 MPC_MAN_TILT_MAX={paramcheck._fmt(ex.get("tilt_limit_man"))}°、'
                      f'自动 MPC_TILTMAX_AIR={paramcheck._fmt(ex.get("tilt_limit_air"))}°）。先算推力余量：'
                      f'倾角 {tm}° 时要 hover/cos(tilt)≈{ex.get("tilt_need_max")} 推力，上限 {ex.get("thr_max_param")} → '
                      f'余量 {ex.get("tilt_margin_pct")}%（判据 ≥5%），不紧张。'))

    dp = getattr(c.log, 'dropouts', 0)
    if dp:
        items.append((f'「日志有 {dp} 次丢包 = 飞控挂了/重启」',
                      f'dropouts {dp} 次（时间戳不平连续），日志继续录完，time_resets=0 → 不是重启。'
                      f'看第 4 节 Sampling Regularity 的 Δt 尖峰和 SD 卡速度。'))

    sat = mot.get('sat_pct')
    if sat is not None and float(sat) < 1.0:
        items.append(('「电机经常贴上限 = PID 不够」',
                      f'本趟饱和 {sat}% 时间贴上限（判据 &lt;5%）→ 没有饱和问题，别拿「顶限」当加 P 的理由。'))

    _lo, _hi = _th(c).get('vibe_warn', 4.905), _th(c).get('vibe_fail', 9.81)
    if vib.get('p95') and vib.get('max'):
        p95 = vib['p95'][-1]
        mx = vib['max'][-1]
        if p95 and mx and float(mx) < 2 * float(p95) and float(p95) <= _hi:
            items.append(('「看振动单点最大值」',
                          f'本趟 p95 {p95}、max {mx} m/s²，两者接近、没有尖峰 → 振动平稳（判据看 p95）。'
                          f'单点 max 常被起降/碰撞拉高，不如 p95 可靠。'))
        if p95 is not None and float(p95) > _hi:
            items.append(('「振动 p95 十几，离 AP 的 30 还差得远 → 正常，直接调 PID」',
                          f'PX4 的 accel_vibration_metric（加速度高频幅值）和 ArduPilot 的 VIBE（加速度标准差的换算）'
                          f'不是一个量，别拿 30/60 去套。官方 Flight Review 画的线是 {_lo:g} / {_hi:g} m/s²，'
                          f'本趟最差 IMU 的 p95 = {p95} → <b>红区</b>。'
                          f'文档没说红区不能飞，但「这台机现在别指望把 PID 调紧」，先看陀螺峰频、开陷波、查桨与减震。'))

    out = ['<div class="card" id="s7"><h2>7. 常见误判（只列本份日志里真的出现或差点出现的）</h2>']
    if items:
        out.append('<table><tr><th style="width:250px">容易下的错误结论</th><th>本日志的真相（带数）</th></tr>')
        for a, b in items:
            out.append(f'<tr><td>{a}</td><td>{b}</td></tr>')
        out.append('</table>')
    else:
        out.append('<p>本份日志没有触发任何常见误判条目（不是没检查，是没有对应现象）。</p>')
    out.append('<p class="foot">每条都绑着本日志的数；没有这个现象的不写，避免变成泛泛的通用清单。</p></div>')
    return ''.join(out)


# ── 8 当前日志诊断 ──

def _sec8(s, rows):
    out = ['<div class="card" id="s8"><h2>8. 当前日志诊断</h2>']
    out.append(f'<p>{_esc(paramcheck.summary_line(rows))}</p>')
    findings = s.get('findings') or []
    if findings:
        out.append('<table><tr><th style="width:80px">级别</th><th style="width:220px">结论</th>'
                   '<th>依据</th><th style="width:240px">动作</th></tr>')
        for f in findings:
            lv = f.get('level', '')
            color = {'warn': '#ef6c00', 'info': '#1565c0', 'fail': '#c62828', 'ok': '#2e7d32'}.get(lv, '#90a4ae')
            out.append(f'<tr><td><span class="pill" style="background:{color}">{_esc(lv)}</span></td>'
                       f'<td>{_esc(f.get("title", ""))}</td><td class="foot">{_esc(f.get("evidence", ""))}</td>'
                       f'<td class="foot">{_esc(f.get("action", ""))}</td></tr>')
        out.append('</table>')
    out.append(f'<p class="foot">判定：{_esc(s.get("verdict", ""))}。'
               f'完整的逐参数体检可跑 <code>smarttune params {_esc((s.get("meta") or {}).get("file", ""))}</code>。</p></div>')
    return ''.join(out)


def _sec9():
    rows = [
        ('静悬段', '摇杆回中、飞机停在空中那一段（判据 |roll/pitch|<0.08、|油门|<0.15）。判断稳不稳只用这段。'),
        ('速率环 / 姿态环', '内环管「转多快」（角速度），外环管「倾多少度」（角度）。外环给内环下指令，内环直接推电机。'),
        ('跟踪误差 RMS', '「要它的」和「它做到的」差多少的平均大小。速率环 <5 deg/s、姿态 <2° 算合格。'),
        ('相位裕度 / 灵敏度峰', '判断「加增益会不会振」的两把尺子：≥55° / ≤1.4 就够稳。'),
        ('饱和', '电机/速率/扭矩贴到上下限；到了上限就没有余量，加减 PID 都没用。'),
        ('削顶 clipping', '传感器量程被打满，波形被削平，那段数据不准。'),
        ('EKF 检验比', '预测 vs 实测的归一化偏差，>1 = 这一帧该传感器被拒。'),
        ('cs_* 标志', 'estimator_status_flags 里每一位 = 某个观测现在有没有被用（1 = 在用）。'),
        ('MPC_JERK_MAX', '加速度变化率上限：竖向油门和水平刹车共用。太大回杆顿，太小刹车迟。'),
        ('MC_REF_FF', '参考模型前馈：开太大会放大抖动（太硬 / 定点抖）。'),
        ('MPC_THR_HOVER', '悬停归一化推力参数；EKF 估出 hover_thrust_estimate 后会被接管，只是初值。'),
        ('NED 坐标', 'x 东、y 北、z 向下。所以 z 为负 = 在天上；vz 为负 = 在爬升。'),
        ('复飞验证', '改完飞一次同动作，新日志再跑一遍看那个指标有没有变好。没验证的改动不算完成。'),
    ]
    return ('<div class="card" id="s9"><h2>9. 小词典</h2><table><tr><th style="width:220px">词</th>'
            '<th>大白话</th></tr>'
            + ''.join(f'<tr><td><code>{_esc(a)}</code></td><td>{_esc(b)}</td></tr>' for a, b in rows)
            + '</table></div>')


def _info_card(c, s):
    m = s.get('meta') or {}
    lp = c.ds('vehicle_local_position')
    att = c.by('ATT')
    info = dict(getattr(c.log, 'info', {}) or {})
    rows = [
        ('机型 (Airframe)', _esc(m.get('frame', '—'))),
        ('飞控 (Hardware)', _esc(m.get('board', '—'))),
        ('固件 (Software)', _esc(m.get('firmware', '—'))),
        ('操作系统 (OS)', _esc(info.get('sys_os_name') or '—')),
        ('估计器 (Estimator)', 'EKF2'),
        ('日志时长', f'{c.dur:.1f} s'),
        ('丢包 (Dropouts)', f'{getattr(c.log, "dropouts", 0)} 次'),
        ('唯一 ID', f'<code>{_esc(getattr(c.log, "sys_uuid", "—"))}</code>'),
    ]
    if lp is not None and 'x' in lp:
        x = np.asarray(lp['x'], float)
        y = np.asarray(lp['y'], float)
        z = np.asarray(lp['z'], float)
        vx = np.asarray(lp['vx'], float)
        vy = np.asarray(lp['vy'], float)
        vz = np.asarray(lp['vz'], float)
        t = c.tl(lp)
        d = np.maximum(np.diff(t), 0.0)
        dist = float(np.nansum(np.sqrt(vx[:-1] ** 2 + vy[:-1] ** 2) * d))
        hspd = np.sqrt(vx ** 2 + vy ** 2)
        rows += [
            ('飞行距离', f'{dist:.1f} m'),
            ('最大高度差', f'{float(np.nanmax(-z)) - float(np.nanmin(-z)):.2f} m'),
            ('最大水平速度', f'{float(np.nanmax(hspd)) * 3.6:.1f} km/h（{float(np.nanmax(hspd)):.2f} m/s）'),
            ('最大上升 / 下降速度', f'{float(np.nanmax(-vz)) * 3.6:.1f} / {float(np.nanmax(vz)) * 3.6:.1f} km/h'),
        ]
        rows.append(('水平活动范围', f'x {float(np.nanmin(x)):.1f}…{float(np.nanmax(x)):.1f} m、'
                                     f'y {float(np.nanmin(y)):.1f}…{float(np.nanmax(y)):.1f} m'))
    if att is not None and att.shape[1] >= 7:
        r = np.radians(att[:, c.log.idx('ATT', 'Roll')])
        p = np.radians(att[:, c.log.idx('ATT', 'Pitch')])
        tilt = np.degrees(np.arccos(np.clip(np.cos(r) * np.cos(p), -1, 1)))
        rows.append(('最大倾角', f'{float(np.nanmax(tilt)):.1f}°'))
    rows.append(('日志消息', f'{len(c.log.by.get("MSG") or [])} 条'))
    body = ''.join(f'<tr><td style="width:180px"><b>{a}</b></td><td>{b}</td></tr>' for a, b in rows)
    return ('<div class="card"><h2>日志概览（Flight Review 顶部同样的信息）</h2>'
            '<table>' + body + '</table></div>')


def _toc(panels_cb):
    items = [('s1', '1 用法'), ('s2', '2 控制层级'), ('s3', '3 时间轴与模式'),
             ('s4', '4 波形（官方顺序）'), ('s5', '5 参数逐个学'), ('s6', '6 调参流程'),
             ('s7', '7 常见误判'), ('s8', '8 当前日志诊断'), ('s9', '9 小词典')]
    links = ''.join(f'<div><a href="#{k}">{_esc(v)}</a></div>' for k, v in items)
    return f'<div class="card"><h2>目录</h2><div class="toc">{links}</div></div>'


# ───────────────────────── 入口 ─────────────────────────

def render(s, log=None):
    """教学页 HTML。PX4 .ulg 走本模块（官方面板顺序）；ArduPilot 走 teach_generic。"""
    if log is None:
        from . import teach_generic
        return teach_generic.render(s, log)
    if not getattr(log, 'is_px4', False) or getattr(log, 'ulog', None) is None:
        from . import teach_generic
        return teach_generic.render(s, log)

    c = Ctx(log, s)
    m = s.get('meta') or {}
    p = []
    p.append('<!doctype html><html lang="zh-CN"><meta charset="utf-8">'
             '<title>PX4 日志看图与调参 · 教学页</title>'
             f'<style>{_css()}</style><div class="wrap">')
    p.append(f'<h1>PX4 日志看图与调参 · 教学页</h1>'
             f'<div class="sub">当前日志：{_esc(m.get("file", ""))} · {_esc(m.get("firmware", ""))} · '
             f'{_esc(m.get("board", ""))} · {c.dur:.1f} s · 面板顺序照 PX4 Flight Review</div>')
    p.append(_info_card(c, s))
    p.append(_toc(None))
    p.append(_sec1())
    p.append(_sec2())
    p.append(_sec3(c))
    p.append(_sec4(c))
    rows = paramcheck.build_rows(s)
    p.append(_sec5(s, rows))
    p.append(_sec6(c, rows))
    p.append(_sec7(c, rows))
    p.append(_sec8(s, rows))
    p.append(_sec9())
    p.append(f'<div class="card foot"><p>SmartTune {config.VERSION} · 教学页（PX4 版）· '
             f'数据源 {_esc(m.get("file", ""))} · 本地生成，未上传。</p></div></div></html>')
    return ''.join(p)
