"""把 collect() 的结果渲染成单文件 HTML"""
import datetime

import numpy as np

from . import config
from . import svgplot
from . import paramcheck


METRIC_INFO = {
    'vibe_p95': ('振动 p95（m/s²）',
                 'ArduPilot：VIBE 的 95 分位数，<30 正常、30–60 偏高、>60 严重。'
                 'PX4：accel_vibration_metric（加速度高频幅值，标量）里最差那颗 IMU 的 95 分位数，'
                 '官方 Flight Review 画的是绿 <4.905、橙 4.905–9.81、红 >9.81 m/s²。两个量单位不同，不能混用。'),
    'vibe_clip': ('削顶次数', '加速度计饱和的次数。一次落地冲击就能顶得很高，所以要看"有削顶的采样点占比"。'),
    'rate_roll_rms': ('横滚跟随误差（deg/s）', '实际横滚角速率和期望值的均方根差，越小越好；大于 5 要留意。'),
    'motor_spread': ('电机输出极差（μs）', '悬停段各电机输出的最大差值，越大说明某个电机或桨更吃力。'),
    'vmin': ('最低电压（V）', '整段飞行里的最低电压，掉得快说明电池老化、内阻大，或者负载过大。'),
}


def _d_term_line(s):
    d = s.get('d_term')
    if not d:
        return ''
    corr = d.get('corr_vibe')
    if corr is None:
        extra = ''
    elif corr >= 0.3:
        extra = f'，与振动相关性 {corr}（偏高，说明 D 正在把振动往电机里送）'
    else:
        extra = f'，与振动相关性 {corr}'
    return (f'<p style="margin:8px 0 0;font-size:13px;color:#37474f">'
            f'D 项在 P/I/D 输出里占 {d["d_share"] * 100:.0f}%{extra}；'
            f'飞控自己的限幅系数最低 {d.get("dmod_min")}（1.0 表示一直没被限过）。</p>')


def _coh_block(s):
    c = s.get('coherence')
    if not c:
        return ''
    return (f'<p style="margin:12px 0 0;font-size:13.5px;color:#37474f">'
            f'这个 {c["peak_hz"]} Hz 的峰，指令与实际的相干度是 {c["coherence"]}——{_esc(c["verdict"])}。</p>')


def _dec(x, y, n=1100):
    if len(x) <= n:
        return list(x), list(y)
    step = int(np.ceil(len(x) / n))
    return list(x[::step]), list(y[::step])


def _esc(s):
    return str(s).replace('&', '&amp;').replace('<', '&lt;').replace('>', '&gt;')


def _meaning(name):
    info = config.PX4_PARAM_INFO.get(name) or config.PARAM_INFO.get(name) or ''
    if not info:
        return '（暂无大白话说明）'
    return info.split('。')[0] + '。'


DETAIL_CSS = """
details.card>summary{cursor:pointer;font-size:15px;font-weight:600;color:#37474f}
details.card[open]>summary{margin-bottom:10px}
tr.desc td{color:#78909c;font-size:12.5px;padding-top:0}
"""

CSS = """
:root{--ok:%(ok)s;--warn:%(warn)s;--fail:%(fail)s;--info:%(info)s;--ink:#1f2933;--mute:#6b7785;--line:#e3e8ee}
*{box-sizing:border-box}
body{margin:0;background:#f5f7fa;color:var(--ink);font:15px/1.65 -apple-system,"Segoe UI","Noto Sans CJK SC","Microsoft YaHei",sans-serif}
.wrap{max-width:960px;margin:0 auto;padding:28px 20px 60px}
.card{background:#fff;border:1px solid var(--line);border-radius:12px;padding:20px 22px;margin:0 0 18px}
h1{font-size:22px;margin:0 0 4px}
.sub{color:var(--mute);font-size:13px}
.meta{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:12px 18px;margin-top:16px}
.meta div{font-size:13px;color:var(--mute)}
.meta b{display:block;color:var(--ink);font-size:15px;font-weight:600}
.verdict{font-size:17px;font-weight:700;margin:14px 0 2px}
.pill{display:inline-block;font-size:12px;padding:1px 8px;border-radius:999px;color:#fff}
h2{font-size:16px;margin:0 0 12px;padding-left:10px;border-left:4px solid #3949ab}
table{width:100%%;border-collapse:collapse;font-size:13.5px}
th,td{text-align:left;padding:7px 8px;border-bottom:1px solid var(--line);vertical-align:top}
th{color:var(--mute);font-weight:600;background:#fafbfc}
.legend{margin-top:6px;font-size:12px;color:var(--mute)}
.lg{margin-right:14px}.lg i{display:inline-block;width:12px;height:3px;vertical-align:middle;margin-right:6px;border-radius:2px}
.find{padding:12px 14px;background:#fff;border-radius:8px;margin-bottom:10px;border:1px solid var(--line);border-left-width:4px;border-left-color:var(--fail)}
.find.warn{border-left-color:var(--warn)}.find.info{border-left-color:var(--info)}.find.major{border-left-color:var(--fail)}
.find h3{font-size:14.5px;margin:0 0 4px}
.find p{margin:3px 0;font-size:13.5px;color:#37474f}
.find .k{color:var(--mute)}
code{background:#eceff1;padding:1px 6px;border-radius:4px;font-size:12.5px;font-weight:700;color:#263238}
tr.need{background:#fff1f1}
tr.need td{border-bottom-color:#f3d6d6}
tr.need code{background:#ffd4d4;color:#b71c1c}
tr.warnp{background:#fffaf0}
tr.warnp code{background:#ffe6bf;color:#8d5000}
.ev-note{display:block;color:#78909c;font-size:12.5px;margin:1px 0 8px 0;line-height:1.55}
.foot{color:var(--mute);font-size:12.5px}
ul{margin:6px 0 0 18px;padding:0}li{margin:2px 0;font-size:13.5px}
""" % dict(ok=config.COLOR['ok'], warn=config.COLOR['warn'], fail=config.COLOR['fail'], info=config.COLOR['info']) + DETAIL_CSS


def render(data):
    s = data['summary']
    ch = data['charts']
    m = s['meta']
    html = [f'''<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<title>SmartTune · {_esc(m['file'])}</title>
<style>{CSS}</style>
<div class="wrap">
<div class="card">
  <h1>参数体检报告</h1>
  <div class="sub">{_esc(m['file'])} · SmartTune {config.VERSION} · 生成于 {datetime.datetime.now().strftime('%Y-%m-%d %H:%M')}</div>
  <div class="meta">
    <div>固件<b>{_esc(m['firmware'])}</b></div>
    <div>飞控<b>{_esc(m['board'])}</b></div>
    <div>机型<b>{_esc(m['frame'])}</b></div>
    <div>日志时长<b>{m['duration']:.0f} s</b></div>
    <div>日志起点<b>上电后 {m['boot_offset']:.0f} s</b></div>
    <div>IMU 记录率<b>{m['imu_hz']:.0f} Hz</b></div>
    <div>机体<b>{_esc((s.get('airframe') or {}).get('name', '—'))}</b></div>
    <div>第几次<b>第 {(s.get('airframe') or {}).get('index', 1)} 次分析</b></div>
  </div>
  <div class="verdict"><span class="pill" style="background:{config.COLOR['fail'] if s['verdict'].startswith('不建议') else config.COLOR['ok']}">{_esc(s['verdict'])}</span></div>
</div>''']
    rows_pc = paramcheck.build_rows(s)
    html.append(f'''<div class="card"><h2>参数体检总览</h2>
    <p style="margin:2px 0 6px">{_esc(paramcheck.summary_line(rows_pc))}</p>
    <p class="foot">逐参数明细见下面的分组表：含义（量纲/默认）| 当前 | 判定 | 依据（本日志实测）| 建议。
    判定为「未判」的参数会在依据里写清缺什么数据——未判不等于没问题。</p></div>''')
    html.append(paramcheck.render_html(s, rows_pc))

    h = s.get('history')
    if h:
        head = _esc(h.get('summary', '')) or _esc(h.get('verdict', ''))
        verdict = _esc(h.get('verdict', ''))
        vcolor = {'有改善': '#2e7d32', '变差了': '#c62828'}.get(h.get('verdict'), '#37474f')
        mrows = ''
        for c in h.get('metric_changes', []):
            pct = f'{c["pct"]:+.1f}%' if c.get('pct') is not None else ''
            tag = '' if c.get('better') is None else ('改善' if c['better'] else '变差')
            label = METRIC_INFO.get(c['name'], (c['name'], ''))[0]
            mrows += (f'<tr><td>{_esc(label)}</td><td>{c["old"]}</td><td>{c["new"]}</td>'
                      f'<td>{pct}</td><td>{tag}</td></tr>')
        prows = ''
        for c in h.get('param_changes', []):
            pct = f'{c["pct"]:+.0f}%' if c.get('pct') is not None else ''
            prows += (f'<tr><td><code>{_esc(c["name"])}</code></td><td>{c["old"]:g}</td>'
                      f'<td>{c["new"]:g}</td><td>{pct}</td><td>{_esc(c.get("tag", ""))}</td></tr>')
        npar = len(h.get('param_changes', []))
        warns = ''.join(f'<li>{_esc(w)}</li>' for w in h.get('warnings', []))
        details = ''
        if prows:
            details = (f'<details><summary>改了哪 {npar} 项参数</summary>'
                       f'<table><tr><th>参数</th><th>上次</th><th>这次</th><th>变化</th><th>判定</th></tr>'
                       f'{prows}</table></details>')
        html.append(f'''<div class="card"><h2>和上一次相比</h2>
        <p style="margin:0 0 6px;font-size:16px;font-weight:600;color:{vcolor}">{verdict}：{head}</p>
        <p class="foot" style="margin:0 0 10px">上次：{_esc(h.get('prev_ts'))} · {_esc(h.get('prev_file'))}</p>
        <table><tr><th>项目</th><th>上次</th><th>这次</th><th>变化</th><th>判定</th></tr>{mrows}</table>
        {details}
        {('<ul style="margin-top:10px">' + warns + '</ul>') if warns else ''}
        <p class="foot" style="margin-top:10px">参数改动是从两份日志的参数快照里比出来的，不用手填。
        只在飞过、且两份日志都导出的情况下才有对比；改了参数但没飞，或者改了又改回来，日志里不会留痕迹。</p></div>''')

    html.append('<div class="card"><h2>发现与结论</h2>')
    for f in s['findings']:
        lv = f['level'] if f['level'] in ('warn', 'info') else 'major'
        html.append(f'''<div class="find {lv}"><h3>{_esc(f['title'])}</h3>
        <p><span class="k">依据：</span>{_esc(f['evidence'])}</p>
        <p><span class="k">动作：</span>{_esc(f['action'])}</p></div>''')
    html.append('</div>')

    if s.get('suggestions'):
        def _is_hold(g):
            sv = g.get('suggested')
            return isinstance(sv, str) and ('保持' in sv or '暂不改' in sv)
        def _is_skip(g):
            sv = g.get('suggested')
            return isinstance(sv, str) and '暂不改' in sv
        act_s = [g for g in s['suggestions'] if not _is_hold(g)]
        hold_s = [g for g in s['suggestions'] if _is_hold(g) and not _is_skip(g)]
        skip_s = [g for g in s['suggestions'] if _is_skip(g)]
        rows = ''
        for g in act_s:
            cur = g['current'] if isinstance(g['current'], str) else f'{g["current"]:g}'
            newv = g['suggested'] if isinstance(g['suggested'], str) else f'{g["suggested"]:g}'
            rows += (f'<tr><td><code>{_esc(g["param"])}</code></td><td>{_esc(_meaning(g["param"]))}</td>'
                     f'<td>{_esc(cur)}</td><td><b>{_esc(newv)}</b></td>'
                     f'<td>{_esc(g["reason"])}</td><td>{_esc(g["confidence"])}</td></tr>')
        if not act_s:
            rows = ('<tr><td colspan="6" style="color:#2e7d32"><b>本趟没有要改的参数</b>'
                    '（下面列出的是「保持」或「暂不改」）</td></tr>')
        hold_html = ''
        if hold_s:
            hold_txt = '、'.join(
                f'<code>{_esc(g["param"])}</code> '
                + _esc(g['current'] if isinstance(g['current'], str) else f'{g["current"]:g}')
                for g in hold_s)
            hold_html = ('<p class="foot" style="margin-top:8px">另外 ' + str(len(hold_s))
                         + ' 项判定合格、<b>保持不变</b>：' + hold_txt + '</p>')
        if skip_s:
            skip_rows = ''.join(f'<li><code>{_esc(g["param"])}</code>：{_esc(g.get("reason", ""))}</li>'
                                for g in skip_s)
            hold_html += ('<p class="foot" style="margin-top:8px">另有 ' + str(len(skip_s))
                          + ' 项因硬门槛<b>暂不改</b>（不是「合格」）：</p>'
                          + '<ul class="foot" style="margin:4px 0 0 18px">' + skip_rows + '</ul>')
        html.append(f'''<div class="card"><h2>建议参数（单步）</h2>
        <table><tr><th>参数</th><th>含义</th><th>当前</th><th>建议</th><th>依据</th><th>把握</th></tr>{rows}</table>{hold_html}
        <p class="foot" style="margin-top:10px">规则按日志算出来的单步建议，不是标准答案。一次只改一项，改完复飞验证；
        标「暂不改」的先别碰。同目录下有一个同名 <code>.param</code> 文件，可以直接导入 Mission Planner / QGC，不用手抄。</p></div>''')

    html.append('<div class="card"><h2>数据质量门</h2>'
                '<table><tr><th style="width:150px">检查项</th><th style="width:70px">结论</th><th>说明</th></tr>')
    for c in s['checks']:
        html.append(f'<tr><td>{_esc(c["name"])}</td><td><span class="pill" style="background:{config.COLOR[c["level"]]}">{config.LABEL[c["level"]]}</span></td>'
                    f'<td>{_esc(c["detail"])}</td></tr>')
    html.append('</table></div>')

    hv = s.get('hover')
    if hv:
        def _cell(k, fmt):
            v = hv.get(k)
            return '—' if v is None else fmt.format(v)
        html.append(f'''<div class="card"><h2>静悬段指标</h2>
        <table><tr><th>时段</th><th>速率环 RMS 横滚 / 俯仰</th><th>姿态跟踪 横滚 / 俯仰</th><th>高度跟踪</th></tr>
        <tr><td>{hv.get("seconds")} s（姿态 &lt;10°、摇杆回中 ±0.1、|角速度指令| &lt;15 °/s）</td>
        <td>{_cell("rate_roll_rms", "{:.2f}")} / {_cell("rate_pitch_rms", "{:.2f}")} deg/s</td>
        <td>{_cell("att_roll_rms", "{:.2f}")} / {_cell("att_pitch_rms", "{:.2f}")}°</td>
        <td>{_cell("alt_err_rms", "{:.3f}")} m</td></tr></table>
        <p class="foot" style="margin-top:8px">判据：速率环 RMS &lt; 5 deg/s、姿态跟踪 &lt; 2°、高度误差 &lt; 0.1 m；
        三项都过 = 静悬不需要动速率环增益。只有“静悬”这一段的数（姿态 &lt;10°、摇杆回中 ±0.1、角速度指令 &lt;15 °/s；高度误差另用速度 &lt;0.1 m/s 的采样），<b>不是整段</b>——整段会被打杆机动拉高。</p></div>''')

    ga = s.get('gain_analysis')
    if ga:
        axes = ga.get('axes') or {}
        if axes or ga.get('gate_fail'):
            rows = ''
            for ax, lab in (('roll', '横滚'), ('pitch', '俯仰')):
                v = axes.get(ax)
                if not v:
                    continue
                cur, des = v.get('cur') or {}, v.get('design') or {}
                verdict = {'hold': '保持（现值达标）', 'suggest': '建议调整（见上表）',
                           'infeasible': '找不到可行增益，先查延迟/滤波/机架'}.get(v.get('verdict'), v.get('skip', '—'))
                rows += (f'<tr><td>{lab}</td><td>K={v.get("K"):.0f} rad/s²·unit，τ={v.get("tau_ms"):.0f} ms，'
                         f'R²={v.get("r2"):.3f}，两窗 K 差 {v.get("k_spread")}%</td>'
                         f'<td>{cur.get("pm")}° / {cur.get("smax")} / {cur.get("over")}% / {cur.get("t90_ms")} ms</td>'
                         f'<td>{des.get("P")} / {des.get("D")}（PM {des.get("pm")}°，过冲 {des.get("over")}%）</td>'
                         f'<td>{verdict}</td></tr>')
            gate = ''
            if ga.get('gate_fail'):
                gate = ('<p style="margin:8px 0 0;font-size:13px;color:#c62828">结构性门槛没过，本轮不给增益数值：'
                        + _esc('；'.join(ga['gate_fail'])) + '</p>')
            if ga.get('soft'):
                gate += ('<p style="margin:8px 0 0;font-size:13px;color:#ef6c00">静悬指标超线（正是要治的症状）：'
                         + _esc('；'.join(ga['soft'])) + '；仍按下面的辨识给单步候选，把握降一档</p>')
            jk = ga.get('jerk') or {}
            jrow = ''
            if jk and jk.get('slew_med'):
                vd = {'lower': '偏高（回杆跳），建议降', 'raise': '偏低（刹车迟），建议升',
                      'ok': '合适'}.get(jk.get('verdict'), '—')
                jrow = (f'<tr><td>MPC_JERK_MAX</td>'
                        f'<td>回杆推力斜率中位 {jk["slew_med"]} /s（p95 {jk["slew_p95"]}，{jk["n"]} 次），'
                        f'理论 jerk×hover/g = {jk["expected"]} /s（hover={jk["hover"]}，{_esc(jk.get("hover_src", ""))}）</td>'
                        f'<td>松杆→开始减速 {jk["brake_onset"] if jk.get("brake_onset") is not None else "—"} s'
                        f'（判据 ≤0.4 s）</td><td>判据：推力斜率 ≤2 /s</td><td>{vd}</td></tr>')
            html.append(f'''<details class="card"><summary>速率环增益校核（技术版：辨识模型 → 算增益 → 校核）</summary>
            <table><tr><th>轴</th><th>辨识（闭环仿真拟合）</th><th>现值：PM / Smax / 阶跃过冲 / t90</th>
            <th>模型最优：P / D</th><th>结论</th></tr>{rows}{jrow}</table>
            {gate}
            <p class="foot" style="margin-top:10px">辨识：把日志里的速率指令喂回「PX4 速率环控制律 + 被控对象 K/(s(1+τs))」
            闭环仿真，拟合 K、τ（最多 3 段独立窗口，跳过电机饱和段，K 极差 &gt;25% 判不稳定不出数值）。设计：在相位裕度 ≥55°、
            灵敏度峰 ≤1.4、阶跃超调 ≤5% 三条约束下取 ITAE 最小的 P/I/D（D 项滤波取 IMU_DGYRO_CUTOFF），
            单步最多走 10%。第三方校核：有 autotune 记录时比 kc，差 &gt;30% 不出数值。
            MPC_JERK_MAX 一行：油门回杆 0.4 s 窗内推力设定的最大变化率 vs 理论值 jerk×hover/g（实测接近理论 = 是 jerk 限幅在放行），
            以及松杆后水平加速度设定由正转负的延迟（jerk 压住加速度翻转的时长）。
            模型只代表本日志辨识出的那一段工况，改完必须复飞用同样动作对比。</p></details>''')

    if ch.get('vibe'):
        v = ch['vibe']
        x, zz = _dec(v['t'], v['z']); _, zx = _dec(v['t'], v['x']); _, zy = _dec(v['t'], v['y'])
        if s.get('flavor') == 'px4':
            _inst = (s.get('vibration') or {}).get('inst', 0)
            _top = float(np.nanmax(zz)) if len(zz) else 0.0
            _hi = max(4 * data['thresholds']['vibe_fail'], _top * 1.15)
            chart = svgplot.line_chart([
                dict(label=f'accel_vibration_metric（最差 IMU{_inst}）', x=x, y=zz, color='#c62828', width=1.5),
            ], title='加速度计振动指标（PX4 vehicle_imu_status，1 Hz 采样，三颗 IMU 里最差那颗）', ylabel='m/s²',
                hlines=(data['thresholds']['vibe_warn'], data['thresholds']['vibe_fail']), ylim=(0, _hi))
        else:
            chart = svgplot.line_chart([
                dict(label='VibeZ', x=x, y=zz, color='#c62828', width=1.5),
                dict(label='VibeY', x=x, y=zy, color='#2e7d32', width=1.0),
                dict(label='VibeX', x=x, y=zx, color='#1565c0', width=1.0),
            ], title='振动幅值（IMU0，10 Hz 采样）', ylabel='m/s²',
                hlines=(data['thresholds']['vibe_warn'], data['thresholds']['vibe_fail']), ylim=(0, 120))
        rows = ''.join(f'<tr><td>{w["t0"]:.0f}–{w["t1"]:.0f} s</td><td>{w["z_p95"]:.1f}</td>'
                       f'<td>{w["z_max"]:.1f}</td><td>{w["clip"]}</td></tr>' for w in s['vibration']['worst_windows'])
        html.append(f'''<div class="card"><h2>振动</h2>{chart}
        <table style="margin-top:14px"><tr><th>时间窗</th><th>Zp95 (m/s²)</th><th>Zmax</th><th>削顶次数</th></tr>{rows}</table>
        <p class="foot" style="margin-top:10px">阈值参考：p95 &lt; {data['thresholds']['vibe_warn']:.0f} 正常，
        {data['thresholds']['vibe_warn']:.0f}–{data['thresholds']['vibe_fail']:.0f} 偏高，&gt; {data['thresholds']['vibe_fail']:.0f} 严重；
        出现削顶说明加速度计已经饱和，该时段数据不可用于分析。</p></div>''')

    if ch.get('rate'):
        r = ch['rate']
        t = np.asarray(r['t']); sel = t < t[-1] - 3
        x, y1 = _dec(t[sel], np.clip(r['rdes'][sel], -60, 60))
        _, y2 = _dec(t[sel], np.clip(r['r'][sel], -60, 60))
        chart = svgplot.line_chart([
            dict(label='Roll 期望速率', x=x, y=y1, color='#90a4ae', width=1.2, dash='stroke-dasharray="5 3"'),
            dict(label='Roll 实际速率', x=x, y=y2, color='#1565c0', width=1.4),
        ], title='横滚速率跟随（deg/s）', ylabel='deg/s', ylim=(-60, 60))
        fs = r['fs']
        n = int(20 * fs)
        if len(t) > n + 10:
            best = max(range(0, len(t) - n, max(1, int(fs // 2))),
                       key=lambda i: float(np.std(r['rdes'][i:i + n])))
            zt = [float(v) for v in t[best:best + n]]
            zoom = svgplot.line_chart([
                dict(label='期望速率', x=zt, y=[float(v) for v in np.clip(r['rdes'][best:best + n], -80, 80)],
                     color='#90a4ae', width=1.4, dash='stroke-dasharray="5 3"'),
                dict(label='实际速率', x=zt, y=[float(v) for v in np.clip(r['r'][best:best + n], -80, 80)],
                     color='#1565c0', width=1.6),
            ], w=900, h=240, title=f'放大：{zt[0]:.0f}–{zt[-1]:.0f} s（机动量最大的一段）', ylabel='deg/s', ylim=(-80, 80))
            chart += zoom
        rt = s['rate']
        html.append(f'''<div class="card"><h2>速率环跟随</h2>{chart}
        <table style="margin-top:14px"><tr><th>指标</th><th>Roll</th><th>Pitch</th><th>参考</th></tr>
        <tr><td>跟随误差 RMS</td><td>{rt['roll_rms']:.2f} deg/s</td><td>{rt['pitch_rms']:.2f} deg/s</td><td>越小越好，&gt;5 需关注</td></tr>
        <tr><td>跟随增益（&gt;15 deg/s 样本）</td><td>{"×%.2f" % rt["roll_gain"] if rt.get("roll_gain") else "—"}</td>
        <td>{"×%.2f" % rt["pitch_gain"] if rt.get("pitch_gain") else "—"}</td><td>接近 1 跟随好，明显 &lt;1 说明滞后或饱和</td></tr></table>
        <p class="foot" style="margin-top:10px">注意：曲线按 {rt['fs']:.0f} Hz 记录，只能看 5 Hz 以下的刚体行为；
        5 Hz 以上的内容会混叠成假峰，电机谐振得靠 IMU 原始数据看。</p>
        {_d_term_line(s)}</div>''')

    dl = s.get('delay') or {}
    dl_rows = [(k, v) for k, v in dl.items() if v.get('usable')]
    if dl_rows:
        def _fltt_cell(v):
            if not v.get('fltt_hz'):
                return '—（无 FLTT）'
            return f'{v["fltt_ms"]:.0f} ms（FLTT {v["fltt_hz"]:.0f} Hz）'
        rows = ''.join(
            f'<tr><td>{"横滚" if k == "roll" else "俯仰"}</td><td>{v["delay_ms"]:.0f} ms</td>'
            f'<td>{v["lag_2hz"]:.1f}°</td><td>{v["coherence"]}</td>'
            f'<td>{_fltt_cell(v)}</td>'
            f'<td>{v["residual_ms"]:.0f} ms</td></tr>' for k, v in dl_rows)
        html.append(f'''<div class="card"><h2>环路延迟</h2>
        <table><tr><th>轴</th><th>等效延迟</th><th>2 Hz 相位滞后</th><th>相干度</th><th>其中滤波</th><th>其余</th></tr>{rows}</table>
        <p style="margin:12px 0 0;font-size:13.5px;color:#37474f">
        延迟是靠"实际速率比指令慢多少度"反推的：相位随频率近似线性增长，斜率就是延迟。
        经验参考：40 ms 以内正常，40–80 ms 一般，超过 80 ms 会让 P 很难加上去（阈值需按机型校准）。
        "其余"包括采样、电调与电机响应、机体惯性——这些没有模型拆不开。</p>
        <p class="foot" style="margin-top:8px">方法限制：速率消息只有 {s.get('rate', {}).get('fs', 10):.0f} Hz，
        只能看 0.5–3 Hz 这一段，高频的相位和延迟测不到。</p></div>''')

    if s.get('step') and s.get('step').get('segments'):
        ch = data['charts'] or {}
        rt = ch.get('rate') or {}
        t = np.asarray(rt.get('t'), dtype=float) if rt.get('t') is not None else np.array([], dtype=float)
        fs = float(rt.get('fs') or 10.0)
        if len(t) >= 2:
            _rd = rt.get('rdes')
            rdes = np.asarray(_rd, dtype=float) if _rd is not None else np.zeros(len(t), dtype=float)
            _r = rt.get('r')
            rval = np.asarray(_r, dtype=float) if _r is not None else np.zeros(len(t), dtype=float)
            segs = s['step']['segments']
            main = max(segs, key=lambda x: abs(x.get('amp') or 0.0))
            axis = main.get('axis', 'roll')
            i0 = int(round(float(main.get('t', 0.0)) * fs))
            pre = int(fs * 0.8); post = int(fs * 2.6)
            lo = max(0, i0 - pre); hi = min(len(t), i0 + post)
            if hi - lo >= 2:
                tseg = t[lo:hi]
                d_before = float(np.median(rdes[lo:i0]))
                amp = float(main.get('amp') or 0.0)
                des_seg = np.full_like(tseg, d_before)
                des_seg[i0 - lo:] = d_before + amp
                act_seg = np.clip(rval[lo:hi], -120, 120)
                up = float(np.abs(act_seg).max())
                ylim = (-max(60.0, up * 1.2), max(60.0, up * 1.2))
                chart = svgplot.line_chart([
                    dict(label='命令速率', x=tseg, y=des_seg, color='#90a4ae', width=1.5,
                         dash='stroke-dasharray="4 2"'),
                    dict(label='实际速率', x=tseg, y=act_seg, color='#1565c0', width=1.8),
                ], w=900, h=240, title=f"{axis} 阶跃响应波形", xlabel="时间 (s)", ylabel="deg/s",
                    ylim=ylim)
                rows = ''
                for seg in segs:
                    rise = seg.get('rise')
                    rise_s = '测不准' if rise is None else f'{rise:.2f} s'
                    rows += '<tr>' \
                        f'<td>{seg["axis"]}</td><td>{seg["t"]:.1f}</td>' \
                        f'<td>{seg["amp"]:.1f}</td><td>{rise_s}</td>' \
                        f'<td>{seg["overshoot"]:.1f}%</td><td>{seg["settle"]:.2f} s</td>' \
                        f'<td>{seg["steady_err"]:.1f}%</td></tr>'
                html.append(f'''<div class="card"><h2>阶跃响应</h2>
                <p>命令速率（灰线，跳变处即阶跃起点）与实际速率（蓝线）对照，右侧为关键段放大。</p>
                {chart}
                <table style="margin-top:10px"><tr><th>轴</th><th>起始 (s)</th><th>幅度 (deg/s)</th>
                <th>上升 (s)</th><th>超调</th><th>调节 (s)</th><th>稳态偏差</th></tr>{rows}</table>
                <p class="foot">上升时间短于 0.2 s 的一律标"测不准"（10 Hz 采样）；超调>10% 关注阀门/升降机/机动方式；
                调节时间越长，积分越可能该加。</p></div>''')

    if ch.get('psd') is not None and len(ch['psd']['f']) > 4:
        f = ch['psd']['f']; ps = ch['psd']['p']
        keep = f > 0.25
        fx, fy = f[keep], ps[keep]
        top = []
        for i in np.argsort(fy)[::-1]:
            if all(abs(fx[i] - fx[j]) > 0.35 for j in top):
                top.append(i)
            if len(top) >= 3:
                break
        coh = s.get('coherence') or {}
        def _judge(freq):
            if coh and abs(freq - coh.get('peak_hz', -9)) < 0.12 and coh.get('coherence', 0) >= 0.8:
                return '指令驱动，不是自激'
            return '基频/刚体摆动' if freq < 1.5 else '可疑振荡'
        rows = ''.join(f'<tr><td>{fx[i]:.2f} Hz</td><td>{fy[i]:.1f}</td>'
                       f'<td>{_judge(float(fx[i]))}</td></tr>' for i in top)
        chart = svgplot.line_chart([dict(label='Roll 速率功率谱', x=[float(v) for v in fx], y=[float(v) for v in fy],
                                         color='#3949ab', width=1.6)],
                                   w=900, h=240, title='Roll 速率的低频功率谱（0.25–5 Hz）',
                                   xlabel='频率 (Hz)', ylabel='PSD', ylim=(0, float(fy.max()) * 1.1))
        html.append(f'''<div class="card"><h2>低频振荡</h2>{chart}
        <table style="margin-top:12px"><tr><th>主要峰</th><th>功率</th><th>判读</th></tr>{rows}</table>
        {_coh_block(s)}
        <p class="foot" style="margin-top:10px">这是刚体晃动，不是电机谐振。真正的振动频谱需要 IMU 以 ≥400 Hz 记录
        （本日志 {m['imu_hz']:.0f} Hz）。</p></div>''')

    if s.get('imu_consistency') or s.get('ekf'):
        rows = ''
        for c in (s.get('imu_consistency') or []):
            rows += (f'<tr><td>{_esc(c["pair"])} 陀螺差</td><td>RMS {c["rms"]} deg/s</td>'
                     f'<td>最大 {c["max"]} deg/s</td><td>{"" if c["ok"] else "偏大，查减震/安装"}</td></tr>')
        e = s.get('ekf') or {}
        if e and e.get('kind') == 'px4_test_ratio':
            for k, lab, note in (('vel', 'GPS 速度检验比 p95', 'GPS 速度观测是否被接受'),
                                 ('pos', 'GPS 位置检验比 p95', 'GPS 位置观测是否被接受'),
                                 ('mag', '磁力计检验比 p95', '罗盘是否被接受'),
                                 ('hgt', '气压高度检验比 p95', '气压是否被接受')):
                if f'{k}_p95' in e:
                    rows += (f'<tr><td>{lab}</td><td>{e[f"{k}_p95"]}</td>'
                             f'<td>超过 1 的时间占比 {e.get(f"{k}_over1")}%</td><td>{note}</td></tr>')
        elif e:
            rows += f'<tr><td>速度新息 p95</td><td>{e.get("vel_innov_p95")} σ</td><td>超过 1σ 时间占比 {e.get("vel_innov_over1")}%</td><td>GPS/速度可信度</td></tr>'
            rows += f'<tr><td>磁力计新息 p95</td><td>{e.get("mag_innov_p95")} σ</td><td>超过 1σ 时间占比 {e.get("mag_innov_over1")}%</td><td>罗盘可信度</td></tr>'
            rows += f'<tr><td>姿态误差 errRP p95</td><td>{e.get("errRP_p95")}</td><td>最大 {e.get("errRP_max")}</td><td>日志原值</td></tr>'
        html.append(f'''<div class="card"><h2>传感器与解算健康</h2>
        <table><tr><th>指标</th><th>数值</th><th>补充</th><th>含义</th></tr>{rows}</table>
        <p style="margin:12px 0 0;font-size:13.5px;color:#37474f">{_esc((s.get("ekf") or {}).get("verdict", ""))}</p>
        <p class="foot" style="margin-top:4px">{("检验比 = 新息² / 新息方差，PX4 的闸门是 1：超过 1 表示该观测被拒绝；要看的是持续时间占比，偶尔超一下是正常的。" if e.get("kind") == "px4_test_ratio" else "新息是\"预测与实测的偏差\"，以标准差为单位；持续超过 1σ 才说明有问题。")}</p></div>''')

    if s.get('power') and s.get('motor'):
        b = s['power']; mo = s['motor']
        extra = ''
        bh = s.get('battery_health') or {}
        if bh.get('rint_mohm'):
            extra += (f'<tr><td>电池内阻（粗估）</td><td>{bh["rint_mohm"]} mΩ</td>'
                      f'<td>由 {bh["steps"]} 次电流阶跃算出</td></tr>')
        mb = s.get('motor_balance') or {}
        if mb and mb.get('spread') is not None:
            extra += (f'<tr><td>{mb["count"]} 路输出极差</td><td>{mb["spread"]:.0f} μs</td>'
                      f'<td>最偏的是 {mb["worst"]} 号电机（{mb["dev"][mb["worst"] - 1]:+.1f}%）'
                      f'｜{"正常" if mb["healthy"] else "偏大，检查桨和电机"}'
                      f'{("；" + mb["note"]) if mb.get("note") else ""}</td></tr>')
        elif mb:
            extra += (f'<tr><td>{mb["count"]} 路输出</td><td>—</td><td>{_esc(mb.get("note", ""))}</td></tr>')
        html.append(f'''<div class="card"><h2>电源与动力</h2>
        <table><tr><th>电压</th><th>电流（最大 / 平均）</th><th>消耗</th><th>电机贴上限时间</th><th>悬停段最大输出中位数</th></tr>
        <tr><td>{b['v0']:.1f} → {b['v1']:.1f} V</td><td>{b['imax']:.1f} / {b['imean']:.1f} A</td>
        <td>{b['mah']:.0f} mAh</td><td>{mo['sat_pct']:.1f}%</td>
        <td>{mo['median_pwm']:.0f} μs{('（悬停油门约 ' + ('%.2f' % mo['hover_throttle']) + '）') if mo.get('hover_throttle') else ''}</td></tr>{extra}</table>
        <p class="foot" style="margin-top:8px">悬停油门是用 PWM 反推的：已扣除 MOT_SPIN_MIN/MAX，未计 MOT_THST_EXPO，
        误差约 ±5%。真要精确，改完让飞控在悬停时自己学。</p></div>''')

    items = ''.join(
        f'<li><code>{e["t"]:.1f}s</code> [{e["kind"]}] {_esc(e["text"])}'
        + (f'<span class="ev-note">{_esc(e["note"])}</span>' if e.get('note') else '')
        + '</li>' for e in s['events'])
    html.append(f'''<details class="card"><summary>关键事件（技术版：模式切换 / 解锁 / 飞控消息）</summary>
    <p class="foot">时间 [类型] 内容，下面灰色小字是这个事件的解释。MSG 是飞控打印的提示，ERR 是内部错误记录，
    MODE 是飞行模式切换。</p>
    <ul>{items}</ul></details>''')

    if s.get('flavor') == 'px4':
        html.append('''<div class="card"><h2>下一步采集清单</h2>
        <ul>
          <li><b>同一架次做 3 组同幅度横滚阶跃</b>（每次 2–3 s，定点/定高模式），这是唯一能量出超调和调节时间的办法</li>
          <li>要看高频振动频谱：开 <code>SDLOG_PROFILE</code> 的高率 IMU 位，或看 <code>sensor_gyro_fft</code></li>
          <li>悬停 60 s 以上再落，<code>hover_thrust_estimate</code> 与静悬指标才准</li>
          <li>把桨径、桨数、全重、电池节数填进元数据，结论才有依据</li>
        </ul></div>''')
    else:
        html.append('''<div class="card"><h2>下一步采集清单</h2>
        <ul>
          <li><b>同一架次做 3 组同幅度横滚阶跃</b>（每次 2–3 s，自稳/定高模式），这是唯一能量出超调和调整时间的办法</li>
          <li>设置 <code>INS_LOG_BAT_MASK=1</code>（三轴）、<code>INS_LOG_BAT_CNT=1024</code>，复飞 60 s 稳定悬停</li>
          <li>或 <code>LOG_BITMASK</code> 加 bit0（快速记录），让 IMU 以 400 Hz 落盘</li>
          <li>把桨径、桨数、全重、电池节数填进元数据，建议才有依据</li>
        </ul></div>''')

    html.append(f'''<div class="card foot">
    <p>SmartTune {config.VERSION} · 本地生成，数据未上传。
    统计区间：全程剔除末尾 {(data['summary'].get('provenance') or {}).get('trim_end', 0)} s，速率环 {data['summary'].get('provenance', {}).get('samples', 0)} 个采样点；
    阈值：振动 {data['thresholds']['vibe_warn']:.2f}/{data['thresholds']['vibe_fail']:.2f} m/s²、IMU ≥ {data['thresholds']['imu_min_hz']:.0f} Hz、D/P ≤ {data['thresholds']['d_over_p']}。方法：Welch PSD（Hanning 窗，50% 重叠）；{'振动统计取三颗 IMU 里最差那颗' if s.get('flavor') == 'px4' else '振动统计取 IMU0'}；
    {('参数默认值取自 PX4 参数定义（~/px4）。' if s.get('flavor') == 'px4' else '参数默认值取自 ArduCopter 4.6。')}报告只陈述日志里能看到的证据，不替代人工判断。</p>
    </div></div></html>''')
    return ''.join(html)
