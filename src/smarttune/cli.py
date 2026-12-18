"""SmartTune 命令行入口"""
import argparse
import math
import glob
import json
import os
import sys

import numpy as np

from . import analyze, api, config, history, paramcheck, pmdocs, report, teach, verify

BOLD, DIM, OFF = '\033[1m', '\033[2m', '\033[0m'


def _c(on, s):
    return f'{BOLD}{s}{OFF}' if on else s


def _default_out(path):
    base = os.path.splitext(os.path.basename(path))[0]
    return os.path.join('smarttune-out', base + '.html')


def _thresholds(args):
    th = {}
    if getattr(args, 'vibe_warn', None) is not None:
        th['vibe_warn'] = args.vibe_warn
    if getattr(args, 'vibe_fail', None) is not None:
        th['vibe_fail'] = args.vibe_fail
    if getattr(args, 'imu_min_hz', None) is not None:
        th['imu_min_hz'] = args.imu_min_hz
    return th


def _write(path, text):
    """写文本文件（自动建目录）。"""
    d = os.path.dirname(os.path.abspath(path))
    if d:
        os.makedirs(d, exist_ok=True)
    with open(path, 'w', encoding='utf-8') as f:
        f.write(text)


def _load(args):
    if not os.path.exists(args.log):
        sys.exit(f'找不到文件: {args.log}')
    try:
        log = analyze.open_log(args.log)
    except ValueError as e:
        sys.exit(str(e))
    if not log.raw:
        sys.exit(f'没能从 {args.log} 里解析出任何记录：ArduPilot 的 .bin 或 PX4 的 .ulg 都能读')
    return log



def cmd_params(args):
    """参数体检：以参数为主维度，逐参数 判定 + 依据 + 建议。"""
    log = _load(args)
    res = api.analyze_file(log.path, aircraft=getattr(args, 'aircraft', None),
                           use_history=False, trim_end=getattr(args, 'trim_end', 5.0),
                           thresh=_thresholds(args))
    s = res['summary']
    rows = paramcheck.build_rows(s)
    if args.json:
        with open(args.json, 'w', encoding='utf-8') as f:
            json.dump({'params': rows, 'summary': s}, f, ensure_ascii=False, indent=2, default=str)
    print(f'{_c(args.color, "SmartTune")} {config.VERSION} · 参数体检 · {s["meta"]["file"]}')
    print(paramcheck.text_table(s, rows))
    if args.out:
        _write(args.out, res['html'])
        print(f'  报告   {os.path.abspath(args.out)}')
    return 0


def cmd_teach(args):
    """系统化教学页（结合当前日志数据）。"""
    log = _load(args)
    s = analyze.collect(log, trim_end=getattr(args, 'trim_end', 5.0), thresh=_thresholds(args))['summary']
    html = teach.render(s, log)
    out = args.out or os.path.join('smarttune-out', 'teach_' + os.path.splitext(os.path.basename(args.log))[0] + '.html')
    _write(out, html)
    print(f'{_c(args.color, "SmartTune")} {config.VERSION} · 教学页 · {s["meta"]["file"]}')
    print(f'  报告   {os.path.abspath(out)}')
    print('  内容   1 用法 / 2 控制层级 / 3 时间轴模式 / 4 波形(按 Flight Review 官方面板顺序，'
          '只用本日志有数据的) / 5 参数逐个 / 6 调参流程(本日志相关) / 7 常见误判(本日志出现过的) /'
          ' 8 当前日志诊断 / 9 小词典')
    return 0


def cmd_analyze(args):
    log = _load(args)
    res = api.analyze_file(log.path, aircraft=args.aircraft or os.environ.get('SMARTTUNE_AIRCRAFT'),
                           use_history=not args.no_history, trim_end=args.trim_end,
                           window=args.window, thresh=_thresholds(args))
    data = {'summary': res['summary']}
    out = args.out or _default_out(args.log)
    _write(out, res['html'])
    param_path = os.path.splitext(out)[0] + '.param'
    _write(param_path, res['param'])
    if args.json:
        with open(args.json, 'w', encoding='utf-8') as f:
            json.dump(data['summary'], f, ensure_ascii=False, indent=2)
    s = data['summary']
    print(f'{_c(args.color, "SmartTune")} {config.VERSION}')
    print(f'  文件   {s["meta"]["file"]}')
    print(f'  判定   {s["verdict"]}')
    for f in s['findings']:
        print(f'  - [{f["level"]}] {f["title"]}')
    print(f'  报告   {os.path.abspath(out)}')
    print(f'  参数   {os.path.abspath(param_path)}（可直接导入 Mission Planner）')
    if args.json:
        print(f'  JSON   {os.path.abspath(args.json)}')
    return 0 if not any(f['level'] == 'fail' for f in s['findings']) else 2


def cmd_summary(args):
    log = _load(args)
    s = analyze.collect(log, trim_end=args.trim_end, thresh=_thresholds(args))['summary']
    if args.json:
        print(json.dumps(s, ensure_ascii=False, indent=2))
        return 0
    m = s['meta']
    print(f'{_c(args.color, "SmartTune")} {config.VERSION}  ·  {m["file"]}')
    print(f'  固件 {m["firmware"]}{"（PX4 ULog 适配层）" if s.get("flavor") == "px4" else ""}'
          f'   飞控 {m["board"]}   机型 {m["frame"]}')
    print(f'  时长 {m["duration"]:.0f} s（上电后 {m["boot_offset"]:.0f} s 起）   IMU {m["imu_hz"]:.0f} Hz   '
          f'{m["records"]} 条记录 / {m["message_types"]} 种消息')
    print(f'  判定 {_c(args.color, s["verdict"])}')
    try:
        rows = paramcheck.build_rows(s)
        print('\n参数体检  ' + paramcheck.summary_line(rows))
        act = [r for r in rows if r['status'] == 'adjust']
        for r in act:
            print(f'  → {r["name"]}: {paramcheck._fmt(r["current"])} → {r["suggested"]}'
                  f'   {r["meaning"][:50]}')
    except Exception:                                   # noqa: BLE001
        pass
    print('\n质量门')
    for c in s['checks']:
        print(f'  [{c["level"]:4s}] {c["name"]:10s} {c["detail"]}')
    if s['vibration']:
        v = s['vibration']
        if s.get('flavor') == 'px4':
            print(f'\n振动   p95 {v["p95"][2]:.1f} m/s²（最差 IMU{v.get("inst", 0)}；各 IMU '
                  + '/'.join(f'{x["p95"]:.1f}' for x in (v.get('by_imu') or {}).values())
                  + f'）   max {v["max"][2]:.1f}   削顶 {v["clip"]}')
        else:
            print(f'\n振动   p95 {v["p95"][0]:.1f}/{v["p95"][1]:.1f}/{v["p95"][2]:.1f} m/s²   '
                  f'max {v["max"][0]:.0f}/{v["max"][1]:.0f}/{v["max"][2]:.0f}   削顶 {v["clip"]}')
    if s['rate']:
        r = s['rate']
        print(f'速率环 RMS Roll {r["roll_rms"]:.2f} / Pitch {r["pitch_rms"]:.2f} deg/s（{r["fs"]:.0f} Hz，全段）')
    hv = s.get('hover')
    if hv:
        print(f'静悬段  {hv["seconds"]} s：速率环 RMS Roll {hv["rate_roll_rms"]:.2f} / Pitch {hv["rate_pitch_rms"]:.2f} deg/s'
              f'，姿态跟踪 {hv.get("att_roll_rms", 0):.2f}/{hv.get("att_pitch_rms", 0):.2f}°'
              + (f'，高度跟踪 {hv["alt_err_rms"]:.3f} m' if hv.get('alt_err_rms') is not None else ''))
    ga = s.get('gain_analysis')
    if ga:
        ex = ga.get('extra') or {}
        if ex.get('tilt_max') is not None:
            print(f'倾角   最大 {ex.get("tilt_max")}°（手动上限 {ex.get("tilt_limit_man")}° / 自动 {ex.get("tilt_limit_air")}°）；'
                  f'所需推力 {ex.get("tilt_need_max")}，上限余量 {ex.get("tilt_margin_pct")}%'
                  + (f'；偏航滞后 {ex.get("yaw_lag_ms"):.0f} ms，跟随误差 {ex.get("yaw_err_rms")} deg/s' if ex.get('yaw_lag_ms') is not None else ''))
        jk = ga.get('jerk') or {}
        if jk.get('slew_med') is not None:
            jr = jk.get('verdict')
            jv = ({'lower': '偏高（回杆跳）→ 可选：降 MPC_JERK_MAX（不是首要问题）',
                   'raise': '偏低（刹车迟）→ 建议升 MPC_JERK_MAX', 'ok': '合适'}.get(jr, '—')
                  if jk.get('optional') else
                  {'lower': '偏高（回杆跳）→ 建议降 MPC_JERK_MAX',
                   'raise': '偏低（刹车迟）→ 建议升 MPC_JERK_MAX', 'ok': '合适'}.get(jr, '—'))
            print(f'JERK 校核  回杆推力斜率中位 {jk["slew_med"]:.2f} /s（理论 {jk["expected"]:.2f} /s，n={jk["n"]}）'
                  + (f'，松杆→减速 {jk["brake_onset"]:.2f} s' if jk.get('brake_onset') is not None else '')
                  + f' → {jv}')
        if ga.get('gate_fail'):
            print('增益校核  门槛未过（不动增益）：' + '；'.join(ga['gate_fail']))
        if ga.get('soft'):
            print('增益校核  静悬指标超线（仍给一步建议）：' + '；'.join(ga['soft']))
        for ax, lab in (('roll', 'Roll'), ('pitch', 'Pitch')):
            v = (ga.get('axes') or {}).get(ax)
            if not v:
                continue
            if not v.get('cur'):
                print(f'  {lab:5s} ' + str(v.get('skip') or v.get('error') or '—'))
                continue
            c, d = v['cur'], v.get('design') or {}
            vd = {'hold': '保持', 'suggest': '建议调整', 'infeasible': '无可行增益'}.get(v.get('verdict'), v.get('skip', '—'))
            print(f'  {lab:5s} K={v["K"]:.0f} τ={v["tau_ms"]:.0f} ms R²={v["r2"]:.2f} '
                  f'K差{v["k_spread"]:.0f}% | 现值 PM {c["pm"]:.0f}° Smax {c["smax"]:.2f} 过冲 {c["over"]:.1f}% '
                  f't90 {c["t90_ms"]:.0f} ms | 模型最优 P={d.get("P")} D={d.get("D")} → {vd}')
    if s.get('delay'):
        d = s['delay']
        parts = [f'{"Roll" if k == "roll" else "Pitch"} {v["delay_ms"]:.0f} ms'
                 for k, v in d.items() if v.get('usable')]
        if parts:
            print('延迟   ' + ' / '.join(parts) + '（等效，0.5–3 Hz 估计）')
    if s.get('step'):
        st = s['step']
        if st['segments']:
            print(f'阶跃   {len(st["segments"])} 段，平均超调 {st.get("avg_overshoot")}%'
                  f'，最大 {st.get("max_overshoot")}%')
        else:
            print('阶跃   没有可用阶跃段')
    if s['power']:
        b = s['power']
        print(f'电源   {b["v0"]:.1f} → {b["v1"]:.1f} V   {b["mah"]:.0f} mAh   峰值电流 {b["imax"]:.1f} A')
    if s.get('suggestions'):
        print('\n建议修改的参数')
        for g in s['suggestions']:
            cur = g['current'] if isinstance(g['current'], str) else f'{g["current"]:g}'
            newv = g['suggested'] if isinstance(g['suggested'], str) else f'{g["suggested"]:g}'
            print(f'  {g["param"]:22s} {cur:>10s} → {newv:<10s} [{g["confidence"]}] {g["reason"]}')
    print('\n结论')
    for i, f in enumerate(s['findings'], 1):
        print(f'  {i}. [{f["level"]}] {f["title"]}')
        print(f'     依据: {f["evidence"]}')
        print(f'     动作: {f["action"]}')
    return 0 if not any(f['level'] == 'fail' for f in s['findings']) else 2


def cmd_airframe(args):
    if args.list:
        data = history.load(args.history)
        rows = history.list_airframes(data)
        if args.json:
            print(json.dumps(rows, ensure_ascii=False, indent=1))
            return 0
        if not rows:
            print('还没有任何机体记录。先跑一次 analyze。')
            return 0
        print(f'{"机体":32s} {"记录数":>4s}  最近一次')
        for r in rows:
            print(f'{r["name"]:32s} {r["flights"]:>4d}  {r["last"]}')
        return 0
    if not args.log:
        sys.exit('用法：smarttune airframe <日志> --rename 名字  或  smarttune airframe --list')
    log = analyze.Log(args.log)
    data = history.load(args.history)
    fp = history.fingerprint_from_log(log)
    if args.rename:
        history.rename(data, fp, args.rename, log)
        history.save(data, args.history)
        print(f'已改名：{args.rename}')
        return 0
    info = history.airframe_info(data, fp, log)
    print(f'机体：{info["name"]}（{info["flights"]} 条记录）')
    return 0


def cmd_pmdocs(args):
    if args.update:
        try:
            path = pmdocs.download(args.vehicle, args.track)
        except RuntimeError as e:
            sys.exit(str(e))
        docs = pmdocs.parse(path)
        print(f'已更新：{path}')
        print(f'  版本：{pmdocs.version_of(path) or "未知"}')
        print(f'  参数：{len(docs)} 个')
        return 0
    docs, ver = pmdocs.load(args.vehicle, args.track)
    if not docs:
        print(f'还没有缓存。先跑：smarttune pmdocs --update --vehicle {args.vehicle} --track {args.track}')
        return 1
    if args.param:
        name = args.param.split(':')[-1]
        v = docs.get(name)
        if not v:
            print(f'元数据里没有 {name}')
            return 1
        print(f'{name}')
        print(f'  默认值: {v["default"]}')
        print(f'  量程:   {v["rmin"]} – {v["rmax"]}' if v['rmin'] is not None else '  量程:   —')
        print(f'  单位:   {v["units"] or "—"}')
        print(f'  说明:   {v["desc"][:160]}')
        return 0
    print(f'缓存：{pmdocs.cache_path(args.vehicle, args.track)}')
    print(f'版本：{ver or "未知"}')
    print(f'参数：{len(docs)} 个')
    return 0


def cmd_verify(args):
    try:
        r = verify.verify(args.log)
    except RuntimeError as e:
        sys.exit(str(e))
    print(f'{_c(args.color, "解析器自检")}  {r["file"]}')
    print(f'  手写:      {r["mine"]} 条 / {r["types_mine"]} 种消息')
    print(f'  pymavlink: {r["theirs"]} 条 / {r["types_theirs"]} 种消息')
    if r['count_mismatch']:
        print('  条数不一致:')
        for k, a, b in r['count_mismatch'][:10]:
            print(f'    {k}: 手写 {a} vs pymavlink {b}')
    else:
        print('  条数: 全部一致')
    if r['only_mine'] or r['only_theirs']:
        print(f'  只在手写里: {r["only_mine"][:8]}')
        print(f'  只在 pymavlink 里: {r["only_theirs"][:8]}')
    print(f'  字段抽查: {r["checked"]} 个，不一致 {len(r["mismatches"])} 个')
    for m in r['mismatches'][:10]:
        print(f'    {m[0]}[{m[1]}].{m[2]}: {m[3]!r} vs {m[4]!r}')
    print('  结论:', _c(args.color, '通过' if r['ok'] else '有差异'))
    return 0 if r['ok'] else 2



def _fmt_hz(f):
    return f'{f:5.2f}'


def cmd_inspect(args):
    log = _load(args)
    dur = log.duration
    print(f'文件   {log.path}')
    print(f'记录   {len(log.raw)} 条，{len(log.by)} 种消息，{len(log.formats)} 种格式定义，{len(log.parm)} 个参数')
    print(f'时间   {dur:.1f} s（上电后 {log.t0 / 1e6:.1f} s 起）')
    cols = {f.name: f.columns for f in log.formats.values()}
    print('\n消息          条数      总频率      每实例')
    for name, rows in sorted(log.by.items(), key=lambda kv: -len(kv[1])):
        fs = (len(rows) - 1) / dur if dur > 0 else 0
        c = cols.get(name, [])
        n = 1
        if len(c) > 1 and c[1] in ('I', 'IMU', 'C', 'Instance') and isinstance(rows[0][1], int):
            n = max(1, len({r[1] for r in rows}))
        per = f'{fs / n:8.1f} Hz' if n > 1 else ' ' * 11
        print(f'  {name:10s} {len(rows):8d} {fs:9.1f} Hz {per}{"  (%d 实例)" % n if n > 1 else ""}')
    return 0


def cmd_batch(args):
    files = []
    for ext in ('bin', 'ulg'):
        pattern = (os.path.join(args.dir, '**', f'*.{ext}') if args.recursive
                   else os.path.join(args.dir, f'*.{ext}'))
        files += glob.glob(pattern, recursive=args.recursive)
    files = sorted(files)
    if not files:
        sys.exit(f'{args.dir} 下没有 .bin / .ulg')
    outdir = args.outdir or 'smarttune-out'
    os.makedirs(outdir, exist_ok=True)
    rc = 0
    for path in files:
        try:
            log = analyze.open_log(path)
        except ValueError as e:
            print(f'跳过（{e}）: {path}')
            continue
        if not log.raw:
            print(f'跳过（解析不出记录）: {path}')
            continue
        data = analyze.collect(log, thresh=_thresholds(args))
        out = os.path.join(outdir, os.path.splitext(os.path.basename(path))[0] + '.html')
        with open(out, 'w', encoding='utf-8') as f:
            f.write(report.render(data))
        s = data['summary']
        bad = any(f['level'] == 'fail' for f in s['findings'])
        rc = rc or (2 if bad else 0)
        print(f'[{"!" if bad else "✓"}] {os.path.basename(path):40s} {s["verdict"]}  → {out}')
    return rc


def cmd_doctor(args):
    import numpy
    ok = True
    print(f'Python  {sys.version.split()[0]}  ({sys.executable})')
    print(f'NumPy   {numpy.__version__}')
    if sys.version_info < (3, 8):
        print('  ! Python 版本过低，需要 3.8+')
        ok = False
    if args.log:
        log = analyze.open_log(args.log)
        print(f'日志    {args.log}: {len(log.raw)} 条记录，{len(log.parm)} 个参数，'
              f'{len(log.by)} 种消息')
        if not log.raw:
            print('  ! 解析不到记录')
            ok = False
    print('结论    ' + ('可以干活' if ok else '有问题'))
    return 0 if ok else 1


def build_parser():
    p = argparse.ArgumentParser(prog='smarttune', description='SmartTune · ArduPilot .bin / PX4 .ulg 日志离线分析')
    p.add_argument('--version', action='version', version=f'smarttune {config.VERSION}')
    p.add_argument('--no-color', dest='color', action='store_false', default=None, help='关闭彩色输出')
    sub = p.add_subparsers(dest='cmd')

    def add_common(sp):
        sp.add_argument('log', help='飞行日志：ArduPilot .bin 或 PX4 .ulg')
        sp.add_argument('--no-color', dest='color', action='store_false', default=None)

    a = sub.add_parser('analyze', help='生成 HTML 报告')
    add_common(a)
    a.add_argument('-o', '--out', help='输出 HTML 路径')
    a.add_argument('--json', help='同时导出 JSON 摘要')
    a.add_argument('--trim-end', type=float, default=5.0, help='剔除末尾 N 秒（坠机段）后再算指标')
    a.add_argument('--window', type=float, default=10.0, help='振动统计窗口（秒）')
    a.add_argument('--vibe-warn', type=float, help='振动 p95 警戒值')
    a.add_argument('--vibe-fail', type=float, help='振动 p95 不合格值')
    a.add_argument('--imu-min-hz', type=float, help='IMU 记录率下限')
    a.add_argument('--no-history', action='store_true', help='不读写本地飞行记录')
    a.add_argument('--history', help='指定飞行记录文件路径')
    a.add_argument('--aircraft', metavar='ID', help='这架飞机的编号（每架一列，不填则按硬件自动归类）')
    a.set_defaults(func=cmd_analyze)

    pa = sub.add_parser('params', help='参数体检（专业版）：逐参数 判定 / 依据 / 建议')
    add_common(pa)
    pa.add_argument('-o', '--out', help='同时写出参数体检 HTML 报告')
    pa.add_argument('--json', help='同时导出 JSON（参数体检行 + 摘要）')
    pa.add_argument('--trim-end', type=float, default=5.0)
    pa.set_defaults(func=cmd_params)

    t = sub.add_parser('teach', help='系统化教学页（结合当前日志数据）')
    add_common(t)
    t.add_argument('-o', '--out', help='输出 HTML 路径（默认 smarttune-out/teach_<日志名>.html）')
    t.add_argument('--trim-end', type=float, default=5.0)
    t.set_defaults(func=cmd_teach)

    s = sub.add_parser('summary', help='终端摘要')
    add_common(s)
    s.add_argument('--json', action='store_true', help='输出 JSON')
    s.add_argument('--trim-end', type=float, default=5.0)
    s.set_defaults(func=cmd_summary)

    af = sub.add_parser('airframe', help='查看或重命名机体')
    af.add_argument('log', nargs='?')
    af.add_argument('--list', action='store_true', help='列出所有机体')
    af.add_argument('--rename', metavar='NAME', help='给这架飞机起个名字')
    af.add_argument('--history', help='指定飞行记录文件')
    af.add_argument('--json', action='store_true', help='列表以 JSON 输出')
    af.set_defaults(func=cmd_airframe)

    pm = sub.add_parser('pmdocs', help='下载/查看 ArduPilot 官方参数元数据（默认值、量程）')
    pm.add_argument('--update', action='store_true', help='联网下载最新元数据')
    pm.add_argument('--vehicle', default='Copter')
    pm.add_argument('--track', default='stable')
    pm.add_argument('--param', help='查看某个参数')
    pm.set_defaults(func=cmd_pmdocs, color=True)

    v = sub.add_parser('verify', help='和 pymavlink 对拍，检查解析是否正确（需 pip install pymavlink）')
    add_common(v)
    v.set_defaults(func=cmd_verify)

    i = sub.add_parser('inspect', help='看日志里有什么消息')
    add_common(i)
    i.set_defaults(func=cmd_inspect)

    b = sub.add_parser('batch', help='批量分析目录下的 .bin')
    b.add_argument('dir')
    b.add_argument('--outdir', help='输出目录（默认 smarttune-out）')
    b.add_argument('-r', '--recursive', action='store_true')
    b.set_defaults(func=cmd_batch)

    d = sub.add_parser('doctor', help='检查运行环境')
    d.add_argument('log', nargs='?')
    d.set_defaults(func=cmd_doctor)
    return p


def main(argv=None):
    p = build_parser()
    args = p.parse_args(argv)
    if not getattr(args, 'cmd', None):
        p.print_help()
        return 0
    if getattr(args, 'color', None) is None:
        args.color = sys.stdout.isatty()
    return args.func(args)
