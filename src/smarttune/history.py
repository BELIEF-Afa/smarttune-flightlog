"""飞行记录：让工具能记住"上次调了什么、效果如何"。

只存本地，按机体指纹（飞控型号+机架类型）分组，每架最多保留 30 次。
"""
import hashlib
import json
import os
import time

KEEP = 30
FIELDS = ['ATC_RAT_RLL_D', 'ATC_RAT_PIT_D', 'ATC_RAT_RLL_P', 'ATC_RAT_PIT_P',
          'ATC_RAT_RLL_I', 'ATC_RAT_PIT_I', 'MOT_THST_HOVER', 'INS_HNTCH_ENABLE']
# PX4 日志比对用的字段（同样是参数改动的指纹；改哪一项、指标怎么变都靠它）
FIELDS_PX4 = ['MC_ROLLRATE_P', 'MC_ROLLRATE_D', 'MC_PITCHRATE_P', 'MC_PITCHRATE_D',
              'MC_YAWRATE_P', 'MC_ROLL_P', 'MC_PITCH_P', 'MC_REF_FF',
              'MPC_THR_HOVER', 'MPC_JERK_MAX', 'MPC_ACC_HOR', 'MPC_MAN_TILT_MAX']


def fields_for(summary):
    return FIELDS_PX4 if summary.get('flavor') == 'px4' else FIELDS


PKG_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))  # 项目根 smarttune/


def _candidates():
    env = os.environ.get('SMARTTUNE_HISTORY')
    if env:
        return [env]
    if os.name == 'nt':
        base = os.environ.get('APPDATA') or os.path.expanduser('~')
        return [os.path.join(base, 'SmartTune', 'history.json'),
                os.path.join(os.path.expanduser('~'), '.smarttune-history.json')]
    out = [os.path.join(os.path.expanduser('~/.config/smarttune'), 'history.json')]
    if not getattr(__import__('sys'), 'frozen', False):
        out.append(os.path.join(PKG_ROOT, '.smarttune-history.json'))
    out.append(os.path.join(os.getcwd(), '.smarttune-history.json'))
    return out


def path():
    """选一个能写的路径：优先 ~/.config，写不了就落到当前目录。"""
    for p in _candidates():
        d = os.path.dirname(p) or '.'
        try:
            os.makedirs(d, exist_ok=True)
            test = os.path.join(d, '.w')
            with open(test, 'w') as f:
                f.write('')
            os.remove(test)
            return p
        except OSError:
            continue
    return _candidates()[-1]


def normalize(data):
    """合并同名的自动条目：版本升级改过指纹算法后，同一架飞机会被拆成两组。"""
    afs = data.get('airframes', {})
    groups = {}
    for fp, af in list(afs.items()):
        if fp.startswith('id:'):
            continue
        name = (af.get('name') or '').strip()
        if not name:
            continue
        groups.setdefault(name, []).append(fp)
    for name, fps in groups.items():
        if len(fps) < 2:
            continue
        keep = max(fps, key=lambda f: len(afs[f].get('flights', [])))
        for f in fps:
            if f == keep:
                continue
            afs[keep].setdefault('flights', []).extend(afs[f].get('flights', []))
            del afs[f]
        afs[keep]['flights'].sort(key=lambda x: x.get('ts', ''))
    return data


def load(p=None):
    p = p or path()
    try:
        with open(p, encoding='utf-8') as f:
            return normalize(json.load(f))
    except (OSError, ValueError):
        return {'airframes': {}}


def save(data, p=None):
    p = p or path()
    try:
        os.makedirs(os.path.dirname(p) or '.', exist_ok=True)
        with open(p, 'w', encoding='utf-8') as f:
            json.dump(data, f, ensure_ascii=False, indent=1)
        return True
    except OSError:
        return False


def _msgs(log):
    out = []
    for r in log.by.get('MSG', [])[:60]:
        s = r[1]
        s = s.decode('ascii', 'ignore') if isinstance(s, bytes) else s
        out.append(s.rstrip('\x00').strip())
    return out


def hardware_id(log):
    """飞控型号 + 硬件序列号。同型号的两架飞机靠序列号区分。"""
    from . import analyze as _a
    if getattr(log, 'is_px4', False):
        return log.board, log.frame_text()
    txt = _msgs(log)
    frame = next((t for t in txt if t.startswith('Frame:')), '')
    seq = ''
    for t in txt:
        parts = t.split()
        if len(parts) >= 2 and any(len(x) == 8 and all(c in '0123456789ABCDEF' for c in x) for x in parts[1:]):
            seq = t
            break
    return (seq or _a.board_name(log)), frame.replace('Frame: ', '')


def auto_name(log):
    board, frame = hardware_id(log)
    parts = board.split()
    model = parts[0] if parts else '未知飞控'
    tail = parts[-1][-4:] if len(parts) > 1 else ''
    bits = [model, frame or '未知机架']
    if tail:
        bits.append(tail)
    return ' · '.join(bits)


def fingerprint_from_log(log):
    board, frame = hardware_id(log)
    return hashlib.sha1(f'{board}|{frame}'.encode('utf-8')).hexdigest()[:12]


def file_sha(path):
    h = hashlib.sha1()
    with open(path, 'rb') as f:
        for chunk in iter(lambda: f.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()[:16]


def param_hash(params):
    items = '|'.join(f'{k}={round(v, 6)}' for k, v in sorted(params.items())
                     if isinstance(v, (int, float)))
    return hashlib.sha1(items.encode('utf-8')).hexdigest()[:12]


def record(log, summary):
    p = summary.get('params', {})
    v = summary.get('vibration') or {}
    r = summary.get('rate') or {}
    return dict(
        ts=time.strftime('%Y-%m-%d %H:%M'),
        file=summary['meta']['file'],
        sha=file_sha(log.path),
        duration=summary['meta'].get('duration'),
        params={k: p.get(k) for k in fields_for(summary) if k in p},
        metrics=dict(vibe_p95=None if not v else v['p95'][2],
                     vibe_clip=None if not v else v['clip'],
                     rate_roll_rms=None if not r else r.get('roll_rms'),
                     motor_spread=(summary.get('motor_balance') or {}).get('spread'),
                     vmin=(summary.get('power') or {}).get('vmin')),
        suggestions=[dict(param=g['param'], suggested=g['suggested'])
                     for g in summary.get('suggestions', [])
                     if not isinstance(g['suggested'], str)],
        param_hash=param_hash({k: p.get(k) for k in fields_for(summary) if k in p}),
    )


def key_for(log, aircraft=None):
    """有编号就用编号（每架飞机一列），没有就按硬件指纹自动归类。"""
    if aircraft:
        return 'id:' + aircraft.strip()
    return fingerprint_from_log(log)


def get_airframe(data, fp, log=None, name=None):
    af = data.setdefault('airframes', {}).setdefault(fp, {'label': '', 'name': '', 'flights': []})
    if name:
        af['name'] = name
    elif log is not None and not af.get('name'):
        af['name'] = auto_name(log)
    return af


def airframe_info(data, fp, log=None, name=None):
    af = get_airframe(data, fp, log, name)
    n = len(af.get('flights', []))
    return dict(fp=fp, name=af.get('name') or af.get('label') or fp,
                flights=n, index=n + 1)


def rename(data, fp, name, log=None):
    af = get_airframe(data, fp, log)
    af['name'] = name
    return af


def list_airframes(data):
    out = []
    for fp, af in data.get('airframes', {}).items():
        fl = af.get('flights', [])
        out.append(dict(fp=fp, name=af.get('name') or af.get('label') or fp,
                        kind='id' if fp.startswith('id:') else 'auto',
                        flights=len(fl), last=fl[-1].get('ts') if fl else ''))
    return sorted(out, key=lambda x: x['last'], reverse=True)


def previous(data, fp):
    flights = data.get('airframes', {}).get(fp, {}).get('flights', [])
    return flights[-1] if flights else None


def append(data, fp, label, rec):
    af = data.setdefault('airframes', {}).setdefault(fp, {'label': label, 'flights': []})
    af['label'] = label
    # 同一份日志重复分析不重复记录
    if af['flights'] and af['flights'][-1].get('sha') == rec.get('sha'):
        return
    af['flights'].append(rec)
    af['flights'] = af['flights'][-KEEP:]


def compare(prev, cur):
    if not prev:
        return None
    ph_prev = prev.get('param_hash') or param_hash(prev.get('params', {}))
    ph_cur = cur.get('param_hash') or param_hash(cur.get('params', {}))
    out = {'prev_ts': prev.get('ts'), 'prev_file': prev.get('file'),
           'param_changes': [], 'metric_changes': [], 'verdict': '首次记录',
           'same_params': ph_prev == ph_cur,
           'same_file': bool(prev.get('sha')) and prev.get('sha') == cur.get('sha'),
           'warnings': [], 'summary': ''}

    prev_sug = {}
    for g in prev.get('suggestions', []):
        if not isinstance(g.get('suggested'), str):
            prev_sug[g['param']] = g['suggested']

    fl = cur.get('params', {})
    prev_params = prev.get('params', {})
    fl_fields = [k for k in fl.keys()] or FIELDS
    if not fl_fields:
        fl_fields = FIELDS
    for k in fl_fields:
        if not fl:
            break
        a, b = prev_params.get(k), fl.get(k)
        if not (isinstance(a, (int, float)) and isinstance(b, (int, float))) or abs(a - b) <= 1e-6:
            continue
        pct = 100 * (b - a) / a if a else None
        sug = prev_sug.get(k)
        if sug is None:
            tag = '建议外的改动'
        else:
            reached = abs(b - sug) <= max(abs(sug) * 0.05, 1e-6)
            toward = (b - a) * (sug - a) > 0
            tag = '按建议执行' if reached else ('方向对，幅度不同' if toward else '与建议相反')
        jump = pct is not None and abs(pct) > 35
        if jump:
            tag += '，幅度偏大'
            out['warnings'].append(f'{k} 一次改了 {pct:+.0f}%，超过单步建议的幅度，'
                                   f'中间可能还有没记录的调整或架次')
        out['param_changes'].append(dict(name=k, old=a, new=b, pct=pct, tag=tag, jump=jump))
    lower_better = {'vibe_p95': True, 'vibe_clip': True, 'rate_roll_rms': True,
                    'motor_spread': True, 'vmin': False}
    for k in ('vibe_p95', 'rate_roll_rms', 'motor_spread', 'vmin'):
        a, b = prev.get('metrics', {}).get(k), cur.get('metrics', {}).get(k)
        if a is None or b is None:
            continue
        pct = 100 * (b - a) / a if a else None
        better = None
        if pct is not None and abs(pct) > 0.5:      # 变化不到 0.5% 视为持平
            better = (b < a) if lower_better[k] else (b > a)
        out['metric_changes'].append(dict(name=k, old=a, new=b, pct=pct, better=better))
    pv = prev.get('metrics', {}).get('vibe_p95')
    cv = cur.get('metrics', {}).get('vibe_p95')
    d = None
    if pv is not None and cv is not None:
        d = (cv - pv) / pv * 100
        if out['same_params']:
            out['verdict'] = '自然波动'
        else:
            out['verdict'] = ('有改善' if d < -8 else ('变差了' if d > 8 else '基本持平'))

    n_changed = len(out['param_changes'])
    if out.get('same_file'):
        out['summary'] = '这是同一份日志的重复分析，参数和指标都一样，没有新信息。'
        out['verdict'] = '同一份日志'
        return out
    if out['same_params']:
        if d is None:
            out['summary'] = '参数和上一次完全一样（中间没有改过，或者改了又改回来了）。'
        else:
            out['summary'] = (f'参数没变，两次振动 p95 差 {d:+.1f}%——这可以当作这架飞机的自然波动，'
                              f'以后小于这个数的"改善"不用当真。')
    elif d is None:
        out['summary'] = f'改了 {n_changed} 项参数；这次没有可比的振动数据。'
    elif d < -8:
        out['summary'] = (f'改了 {n_changed} 项参数，振动 p95 从 {pv} 降到 {cv}（{d:+.1f}%），'
                          f'方向是对的，可以按同样思路继续小步调。')
    elif d > 8:
        out['summary'] = (f'改了 {n_changed} 项参数，振动 p95 从 {pv} 升到 {cv}（{d:+.1f}%），'
                          f'这次是变差了，建议回退到上一次的参数。')
    else:
        out['summary'] = (f'改了 {n_changed} 项参数，振动 p95 基本没动（{d:+.1f}%），'
                          f'说明这项改动没解决问题，换一个方向查。')
    return out
