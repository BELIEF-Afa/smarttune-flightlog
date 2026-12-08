"""解析器对拍：手写 dflog vs pymavlink DFReader"""
import sys, os, math
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
from smarttune import dflog, analyze


def load_mine(path):
    msgs, fmts = dflog.read(path)
    cols = {f.name: f.columns for f in fmts.values()}
    by = {}
    for name, row, off in msgs:
        by.setdefault(name, []).append(row)
    return by, cols


def load_pymavlink(path):
    from pymavlink import mavutil
    m = mavutil.mavlink_connection(path)
    by = {}
    while True:
        msg = m.recv_msg()
        if msg is None:
            break
        by.setdefault(msg.get_type(), []).append(msg)
    return by


def _norm(v):
    if isinstance(v, bytes):
        return v.decode('ascii', 'ignore').rstrip('\x00')
    if isinstance(v, str):
        return v.rstrip('\x00')
    return v


def cmp_val(a, b):
    a, b = _norm(a), _norm(b)
    if isinstance(a, str) or isinstance(b, str):
        return a == b
    try:
        fa, fb = float(a), float(b)
    except (TypeError, ValueError):
        return a == b
    if math.isnan(fa) and math.isnan(fb):
        return True
    return abs(fa - fb) <= max(1e-6, abs(fb) * 1e-6)


def main(path):
    mine, cols = load_mine(path)
    theirs = load_pymavlink(path)
    print(f'文件: {os.path.basename(path)}')
    print(f'手写解析: {sum(len(v) for v in mine.values())} 条 / {len(mine)} 种消息')
    print(f'pymavlink: {sum(len(v) for v in theirs.values())} 条 / {len(theirs)} 种消息')

    only_mine = sorted(set(mine) - set(theirs))
    only_theirs = sorted(set(theirs) - set(mine))
    if only_mine: print('  只在手写里:', only_mine[:8])
    if only_theirs: print('  只在 pymavlink 里:', only_theirs[:8])

    bad_counts = [(k, len(mine[k]), len(theirs[k])) for k in mine if k in theirs
                  and len(mine[k]) != len(theirs[k])]
    if bad_counts:
        print('  条数不一致:')
        for k, a, b in bad_counts[:10]:
            print(f'    {k}: 手写 {a} vs pymavlink {b}')
    else:
        print('  条数: 全部一致')

    # 抽查字段
    checked = 0; mism = []
    for name in ('IMU', 'ATT', 'RATE', 'VIBE', 'BAT', 'RCOU', 'PIDR', 'XKF3', 'MODE', 'MSG'):
        if name not in mine or name not in theirs:
            continue
        c = cols.get(name, [])
        rows = mine[name]; objs = theirs[name]
        n = min(len(rows), len(objs))
        if n == 0:
            continue
        step = max(1, n // 50)
        idxs = list(range(0, n, step))[:50]
        for i in idxs:
            row, obj = rows[i], objs[i]
            for j, col in enumerate(c[1:], start=1):
                if j >= len(row):
                    continue
                if not hasattr(obj, col):
                    continue
                checked += 1
                mv, pv = row[j], getattr(obj, col)
                if not cmp_val(mv, pv):
                    mism.append((name, i, col, mv, pv))
    print(f'  字段抽查: {checked} 个（每种消息最多 50 条），不一致 {len(mism)} 个')
    for m in mism[:10]:
        print(f'    {m[0]}[{m[1]}].{m[2]}: 手写={m[3]!r}  pymavlink={m[4]!r}')
    return 0 if not mism and not bad_counts and not (only_mine or only_theirs) else 1


if __name__ == '__main__':
    sys.exit(main(sys.argv[1]))
