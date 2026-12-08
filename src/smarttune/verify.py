"""解析器自检：和 pymavlink 的 DFReader 对拍（只在装了 pymavlink 时可用）。"""
import math
import os

from . import dflog


def _norm(v):
    if isinstance(v, bytes):
        return v.decode('ascii', 'ignore').rstrip('\x00')
    if isinstance(v, str):
        return v.rstrip('\x00')
    return v


def _same(a, b):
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


def available():
    try:
        import pymavlink  # noqa: F401
        return True
    except ImportError:
        return False


def verify(path, sample=50):
    """返回 dict：条数、类型数、抽查字段数与不一致明细。"""
    if not available():
        raise RuntimeError('需要 pymavlink：pip install pymavlink')
    from pymavlink import mavutil

    msgs, fmts = dflog.read(path)
    cols = {f.name: f.columns for f in fmts.values()}
    mine = {}
    for name, row, _ in msgs:
        mine.setdefault(name, []).append(row)

    theirs = {}
    m = mavutil.mavlink_connection(path)
    while True:
        msg = m.recv_msg()
        if msg is None:
            break
        theirs.setdefault(msg.get_type(), []).append(msg)

    result = dict(file=os.path.basename(path),
                  mine=sum(len(v) for v in mine.values()), theirs=sum(len(v) for v in theirs.values()),
                  types_mine=len(mine), types_theirs=len(theirs),
                  only_mine=sorted(set(mine) - set(theirs)),
                  only_theirs=sorted(set(theirs) - set(mine)),
                  count_mismatch=[], checked=0, mismatches=[])

    for k in mine:
        if k in theirs and len(mine[k]) != len(theirs[k]):
            result['count_mismatch'].append((k, len(mine[k]), len(theirs[k])))

    for name in mine:
        if name not in theirs:
            continue
        c = cols.get(name, [])
        rows, objs = mine[name], theirs[name]
        n = min(len(rows), len(objs))
        if n == 0:
            continue
        step = max(1, n // sample)
        for i in range(0, n, step):
            row, obj = rows[i], objs[i]
            for j, col in enumerate(c[1:], start=1):
                if j >= len(row) or not hasattr(obj, col):
                    continue
                result['checked'] += 1
                if not _same(row[j], getattr(obj, col)):
                    result['mismatches'].append((name, i, col, row[j], getattr(obj, col)))
    result['ok'] = (not result['mismatches'] and not result['count_mismatch']
                    and not result['only_mine'] and not result['only_theirs'])
    return result
