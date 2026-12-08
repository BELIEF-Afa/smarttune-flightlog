"""极简 SVG 折线图，无第三方依赖"""
import math


def _fmt(v):
    if v is None or (isinstance(v, float) and (math.isnan(v) or math.isinf(v))):
        return ''
    return f'{v:.1f}'


def _ticks(lo, hi, n=5):
    if hi <= lo:
        hi = lo + 1
    raw = (hi - lo) / n
    mag = 10 ** math.floor(math.log10(raw)) if raw > 0 else 1
    for m in (1, 2, 2.5, 5, 10):
        step = m * mag
        if step >= raw:
            break
    start = math.ceil(lo / step) * step
    out = []
    v = start
    while v <= hi + 1e-9:
        out.append(round(v, 6))
        v += step
    return out


def line_chart(series, w=900, h=300, xlim=None, ylim=None,
               xlabel='时间 (s)', ylabel='', title='', hlines=(), vlines=(),
               pad=(66, 16, 42, 24)):
    """series: [{'label','x','y','color','width','dash'}]"""
    left, right, top, bottom = pad[0], pad[1], pad[2], pad[3]
    pw, ph = w - left - right, h - top - bottom
    allx, ally = [], []
    for s in series:
        allx.extend([v for v in s['x'] if v is not None])
        ally.extend([v for v in s['y'] if v is not None and not (isinstance(v, float) and math.isnan(v))])
    if not allx or not ally:
        return '<svg></svg>'
    x0, x1 = xlim or (min(allx), max(allx))
    y0, y1 = ylim or (min(ally), max(ally))
    if ylim is None:
        pad_y = (y1 - y0) * 0.08 or 1
        y0, y1 = y0 - pad_y, y1 + pad_y
    def sx(v):
        return left + (v - x0) / (x1 - x0) * pw if x1 > x0 else left
    def sy(v):
        return top + ph - (v - y0) / (y1 - y0) * ph if y1 > y0 else top + ph

    out = [f'<svg viewBox="0 0 {w} {h}" width="100%" style="max-width:{w}px" xmlns="http://www.w3.org/2000/svg" font-family="-apple-system,Segoe UI,Noto Sans CJK SC,sans-serif">']
    out.append(f'<rect x="0" y="0" width="{w}" height="{h}" fill="#fff"/>')
    if title:
        out.append(f'<text x="{left-8}" y="{top-16}" font-size="13" font-weight="600" fill="#222">{title}</text>')
    # 网格与刻度
    for ty in _ticks(y0, y1, 5):
        yy = sy(ty)
        out.append(f'<line x1="{left}" y1="{yy:.1f}" x2="{left+pw}" y2="{yy:.1f}" stroke="#eceff1" stroke-width="1"/>')
        out.append(f'<text x="{left-8}" y="{yy+4:.1f}" font-size="11" fill="#78909c" text-anchor="end">{round(ty, 2):g}</text>')
    for tx in _ticks(x0, x1, 6):
        xx = sx(tx)
        out.append(f'<line x1="{xx:.1f}" y1="{top}" x2="{xx:.1f}" y2="{top+ph}" stroke="#eceff1" stroke-width="1"/>')
        out.append(f'<text x="{xx:.1f}" y="{top+ph+16}" font-size="11" fill="#78909c" text-anchor="middle">{round(tx, 2):g}</text>')
    # 参考线
    for hv in hlines or ():
        if y0 <= hv <= y1:
            yy = sy(hv)
            out.append(f'<line x1="{left}" y1="{yy:.1f}" x2="{left+pw}" y2="{yy:.1f}" stroke="#e53935" stroke-width="1" stroke-dasharray="4 4" opacity="0.7"/>')
    for vv in vlines or ():
        if x0 <= vv <= x1:
            xx = sx(vv)
            out.append(f'<line x1="{xx:.1f}" y1="{top}" x2="{xx:.1f}" y2="{top+ph}" stroke="#90a4ae" stroke-width="1" stroke-dasharray="3 3"/>')
    # 曲线
    for s in series:
        pts = []
        for xv, yv in zip(s['x'], s['y']):
            if yv is None or (isinstance(yv, float) and math.isnan(yv)):
                continue
            yv = min(max(yv, y0), y1)
            pts.append(f'{sx(xv):.1f},{sy(yv):.1f}')
        if not pts:
            continue
        out.append(f'<polyline fill="none" stroke="{s["color"]}" stroke-width="{s.get("width",1.6)}" '
                   f'{s.get("dash","")} points="{" ".join(pts)}"/>')
    # 轴标签
    out.append(f'<text x="{left+pw/2:.0f}" y="{h-2}" font-size="11" fill="#607d8b" text-anchor="middle">{xlabel}</text>')
    if ylabel:
        out.append(f'<text transform="translate(18,{top+ph/2:.0f}) rotate(-90)" font-size="11" fill="#607d8b" text-anchor="middle">{ylabel}</text>')
    out.append('</svg>')
    # 图例
    legend = ''.join(
        f'<span class="lg"><i style="background:{s["color"]}"></i>{s["label"]}</span>' for s in series if s.get('label'))
    return ''.join(out) + (f'<div class="legend">{legend}</div>' if legend else '')


def bar_chart(labels, values, w=900, h=240, color='#3949ab', ylabel='', title=''):
    left, right, top, bottom = 58, 16, 34, 30
    pw, ph = w - left - right, h - top - bottom
    vmax = max(values) if values else 1
    out = [f'<svg viewBox="0 0 {w} {h}" width="100%" style="max-width:{w}px" xmlns="http://www.w3.org/2000/svg" font-family="-apple-system,Segoe UI,Noto Sans CJK SC,sans-serif">']
    out.append(f'<rect width="{w}" height="{h}" fill="#fff"/>')
    if title:
        out.append(f'<text x="{left-8}" y="{top-16}" font-size="13" font-weight="600" fill="#222">{title}</text>')
    bw = pw / max(1, len(values))
    for i, v in enumerate(values):
        bh = (v / vmax) * ph if vmax else 0
        out.append(f'<rect x="{left+i*bw+1:.1f}" y="{top+ph-bh:.1f}" width="{bw-2:.1f}" height="{bh:.1f}" fill="{color}"/>')
    for i, lab in enumerate(labels):
        out.append(f'<text x="{left+i*bw+bw/2:.1f}" y="{top+ph+15}" font-size="10" fill="#78909c" text-anchor="middle">{lab}</text>')
    for ty in _ticks(0, vmax, 4):
        yy = top + ph - (ty / vmax) * ph
        out.append(f'<text x="{left-8}" y="{yy+4:.1f}" font-size="11" fill="#78909c" text-anchor="end">{round(ty, 2):g}</text>')
    if ylabel:
        out.append(f'<text transform="translate(18,{top+ph/2:.0f}) rotate(-90)" font-size="11" fill="#607d8b" text-anchor="middle">{ylabel}</text>')
    out.append('</svg>')
    return ''.join(out)


def track_plot(path, w=640, h=400):
    """航迹折线图：等比例、北在上。path: [[lat, lng], ...]（WGS-84）。"""
    pts = [(float(p[0]), float(p[1])) for p in (path or []) if p and len(p) >= 2]
    if len(pts) < 2:
        return '<svg></svg>'
    lats = [p[0] for p in pts]
    lngs = [p[1] for p in pts]
    la0, la1, lo0, lo1 = min(lats), max(lats), min(lngs), max(lngs)
    coslat = max(math.cos(math.radians((la0 + la1) / 2.0)), 1e-6)
    wm = (lo1 - lo0) * 111320.0 * coslat
    hm = (la1 - la0) * 110574.0
    pad = 34
    pw, ph = w - 2 * pad, h - 2 * pad
    s = min(pw / max(wm, 1.0), ph / max(hm, 1.0))
    ox = (w - wm * s) / 2.0
    oy = (h - hm * s) / 2.0

    def px(la, lo):
        return ox + (lo - lo0) * 111320.0 * coslat * s, oy + (la1 - la) * 110574.0 * s

    pts_s = ['%.1f,%.1f' % px(la, lo) for la, lo in pts]
    out = [f'<svg viewBox="0 0 {w} {h}" width="100%" style="max-width:{w}px" xmlns="http://www.w3.org/2000/svg" font-family="-apple-system,Segoe UI,Noto Sans CJK SC,sans-serif">']
    out.append(f'<rect x="0" y="0" width="{w}" height="{h}" fill="#f8fafc"/>')
    for i in range(1, 5):
        gx = pad + pw * i / 5.0
        gy = pad + ph * i / 5.0
        out.append(f'<line x1="{gx:.1f}" y1="{pad}" x2="{gx:.1f}" y2="{h - pad}" stroke="#e8edf2" stroke-width="1"/>')
        out.append(f'<line x1="{pad}" y1="{gy:.1f}" x2="{w - pad}" y2="{gy:.1f}" stroke="#e8edf2" stroke-width="1"/>')
    out.append(f'<polyline points="{" ".join(pts_s)}" fill="none" stroke="#1565c0" '
               f'stroke-width="2" stroke-linejoin="round" stroke-linecap="round"/>')
    sx, sy = px(*pts[0])
    ex, ey = px(*pts[-1])
    out.append(f'<circle cx="{sx:.1f}" cy="{sy:.1f}" r="5" fill="#2e7d32"/>')
    out.append(f'<text x="{sx + 8:.1f}" y="{sy + 4:.1f}" font-size="11" fill="#2e7d32">起点</text>')
    out.append(f'<circle cx="{ex:.1f}" cy="{ey:.1f}" r="5" fill="#c62828"/>')
    out.append(f'<text x="{ex + 8:.1f}" y="{ey + 4:.1f}" font-size="11" fill="#c62828">终点</text>')
    out.append(f'<text x="{w - 22}" y="22" font-size="13" fill="#607d8b" text-anchor="middle">N↑</text>')
    bar = 0
    for cand in (5, 10, 20, 50, 100, 200, 500, 1000, 2000, 5000):
        if cand * s <= pw * 0.45:
            bar = cand
        else:
            break
    bar = bar or 5000
    bp = bar * s
    out.append(f'<line x1="{pad}" y1="{h - 10}" x2="{pad + bp:.1f}" y2="{h - 10}" stroke="#607d8b" stroke-width="2"/>')
    out.append(f'<text x="{pad + bp / 2:.1f}" y="{h - 14}" font-size="10" fill="#607d8b" text-anchor="middle">{bar:g} m</text>')
    out.append('</svg>')
    return ''.join(out)
