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

