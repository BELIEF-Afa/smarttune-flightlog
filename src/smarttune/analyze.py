"""日志解析结果的指标计算与规则判定"""
import collections
import os
import re

import numpy as np

from . import config
from . import dflog


def open_log(path):
    """按扩展名选解析器：.ulg 走 PX4 适配层，其余按 ArduPilot DataFlash .bin。"""
    if str(path).lower().endswith('.ulg'):
        from . import px4log
        return px4log.Log(path)
    return Log(path)


class Log:
    def __init__(self, path):
        msgs, fmts = dflog.read(path)
        self.path = path
        self.raw = msgs
        self.formats = fmts
        self.by = collections.defaultdict(list)
        for name, row, off in msgs:
            self.by[name].append(row)
        self.col_index = {}
        for f in fmts.values():
            self.col_index[f.name] = {c.strip(): i for i, c in enumerate(f.columns)}
        self.parm = {}
        for row in self.by.get('PARM', []):
            n = row[1]
            n = n.decode('ascii', 'ignore').rstrip('\x00') if isinstance(n, bytes) else n
            self.parm[n] = row[2]
        self.size = os.path.getsize(path)
        self.t0 = min(r[0] for name, r, _ in msgs
                      if name not in ('FMT', 'FMTU', 'UNIT') and isinstance(r[0], (int, float)) and r[0] > 0)
        self.t1 = max(r[0] for r in (self.by.get('ATT') or self.by.get('IMU')))
        # 时间戳回绕 = 中途重启/断电，后面的时长和统计都会失真
        ts = [r[0] for r in self.by.get('IMU', []) if isinstance(r[0], (int, float))]
        self.time_resets = sum(1 for a, b in zip(ts, ts[1:]) if b < a - 1_000_000)

    def idx(self, msg, col, default=None):
        """按列名取字段下标——不依赖固件版本里的列顺序。"""
        return self.col_index.get(msg, {}).get(col, default)

    def t(self, tus):
        return (tus - self.t0) / 1e6

    @property
    def duration(self):
        return (self.t1 - self.t0) / 1e6


def _pct(a, q):
    return float(np.percentile(a, q)) if len(a) else 0.0


def vibration(log):
    rows = log.by.get('VIBE', [])
    if not rows:
        return None
    out = {}
    for inst in sorted({int(r[1]) for r in rows}):
        sel = [r for r in rows if int(r[1]) == inst]
        iX, iY, iZ, iC = (log.idx('VIBE', 'VibeX', 2), log.idx('VIBE', 'VibeY', 3),
                          log.idx('VIBE', 'VibeZ', 4), log.idx('VIBE', 'Clip', 5))
        t = np.array([log.t(r[0]) for r in sel])
        x = np.array([r[iX] for r in sel]); y = np.array([r[iY] for r in sel])
        z = np.array([r[iZ] for r in sel])
        clip = np.array([r[iC] for r in sel], dtype=float)
        out[inst] = dict(t=t, x=x, y=y, z=z, clip=clip,
                         p50=[_pct(x, 50), _pct(y, 50), _pct(z, 50)],
                         p95=[_pct(x, 95), _pct(y, 95), _pct(z, 95)],
                         mx=[float(x.max()), float(y.max()), float(z.max())],
                         clip_sum=int(clip.sum()), clip_max=int(clip.max()))
    return out


def vib_worst(vib):
    """振动最差的那颗 IMU（按 VibeZ p95）。

    PX4 的 vehicle_imu_status.accel_vibration_metric 是标量、每颗 IMU 各一条
    （VIBE.I = IMU 序号）；ArduPilot 只有 IMU0 一条。全报告统一拿最差那颗说话。
    """
    if not vib:
        return None
    return max(vib.values(), key=lambda d: d['p95'][2])


def vib_inst(vib):
    """最差那颗 IMU 的序号（取不到返回 0）。"""
    if not vib:
        return 0
    return max(vib, key=lambda k: vib[k]['p95'][2])


def vibration_windows(log, inst=None, win=10.0):
    """按时间桶统计振动峰值（inst=None → 自动取最差那颗 IMU）"""
    if inst is None:
        inst = vib_inst(vibration(log))
    rows = [r for r in log.by.get('VIBE', []) if int(r[1]) == inst]
    if not rows:
        return []
    iX, iY, iZ, iC = (log.idx('VIBE', 'VibeX', 2), log.idx('VIBE', 'VibeY', 3),
                      log.idx('VIBE', 'VibeZ', 4), log.idx('VIBE', 'Clip', 5))
    t0 = log.t(rows[0][0])
    buckets = collections.defaultdict(list)
    for r in rows:
        buckets[int((log.t(r[0]) - t0) // win)].append(r)
    res = []
    for b in sorted(buckets):
        arr = buckets[b]
        z = np.array([r[iZ] for r in arr]); x = np.array([r[iX] for r in arr]); y = np.array([r[iY] for r in arr])
        res.append(dict(t0=b * win + t0, t1=(b + 1) * win + t0,
                        z_p95=float(np.percentile(z, 95)), z_max=float(z.max()),
                        x_p95=float(np.percentile(x, 95)), y_p95=float(np.percentile(y, 95)),
                        clip=int(sum(r[iC] for r in arr))))
    return res


def imu_rate(log, inst=0):
    rows = [r for r in log.by.get('IMU', []) if int(r[1]) == inst]
    if len(rows) < 10:
        return 0.0
    t = np.array([r[0] for r in rows], dtype=float) / 1e6
    dur = t[-1] - t[0]
    return (len(t) - 1) / dur if dur > 0 else 0.0


def imu_regularity(log, inst=0, seg=60.0):
    """记录间隔的规整度：总点数/总时长算出来的「平均采样率」会掩盖中途掉速。

    返回 None 或 dict(p50_ms, p95_ms, max_ms, slow_frac, seg_med_hz, seg_min_hz, seg_min_at, drop)。
    drop=True 表示有分段采样率低于全程中位的 70%，或相邻间隔 p95 > 1.5×中位
    （快慢两档交替时 60 s 分段均值看不出来，所以必须看 slow_frac / p95 相对中位的倍数）。
    """
    rows = [r for r in log.by.get('IMU', []) if int(r[1]) == inst]
    if len(rows) < 30:
        return None
    t = np.array([r[0] for r in rows], dtype=float) / 1e6
    d = np.diff(t)
    ok = d > 0
    if int(ok.sum()) < 20:
        return None
    dt = d[ok]
    tt = t[:-1][ok]
    p50 = float(np.median(dt))
    p95 = float(np.percentile(dt, 95))
    slow_frac = float(np.mean(dt > 1.5 * p50)) if p50 > 0 else 0.0
    t0 = t[0]
    rates = []
    for k in range(int((t[-1] - t0) // seg) + 1):
        m = (tt >= t0 + k * seg) & (tt < t0 + (k + 1) * seg)
        if m.sum() >= 50:
            rates.append((k * seg, float(1.0 / np.mean(dt[m]))))
    if not rates:
        return None
    med = float(np.median([r for _, r in rates]))
    lo = min(rates, key=lambda x: x[1])
    hi = max(rates, key=lambda x: x[1])
    # 掉速判据：最低分段比最高分段低 20% 以上（平均采样率会被前面正常那段拉高，看不出来），
    # 或相邻间隔 p95 > 1.5×中位（快慢两档交替时只有后者抓得到）
    drop = (lo[1] < 0.8 * hi[1]) or (p95 > 1.5 * p50)
    return dict(p50_ms=round(p50 * 1000, 2), p95_ms=round(p95 * 1000, 2),
                max_ms=round(float(dt.max()) * 1000, 1),
                slow_frac=round(slow_frac, 3),
                seg_med_hz=round(med, 0), seg_min_hz=round(lo[1], 0), seg_min_at=round(lo[0], 0),
                seg_max_hz=round(hi[1], 0), drop=bool(drop))


def psd(sig, fs, max_hz=None):
    """Welch PSD（Hanning 窗，50% 重叠）"""
    sig = np.asarray(sig, dtype=float)
    sig = sig - sig.mean()
    nper = min(1024, len(sig))
    if nper < 64:
        return np.array([0.0]), np.array([0.0])
    step = nper // 2
    win = np.hanning(nper)
    acc = np.zeros(nper // 2 + 1)
    cnt = 0
    for i in range(0, len(sig) - nper + 1, step):
        seg = sig[i:i + nper] * win
        acc += np.abs(np.fft.rfft(seg)) ** 2
        cnt += 1
    if cnt == 0:
        return np.array([0.0]), np.array([0.0])
    p = acc / cnt
    f = np.fft.rfftfreq(nper, 1.0 / fs)
    p = p / (fs * np.sum(win ** 2))
    keep = f <= (max_hz if max_hz else fs / 2)
    return f[keep], p[keep]


def csd(x, y, fs):
    """互谱与相干函数（Hanning 窗，50% 重叠），返回 f, gamma2"""
    x = np.asarray(x, float); y = np.asarray(y, float)
    nper = min(1024, len(x))
    if nper < 64:
        return np.array([0.0]), np.array([0.0])
    step = nper // 2
    win = np.hanning(nper)
    sxx = np.zeros(nper // 2 + 1); syy = np.zeros(nper // 2 + 1); sxy = np.zeros(nper // 2 + 1, dtype=complex)
    cnt = 0
    for i in range(0, len(x) - nper + 1, step):
        xa = (x[i:i + nper] - x[i:i + nper].mean()) * win
        ya = (y[i:i + nper] - y[i:i + nper].mean()) * win
        X = np.fft.rfft(xa); Y = np.fft.rfft(ya)
        sxx += np.abs(X) ** 2; syy += np.abs(Y) ** 2; sxy += X * np.conj(Y)
        cnt += 1
    if cnt == 0:
        return np.array([0.0]), np.array([0.0])
    den = sxx * syy
    g = np.abs(sxy) ** 2 / np.maximum(den, 1e-18)
    # 分母接近 0 的频点（几乎没有能量）算不出来，直接置 0，避免出现假的相干度 1.0
    if den.max() > 0:
        g[den < 1e-12 * den.max()] = 0.0
    f = np.fft.rfftfreq(nper, 1.0 / fs)
    return f, g


def cross_spec(x, y, fs):
    """互谱：返回 f, 相位(度), 相干度"""
    x = np.asarray(x, float); y = np.asarray(y, float)
    nper = min(1024, len(x))
    if nper < 64:
        return np.array([0.0]), np.array([0.0]), np.array([0.0])
    step = nper // 2
    win = np.hanning(nper)
    sxx = np.zeros(nper // 2 + 1); syy = np.zeros(nper // 2 + 1)
    sxy = np.zeros(nper // 2 + 1, dtype=complex)
    for i in range(0, len(x) - nper + 1, step):
        xa = (x[i:i + nper] - x[i:i + nper].mean()) * win
        ya = (y[i:i + nper] - y[i:i + nper].mean()) * win
        X = np.fft.rfft(xa); Y = np.fft.rfft(ya)
        sxx += np.abs(X) ** 2; syy += np.abs(Y) ** 2; sxy += X * np.conj(Y)
    den = sxx * syy
    gamma = np.abs(sxy) ** 2 / np.maximum(den, 1e-18)
    if den.max() > 0:
        gamma[den < 1e-12 * den.max()] = 0.0
    # 定义成"滞后角"：实时的相位落后于指令时为正
    phase = np.degrees(np.angle(sxy))
    f = np.fft.rfftfreq(nper, 1.0 / fs)
    return f, phase, gamma


def delay_analysis(log, rate, th=None):
    """从"期望速率 vs 实际速率"的相位差估等效延迟（毫秒）。

    10 Hz 采样只能看 0.5-3 Hz；这个频段的相位随频率近似线性，斜率就是延迟。
    """
    if not rate or len(rate['t']) < 300:
        return None
    fs = rate['fs']
    out = {}
    for axis, des, act in (('roll', rate['rdes'], rate['r']), ('pitch', rate['pdes'], rate['p'])):
        f, ph, gam = cross_spec(des, act, fs)
        band = (f >= 0.5) & (f <= min(3.0, fs / 4))
        if band.sum() < 4:
            continue
        w = gam[band] ** 2
        if w.sum() <= 1e-6:
            continue
        pf = ph[band]; ff = f[band]
        # 加权最小二乘闭式解：phase = a*f + b；去掉动态矩阵与 lstsq，减少一次线性求解
        sw = float(w.sum())
        if sw <= 1e-12:
            continue
        fw = float(np.average(ff, weights=w))
        pfw = float(np.average(pf, weights=w))
        sxx = float(np.average((ff - fw) ** 2, weights=w))
        if sxx <= 1e-12:
            continue
        slope = float(np.average((ff - fw) * (pf - pfw), weights=w) / sxx)
        intercept = pfw - slope * fw
        tau_ms = slope / 360.0 * 1000.0        # 滞后随频率线性增长，斜率即延迟
        fref = 2.0
        phase_ref = float(intercept + slope * fref)      # 2 Hz 处的总相位滞后
        coh_ref = float(np.interp(fref, f, gam))
        # 指令通路上的 FLTT 滤波相位可以精确算出来；FLTD 在环路里，不能简单叠加
        ax = 'RLL' if axis == 'roll' else 'PIT'
        fc = log.parm.get(f'ATC_RAT_{ax}_FLTT')
        if getattr(log, 'is_px4', False):
            fc = None          # PX4 指令通路没有 FLTT 这一级，延迟全算“其余”
        fltt_deg = float(np.degrees(np.arctan(fref / fc))) if fc and fc > 0 else 0.0
        fc_out = fc if fc else 0.0
        fltt_ms = fltt_deg / 360.0 / fref * 1000.0     # 把滤波的角度换成等效毫秒
        out[axis] = dict(
            delay_ms=round(tau_ms, 1),
            lag_2hz=round(phase_ref, 1),
            coherence=round(coh_ref, 2),
            fltt_hz=fc_out,
            fltt_deg=round(fltt_deg, 1),
            fltt_ms=round(fltt_ms, 1),
            residual_ms=round(tau_ms - fltt_ms, 1),
            usable=bool(coh_ref >= 0.5 and 5 <= tau_ms <= 300),
        )
    return out or None


def parse_coverage(log):
    """字节覆盖率：解析到的字节 / 文件大小。低于 97% 说明有记录被跳过。"""
    if not log.raw:
        return dict(pct=0.0, size=log.size, parsed=0)
    last_name, last_row, last_off = log.raw[-1]
    length = 0
    for fmt in log.formats.values():
        if fmt.name == last_name:
            length = fmt.length
            break
    parsed = min(last_off + length, log.size)
    return dict(pct=100.0 * parsed / log.size if log.size else 0.0, size=log.size, parsed=parsed)


def imu_consistency(log, trim_end=0.0):
    """三套 IMU 的陀螺一致性：能提前发现减震老化、安装松动、单 IMU 故障。"""
    insts = sorted({int(r[1]) for r in log.by.get('IMU', [])})
    if len(insts) < 2:
        return None
    data = {}
    cut = (log.t1 - log.t0) / 1e6 - trim_end if trim_end else None
    for i in insts:
        rows = [r for r in log.by['IMU'] if int(r[1]) == i]
        if cut:
            rows = [r for r in rows if log.t(r[0]) <= cut]
        t = np.array([r[0] for r in rows], float) / 1e6
        gx, gy, gz = log.idx('IMU', 'GyrX'), log.idx('IMU', 'GyrY'), log.idx('IMU', 'GyrZ')
        data[i] = (t, np.array([[r[gx], r[gy], r[gz]] for r in rows]))
    base = insts[0]
    tb, gb = data[base]
    out = []
    for i in insts[1:]:
        ti, gi = data[i]
        if len(ti) < 10:
            continue
        a = np.vstack([np.interp(tb, ti, gi[:, k]) for k in range(3)]).T
        d = gb - a
        rms = float(np.sqrt((d ** 2).mean()))
        mx = float(np.abs(d).max())
        out.append(dict(pair=f'IMU{base}-IMU{i}', rms=round(rms, 3), max=round(mx, 2),
                        ok=rms < 0.1))
    return out


def ekf_health(log):
    """EKF 新息与姿态误差：判断是 GPS/罗盘异常还是振动把解算搞崩。"""
    x3 = log.by.get('XKF3', [])
    x4 = log.by.get('XKF4', [])
    if not x3 and not x4:
        return None
    res = {}
    i_ivn = log.idx('XKF3', 'IVN'); i_ive = log.idx('XKF3', 'IVE')
    i_imx = log.idx('XKF3', 'IMX'); i_imy = log.idx('XKF3', 'IMY')
    if x3 and None not in (i_ivn, i_ive, i_imx, i_imy):
        ivn = np.array([r[i_ivn] for r in x3], float)
        ive = np.array([r[i_ive] for r in x3], float)
        imx = np.array([r[i_imx] for r in x3], float)
        imy = np.array([r[i_imy] for r in x3], float)
        res['vel_innov_p95'] = round(float(np.percentile(np.hypot(ivn, ive), 95)), 2)
        res['mag_innov_p95'] = round(float(np.percentile(np.hypot(imx, imy), 95)), 2)
        res['vel_innov_over1'] = round(float(100 * np.mean(np.hypot(ivn, ive) > 1.0)), 1)
        res['mag_innov_over1'] = round(float(100 * np.mean(np.hypot(imx, imy) > 1.0)), 1)
    i_err = log.idx('XKF4', 'errRP')
    if x4 and i_err is not None:
        err = np.abs(np.array([r[i_err] for r in x4], float))
        res['errRP_p95'] = round(float(np.percentile(err, 95)), 3)
        res['errRP_max'] = round(float(err.max()), 3)
    healthy = (res.get('vel_innov_p95', 0) < 0.8 and res.get('mag_innov_p95', 0) < 0.8
               and res.get('errRP_p95', 0) < 0.5)
    res['verdict'] = ('解算健康：新息基本都在 1σ 以内，没有 GPS/罗盘异常的证据' if healthy
                      else '新息偏大，可能有 GPS/罗盘/振动干扰，需要看 XKF 曲线')
    return res


def d_term_stats(log, trim_end=0.0):
    """D 项到底在干什么：输出占比、被飞控限幅的比例、与振动的相关性。"""
    rows = log.by.get('PIDR', [])
    if trim_end:
        cut = (log.t1 - log.t0) / 1e6 - trim_end
        rows = [r for r in rows if log.t(r[0]) <= cut]
    if len(rows) < 50:
        return None
    iP, iI, iD = log.idx('PIDR', 'P'), log.idx('PIDR', 'I'), log.idx('PIDR', 'D')
    iM = log.idx('PIDR', 'Dmod')
    if None in (iP, iI, iD):
        return None
    P = np.array([r[iP] for r in rows], float)
    I = np.array([r[iI] for r in rows], float)
    D = np.array([r[iD] for r in rows], float)
    dmod = np.array([r[iM] for r in rows], float) if iM is not None else None
    rms = lambda a: float(np.sqrt(np.mean(a ** 2)))
    share = rms(D) / max(1e-9, rms(P) + rms(I) + rms(D))
    vib = [r for r in log.by.get('VIBE', []) if int(r[1]) == 0]
    corr = None
    if vib:
        iZ = log.idx('VIBE', 'VibeZ', 4)
        vt = np.array([log.t(r[0]) for r in vib])
        vz = np.array([r[iZ] for r in vib])
        rt = np.array([log.t(r[0]) for r in rows])
        vz_i = np.interp(rt, vt, vz)
        if np.std(vz_i) > 1e-9 and np.std(np.abs(D)) > 1e-9:
            corr = float(np.corrcoef(np.abs(D), vz_i)[0, 1])
    return dict(d_share=round(share, 2), d_rms=round(rms(D), 4), p_rms=round(rms(P), 4),
                corr_vibe=None if corr is None else round(corr, 2),
                dmod_mean=None if dmod is None else round(float(np.mean(dmod)), 2),
                dmod_min=None if dmod is None else round(float(np.min(dmod)), 2))


def rate_metrics(log, trim_end=0.0):
    rows = log.by.get('RATE', [])
    if len(rows) < 10:
        return None
    t = np.array([log.t(r[0]) for r in rows])
    if trim_end and (t[-1] - t[0]) > 4 * trim_end:      # 日志太短就别裁，免得把有效段裁没了
        keep = t < (t[-1] - trim_end)
        rows = [r for r, k in zip(rows, keep) if k]
        t = t[keep]
    iRD, iR = log.idx('RATE', 'RDes', 1), log.idx('RATE', 'R', 2)
    iPD, iP = log.idx('RATE', 'PDes', 4), log.idx('RATE', 'P', 5)
    rdes = np.array([r[iRD] for r in rows]); r = np.array([r[iR] for r in rows])
    pdes = np.array([r[iPD] for r in rows]); p = np.array([r[iP] for r in rows])
    fs = (len(t) - 1) / (t[-1] - t[0]) if t[-1] > t[0] else 0.0
    res = dict(fs=fs, t=t, rdes=rdes, r=r, pdes=pdes, p=p)
    for ax, des, act in (('roll', rdes, r), ('pitch', pdes, p)):
        err = des - act
        res[f'{ax}_rms'] = float(np.sqrt(np.mean(err ** 2)))
        sel = np.abs(des) > 15
        res[f'{ax}_n'] = int(sel.sum())
        res[f'{ax}_follow'] = float(np.sum(np.abs(act[sel])) / max(1e-6, np.sum(np.abs(des[sel])))) if sel.any() else None
    return res


def param_audit(log, th=None, defs=None):
    th = th or config.THRESH
    defs = defs or config.DEFAULTS
    p = log.parm
    out = []
    for axis in ('RLL', 'PIT'):
        P = p.get(f'ATC_RAT_{axis}_P'); D = p.get(f'ATC_RAT_{axis}_D')
        if P and D:
            ratio = D / P
            if ratio > th['d_over_p']:
                out.append(dict(level='warn',
                                text=f'ATC_RAT_{axis}_D/P = {ratio:.2f}（默认量级 0.027），D 相对 P 偏大，'
                                     f'会放大约 20–150 Hz 的振动进入电机输出'))
            d_def = defs.get(f'ATC_RAT_{axis}_D', config.DEFAULTS[f'ATC_RAT_{axis}_D'])
            if D > 3 * d_def:
                out.append(dict(level='warn',
                                text=f'ATC_RAT_{axis}_D = {D:.4f}，是默认 '
                                     f'{d_def} 的 {D / d_def:.1f} 倍'))
    if p.get('INS_HNTCH_ENABLE', 0) == 0:
        out.append(dict(level='major', text='INS_HNTCH_ENABLE = 0：谐波陷波器完全关闭，机架/桨的谐振会直接进陀螺仪'))
    if p.get('INS_LOG_BAT_MASK', 0) == 0:
        out.append(dict(level='major', text='INS_LOG_BAT_MASK = 0：没有 batch 原始采样，做不了高频 FFT（需复飞一次采集）'))
    if p.get('ATC_RAT_RLL_SMAX', 0) == 0:
        out.append(dict(level='info', text='ATC_RAT_RLL_SMAX = 0：P+D 压摆率限制未启用（D 大 + 振动大时这是最后一道保险）'))
    ang = p.get('ATC_ANG_RLL_P')
    if ang and ang > 5:
        out.append(dict(level='info', text=f'ATC_ANG_RLL_P = {ang}（默认 4.5），外环偏激进'))
    return out


def build_suggestions(log, th, vib, mot, att, rate, prev=None, defs=None, ranges=None, pm_version=''):
    """规则算出「参数 → 建议值」。只做保守单步，宁可少改不可乱改。"""
    p = log.parm
    out = []
    vib_bad = bool(vib) and (vib[0]['p95'][2] > th['vibe_warn'] or vib[0]['clip_sum'] > 0)

    for ax in ('RLL', 'PIT'):
        D = p.get(f'ATC_RAT_{ax}_D')
        P = p.get(f'ATC_RAT_{ax}_P')
        if not D or not P:
            continue
        defs = defs or config.DEFAULTS
        dflt = defs.get(f'ATC_RAT_{ax}_D', config.DEFAULTS[f'ATC_RAT_{ax}_D'])
        if D > max(3 * dflt, th['d_over_p'] * P):
            ideal = 0.03 * P                  # 按默认 P/D 比例（0.135/0.0036≈0.027）
            new = max(ideal, 0.7 * D, dflt)   # 也不低于出厂默认
            prev_sug = {}
            if prev:
                prev_sug = {g['param']: g['suggested'] for g in prev.get('suggestions', [])}
            pv = (prev or {}).get('metrics', {}).get('vibe_p95')
            cur_v = vib[0]['p95'][2] if vib else None
            applied = prev_sug.get(f'ATC_RAT_{ax}_D')
            if (applied is not None and isinstance(applied, (int, float))
                    and abs(D - applied) < 1e-6 and pv and cur_v and cur_v > pv * 0.95):
                out.append(dict(param=f'ATC_RAT_{ax}_D', current=round(D, 4), suggested='暂不改',
                                reason=f'上次已经按建议降到 {applied:g}，振动只从 {pv} 变成 {cur_v}，'
                                       f'没实质改善——继续降 D 收益很小，先查桨和减震',
                                confidence='中'))
                continue
            note = '（上次也提过这条，还没执行）' if applied is not None else ''
            out.append(dict(param=f'ATC_RAT_{ax}_D', current=round(D, 4), suggested=round(new, 4),
                            reason=f'D/P={D / P:.3f}，远高于默认量级 0.027；按默认比例回调，单次最多降 30%{note}',
                            confidence='中'))

    hov = p.get('MOT_THST_HOVER')
    if mot and hov and mot.get('hover_throttle'):
        real = mot['hover_throttle']
        if abs(real - hov) > th['hover_mismatch']:
            rmin, rmax = 0.1, 0.8
            if ranges and 'MOT_THST_HOVER' in ranges:
                rmin = ranges['MOT_THST_HOVER'].get('rmin') or rmin
                rmax = ranges['MOT_THST_HOVER'].get('rmax') or rmax
            target = min(rmax, max(rmin, round(real, 2)))
            ver = pm_version or ''
            clamp_note = ('' if target == round(real, 2)
                          else f'；实测 {real:.2f} 超出官方量程 {rmin}–{rmax}'
                               f'{("（" + ver + "）") if ver else ""}，'
                               f'动力余量可能严重不足，先考虑减重或换桨')
            enough = mot.get('hover_samples', 0) >= 30
            out.append(dict(param='MOT_THST_HOVER', current=round(hov, 3), suggested=target,
                            reason='日志实测悬停油门与参数不符。这是按 PWM 反推的近似值'
                                   '（已扣 MOT_SPIN_MIN/MAX，未计 MOT_THST_EXPO，误差约 ±5%）；'
                                   '改完悬停飞一会儿让飞控自己学更准'
                                   + clamp_note
                                   + ('' if enough else '（悬停样本偏少，仅供参考）'),
                            confidence='高' if enough else '中'))

    if p.get('INS_LOG_BAT_MASK', 0) == 0:
        out.append(dict(param='INS_LOG_BAT_MASK', current=0, suggested=1,
                        reason='没开批量采样，永远算不出振动频率；下一次飞行前打开',
                        confidence='高'))
    lbm = p.get('LOG_BITMASK')
    if lbm is not None and int(lbm) >= 0 and not (int(lbm) & 1):
        out.append(dict(param='LOG_BITMASK', current=int(lbm), suggested=int(lbm) | 1,
                        reason='按多数固件的约定把最低位（快速记录）打开；各位的含义随固件版本可能变化，'
                               '以本机参数说明为准。要频谱请优先用 INS_LOG_BAT_MASK',
                        confidence='中'))

    if p.get('INS_HNTCH_ENABLE', 0) == 0 and vib_bad:
        out.append(dict(param='INS_HNTCH_ENABLE', current=0, suggested='暂不改',
                        reason='陷波要填频率，而这份日志没有可用的频谱；先按上面两项把数据采齐',
                        confidence='—'))

    if vib_bad:
        out.append(dict(param='（所有 PID 增益）', current='—', suggested='暂不改',
                        reason=f'振动 Z 轴 p95 {vib[0]["p95"][2]:.1f} m/s²、削顶 {vib[0]["clip_sum"]} 次，'
                               f'此时调 PID 是在噪声上调参；先把桨、电机、减震处理好',
                        confidence='高'))
    return out


MODE_NAMES = {0: 'Stabilize 自稳', 1: 'Acro 特技', 2: 'AltHold 定高', 3: 'Auto 自动航线',
              4: 'Guided 引导', 5: 'Loiter 定点', 6: 'RTL 返航', 7: 'Circle 绕圈', 9: 'Land 降落',
              11: 'Drift 漂移', 13: 'Sport 运动', 14: 'Flip 翻滚', 15: 'Autotune 自调参',
              16: 'PosHold 定高定点', 17: 'Brake 刹车', 18: 'Throw 抛飞', 21: 'SmartRTL 智能返航',
              22: 'FlowHold 光流定高', 23: 'Follow 跟随', 24: 'ZigZag 之字', 25: 'SystemID 系统辨识'}

MSG_NOTES = [
    ('Thrust Loss', '推力损失检查：飞控认为某路电机出力不足（括号里是编号），常见于桨损、电机或电调故障、电池压降过大'),
    ('MotorEStop', '电机急停信号被触发，相当于强行切断动力——这一条出现在坠机前最后几秒'),
    ('GPS Glitch', 'GPS 跳变或罗盘异常，位置/姿态会瞬时不稳'),
    ('Compass error', '罗盘（磁力计）异常'),
    ('lane switch', '姿态解算在几套冗余通道之间切换；切换本身是保护动作，但通常说明前面出过问题'),
    ('EKF primary changed', '主姿态解算通道换了'),
    ('Frame:', '机架类型'),
    ('RCOut', '输出通道配置'),
    ('ArduCopter V', '固件版本'),
]

ERR_NOTES = {
    'THRUST_LOSS_CHECK': '推力损失检查触发：某路电机出力不足',
    'COMPASS': '罗盘（磁力计）故障，常见于线缆干扰、校准问题',
    'GPS': 'GPS 故障或信号丢失',
    'EKF_PRIMARY': '主 EKF 通道切换',
    'FAILSAFE_BATT': '电池低压保护触发',
    'FAILSAFE_GPS': 'GPS 失效保护触发',
    'FAILSAFE_EKFINAV': 'EKF 失效保护触发',
    'CRASH_CHECK': '坠机检测',
    'BARO': '气压计故障',
}


def param_file_lines(log, sugg, note=''):
    """生成 ArduPilot/Mission Planner 可导入的 .param 内容（只含有数值建议的项）。"""
    lines = [f'# SmartTune {config.VERSION} 生成，导入前请逐条核对',
             f'# 来源日志：{os.path.basename(log.path)}',
             f'# 方法：规则单步建议，改完必须复飞验证']
    if note:
        lines.append(f'# {note}')
    for g in sugg:
        val = g['suggested']
        if isinstance(val, (int, float)):
            v = f'{val:g}'
            lines.append(f'{g["param"]},{v}')
            lines.append(f'#   ↑ 原值 {g["current"]:g}；{g["reason"]}')
    if len(lines) <= 3:
        lines.append('# 本次没有可执行的数值建议')
    return '\n'.join(lines) + '\n'


def events(log):
    out = []
    is_px4 = getattr(log, 'is_px4', False)
    notes = MSG_NOTES
    if is_px4:
        from . import px4log
        notes = MSG_NOTES + px4log.MSG_NOTES_PX4
    for row in log.by.get('MSG', []):
        s = row[1]
        s = s.decode('ascii', 'ignore').strip() if isinstance(s, bytes) else str(s)
        s = s.rstrip('\x00').strip()
        if s:
            note = next((n for k, n in notes if k in s), '')
            out.append(dict(t=round(log.t(row[0]), 1), kind='MSG', text=s, note=note))
    for row in log.by.get('ERR', []):
        name = config.ERR_NAMES.get(int(row[1]), row[1])
        out.append(dict(t=round(log.t(row[0]), 1), kind='ERR',
                        text=f'{name} 错误码 {int(row[2])}',
                        note=ERR_NOTES.get(name, '飞控内部错误记录')))
    prev = None
    names = getattr(log, 'mode_names', MODE_NAMES)
    for row in log.by.get('MODE', []):
        if row[1] != prev:
            num = int(row[1])
            label = names.get(num, num)
            out.append(dict(t=round(log.t(row[0]), 1), kind='MODE',
                            text=('模式切换 → ' if not is_px4 else '模式 → ') + f'{label}',
                            note=''))
            prev = row[1]
    return out


def attitude_extremes(log):
    rows = log.by.get('ATT', [])
    if not rows:
        return None
    iR, iP = log.idx('ATT', 'Roll', 2), log.idx('ATT', 'Pitch', 4)
    roll = np.array([r[iR] for r in rows]); pitch = np.array([r[iP] for r in rows])
    t = np.array([log.t(r[0]) for r in rows])
    i = int(np.argmax(np.abs(roll)))
    return dict(max_abs_roll=float(np.abs(roll).max()), max_abs_pitch=float(np.abs(pitch).max()),
                t_at_max=float(t[i]))


def battery(log):
    rows = log.by.get('BAT', [])
    if not rows:
        return None
    iV, iC, iT = log.idx('BAT', 'Volt', 2), log.idx('BAT', 'Curr', 4), log.idx('BAT', 'CurrTot', 5)
    v = np.array([r[iV] for r in rows]); c = np.array([r[iC] for r in rows])
    tot = np.array([r[iT] for r in rows])
    return dict(v0=float(v[0]), vmin=float(v.min()), v1=float(v[-1]),
                imax=float(c.max()), imean=float(c.mean()), mah=float(tot[-1] - tot[0]))


def motor_output(log, th=None):
    rows = log.by.get('RCOU', [])
    if not rows:
        return None
    n, note = frame_motors(log)
    if n <= 0:
        return dict(n=len(rows), count=0, armed=0, sat_pct=0.0, mx_median=0.0,
                    hover_pwm=None, hover_throttle=None, hover_samples=0, note=note)
    arr = np.array([[r[i] for i in range(1, n + 1)] for r in rows], dtype=float)
    mx = arr.max(axis=1)
    # 悬停推力口径：ArduPilot 按“最大那一路的 PWM”反推；PX4 的 control 是每路归一化推力，
    # 总推力对应四路均值（每路分别被混控偏置拉高拉低），用最大会偏高（log_29: max 0.655 vs 均值 0.605）
    hser = arr.mean(axis=1) if getattr(log, 'is_px4', False) else mx
    armed = mx > 1150
    pwm_med = float(np.median(mx[armed])) if armed.any() else 0.0
    # 悬停油门：优先取"悬停油门区间"的样本；样本不够才退回全部已武装段
    # 区间可由 collect 传入的 th 覆盖；1400/1750 是默认经验值
    if th:
        hover_lo = th.get('motor_hover_lo', config.THRESH['motor_hover_lo'])
        hover_hi = th.get('motor_hover_hi', config.THRESH['motor_hover_hi'])
    else:
        hover_lo = config.THRESH['motor_hover_lo']
        hover_hi = config.THRESH['motor_hover_hi']
    band = hser[(hser > hover_lo) & (hser < hover_hi)]
    use = band if len(band) >= 30 else hser[armed]
    pwm_h = float(np.median(use)) if len(use) else pwm_med
    if getattr(log, 'is_px4', False):
        # PX4 的 actuator_motors.control 本身就是 0–1 归一化推力（没有 SPIN_MIN 缩放），
        # 适配层把伪 PWM 定义成 1000+1000*control，所以直接减 1 就是推力
        smin, smax = 0.0, 1.0
    else:
        smin = float(log.parm.get('MOT_SPIN_MIN', 0.15))
        smax = float(log.parm.get('MOT_SPIN_MAX', 0.95))
    span = max(1e-3, smax - smin)
    # ArduPilot 的油门 0-1 是经 MOT_SPIN_MIN..MAX 映射到 PWM 的，不能直接拿 1000-2000 当 0-1
    thr = ((pwm_h / 1000.0 - 1.0) - smin) / span
    thr = float(min(0.95, max(0.05, thr)))
    return dict(n=len(rows), count=n, armed=int(armed.sum()),
                sat_pct=float(100 * np.sum(mx > 1940) / max(1, armed.sum())),
                mx_median=pwm_med, hover_pwm=round(pwm_h, 0),
                hover_throttle=round(thr, 3), hover_samples=int(len(band)))


def motor_balance(log):
    """各电机输出在悬停段的离散度：偏高的一路说明那个电机/桨更吃力。"""
    n, note = frame_motors(log)
    rows = log.by.get('RCOU', [])
    if n <= 0:
        return dict(count=0, note=note, samples=0, mean=[], spread=None, dev=[], worst=None, healthy=None)
    if len(rows) < 100:
        return None
    arr = np.array([[r[i] for i in range(1, n + 1)] for r in rows], float)
    mx = arr.max(axis=1)
    band = (mx > 1400) & (mx < 1750)          # 悬停油门区间
    if band.sum() < 50:
        band = mx > 1150                       # 退而求其次：全部飞行段
    sub = arr[band]
    mean = sub.mean(axis=0)
    if (mean <= 0).any():
        return dict(count=int(n), note='有电机没输出（可能是变距或通道未启用），不做平衡判断',
                    samples=int(band.sum()), mean=[], spread=None, dev=[], worst=None,
                    healthy=None)
    base = float(mean.mean())
    dev = [round(float(100 * (m / base - 1)), 1) for m in mean]
    spread = round(float(mean.max() - mean.min()), 0)
    worst = int(np.argmax(np.abs(dev)))
    return dict(count=int(n), note=note, samples=int(band.sum()),
                mean=[round(float(m)) for m in mean],
                spread=spread, dev=dev, worst=worst + 1, healthy=spread < 80)


def battery_health(log):
    """用电流阶跃估个内阻，看电池和接头状态。"""
    rows = log.by.get('BAT', [])
    iV = log.idx('BAT', 'Volt'); iC = log.idx('BAT', 'Curr')
    if len(rows) < 50 or iV is None or iC is None:
        return None
    v = np.array([r[iV] for r in rows], float)
    c = np.array([r[iC] for r in rows], float)
    dv = np.diff(v); di = np.diff(c)
    sel = (np.abs(di) > 20) & (c[:-1] > 30)
    rint = None
    if sel.sum() >= 3:
        val = float(np.median(-dv[sel] / di[sel]) * 1000)
        if 0 < val < 500:          # 负值或几百毫欧都是噪声，宁可不报
            rint = round(val, 1)
    return dict(rint_mohm=rint, vmin=round(float(v.min()), 2),
                imax=round(float(c.max()), 1), steps=int(sel.sum()))


def step_response(log, rate, rc_sat_times=None, min_amp=20.0, std_pre=6.0, std_post_ratio=0.35):
    """从速率指令里自动切阶跃段，量超调/上升时间/调节时间。

    10 Hz 采样，时间分辨率 0.1 s：上升时间短于 0.2 s 的一律标成"太快，测不准"。
    """
    if not rate:
        return None
    t = rate['t']
    fs = rate['fs']
    out = dict(segments=[], rejected=0, note='')
    for axis, des, act in (('roll', rate['rdes'], rate['r']), ('pitch', rate['pdes'], rate['p'])):
        d = np.diff(des)
        idx = np.where(np.abs(d) > max(8.0, min_amp * 0.4))[0]
        if not len(idx):
            continue
        groups = []
        for i in idx:
            if groups and i - groups[-1][-1] <= 4:
                groups[-1].append(i)
            else:
                groups.append([i])
        for g in groups:
            i0, i1 = g[0], g[-1]
            pre = des[max(0, i0 - int(0.8 * fs)):i0]
            post = des[i1 + int(0.9 * fs): i1 + int(2.6 * fs)]
            if len(pre) < 5 or len(post) < 8:
                out['rejected'] += 1
                continue
            pre_m = float(np.median(pre))
            post_m = float(np.median(post))
            amp = post_m - pre_m
            if abs(amp) < min_amp or np.std(pre) > std_pre or np.std(post) > std_post_ratio * abs(amp):
                out['rejected'] += 1
                continue
            # 阶跃 ≠ 脉冲：指令起跳后要在新值上「停住」（≥1.2 s 不回头越过中点），
            # 否则是打杆冲一下又回来，量出来的「超调」是几百 % 的假数（PX4 50 Hz 日志常见）
            hold_n = max(int(1.2 * fs), 8)
            s0 = i1 + max(1, int(0.1 * fs))        # 跳起沿后留 0.1 s，再要求停在新区间
            win_des = des[s0:s0 + hold_n]
            if len(win_des) < hold_n:
                out['rejected'] += 1
                continue
            mid = pre_m + 0.5 * amp
            if not np.all((win_des - mid) * np.sign(amp) > 0):
                out['rejected'] += 1
                continue
            # 饱和：这段时间电机是否贴上限
            sat = False
            if rc_sat_times is not None:
                t0, t1 = t[i0], t[min(len(t) - 1, i1 + int(2.0 * fs))]
                sat = bool(np.any((rc_sat_times >= t0) & (rc_sat_times <= t1)))
            if sat:
                out['rejected'] += 1
                continue
            win = slice(i0, min(len(t), i1 + int(3.0 * fs)))
            y = act[win]
            norm = (y - pre_m) / amp
            tl = t[win] - t[i0]
            # 上升时间 10%→90%
            i10 = np.where(norm >= 0.1)[0]
            i90 = np.where(norm >= 0.9)[0]
            rise = None
            if len(i10) and len(i90) and i90[0] >= i10[0]:
                rise = float(tl[i90[0]] - tl[i10[0]])
                if rise < max(0.06, 2.0 / fs):      # 采样率不够，测不准（AP 10 Hz → 0.2 s；PX4 50 Hz → 0.06 s）
                    rise = None
            over = float(max(0.0, (norm.max() - 1.0) * 100))
            dev = np.where(np.abs(norm - 1.0) > 0.05)[0]
            settle = float(tl[dev[-1]]) if len(dev) else 0.0
            steady = float(norm[-max(3, int(0.5 * fs)):].mean() - 1.0)
            out['segments'].append(dict(axis=axis, t=round(float(t[i0]), 1),
                                        amp=round(float(amp), 1),
                                        rise=None if rise is None else round(rise, 2),
                                        overshoot=round(over, 1),
                                        settle=round(settle, 2),
                                        steady_err=round(steady * 100, 1)))
    if out['segments']:
        ov = [x['overshoot'] for x in out['segments']]
        out['avg_overshoot'] = round(float(np.mean(ov)), 1)
        out['max_overshoot'] = round(float(np.max(ov)), 1)
        out['note'] = f'自动找到 {len(out["segments"])} 段可用阶跃'
    else:
        out['note'] = ('没有检测到可用于评估的阶跃。这份日志主要是悬停和小幅修正，'
                       '想要量超调/上升时间，下次在自稳或定高模式下打 3 次同幅度、快速的杆再飞一次。')
    return out


def quality_gate(log, vib, mot, imu_hz, th):
    checks = []
    if imu_hz < th['imu_min_hz']:
        checks.append(dict(name='IMU 记录率', level='warn',
                           detail=f'{imu_hz:.0f} Hz，奈奎斯特 {imu_hz / 2:.1f} Hz：做不了频谱和陷波建议，'
                                  f'但时域判断（超调、跟随、饱和）不受影响。'
                                  f'要频谱优先开 INS_LOG_BAT_MASK'))
    else:
        checks.append(dict(name='IMU 记录率', level='ok', detail=f'{imu_hz:.0f} Hz'))
    if vib:
        px4 = bool(getattr(log, 'is_px4', False))
        w = vib_worst(vib)
        inst = vib_inst(vib)
        z95 = w['p95'][2]
        nm = f'加速度振动指标 p95（最差 IMU{inst}）' if px4 else '振动 Z 轴 p95'
        lo, hi = th['vibe_warn'], th['vibe_fail']
        if z95 > hi:
            checks.append(dict(name=nm, level='fail',
                               detail=f'{z95:.1f} m/s²（>{hi:g} 超线；'
                                      + ('Flight Review 红区' if px4 else '严重') + '）'))
        elif z95 > lo:
            checks.append(dict(name=nm, level='warn',
                               detail=f'{z95:.1f} m/s²（{lo:g}–{hi:g} 偏高）'))
        else:
            checks.append(dict(name=nm, level='ok', detail=f'{z95:.1f} m/s²（<{lo:g}）'))
        frac = float(np.mean(w['clip'] > 0)) if len(w['clip']) else 0.0
        mx = int(w['clip_max'])
        if frac > 0.05:
            checks.append(dict(name='加速度计削顶', level='fail',
                               detail=f'{frac * 100:.0f}% 的采样点有削顶（最大单次 {mx} 次），'
                                      f'不是偶发冲击，这段时间的数据不可用'))
        elif frac > 0:
            checks.append(dict(name='加速度计削顶', level='warn',
                               detail=f'只有 {frac * 100:.1f}% 的采样点削顶（最大 {mx} 次），像是落地/撞机的瞬间'))
        else:
            checks.append(dict(name='加速度计削顶', level='ok', detail='无'))
    if getattr(log, 'time_resets', 0) > 0:
        checks.append(dict(name='日志时间轴', level='warn',
                           detail=f'时间戳回绕 {log.time_resets} 次，说明中途重启或断电，'
                                  f'后面的时长/统计可能跨了两次上电'))
    if mot:
        lv = 'warn' if mot['sat_pct'] > th['motor_sat_pct'] else 'ok'
        checks.append(dict(name='电机饱和', level=lv, detail=f'{mot["sat_pct"]:.1f}% 时间贴上限'))
    errs = [e for e in log.by.get('ERR', [])]
    if errs:
        checks.append(dict(name='飞控报错', level='warn',
                           detail=f'{len(errs)} 条，首条 {config.ERR_NAMES.get(int(errs[0][1]), errs[0][1])}'))
    return checks


BOARD_HINTS = ('CUAV', 'Pixhawk', 'Holybro', 'Matek', 'Pixracer', 'Cube', 'Durandal',
               'H743', 'F405', 'F765', 'H757', 'SITL', 'Beast', 'Kakute', 'SpeedyBee')


def _clean_msgs(log, n=40):
    out = []
    for r in log.by.get('MSG', [])[:n]:
        s = r[1]
        s = s.decode('ascii', 'ignore') if isinstance(s, bytes) else s
        s = s.rstrip('\x00').strip()
        if s:
            out.append(s)
    return out


def board_name(log):
    """飞控板名。ArduPilot 打印顺序：ArduCopter → ChibiOS → 板名+序列号；PX4 取 header 的 ver_hw。"""
    if getattr(log, 'is_px4', False):
        return getattr(log, 'board', 'PX4 飞控')
    txt = _clean_msgs(log)
    for t in txt:
        if t.startswith(('ArduCopter', 'ChibiOS', 'Param space', 'RC Protocol', 'RCOut',
                         'New mission', 'New rally', 'New fence', 'Frame:', 'GPS',
                         'PreArm:', 'EKF')):
            continue
        parts = t.split()
        # 板名行通常带 8 位十六进制的序列号
        if len(parts) >= 2 and any(len(x) == 8 and all(c in '0123456789ABCDEF' for c in x) for x in parts[1:]):
            return parts[0]
        if any(k in t for k in BOARD_HINTS):
            return parts[0]
    return '未知飞控'


def frame_motors(log):
    """按 FRAME_CLASS 推断电机数量；推不出来就按实际有输出的通道数。"""
    table = {1: 4, 2: 6, 3: 8, 4: 8, 5: 6, 7: 3, 9: 2, 10: 2, 12: 12, 13: 10}
    fc = log.parm.get('FRAME_CLASS')
    if isinstance(fc, (int, float)) and int(fc) in (6, 8, 11):
        return 0, '直升机/单旋翼机架，舵机输出不适用多旋翼的电机平衡判断'
    guess = table.get(int(fc)) if isinstance(fc, (int, float)) else None
    rows = log.by.get('RCOU', [])
    active = 0
    if rows:
        arr = np.array([[r[i] for i in range(1, min(15, len(r)))] for r in rows], float)
        active = int(sum(1 for col in arr.T if col.max() > 1200))
    if guess and active and guess != active:
        return min(guess, active), f'FRAME_CLASS 说 {guess} 个，实际有输出的是 {active} 个，按 {min(guess, active)} 算'
    n = guess or active or 4
    return n, ''


def meta(log, ev, imu_hz):
    if getattr(log, 'is_px4', False):
        return dict(file=os.path.basename(log.path), firmware=log.firmware, board=log.board,
                    frame=log.frame_text(), duration=round(log.duration, 1),
                    boot_offset=round(log.t0 / 1e6, 1), imu_hz=round(imu_hz, 1),
                    records=getattr(log, '_nrec', len(log.raw)), message_types=len(log.by),
                    time_resets=0, flavor='px4')
    txt = [e['text'] for e in ev if e['kind'] == 'MSG' and e['t'] < 5]
    fw = next((t for t in txt if t.startswith('ArduCopter')), '未知')
    board = board_name(log)
    board = ' '.join(board.split()[:1]) if len(board.split()) > 2 else board
    frame = next((t.replace('Frame: ', '') for t in txt if t.startswith('Frame:')), '未知')
    return dict(file=os.path.basename(log.path), firmware=fw, board=board, frame=frame,
                duration=round(log.duration, 1), boot_offset=round(log.t0 / 1e6, 1),
                imu_hz=round(imu_hz, 1), records=len(log.raw), message_types=len(log.by),
                time_resets=getattr(log, 'time_resets', 0))


def findings_common(log, meta_, vib, att, th, rate=None, delay=None):
    """AP / PX4 共用的结论（振动、削顶、采样率、延迟、跟随、姿态）；措辞按 flavor 分支。"""
    px4 = bool(getattr(log, 'is_px4', False))
    out = []
    if vib and vib_worst(vib)['p95'][2] > th['vibe_warn']:
        z = vib_worst(vib)
        inst = vib_inst(vib)
        frac = float(np.mean(z['clip'] > 0)) if len(z['clip']) else 0.0
        lvl = 'fail' if (z['p95'][2] > th['vibe_fail'] or frac > 0.05) else 'warn'
        ev = (f'accel_vibration_metric p95 {z["p95"][2]:.1f} m/s²、峰值 {z["mx"][2]:.1f} m/s²（三颗 IMU 里'
              f'最差 IMU{inst}）、加速度计削顶 {z["clip_sum"]} 次；Flight Review 画的两条线是 '
              f'{th["vibe_px4_warn"]:g}（橙）/ {th["vibe_fail"]:g}（红）m/s²' if px4 else
              f'Z 轴 p95 {z["p95"][2]:.1f} m/s²、峰值 {z["mx"][2]:.0f} m/s²、'
              f'加速度计削顶 {z["clip_sum"]} 次')
        # 振动动作：按“陀螺陷波是否已开”分支；accel_vibration_metric 是加速度侧指标，陀螺陷波降不了它
        act_px4 = ('先看陀螺频谱有没有桨频峰、把陷波开起来（见参数体检的 IMU_GYRO_DNF_EN 行），'
                   '再查桨动平衡/电机轴承/机架螺丝与减震垫；振动没压下来之前，'
                   '任何 P/D 调整都只是在噪声上做文章')
        if px4:
            _parm = getattr(log, 'parm', {}) or {}
            _dnf = int(_parm.get('IMU_GYRO_DNF_EN', 0) or 0)
            _nf0 = float(_parm.get('IMU_GYRO_NF0_FRQ', 0) or 0)
            if _dnf > 0 or _nf0 > 0:
                _on = '、'.join(x for x in [
                    (f'IMU_GYRO_DNF_EN={_dnf}' if _dnf > 0 else ''),
                    (f'IMU_GYRO_NF0_FRQ={_nf0:g} Hz' if _nf0 > 0 else '')] if x)
                act_px4 = (f'陀螺陷波已开（{_on}），但 accel_vibration_metric 是加速度计侧的指标，'
                           f'陀螺陷波降不了它：接下来靠桨动平衡/电机轴承/机架螺丝与减震垫压机械振动；'
                           f'振动没压下来之前，任何 P/D 调整都只是在噪声上做文章')
        out.append(dict(level=lvl, title='振动指标偏高（红区），先别动 PID' if px4 else '振动超标，先别动 PID',
                        evidence=ev,
                        action=(act_px4 if px4 else
                                '桨动平衡、电机轴承、机架螺丝与减震垫逐项排查；振动没压下来之前，'
                                '任何 P/D 调整都只是在噪声上做文章')))
    if vib and len(vib_worst(vib)['clip']):
        w = vib_worst(vib)
        frac = float(np.mean(w['clip'] > 0))
        if frac > 0.05:
            out.append(dict(level='fail', title='加速度计持续削顶，这段数据不可用',
                            evidence=(f'{100 * frac:.0f}% 的采样点有削顶' if px4 else
                                      f'{frac * 100:.0f}% 的采样点有削顶，最大单次 {w["clip_max"]} 次'),
                            action='先确认这段时间是不是撞机或硬着陆；'
                                   '削顶期间算出来的振动、速率都没有参考价值'))
    if meta_['imu_hz'] < th['imu_min_hz']:
        ev = (f'IMU 记录率 {meta_["imu_hz"]:.0f} Hz（奈奎斯特 {meta_["imu_hz"] / 2:.1f} Hz）' if px4 else
              f'IMU 记录率 {meta_["imu_hz"]:.0f} Hz（奈奎斯特 {meta_["imu_hz"] / 2:.1f} Hz），'
              f'电机谐振在 60–150 Hz，采样不足')
        out.append(dict(level='warn', title='日志采样率不够，做不了频谱', evidence=ev,
                        action=('PX4 要看高频振动可开 SDLOG_PROFILE 里的高率 IMU 位或 sensor_gyro_fft，'
                                '复飞 60 s 悬停') if px4 else
                               '下次飞行前设 INS_LOG_BAT_MASK=1，复飞 60 s 悬停后再谈陷波；'
                               '如果还想让 IMU 以更高频率落盘，查一下本机固件的 LOG_BITMASK 说明，'
                               '位数含义各版本可能不同'))
    if rate and delay:
        for ax, name in (('roll', '横滚'), ('pitch', '俯仰')):
            d = delay.get(ax)
            if d and d.get('usable') and d['delay_ms'] > 80:
                out.append(dict(level='warn', title=f'{name}环路的等效延迟偏大',
                                evidence=f'2 Hz 处实际比指令滞后 {d["lag_2hz"]}°，折合 {d["delay_ms"]} ms'
                                         f'（相干度 {d["coherence"]}）',
                                action=('延迟吃相位，P 很难加上去。查 IMU_GYRO_CUTOFF / 速率环 D 项低通 / '
                                        '电调协议，再考虑动增益') if px4 else
                                       '延迟吃相位，P 很难加上去。先看 FLTD/FLTT 是不是设得太低、'
                                       '电调/电机响应是否偏慢，再考虑动增益'))
    if rate:
        for ax, name in (('roll', '横滚'), ('pitch', '俯仰')):
            g = rate.get(f'{ax}_follow')
            n = rate.get(f'{ax}_n') or 0
            if g is not None and g < 0.35 and n >= 20:
                out.append(dict(level='warn', title=f'{name}轴几乎不跟随指令',
                                evidence=f'幅度超过 15 deg/s 的指令有 {n} 个采样点，实际只跟到 {g * 100:.0f}%',
                                action=('先确认这一段是不是撞机或失控；如果是正常飞行段，查分配矩阵、'
                                        '桨方向与电机') if px4 else
                                       '先确认这一段是不是撞机或失控；如果是正常飞行段，查该轴的电机输出、'
                                       '桨的方向和混控配置'))
    if att and att['max_abs_roll'] > th['attitude_fail_deg']:
        out.append(dict(level='fail', title='架次末段姿态失控',
                        evidence=f'{att["t_at_max"]:.1f} s 处 Roll 达 {att["max_abs_roll"]:.0f}°'
                                 + ('' if px4 else '，日志在此结束'),
                        action=('和飞手/现场记录对照：是主动测试、撞地还是失控——它决定下面这些数字有没有意义'
                                if px4 else
                                '这一段要和飞手/现场记录对照：是主动测试、撞地还是失控，'
                                '决定了 PID 建议有没有意义')))
    return out


def findings(log, meta_, vib, mot, bat, att, audit, th, rate=None, delay=None, defs=None):
    p = log.parm
    out = findings_common(log, meta_, vib, att, th, rate=rate, delay=delay)
    if p.get('INS_HNTCH_ENABLE', 0) == 0:
        out.append(dict(level='major', title='谐波陷波器是关的',
                        evidence='INS_HNTCH_ENABLE = 0，机架与桨的谐振直接从陀螺仪进到速率环',
                        action='先采到频谱再配 FREQ/BW/ATT；没有频谱就开陷波等于蒙频率'))
    d = p.get('ATC_RAT_RLL_D'); pp = p.get('ATC_RAT_RLL_P')
    if d and pp and d / pp > th['d_over_p']:
        out.append(dict(level='warn', title='D 相对 P 偏重，正在放大噪声',
                        evidence=f'RLL D/P = {d / pp:.3f}（默认量级约 0.027），D = {d:.4f}，是默认的 '
                                 f'{d / (defs or config.DEFAULTS).get("ATC_RAT_RLL_D", config.DEFAULTS["ATC_RAT_RLL_D"]):.1f} 倍',
                        action='振动没治之前，D 越大越糟；建议先把 D 降到 0.005–0.008 区间试飞，确认抖动变化再定'))
    hov = p.get('MOT_THST_HOVER')
    if mot and hov and mot.get('hover_throttle'):
        real = mot['hover_throttle']
        if abs(real - hov) > th['hover_mismatch']:
            out.append(dict(level='warn', title='MOT_THST_HOVER 与实际悬停油门对不上',
                            evidence=f'参数写 {hov:.2f}，日志里悬停段最大输出中位数折算约 {real:.2f}',
                            action='这直接影响高度环与自动模式，改完再做一次悬停学习（或手动填入实测值）'))
    return out


def collect(log, trim_end=5.0, window=10.0, thresh=None, prev=None):
    """一次性产出报告所需的全部数据（JSON 可序列化的部分放在 summary 里）"""
    th = dict(config.THRESH)
    if thresh:
        th.update(thresh)
    is_px4 = bool(getattr(log, 'is_px4', False))
    if is_px4 and not (thresh and ('vibe_warn' in thresh or 'vibe_fail' in thresh)):
        # PX4 的 accel_vibration_metric 跟 AP 的 VIBE 不是一个量，阈值分开（Flight Review 的绿/橙/红）
        th['vibe_warn'] = th['vibe_px4_warn']
        th['vibe_fail'] = th['vibe_px4_fail']
    vib = vibration(log)
    imu_hz = imu_rate(log, 0)
    rate = rate_metrics(log, trim_end=trim_end)
    mot = motor_output(log, th)
    if is_px4 and mot and mot.get('hover_throttle'):
        log._hover_meas = mot['hover_throttle']       # px4gain 的 jerk 换算用实测悬停推力
    bat = battery(log)
    att = attitude_extremes(log)
    wins = vibration_windows(log, None, window)
    ev = events(log)
    m = meta(log, ev, imu_hz)
    cov = parse_coverage(log)
    imu_c = imu_consistency(log, trim_end=trim_end)
    if is_px4:
        from . import px4log
        defs = dict(config.PX4_DEFAULTS)
        docs, pm_version, ranges = {}, '', {}
        audit = px4log.audit(log, th, defs)
        ekf = px4log.ekf_health(log)
        if ekf is not None:
            ekf['resets'] = px4log.reset_summary(log)
        dterm = None
    else:
        # 参数默认值/量程：优先用 ArduPilot 官方元数据，没有就用内置表
        docs, pm_version = {}, ''
        try:
            from . import pmdocs
            keys = sorted(set(list(config.DEFAULTS.keys()) + list(config.PARAM_TABLE)))
            docs, pm_version = pmdocs.for_params(keys)
        except Exception:                                        # noqa: BLE001
            docs = {}
        defs = dict(config.DEFAULTS)
        ranges = {}
        for k, v in (docs or {}).items():
            if v.get('default') is not None:
                defs[k] = v['default']
            if v.get('rmin') is not None and v.get('rmax') is not None:
                ranges[k] = v
        audit = param_audit(log, th, defs)
        ekf = ekf_health(log)
        dterm = d_term_stats(log, trim_end=trim_end)
    mbal = motor_balance(log)
    rc = log.by.get('RCOU', [])
    n_mot, _ = frame_motors(log)
    sat_t = (np.array([log.t(r[0]) for r in rc if max(r[1:n_mot + 1]) > 1930])
             if rc else None)
    bhealth = battery_health(log)
    checks = quality_gate(log, vib, mot, imu_hz, th)
    if cov['pct'] < 97:
        checks.append(dict(name='日志解析覆盖率', level='warn',
                           detail=f'{cov["pct"]:.1f}%（低于 97%，可能有损坏记录被跳过）'))
    else:
        checks.append(dict(name='日志解析覆盖率', level='ok', detail=f'{cov["pct"]:.1f}%'))
    for c in (imu_c or []):
        checks.append(dict(name=f'{c["pair"]} 一致性', level='ok' if c['ok'] else 'warn',
                           detail=f'陀螺差 RMS {c["rms"]} deg/s，最大 {c["max"]}'))
    if getattr(log, 'dropouts', 0):
        checks.append(dict(name='日志丢包', level='warn',
                           detail=f'{log.dropouts} 次 dropout：SD 卡写不过来，丢包那一下曲线会断'))
    if is_px4 and ekf and ekf.get('resets'):
        rs = ekf['resets']
        if rs['inflight']:
            bits = '；'.join(f'{e["t"]} s {e["what"]}（z={e["z"]} m）' for e in rs['events'][:3])
            checks.append(dict(name='EKF 重置', level='warn',
                               detail=f'飞行中重置 {rs["inflight"]} 次（共 {rs["total"]} 次含起降）：{bits}'))
        elif rs['total']:
            checks.append(dict(name='EKF 重置', level='ok',
                               detail=f'共 {rs["total"]} 次，全部落在起飞/落地（空中 0 次）'))
    reg = imu_regularity(log, 0)
    if reg:
        if reg['drop']:
            parts = []
            if reg['p95_ms'] > 1.5 * reg['p50_ms']:
                parts.append(f'相邻间隔 p95 {reg["p95_ms"]} ms 是中位 {reg["p50_ms"]} ms 的 '
                             f'{reg["p95_ms"] / max(reg["p50_ms"], 1e-6):.1f} 倍、'
                             f'{100 * reg.get("slow_frac", 0):.0f}% 的间隔 >{1.5 * reg["p50_ms"]:.1f} ms'
                             f'（记录在快慢两档间跳）')
            if reg['seg_min_hz'] < 0.8 * reg['seg_max_hz']:
                parts.append(f'按 60 s 分段最高 {reg["seg_max_hz"]:.0f} Hz、最低 {reg["seg_min_hz"]:.0f} Hz'
                             f'（{reg["seg_min_at"]:.0f} s 起），分段均值掉速 '
                             f'{100 * (1 - reg["seg_min_hz"] / max(reg["seg_max_hz"], 1)):.0f}%')
            else:
                parts.append(f'按 60 s 分段 {reg["seg_min_hz"]:.0f}–{reg["seg_max_hz"]:.0f} Hz'
                             f'（段均值看不出掉速，但间隔 p95 已超中位 1.5 倍）')
            checks.append(dict(name='采样间隔规整度', level='warn',
                               detail='；'.join(parts) + f'；最大间隔 {reg["max_ms"]} ms —— '
                                      f'平均采样率看不出来，这一段的频谱/延迟可信度要打折'))
            for _c in checks:                       # 平均记录率那条别再说“正常”
                if _c.get('name') == 'IMU 记录率' and _c.get('level') == 'ok':
                    _c['level'] = 'warn'
                    _c['detail'] = (f'{_c["detail"]} 是全程平均；相邻间隔在快慢两档间跳'
                                    f'（见下条「采样间隔规整度」），实际写盘速率比平均值低')
        else:
            checks.append(dict(name='采样间隔规整度', level='ok',
                               detail=f'p95 间隔 {reg["p95_ms"]} ms，分段 {reg["seg_min_hz"]:.0f}–'
                                      f'{reg["seg_max_hz"]:.0f} Hz'))
    delay = delay_analysis(log, rate, th)
    steps = step_response(log, rate, rc_sat_times=sat_t)
    if is_px4:
        finds = px4log.findings(log, m, vib, mot, bat, att, audit, th, rate=rate, delay=delay, defs=defs)
        sugg = px4log.suggestions(log, th, vib, mot, att, rate, prev=prev, defs=defs,
                                  ranges=ranges, pm_version=pm_version, delay=delay)
    else:
        finds = findings(log, m, vib, mot, bat, att, audit, th, rate=rate, delay=delay, defs=defs)
        sugg = build_suggestions(log, th, vib, mot, att, rate, prev=prev, defs=defs, ranges=ranges,
                                 pm_version=pm_version)
    # 兜底：任何建议值超出官方量程都要标出来，别让人填不进去
    for g in sugg:
        r = ranges.get(g['param'])
        v = g.get('suggested')
        if r and isinstance(v, (int, float)) and (v < r['rmin'] - 1e-9 or v > r['rmax'] + 1e-9) \
                and '超出官方量程' not in g['reason']:
            g['reason'] += (f'；超出官方量程 {r["rmin"]:g}–{r["rmax"]:g}'
                            f'{("（" + pm_version + "）") if pm_version else ""}')

    charts = {}
    if vib:
        vw = vib_worst(vib)
        charts['vibe'] = dict(t=vw['t'], x=vw['x'], y=vw['y'], z=vw['z'])
    if rate:
        charts['rate'] = dict(t=rate['t'], rdes=rate['rdes'], r=rate['r'], fs=rate['fs'])
    coh = None
    if rate and len(rate['t']) > 200:
        f, ps = psd(rate['r'], rate['fs'], 5)
        charts['psd'] = dict(f=f, p=ps)
        try:
            cf, cg = csd(rate['rdes'], rate['r'], rate['fs'])
            band = (f > 0.25) & (f <= 5)
            if band.any():
                i = int(np.argmax(np.where(band, ps, 0)))
                val = float(np.interp(f[i], cf, cg)) if len(cf) > 1 else 0.0
                if val >= 0.8:
                    v = '相干度高，主要是操作者打杆引起的，不算系统自激'
                elif val <= 0.4:
                    v = '相干度低而这边仍有峰，更像系统自己在振'
                else:
                    v = '指令和系统响应对半，单看这一条不能下结论'
                coh = dict(peak_hz=round(float(f[i]), 2), coherence=round(val, 2), verdict=v)
        except Exception:
            coh = None

    summary = dict(
        meta=m,
        checks=[dict(name=c['name'], level=c['level'], detail=c['detail']) for c in checks],
        findings=finds,
        suggestions=sugg,
        coverage=cov,
        imu_consistency=imu_c,
        ekf=ekf,
        d_term=dterm,
        step=steps,
        delay=delay,
        motor_balance=mbal,
        battery_health=bhealth,
        coherence=coh,
        provenance=dict(version=config.VERSION, thresholds=th,
                        trim_end=trim_end, window=window,
                        samples=int(len(rate['t'])) if rate else 0),
        vibration=None if not vib else {
            'p95': [round(v, 2) for v in vib_worst(vib)['p95']],
            'max': [round(v, 2) for v in vib_worst(vib)['mx']],
            'clip': vib_worst(vib)['clip_sum'],
            'inst': vib_inst(vib),
            'by_imu': {str(k): dict(p95=round(v['p95'][2], 2), mx=round(v['mx'][2], 2))
                       for k, v in sorted(vib.items())},
            'frequency': None if not (getattr(log, 'ds', None) or {}).get('gyro_fft')
            else (log.ds['gyro_fft'] if is_px4 else None),
            'regularity': reg,
            'worst_windows': [dict(t0=round(w['t0'], 1), t1=round(w['t1'], 1),
                                   z_p95=round(w['z_p95'], 1), z_max=round(w['z_max'], 1), clip=w['clip'])
                              for w in sorted(wins, key=lambda w: -w['z_p95'])[:5]],
        },
        rate=None if not rate else {
            'roll_rms': round(rate['roll_rms'], 2), 'pitch_rms': round(rate['pitch_rms'], 2),
            'roll_gain': None if rate['roll_follow'] is None else round(rate['roll_follow'], 3),
            'pitch_gain': None if rate['pitch_follow'] is None else round(rate['pitch_follow'], 3),
            'fs': round(float(rate['fs']), 2),
        },
        hover=(px4log.hover_metrics(log) if is_px4 else None),
        gain_analysis=(getattr(log, '_gain_info', None) if is_px4 else None),
        calc=(getattr(log, '_calc_info', None) if is_px4 else None),
        flavor='px4' if is_px4 else 'ap',
        params={k: log.parm.get(k) for k in (config.PX4_PARAM_TABLE if is_px4 else config.PARAM_TABLE)
                if k in log.parm},
        defaults=defs,
        pmdocs=dict(version=(f'PX4 {log.ver}' if is_px4 and getattr(log, 'ver', '') else pm_version),
                    count=len(docs or {}),
                    source=('PX4 参数定义（~/px4）' if is_px4 else ('官方元数据' if docs else '内置表')),
                    defaults_source=('内置表' if docs else '内置表')),
        audit=audit,
        power=None if not bat else {k: round(v, 3) for k, v in bat.items()},
        motor=None if not mot else {
            'sat_pct': round(mot['sat_pct'], 2),
            'median_pwm': round(mot['mx_median'], 0),
            'count': mot.get('count'),
            'hover_pwm': mot.get('hover_pwm'),
            'hover_throttle': mot.get('hover_throttle'),
            'hover_samples': mot.get('hover_samples'),
        },
        attitude=None if not att else {k: round(v, 2) for k, v in att.items()},
        events=[e for e in ev if e['kind'] in ('ERR', 'MODE') or (e['kind'] == 'MSG' and e['t'] > 5)],
        verdict=('不建议按调 PID 处理这份日志'
                 if any(f['level'] == 'fail' or '先别动 PID' in f.get('title', '') for f in finds)
                 else '可以进入 PID 微调'),
    )
    if prev is not None:
        from . import history as _h
        summary['history'] = _h.compare(prev, _h.record(log, summary))
    return dict(summary=summary, charts=charts, thresholds=th)
