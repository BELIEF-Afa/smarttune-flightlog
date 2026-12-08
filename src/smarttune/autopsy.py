"""事故判读：调用内置的 fla 引擎，产出结论 / 评分 / 证据链 / 航迹。

fla（flightlog-autopsy）原挂在 dsh-flightlog 仓库里；这里 vendor 进 SmartTune，
和调参分析并行跑：调参看「还能不能调」，判读看「有没有出事」。两条线互不覆盖。

任何失败都只返回 ``{'error': ...}``，绝不影响调参报告。
"""
from __future__ import annotations


def _track(tf):
    """把 fla.track.track_facts 压成 JSON 友好的摘要（不带原始经纬度数组）。"""
    if not tf:
        return None
    out = {
        "home": [round(tf["home"][0], 6), round(tf["home"][1], 6)],
        "end": [round(tf["end"][0], 6), round(tf["end"][1], 6)],
        "max_range_m": round(tf["max_range_m"], 1),
        "path_m": round(tf["path_m"], 1),
        "final_offset_m": round(tf["final_offset_m"], 1),
    }
    if "max_range_at" in tf:
        out["max_range_at"] = round(tf["max_range_at"][2], 1)
    if "alt_min" in tf:
        out["alt_range_m"] = [round(tf["alt_min"], 1), round(tf["alt_max"], 1)]
    if "max_speed_ms" in tf:
        out["max_speed_ms"] = round(tf["max_speed_ms"], 1)
    la, lo = tf.get("lat"), tf.get("lng")
    if la is not None and lo is not None and len(la):
        n = len(la)
        step = max(1, n // 300)
        out["path"] = [[round(float(la[i]), 6), round(float(lo[i]), 6)] for i in range(0, n, step)]
    return out


def run(path):
    """跑一次判读。返回 dict；失败返回 {'error': ...}。"""
    try:
        from fla.analyzer import analyze as _analyze
        from fla.track import track_facts
    except Exception as exc:  # noqa: BLE001
        return {"error": f"fla 引擎加载失败：{type(exc).__name__}: {exc}"}
    try:
        a = _analyze(str(path))
    except Exception as exc:  # noqa: BLE001
        return {"error": f"{type(exc).__name__}: {exc}"}
    findings = [f.to_dict() for f in a.sorted_findings()]
    counts = {"critical": 0, "warn": 0, "info": 0}
    for f in findings:
        sev = f.get("severity")
        if sev in counts:
            counts[sev] += 1
    return {
        "verdict": a.verdict,
        "verdict_text": a.verdict_text,
        "score": a.score,
        "counts": counts,
        "findings": findings,
        "skipped": [{"detector": s.detector, "reason": s.reason} for s in a.skipped][:20],
        "track": _track(track_facts(a.log)),
        "warnings": list(a.log.warnings)[:10],
    }
