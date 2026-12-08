"""给 GUI / 二次开发用的高层接口：一次调用拿到摘要、报告、参数文件、事故判读。"""
import os

from . import analyze, autopsy, history, report


def analyze_file(path, aircraft=None, use_history=True, trim_end=5.0, window=10.0, thresh=None,
                 with_autopsy=True):
    log = analyze.Log(path)
    hist = {'airframes': {}} if not use_history else history.load()
    fp = history.key_for(log, aircraft or None)
    prev = None if not use_history else history.previous(hist, fp)
    data = analyze.collect(log, trim_end=trim_end, window=window, thresh=thresh, prev=prev)
    data['summary']['airframe'] = history.airframe_info(hist, fp, log, name=aircraft or None)
    aut = autopsy.run(path) if with_autopsy else None
    if aut and aut.get("track"):
        aut["track"]["svg"] = report.track_svg(aut["track"])
    html = report.render(data, autopsy=aut)
    param = analyze.param_file_lines(log, data['summary'].get('suggestions', []))
    if use_history:
        history.append(hist, fp, data['summary']['airframe']['name'], history.record(log, data['summary']))
        history.save(hist)
    return dict(log=log, summary=data['summary'], html=html, param=param,
                autopsy=aut, path=os.path.abspath(path))
