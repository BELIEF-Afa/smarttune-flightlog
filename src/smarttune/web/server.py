#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""SmartTune Web 界面：本地 HTTP 服务，纯标准库，无第三方依赖。

启动：
    smarttune-web [--log-dir DIR] [--report-dir DIR] [--port 8770] [--host 127.0.0.1]

默认读取 ~/SmartTune/logs 里的 .bin / .ulg 日志（另会顺带列出 ~/文档/LOG/PX4固件 里的 .ulg），
报告写到 ~/SmartTune/reports。
"""
import argparse
import json
import mimetypes
import os
import re
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, unquote, urlparse

from .. import api

HERE = os.path.dirname(os.path.abspath(__file__))
STATIC = os.path.join(HERE, "static")

CHART_ORDER = ["振动", "速率环跟随", "阶跃响应", "低频振荡"]

LOG_DIR = os.path.join(os.path.expanduser("~"), "SmartTune", "logs")
REPORT_DIR = os.path.join(os.path.expanduser("~"), "SmartTune", "reports")
# PX4 日志的常见落脚点：只读列出，方便直接点开 .ulg，不必先拷进 logs
PX4_DIR = os.path.join(os.path.expanduser("~"), "文档", "LOG", "PX4固件")
EXTS = (".bin", ".ulg")


def _jsonable(o):
    try:
        import numpy as np
        if isinstance(o, np.integer):
            return int(o)
        if isinstance(o, np.floating):
            return float(o)
        if isinstance(o, np.ndarray):
            return o.tolist()
        if isinstance(o, np.bool_):
            return bool(o)
    except Exception:
        pass
    if isinstance(o, (set, tuple)):
        return list(o)
    return str(o)


def list_logs():
    out = []
    seen = set()
    for d in (LOG_DIR, PX4_DIR):
        if not os.path.isdir(d):
            continue
        for fn in sorted(os.listdir(d)):
            if not fn.lower().endswith(EXTS) or fn in seen:
                continue
            p = os.path.join(d, fn)
            try:
                st = os.stat(p)
            except OSError:
                continue
            if st.st_size > 0:
                seen.add(fn)
                out.append({"name": fn, "size": st.st_size, "mtime": st.st_mtime,
                            "px4": fn.lower().endswith(".ulg")})
    return out


def resolve_log(name):
    """按文件名在 logs 与 PX4 目录里找日志。"""
    for d in (LOG_DIR, PX4_DIR):
        p = os.path.join(d, name)
        if os.path.isfile(p):
            return p
    return None


def extract_charts(html):
    charts = []
    for m in re.finditer(r"<h2>(.*?)</h2>(.*?)(?=<h2>|$)", html, re.S):
        title = re.sub(r"<.*?>", "", m.group(1)).strip()
        if title not in CHART_ORDER:      # 只取波形章节；航迹/事故判读另有专门区块
            continue
        sm = re.search(r"<svg.*?</svg>", m.group(2), re.S)
        if sm:
            charts.append({"title": title, "svg": sm.group(0)})
    charts.sort(key=lambda c: CHART_ORDER.index(c["title"]))
    return charts


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, *a):
        pass

    def _send(self, code, body, ctype="application/json; charset=utf-8"):
        if isinstance(body, (dict, list)):
            body = json.dumps(body, ensure_ascii=False, default=_jsonable).encode("utf-8")
        elif isinstance(body, str):
            body = body.encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _file(self, base, rel):
        fp = os.path.join(base, rel)
        try:
            with open(fp, "rb") as f:
                data = f.read()
        except OSError:
            return self._send(404, {"error": "not found"})
        ctype = mimetypes.guess_type(fp)[0] or "application/octet-stream"
        if fp.endswith(".html"):
            ctype = "text/html; charset=utf-8"
        self.send_response(200)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        path = unquote(urlparse(self.path).path)
        if path in ("/", "/index.html"):
            return self._file(STATIC, "index.html")
        if path in ("/app.css", "/app.js"):
            return self._file(STATIC, path[1:])
        if path == "/api/logs":
            return self._send(200, {"logs": list_logs(), "dir": LOG_DIR})
        if path.startswith("/api/report/"):
            return self._file(REPORT_DIR, os.path.basename(path[len("/api/report/"):]))
        return self._send(404, {"error": "not found"})

    def do_POST(self):
        u = urlparse(self.path)
        path = u.path
        n = int(self.headers.get("Content-Length", 0) or 0)
        raw = self.rfile.read(n) if n else b""
        if path == "/api/analyze":
            try:
                body = json.loads(raw or b"{}")
            except Exception:
                return self._send(400, {"error": "bad json"})
            name = os.path.basename(body.get("log", ""))
            log_path = resolve_log(name) if name else None
            if not log_path:
                return self._send(400, {"error": "日志不存在"})
            aircraft = (body.get("aircraft") or "").strip() or None
            try:
                res = api.analyze_file(log_path, aircraft=aircraft, use_history=False)
            except Exception as e:
                import traceback
                traceback.print_exc()
                return self._send(500, {"error": f"{type(e).__name__}: {e}"})
            html_name = name + ".html"
            with open(os.path.join(REPORT_DIR, html_name), "w", encoding="utf-8") as f:
                f.write(res["html"])
            with open(os.path.join(REPORT_DIR, name + ".param"), "w", encoding="utf-8") as f:
                f.write(res["param"])
            return self._send(200, {
                "summary": res["summary"],
                "charts": extract_charts(res["html"]),
                "report": html_name,
                "param": res["param"],
            })
        if path == "/api/teach":
            try:
                body = json.loads(raw or b"{}")
            except Exception:
                return self._send(400, {"error": "bad json"})
            name = os.path.basename(body.get("log", ""))
            log_path = resolve_log(name) if name else None
            if not log_path:
                return self._send(400, {"error": "日志不存在"})
            try:
                from .. import analyze, teach
                log = analyze.open_log(log_path)
                s = analyze.collect(log)["summary"]
                html = teach.render(s, log)
            except Exception as e:
                import traceback
                traceback.print_exc()
                return self._send(500, {"error": f"{type(e).__name__}: {e}"})
            out_name = "teach_" + os.path.splitext(name)[0] + ".html"
            with open(os.path.join(REPORT_DIR, out_name), "w", encoding="utf-8") as f:
                f.write(html)
            return self._send(200, {"report": out_name})
        if path == "/api/upload":
            q = parse_qs(u.query)
            name = os.path.basename(q.get("name", [""])[0])
            if not name.lower().endswith(EXTS):
                return self._send(400, {"error": "只接受 .bin / .ulg 日志"})
            if not raw:
                return self._send(400, {"error": "空文件"})
            os.makedirs(LOG_DIR, exist_ok=True)
            with open(os.path.join(LOG_DIR, name), "wb") as f:
                f.write(raw)
            return self._send(200, {"ok": True, "name": name, "size": len(raw)})
        return self._send(404, {"error": "not found"})


def main(argv=None):
    global LOG_DIR, REPORT_DIR
    ap = argparse.ArgumentParser(prog="smarttune-web", description="SmartTune 飞行日志分析 Web 界面")
    ap.add_argument("--log-dir", default=LOG_DIR, help="日志目录（默认 ~/SmartTune/logs）")
    ap.add_argument("--report-dir", default=REPORT_DIR, help="报告输出目录（默认 ~/SmartTune/reports）")
    ap.add_argument("--port", type=int, default=8770)
    ap.add_argument("--host", default="127.0.0.1")
    a = ap.parse_args(argv)
    LOG_DIR = os.path.abspath(os.path.expanduser(a.log_dir))
    REPORT_DIR = os.path.abspath(os.path.expanduser(a.report_dir))
    os.makedirs(LOG_DIR, exist_ok=True)
    os.makedirs(REPORT_DIR, exist_ok=True)
    srv = ThreadingHTTPServer((a.host, a.port), Handler)
    print(f"SmartTune Web -> http://{a.host}:{a.port}   logs={LOG_DIR}", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
