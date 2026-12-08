const $ = (s) => document.querySelector(s);
const state = { logs: [], selected: null, lastParam: "" };

const LEVEL_LABEL = { ok: "正常", warn: "注意", fail: "不合格", major: "重要", info: "提示" };
const fmtSize = (b) => (b >= 1048576 ? (b / 1048576).toFixed(1) + " MB" : (b / 1024).toFixed(0) + " KB");
const esc = (s) =>
  String(s ?? "").replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));

async function loadLogs() {
  const box = $("#logList");
  box.innerHTML = '<div class="empty" style="margin-top:16px">加载中…</div>';
  try {
    const r = await fetch("/api/logs");
    const d = await r.json();
    state.logs = d.logs || [];
    if (!state.logs.length) {
      box.innerHTML = '<div class="empty" style="margin-top:16px">没找到日志</div>';
      return;
    }
    box.innerHTML = state.logs
      .map(
        (l) => `
      <div class="log-card" data-name="${esc(l.name)}">
        <div class="name">${esc(l.name)}</div>
        <div class="meta">${fmtSize(l.size)}</div>
      </div>`
      )
      .join("");
    box.querySelectorAll(".log-card").forEach((el) => (el.onclick = () => selectLog(el.dataset.name)));
    if (state.selected) selectLog(state.selected);
  } catch (e) {
    box.innerHTML = `<div class="empty" style="margin-top:16px;color:var(--fail)">加载失败：${esc(e.message)}</div>`;
  }
}

function selectLog(name) {
  state.selected = name;
  document.querySelectorAll(".log-card").forEach((el) => el.classList.toggle("active", el.dataset.name === name));
  const l = state.logs.find((x) => x.name === name) || { size: 0 };
  $("#selectedInfo").innerHTML = `已选 <b>${esc(name)}</b> · ${fmtSize(l.size)}`;
  $("#analyzeBtn").disabled = false;
}

async function analyze() {
  if (!state.selected) return;
  const btn = $("#analyzeBtn");
  btn.disabled = true;
  btn.innerHTML = '<span class="spinner"></span> 分析中…';
  $("#content").innerHTML = `<div class="empty">正在分析 ${esc(state.selected)} …</div>`;
  try {
    const r = await fetch("/api/analyze", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ log: state.selected, aircraft: $("#aircraft").value.trim() }),
    });
    const d = await r.json();
    if (d.error) throw new Error(d.error);
    render(d);
  } catch (e) {
    $("#content").innerHTML = `<div class="panel" style="border-color:var(--fail)">分析失败：${esc(e.message)}</div>`;
  } finally {
    btn.disabled = false;
    btn.textContent = "开始分析";
  }
}

function render(d) {
  const s = d.summary || {};
  const m = s.meta || {};
  const v = s.verdict || "";
  const vcls = /不建议|不合格|fail/i.test(v) ? "fail" : /可以|正常|ok|微调/i.test(v) ? "ok" : "warn";
  const parts = [];

  parts.push(`<div class="verdict ${vcls}">
    <span class="dot"></span>
    <div>
      <div class="vtitle">${esc(v)}</div>
      <div class="vsub">${esc(m.frame || "")} · ${esc(m.firmware || "")}${m.duration ? " · " + Math.round(m.duration) + " 秒" : ""}${m.imu_hz ? " · IMU " + m.imu_hz + " Hz" : ""}</div>
    </div>
  </div>`);

  const metaItems = [
    ["机型", m.frame],
    ["固件", m.firmware],
    ["飞控", m.board],
    ["时长", m.duration ? Math.round(m.duration) + " s" : ""],
    ["IMU 记录率", m.imu_hz ? m.imu_hz + " Hz" : ""],
    ["记录条数", m.records],
  ].filter((x) => x[1] !== undefined && x[1] !== null && x[1] !== "");
  if (metaItems.length) {
    parts.push(
      `<div class="meta-grid">${metaItems
        .map(([k, val]) => `<div class="meta-item"><div class="k">${k}</div><div class="v">${esc(val)}</div></div>`)
        .join("")}</div>`
    );
  }

  const ap = d.autopsy || null;
  if (ap && !ap.error) {
    const sc = ap.score || 0;
    const tone = sc >= 25 ? "fail" : sc >= 8 ? "warn" : "ok";
    const c = ap.counts || {};
    const fs = (ap.findings || [])
      .map((f) => {
        const lv = f.severity === "critical" ? "fail" : f.severity === "warn" ? "warn" : "info";
        const label = f.severity === "critical" ? "严重" : f.severity === "warn" ? "警告" : "提示";
        return `<div class="finding"><div class="ftitle"><span class="badge ${lv}">${label}</span>${esc(f.title)}</div>
          ${(f.evidence || []).slice(0, 3).map((e) => `<div class="frow">· ${esc(e)}</div>`).join("")}
          ${f.conclusion ? `<div class="frow"><b>判读：</b>${esc(f.conclusion)}</div>` : ""}</div>`;
      })
      .join("");
    const sk = (ap.skipped || []).length
      ? `<div class="frow" style="color:var(--muted);margin-top:6px">未执行：${(ap.skipped || [])
          .map((x) => `${esc(x.detector)}（${esc(x.reason)}）`)
          .join("；")}</div>`
      : "";
    parts.push(`<div class="section"><h3>事故判读</h3>
      <div class="verdict ${tone}"><span class="dot"></span><div>
        <div class="vtitle">${esc(ap.verdict || "—")} · ${sc}/100</div>
        <div class="vsub">证据强度 · 严重 ${c.critical || 0} / 警告 ${c.warn || 0} / 提示 ${c.info || 0}</div>
      </div></div>
      <div class="panel" style="margin-top:10px">${fs || '<div class="frow">未触发任何事故检测规则。</div>'}${sk}</div></div>`);
  }

  if (ap && ap.track) {
    const t = ap.track;
    const extra = [
      t.alt_range_m ? "高度 " + t.alt_range_m[0] + "–" + t.alt_range_m[1] + " m" : "",
      t.max_speed_ms != null ? "最高地速 " + t.max_speed_ms + " m/s" : "",
      "WGS-84",
    ].filter(Boolean).join(" · ");
    parts.push(`<div class="section"><h3>航迹</h3><div class="panel">
      ${t.svg || ""}
      <table style="margin-top:10px"><thead><tr><th>起点</th><th>最远</th><th>航迹长</th><th>终点偏移</th></tr></thead>
      <tbody><tr><td>${t.home[0].toFixed(6)}, ${t.home[1].toFixed(6)}</td><td>${t.max_range_m} m</td><td>${t.path_m} m</td><td>${t.final_offset_m} m</td></tr></tbody></table>
      <div class="frow" style="color:var(--muted);margin-top:6px">${extra}</div>
    </div></div>`);
  }

  if (s.checks && s.checks.length) {
    parts.push(`<div class="section"><h3>数据质量门</h3><div class="panel">${s.checks
      .map(
        (c) => `<div class="check"><span class="badge ${c.level}">${LEVEL_LABEL[c.level] || c.level}</span>
        <div><div class="cname">${esc(c.name)}</div><div class="cdetail">${esc(c.detail)}</div></div></div>`
      )
      .join("")}</div></div>`);
  }

  if (s.suggestions && s.suggestions.length) {
    parts.push(`<div class="section"><h3>建议修改的参数</h3><div class="panel"><table>
      <thead><tr><th>参数</th><th>当前</th><th>建议</th><th>把握</th><th>依据</th></tr></thead><tbody>
      ${s.suggestions
        .map(
          (g) => `<tr>
        <td class="param">${esc(g.param)}</td>
        <td>${esc(g.current)}</td>
        <td><span class="new">${esc(g.suggested)}</span></td>
        <td><span class="conf">${esc(g.confidence)}</span></td>
        <td style="color:var(--muted)">${esc(g.reason)}</td></tr>`
        )
        .join("")}
      </tbody></table></div></div>`);
  }

  if (s.findings && s.findings.length) {
    parts.push(`<div class="section"><h3>关键发现</h3>${s.findings
      .map(
        (f) => `<div class="finding">
        <div class="ftitle"><span class="badge ${f.level}">${LEVEL_LABEL[f.level] || f.level}</span>${esc(f.title)}</div>
        <div class="frow"><b>依据：</b>${esc(f.evidence)}</div>
        <div class="frow"><b>该做什么：</b>${esc(f.action)}</div>
      </div>`
      )
      .join("")}</div>`);
  }

  if (d.charts && d.charts.length) {
    parts.push(`<div class="section"><h3>波形</h3><div class="charts">${d.charts
      .map((c) => `<div class="chart-card"><div class="ctitle">${esc(c.title)}</div>${c.svg}</div>`)
      .join("")}</div></div>`);
  }

  if (s.params && Object.keys(s.params).length) {
    parts.push(`<div class="section"><h3>参数体检</h3><div class="panel"><table>
      <thead><tr><th>参数</th><th>当前值</th></tr></thead><tbody>
      ${Object.entries(s.params)
        .map(([k, val]) => `<tr><td class="param">${esc(k)}</td><td>${esc(val)}</td></tr>`)
        .join("")}
      </tbody></table></div></div>`);
  }

  if (s.events && s.events.length) {
    parts.push(`<div class="section"><h3>关键事件</h3><div class="panel">${s.events
      .map((e) => `<div class="event"><span class="et">${e.t}s</span><span>${esc(e.text)}</span></div>`)
      .join("")}</div></div>`);
  }

  parts.push(`<div class="foot">
    <a class="btn-ghost" href="/api/report/${encodeURIComponent(d.report)}" target="_blank">打开完整图文报告 ↗</a>
    <button class="btn-ghost" id="dlParam">下载参数文件 (.param)</button>
  </div>`);

  $("#content").innerHTML = parts.join("");
  state.lastParam = d.param || "";
  const dl = $("#dlParam");
  if (dl) {
    dl.onclick = () => {
      if (!state.lastParam) return;
      const blob = new Blob([state.lastParam], { type: "text/plain;charset=utf-8" });
      const a = document.createElement("a");
      a.href = URL.createObjectURL(blob);
      a.download = (state.selected || "params").replace(/\.bin$/i, "") + ".param";
      a.click();
      URL.revokeObjectURL(a.href);
    };
  }
  $("#content").scrollTop = 0;
}

$("#fileInput").addEventListener("change", async (e) => {
  const f = e.target.files[0];
  if (!f) return;
  const box = $("#logList");
  box.innerHTML = '<div class="empty" style="margin-top:16px">上传中…</div>';
  try {
    const buf = await f.arrayBuffer();
    const r = await fetch("/api/upload?name=" + encodeURIComponent(f.name), { method: "POST", body: buf });
    const d = await r.json();
    if (d.error) throw new Error(d.error);
    await loadLogs();
    selectLog(d.name);
  } catch (err) {
    box.innerHTML = `<div class="empty" style="margin-top:16px;color:var(--fail)">上传失败：${esc(err.message)}</div>`;
  }
  e.target.value = "";
});

$("#analyzeBtn").addEventListener("click", analyze);
$("#refresh").addEventListener("click", loadLogs);
loadLogs();
