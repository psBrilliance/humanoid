// Robot Lab: live run output + run charts (Chart.js, loaded only on run pages with a log).

// Live output while a run is active; reload once it finishes to show the result.
(function () {
  const out = document.getElementById("out");
  if (!out || out.dataset.active !== "1") return;
  const tick = () => fetch(out.dataset.url).then(r => r.json()).then(d => {
    const atBottom = out.scrollTop + out.clientHeight >= out.scrollHeight - 20;
    out.textContent = d.output;
    if (atBottom) out.scrollTop = out.scrollHeight;
    liveTemp(d.output);
    const st = document.getElementById("status");
    if (st) { st.textContent = d.status; st.className = "pill r-" + d.status; }
    if (d.active) setTimeout(tick, 1000); else setTimeout(() => location.reload(), 600);
  }).catch(() => setTimeout(tick, 2000));
  tick();
})();

function cssVar(name) {
  return getComputedStyle(document.documentElement).getPropertyValue(name).trim();
}

// Small multiples on a shared time axis, one y-scale each (never dual-axis).
function labCharts() {
  const el = document.getElementById("charts");
  if (!el || !window.Chart) return;
  fetch(el.dataset.url).then(r => r.json()).then(d => {
    if (!d.time) { el.innerHTML = '<p class="muted">No chart data.</p>'; return; }
    const specs = [];
    if (["leg-walk", "walk-ladder", "leg-walk4", "walk4-ladder"].includes(el.dataset.kind) && d.knee_pos) {
      specs.push({ title: "Hip angle (deg from the walk's start)", series: [{ label: "measured", y: d.pos }, { label: "target", y: d.target, dash: true }] });
      specs.push({ title: "Knee angle (deg from the walk's start)", series: [{ label: "measured", y: d.knee_pos }, { label: "target", y: d.knee_target, dash: true }] });
      specs.push({ title: "Torque (N·m)", series: [{ label: "hip", y: d.torque }, { label: "knee", y: d.knee_torque }] });
      specs.push({ title: "Temperature (°C)", series: [{ label: "hip", y: d.temp }, { label: "knee", y: d.knee_temp }] });
      for (const spec of specs) makeChart(el, spec, d.time);
      return;
    }
    if (el.dataset.kind === "foot-record" && d.m04) {
      specs.push({ title: "Ankle motors (deg, as read)", series: [{ label: "M04 (calf, long rod)", y: d.m04 }, { label: "M05 (lower, short rod)", y: d.m05 }] });
      for (const spec of specs) makeChart(el, spec, d.time);
      return;
    }
    if (el.dataset.kind === "hip-record" && d.motors) {
      const what = { M01: "yaw", M06: "roll", M02: "pitch", M03: "knee" };
      for (const [id, y] of Object.entries(d.motors))
        specs.push({ title: `${id}${what[id] ? " (" + what[id] + ")" : ""}: deg from its first reading`, series: [{ label: id, y }] });
      for (const spec of specs) makeChart(el, spec, d.time);
      return;
    }
    if (el.dataset.kind === "spin" && d.rpm) {
      specs.push({ title: "Speed (rpm)", series: [{ label: "speed", y: d.rpm }] });
    } else {
      const s = [{ label: "measured", y: d.pos }];
      if (d.target) s.push({ label: el.dataset.kind === "scale" ? "spring aim (pull = gap × kp)" : "target", y: d.target, dash: true });
      specs.push({ title: "Arm angle (deg from start)", series: s });
    }
    specs.push({ title: "Torque (N·m)", series: [{ label: "torque", y: d.torque }] });
    specs.push({ title: "Temperature (°C)", series: [{ label: "temperature", y: d.temp }] });
    for (const spec of specs) makeChart(el, spec, d.time);
  });
}

function makeChart(parent, spec, t) {
  const wrap = document.createElement("div");
  wrap.className = "chart";
  wrap.innerHTML = `<h3>${spec.title}</h3><div class="box"><canvas></canvas></div>`;
  parent.appendChild(wrap);
  const colors = [cssVar("--series-1"), cssVar("--series-2")];
  const ink = cssVar("--text-2"), grid = cssVar("--grid");
  new Chart(wrap.querySelector("canvas"), {
    type: "line",
    data: {
      datasets: spec.series.map((s, i) => ({
        label: s.label, data: s.y.map((y, j) => ({ x: t[j], y })),
        borderColor: colors[i], backgroundColor: colors[i], borderWidth: 2,
        borderDash: s.dash ? [6, 4] : [], pointRadius: 0, pointHoverRadius: 4, pointHitRadius: 8, tension: 0,
      })),
    },
    options: {
      animation: false, parsing: false, normalized: true, maintainAspectRatio: false,
      interaction: { mode: "index", intersect: false },
      plugins: {
        legend: { display: spec.series.length > 1, labels: { color: ink, boxWidth: 18, boxHeight: 2 } },
        tooltip: { callbacks: {
          title: items => `t = ${items[0].parsed.x.toFixed(2)} s`,
          label: it => `${it.dataset.label}: ${it.parsed.y.toFixed(2)}`,
        } },
      },
      scales: {
        x: { type: "linear", title: { display: true, text: "time (s)", color: ink }, ticks: { color: ink }, grid: { color: grid } },
        y: { ticks: { color: ink }, grid: { color: grid } },
      },
    },
  });
}

// Heat soak, while it runs: the tool prints "  12.5 min   38.2 C  torque  3.49 N*m  arm -0.05 deg"
// every 30 s; chart those lines so the climb (or levelling off) is visible without waiting for the log.
let liveChart = null;
function liveTemp(text) {
  const el = document.getElementById("livetemp");
  if (!el || !window.Chart) return;
  const pts = [];
  for (const m of text.matchAll(/^\s+([\d.]+) min\s+([\d.]+) C\s+torque/gm)) pts.push({ x: +m[1], y: +m[2] });
  if (!pts.length) { if (!el.textContent) el.innerHTML = '<p class="muted">Waiting for the first reading (the arm is finding the post).</p>'; return; }
  if (!liveChart) {
    el.innerHTML = "";
    const wrap = document.createElement("div");
    wrap.className = "chart";
    wrap.innerHTML = '<h3>Motor temperature (°C)</h3><div class="box"><canvas></canvas></div>';
    el.appendChild(wrap);
    const ink = cssVar("--text-2"), grid = cssVar("--grid"), c = cssVar("--series-1");
    liveChart = new Chart(wrap.querySelector("canvas"), {
      type: "line",
      data: { datasets: [{ label: "temperature", data: [], borderColor: c, backgroundColor: c, borderWidth: 2,
                           pointRadius: 0, pointHoverRadius: 4, pointHitRadius: 8, tension: 0 }] },
      options: {
        animation: false, parsing: false, maintainAspectRatio: false,
        interaction: { mode: "index", intersect: false },
        plugins: { legend: { display: false }, tooltip: { callbacks: {
          title: items => `${items[0].parsed.x.toFixed(1)} min`, label: it => `${it.parsed.y.toFixed(1)} °C` } } },
        scales: {
          x: { type: "linear", min: 0, title: { display: true, text: "minutes", color: ink }, ticks: { color: ink }, grid: { color: grid } },
          y: { ticks: { color: ink }, grid: { color: grid } },
        },
      },
    });
  }
  liveChart.data.datasets[0].data = pts;
  liveChart.update();
}

// The status bar's Pi line: the page is drawn with the last check the server had ("checking…" right after it starts),
// so ask again until there's an answer, then every 15 s (an Update elsewhere shows up without a reload).
(function () {
  const box = document.getElementById("pistatus");
  if (!box) return;
  const online = document.getElementById("pi-online"), tools = document.getElementById("pi-tools");
  const sync = document.getElementById("pi-sync"), upd = document.getElementById("pi-update");
  const show = d => {
    if (d.reachable === null || d.reachable === undefined) { online.textContent = "checking…"; online.className = ""; }
    else { online.textContent = d.reachable ? "online" : "offline"; online.className = d.reachable ? "ok" : "bad"; }
    tools.style.display = d.reachable ? "" : "none";
    if (d.reachable) {
      sync.textContent = d.in_sync ? "up to date" : "out of date";
      sync.className = d.in_sync ? "ok" : "bad";
      upd.style.display = d.in_sync ? "none" : "";
    }
  };
  const tick = () => fetch(box.dataset.url, { cache: "no-store" }).then(r => r.json()).then(d => {
    show(d);
    setTimeout(tick, d.reachable === null || d.reachable === undefined ? 2000 : 15000);
  }).catch(() => setTimeout(tick, 5000));
  setTimeout(tick, online.textContent.indexOf("checking") >= 0 ? 1500 : 15000);
})();
