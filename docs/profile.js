// Joint velocity / acceleration charts for the demo trajectories (media/trajectories.json).
(function () {
  const root = document.getElementById("viz");
  if (!root) return;
  // Panda limits from moveit_resources_panda_moveit_config/config/joint_limits.yaml.
  const LIMITS = {
    qd: [2.175, 2.175, 2.175, 2.175, 2.61, 2.61, 2.61],
    qdd: [3.75, 1.875, 2.5, 3.125, 3.75, 5.0, 5.0],
    qddd: [300, 300, 300, 300, 300, 300, 300],
  };
  const NS = "http://www.w3.org/2000/svg";
  const W = 880, H = 200, M = { l: 52, r: 14, t: 26, b: 30 };
  const panels = [...root.querySelectorAll(".viz-panel")];
  const tip = root.querySelector(".viz-tip");
  const tbody = root.querySelector("tbody");
  let moves = [], cur = 0, state = [];

  const el = (tag, attrs, parent) => {
    const n = document.createElementNS(NS, tag);
    for (const k in attrs) n.setAttribute(k, attrs[k]);
    if (parent) parent.appendChild(n);
    return n;
  };
  const color = (j) => `var(--series-${j + 1})`;
  const short = (name) => name.replace("panda_joint", "J");
  const niceStep = (span) => {
    const raw = span / 4, p = Math.pow(10, Math.floor(Math.log10(raw)));
    return [1, 2, 2.5, 5, 10].map((m) => m * p).find((s) => s >= raw);
  };
  const fmt = (v) => (Math.abs(v) < 1e-9 ? "0" : (+v.toFixed(2)).toString());

  function draw() {
    const m = moves[cur];
    const n = m.joint_names.length;
    const tMax = m.t[m.t.length - 1];
    state = [];
    panels.forEach((panel) => {
      const key = panel.dataset.key;
      const rows = m[key];
      let lo = 0, hi = 0;
      rows.forEach((r) => r.forEach((v) => { lo = Math.min(lo, v); hi = Math.max(hi, v); }));
      // Jerk limits are the same for every joint, so show them as a band.
      const limit = key === "qddd" ? Math.max(...LIMITS.qddd) : null;
      if (limit) { lo = Math.min(lo, -limit); hi = Math.max(hi, limit); }
      const step = niceStep(hi - lo || 1);
      lo = Math.floor(lo / step) * step; hi = Math.ceil(hi / step) * step;
      const x = (t) => M.l + (t / tMax) * (W - M.l - M.r);
      const y = (v) => M.t + (1 - (v - lo) / (hi - lo)) * (H - M.t - M.b);

      panel.textContent = "";
      const svg = el("svg", { viewBox: `0 0 ${W} ${H}`, role: "img",
        "aria-label": `${panel.dataset.label} of each joint over ${tMax.toFixed(2)} s for ${m.name}` }, panel);
      el("text", { x: M.l, y: 14, class: "title" }, svg).textContent = panel.dataset.label;
      const g = el("g", { class: "grid" }, svg);
      for (let v = lo; v <= hi + 1e-9; v += step) {
        el("line", { x1: M.l, x2: W - M.r, y1: y(v), y2: y(v) }, g);
        el("text", { x: M.l - 8, y: y(v) + 4, "text-anchor": "end" }, svg).textContent = fmt(v);
      }
      const tStep = niceStep(tMax);
      for (let t = 0; t <= tMax + 1e-9; t += tStep) {
        el("text", { x: x(t), y: H - 10, "text-anchor": "middle" }, svg).textContent = `${fmt(t)} s`;
      }
      el("line", { x1: M.l, x2: W - M.r, y1: y(0), y2: y(0), class: "zero" }, svg);
      if (limit) {
        [limit, -limit].forEach((v) => el("line", { x1: M.l, x2: W - M.r, y1: y(v), y2: y(v), class: "limit" }, svg));
        el("text", { x: W - M.r, y: y(limit) - 5, "text-anchor": "end" }, svg).textContent = `limit ±${limit}`;
      }
      for (let j = 0; j < n; j++) {
        const d = m.t.map((t, i) => `${i ? "L" : "M"}${x(t).toFixed(1)},${y(rows[i][j]).toFixed(1)}`).join("");
        el("path", { d, class: `line j${j}`, stroke: color(j) }, svg);
      }
      const cross = el("line", { class: "cross", y1: M.t, y2: H - M.b, visibility: "hidden" }, svg);
      const dots = m.joint_names.map((_, j) => el("circle", { r: 4, class: "dot", fill: color(j), visibility: "hidden" }, svg));
      const hit = el("rect", { x: M.l, y: 0, width: W - M.l - M.r, height: H, fill: "transparent" }, svg);
      state.push({ svg, x, y, cross, dots, key });
      hit.addEventListener("pointermove", (e) => hover(e, svg));
      hit.addEventListener("pointerleave", unhover);
    });

    tbody.textContent = "";
    m.joint_names.forEach((name, j) => {
      const pk = (key) => m.peak[key][j];
      const tr = document.createElement("tr");
      [short(name), pk("qd").toFixed(3), LIMITS.qd[j], pk("qdd").toFixed(3), LIMITS.qdd[j],
       pk("qddd").toFixed(1), LIMITS.qddd[j]].forEach((v) => {
        const td = document.createElement("td"); td.textContent = v; tr.appendChild(td);
      });
      tbody.appendChild(tr);
    });
  }

  function hover(e, svg) {
    const m = moves[cur];
    const pt = svg.createSVGPoint(); pt.x = e.clientX; pt.y = e.clientY;
    const p = pt.matrixTransform(svg.getScreenCTM().inverse());
    const tMax = m.t[m.t.length - 1];
    const t = Math.max(0, Math.min(tMax, ((p.x - M.l) / (W - M.l - M.r)) * tMax));
    let i = 0, best = Infinity;
    m.t.forEach((tt, k) => { const d = Math.abs(tt - t); if (d < best) { best = d; i = k; } });
    state.forEach((s) => {
      const cx = s.x(m.t[i]);
      s.cross.setAttribute("x1", cx); s.cross.setAttribute("x2", cx); s.cross.setAttribute("visibility", "visible");
      s.dots.forEach((dot, j) => {
        dot.setAttribute("cx", cx); dot.setAttribute("cy", s.y(m[s.key][i][j])); dot.setAttribute("visibility", "visible");
      });
    });
    const rows = m.joint_names.map((name, j) =>
      `<div class="r"><i style="background:${color(j)}"></i><span>${short(name)}</span><b>${m.qd[i][j].toFixed(3)}</b><b>${m.qdd[i][j].toFixed(2)}</b><b>${Math.round(m.qddd[i][j]) || 0}</b></div>`).join("");
    tip.innerHTML = `<div class="h">t = ${m.t[i].toFixed(3)} s</div>` +
      `<div class="r hd"><i></i><span>Joint</span><b>rad/s</b><b>rad/s²</b><b>rad/s³</b></div>${rows}`;
    tip.hidden = false;
    const box = root.getBoundingClientRect();
    let left = e.clientX - box.left + 16;
    if (left + tip.offsetWidth > box.width) left = e.clientX - box.left - tip.offsetWidth - 16;
    tip.style.left = `${left}px`;
    tip.style.top = `${e.clientY - box.top - tip.offsetHeight / 2}px`;
  }

  function unhover() {
    tip.hidden = true;
    state.forEach((s) => {
      s.cross.setAttribute("visibility", "hidden");
      s.dots.forEach((d) => d.setAttribute("visibility", "hidden"));
    });
  }

  function setup() {
    const controls = root.querySelector(".viz-controls");
    moves.forEach((m, k) => {
      const b = document.createElement("button");
      b.type = "button";
      b.textContent = `${m.name} · ${m.duration.toFixed(2)} s`;
      b.setAttribute("aria-pressed", k === cur);
      b.addEventListener("click", () => {
        cur = k;
        controls.querySelectorAll("button").forEach((x, i) => x.setAttribute("aria-pressed", i === k));
        draw();
      });
      controls.appendChild(b);
    });
    const legend = root.querySelector(".viz-legend");
    moves[0].joint_names.forEach((name, j) => {
      const s = document.createElement("span");
      s.innerHTML = `<i style="background:${color(j)}"></i>${short(name)}`;
      s.addEventListener("pointerenter", () => {
        root.classList.add("focus");
        root.querySelectorAll(`path.j${j}`).forEach((p) => p.classList.add("on"));
      });
      s.addEventListener("pointerleave", () => {
        root.classList.remove("focus");
        root.querySelectorAll("path.on").forEach((p) => p.classList.remove("on"));
      });
      legend.appendChild(s);
    });
    draw();
  }

  fetch("media/trajectories.json")
    .then((r) => r.json())
    .then((data) => {
      moves = data;
      // Open on the longest move: the swing over the pillar.
      cur = moves.reduce((b, m, k) => (m.duration > moves[b].duration ? k : b), 0);
      setup();
    })
    .catch(() => { root.textContent = "Could not load media/trajectories.json."; });
})();
