const VOLTAGE = {"base": [1.0, 0.99703, 0.98294, 0.97546, 0.96806, 0.94966, 0.94617, 0.94133, 0.93506, 0.92924, 0.92838, 0.92688, 0.92077, 0.9185, 0.91709, 0.91572, 0.9137, 0.91309, 0.9965, 0.99293, 0.99222, 0.99158, 0.97935, 0.97268, 0.96936, 0.94773, 0.94517, 0.93373, 0.92551, 0.92195, 0.91779, 0.91687, 0.91659], "f29": [1.0, 0.99771, 0.98723, 0.98241, 0.97779, 0.96696, 0.96354, 0.95879, 0.95264, 0.94693, 0.94609, 0.94462, 0.93862, 0.9364, 0.93501, 0.93367, 0.93169, 0.93109, 0.99718, 0.99361, 0.9929, 0.99226, 0.98366, 0.97702, 0.97371, 0.96647, 0.96592, 0.96414, 0.9632, null, null, null, null], "r29": [1.0, 0.99738, 0.98903, 0.9858, 0.98282, 0.97601, 0.97426, 0.97233, 0.97091, 0.96996, 0.9699, 0.94607, 0.93406, 0.92918, 0.92529, 0.92097, 0.9127, 0.90914, 0.99531, 0.97787, 0.97305, 0.96496, 0.98547, 0.97884, 0.97554, 0.97553, 0.97498, 0.97322, 0.97229, 0.90501, 0.90501, 0.9055, 0.90697]};
// ^ Bus voltages in p.u. (bus 1..33) from the forward-backward sweep, fault 29-30.
//   base = before the fault, f29 = after isolation, r29 = after the MILP plan.

/* ---------- network model: IEEE 33-bus ---------- */
const TIES = [[8, 21], [9, 15], [12, 22], [18, 33], [25, 29]];
const LINES = [];
for (let i = 1; i < 18; i++) LINES.push([i, i + 1]);
LINES.push([2, 19], [19, 20], [20, 21], [21, 22], [3, 23], [23, 24], [24, 25], [6, 26]);
for (let i = 26; i < 33; i++) LINES.push([i, i + 1]);

// Single-line layout: every feeder runs left to right, ties are the vertical links.
const ROW = { up: 34, main: 116, low: 200, bot: 284 };
const X = n => 72 + (n - 1) * 62;
const POS = {};
for (let i = 1; i <= 18; i++) POS[i] = [X(i), ROW.main];
[[19, 3.5], [20, 5.75], [21, 8], [22, 12]].forEach(([b, n]) => (POS[b] = [X(n), ROW.up]));
[[23, 4.5], [24, 6.5], [25, 8.5]].forEach(([b, n]) => (POS[b] = [X(n), ROW.bot]));
for (let i = 26; i <= 33; i++) POS[i] = [X(7 + ((i - 26) * 11) / 7), ROW.low];
const HALF = 21;   // half the height of a busbar

const id = (a, b) => Math.min(a, b) + "-" + Math.max(a, b);

const CASES = {
  base:     { fault: null,    open: [],                closed: [],                          shed: [] },
  fault29:  { fault: "29-30", open: [],                closed: [],                          shed: [] },
  naive29:  { fault: "29-30", open: [],                closed: ["18-33"],                   shed: [] },
  plan29:   { fault: "29-30", open: ["11-12"],         closed: ["18-33", "12-22"],          shed: [30] },
  plan6:    { fault: "6-7",   open: [],                closed: ["12-22"],                   shed: [] },
  plan2:    { fault: "2-3",   open: ["8-9", "31-32"],  closed: ["8-21", "12-22", "18-33"],  shed: [3, 4, 5, 18, 23, 25, 30, 33] },
};

// Breadth-first search from the substation: which buses are energized?
function reach(isClosed) {
  const seen = new Set([1]), queue = [1];
  while (queue.length) {
    const u = queue.shift();
    for (const [a, b] of [...LINES, ...TIES]) {
      if (!isClosed(id(a, b))) continue;
      const v = a === u ? b : b === u ? a : 0;
      if (v && !seen.has(v)) { seen.add(v); queue.push(v); }
    }
  }
  return seen;
}

function linePath(a, b) {
  const [x1, y1] = POS[a], [x2, y2] = POS[b];
  const k = id(a, b);
  if (k === "9-15") return `M${x1} ${y1 + HALF}V${y1 + 44}H${x2}V${y2 + HALF}`;
  if (k === "25-29") return `M${x1} ${y1}H${x2}V${y2 + HALF}`;
  if (y1 === y2) return `M${x1} ${y1}H${x2}`;
  const s = y2 > y1 ? 1 : -1;
  if (x1 === x2) return `M${x1} ${y1 + s * HALF}V${y2 - s * HALF}`;
  return `M${x1} ${y1 + s * HALF}V${y2}H${x2}`;      // start of a lateral
}
// Where the switch symbol sits on each line
function mid(k) {
  const [a, b] = k.split("-").map(Number), [x1, y1] = POS[a], [x2, y2] = POS[b];
  if (k === "9-15") return [(x1 + x2) / 2, y1 + 44];
  if (k === "25-29") return [(x1 + x2) / 2, y1];
  if (y1 === y2) return [(x1 + x2) / 2 + (x2 - x1 < 70 ? 7 : 0), y1];
  return [(x1 + x2) / 2, x1 === x2 ? (y1 + y2) / 2 : y2];
}

function buildNet(el) {
  const all = [...LINES, ...TIES].map(([a, b]) => [id(a, b), linePath(Math.min(a, b), Math.max(a, b))]);
  let s = '<svg viewBox="0 0 1170 312" role="img" aria-label="Single-line diagram of the IEEE 33-bus network">';
  s += '<g class="zone">' + all.map(([k, d]) => `<path data-z="${k}" d="${d}"/>`).join("") + "</g>";
  s += all.map(([k, d]) => `<path class="ln" data-l="${k}" d="${d}"/><path class="flow-dash" data-f="${k}" d="${d}"/>`).join("");
  const y = ROW.main;
  s += `<path class="src" d="M48 ${y}H72"/><circle class="src" cx="17" cy="${y}" r="13"/><circle class="src" cx="34" cy="${y}" r="13"/>`;
  for (let i = 1; i <= 33; i++) {
    const [bx, by] = POS[i];
    s += `<g class="bus" data-b="${i}"><rect class="bar" x="${bx - 3.5}" y="${by - HALF}" width="7" height="${2 * HALF}" rx="1.5"/>` +
      `<rect class="badge" x="${bx + 6}" y="${by - 25}" width="26" height="19" rx="4"/><text x="${bx + 19}" y="${by - 15}">${i}</text></g>`;
  }
  el.innerHTML = s + '<g class="marks"></g></svg>';
}

function showCase(el, name) {
  const c = CASES[name];
  const tie = new Set(TIES.map(t => id(...t)));
  const closed = k => (tie.has(k) ? c.closed.includes(k) : k !== c.fault && !c.open.includes(k));
  const before = reach(k => !tie.has(k) && k !== c.fault);   // energized right after the fault
  const now = reach(closed);
  const order = [...now];                                     // search order gives the power direction

  for (const p of el.querySelectorAll(".ln")) {
    const k = p.dataset.l, [a, b] = k.split("-").map(Number);
    const live = closed(k) && now.has(a) && now.has(b);
    const back = live && !(before.has(a) && before.has(b));
    p.setAttribute("class", "ln " + (!closed(k) ? "open" : !live ? "dead" : tie.has(k) ? "tie-on" : back ? "back" : ""));
    el.querySelector(`[data-f="${k}"]`).setAttribute("class", "flow-dash" + (live ? " on" : "") + (order.indexOf(a) > order.indexOf(b) ? " rev" : ""));
    const lost = !before.has(a) && !before.has(b) && closed(k);
    el.querySelector(`[data-z="${k}"]`).setAttribute("class", lost ? (live ? "z-back" : "z-dead") : "");
  }
  for (const g of el.querySelectorAll(".bus")) {
    const b = +g.dataset.b;
    g.setAttribute("class", "bus " + (c.shed.includes(b) ? "shed" : !now.has(b) ? "dead" : !before.has(b) ? "back" : ""));
  }
  let m = "";
  for (const k of [...tie, ...c.open]) {
    const [x, y] = mid(k), on = closed(k);
    m += `<rect class="sw ${on ? "on" : c.open.includes(k) ? "opened" : ""}" x="${x - 7}" y="${y - 7}" width="14" height="14" rx="1.5"/>`;
  }
  if (c.fault) {
    const [x, y] = mid(c.fault);
    m += `<circle class="bolt-bg" cx="${x}" cy="${y}" r="14"/><path class="bolt" d="M${x + 2} ${y - 9}l-7 10.5h5l-2 8 7.500-11h-5z"/>`;
  }
  el.querySelector(".marks").innerHTML = m;
}

document.querySelectorAll("[data-net]").forEach(el => { buildNet(el); showCase(el, el.dataset.net); });

/* ---------- step-through of fault 29-30 ---------- */
const STEPS = [
  { c: "base",    v: "0.913", s: "3715 kW", t: "Normal operation. All 32 sectionalizing switches are closed, all 5 ties are open, and every load is supplied from bus 1." },
  { c: "fault29", v: "0.931", s: "3095 kW", t: "Protection opens line 29–30. Buses 30 to 33 lose supply: 620 kW, or 16.7% of the total load. The minimum voltage rises only because load was lost." },
  { c: "naive29", v: "0.795", s: "3715 kW", bad: 1, t: "Closing tie 18–33 alone reconnects everyone, but the feeder is now too long. The voltage falls far below the 0.90 p.u. limit, so this plan is not allowed." },
  { c: "plan29",  v: "0.905", s: "3515 kW", t: "The MILP closes ties 18–33 and 12–22, opens line 11–12 and sheds bus 30. Three switching operations restore 420 of the 620 kW within limits." },
];
const FAULTS = [
  { c: "plan29", v: "0.905", s: "94.6%", t: "Ties 18–33 and 12–22 close and line 11–12 opens. Bus 30 is shed: its 600 kvar would pull the far end below 0.90 p.u." },
  { c: "plan6",  v: "0.926", s: "100%",  t: "One switching operation is enough. Tie 12–22 feeds buses 7 to 18 from the short upper lateral, and no load is shed." },
  { c: "plan2",  v: "0.901", s: "69.6%", t: "The fault is next to the substation, so 27 buses must be fed through the upper lateral. Three ties close, two lines open and 8 buses are shed." },
];
// A slide with buttons that switch one large diagram between cases
function stepper(elId, list) {
  const el = document.getElementById(elId), q = c => el.querySelector(c);
  const o = { el, i: 0, n: list.length, set(i) {
    o.i = i;
    const s = list[i];
    showCase(q(".net"), s.c);
    q(".v").textContent = s.v; q(".s").textContent = s.s; q(".t").textContent = s.t;
    q(".v").parentNode.classList.toggle("bad", !!s.bad);
    el.querySelectorAll(".steps button").forEach((b, j) => b.setAttribute("aria-pressed", j === i));
  } };
  el.querySelectorAll(".steps button").forEach((b, i) => b.addEventListener("click", () => o.set(i)));
  o.set(0);
  return o;
}
const steppers = [stepper("sim", STEPS), stepper("faults", FAULTS)];

/* ---------- voltage profile: one panel per feeder ---------- */
(function chart() {
  const el = document.getElementById("chart");
  const W = 1140, H = 436, L = 50, T = 38, B = 44, GAP = 26, LO = 0.89;
  const panels = [["Main feeder", 1, 18], ["Lateral 19–22", 19, 22], ["Lateral 23–25", 23, 25], ["Lateral 26–33", 26, 33]];
  const unit = (W - L - GAP * 3) / 33;
  const y = v => T + ((1.002 - v) / (1.002 - LO)) * (H - T - B);
  const X = {};
  let left = L, s = "";
  for (const p of panels) {
    const w = (p[2] - p[1] + 1) * unit;
    s += `<rect class="panel" x="${left}" y="${T}" width="${w}" height="${H - T - B}"/><rect class="below" x="${left}" y="${y(0.9)}" width="${w}" height="${H - B - y(0.9)}"/>`;
    for (const v of [0.92, 0.94, 0.96, 0.98, 1]) s += `<path class="grid" d="M${left} ${y(v)}h${w}"/>`;
    s += `<path class="limit" d="M${left} ${y(0.9)}h${w}"/><text class="lab" x="${left}" y="${T - 13}">${p[0]}</text>`;
    for (let b = p[1]; b <= p[2]; b++) { X[b] = left + (b - p[1] + 0.5) * unit; s += `<text x="${X[b]}" y="${H - 22}" text-anchor="middle">${b}</text>`; }
    left += w + GAP;
  }
  for (const v of [0.9, 0.92, 0.94, 0.96, 0.98, 1]) s += `<text x="${L - 9}" y="${y(v) + 5}" text-anchor="end">${v.toFixed(2)}</text>`;
  s += `<text x="${L + 9 * unit}" y="${H - 2}" text-anchor="middle">Bus number</text><text class="lab" x="${L + 9}" y="${y(0.9) - 8}">Limit 0.90 p.u.</text>`;
  // A curve is drawn only along closed lines, so it breaks at 11–12 and 29–30 when those are open.
  const series = [["f29", "f", [29]], ["base", "b", []], ["r29", "r", [11, 29]]];
  for (const [k, c, cut] of series) {
    let d = "", dots = "", pen = false;
    for (let b = 1; b <= 33; b++) {
      const v = VOLTAGE[k][b - 1];
      if ([1, 19, 23, 26].includes(b) || cut.includes(b - 1)) pen = false;
      if (v === null) { pen = false; continue; }
      d += (pen ? "L" : "M") + X[b].toFixed(1) + " " + y(v).toFixed(1); pen = true;
      if (c !== "f") dots += `<circle class="d-${c}" cx="${X[b].toFixed(1)}" cy="${y(v).toFixed(1)}" r="4.2"/>`;
    }
    s += `<path class="s s-${c}" d="${d}"/>${dots}`;
  }
  const say = (b, k, t, dx, dy, an) => `<text class="lab call" x="${X[b] + dx}" y="${y(VOLTAGE[k][b - 1]) + dy}" text-anchor="${an}">${t}</text>`;
  s += say(30, "r29", "0.905", 0, -13, "middle") + say(18, "base", "0.913", -2, -13, "middle");
  el.innerHTML = `<svg viewBox="0 0 ${W} ${H}" role="img" aria-label="Voltage at each bus before the fault, after the fault and after restoration">${s}<path id="cross" d=""/></svg><div class="tip"></div>`;
  const svg = el.querySelector("svg"), tip = el.querySelector(".tip"), cross = el.querySelector("#cross");
  const names = [["base", "Before the fault"], ["f29", "After the fault"], ["r29", "Restored"]];
  svg.addEventListener("pointermove", e => {
    const r = svg.getBoundingClientRect(), px = ((e.clientX - r.left) / r.width) * W;
    let b = 1;
    for (let i = 2; i <= 33; i++) if (Math.abs(X[i] - px) < Math.abs(X[b] - px)) b = i;
    cross.setAttribute("d", `M${X[b]} ${T}V${H - B}`);
    tip.innerHTML = `<strong>Bus ${b}</strong><br>` + names.map(([k, n]) => `${n}: ${VOLTAGE[k][b - 1] === null ? "no supply" : VOLTAGE[k][b - 1].toFixed(4)}`).join("<br>");
    tip.style.display = "block";
    const at = (X[b] / W) * r.width;
    tip.style.left = (b > 20 ? at - tip.offsetWidth - 14 : at + 14) + "px";
    tip.style.top = "12%";
  });
  svg.addEventListener("pointerleave", () => { tip.style.display = "none"; cross.setAttribute("d", ""); });
})();

/* ---------- moving between slides ---------- */
const slides = [...document.querySelectorAll(".slide")];
slides.forEach((s, i) => { s.dataset.n = i + 1; s.id = s.id || "slide-" + (i + 1); });
const current = () => {
  const mid = innerHeight / 2;
  let best = 0, d = Infinity;
  slides.forEach((s, i) => { const r = s.getBoundingClientRect(), g = Math.abs((r.top + r.bottom) / 2 - mid); if (g < d) { d = g; best = i; } });
  return best;
};
const go = i => slides[Math.max(0, Math.min(slides.length - 1, i))].scrollIntoView({ block: "center", behavior: "instant" });
addEventListener("keydown", e => {
  if (e.ctrlKey || e.metaKey || e.altKey) return;
  const fwd = ["ArrowRight", "ArrowDown", "PageDown", " "].includes(e.key);
  const back = ["ArrowLeft", "ArrowUp", "PageUp"].includes(e.key);
  if (e.key === " " && e.target.tagName === "BUTTON") return;
  if (fwd || back) {
    e.preventDefault();
    const i = current();
    const st = steppers.find(o => o.el === slides[i]);   // step through the cases first
    if (st && fwd && st.i < st.n - 1) return st.set(st.i + 1);
    if (st && back && st.i > 0) return st.set(st.i - 1);
    go(i + (fwd ? 1 : -1));
  } else if (e.key === "Home") { e.preventDefault(); go(0); }
  else if (e.key === "End") { e.preventDefault(); go(slides.length - 1); }
  else if (e.key === "f" || e.key === "F") document.fullscreenElement ? document.exitFullscreen() : document.documentElement.requestFullscreen();
});
let last = 0;
addEventListener("scroll", () => { last = current(); }, { passive: true });
addEventListener("resize", () => { if (innerWidth > 700) go(last); });
