const VOLTAGE = {"base": [1.0, 0.99703, 0.98294, 0.97546, 0.96806, 0.94966, 0.94617, 0.94133, 0.93506, 0.92924, 0.92838, 0.92688, 0.92077, 0.9185, 0.91709, 0.91572, 0.9137, 0.91309, 0.9965, 0.99293, 0.99222, 0.99158, 0.97935, 0.97268, 0.96936, 0.94773, 0.94517, 0.93373, 0.92551, 0.92195, 0.91779, 0.91687, 0.91659], "f29": [1.0, 0.99771, 0.98723, 0.98241, 0.97779, 0.96696, 0.96354, 0.95879, 0.95264, 0.94693, 0.94609, 0.94462, 0.93862, 0.9364, 0.93501, 0.93367, 0.93169, 0.93109, 0.99718, 0.99361, 0.9929, 0.99226, 0.98366, 0.97702, 0.97371, 0.96647, 0.96592, 0.96414, 0.9632, null, null, null, null], "r29": [1.0, 0.99738, 0.98903, 0.9858, 0.98282, 0.97601, 0.97426, 0.97233, 0.97091, 0.96996, 0.9699, 0.94607, 0.93406, 0.92918, 0.92529, 0.92097, 0.9127, 0.90914, 0.99531, 0.97787, 0.97305, 0.96496, 0.98547, 0.97884, 0.97554, 0.97553, 0.97498, 0.97322, 0.97229, 0.90501, 0.90501, 0.9055, 0.90697]};
// ^ Bus voltages in p.u. (bus 1..33) from the forward-backward sweep, fault 29-30.
//   base = before the fault, f29 = after isolation, r29 = after the MILP plan.

/* ---------- network model: IEEE 33-bus ---------- */
const TIES = [[8, 21], [9, 15], [12, 22], [18, 33], [25, 29]];
const LINES = [];
for (let i = 1; i < 18; i++) LINES.push([i, i + 1]);
LINES.push([2, 19], [19, 20], [20, 21], [21, 22], [3, 23], [23, 24], [24, 25], [6, 26]);
for (let i = 26; i < 33; i++) LINES.push([i, i + 1]);

const POS = {};
for (let i = 1; i <= 18; i++) POS[i] = [i * 64 - 30, 100];
[[19, 2], [20, 5], [21, 8], [22, 12]].forEach(([b, x]) => (POS[b] = [x * 64 - 30, 20]));
POS[23] = [162, 180]; POS[24] = [162, 270]; POS[25] = [420, 270];
for (let i = 26; i <= 33; i++) POS[i] = [354 + (i - 26) * (768 / 7), 190];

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
  if (k === "9-15") return `M${x1} ${y1}V145H${x2}V${y2}`;
  if (k === "25-29") return `M${x1} ${y1}H${x2}V${y2}`;
  if (k === "6-26") return `M${x1} ${y1}V${y2}`;
  return `M${x1} ${y1}L${x2} ${y2}`;
}

function buildNet(el) {
  let s = '<svg viewBox="0 0 1152 295" role="img" aria-label="Single-line diagram of the IEEE 33-bus network">';
  for (const [a, b] of [...TIES, ...LINES]) s += `<path class="ln" data-l="${id(a, b)}" d="${linePath(a, b)}"/>`;
  s += '<g class="marks"></g>';
  for (let i = 1; i <= 33; i++) {
    const [x, y] = POS[i];
    s += i === 1
      ? `<rect class="src" x="${x - 17}" y="${y - 17}" width="34" height="34"/><text class="inv" x="${x}" y="${y}">1</text>`
      : `<circle class="bus" data-b="${i}" cx="${x}" cy="${y}" r="14.5"/><text data-t="${i}" x="${x}" y="${y}">${i}</text>`;
  }
  el.innerHTML = s + "</svg>";
}

function showCase(el, name) {
  const c = CASES[name];
  const tie = new Set(TIES.map(t => id(...t)));
  const isOpen = k => k === c.fault || c.open.includes(k);
  const before = reach(k => !tie.has(k) && k !== c.fault);
  const now = reach(k => (tie.has(k) ? c.closed.includes(k) : !isOpen(k)));

  el.querySelectorAll(".ln").forEach(p => {
    const k = p.dataset.l, [a, b] = k.split("-").map(Number);
    let cls = "ln";
    if (tie.has(k)) cls += c.closed.includes(k) ? " tie-on" : " open";
    else if (isOpen(k)) cls += " open";
    else if (!now.has(a) || !now.has(b)) cls += " dead";
    p.setAttribute("class", cls);
  });
  el.querySelectorAll(".bus").forEach(p => {
    const b = +p.dataset.b;
    const st = c.shed.includes(b) ? "shed" : !now.has(b) ? "dead" : !before.has(b) ? "back" : "";
    p.setAttribute("class", "bus " + st);
    el.querySelector(`[data-t="${b}"]`).setAttribute("class", st === "back" || (st === "shed" && el.closest(".title")) ? "inv" : "");
  });
  // A cross on the faulted line, a bar on each line opened on purpose.
  let m = "";
  for (const k of [c.fault, ...c.open]) {
    if (!k) continue;
    const [a, b] = k.split("-").map(Number);
    const x = (POS[a][0] + POS[b][0]) / 2, y = (POS[a][1] + POS[b][1]) / 2;
    m += k === c.fault
      ? `<path class="x fault" d="M${x - 11} ${y - 11}l22 22M${x + 11} ${y - 11}l-22 22"/>`
      : `<path class="x" d="M${x} ${y - 13}v26"/>`;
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
const sim = document.getElementById("sim");
let step = 0;
function setStep(i) {
  step = i;
  const s = STEPS[i];
  showCase(sim.querySelector(".net"), s.c);
  sim.querySelector("#v").textContent = s.v;
  sim.querySelector("#v").parentNode.classList.toggle("bad", !!s.bad);
  sim.querySelector("#s").textContent = s.s;
  sim.querySelector("#t").textContent = s.t;
  sim.querySelectorAll(".steps button").forEach((b, j) => b.setAttribute("aria-pressed", j === i));
}
sim.querySelectorAll(".steps button").forEach((b, i) => b.addEventListener("click", () => setStep(i)));
setStep(0);

/* ---------- voltage profile ---------- */
(function chart() {
  const el = document.getElementById("chart");
  const W = 1150, H = 420, L = 58, R = 128, T = 16, B = 46;
  const x = b => L + 14 + ((b - 1) * (W - L - R - 14)) / 32;
  const y = v => T + ((1.0 - v) / 0.12) * (H - T - B);
  const series = [["base", "var(--live)", "Before fault"], ["f29", "var(--dead)", "After fault"], ["r29", "var(--restored)", "Restored"]];
  const feeders = [[1, 18], [19, 22], [23, 25], [26, 33]];   // lines break where a new lateral starts
  let s = `<svg viewBox="0 0 ${W} ${H}" role="img" aria-label="Voltage at each bus before the fault, after the fault and after restoration">`;
  for (let v = 0.88; v <= 1.001; v += 0.02) s += `<path class="grid" d="M${L} ${y(v)}H${W - R}"/><text x="${L - 10}" y="${y(v) + 5}" text-anchor="end">${v.toFixed(2)}</text>`;
  for (const b of [1, 6, 12, 18, 22, 25, 29, 33]) s += `<text x="${x(b)}" y="${H - 22}" text-anchor="middle">${b}</text>`;
  s += `<text x="${(L + W - R) / 2}" y="${H - 2}" text-anchor="middle">Bus number</text>`;
  s += `<path class="limit" d="M${L} ${y(0.9)}H${W - R}"/><text class="lab" x="${W - R + 10}" y="${y(0.9) + 5}">Limit 0.90</text>`;
  for (const [k, c] of series) for (const [a, b] of feeders) {
    let d = "";
    for (let i = a; i <= b; i++) { const v = VOLTAGE[k][i - 1]; if (v !== null) d += (d ? "L" : "M") + x(i).toFixed(1) + " " + y(v).toFixed(1); }
    if (d) s += `<path class="s" d="${d}" style="stroke:${c}"/>`;
  }
  const dot = (b, k, c, txt, dx, dy, an) => { const v = VOLTAGE[k][b - 1];
    return `<circle cx="${x(b)}" cy="${y(v)}" r="5" fill="${c}" stroke="#fff" stroke-width="2"/><text class="lab" x="${x(b) + dx}" y="${y(v) + dy}" text-anchor="${an}">${txt}</text>`; };
  s += dot(18, "base", "var(--live)", "0.913", 10, -4, "start") + dot(30, "r29", "var(--restored)", "0.905", 10, -9, "start");
  s += '<path id="cross" stroke="#8b98aa" d=""/></svg><div class="tip"></div>';
  el.innerHTML = s;
  const svg = el.querySelector("svg"), tip = el.querySelector(".tip"), cross = el.querySelector("#cross");
  svg.addEventListener("pointermove", e => {
    const r = svg.getBoundingClientRect(), px = ((e.clientX - r.left) / r.width) * W;
    const b = Math.max(1, Math.min(33, Math.round(((px - L - 14) * 32) / (W - L - R - 14)) + 1));
    cross.setAttribute("d", `M${x(b)} ${T}V${H - B}`);
    tip.innerHTML = `<strong>Bus ${b}</strong><br>` + series.map(([k, , n]) => `${n}: ${VOLTAGE[k][b - 1] === null ? "no supply" : VOLTAGE[k][b - 1].toFixed(4)}`).join("<br>");
    tip.style.display = "block";
    const left = (x(b) / W) * r.width;
    tip.style.left = (b > 20 ? left - tip.offsetWidth - 14 : left + 14) + "px";
    tip.style.top = "8%";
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
    if (slides[i] === sim) {            // the simulation slide steps through its cases first
      if (fwd && step < STEPS.length - 1) return setStep(step + 1);
      if (back && step > 0) return setStep(step - 1);
    }
    go(i + (fwd ? 1 : -1));
  } else if (e.key === "Home") { e.preventDefault(); go(0); }
  else if (e.key === "End") { e.preventDefault(); go(slides.length - 1); }
  else if (e.key === "f" || e.key === "F") document.fullscreenElement ? document.exitFullscreen() : document.documentElement.requestFullscreen();
});
let last = 0;
addEventListener("scroll", () => { last = current(); }, { passive: true });
addEventListener("resize", () => { if (innerWidth > 700) go(last); });
