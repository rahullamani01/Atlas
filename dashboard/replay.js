"use strict";
const el = id => document.getElementById(id);
const runs = JSON.parse(el("recordings").textContent);
const ns = "http://www.w3.org/2000/svg";
const names = {
  "return-seed4-native": "Return · native heading (collision)",
  "return-seed4-west": "Return · west heading (true finish)",
  "integrated-seed0": "Integrated navigation · obstacle replan",
};
let run, frame = 0, playback = null, layers = [];
const fmt = (value, digits = 2) => value.toFixed(digits);
function shape(parent, tag, attrs) {
  const node = document.createElementNS(ns, tag);
  for (const [key, value] of Object.entries(attrs)) node.setAttribute(key, value);
  parent.append(node);
  return node;
}
function line(parent, points, color, width, dashed = false) {
  shape(parent, "polyline", {
    points: points.map(p => `${p[0]},${p[1]}`).join(" "), fill: "none", stroke: color,
    "stroke-width": width, "stroke-dasharray": dashed ? ".22 .13" : "none",
  });
}
function robot(parent, pose, color) {
  shape(parent, "circle", {cx: pose[0], cy: pose[1], r: .19, fill: color});
  line(parent, [pose, [pose[0] + .56 * Math.cos(pose[2]), pose[1] + .56 * Math.sin(pose[2])]], color, .11);
}
function drawMap(sample, active) {
  const svg = el("map"), w = run.world.width, h = run.world.height;
  svg.setAttribute("viewBox", `-0.3 -0.3 ${w + .6} ${h + .6}`);
  svg.replaceChildren();
  const g = shape(svg, "g", {transform: `translate(0 ${h}) scale(1 -1)`});
  shape(g, "rect", {x: 0, y: 0, width: w, height: h, fill: "#15212c", stroke: "#617585", "stroke-width": .09});
  for (let x = 2; x < w; x += 2) line(g, [[x, 0], [x, h]], "#283844", .035);
  for (let y = 2; y < h; y += 2) line(g, [[0, y], [w, y]], "#283844", .035);
  for (const r of [...run.world.obstacles, ...active.added]) {
    shape(g, "rect", {x: r.xmin, y: r.ymin, width: r.xmax-r.xmin, height: r.ymax-r.ymin,
      fill: active.added.includes(r) ? "#d47b56" : "#556675"});
  }
  if (el("plan").checked) {
    if (active.previous) line(g, active.previous, "#778895", .06, true);
    line(g, active.path, "#c1b5fc", .09, true);
    if (sample) shape(g, "circle", {cx: sample.waypoint_xy[0], cy: sample.waypoint_xy[1], r: .15, fill: "#c1b5fc"});
  }
  const goal = run.plan.at(-1);
  shape(g, "circle", {cx: goal[0], cy: goal[1], r: .27, stroke: "white", "stroke-width": .08, fill: "none"});
  if (sample && el("hits").checked) {
    const origin = sample.scan_pose ?? sample.estimated_pose;
    for (const [angle, range] of sample.lidar_hits) {
      const x = origin[0] + range*Math.cos(origin[2]+angle), y = origin[1] + range*Math.sin(origin[2]+angle);
      line(g, [origin, [x, y]], "#688b9d", .025);
      shape(g, "circle", {cx: x, cy: y, r: .07, fill: "#a9cbd6"});
    }
  }
  const samples = run.samples.slice(0, frame);
  if (el("truth").checked) {
    line(g, [run.initial_true_pose, ...samples.map(s => s.true_pose)], "#67ded2", .09);
    robot(g, sample?.true_pose ?? run.initial_true_pose, "#67ded2");
  }
  if (sample && el("estimate").checked) {
    line(g, samples.map(s => s.estimated_pose), "#ffbd68", .07);
    robot(g, sample.estimated_pose, "#ffbd68");
  }
}
function fields(id, rows) {
  el(id).replaceChildren();
  for (const [key, value] of rows) {
    const dt = document.createElement("dt"), dd = document.createElement("dd");
    dt.textContent = key;
    dd.textContent = value;
    el(id).append(dt, dd);
  }
}
function eventLabel(e) {
  return e.kind.replaceAll("_", " ") + (e.detail ? ` · ${e.detail}` : "");
}
function render(index) {
  frame = Math.min(run.samples.length, Math.max(0, index));
  const s = run.samples[frame-1], time = s?.time_s ?? 0;
  const truth = s?.true_pose ?? run.initial_true_pose, estimate = s?.estimated_pose;
  const events = run.events.filter(e => e.time_s <= time);
  const last = events.at(-1);
  const poseLabel = p => `${fmt(p[0])}, ${fmt(p[1])} m · ${fmt(p[2]*180/Math.PI, 1)}°`;
  el("seek").value = frame;
  el("clock").textContent = `${fmt(time)} / ${fmt(run.metrics.duration)} s`;
  el("event").value = events.length-1;
  el("eventText").textContent = `Last event at ${fmt(last.time_s)} s: ` +
    events.filter(e => e.time_s === last.time_s).map(eventLabel).join(" → ");
  fields("state", [
    ["Frame", `${frame} / ${run.samples.length}`], ["Truth (x, y, yaw)", poseLabel(truth)],
    ["Estimate", estimate ? poseLabel(estimate) : "Not sampled"],
    ["Position error", estimate ? `${fmt(Math.hypot(estimate[0]-truth[0], estimate[1]-truth[1]), 3)} m` : "—"],
    ["Nearest waypoint", s ? `${s.waypoint_index} · (${s.waypoint_xy.map(n => fmt(n)).join(", ")})` : "—"],
    ["Body clearance", s ? `${fmt(s.clearance_m, 3)} m` : "—"],
    ["Command (v, ω)", s ? `${fmt(s.command_vw[0])} m/s · ${fmt(s.command_vw[1])} rad/s` : "—"],
  ]);
  el("back").disabled = frame === 0;
  el("forward").disabled = frame === run.samples.length;
  drawMap(s, layers[frame]);
}
function pause() {
  if (playback !== null) cancelAnimationFrame(playback);
  playback = null;
  el("play").textContent = "Play";
}
function seek(index) { pause(); render(index); }
function selectRun() {
  pause();
  run = runs[Number(el("recording").value)];
  let layer = {path: run.plan, added: [], previous: null};
  layers = [layer];
  for (const s of run.samples) {
    if (s.new_plan) layer = {...layer, previous: layer.path, path: s.new_plan};
    if (s.added_obstacle) layer = {...layer, added: [...layer.added, s.added_obstacle]};
    layers.push(layer);
  }
  el("seek").max = run.samples.length;
  el("event").replaceChildren(...run.events.map((e, i) => new Option(`${fmt(e.time_s)} s · ${eventLabel(e)}`, i)));
  const m = run.metrics, finish = m.collisions === 0 && m.true_goal_distance <= run.config.goal_tolerance_m;
  el("outcome").textContent = `${eventLabel(run.events.at(-1))} · ${finish ? "within" : "outside"} true finish criterion`;
  fields("metrics", [["True goal distance", `${fmt(m.true_goal_distance, 4)} m`],
    ["Tolerance", `${fmt(run.config.goal_tolerance_m)} m`], ["Position RMS", `${fmt(m.filter_rms, 4)} m`],
    ["Collisions", m.collisions], ["Reported arrival", m.reached ? "Yes" : "No"],
    ["Seed / beam budget", `${run.config.seed} / ${run.config.beams}`]]);
  render(0);
}
el("recording").replaceChildren(...runs.map((r,i) => new Option(names[r.id] ?? r.id, i)));
el("recording").onchange = selectRun;
el("seek").oninput = () => seek(Number(el("seek").value));
el("back").onclick = () => seek(frame-1);
el("forward").onclick = () => seek(frame+1);
el("reset").onclick = () => seek(0);
el("event").onchange = () => seek(Math.round(run.events[Number(el("event").value)].time_s / run.config.dt_s));
for (const id of ["truth", "estimate", "plan", "hits"]) el(id).onchange = () => render(frame);
el("play").onclick = () => {
  if (playback !== null) { pause(); return; }
  if (frame === run.samples.length) render(0);
  let elapsed = frame * run.config.dt_s, prev = performance.now();
  function tick(now) {
    elapsed += (now-prev) * Number(el("speed").value) / 1000;
    prev = now;
    const next = Math.min(run.samples.length, Math.floor(elapsed / run.config.dt_s));
    if (next !== frame) render(next);
    if (frame === run.samples.length) pause();
    else playback = requestAnimationFrame(tick);
  }
  el("play").textContent = "Pause";
  playback = requestAnimationFrame(tick);
};
selectRun();
