import { MouseJoint, scenes, vec } from '../src/index.js';

const canvas = document.getElementById('c');
const ctx = canvas.getContext('2d');
const statsEl = document.getElementById('stats');
let world;
let current = 'pyramid';
let paused = false;
let mouseJoint = null;
const view = { scale: 20, cx: 0, cy: 8 };
// centre x, centre y, and the width and height (metres) that must fit on screen
const VIEWS = { pyramid: [0, 10, 24, 22], bridge: [0, 1, 30, 20], rain: [0, 9, 27, 22], cradle: [0, 2.2, 9, 6], tower: [0, 7.5, 16, 17] };

function load(name) {
  current = name;
  world = scenes.DEMOS[name]();
  mouseJoint = null;
  const [cx, cy, w, h] = VIEWS[name];
  Object.assign(view, { cx, cy, width: w, height: h });
  document.querySelectorAll('#scenes button').forEach((b) => b.classList.toggle('on', b.dataset.name === name));
}

for (const name of Object.keys(scenes.DEMOS)) {
  const b = document.createElement('button');
  b.textContent = name[0].toUpperCase() + name.slice(1);
  b.dataset.name = name;
  b.onclick = () => load(name);
  document.getElementById('scenes').append(b, ' ');
}
document.getElementById('pause').onclick = (e) => {
  paused = !paused;
  e.target.textContent = paused ? 'Play' : 'Pause';
};
document.getElementById('step').onclick = () => world.step(1 / 60);
document.getElementById('reset').onclick = () => load(current);

function resize() {
  const dpr = window.devicePixelRatio || 1;
  canvas.width = canvas.clientWidth * dpr;
  canvas.height = canvas.clientHeight * dpr;
}
window.addEventListener('resize', resize);

const toScreen = (p) => ({ x: canvas.width / 2 + (p.x - view.cx) * view.scale, y: canvas.height / 2 - (p.y - view.cy) * view.scale });
const toWorld = (x, y) => vec((x - canvas.width / 2) / view.scale + view.cx, -(y - canvas.height / 2) / view.scale + view.cy);

function eventPoint(e) {
  const r = canvas.getBoundingClientRect();
  const dpr = canvas.width / r.width;
  return toWorld((e.clientX - r.left) * dpr, (e.clientY - r.top) * dpr);
}

function bodyAt(p) {
  for (const b of world.bodies) {
    if (b.isStatic) continue;
    if (b.shape.type === 'circle') {
      if (Math.hypot(p.x - b.position.x, p.y - b.position.y) <= b.shape.radius) return b;
    } else {
      const v = b.worldVertices();
      let inside = true;
      for (let i = 0; i < v.length; i++) {
        const a = v[i];
        const c = v[(i + 1) % v.length];
        if ((c.x - a.x) * (p.y - a.y) - (c.y - a.y) * (p.x - a.x) < 0) inside = false;
      }
      if (inside) return b;
    }
  }
  return null;
}

canvas.addEventListener('pointerdown', (e) => {
  const p = eventPoint(e);
  const b = bodyAt(p);
  if (b) {
    mouseJoint = new MouseJoint(b, p);
    world.addJoint(mouseJoint);
    canvas.setPointerCapture(e.pointerId);
  }
});
canvas.addEventListener('pointermove', (e) => {
  if (mouseJoint) mouseJoint.target = eventPoint(e);
});
const release = () => {
  if (mouseJoint) world.joints = world.joints.filter((j) => j !== mouseJoint);
  mouseJoint = null;
};
canvas.addEventListener('pointerup', release);
canvas.addEventListener('pointercancel', release);

const COLORS = ['#e07a5f', '#3d85c6', '#81b29a', '#f2cc8f', '#9b72cf', '#e5989b'];
const dark = matchMedia('(prefers-color-scheme: dark)');

function draw() {
  view.scale = Math.min(canvas.width / view.width, canvas.height / view.height);
  ctx.clearRect(0, 0, canvas.width, canvas.height);
  ctx.lineWidth = Math.max(1, view.scale * 0.03);
  const stroke = dark.matches ? '#e8e6e3' : '#222';
  for (const b of world.bodies) {
    ctx.beginPath();
    if (b.shape.type === 'circle') {
      const c = toScreen(b.position);
      ctx.arc(c.x, c.y, b.shape.radius * view.scale, 0, 2 * Math.PI);
      const edge = toScreen(b.toWorld(vec(b.shape.radius, 0)));
      ctx.moveTo(c.x, c.y);
      ctx.lineTo(edge.x, edge.y);
    } else {
      b.worldVertices().forEach((v, i) => {
        const s = toScreen(v);
        if (i === 0) ctx.moveTo(s.x, s.y);
        else ctx.lineTo(s.x, s.y);
      });
      ctx.closePath();
    }
    ctx.fillStyle = b.isStatic ? (dark.matches ? '#3a3c42' : '#cfcbc4') : COLORS[b.id % COLORS.length];
    ctx.globalAlpha = b.isStatic ? 1 : 0.85;
    if (b.shape.type === 'polygon' || b.isStatic) ctx.fill();
    else ctx.fill();
    ctx.globalAlpha = 1;
    ctx.strokeStyle = stroke;
    ctx.stroke();
  }
  ctx.strokeStyle = dark.matches ? '#aaa' : '#555';
  for (const j of world.joints) {
    if (!j.a || !j.rA) continue;
    const a = toScreen({ x: j.a.position.x + j.rA.x, y: j.a.position.y + j.rA.y });
    const b = toScreen({ x: j.b.position.x + j.rB.x, y: j.b.position.y + j.rB.y });
    ctx.beginPath();
    ctx.moveTo(a.x, a.y);
    ctx.lineTo(b.x, b.y);
    ctx.stroke();
  }
  if (mouseJoint && mouseJoint.rB) {
    const a = toScreen({ x: mouseJoint.b.position.x + mouseJoint.rB.x, y: mouseJoint.b.position.y + mouseJoint.rB.y });
    const t = toScreen(mouseJoint.target);
    ctx.strokeStyle = '#2e86ab';
    ctx.beginPath();
    ctx.moveTo(a.x, a.y);
    ctx.lineTo(t.x, t.y);
    ctx.stroke();
  }
}

let ms = 0;
function frame() {
  if (!paused) {
    const t = performance.now();
    world.step(1 / 60);
    ms = 0.9 * ms + 0.1 * (performance.now() - t);
  }
  draw();
  statsEl.textContent = `${world.bodies.length} bodies · ${world.stats.contacts} contacts · ${ms.toFixed(2)} ms/step`;
  requestAnimationFrame(frame);
}

resize();
load('pyramid');
frame();
