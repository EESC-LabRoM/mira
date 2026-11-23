const NS = 'http://www.w3.org/2000/svg';
const WINDOW = 0.2;

export function initController(root) {
  const lanes = [...root.querySelectorAll('#stack .layer')].map((layer) => {
    const hz = +layer.dataset.hz;
    const lane = layer.querySelector('.lane');
    const size = hz >= 500 ? 3 : hz >= 100 ? 5 : 8;
    const ticks = [];
    for (let j = 0; j < hz * WINDOW; j++) {
      const i = document.createElement('i');
      const pos = j / (hz * WINDOW);
      i.style.left = pos * 100 + '%';
      i.style.width = i.style.height = size + 'px';
      i.style.margin = `${-size / 2}px 0 0 ${-size / 2}px`;
      i.style.opacity = .18;
      lane.appendChild(i);
      ticks.push({ i, pos });
    }
    const cur = document.createElement('div');
    cur.style.cssText = 'position:absolute;top:0;bottom:0;width:2px;background:#141b2d;opacity:.5';
    lane.appendChild(cur);
    return { ticks, cur };
  });

  const speed = root.querySelector('#scope-speed');
  const label = root.querySelector('#scope-label');
  const sync = () => { label.textContent = speed.value + '×'; };
  speed.addEventListener('input', sync);
  sync();

  const stack = root.querySelector('#stack');
  let visible = false;
  new IntersectionObserver(([e]) => { visible = e.isIntersecting; }, { rootMargin: '100px' }).observe(stack);
  const reduce = matchMedia('(prefers-reduced-motion: reduce)').matches;

  function tick(now) {
    requestAnimationFrame(tick);
    if (!visible || reduce) return;
    const phase = (now / 1000 / (WINDOW * speed.value)) % 1;
    for (const l of lanes) {
      l.cur.style.left = phase * 100 + '%';
      for (const t of l.ticks) {
        const age = (phase - t.pos + 1) % 1;
        t.i.style.opacity = age < .12 ? 1 - age / .12 * .8 : .18;
        t.i.style.transform = age < .12 ? `scale(${1.6 - age / .12 * .6})` : 'scale(1)';
      }
    }
  }
  requestAnimationFrame(tick);

  const net = root.querySelector('#net');
  const ins = ['position', 'attitude', 'linear velocity', 'angular velocity', 'previous action'];
  const el = (n, a, p) => { const e = document.createElementNS(NS, n); for (const k in a) e.setAttribute(k, a[k]); p.appendChild(e); return e; };
  ins.forEach((s, i) => {
    const y = 20 + i * 36;
    el('rect', { x: 4, y: y - 12, width: 112, height: 26, rx: 7, fill: '#fff', stroke: '#cfd3dc' }, net);
    const t = el('text', { x: 60, y: y + 5, 'text-anchor': 'middle', style: 'font:500 10.5px Poppins,sans-serif;fill:#141b2d' }, net);
    t.textContent = s;
    el('path', { d: `M116,${y + 1} C150,${y + 1} 150,100 184,100`, class: 'edge flow' }, net);
  });
  el('rect', { x: 184, y: 62, width: 90, height: 76, rx: 12, fill: '#fdeceb', stroke: '#e5322d', 'stroke-width': 1.6 }, net);
  el('text', { x: 229, y: 96, 'text-anchor': 'middle', style: 'font:600 13px Poppins,sans-serif;fill:#141b2d' }, net).textContent = 'GRU actor';
  el('text', { x: 229, y: 114, 'text-anchor': 'middle', style: 'font:400 10px Poppins,sans-serif;fill:#7b8090' }, net).textContent = 'recurrent state';
  el('path', { d: 'M244,62 a14,14 0 1 1 28,0', fill: 'none', stroke: '#e5322d', 'stroke-width': 1.4, class: 'flow' }, net);
  for (let i = 0; i < 4; i++) {
    const y = 40 + i * 40;
    el('path', { d: `M274,100 C310,100 310,${y} 346,${y}`, class: 'edge flow' }, net);
    el('circle', { cx: 362, cy: y, r: 15, fill: '#fff', stroke: '#cfd3dc' }, net);
    el('text', { x: 362, y: y + 4, 'text-anchor': 'middle', style: 'font:600 10px Poppins,sans-serif;fill:#141b2d' }, net).textContent = 'M' + (i + 1);
  }
  el('text', { x: 400, y: 104, 'text-anchor': 'start', style: 'font:400 10px Poppins,sans-serif;fill:#7b8090' }, net).textContent = '';
}
