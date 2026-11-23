const NS = 'http://www.w3.org/2000/svg';
const RED = '#e5322d', BLUE = '#3a7bd5', GREEN = '#1f9d6b';

export function initHex(root) {
  const svg = root.querySelector('#hex');
  const el = (n, a, p = svg) => { const e = document.createElementNS(NS, n); for (const k in a) e.setAttribute(k, a[k]); p.appendChild(e); return e; };
  const txt = (x, y, s, style, anchor = 'middle') => { el('text', { x, y, 'text-anchor': anchor, style: `font-family:Poppins,sans-serif;${style}` }).textContent = s; };

  const cx = 260, cy = 165, r = 108;
  const pts = [...Array(6)].map((_, i) => { const a = Math.PI / 3 * i + Math.PI / 6; return [cx + r * Math.cos(a), cy + r * Math.sin(a)]; });
  el('polygon', { points: pts.map((p) => p.join(',')).join(' '), fill: RED, 'fill-opacity': .09, stroke: RED, 'stroke-width': 2.5 });
  txt(cx, cy - 34, 'mira_core', `font-size:17px;font-weight:700;fill:${RED}`);
  txt(cx, cy - 12, 'pure Python · numpy · py_trees', 'font-size:9.5px;fill:#7b8090');
  txt(cx, cy + 14, 'missions · trees · behaviors', 'font-size:11px;font-weight:600;fill:#141b2d');
  txt(cx, cy + 30, 'traj_gen · geometry · vehicle', 'font-size:10.5px;font-weight:600;fill:#141b2d');
  txt(cx, cy + 56, 'no rclpy · px4_msgs · cv2', `font-size:9.5px;fill:${RED}`);
  txt(cx, cy + r + 22, 'dependencies point inward: adapters → ports → core', 'font-size:9.5px;fill:#7b8090');

  const driving = [['bt_node', 'tick loop'], ['launch files', 'profiles'], ['pytest', 'fakes']];
  const driven = [['ros', 'service / action clients'], ['px4', 'flight manager'], ['sensors', 'cameras · thermal'], ['perception', 'hotspot · gate · dolls'], ['payload', 'servo · LEDs']];
  const flows = [];

  driving.forEach(([a, b], i) => {
    const y = 80 + i * 56;
    el('rect', { x: 6, y: y - 20, width: 104, height: 40, rx: 9, fill: '#fff', stroke: BLUE, 'stroke-width': 1.6 });
    txt(58, y - 2, a, 'font-size:12px;font-weight:600;fill:#141b2d');
    txt(58, y + 12, b, 'font-size:9.5px;fill:#7b8090');
    const px = cx - r * Math.cos(Math.PI / 6) + 0, py = cy - 46 + i * 46;
    el('circle', { cx: px + 2, cy: py, r: 6, fill: RED });
    flows.push(el('path', { d: `M110,${y} C150,${y} 150,${py} ${px - 4},${py}`, class: 'edge', stroke: BLUE, fill: 'none', style: 'stroke-opacity:.5' }));
  });
  driven.forEach(([a, b], i) => {
    const y = 40 + i * 52;
    el('rect', { x: 398, y: y - 20, width: 116, height: 40, rx: 9, fill: '#fff', stroke: BLUE, 'stroke-width': 1.6 });
    txt(456, y - 2, a, 'font-size:12px;font-weight:600;fill:#141b2d');
    txt(456, y + 12, b, 'font-size:9.5px;fill:#7b8090');
    const px = cx + r * Math.cos(Math.PI / 6) - 2, py = cy - 80 + i * 40;
    el('circle', { cx: px, cy: py, r: 6, fill: RED });
    flows.push(el('path', { d: `M${px + 4},${py} C${px + 50},${py} 350,${y} 398,${y}`, class: 'edge', stroke: BLUE, fill: 'none', style: 'stroke-opacity:.5' }));
  });

  el('rect', { x: 70, y: 322, width: 380, height: 94, rx: 16, fill: GREEN, 'fill-opacity': .07, stroke: GREEN, 'stroke-dasharray': '6 5', 'stroke-width': 1.6 });
  txt(260, 346, 'app/ · isolated, no ports', `font-size:12px;font-weight:700;fill:${GREEN}`);
  txt(260, 368, 'fast_lio · livox · raptor (RL training, PX4 modules)', 'font-size:10.5px;fill:#141b2d');
  txt(260, 386, 'URDF and CAD · PX4 params · px4_msgs · bridges', 'font-size:10.5px;fill:#141b2d');
  txt(260, 404, 'vehicles/ calibrations stay the single source of truth', 'font-size:9.5px;fill:#7b8090');

  const dots = flows.map((p, i) => ({ p, len: p.getTotalLength(), o: (i * .21) % 1, d: el('circle', { r: 3, fill: BLUE }) }));
  let visible = false;
  new IntersectionObserver(([e]) => { visible = e.isIntersecting; }, { rootMargin: '100px' }).observe(svg);
  const reduce = matchMedia('(prefers-reduced-motion: reduce)').matches;
  let last = performance.now();
  function tick(now) {
    requestAnimationFrame(tick);
    const dt = (now - last) / 1000;
    last = now;
    if (!visible || reduce) return;
    dots.forEach((k, i) => {
      k.o = (k.o + dt * 70 / k.len) % 1;
      const pt = k.p.getPointAtLength(k.o * k.len);
      k.d.setAttribute('cx', pt.x);
      k.d.setAttribute('cy', pt.y);
    });
  }
  requestAnimationFrame(tick);
}
