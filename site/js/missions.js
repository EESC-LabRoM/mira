const NS = 'http://www.w3.org/2000/svg';

const MISSIONS = {
  m1: {
    title: 'Mission 1 · Obstacle course',
    desc: 'The tree stages the vehicle at the first portal, then runs a single trajectory-generator maneuver, <code>circuit</code>, through the surveyed windows, bars and tubes. A window detector can refine the surveyed gate poses.',
    mini: [['240 s', 'mission deadline'], ['90 s', 'circuit deadline'], ['5', 'objectives']],
    steps: [['Stage at the first portal', 'Position in front of the first blue window.'], ['Blue window A', 'Objective m1.window_a_blue.'], ['Red bar, high pass', 'Objective m1.bar_red_high.'], ['Blue bar, low pass', 'Objective m1.bar_blue_low.'], ['Tubes', 'Objective m1.tubes.'], ['Blue window B', 'Objective m1.window_b_blue.']],
  },
  m2: {
    title: 'Mission 2 · Dark room and doll count',
    desc: 'The vehicle enters a dark room, switches on the LED strip, and sweeps left and right with the down camera while the doll counter tracks hits. The count is resolved after landing.',
    mini: [['180 s', 'mission deadline'], ['120 s', 'count deadline'], ['1 Hz', 'sweep capture']],
    steps: [['Enter the room', 'Maneuver mission2_enter.'], ['Lights on', 'Service /payload/leds_on.'], ['Start the doll sweep', 'Service /baby_counter/start_sweep.'], ['Sweep right, then left', 'Maneuvers mission2_right and mission2_left.'], ['Stop the sweep', 'Service /baby_counter/stop_sweep.'], ['Exit and lights off', 'Maneuver mission2_exit.'], ['Count after landing', 'Objective m2.counted.']],
  },
  m3: {
    title: 'Mission 3 · Hot spot and cone drop',
    desc: 'From survey altitude the vehicle scans the box area with the down camera and the thermal array, visits the candidate boxes, flashes the LED over the hot one and drops a cone on it.',
    mini: [['150 s', 'mission deadline'], ['3.0 m', 'survey altitude'], ['1.4 m', 'inspect altitude'], ['0.45 m', 'drop altitude']],
    steps: [['Climb to 3.0 m', 'Detector started, setpoint stream held.'], ['Survey both halves', 'The box area is covered one half after the other.'], ['Latch up to three boxes', 'SAM3 finds crates; projected with the odometry.'], ['Visit each at 1.4 m', 'Read the thermal score.'], ['Blink the LED for 3 s', 'Service /payload/blink_hotspot_led.'], ['Descend to 0.45 m', 'Centre over the hot box.'], ['Drop the cone', 'Service /payload/drop_cone, then clear 1 m.']],
  },
  m4: {
    title: 'Mission 4 · Turbine disc',
    desc: 'Flight plan B. The vehicle picks up a copper disc, finds the disc on the blade with SAM3 and touches it twice with a stand-off, falling back to the surveyed position if the detector does not lock.',
    mini: [['240 s', 'mission deadline'], ['80 mm', 'disc diameter'], ['2', 'touches'], ['0.30 m', 'stand-off']],
    steps: [['Pick up the copper disc', 'At the surveyed pickup point.'], ['Lift and move right', 'Toward the blade.'], ['Start the disc detector', 'Service /disc_detector/start.'], ['Acquire the disc', 'SAM3 for up to 15 s, else the surveyed disc.'], ['Touch twice', '2 s hold per touch.'], ['Back off', 'Objective m4.disc_touched.']],
  },
};

const STEP_MS = 1500;

export function initMissions(root) {
  const tabs = root.querySelector('#mission-tabs');
  const title = root.querySelector('#m-title');
  const desc = root.querySelector('#m-desc');
  const mini = root.querySelector('#m-mini');
  const stepsEl = root.querySelector('#m-steps');
  const play = root.querySelector('#m-play');
  const reset = root.querySelector('#m-reset');
  const bar = root.querySelector('#m-bar');
  let key = 'm1', idx = 0, playing = true, last = performance.now(), acc = 0;

  function load(k) {
    key = k;
    const m = MISSIONS[k];
    title.textContent = m.title;
    desc.innerHTML = m.desc;
    mini.innerHTML = m.mini.map(([a, b]) => `<div><b>${a}</b>${b}</div>`).join('');
    stepsEl.innerHTML = m.steps.map(([a, b]) => `<div class="step"><i></i><b>${a}</b><span>${b}</span></div>`).join('');
    idx = 0; acc = 0;
    paint();
  }
  function paint() {
    const n = MISSIONS[key].steps.length;
    [...stepsEl.children].forEach((s, i) => {
      s.classList.toggle('done', i < idx);
      s.classList.toggle('now', i === idx);
    });
    bar.style.width = ((idx + Math.min(acc / STEP_MS, 1)) / n * 100) + '%';
  }

  tabs.addEventListener('click', (e) => {
    const b = e.target.closest('button');
    if (!b) return;
    tabs.querySelectorAll('button').forEach((x) => x.classList.toggle('on', x === b));
    load(b.dataset.k);
  });
  play.addEventListener('click', () => { playing = !playing; play.textContent = playing ? 'Pause' : 'Play'; });
  reset.addEventListener('click', () => { idx = 0; acc = 0; paint(); });

  let visible = false;
  new IntersectionObserver(([e]) => { visible = e.isIntersecting; }, { rootMargin: '100px' }).observe(stepsEl);
  const reduce = matchMedia('(prefers-reduced-motion: reduce)').matches;
  function tick(now) {
    requestAnimationFrame(tick);
    const dt = now - last;
    last = now;
    if (!visible || !playing || reduce) return;
    acc += dt;
    if (acc >= STEP_MS) {
      acc = 0;
      idx = (idx + 1) % (MISSIONS[key].steps.length + 1);
      if (idx === MISSIONS[key].steps.length) { acc = -800; }
    }
    paint();
  }
  load('m1');
  requestAnimationFrame(tick);

  const svg = root.querySelector('#bt');
  const el = (n, a, p) => { const e = document.createElementNS(NS, n); for (const k in a) e.setAttribute(k, a[k]); p.appendChild(e); return e; };
  const T = {
    root: [540, 34, 'Root', 'selector', 150],
    safety: [170, 112, 'Safety', 'battery < 25 % · odom > 1 s', 170],
    plan: [610, 112, 'FlightPlanRunner', 'FlightA or FlightB', 170],
    idle: [900, 112, 'Idle', 'wait for set_running', 170],
    land: [170, 190, 'EmergencyLand', 'on safety trip', 150],
    takeoff: [370, 200, 'Takeoff', '', 86],
    m1: [466, 200, 'Mission 1', '', 86],
    m3: [562, 200, 'Mission 3', '', 86],
    m2: [658, 200, 'Mission 2', '', 86],
    landing: [754, 200, 'Landing', 'precision', 86],
    count: [850, 200, 'Count dolls', '', 86],
  };
  const links = [['root', 'safety'], ['root', 'plan'], ['root', 'idle'], ['safety', 'land'], ['plan', 'takeoff'], ['plan', 'm1'], ['plan', 'm3'], ['plan', 'm2'], ['plan', 'landing'], ['plan', 'count']];
  const h = 44;
  for (const [a, b] of links) {
    const A = T[a], B = T[b];
    const y1 = A[1] + h / 2, y2 = B[1] - h / 2;
    el('path', { d: `M${A[0]},${y1} C${A[0]},${(y1 + y2) / 2} ${B[0]},${(y1 + y2) / 2} ${B[0]},${y2}`, class: 'edge' }, svg);
  }
  const nodes = {};
  for (const [k, [x, y, t, s, w]] of Object.entries(T)) {
    const g = el('g', { class: 'node', style: 'cursor:default' }, svg);
    el('rect', { x: x - w / 2, y: y - h / 2, width: w, height: h, rx: 9 }, g);
    el('text', { x, y: s ? y - 2 : y + 5, 'text-anchor': 'middle', class: 't', style: w < 100 ? 'font-size:11.5px' : '' }, g).textContent = t;
    if (s) el('text', { x, y: y + 13, 'text-anchor': 'middle', class: 's', style: w < 100 ? 'font-size:9px' : '' }, g).textContent = s;
    nodes[k] = g;
  }
  const order = ['root', 'safety', 'plan', 'takeoff', 'm1', 'm3', 'm2', 'landing', 'count'];
  let oi = 0, treeVisible = false;
  new IntersectionObserver(([e]) => { treeVisible = e.isIntersecting; }, { rootMargin: '100px' }).observe(svg);
  setInterval(() => {
    if (!treeVisible || reduce) return;
    Object.values(nodes).forEach((n) => n.classList.remove('sel'));
    const k = order[oi];
    if (k) {
      nodes[k].classList.add('sel');
      nodes.root.classList.add('sel');
    }
    oi = (oi + 1) % (order.length + 1);
  }, 650);
}
