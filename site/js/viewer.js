import * as THREE from 'three';
import { STLLoader } from 'three/addons/STLLoader.js';
import { OrbitControls } from 'three/addons/OrbitControls.js';

const MESH = 'assets/meshes/';
const ACCENT = 0xe5322d;

const PARTS = [
  { id: 'frame', label: 'Airframe', cad: 'Drone_5pol', files: ['frame'], color: 0x1a1b1f, rough: .55, metal: .25, mass: .130, dir: [0, 0, 0], desc: 'Central avionics deck and arms, 3D-printed in PLA with 15 % honeycomb infill and four perimeter walls. The collision box in the URDF is 0.329 × 0.294 × 0.118 m.' },
  { id: 'guard', label: 'Propeller guard', cad: 'Protetor_5pol', files: ['guard'], color: 0x1a1b1f, rough: .55, metal: .25, mass: .100, dir: [0, 0, -.07], desc: 'Collision guard around the four rotors; it protects the propellers in contact with walls and bars.' },
  { id: 'spacers', label: 'Spacers', cad: 'Espassador', files: ['spacers'], color: 0x9fa3a8, rough: .35, metal: .8, mass: .015, dir: [0, 0, .035], desc: 'Standoffs between the frame plates.' },
  { id: 'motors', label: 'Motors', cad: 'Motor 2107.5 × 4', files: ['motors'], color: 0xc7c7cc, rough: .3, metal: .85, mass: .132, dir: [0, 0, -.035], desc: 'Four GEPRC SpeedX2 2107.5, 1960 KV motors. Simulated with a thrust constant of 8.55e-6 and 12.5 ms / 25 ms time constants.' },
  { id: 'props', label: 'Propellers', cad: 'Propeller CCW/CW Pusher × 4', files: [], color: 0xd90d0d, rough: .4, metal: 0, mass: .018, dir: [0, 0, .06], desc: 'T-Motor T5146. Rotors 0 and 1 spin counter-clockwise, rotors 2 and 3 clockwise. 4.5 g each in the URDF.' },
  { id: 'supports', label: 'Supports', cad: 'Suporte Jetson, Suporte_D435I', files: ['supports'], color: 0xede9e3, rough: .65, metal: 0, mass: .010, dir: [0, 0, .06], desc: 'White supports that hold the Jetson and the camera module.' },
  { id: 'jetson', label: 'Jetson module', cad: 'A603', files: ['jetson'], color: 0x4d4d52, rough: .6, metal: .3, mass: .100, dir: [-.05, 0, .16], desc: 'Companion computer, a Jetson Orin NX 16 GB in the flown configuration. Runs ROS 2 and the XRCE agent in Docker, and in the mission stack LIO, the behavior tree and SAM3 inference.' },
  { id: 'battery', label: 'Battery', cad: 'Bateria', files: ['battery'], color: 0x2b2c30, rough: .7, metal: .1, mass: .190, dir: [0, 0, .11], desc: 'iFlight Fullsend Li-ion, 6S, 4000 mAh (paper bill of materials).' },
  { id: 'camera', label: 'Camera module', cad: 'IntelRealsense_D435_Multibody', files: ['realsense'], color: 0x4d4d52, rough: .5, metal: .3, mass: .072, dir: [.07, 0, .03], desc: 'Camera module in the nose, from the CAD assembly.' },
  { id: 'electronics', label: 'Flight controller & ESC', cad: 'NxtPX4v2, Tekko32 F4 4in1 Mini 45A, XT60E-M', files: ['electronics'], color: 0x1b5e3a, rough: .5, metal: .2, mass: .080, dir: [0, 0, -.045], desc: 'Pixhawk 6C Mini flight controller and a 45 A 4-in-1 ESC (Hobbywing XRotor in the paper), with the XT60 power connector.' },
  { id: 'lidar', label: 'Livox Mid-360', cad: 'lidar_link', files: [], color: 0x141414, rough: .4, metal: .4, mass: .265, dir: [0, 0, .13], desc: 'Added by the mission stack; the paper lists a 3D LiDAR as a supported extension, not part of its baseline. Mounted at (0.040, 0, 0.095) m, pitched 30° and yawed 180°; native vertical field of view −7° to 52°.' },
];

const ROTORS = [
  { p: [.0909, -.07, -.0163], s: 1 },
  { p: [-.0841, .07, -.0163], s: 1 },
  { p: [.0909, .07, -.0163], s: -1 },
  { p: [-.0841, -.07, -.0163], s: -1 },
];

const SENSORS = {
  front: { label: 'Front camera', p: [.177, 0, -.0295], rpy: [0, 0, 0], h: .9484, aspect: 640 / 480, len: .32, color: 0x3a7bd5 },
  down: { label: 'Down camera', p: [.00712, 0, -.0375], rpy: [Math.PI, 1.4842279959, 0], h: 1.1452, aspect: 1640 / 1232, len: .28, color: 0x1f9d6b },
  thermal: { label: 'Thermal array', p: [.01339, .00843, -.0375], rpy: [Math.PI, 1.4842279959, -Math.PI / 2], h: 55 * Math.PI / 180, v: 35 * Math.PI / 180, len: .24, color: 0xf08c00 },
  cone: { label: 'Cone release', p: [-.184782, 0, -.0346], rpy: [0, 0, 0], color: 0xe5322d },
};
const LIDAR = { p: [.04, 0, .095], rpy: [0, -Math.PI / 6, Math.PI] };

const euler = (rpy) => new THREE.Euler(rpy[0], rpy[1], rpy[2], 'ZYX');
const hex = (c) => '#' + c.toString(16).padStart(6, '0');

export async function initViewer(root) {
  const el = root.querySelector('#viewer');
  const loading = root.querySelector('#viewer-loading');
  const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFSoftShadowMap;
  el.prepend(renderer.domElement);

  const scene = new THREE.Scene();
  const camera = new THREE.PerspectiveCamera(32, 1, .01, 10);
  camera.up.set(0, 0, 1);
  camera.position.set(-.55, -.62, .38);
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  controls.target.set(0, 0, .02);
  controls.minDistance = .25;
  controls.maxDistance = 1.6;
  controls.autoRotate = true;
  controls.autoRotateSpeed = 1.1;

  scene.add(new THREE.HemisphereLight(0xffffff, 0x8890a0, 1.1));
  const key = new THREE.DirectionalLight(0xffffff, 2.4);
  key.position.set(.6, -.5, 1);
  key.castShadow = true;
  key.shadow.mapSize.set(1024, 1024);
  Object.assign(key.shadow.camera, { left: -.4, right: .4, top: .4, bottom: -.4, near: .1, far: 3 });
  scene.add(key);
  const rim = new THREE.DirectionalLight(0xffd9d6, 1.1);
  rim.position.set(-.8, .6, .4);
  scene.add(rim);

  const floor = new THREE.Mesh(new THREE.CircleGeometry(.55, 64), new THREE.ShadowMaterial({ opacity: .18 }));
  floor.position.z = -.12;
  floor.receiveShadow = true;
  scene.add(floor);

  const root3 = new THREE.Group();
  scene.add(root3);

  const groups = {};
  for (const part of PARTS) {
    const g = new THREE.Group();
    g.userData = { base: new THREE.Vector3(), dir: new THREE.Vector3(...part.dir) };
    root3.add(g);
    groups[part.id] = g;
    part.mat = new THREE.MeshStandardMaterial({ color: part.color, roughness: part.rough, metalness: part.metal, emissive: 0x000000 });
  }

  const loader = new STLLoader();
  const load = (name) => new Promise((res, rej) => loader.load(MESH + name + '.stl', res, undefined, rej));
  const spinners = [];

  await Promise.all([
    ...PARTS.filter((p) => p.files.length).map(async (p) => {
      for (const f of p.files) {
        const geo = await load(f);
        const m = new THREE.Mesh(geo, p.mat);
        m.castShadow = true;
        groups[p.id].add(m);
      }
    }),
    ...ROTORS.map(async (r, i) => {
      const geo = await load('prop_' + i);
      const pivot = new THREE.Group();
      pivot.position.set(...r.p);
      const m = new THREE.Mesh(geo, PARTS.find((p) => p.id === 'props').mat);
      m.castShadow = true;
      pivot.add(m);
      groups.props.add(pivot);
      spinners.push({ pivot, s: r.s });
    }),
  ]);

  const lidarGroup = new THREE.Group();
  lidarGroup.position.set(...LIDAR.p);
  lidarGroup.rotation.copy(euler(LIDAR.rpy));
  const cyl = new THREE.Mesh(new THREE.CylinderGeometry(.0325, .0325, .06, 40), PARTS.find((p) => p.id === 'lidar').mat);
  cyl.rotation.x = Math.PI / 2;
  cyl.position.z = -.017;
  cyl.castShadow = true;
  lidarGroup.add(cyl);
  groups.lidar.add(lidarGroup);

  const overlay = new THREE.Group();
  overlay.visible = false;
  root3.add(overlay);
  const fovs = {};

  const R = .3;
  const shell = new THREE.Mesh(
    new THREE.SphereGeometry(R, 64, 12, 0, Math.PI * 2, 38 * Math.PI / 180, 59 * Math.PI / 180).rotateX(Math.PI / 2),
    new THREE.MeshBasicMaterial({ color: 0x6b7280, transparent: true, opacity: .1, side: THREE.DoubleSide, depthWrite: false }),
  );
  const ringMat = new THREE.LineBasicMaterial({ color: 0x4b5563, transparent: true, opacity: .45 });
  const ring = (deg) => {
    const e = deg * Math.PI / 180, pts = [];
    for (let i = 0; i < 72; i++) { const a = i / 72 * Math.PI * 2; pts.push(new THREE.Vector3(R * Math.cos(e) * Math.cos(a), R * Math.cos(e) * Math.sin(a), R * Math.sin(e))); }
    return new THREE.LineLoop(new THREE.BufferGeometry().setFromPoints(pts), ringMat);
  };
  const lidarFov = new THREE.Group();
  lidarFov.position.set(...LIDAR.p);
  lidarFov.rotation.copy(euler(LIDAR.rpy));
  lidarFov.add(shell, ring(-7), ring(52));
  overlay.add(lidarFov);
  fovs.lidar = { mats: [shell.material, ringMat], base: [.1, .45] };

  for (const [id, s] of Object.entries(SENSORS)) {
    const g = new THREE.Group();
    g.position.set(...s.p);
    g.rotation.copy(euler(s.rpy));
    const dot = new THREE.Mesh(new THREE.SphereGeometry(.007, 16, 12), new THREE.MeshBasicMaterial({ color: s.color }));
    g.add(dot);
    if (s.h) {
      const w = Math.tan(s.h / 2) * s.len;
      const hgt = s.v ? Math.tan(s.v / 2) * s.len : w / s.aspect;
      const c = [[s.len, w, hgt], [s.len, -w, hgt], [s.len, -w, -hgt], [s.len, w, -hgt]];
      const pos = [];
      const tri = [[0, 1], [1, 2], [2, 3], [3, 0]];
      const a = [0, 0, 0];
      for (const [i, j] of tri) pos.push(...a, ...c[i], ...c[j]);
      const geo = new THREE.BufferGeometry().setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
      const mat = new THREE.MeshBasicMaterial({ color: s.color, transparent: true, opacity: .14, side: THREE.DoubleSide, depthWrite: false });
      const edge = new THREE.LineSegments(new THREE.EdgesGeometry(geo), new THREE.LineBasicMaterial({ color: s.color, transparent: true, opacity: .5 }));
      g.add(new THREE.Mesh(geo, mat), edge);
      fovs[id] = { mats: [mat, edge.material], base: [.14, .5] };
    } else {
      const arrow = new THREE.ArrowHelper(new THREE.Vector3(0, 0, -1), new THREE.Vector3(), .09, s.color, .02, .012);
      g.add(arrow);
      fovs[id] = { mats: [], base: [] };
    }
    overlay.add(g);
  }

  const axes = new THREE.Group();
  axes.visible = false;
  const mkAxes = (p, rpy, size) => {
    const a = new THREE.AxesHelper(size);
    a.position.set(...p);
    a.rotation.copy(euler(rpy));
    axes.add(a);
  };
  mkAxes([0, 0, 0], [0, 0, 0], .1);
  mkAxes(LIDAR.p, LIDAR.rpy, .06);
  for (const s of [SENSORS.front, SENSORS.down, SENSORS.thermal]) mkAxes(s.p, s.rpy, .05);
  root3.add(axes);

  const state = { explode: 0, selected: null, tween: null };
  const allMats = PARTS.map((p) => p.mat);

  function resize() {
    const w = el.clientWidth, h = el.clientHeight;
    renderer.setSize(w, h, false);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
  }
  new ResizeObserver(resize).observe(el);
  resize();
  loading.classList.add('off');

  const ui = {
    explode: root.querySelector('#v-explode'),
    spin: root.querySelector('#v-spin'),
    rotate: root.querySelector('#v-rotate'),
    sensors: root.querySelector('#v-sensors'),
    axes: root.querySelector('#v-axes'),
    chips: root.querySelector('#v-chips'),
    info: root.querySelector('#v-info'),
    mass: root.querySelector('#v-mass'),
  };

  ui.explode.addEventListener('input', () => { state.explode = ui.explode.value / 100; });
  ui.rotate.addEventListener('change', () => { controls.autoRotate = ui.rotate.checked; });
  ui.sensors.addEventListener('change', () => { overlay.visible = ui.sensors.checked; });
  ui.axes.addEventListener('change', () => { axes.visible = ui.axes.checked; });
  renderer.domElement.addEventListener('pointerdown', () => { ui.rotate.checked = false; controls.autoRotate = false; });

  const total = PARTS.reduce((s, p) => s + p.mass, 0);
  const maxMass = Math.max(...PARTS.map((p) => p.mass));
  ui.mass.innerHTML = PARTS.slice().sort((a, b) => b.mass - a.mass).map((p) =>
    `<div style="display:flex;justify-content:space-between;font-size:12.5px"><span>${p.label}</span><b>${(p.mass * 1000).toFixed(p.mass < .02 ? 1 : 0)} g</b></div><div class="massbar"><i style="width:${(p.mass / maxMass * 100).toFixed(1)}%"></i></div>`).join('')
    + `<div style="display:flex;justify-content:space-between;font-size:13px;margin-top:12px;border-top:1px solid var(--line);padding-top:8px"><span>Total</span><b>≈ ${total.toFixed(2)} kg</b></div>`;

  ui.chips.innerHTML = PARTS.map((p) => `<button class="chip" data-id="${p.id}"><i style="background:${hex(p.id === 'frame' || p.id === 'guard' ? 0x2b2c30 : p.color)}"></i>${p.label}</button>`).join('');

  function renderInfo(p) {
    if (!p) {
      ui.info.innerHTML = '<h4>Select a part</h4><p style="font-size:13px;margin:0">Pick a chip above or a row in the hardware tables to highlight a part, read its CAD name and estimated mass, and hide it to look inside.</p>';
      return;
    }
    const hidden = !groups[p.id].visible;
    ui.info.innerHTML = `<h4>${p.label}</h4><p style="font-size:13px;margin:0 0 8px">${p.desc}</p>
      <p style="font-size:12.5px;margin:0"><b>CAD part</b> ${p.cad}<br><b>Mass</b> ${(p.mass * 1000).toFixed(p.mass < .02 ? 1 : 0)} g (estimate)</p>
      <p style="margin:10px 0 0"><button class="btn" id="v-hide">${hidden ? 'Show part' : 'Hide part'}</button></p>`;
    ui.info.querySelector('#v-hide').addEventListener('click', () => {
      groups[p.id].visible = !groups[p.id].visible;
      ui.chips.querySelector(`[data-id="${p.id}"]`).classList.toggle('off', !groups[p.id].visible);
      renderInfo(p);
    });
  }

  function highlight(id) {
    for (const m of allMats) m.emissive.setHex(0x000000);
    for (const [k, f] of Object.entries(fovs)) f.mats.forEach((m, i) => { m.opacity = f.base[i] * (id === k ? 2.4 : 1); });
    const part = PARTS.find((p) => p.id === id);
    if (part) part.mat.emissive.setHex(0x5a0d0b);
  }

  function select(id) {
    state.selected = id;
    ui.chips.querySelectorAll('.chip').forEach((c) => c.classList.toggle('sel', c.dataset.id === id));
    highlight(id);
    renderInfo(PARTS.find((p) => p.id === id) || null);
  }

  function flyTo(target, dist) {
    const from = { t: controls.target.clone(), p: camera.position.clone() };
    const dir = camera.position.clone().sub(controls.target).normalize();
    const to = { t: target.clone(), p: target.clone().add(dir.multiplyScalar(dist)) };
    state.tween = { from, to, t0: performance.now(), dur: 800 };
  }

  const worldCenter = (id) => {
    const g = groups[id];
    const box = new THREE.Box3().setFromObject(g);
    return box.isEmpty() ? new THREE.Vector3() : box.getCenter(new THREE.Vector3());
  };

  function focus(id) {
    if (id in SENSORS) {
      ui.sensors.checked = true;
      overlay.visible = true;
      select(null);
      highlight(id);
      state.selected = id;
      const s = SENSORS[id];
      ui.info.innerHTML = `<h4>${s.label}</h4><p style="font-size:13px;margin:0">Highlighted in the sensor overlay. Pose in <code>base_link</code>: (${s.p.map((v) => v.toFixed(3)).join(', ')}) m.</p>`;
      flyTo(new THREE.Vector3(...s.p), .55);
    } else {
      select(id);
      flyTo(worldCenter(id), id === 'guard' || id === 'frame' ? .75 : .42);
    }
    ui.rotate.checked = false;
    controls.autoRotate = false;
    el.scrollIntoView({ behavior: 'smooth', block: 'center' });
  }

  ui.chips.addEventListener('click', (e) => {
    const c = e.target.closest('.chip');
    if (c) focus(c.dataset.id);
  });
  select(null);

  let visible = true;
  new IntersectionObserver(([e]) => { visible = e.isIntersecting; }, { rootMargin: '120px' }).observe(el);

  const clock = new THREE.Clock();
  const tmp = new THREE.Vector3();
  function frame() {
    requestAnimationFrame(frame);
    if (!visible) return;
    const dt = Math.min(clock.getDelta(), .05);
    if (ui.spin.checked) for (const s of spinners) s.pivot.rotation.z += s.s * dt * 38;
    for (const p of PARTS) groups[p.id].position.copy(tmp.copy(groups[p.id].userData.dir).multiplyScalar(state.explode));
    overlay.position.z = 0;
    if (state.tween) {
      const k = Math.min(1, (performance.now() - state.tween.t0) / state.tween.dur);
      const e = k < .5 ? 2 * k * k : 1 - Math.pow(-2 * k + 2, 2) / 2;
      controls.target.lerpVectors(state.tween.from.t, state.tween.to.t, e);
      camera.position.lerpVectors(state.tween.from.p, state.tween.to.p, e);
      if (k >= 1) state.tween = null;
    }
    controls.update();
    renderer.render(scene, camera);
  }
  frame();

  return {
    focus,
    setView(az, elev = 22, dist = .72) {
      controls.autoRotate = false;
      ui.rotate.checked = false;
      const a = az * Math.PI / 180, e = elev * Math.PI / 180;
      camera.position.set(Math.cos(a) * Math.cos(e) * dist, Math.sin(a) * Math.cos(e) * dist, Math.sin(e) * dist + .02);
      controls.target.set(0, 0, .02);
      controls.update();
    },
    setCapture(on) {
      el.querySelectorAll('.panel,.hint').forEach((n) => { n.style.display = on ? 'none' : ''; });
    },
    setExplode(v) {
      ui.explode.value = v * 100;
      state.explode = v;
    },
  };
}
