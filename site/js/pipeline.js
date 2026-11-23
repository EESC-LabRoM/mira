const NS = 'http://www.w3.org/2000/svg';
const W = 150, H = 50;
const COL = { 1: 100, 2: 285, 3: 500, 4: 690, 5: 888 };

const NODES = {
  livox: { c: 1, y: 95, t: 'Livox Mid-360', s: '/livox/lidar', m: 'phys', d: 'Spinning LiDAR mounted at (0.040, 0, 0.095) m, pitched 30°. Its point cloud feeds FAST-LIO.', topics: ['/livox/lidar (livox_ros_driver2 CustomMsg)'] },
  gz: { c: 1, y: 95, t: 'Gazebo Harmonic', s: 'world · sensors', m: 'sim', d: 'Simulated arena with the MIRA model. Cameras are bridged to ROS 2 with ros_gz_bridge; PX4 SITL runs alongside.', topics: ['/front_camera/image, /down_camera/image', '/world/<name>/dynamic_pose/info (gz transport)'] },
  cams: { c: 1, y: 250, t: 'Cameras', s: 'front · down', m: 'both', d: 'The front UVC camera sees gates and the disc; the down CSI camera sees boxes and dolls. Captured with GStreamer on the vehicle.', topics: ['/front_camera/image, /front_camera/camera_info', '/down_camera/image, /down_camera/rect/image_rect'] },
  thermal: { c: 1, y: 350, t: 'MLX90640', s: '/thermal/image', m: 'phys', d: 'Thermal array on I²C, 55° × 35° field of view, published in °C at a 4 Hz refresh.', topics: ['/thermal/image (32FC1, °C)', '/thermal/image_viz'] },
  fastlio: { c: 2, y: 95, t: 'FAST-LIO', s: '/lio/odometry', m: 'phys', d: 'LiDAR-inertial odometry. The IMU is the Pixhawk\'s by default; the Livox IMU can be selected instead.', topics: ['in: /livox/lidar, /lio/pixhawk_imu', 'out: /lio/odometry'] },
  gzmocap: { c: 2, y: 95, t: 'gz_mocap_bridge', s: 'Gazebo pose → PX4', m: 'sim', d: 'Streams the Gazebo model pose to PX4 as external vision, with the base_link offset applied.', topics: ['out: /fmu/in/vehicle_visual_odometry'] },
  imuad: { c: 2, y: 180, t: 'Pixhawk IMU adapter', s: '/lio/pixhawk_imu', m: 'phys', d: 'px4_imu_adapter repackages the Pixhawk IMU for FAST-LIO using sensor_combined and the IMU status topics.', topics: ['in: /fmu/out/sensor_combined', 'out: /lio/pixhawk_imu'] },
  sam3: { c: 2, y: 250, t: 'SAM3 detectors', s: 'disc · dolls · gates', m: 'both', d: 'Text-prompted segmentation and YOLO-pose gate detection. The behavior tree starts and stops each detector on demand.', topics: ['/sam3/target_disc (PoseStamped)', '/dolls/detection (DollCount)', '/gate_pose (GatePose)', 'services: /disc_detector/{ready,start,stop}'] },
  hotspot: { c: 2, y: 350, t: 'Hot-spot detector', s: '/hotspot/detection', m: 'both', sub: { sim: 'RGB only in SITL' }, d: 'Finds crates in the down camera and, on the vehicle, scores them against the thermal array.', topics: ['out: /hotspot/detection (HotSpot), /hotspot/boxes', 'services: /hotspot_detector/{ready,start,stop,shutdown}'] },
  payload: { c: 2, y: 455, t: 'Payload nodes', s: 'servo · LEDs', m: 'both', d: 'Cone-release servo on the Jetson GPIO and a WS2812 LED strip. Mock backends are used in simulation.', topics: ['/payload/drop_cone', '/payload/leds_on, /payload/leds_off', '/payload/blink_hotspot_led'] },
  traj: { c: 3, y: 190, t: 'traj_gen_node', s: '100 Hz', m: 'both', d: 'Generates time-parameterised trajectories for each named maneuver and publishes the reference.', topics: ['action: /traj_gen/run_maneuver', 'in: /odometry, /waypoint_offset', 'out: /drone_0_planning/pos_cmd'] },
  bt: { c: 3, y: 290, t: 'bt_node', s: 'py_trees · 10 Hz', m: 'both', d: 'The mission behavior tree. Safety branch first, then the flight plan, then idle.', topics: ['services: ~/set_running, ~/abort', 'in: /odometry, /battery_status', 'calls: traj_gen, flight manager, detectors, payload'] },
  fm: { c: 3, y: 390, t: 'px4_flight_manager', s: '50 Hz', m: 'both', d: 'Arms, takes off and lands through PX4 vehicle commands and keeps the offboard stream alive.', topics: ['services: /px4_flight_manager/{arm_takeoff,land,hold_stream,release_stream}', 'out: /fmu/in/offboard_control_mode, /fmu/in/vehicle_command'] },
  bridge: { c: 4, y: 95, t: 'lio_px4_bridge', s: '→ vehicle_visual_odometry', m: 'phys', d: 'Converts nav_msgs/Odometry into the PX4 VehicleOdometry message that EKF2 fuses as external vision.', topics: ['in: /lio/odometry', 'out: /fmu/in/vehicle_visual_odometry'] },
  posbridge: { c: 4, y: 190, t: 'pos_cmd_to_raptor', s: '→ trajectory_setpoint', m: 'both', d: 'Turns the PositionCommand into a PX4 TrajectorySetpoint in NED and forwards it only while PX4 is in offboard mode.', topics: ['in: /drone_0_planning/pos_cmd', 'out: /fmu/in/trajectory_setpoint'] },
  odomconv: { c: 4, y: 290, t: 'odometry_converter', s: '/odometry', m: 'sim', d: 'Reads PX4\'s estimate and publishes nav_msgs/Odometry plus the odom → base_link transform.', topics: ['in: /fmu/out/vehicle_odometry', 'out: /odometry'] },
  ekf2: { c: 5, y: 95, t: 'EKF2', s: 'external vision', m: 'both', d: 'PX4 state estimator, aided by the external-vision odometry.', topics: ['/fmu/in/vehicle_visual_odometry'] },
  raptor: { c: 5, y: 190, t: 'RAPTOR policy', s: 'RL-tools · GRU', m: 'both', d: 'The recurrent policy replaces PX4\'s cascaded controllers when engaged and writes motor commands directly.', topics: ['in: position, attitude, velocities, trajectory_setpoint_raptor', 'out: actuator_motors_rl_tools'] },
  motors: { c: 5, y: 290, t: 'Motors & ESC', s: '4 rotors', m: 'both', sub: { sim: 'Gazebo rotor model' }, d: 'Four rotors driven through the 4-in-1 ESC; simulated with the PX4 motor model in Gazebo.', topics: ['actuator_motors_rl_tools'] },
  commander: { c: 5, y: 390, t: 'Commander', s: 'arm · mode · land', m: 'both', d: 'Handles the arming, offboard-mode and landing commands sent by the flight manager.', topics: ['/fmu/in/vehicle_command', '/fmu/in/offboard_control_mode', '/fmu/out/vehicle_status'] },
};

const EDGES = [
  ['livox', 'fastlio', 'phys', '/livox/lidar'],
  ['imuad', 'fastlio', 'phys', '/lio/pixhawk_imu'],
  ['fastlio', 'bridge', 'phys', '/lio/odometry'],
  ['bridge', 'ekf2', 'phys', '/fmu/in/vehicle_visual_odometry'],
  ['fastlio', 'bt', 'phys', '/lio/odometry'],
  ['gz', 'gzmocap', 'sim', 'gz pose'],
  ['gzmocap', 'ekf2', 'sim', '/fmu/in/vehicle_visual_odometry'],
  ['gz', 'cams', 'sim', 'ros_gz_bridge'],
  ['ekf2', 'odomconv', 'sim', '/fmu/out/vehicle_odometry'],
  ['odomconv', 'bt', 'sim', '/odometry'],
  ['cams', 'sam3', 'both', 'images'],
  ['cams', 'hotspot', 'both', 'down camera'],
  ['thermal', 'hotspot', 'phys', '/thermal/image'],
  ['sam3', 'bt', 'both', 'detections'],
  ['hotspot', 'bt', 'both', '/hotspot/detection'],
  ['bt', 'traj', 'both', 'maneuver'],
  ['bt', 'fm', 'both', 'services'],
  ['bt', 'payload', 'both', 'services'],
  ['traj', 'posbridge', 'both', '/drone_0_planning/pos_cmd'],
  ['posbridge', 'raptor', 'both', '/fmu/in/trajectory_setpoint'],
  ['fm', 'commander', 'both', '/fmu/in/vehicle_command'],
  ['raptor', 'motors', 'both', 'motor commands'],
];

const el = (name, attrs = {}, parent) => {
  const n = document.createElementNS(NS, name);
  for (const [k, v] of Object.entries(attrs)) n.setAttribute(k, v);
  if (parent) parent.appendChild(n);
  return n;
};

export function initPipeline(root) {
  const svg = root.querySelector('#pipe');
  const info = root.querySelector('#pipe-info');
  const topics = root.querySelector('#pipe-topics');
  const tabs = root.querySelector('#pipe-mode');
  const reduce = matchMedia('(prefers-reduced-motion: reduce)').matches;
  let mode = 'phys';
  let selected = null;
  let packets = [];

  const box = (k) => ({ x: COL[NODES[k].c] - W / 2, y: NODES[k].y - H / 2 });
  const on = (m) => m === 'both' || m === mode;

  function edgePath(a, b) {
    const A = NODES[a], B = NODES[b];
    const ax = COL[A.c], bx = COL[B.c];
    if (Math.abs(ax - bx) < 20) {
      const down = B.y > A.y;
      return `M${ax},${A.y + (down ? H / 2 : -H / 2)} L${bx},${B.y + (down ? -H / 2 : H / 2)}`;
    }
    const right = bx > ax;
    const sx = ax + (right ? W / 2 : -W / 2), tx = bx + (right ? -W / 2 : W / 2);
    const mx = (sx + tx) / 2;
    return `M${sx},${A.y} C${mx},${A.y} ${mx},${B.y} ${tx},${B.y}`;
  }

  function draw() {
    svg.innerHTML = '';
    packets = [];
    const defs = el('defs', {}, svg);
    const grad = el('linearGradient', { id: 'px4g', x1: 0, y1: 0, x2: 0, y2: 1 }, defs);
    el('stop', { offset: 0, 'stop-color': '#fdeceb' }, grad);
    el('stop', { offset: 1, 'stop-color': '#fff6f5' }, grad);

    const cont = el('g', {}, svg);
    el('rect', { x: 792, y: 38, width: 195, height: 440, rx: 16, fill: 'url(#px4g)', stroke: '#f3c4c1' }, cont);
    el('text', { x: 889, y: 62, 'text-anchor': 'middle', class: 'lane-label', style: 'fill:#e5322d' }, cont).textContent = mode === 'phys' ? 'PX4 · Pixhawk' : 'PX4 SITL';
    el('line', { x1: 779, y1: 38, x2: 779, y2: 478, stroke: '#9aa0ad', 'stroke-dasharray': '4 5', 'stroke-width': 1.4 }, cont);
    const xt = el('text', { x: 0, y: 0, transform: 'translate(772 258) rotate(-90)', 'text-anchor': 'middle', class: 'lane-label', style: 'font-size:9.5px' }, cont);
    xt.textContent = 'Micro XRCE-DDS Agent';

    const heads = [[100, 'Sensing'], [285, 'Estimation & perception'], [500, 'Mission'], [690, 'Bridges']];
    for (const [x, label] of heads) el('text', { x, y: 62, 'text-anchor': 'middle', class: 'lane-label' }, svg).textContent = label;

    const edgeEls = [];
    for (const [a, b, m, label] of EDGES) {
      if (!on(m) || !on(NODES[a].m) || !on(NODES[b].m)) continue;
      const p = el('path', { d: edgePath(a, b), class: 'edge' }, svg);
      p.dataset.a = a; p.dataset.b = b;
      el('title', {}, p).textContent = label;
      edgeEls.push(p);
      if (!reduce) {
        const len = p.getTotalLength();
        for (let i = 0; i < 2; i++) {
          const d = el('circle', { r: 3.2, class: 'dot' }, svg);
          packets.push({ d, p, len, off: i * .5 + (a.length % 5) * .07 });
        }
      }
    }

    for (const [k, n] of Object.entries(NODES)) {
      if (!on(n.m)) continue;
      const { x, y } = box(k);
      const g = el('g', { class: 'node' + (selected === k ? ' sel' : ''), tabindex: 0, role: 'button', 'aria-label': n.t }, svg);
      el('rect', { x, y, width: W, height: H, rx: 10 }, g);
      el('text', { x: x + W / 2, y: y + 21, 'text-anchor': 'middle', class: 't' }, g).textContent = n.t;
      el('text', { x: x + W / 2, y: y + 37, 'text-anchor': 'middle', class: 's' }, g).textContent = (n.sub && n.sub[mode]) || n.s;
      const pick = () => select(k);
      g.addEventListener('click', pick);
      g.addEventListener('keydown', (e) => { if (e.key === 'Enter' || e.key === ' ') { e.preventDefault(); pick(); } });
    }
    edgeEls.forEach((p) => p.classList.toggle('hot', !!selected && (p.dataset.a === selected || p.dataset.b === selected)));
  }

  function select(k) {
    selected = k;
    const n = NODES[k];
    info.innerHTML = `<h4>${n.t}</h4><p style="font-size:13.5px;margin:0">${n.d}</p>`;
    topics.innerHTML = n.topics.map((t) => `<li><code>${t}</code></li>`).join('');
    draw();
  }

  tabs.addEventListener('click', (e) => {
    const b = e.target.closest('button');
    if (!b) return;
    tabs.querySelectorAll('button').forEach((x) => x.classList.toggle('on', x === b));
    mode = b.dataset.m;
    if (selected && !on(NODES[selected].m)) selected = null;
    if (!selected) {
      info.innerHTML = '<h4>Select a block</h4><p style="font-size:13.5px;margin:0">Click any block in the diagram to see what it does and which topics, services and actions it uses.</p>';
      topics.innerHTML = '';
    } else select(selected);
    draw();
  });

  let visible = false;
  new IntersectionObserver(([e]) => { visible = e.isIntersecting; }, { rootMargin: '100px' }).observe(svg);
  const SPEED = 110;
  let last = performance.now();
  function tick(now) {
    requestAnimationFrame(tick);
    const dt = (now - last) / 1000;
    last = now;
    if (!visible) return;
    for (const k of packets) {
      k.off = (k.off + dt * SPEED / k.len) % 1;
      const pt = k.p.getPointAtLength(k.off * k.len);
      k.d.setAttribute('cx', pt.x);
      k.d.setAttribute('cy', pt.y);
    }
  }
  info.innerHTML = '<h4>Select a block</h4><p style="font-size:13.5px;margin:0">Click any block in the diagram to see what it does and which topics, services and actions it uses.</p>';
  draw();
  requestAnimationFrame(tick);
}
