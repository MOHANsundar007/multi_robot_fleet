/* multi_robot_fleet web dashboard - talks to ROS through rosbridge (roslibjs). */
'use strict';

const STATES = ['IDLE', 'TO_PICKUP', 'TO_DROP', 'CHARGING', 'ERROR', 'LOADING', 'UNLOADING',
  'TO_CHARGER'];
const TASK_STATUS = ['pending', 'assigned', 'in_progress', 'completed', 'failed', 'cancelled'];
const COLORS = ['#f27319', '#268cf2', '#33bf4c', '#d933bf', '#f2d919', '#4de6e6'];

const state = { ros: null, map: null, layout: null, fleet: null, tasks: [], robotIndex: {},
  simNow: 0, mapImage: null };
const $ = (id) => document.getElementById(id);

function colorFor(robotId) {
  if (!(robotId in state.robotIndex)) {
    const n = parseInt(robotId.replace(/\D/g, ''), 10);
    state.robotIndex[robotId] = Number.isNaN(n) ? Object.keys(state.robotIndex).length : n - 1;
  }
  return COLORS[state.robotIndex[robotId] % COLORS.length];
}

function yawOf(q) {
  return Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
}

/* ------------------------------------------------------------------ ROS link */
function connect(url) {
  const ros = new ROSLIB.Ros({ url });
  state.ros = ros;
  ros.on('connection', () => { setConn(true); subscribe(ros); });
  ros.on('close', () => { setConn(false); setTimeout(() => connect(url), 3000); });
  ros.on('error', () => setConn(false));
}

function setConn(ok) {
  const el = $('conn');
  el.textContent = ok ? 'connected' : 'disconnected';
  el.className = 'conn ' + (ok ? 'on' : 'off');
}

function subscribe(ros) {
  new ROSLIB.Topic({ ros, name: '/fleet/status', messageType: 'fleet_interfaces/msg/FleetStatus',
    throttle_rate: 250 }).subscribe(onFleetStatus);
  new ROSLIB.Topic({ ros, name: '/fleet/tasks', messageType: 'fleet_interfaces/msg/TaskList',
    throttle_rate: 500 }).subscribe((msg) => { state.tasks = msg.tasks; renderTasks(); });
}

function callService(name, type, request) {
  return new Promise((resolve, reject) => {
    if (!state.ros) { reject(new Error('not connected')); return; }
    const srv = new ROSLIB.Service({ ros: state.ros, name, serviceType: type });
    srv.callService(new ROSLIB.ServiceRequest(request), resolve, reject);
  });
}

/* --------------------------------------------------------------- rendering */
function onFleetStatus(msg) {
  state.fleet = msg;
  state.simNow = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9;
  $('k-pending').textContent = msg.tasks_pending;
  $('k-active').textContent = msg.tasks_active;
  $('k-done').textContent = msg.tasks_completed;
  $('k-failed').textContent = msg.tasks_failed;
  $('k-conflicts').textContent = msg.conflicts;
  if (document.activeElement !== $('strategy')) $('strategy').value = msg.strategy;
  renderRobots();
  drawMap();
}

function batteryColor(level) {
  if (level < 20) return 'var(--bad)';
  if (level < 50) return 'var(--warn)';
  return 'var(--ok)';
}

function renderRobots() {
  const robots = state.fleet ? state.fleet.robots : [];
  const root = $('robots');
  if (!robots.length) return;
  root.innerHTML = '';
  for (const r of robots) {
    const st = STATES[r.state] || String(r.state);
    const card = document.createElement('div');
    card.className = 'robot';
    card.style.setProperty('--c', colorFor(r.robot_id));
    const bat = Math.max(0, Math.min(100, r.battery));
    card.innerHTML = `
      <div class="row">
        <span class="name">${r.robot_id}</span>
        <span>${r.on_hold ? '<span class="badge hold">HOLD</span> ' : ''}
          <span class="badge ${st}">${st}</span></span>
      </div>
      <div class="battery"><div style="width:${bat}%;background:${batteryColor(bat)}"></div></div>
      <div class="row meta">
        <span>battery ${bat.toFixed(0)}% &middot; ${r.distance_traveled.toFixed(1)} m
          ${r.localized ? '' : '&middot; <b>not localized</b>'}</span>
        <span>${r.current_task || '&mdash;'}</span>
      </div>
      <div class="row" style="margin-top:6px;justify-content:flex-end"></div>`;
    const btn = document.createElement('button');
    const failed = st === 'ERROR';
    btn.className = failed ? 'ghost' : 'danger';
    btn.textContent = failed ? 'recover' : 'inject failure';
    btn.onclick = () => callService(`/${r.robot_id}/simulate_failure`, 'std_srvs/srv/SetBool',
      { data: !failed }).catch((e) => alert(e));
    card.lastElementChild.appendChild(btn);
    root.appendChild(card);
  }
}

function renderTasks() {
  const body = $('tasks');
  body.innerHTML = '';
  for (const t of state.tasks) {
    const status = TASK_STATUS[t.status] || String(t.status);
    const created = t.created_at.sec + t.created_at.nanosec * 1e-9;
    const age = state.simNow ? Math.max(0, state.simNow - created) : 0;
    const open = t.status <= 2;
    const tr = document.createElement('tr');
    tr.innerHTML = `<td>${t.id}</td><td>${t.pickup_station} &rarr; ${t.drop_station}</td>
      <td>${t.priority}</td><td class="status-${status}">${status}</td>
      <td>${t.assigned_robot || '&mdash;'}</td><td>${open ? age.toFixed(0) + ' s' : ''}</td>
      <td>${t.retries}</td><td></td>`;
    if (open) {
      const b = document.createElement('button');
      b.className = 'ghost';
      b.textContent = 'cancel';
      b.onclick = () => callService('/fleet/cancel_task', 'fleet_interfaces/srv/CancelTask',
        { task_id: t.id }).catch((e) => alert(e));
      tr.lastElementChild.appendChild(b);
    }
    body.appendChild(tr);
  }
}

/* ------------------------------------------------------------------ 2D map */
function buildMapImage() {
  const m = state.map;
  const css = getComputedStyle(document.documentElement);
  const parse = (name) => {
    const c = document.createElement('canvas').getContext('2d');
    c.fillStyle = css.getPropertyValue(name).trim();
    c.fillRect(0, 0, 1, 1);
    return c.getImageData(0, 0, 1, 1).data;
  };
  const free = parse('--map-free'); const occ = parse('--map-occ'); const unk = parse('--map-unk');
  const raw = atob(m.pixels);
  const off = document.createElement('canvas');
  off.width = m.width; off.height = m.height;
  const ctx = off.getContext('2d');
  const img = ctx.createImageData(m.width, m.height);
  for (let i = 0; i < raw.length; i++) {
    const v = raw.charCodeAt(i);
    const c = v > 250 ? free : (v < 50 ? occ : unk);
    img.data.set([c[0], c[1], c[2], 255], i * 4);
  }
  ctx.putImageData(img, 0, 0);
  state.mapImage = off;
}

function drawMap() {
  const canvas = $('map');
  const m = state.map;
  if (!m || !state.mapImage) return;
  const dpr = window.devicePixelRatio || 1;
  const w = canvas.clientWidth; const h = canvas.clientHeight;
  if (canvas.width !== Math.round(w * dpr)) { canvas.width = Math.round(w * dpr); canvas.height = Math.round(h * dpr); }
  const ctx = canvas.getContext('2d');
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, w, h);
  const worldW = m.width * m.resolution; const worldH = m.height * m.resolution;
  const s = Math.min(w / worldW, h / worldH);
  const ox = (w - worldW * s) / 2; const oy = (h - worldH * s) / 2;
  const X = (x) => ox + (x - m.origin[0]) * s;
  const Y = (y) => oy + (worldH - (y - m.origin[1])) * s;
  ctx.imageSmoothingEnabled = false;
  ctx.drawImage(state.mapImage, ox, oy, worldW * s, worldH * s);

  const L = state.layout;
  const reserved = new Set();
  if (state.fleet) {
    for (const r of state.fleet.robots) {
      for (const z of L.zones) {
        const p = r.pose.pose.position;
        if (p.x >= z.xmin && p.x <= z.xmax && p.y >= z.ymin && p.y <= z.ymax) reserved.add(z.name);
      }
    }
  }
  for (const z of L.zones) {
    ctx.fillStyle = reserved.has(z.name) ? 'rgba(214,69,69,.35)' : 'rgba(130,130,130,.22)';
    ctx.fillRect(X(z.xmin), Y(z.ymax), (z.xmax - z.xmin) * s, (z.ymax - z.ymin) * s);
  }
  const station = (st, color) => {
    ctx.fillStyle = color;
    ctx.fillRect(X(st.x) - 0.3 * s, Y(st.y) - 0.3 * s, 0.6 * s, 0.6 * s);
    ctx.fillStyle = '#fff';
    ctx.font = `600 ${Math.max(9, 0.32 * s)}px system-ui`;
    ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
    ctx.fillText(st.name, X(st.x), Y(st.y));
  };
  L.stations.pickup.forEach((st) => station(st, '#22b14c'));
  L.stations.drop.forEach((st) => station(st, '#2f6fe4'));
  L.stations.charging.forEach((st) => station(st, '#d4a900'));

  const robots = state.fleet ? state.fleet.robots : [];
  const byId = Object.fromEntries(robots.map((r) => [r.robot_id, r]));
  for (const t of state.tasks) {
    if (t.status > 2) continue;
    const pk = t.pickup_pose.pose.position; const dp = t.drop_pose.pose.position;
    const r = byId[t.assigned_robot];
    ctx.setLineDash([6, 4]);
    ctx.lineWidth = 2;
    ctx.strokeStyle = r ? colorFor(r.robot_id) : 'rgba(120,120,120,.8)';
    ctx.beginPath();
    if (r) {
      const p = r.pose.pose.position;
      ctx.moveTo(X(p.x), Y(p.y));
      if (STATES[r.state] === 'TO_DROP' || STATES[r.state] === 'UNLOADING') ctx.lineTo(X(dp.x), Y(dp.y));
      else { ctx.lineTo(X(pk.x), Y(pk.y)); ctx.lineTo(X(dp.x), Y(dp.y)); }
    } else { ctx.moveTo(X(pk.x), Y(pk.y)); ctx.lineTo(X(dp.x), Y(dp.y)); }
    ctx.stroke();
    ctx.setLineDash([]);
  }
  for (const r of robots) {
    if (!r.localized) continue;
    const p = r.pose.pose.position; const yaw = yawOf(r.pose.pose.orientation);
    const rad = Math.max(6, 0.25 * s);
    ctx.fillStyle = colorFor(r.robot_id);
    ctx.strokeStyle = r.on_hold || STATES[r.state] === 'ERROR' ? '#d64545' : '#fff';
    ctx.lineWidth = 2.5;
    ctx.beginPath(); ctx.arc(X(p.x), Y(p.y), rad, 0, 2 * Math.PI); ctx.fill(); ctx.stroke();
    ctx.strokeStyle = '#fff'; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.moveTo(X(p.x), Y(p.y));
    ctx.lineTo(X(p.x) + Math.cos(yaw) * rad, Y(p.y) - Math.sin(yaw) * rad); ctx.stroke();
    ctx.fillStyle = getComputedStyle(document.body).color;
    ctx.font = `600 ${Math.max(10, 0.35 * s)}px system-ui`;
    ctx.textAlign = 'center'; ctx.textBaseline = 'bottom';
    ctx.fillText(`${r.robot_id} ${r.battery.toFixed(0)}%`, X(p.x), Y(p.y) - rad - 2);
  }
}

/* -------------------------------------------------------------------- forms */
function fillForm() {
  const fill = (el, items) => { el.innerHTML = items.map((s) => `<option>${s.name}</option>`).join(''); };
  fill($('f-pickup'), state.layout.stations.pickup);
  fill($('f-drop'), state.layout.stations.drop);
  $('submit').addEventListener('submit', (ev) => {
    ev.preventDefault();
    const req = { pickup_station: $('f-pickup').value, drop_station: $('f-drop').value,
      priority: parseInt($('f-priority').value, 10) };
    $('f-msg').textContent = 'submitting...';
    callService('/fleet/submit_task', 'fleet_interfaces/srv/SubmitTask', req)
      .then((res) => { $('f-msg').textContent = res.accepted ? `${res.task_id} ${res.message}` : res.message; })
      .catch((e) => { $('f-msg').textContent = String(e); });
  });
  $('strategy').addEventListener('change', (ev) => {
    callService('/fleet_manager/set_parameters', 'rcl_interfaces/srv/SetParameters', {
      parameters: [{ name: 'strategy', value: { type: 4, string_value: ev.target.value } }],
    }).catch((e) => alert(e));
  });
}

async function init() {
  const [config, map, layout] = await Promise.all(
    ['config.json', 'map.json', 'layout.json'].map((p) => fetch(p).then((r) => r.json())));
  state.map = map; state.layout = layout;
  buildMapImage();
  fillForm();
  drawMap();
  window.addEventListener('resize', drawMap);
  const url = config.rosbridge_url || `ws://${location.hostname || 'localhost'}:${config.rosbridge_port}`;
  connect(url);
}

init();
