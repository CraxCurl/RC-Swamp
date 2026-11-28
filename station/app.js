const $ = (id) => document.getElementById(id);
const icons = {
  grid: 'M3 3h7v7H3zM14 3h7v7h-7zM3 14h7v7H3zM14 14h7v7h-7z',
  pulse: 'M2 12h5l3-9 4 18 3-9h5',
  list: 'M8 5h13M8 12h13M8 19h13M3 5h.1M3 12h.1M3 19h.1',
  book: 'M12 6Q7 3 2 5v14q5-2 10 1 5-3 10-1V5q-5-2-10 1v14',
  plus: 'M5 12h14M12 5v14',
  x: 'M5 5l14 14M5 19L19 5',
  hub: 'M12 12v9M8 8q-4 4 0 8M16 8q4 4 0 8M5 4q-8 8 0 16M19 4q8 8 0 16M11 12a1 1 0 1 0 2 0a1 1 0 1 0-2 0',
  drone:
    'M6 6l12 12M6 18L18 6' +
    [6, 18]
      .flatMap((x) => [6, 18].map((y) => 'M' + (x - 4) + ' ' + y + 'a4 4 0 1 1 8 0a4 4 0 1 1-8 0'))
      .join(''),
  clock: 'M2 12a10 10 0 1 1 20 0a10 10 0 1 1-20 0M12 6v6l4 2',
  usb: 'M12 19V3m-2 2 2-3 2 3M6 9v4l6 4 6-5V8M5 8h2v2H5zM17 6h2v2h-2zM10 20a2 2 0 1 1 4 0a2 2 0 1 1-4 0',
  arrow: 'M3 12h17m-6-6 6 6-6 6',
  refresh: 'M20 10a8 8 0 1 0-1 7M20 4v6h-6',
  down: 'M5 12l7 7 7-7M12 19V4',
  front: 'M5 12l7-7 7 7M12 5v15',
  download: 'M5 16v5h14v-5M12 3v12m-5-5 5 5 5-5',
  snap: 'M3 7h5l2-3h4l2 3h5v13H3zM8 13a4 4 0 1 0 8 0a4 4 0 1 0-8 0',
  expand: 'M4 9V4h5m6 0h5v5M4 15v5h5m6 0h5v-5',
};
document.querySelectorAll('[data-i]').forEach((i) => {
  i.outerHTML =
    '<svg aria-hidden="true" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.8" stroke-linecap="round" stroke-linejoin="round"><path d="' +
    icons[i.dataset.i] +
    '"/></svg>';
});
function node(tag, text, cls = '') {
  const el = document.createElement(tag);
  el.textContent = text;
  el.className = cls;
  return el;
}
const pad = (n) => String(n).padStart(2, '0');
const nameOf = (id) => 'Drone ' + pad(id);
const start = Date.now(),
  events = [],
  traces = new Map();
let state = { hubs: [], drones: [] },
  tab = 'fleet',
  selected,
  socket,
  toastTimer,
  rosterKey,
  previewKey,
  objectURL,
  lastPacket;
function log(type, text) {
  events.unshift([new Date().toTimeString().slice(0, 8), type, text]);
  if (events.length > 200) events.pop();
  renderLog();
}
function renderLog() {
  $('lines').replaceChildren(
    ...events.slice(0, tab === 'events' ? 200 : 3).map(([time, type, text]) => {
      const line = node('div', '');
      line.append(node('time', time), node('b', type), node('span', text));
      return line;
    }),
  );
}
function fail(msg) {
  clearTimeout(toastTimer);
  $('toast').textContent = msg;
  $('toast').hidden = false;
  toastTimer = setTimeout(() => ($('toast').hidden = true), 5000);
}
async function api(route, body) {
  const response = await fetch(
    '/api/' + route,
    body
      ? { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) }
      : {},
  );
  const result = await response.json();
  if (!response.ok) throw Error(result.error || 'Station unavailable');
  return result;
}
function showTab(next) {
  if (tab === 'fleet' && next !== 'fleet') releasePreview();
  tab = next;
  document
    .querySelectorAll('[data-tab]')
    .forEach((el) => el.classList.toggle('selected', el.dataset.tab === tab));
  document.querySelector('h1').textContent = {
    fleet: 'Fleet overview',
    events: 'Station activity',
    motion: 'Telemetry',
  }[tab];
  renderLog();
  render();
}
document.querySelectorAll('[data-tab]').forEach((el) => (el.onclick = () => showTab(el.dataset.tab)));
$('all').onclick = () => showTab('events');
function update(next) {
  lastPacket = Date.now();
  if (!next.hubs.length && !next.drones.length && !state.hubs.length && !state.drones.length) return;
  for (const h of next.hubs) {
    const old = state.hubs.find((o) => o.port === h.port);
    if (!old || old.ready !== h.ready)
      log(
        'HUB',
        h.port + (h.ready ? ' · Online on channel ' + h.channel : ' · Waiting for coordinator firmware'),
      );
  }
  for (const h of state.hubs)
    if (!next.hubs.some((n) => n.port === h.port)) log('HUB', h.port + ' disconnected');
  for (const d of next.drones) {
    const old = state.drones.find((o) => o.id === d.id);
    if (!old || d.fresh !== old.fresh || d.connected !== old.connected)
      log(
        'LINK',
        nameOf(d.id) +
          (d.connected ? ' connected' : d.fresh ? ' · Waiting for drone Wi-Fi' : ' · Signal lost'),
      );
    if (d.imu?.model !== old?.imu?.model && d.fresh)
      log(
        'IMU',
        nameOf(d.id) + (d.imu ? ' · MPU-' + d.imu.model + ' detected' : ' · Sensor unavailable'),
      );
    if (d.view?.lens !== old?.view?.lens)
      log(
        'VIEW',
        nameOf(d.id) +
          ' · ' +
          ['Preview stopped', 'Front requested', 'Bottom requested'][d.view?.lens || 0],
      );
    if (!d.imu) traces.delete(d.id);
    else if (old?.time !== d.time) {
      const values = traces.get(d.id) || [];
      values.push(d.imu.accel);
      if (values.length > 100) values.shift();
      traces.set(d.id, values);
    }
  }
  state = next;
  render();
}
function clearImage() {
  if (objectURL) URL.revokeObjectURL(objectURL);
  objectURL = null;
  $('preview').hidden = $('label').hidden = true;
  $('preview').removeAttribute('src');
  $('notice').hidden = false;
  $('save').disabled = true;
}
function image(bytes) {
  const key = bytes.slice(0, 3).join('-');
  if (key !== previewKey || tab !== 'fleet') return;
  const old = objectURL;
  objectURL = URL.createObjectURL(new Blob([bytes.subarray(3)], { type: 'image/jpeg' }));
  $('preview').src = objectURL;
  if (old) URL.revokeObjectURL(old);
}
$('preview').onload = () => {
  if (!objectURL) return;
  $('preview').hidden = $('label').hidden = $('save').disabled = false;
  $('notice').hidden = true;
};
$('preview').onerror = () => {
  if (objectURL) {
    clearImage();
    fail('The camera sent an unreadable image.');
  }
};
function camera(d) {
  const v = d?.view;
  const visible = d?.connected && tab === 'fleet';
  $('camera').hidden = !visible;
  const key = visible && v ? [d.id, v.lens, v.token].join('-') : null;
  if (key !== previewKey || (!v?.live && objectURL)) clearImage();
  previewKey = key;
  if (!visible) return;
  document
    .querySelectorAll('[data-lens]')
    .forEach((b) => b.classList.toggle('selected', Number(b.dataset.lens) === v?.lens));
  $('stop').disabled = !v;
  $('expand').disabled = !v;
  $('label').textContent =
    nameOf(d.id) +
    ' · ' +
    (v?.lens === 1 ? 'FRONT' : 'BOTTOM') +
    ' REQUESTED · ' +
    (v?.frames || 0) +
    ' FRAMES';
  $('notice').textContent = !v
    ? 'Select Front or Bottom to start a preview.'
    : v.error ||
      (d.camera === 6
        ? 'ESP32 camera buffer unavailable.'
        : d.camera === 5
          ? 'Frame too large for preview.'
          : v.wait > 5000
            ? 'No complete image yet. Checking RTSP and HTTP camera endpoints…'
            : 'Waiting for a fresh frame…');
}
function render() {
  const { hubs, drones } = state;
  const online = hubs.filter((h) => h.ready).length;
  $('hubCount').textContent = online;
  $('droneCount').textContent = drones.filter((d) => d.connected).length;
  $('imuCount').textContent = drones.filter((d) => d.imu).length;
  $('connect').lastChild.textContent = hubs.length ? 'Manage hubs' : 'Connect hub';
  const active = tab !== 'events';
  $('idle').hidden = !active || drones.length > 0;
  $('workspace').hidden = !active || !drones.length;
  $('activity').hidden = tab === 'motion';
  $('all').hidden = !active;
  $('stage').lastChild.textContent = online
    ? ' HUB ONLINE'
    : hubs.length
      ? ' WAITING FOR HUB'
      : ' STANDBY';
  $('stage').classList.toggle('good', !!online);
  $('emptyTitle').textContent = online
    ? 'Waiting for drones'
    : hubs.length
      ? 'Checking the hub'
      : tab === 'motion'
        ? 'Waiting for sensor data'
        : 'Connect your fleet';
  $('emptyDetail').textContent = online
    ? 'Power on your paired boards. Check that the drone hotspots and hub share the same channel.'
    : hubs.length
      ? 'Waiting for a SWAMP heartbeat. Check the USB port and coordinator firmware.'
      : 'Plug your ESP32 hub into this computer, then choose its USB port. Paired drones will appear here automatically.';
  $('choose').lastChild.textContent = hubs.length ? 'Manage USB ports' : 'Choose USB port';
  const d = drones.find((o) => o.id === selected) || drones.find((o) => o.connected) || drones[0];
  camera(d);
  if (!d || !active) return;
  selected = d.id;
  const key = selected + JSON.stringify(drones.map((o) => [o.id, o.fresh, o.connected]));
  if (rosterKey !== key) {
    rosterKey = key;
    $('roster').replaceChildren(
      ...drones.map((o) => {
        const b = node('button', nameOf(o.id), selected === o.id ? 'active' : '');
        b.append(
          node(
            'span',
            o.connected ? 'Connected' : o.fresh ? 'ESP only' : 'Offline',
            'status ' + (o.connected ? 'good' : ''),
          ),
        );
        b.onclick = () => {
          if (selected !== o.id) releasePreview();
          selected = o.id;
          render();
        };
        return b;
      }),
    );
  }
  $('name').textContent = nameOf(d.id);
  $('link').textContent = d.connected ? 'Wi-Fi connected' : d.fresh ? 'Waiting for Wi-Fi' : 'Offline';
  $('link').classList.toggle('good', d.connected);
  const metrics = {
    'USB hub': d.port,
    'Radio channel': d.channel,
    'Drone gateway': d.connected ? d.ip : null,
    'Wi-Fi RSSI': d.connected ? d.rssi + ' dBm' : null,
    Samples: d.samples,
    'Send failures': d.fresh ? d.drops : null,
  };
  if (tab === 'motion') {
    metrics['Board uptime'] = d.fresh ? Math.floor(d.ms / 1000) + ' s' : null;
    metrics['UDP bytes 0–6'] = d.fresh ? d.feedback?.join(' ') : null;
    metrics['Last update'] = new Date(d.time).toTimeString().slice(0, 8);
  }
  $('info').replaceChildren(
    ...Object.entries(metrics).map(([title, value]) => {
      const item = node('div', '');
      item.append(node('dt', title), node('dd', value ?? '—'));
      return item;
    }),
  );
  $('export').href = '/api/drones/' + d.id + '/log.csv';
  const m = d.imu;
  $('model').textContent = m ? 'MPU-' + m.model + ' · 0x' + m.address.toString(16) : 'Motion sensor';
  $('sensorState').textContent = !d.fresh
    ? 'Link lost. Live readings paused.'
    : !m
      ? 'No supported MPU detected. Check power and the configured SDA/SCL pins.'
      : m.cal
        ? 'Gyro bias calibrated. Roll, pitch and relative yaw are estimates.'
        : 'Keep the board still to calibrate the gyroscope.';
  $('readings').hidden = $('chart').hidden = !m;
  if (!m) return;
  const entries = [];
  function triple(labels, a, units, precision = 2) {
    labels.forEach((label, i) => entries.push([label, a ? a[i].toFixed(precision) + units : '—']));
  }
  triple(['Roll', 'Pitch', 'Relative yaw'], m.angles, '°');
  triple(['Accel X', 'Accel Y', 'Accel Z'], m.accel, ' g', 3);
  triple(['Gyro X', 'Gyro Y', 'Gyro Z'], m.gyro, ' °/s');
  if (m.model === 9250) triple(['Mag X', 'Mag Y', 'Mag Z'], m.mag, ' µT');
  if (tab === 'motion') {
    triple(['Bias X', 'Bias Y', 'Bias Z'], m.bias, ' °/s', 3);
    triple(['Corrected X', 'Corrected Y', 'Corrected Z'], m.rates, ' °/s');
  }
  entries.push(
    ['Chip temperature', m.temp.toFixed(1) + ' °C'],
    ['Magnitude', m.g.toFixed(3) + ' g'],
    ['Including gravity', (m.g * 9.80665).toFixed(2) + ' m/s²'],
  );
  $('readings').replaceChildren(
    ...entries.map(([k, v]) => {
      const item = node('div', '');
      item.append(node('span', k), node('b', v));
      return item;
    }),
  );
  const canvas = document.querySelector('canvas');
  canvas.width = canvas.clientWidth * 2;
  canvas.height = 270;
  const ctx = canvas.getContext('2d');
  ctx.scale(2, 2);
  const w = canvas.width / 2;
  for (let i = 0; i < 5; i++) {
    ctx.fillStyle = '#8596ad';
    ctx.fillText(2 - i, 0, 8 + 30 * i);
    ctx.fillStyle = '#263549';
    ctx.fillRect(20, 5 + 30 * i, w, 1);
  }
  ['#54ead1', '#7dbaff', '#ffb764'].forEach((color, axis) => {
    ctx.strokeStyle = color;
    ctx.lineWidth = 1.6;
    ctx.beginPath();
    const samples = traces.get(d.id) || [];
    samples.forEach((a, i) =>
      ctx.lineTo(w - 1 - ((samples.length - 1 - i) * (w - 22)) / 99, 65 - a[axis] * 30),
    );
    ctx.stroke();
  });
}
function dial() {
  socket = new WebSocket('ws://' + location.host + '/live');
  socket.binaryType = 'arraybuffer';
  socket.onopen = () => {
    lastPacket = Date.now();
    $('server').textContent = 'Station online';
    $('server').classList.add('good');
    log('SYSTEM', 'Local station connected');
  };
  socket.onmessage = (e) =>
    typeof e.data === 'string' ? update(JSON.parse(e.data)) : image(new Uint8Array(e.data));
  socket.onclose = () => {
    $('server').textContent = 'Reconnecting';
    $('server').classList.remove('good');
    update({ hubs: [], drones: [] });
    log('SYSTEM', 'Station offline. Retrying…');
    setTimeout(dial, 2000);
  };
}
function clock() {
  const t = Math.floor((Date.now() - start) / 1000);
  $('clock').textContent = [Math.floor(t / 3600), Math.floor(t / 60) % 60, t % 60].map(pad).join(':');
  $('date').textContent = new Date().toLocaleString('en-GB');
  if (socket?.readyState === 1 && Date.now() - lastPacket > 4500) socket.close();
}
function dialog(setup) {
  $('dialogTitle').textContent = setup ? 'Setup guide' : 'USB coordinators';
  $('picker').hidden = setup;
  $('instructions').hidden = !setup;
  $('dialog').showModal();
  if (!setup) refresh();
}
async function refresh() {
  $('error').textContent = '';
  $('open').disabled = true;
  $('hubs').replaceChildren(
    ...state.hubs.map((h) => {
      const line = node(
        'div',
        h.port + (h.ready ? ' · Channel ' + h.channel + ' · ' + h.mac : ' · Waiting for hub'),
        'row',
      );
      const b = node('button', 'Disconnect', 'plain');
      b.onclick = async () => {
        try {
          await api('hub', { port: h.port, close: true });
          $('dialog').close();
        } catch (e) {
          fail(e.message);
        }
      };
      line.append(b);
      return line;
    }),
  );
  try {
    const list = (await api('ports')).filter((p) => !state.hubs.some((h) => h.port === p.path));
    $('ports').replaceChildren(
      ...list.map((p) => new Option([p.path, p.manufacturer].filter(Boolean).join(' · '), p.path)),
    );
    if (!list.length) $('ports').append(new Option('No available ports', ''));
    $('open').disabled = !list.length;
  } catch (e) {
    $('error').textContent = e.message;
  }
}
$('open').onclick = async () => {
  $('open').disabled = true;
  try {
    await api('hub', { port: $('ports').value });
    $('dialog').close();
  } catch (e) {
    $('error').textContent = e.message;
    $('open').disabled = false;
  }
};
$('refresh').onclick = refresh;
$('connect').onclick = $('choose').onclick = () => dialog(false);
$('guide').onclick = () => dialog(true);
$('close').onclick = () => $('dialog').close();
function view(lens) {
  clearImage();
  previewKey = null;
  api('view', { id: selected, lens }).catch((e) => fail(e.message));
}
function releasePreview() {
  if (state.drones.find((d) => d.id === selected)?.view) view(0);
}
document
  .querySelectorAll('[data-lens]')
  .forEach((b) => (b.onclick = () => view(Number(b.dataset.lens))));
$('stop').onclick = () => view(0);
$('expand').onclick = () =>
  $('screen')
    .requestFullscreen()
    .catch(() => fail('Fullscreen unavailable'));
$('save').onclick = () => {
  if (!objectURL) return;
  const a = node('a', '');
  a.href = objectURL;
  a.download = 'drone-' + previewKey + '-' + Date.now() + '.jpg';
  a.click();
};
clock();
setInterval(clock, 1000);
dial();
