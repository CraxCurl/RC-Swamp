const { EventEmitter } = require('node:events');
const { spawn } = require('node:child_process');
const path = require('node:path');

class Framer {
  buffer = Buffer.alloc(0);
  push(chunk, accept) {
    this.buffer = Buffer.concat([this.buffer, chunk]);
    while (this.buffer.length >= 6) {
      const start = this.buffer.indexOf('SWMP');
      if (start < 0) {
        this.buffer = this.buffer.subarray(-3);
        return;
      }
      this.buffer = this.buffer.subarray(start);
      if (this.buffer.length < 6) return;
      const length = this.buffer.readUInt16LE(4);
      if (length < 10 || length > 1310) {
        this.buffer = this.buffer.subarray(1);
        continue;
      }
      if (this.buffer.length < 6 + length) return;
      const p = this.buffer.subarray(6, 6 + length);
      this.buffer = this.buffer.subarray(6 + length);
      accept({
        kind: p[0],
        id: p[1],
        lens: p[2],
        token: p[3],
        seq: p.readUInt16LE(4),
        offset: p.readUInt16LE(6),
        total: p.readUInt16LE(8),
        bytes: p.subarray(10),
      });
    }
  }
}

function motion(value) {
  if (
    !value ||
    ![6500, 9250].includes(value.model) ||
    ![104, 105].includes(value.address) ||
    typeof value.cal !== 'boolean' ||
    !Number.isFinite(value.temp)
  )
    return null;
  const { model, address, cal, accel, gyro, bias, temp, angles } = value;
  if (
    ![accel, gyro, bias, angles].every(
      (a) => Array.isArray(a) && a.length === 3 && a.every(Number.isFinite),
    )
  )
    return null;
  const mag =
    model === 9250 &&
    Array.isArray(value.mag) &&
    value.mag.length === 3 &&
    value.mag.every(Number.isFinite)
      ? value.mag
      : null;
  return {
    model,
    address,
    cal,
    accel,
    gyro,
    bias,
    temp,
    mag,
    angles: cal ? angles : null,
    rates: cal ? gyro.map((v, i) => v - bias[i]) : null,
    g: Math.hypot(...accel),
  };
}

const columns = [
  'received_utc',
  'drone',
  'uptime_ms',
  'seq',
  'channel',
  'wifi',
  'rssi_dbm',
  'radio_failures',
  'lens_request',
  'camera_state',
  'mpu',
  'address',
  'calibrated',
  'temp_c',
  'ax_g',
  'ay_g',
  'az_g',
  'g',
  'magnitude_m_s2',
  'gx_dps',
  'gy_dps',
  'gz_dps',
  'bias_x',
  'bias_y',
  'bias_z',
  'corrected_x',
  'corrected_y',
  'corrected_z',
  'roll_deg',
  'pitch_deg',
  'relative_yaw_deg',
  'mag_x_uT',
  'mag_y_uT',
  'mag_z_uT',
  'device',
  'resolution',
  'status',
  'photo',
  'video',
  'data_a',
  'data_b',
];
function row(d) {
  const m = d.imu || {};
  const triple = (a) => a || [null, null, null];
  return [
    new Date(d.time).toISOString(),
    d.id,
    d.ms,
    d.seq,
    d.channel,
    d.wifi,
    d.rssi,
    d.drops,
    d.lens,
    d.camera,
    m.model,
    m.address,
    m.cal,
    m.temp,
    ...triple(m.accel),
    m.g,
    m.g == null ? null : m.g * 9.80665,
    ...triple(m.gyro),
    ...triple(m.bias),
    ...triple(m.rates),
    ...triple(m.angles),
    ...triple(m.mag),
    ...(d.feedback || Array(7)),
  ].join(',');
}

class Fleet extends EventEmitter {
  hubs = new Map();
  drones = new Map();
  views = new Map();
  token = 0;
  add(port, write) {
    const framer = new Framer();
    const hub = { port, write, last: 0 };
    this.hubs.set(port, hub);
    return (chunk) => {
      if (this.hubs.get(port) === hub) framer.push(chunk, (p) => this.packet(hub, p));
    };
  }
  remove(port) {
    this.hubs.delete(port);
    this.stop(port);
    for (const d of this.drones.values()) if (d.port === port) d.detached = true;
  }
  packet(h, p) {
    if (p.kind > 1) return this.fragment(h, p);
    if (p.bytes.length !== p.total || p.offset) return;
    let v;
    try {
      v = JSON.parse(p.bytes);
    } catch {
      return;
    }
    if (!v || !Number.isInteger(v.channel) || v.channel < 1 || v.channel > 13) return;
    if (p.kind === 0 && !p.id && /^([0-9a-f]{2}:){5}[0-9a-f]{2}$/i.test(v.hub)) {
      h.mac = v.hub;
      h.channel = v.channel;
      h.last = Date.now();
      return;
    }
    if (
      !p.id ||
      !p.kind ||
      Date.now() - h.last > 3200 ||
      h.channel !== v.channel ||
      p.lens > 2 ||
      typeof v.wifi !== 'boolean' ||
      ![v.ms, v.rssi, v.camera, v.drops].every(Number.isInteger)
    )
      return;
    const old = this.drones.get(p.id);
    if (old && old.port !== h.port && this.fresh(old)) return;
    const d = {
      id: p.id,
      port: h.port,
      channel: h.channel,
      time: Date.now(),
      ms: v.ms,
      seq: p.seq,
      wifi: v.wifi,
      ip: v.wifi && require('node:net').isIPv4(v.ip) ? v.ip : null,
      rssi: v.wifi ? v.rssi : null,
      camera: v.camera,
      drops: v.drops,
      lens: p.lens,
      imu: motion(v.imu),
      feedback:
        Array.isArray(v.feedback) && v.feedback.length === 7 && v.feedback.every(Number.isInteger)
          ? v.feedback
          : null,
      samples: (old?.samples || 0) + 1,
      history: old?.history || [],
    };
    d.history.push(row(d));
    if (d.history.length > 18000) d.history.splice(0, 100);
    this.drones.set(p.id, d);
    if (!v.wifi && this.views.get(h.port)?.id === d.id) this.stop(h.port);
  }
  fresh(d) {
    const h = this.hubs.get(d.port);
    return !d.detached && !!h && Date.now() - d.time < 2500 && Date.now() - h.last < 3200;
  }
  select(id, lens) {
    const d = this.drones.get(id);
    if (!d?.wifi || !this.fresh(d) || ![0, 1, 2].includes(lens)) throw Error('Select a connected drone');
    const last = this.views.get(d.port);
    if (!lens && last?.id !== id) return;
    this.stop(d.port);
    if (!lens) return;
    const v = { id, lens, token: ++this.token & 255, frames: 0, started: Date.now(), last: 0 };
    this.views.set(d.port, v);
    this.renew(d.port, v);
  }
  renew(port, v) {
    this.hubs.get(port)?.write('V ' + v.id + ' ' + v.lens + ' ' + v.token + '\n');
    v.sent = Date.now();
  }
  stop(port) {
    const v = this.views.get(port);
    if (!v) return;
    this.views.delete(port);
    v.decoder?.kill();
    this.hubs.get(port)?.write('V ' + v.id + ' 0 0\n');
  }
  tick(watching = true) {
    for (const [port, v] of this.views) {
      const d = this.drones.get(v.id);
      if (!watching || !this.fresh(d) || !d.wifi) this.stop(port);
      else if (Date.now() - v.sent >= 1000) this.renew(port, v);
    }
  }
  fragment(h, p) {
    const v = this.views.get(h.port);
    if (
      !v ||
      v.id !== p.id ||
      v.token !== p.token ||
      v.lens !== p.lens ||
      p.kind > 4 ||
      !this.fresh(this.drones.get(p.id)) ||
      p.total > 60000 ||
      p.total < 8
    )
      return;
    if (!p.offset) v.partial = { seq: p.seq, kind: p.kind, buf: Buffer.alloc(p.total), n: 0 };
    const a = v.partial;
    if (
      !a ||
      p.seq !== a.seq ||
      p.kind !== a.kind ||
      a.n !== p.offset ||
      p.total !== a.buf.length ||
      p.offset + p.bytes.length > p.total
    )
      return;
    a.n += p.bytes.copy(a.buf, a.n);
    if (a.n !== p.total) return;
    v.partial = null;
    const publish = (jpg) => {
      if (this.views.get(h.port) !== v || !this.fresh(this.drones.get(p.id))) return;
      if (
        jpg.length < 100 ||
        jpg.readUInt16BE(0) !== 0xffd8 ||
        jpg.readUInt16BE(jpg.length - 2) !== 0xffd9
      ) {
        v.error = 'Unsupported or incomplete camera frame';
        return;
      }
      v.error = null;
      v.frames++;
      v.last = Date.now();
      v.jpg = jpg;
      this.emit('frame', Buffer.concat([Buffer.from([p.id, p.lens, p.token]), jpg]));
    };
    if (p.kind === 2) return publish(a.buf);
    if (Date.now() < v.retry) return;
    if (!v.decoder) {
      const child = spawn(process.env.PYTHON || 'python', [path.join(__dirname, 'decode.py')], {
        windowsHide: true,
      });
      v.decoder = child;
      let buffer = Buffer.alloc(0);
      child.stdout.on('data', (chunk) => {
        buffer = Buffer.concat([buffer, chunk]);
        while (buffer.length >= 4) {
          const n = buffer.readUInt32BE(0);
          if (n > 4000000) {
            child.kill();
            return;
          }
          if (buffer.length < 4 + n) return;
          publish(buffer.subarray(4, 4 + n));
          buffer = buffer.subarray(4 + n);
        }
      });
      child.on('error', () => {
        v.error = 'Check Python installation';
      });
      child.stdin.on('error', () => {
        v.error = 'Decoder unavailable';
      });
      child.stderr.on('data', (msg) => console.warn(msg.toString().trim()));
      child.on('close', () => {
        v.decoder = null;
        v.error = 'Check Python, Pillow and PyAV';
        v.retry = Date.now() + 5000;
      });
    }
    if (!v.decoder.stdin.writableNeedDrain)
      v.decoder.stdin.write(Buffer.concat([Buffer.from([p.kind, p.total >> 8, p.total & 255]), a.buf]));
  }
  state() {
    return {
      hubs: Array.from(this.hubs.values(), (h) => ({
        port: h.port,
        mac: h.mac,
        channel: h.channel,
        ready: Date.now() - h.last < 3200,
      })),
      drones: Array.from(this.drones.values(), ({ history, ...d }) => {
        const fresh = this.fresh(d),
          v = this.views.get(d.port);
        const view =
          fresh && d.wifi && v?.id === d.id
            ? {
                lens: v.lens,
                token: v.token,
                frames: v.frames,
                live: Date.now() - v.last < 3000,
                error: v.error,
                wait: Date.now() - (v.last || v.started),
              }
            : null;
        return { ...d, fresh, connected: fresh && d.wifi, imu: fresh ? d.imu : null, view };
      }).sort((a, b) => a.id - b.id),
    };
  }
}
module.exports = { Fleet, Framer, columns };
