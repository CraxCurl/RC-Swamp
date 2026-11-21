const test = require('node:test');
const assert = require('node:assert/strict');
const { once } = require('node:events');
const { Fleet, columns } = require('../lib/fleet');
const { generate } = require('../tools/board');
const { packet, hello, sample, frame, picture } = require('./fixtures');

function station() {
  const fleet = new Fleet(),
    out = [];
  const push = fleet.add('A', (s) => out.push(s));
  push(hello(1));
  return { fleet, push, out };
}

test('generate consistent, private peer settings for each board', () => {
  const config = structuredClone(require('../fleet.example.json'));
  config.drones[1].ssid = 'TEST_2';
  const keys = {};
  const hub = generate(config, 'hub-1', keys);
  const drone = generate(config, '2', keys);
  const key = keys['drone-2']
    .match(/../g)
    .map((x) => '0x' + x)
    .join(',');
  assert(hub.includes(key) && drone.includes(key));
  assert(!hub.includes('TEST_2'));
  assert(!drone.includes(config.drones[0].ssid));
  config.drones[1].id = 1;
  assert.throws(() => generate(config, '1', keys), /Duplicate/);
  config.drones[1].id = 2;
  config.drones[1].channel = 6;
  assert.throws(() => generate(config, '2', keys), /Missing hub/);
});

test('recover from junk and split packets, isolate IMU samples, reject bad status', () => {
  const { push, fleet } = station();
  const b = Buffer.concat([
    Buffer.from('boot noiseSWMP\0\0'),
    sample(2),
    sample(1),
    packet(1, 1, {}),
    sample(8, { channel: 6 }),
  ]);
  for (const byte of b) push(Buffer.from([byte]));
  const { drones } = fleet.state();
  assert.equal(drones.length, 2);
  assert.equal(drones[0].imu.rates[0], 0.9);
  assert.equal(drones[0].imu.mag, null);
  assert.deepEqual(drones[1].imu.mag, [1, 2, 3]);
  assert.equal(drones[1].imu.gyro[0], 2);
  push(sample(1, { imu: { model: 6500 } }));
  assert.equal(fleet.state().drones[0].imu, null);
  for (const d of fleet.drones.values())
    for (const row of d.history) assert.equal(row.split(',').length, columns.length);
});

test('ESP-only robots can report motion, but only fresh Wi-Fi links can select a lens', () => {
  const { fleet, push, out } = station();
  push(sample(1, { wifi: false }));
  assert(fleet.state().drones[0].imu);
  assert.throws(() => fleet.select(1, 1));
  push(sample(1));
  assert.throws(() => fleet.select(1, 3));
  fleet.select(1, 1);
  assert.equal(out[0], 'V 1 1 1\n');
  push(sample(1, { wifi: false }));
  assert.equal(fleet.views.size, 0);
  push(sample(1));
  fleet.select(1, 2);
  fleet.drones.get(1).time -= 3000;
  fleet.tick();
  assert.equal(fleet.state().drones[0].imu, null);
  assert.throws(() => fleet.select(1, 1));
  assert.equal(out.at(-1), 'V 1 0 0\n');
});

test('drop mixed, incomplete and prior-lens frames while switching between two real JPEG payloads', () => {
  const front = picture('red'),
    bottom = picture('blue');
  const { push, fleet } = station();
  push(sample(1));
  push(sample(2));
  const images = [];
  fleet.on('frame', (f) => images.push(f.subarray(3)));
  fleet.select(1, 1);
  const parts = frame(1, 1, 1, front);
  push(parts[0]);
  frame(2, 1, 1, bottom).forEach(push);
  assert.equal(images.length, 0);
  parts.forEach(push);
  fleet.select(1, 2);
  parts.forEach(push);
  frame(1, 2, 2, bottom).forEach(push);
  assert.deepEqual(images, [front, bottom]);
  fleet.select(2, 1);
  assert.equal(fleet.state().drones[0].view, null);
  assert.equal(fleet.state().drones[1].view.lens, 1);
  fleet.tick(false);
  assert.equal(fleet.views.size, 0);
});

test('one preview per channel, hub removal immediately invalidates that channel', () => {
  const { fleet, push } = station();
  const send = fleet.add('B', () => {});
  push(sample(1));
  send(hello(6));
  send(sample(2, { channel: 6 }));
  fleet.select(1, 1);
  fleet.select(2, 2);
  assert.equal(fleet.views.size, 2);
  fleet.remove('A');
  push(sample(1));
  const [a, b] = fleet.state().drones;
  assert.equal(a.connected, false);
  assert(b.connected && b.view.lens === 2);
});

test('RTP/JPEG scan reaches decoder and matches the original JPEG', { timeout: 9000 }, async (t) => {
  const input = picture('orange');
  const { push, fleet } = station();
  t.after(() => fleet.tick(false));
  push(sample(1));
  fleet.select(1, 1);
  const scan = input.subarray(input.indexOf(Buffer.from([255, 218])) + 14);
  const data = Buffer.concat([Buffer.from([0, 0, 0, 0, 1, 75, 40, 22]), scan]);
  const result = once(fleet, 'frame');
  frame(1, 1, 1, data, 3).forEach(push);
  const [bytes] = await result;
  assert.deepEqual(bytes.subarray(3), input);
});
