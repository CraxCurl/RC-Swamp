const { test } = require('node:test');
const assert = require('node:assert/strict');
const { once } = require('node:events');
const WebSocket = require('ws');
const { createStation } = require('../server');
const { hello, sample, frame, picture } = require('./fixtures');

test('local REST, WebSocket, CSV and snapshot lifecycle', { timeout: 12000 }, async (t) => {
  const { server, fleet, close } = createStation();
  t.after(close);
  server.listen(0, '127.0.0.1');
  await once(server, 'listening');
  const root = 'http://127.0.0.1:' + server.address().port;
  const ws = new WebSocket(root.replace('http', 'ws') + '/live', { origin: root });
  await once(ws, 'open');
  const jpeg = picture('green');
  const push = fleet.add('A', () => {});
  push(hello(1));
  push(sample(3));
  const view = (lens) =>
    fetch(root + '/api/view', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ id: 3, lens }),
    });
  assert.equal((await view(1)).status, 200);
  const result = new Promise((resolve) =>
    ws.on('message', (m, binary) => {
      if (binary) resolve(m);
    }),
  );
  frame(3, 1, 1, jpeg).forEach(push);
  assert.deepEqual((await result).subarray(3), jpeg);
  const snap = root + '/api/drones/3/frame.jpg';
  assert.deepEqual(Buffer.from(await (await fetch(snap)).arrayBuffer()), jpeg);
  assert.match(await (await fetch(root + '/api/drones/3/log.csv')).text(), /9250,104,true/);
  assert.equal(
    (await fetch(root + '/api/fleet', { headers: { Origin: 'http://untrusted.invalid' } })).status,
    403,
  );
  fleet.remove('A');
  assert.equal((await view(2)).status, 409);
  assert.equal((await fetch(snap)).status, 404);
});
