const express = require('express');
const http = require('node:http');
const path = require('node:path');
const { SerialPort } = require('serialport');
const { WebSocketServer } = require('ws');
const { Fleet, columns } = require('./lib/fleet');

function createStation(Serial = SerialPort) {
  const fleet = new Fleet();
  const ports = new Map();
  const app = express();
  const server = http.createServer(app);
  const ws = new WebSocketServer({ noServer: true, maxPayload: 1024 });
  const local = (req) =>
    /^(localhost|127\.0\.0\.1)(:\d+)?$/.test(req.headers.host || '') &&
    (!req.headers.origin || req.headers.origin === 'http://' + req.headers.host);
  app.use((req, res, next) => {
    if (!local(req) || (req.method === 'POST' && !req.is('application/json')))
      return res.sendStatus(403);
    res.set('Cache-Control', 'no-store');
    next();
  });
  app.use(express.json({ limit: '2kb' }), express.static(path.join(__dirname, 'station')));
  app.get('/api/ports', async (_, res) => {
    try {
      res.json((await Serial.list()).map(({ path, manufacturer }) => ({ path, manufacturer })));
    } catch {
      res.status(503).json({ error: 'Cannot enumerate serial ports' });
    }
  });
  app.post('/api/hub', async (req, res) => {
    const port = req.body.port;
    try {
      if (req.body.close) {
        const serial = ports.get(port);
        if (serial?.isOpen) serial.close();
        return res.json({ ok: true });
      }
      if (!(await Serial.list()).some((p) => p.path === port) || ports.has(port))
        throw Error('Choose an available serial port');
      const serial = new Serial({ path: port, baudRate: 921600, autoOpen: false });
      ports.set(port, serial);
      const remove = () => {
        if (ports.get(port) !== serial) return;
        ports.delete(port);
        fleet.remove(port);
      };
      serial.on('close', remove);
      serial.on('error', (err) => {
        console.warn(port, err.message);
        if (serial.isOpen) serial.close();
        remove();
      });
      await new Promise((resolve, reject) =>
        serial.open((err) => {
          if (err) {
            remove();
            reject(err);
            return;
          }
          serial.on(
            'data',
            fleet.add(port, (line) => {
              if (serial.isOpen) serial.write(line);
            }),
          );
          resolve();
        }),
      );
      res.json({ ok: true });
    } catch (err) {
      res.status(409).json({ error: err.message });
    }
  });
  app.get('/api/fleet', (_, res) => res.json(fleet.state()));
  app.post('/api/view', (req, res) => {
    try {
      fleet.select(req.body.id, req.body.lens);
      res.json({ ok: true });
    } catch (err) {
      res.status(409).json({ error: err.message });
    }
  });
  app.get('/api/drones/:id/log.csv', (req, res) => {
    const d = fleet.drones.get(Number(req.params.id));
    if (!d) return res.sendStatus(404);
    res.attachment('swamp-' + d.id + '.csv').send([columns.join(','), ...d.history].join('\r\n'));
  });
  app.get('/api/drones/:id/frame.jpg', (req, res) => {
    const d = fleet.drones.get(Number(req.params.id));
    const v = d && fleet.views.get(d.port);
    if (!v?.jpg || v.id !== d.id || !fleet.fresh(d) || Date.now() - v.last >= 3000)
      return res.sendStatus(404);
    res.type('jpg').send(v.jpg);
  });
  server.on('upgrade', (req, socket, head) => {
    if (!local(req) || req.url !== '/live') return socket.destroy();
    ws.handleUpgrade(req, socket, head, (client) => {
      client.on('error', () => client.terminate());
      client.send(JSON.stringify(fleet.state()));
    });
  });
  function send(value) {
    for (const c of ws.clients) if (c.readyState === 1 && c.bufferedAmount < 150000) c.send(value);
  }
  fleet.on('frame', send);
  const timer = setInterval(() => {
    fleet.tick(ws.clients.size > 0);
    if (ws.clients.size) send(JSON.stringify(fleet.state()));
  }, 150);
  timer.unref();
  function close() {
    clearInterval(timer);
    fleet.tick(false);
    for (const c of ws.clients) c.terminate();
    for (const p of ports.values()) if (p.isOpen) p.close();
    ws.close();
    server.close();
  }
  return { server, fleet, close };
}

if (require.main === module) {
  const { server, close } = createStation();
  server.listen(Number(process.env.PORT || 8080), '127.0.0.1', () => {
    console.log('SWAMP station running at http://127.0.0.1:' + server.address().port);
  });
  process.once('SIGINT', close);
  process.once('SIGTERM', close);
}
module.exports = { createStation };
