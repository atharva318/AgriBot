const express = require('express'), http = require('http'), path = require('path');
const { WebSocketServer } = require('ws');
const KEY = process.env.DEVICE_KEY || 'change-me', PASS = process.env.DASH_PASS || '';
const app = express();
app.use(express.json({ limit: '20kb' }));
app.use(express.static(path.join(__dirname, 'public')));

const cmd = { mode: 'manual', l: 0, r: 0, servo: 90, estop: false, rv: 0, route: [] };
let last = null, lastSeen = 0, online = false, hist = [];
const srv = http.createServer(app);
const wss = new WebSocketServer({ server: srv, path: '/ws' });
const bc = m => { const s = JSON.stringify(m); wss.clients.forEach(c => c.readyState === 1 && c.send(s)); };
const clamp = (v, a, b) => Math.max(a, Math.min(b, Number(v) || 0));

// Bot -> server: telemetry in, commands out
app.post('/api/telemetry', (req, res) => {
  if (req.query.k !== KEY) return res.sendStatus(401);
  const d = req.body; d.ts = Date.now(); last = d; lastSeen = d.ts;
  if (!online) { online = true; bc({ type: 'status', online }); }
  if (d.fix && d.lat) { hist.push({ lat: d.lat, lon: d.lon, soil: d.soil }); if (hist.length > 1000) hist.shift(); }
  bc({ type: 'telemetry', data: d });
  const out = { mode: cmd.mode, l: cmd.l, r: cmd.r, servo: cmd.servo, estop: cmd.estop, rv: cmd.rv };
  if (d.rv !== cmd.rv) out.route = cmd.route;       // route is only sent when it changed
  res.json(out);
});

// Dashboard <-> server
wss.on('connection', (ws, req) => {
  const t = new URL(req.url, 'http://x').searchParams.get('t') || '';
  if (PASS && t !== PASS) return ws.close(4001);
  ws.send(JSON.stringify({ type: 'init', cmd, hist: hist.slice(-400), last, online }));
  ws.on('message', raw => {
    let m; try { m = JSON.parse(raw); } catch { return; }
    if (m.type === 'drive') { cmd.l = clamp(m.l, -255, 255); cmd.r = clamp(m.r, -255, 255); }
    else if (m.type === 'servo') cmd.servo = clamp(m.a, 0, 180);
    else if (m.type === 'mode') { cmd.mode = m.m === 'auto' ? 'auto' : 'manual'; cmd.l = cmd.r = 0; }
    else if (m.type === 'estop') { cmd.estop = !!m.v; cmd.l = cmd.r = 0; if (m.v) cmd.mode = 'manual'; }
    else if (m.type === 'route' && Array.isArray(m.pts)) {
      cmd.route = m.pts.slice(0, 60).map(p => [Number(p[0]), Number(p[1])]); cmd.rv++;
    } else return;
    bc({ type: 'cmd', cmd });
  });
});

setInterval(() => { if (online && Date.now() - lastSeen > 15000) { online = false; bc({ type: 'status', online }); } }, 3000);
srv.listen(process.env.PORT || 3000, () => console.log('AgriBot server up'));
