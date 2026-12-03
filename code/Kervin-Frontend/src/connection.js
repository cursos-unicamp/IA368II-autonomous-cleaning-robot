// Conexión con Kervin-Backend. Si no responde, el panel corre el demo local (mismos eventos).
//   ?api=http://192.168.0.9:8765   otra máquina
//   ?demo                           fuerza el demo local
import { createDemo } from './demo/engine.js';

export function backendUrl() {
  const q = new URLSearchParams(location.search);
  if (q.get('api')) return q.get('api').replace(/\/$/, '');
  if (location.port === '8765') return location.origin;          // servido por el propio backend
  return 'http://localhost:8765';
}

const H = { 'ngrok-skip-browser-warning': '1' };     // ngrok gratis: sin la página de aviso

export function connect(dispatch, onReady, wasLive = false) {
  const q = new URLSearchParams(location.search);
  let closed = false, ws = null, demo = null, timer = null;

  const startDemo = () => {
    if (demo || closed) return;
    demo = createDemo(dispatch);
    dispatch({ t: 'conn', conn: 'demo' });
    onReady({
      kind: 'demo',
      request: text => demo.request(text),
      clear: () => demo.clear(),
      xml: () => demo.xml(),
      runDemo: list => list.forEach(t => demo.request(t)),
    });
    demo.start();
  };

  if (q.has('demo')) { startDemo(); return () => { closed = true; }; }

  const api = backendUrl();
  try {
    ws = new WebSocket(api.replace(/^http/, 'ws') + '/ws');
  } catch (_) { startDemo(); return () => { closed = true; }; }
  timer = setTimeout(() => { if (ws.readyState !== 1) { ws.close(); if (!wasLive) startDemo(); } }, q.get('api') ? 8000 : 2500);   // por un túnel tarda más
  let opened = false;
  ws.onopen = () => {
    opened = true;
    clearTimeout(timer);
    dispatch({ t: 'conn', conn: 'backend' });
    const post = text => fetch(api + '/api/peticion', {
      method: 'POST', headers: { 'Content-Type': 'application/json', ...H }, body: JSON.stringify({ texto: text }),
    }).then(async r => { if (!r.ok) throw new Error((await r.json()).detail || r.statusText); return r.json(); });
    onReady({
      kind: 'backend', api,
      request: post,
      clear: () => fetch(api + '/api/biblioteca', { method: 'DELETE', headers: H }),
      xml: () => fetch(api + '/api/biblioteca.xml', { headers: H }).then(r => r.text()),
      runDemo: async list => { for (const t of list) await post(t); },
    });
  };
  ws.onmessage = m => { try { dispatch(JSON.parse(m.data)); } catch (e) { console.warn(e); } };
  ws.onerror = () => {};
  ws.onclose = () => {
    if (closed || demo) return;
    if (!opened && !wasLive) { clearTimeout(timer); startDemo(); return; }      // nunca hubo backend: demo local
    dispatch({ t: 'conn', conn: 'conectando' });
    setTimeout(() => { if (!closed) connect(dispatch, onReady, true); }, 2000);   // ya estuvo en vivo: reintenta siempre
  };
  return () => { closed = true; clearTimeout(timer); if (ws) ws.close(); };
}
