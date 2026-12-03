import React, { useEffect, useMemo, useRef } from 'react';
import { IC } from './LibraryPane.jsx';

const MODE = {
  reuse: ['reuse', '♻ reutilizado · 0 chamadas ao planejador'],
  variant: ['variant', '◐ ramo existente, argumento novo'],
  new: ['new', '✚ ramo novo · proposto pelo planejador'],
};
const W = 214, H = 30, CW = 240, RH = 40;

function layout(tree) {
  const all = [];
  let leaf = 0;
  const lay = (n, d) => {
    const p = { n, x: d * CW, y: 0, kids: [] };
    all.push(p);
    if (!n.kids.length) p.y = leaf++ * RH;
    else { p.kids = n.kids.map(k => lay(k, d + 1)); p.y = (p.kids[0].y + p.kids[p.kids.length - 1].y) / 2; }
    return p;
  };
  lay(tree, 0);
  return { all, w: Math.max(...all.map(p => p.x)) + W + 4, h: (leaf - 1) * RH + H + 4 };
}

function Tree({ tree, status }) {
  const L = useMemo(() => layout(tree), [tree]);
  return (
    <svg viewBox={`-2 -2 ${L.w} ${L.h}`} role="img" aria-label="Árvore do pedido atual">
      {L.all.flatMap(p => p.kids.map(k => {
        const x1 = p.x + W, y1 = p.y + H / 2, x2 = k.x, y2 = k.y + H / 2, m = (x1 + x2) / 2;
        return <path key={p.n.id + k.n.id} className="e" d={`M${x1},${y1} C${m},${y1} ${m},${y2} ${x2},${y2}`} />;
      }))}
      {L.all.map(({ n, x, y }) => (
        <g key={n.id} className={`bt ty-${n.ty} ${status[n.id] || 'idle'}`} transform={`translate(${x},${y})`}>
          <title>{n.label}</title>
          <rect width={W} height={H} rx={n.ty === 'cond' ? 15 : 6} />
          <text className="ic" x="10" y="19.5">{IC[n.ty]}</text>
          <text x="26" y="19.5">{n.label.length > 30 ? n.label.slice(0, 29) + '…' : n.label}</text>
        </g>
      ))}
    </svg>
  );
}

const LIVE_TXT = { running: 'em andamento', success: '✔ terminou (SUCCESS)', failure: '✘ falhou (FAILURE)', idle: 'em espera', canceled: 'cancelada' };

function LivePanel({ cls, title, sub, live }) {
  let st = live.status[live.tree.id] || 'idle';
  if (live.result === 'canceled') st = 'canceled';
  return (
    <div className={`navbox ${cls}`}>
      <h3>{title} <span className={`navst ${st}`}>{LIVE_TXT[st]}</span><small>{sub}</small></h3>
      <div className="mission"><Tree tree={live.tree} status={live.status} /></div>
    </div>
  );
}

export { Tree, LivePanel };

export default function MissionPane({ state }) {
  const { req, tree, status, log, result } = state;
  const logRef = useRef(null);
  useEffect(() => { if (logRef.current) logRef.current.scrollTop = logRef.current.scrollHeight; }, [log]);
  const m = req && MODE[req.mode];
  return (
    <section className="pane">
      <h2>Pedido atual <span className="tag eph">EFÊMERO</span><small>é apagado quando chega o próximo</small></h2>
      <div className="reqhead">
        {req ? (
          <>
            <q>{req.text}</q>
            <span className={`mode ${m[0]}`}>{m[1]}</span>
            <span className="sig">{req.intent}({req.arg}){req.source === 'robot' ? ' · visto no robô' : ''}</span>
            {result && <span className={`result ${result.ok ? 'ok' : 'bad'}`}>{result.ok ? '✔ terminou' : '✘ falhou'}</span>}
          </>
        ) : <span className="sig">Aguardando um pedido…</span>}
      </div>
      <div className="mission">{tree && <Tree tree={tree} status={status} />}</div>
      <ol className="log" ref={logRef}>
        {log.map((e, i) => (
          <li key={i} className={e.c || ''}>
            <time>{e.ts ? new Date(e.ts * 1000).toLocaleTimeString() : ''}</time>{e.m}
          </li>
        ))}
      </ol>
    </section>
  );
}
