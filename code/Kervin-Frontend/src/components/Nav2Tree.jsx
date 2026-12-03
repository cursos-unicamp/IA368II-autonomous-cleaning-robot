import React, { useEffect, useMemo, useRef, useState } from 'react';
import { nav2Doc } from '../nav2Docs.js';

// Árbol de Nav2 con la granularidad de los diagramas de la guía oficial (Detailed Behavior Tree Walkthrough):
// arriba→abajo, cada caja con la CLASE en cursiva, el NOMBRE de la instancia en negrita y todos sus PUERTOS;
// color por tipo de nodo y recuadros punteados para el subárbol de navegación y el de recuperación.
// El estado en vivo va en el borde y en una insignia (el relleno es el tipo, como en la guía).

const CH = 6.9, GAP_X = 22, GAP_Y = 46, PAD = 9;
const ST_TXT = { running: 'RUNNING', success: 'SUCCESS', failure: 'FAILURE' };

function measure(n) {
  const ports = Object.entries(n.ports || {}).map(([k, v]) => `${k}=${v}`);
  const lines = [n.cls.length * (CH + 0.4), (n.name || '').length * (CH + 1.2), ...ports.map(p => p.length * CH)];
  const w = Math.max(...lines) + PAD * 2 + 14;
  const h = PAD * 2 + 16 + (n.name ? 17 : 0) + ports.length * 15;
  return { w: Math.max(w, 90), h, ports };
}

function layout(tree) {
  const nodes = [], depthH = [];
  const prep = (n, d) => {
    const m = measure(n);
    const p = { n, d, ...m, kids: n.kids.map(k => prep(k, d + 1)) };
    depthH[d] = Math.max(depthH[d] || 0, m.h);
    p.span = Math.max(p.w, p.kids.reduce((a, k) => a + k.span, 0) + GAP_X * Math.max(0, p.kids.length - 1));
    return p;
  };
  const root = prep(tree, 0);
  const rowY = []; let acc = 30;
  depthH.forEach((h, d) => { rowY[d] = acc; acc += h + GAP_Y; });
  const place = (p, x0) => {
    p.y = rowY[p.d];
    if (!p.kids.length) p.x = x0 + (p.span - p.w) / 2;
    else {
      const inner = p.kids.reduce((a, k) => a + k.span, 0) + GAP_X * (p.kids.length - 1);
      let x = x0 + (p.span - inner) / 2;
      p.kids.forEach(k => { place(k, x); x += k.span + GAP_X; });
      const c = (p.kids[0].x + p.kids[0].w / 2 + p.kids[p.kids.length - 1].x + p.kids[p.kids.length - 1].w / 2) / 2;
      p.x = c - p.w / 2;
    }
    nodes.push(p);
  };
  place(root, 10);
  const groups = [];
  const collect = p => [p, ...p.kids.flatMap(collect)];
  nodes.filter(p => p.n.group).forEach(p => {
    const all = collect(p);
    groups.push({ g: p.n.group, x: Math.min(...all.map(a => a.x)) - 12, y: p.y - 34,
      x2: Math.max(...all.map(a => a.x + a.w)) + 12, y2: Math.max(...all.map(a => a.y + a.h)) + 12 });
  });
  return { nodes, groups, w: root.span + 20, h: acc - GAP_Y + 20 };
}

export default function Nav2Tree({ tree, status, fit }) {
  const L = useMemo(() => layout(tree), [tree]);
  const [sel, setSel] = useState(null);
  const active = Object.values(status).some(s => s && s !== 'idle');
  const selNode = sel && L.nodes.find(p => p.n.id === sel)?.n;
  const wrap = useRef(null);
  useEffect(() => {          // tamaño real: la vista sigue al nodo más profundo que está corriendo
    if (fit || !wrap.current) return;
    const run = L.nodes.filter(p => status[p.n.id] === 'running').sort((a, b) => b.d - a.d)[0] || L.nodes[L.nodes.length - 1];
    const k = 0.82, el = wrap.current;
    el.scrollTo({ left: Math.max(0, (run.x + run.w / 2) * k - el.clientWidth / 2), behavior: 'smooth' });
  }, [status, fit, L]);
  return (
    <>
      <div className={`n2wrap ${fit ? 'fit' : ''}`} ref={wrap}>
        <svg className="n2" viewBox={`0 0 ${L.w} ${L.h}`} width={fit ? '100%' : L.w * 0.82} role="img"
          aria-label="Árvore de comportamento do Nav2 ao vivo">
          <defs>
            <marker id="n2arrow" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto">
              <path d="M0,0 L10,5 L0,10 z" className="n2arrowhead" />
            </marker>
          </defs>
          {L.groups.map(g => (
            <g key={g.g} className={`n2group ${g.g}`}>
              <rect x={g.x} y={g.y} width={g.x2 - g.x} height={g.y2 - g.y} rx="10" />
              <text x={(g.x + g.x2) / 2} y={g.y + 16} textAnchor="middle">
                {g.g === 'nav' ? 'Subárvore de navegação (Navigation Subtree)' : 'Subárvore de recuperação (Recovery Subtree)'}
              </text>
            </g>
          ))}
          {L.nodes.flatMap(p => p.kids.map(k => (
            <line key={p.n.id + k.n.id} className="n2edge" x1={p.x + p.w / 2} y1={p.y + p.h}
              x2={k.x + k.w / 2} y2={k.y - 2} markerEnd="url(#n2arrow)" />
          )))}
          {L.nodes.map(p => {
            const st = status[p.n.id] || 'idle';
            const special = p.n.cls === 'GoalUpdated' ? ' goal' : '';
            return (
              <g key={p.n.id} className={`n2node k-${p.n.kind}${special} st-${st} ${active && st === 'idle' ? 'dim' : ''} ${sel === p.n.id ? 'sel' : ''}`}
                transform={`translate(${p.x},${p.y})`} onClick={() => setSel(sel === p.n.id ? null : p.n.id)}>
                <title>{nav2Doc(p.n)}</title>
                <rect className="box" width={p.w} height={p.h} />
                <text className="cls" x={p.w / 2} y={PAD + 12} textAnchor="middle">{p.n.cls}</text>
                {p.n.name && <text className="nm" x={p.w / 2} y={PAD + 29} textAnchor="middle">{p.n.name}</text>}
                {p.ports.map((t, i) => (
                  <text key={i} className="pt" x={PAD} y={PAD + 16 + (p.n.name ? 17 : 0) + 13 + i * 15}>{t}</text>
                ))}
                {ST_TXT[st] && (
                  <g className="badge" transform={`translate(${p.w - 4},-8)`}>
                    <rect x={-ST_TXT[st].length * 6.4 - 10} y="0" width={ST_TXT[st].length * 6.4 + 10} height="16" rx="8" />
                    <text x={-5} y="11.5" textAnchor="end">{ST_TXT[st]}</text>
                  </g>
                )}
              </g>
            );
          })}
        </svg>
      </div>
      <div className="n2legend">
        <span><i className="k-control" />controle</span><span><i className="k-decorator" />decorador</span>
        <span><i className="k-action" />ação</span><span><i className="k-condition" />condição / seletor</span>
        <span><i className="k-condition goal" />GoalUpdated</span>
        <span className="sep">estado ao vivo: borda <b className="c-run">RUNNING</b> · <b className="c-ok">SUCCESS</b> · <b className="c-bad">FAILURE</b> · atenuado = não foi executado</span>
        <span className="sep">clique em um nó = o que ele faz</span>
      </div>
      {selNode && (
        <div className="n2doc"><b>{selNode.cls}{selNode.name ? ` · ${selNode.name}` : ''}</b> — {nav2Doc(selNode)}
          <span className="st">estado: {(status[selNode.id] || 'idle').toUpperCase()}</span></div>
      )}
    </>
  );
}
