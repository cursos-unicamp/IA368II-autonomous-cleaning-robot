import React, { useMemo } from 'react';
import { libraryMarks } from '../state.js';

export const IC = { seq: '→', fb: '?', retry: '↻', each: '∀', sub: '⧉', cond: '◇', act: '▸', dec: '◷' };

function Step({ intent, node, marks }) {
  const ref = `${intent}/${node.k}`;
  const cls = ['row', marks.used.has(ref) && 'used', marks.bad.has(ref) && 'bad', marks.lit.has(ref) && 'lit'].filter(Boolean).join(' ');
  return (
    <li>
      <div className={cls}><span className="ic">{IC[node.ty]}</span>{node.label}</div>
      {node.kids.length > 0 && <ul>{node.kids.map(k => <Step key={k.k} intent={intent} node={k} marks={marks} />)}</ul>}
    </li>
  );
}

export default function LibraryPane({ library, tree, status, born, req }) {
  const marks = useMemo(() => libraryMarks(tree, status), [tree, status]);
  return (
    <section className="pane">
      <h2>Biblioteca <span className="tag persist">PERSISTENTE</span>
        <small>cresce com cada tarefa nova · uma tarefa repetida não cria ramo</small></h2>
      {library.order.length === 0 ? (
        <p className="empty">Vazia. Cada tarefa nova acrescenta seu ramo; as repetidas só o acendem.</p>
      ) : (
        <>
          <div className="row root"><span className="ic">?</span>SAM · Fallback por intenção <em>{library.order.length} ramos</em></div>
          <ul className="libtree">
            {library.order.map(i => {
              const b = library.branches[i];
              const isBorn = born && born.intent === i;
              const head = ['row', 'head', marks.used.has(i) && 'used', marks.lit.has(i) && 'lit', b.state === 'prueba' && 'trial'].filter(Boolean).join(' ');
              return (
                <li key={i} className={isBorn ? 'born' : ''}>
                  <div className={head} title={b.doc}>
                    <span className="ic">⧉</span><b>{b.label}</b>({b.param})
                    <span className="uses">×{b.uses}</span>
                    {b.state === 'prueba' && <span className="badge trial">EM TESTE</span>}
                    {isBorn && b.state === 'aprobada' && <span className="badge new">✚ NOVO</span>}
                    <span className="src" title="quem propôs o ramo">{b.source === 'llm' ? 'Gemini' : b.source === 'fija' ? 'fixo' : 'modelo'}</span>
                  </div>
                  <div className="args">
                    {Object.entries(b.args).map(([a, n]) => (
                      <span key={a} className={`arg ${req && req.intent === i && req.arg === a ? 'cur' : ''}`}>{a} ×{n}</span>
                    ))}
                  </div>
                  <ul>{b.steps.map(s => <Step key={s.k} intent={i} node={s} marks={marks} />)}</ul>
                </li>
              );
            })}
          </ul>
        </>
      )}
      <div className="legend">
        <span><i className="sw lit" />executando</span>
        <span><i className="sw used" />usado no pedido atual</span>
        <span><i className="sw bad" />falhou (e se recuperou ou não)</span>
        <span><span className="badge trial">EM TESTE</span> proposto, falta funcionar</span>
        <span><span className="badge new">✚ NOVO</span> aprovado pelo monitor</span>
      </div>
    </section>
  );
}
