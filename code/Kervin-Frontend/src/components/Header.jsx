import React from 'react';

const PLANNER = { plantilla: 'modelo', modelo: 'modelo', Gemini: 'Gemini' };
const MODE = { 'demo en el navegador': 'demo no navegador' };
const CONN = {
  backend: s => ({ cls: 'live', txt: `backend · ${MODE[s.mode] || s.mode}${s.planner ? ' · planejador: ' + (PLANNER[s.planner] || s.planner) : ''}` }),
  demo: () => ({ cls: '', txt: 'demo no navegador (sem backend)' }),
  conectando: () => ({ cls: 'wait', txt: 'conectando ao backend…' }),
};

export default function Header({ state, tab }) {
  const st = state.library.stats;
  const c = CONN[state.conn](state);
  const reuse = st.requests ? Math.round((100 * st.reused) / st.requests) + ' %' : '–';
  return (
    <header className="top">
      <div className="brand">
        <h1>SAM · árvores de comportamento</h1>
        <span className={`pill ${c.cls}`}>{c.txt}</span>
      </div>
      <nav className="tabs">
        <a href="#panel" aria-current={tab === 'panel' ? 'page' : undefined}>Painel</a>
        <a href="#resumen" aria-current={tab === 'resumen' ? 'page' : undefined}>Resumo: orquestrador vs planejador</a>
      </nav>
      {tab === 'panel' && (
        <div className="stats">
          <div><b>{st.requests}</b><span>pedidos</span></div>
          <div><b>{state.library.order.length}</b><span>ramos na biblioteca</span></div>
          <div><b>{reuse}</b><span>reutilização</span></div>
          <div title="Só as do planejador de árvores. O orquestrador raciocina em cada pedido e não é contado aqui.">
            <b>{st.planner_calls}</b><span>chamadas ao planejador</span>
          </div>
        </div>
      )}
    </header>
  );
}
