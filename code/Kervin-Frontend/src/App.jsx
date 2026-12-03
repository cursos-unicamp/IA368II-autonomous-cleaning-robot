import React, { useEffect, useReducer, useRef, useState } from 'react';
import { initialState, reducer } from './state.js';
import { connect } from './connection.js';
import Header from './components/Header.jsx';
import AskBar from './components/AskBar.jsx';
import LibraryPane from './components/LibraryPane.jsx';
import MissionPane from './components/MissionPane.jsx';
import Summary from './components/Summary.jsx';
import LiveTrees from './components/LiveTrees.jsx';

export const DEMO = [
  'SAM, limpe a mesa', 'SAM, venha ao quarto', 'SAM, limpe o sofá', 'SAM, limpe a mesa de novo',
  'SAM, limpe a casa', 'SAM, vá carregar', 'SAM, recolha as garrafas da cama', 'SAM, me traga uma garrafa',
];

const tabFromHash = () => (location.hash.replace('#', '') === 'resumen' ? 'resumen' : 'panel');

export default function App() {
  const [state, dispatch] = useReducer(reducer, initialState);
  const [tab, setTab] = useState(tabFromHash);
  const [error, setError] = useState('');
  const api = useRef(null);

  useEffect(() => connect(dispatch, a => { api.current = a; }), []);
  useEffect(() => {
    const f = () => setTab(tabFromHash());
    window.addEventListener('hashchange', f);
    return () => window.removeEventListener('hashchange', f);
  }, []);
  useEffect(() => {
    if (new URLSearchParams(location.search).has('autoplay')) {
      const id = setInterval(() => { if (api.current) { clearInterval(id); api.current.runDemo(DEMO); } }, 300);
      return () => clearInterval(id);
    }
  }, []);

  const send = async text => {
    setError('');
    try { await api.current?.request(text); } catch (e) { setError(String(e.message || e)); }
  };
  const actions = {
    send,
    demo: () => api.current?.runDemo(DEMO).catch?.(e => setError(String(e.message || e))),
    clear: () => { if (confirm('Apagar a biblioteca persistente?')) api.current?.clear(); },
    xml: async () => {
      const x = await api.current?.xml();
      if (!x) return;
      const a = document.createElement('a');
      a.href = URL.createObjectURL(new Blob([x], { type: 'application/xml' }));
      a.download = 'biblioteca_sam.xml';
      a.click();
    },
  };
  const observer = state.mode === 'observador';

  return (
    <>
      <Header state={state} tab={tab} />
      {tab === 'resumen' ? <Summary /> : (
        <>
          <AskBar actions={actions} disabled={observer} error={error} examples={DEMO} />
          <main className="panes">
            <LibraryPane library={state.library} tree={state.tree} status={state.status} born={state.born} req={state.req} />
            <MissionPane state={state} />
          </main>
          <LiveTrees nav={state.nav} manip={state.manip} />
        </>
      )}
      <footer>
        Kervin = Kevin + Ervin · IA368 · O orquestrador (Gemini) não muda: este sistema só recebe a decisão dele
        (tool + argumento). <code>⧉</code> subárvore · <code>→</code> sequência · <code>?</code> fallback ·{' '}
        <code>↻</code> repetir · <code>∀</code> para cada objeto · <code>◇</code> condição · <code>▸</code> ação
      </footer>
    </>
  );
}
