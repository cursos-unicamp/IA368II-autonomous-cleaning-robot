import React, { useState } from 'react';

export default function AskBar({ actions, disabled, error, examples }) {
  const [text, setText] = useState('');
  const submit = e => {
    e.preventDefault();
    const v = text.trim();
    if (v) { actions.send(v); setText(''); }
  };
  return (
    <div className="ask">
      <form onSubmit={submit}>
        <input value={text} onChange={e => setText(e.target.value)} disabled={disabled} autoComplete="off"
          placeholder={disabled ? 'Modo observador: os pedidos chegam do robô' : 'Escreva um pedido: “SAM, limpe a mesa”'} />
        <button className="primary" disabled={disabled}>Enviar</button>
      </form>
      <button type="button" onClick={actions.demo} disabled={disabled}>▶ Demo automática</button>
      <button type="button" onClick={actions.xml} title="A biblioteca como XML do BehaviorTree.CPP 4 (editor do Groot2)">⇩ XML Groot2</button>
      <button type="button" onClick={actions.clear}>Apagar biblioteca</button>
      {!disabled && (
        <div className="chips">
          {examples.map(t => <button key={t} type="button" onClick={() => actions.send(t)}>{t}</button>)}
        </div>
      )}
      {error && <p className="err">{error}</p>}
    </div>
  );
}
