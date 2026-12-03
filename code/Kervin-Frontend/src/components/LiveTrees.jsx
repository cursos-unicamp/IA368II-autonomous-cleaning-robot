import React, { useState } from 'react';
import { LivePanel } from './MissionPane.jsx';
import Nav2Tree from './Nav2Tree.jsx';

const TXT = { running: 'navegando', success: '✔ chegou (SUCCESS)', failure: '✘ falhou (FAILURE)', idle: 'em espera', canceled: 'cancelada' };

// Árboles reales del robot en vivo (ancho completo): manipulación (sam_fetch) y navegación (Nav2 bt_navigator).
export default function LiveTrees({ nav, manip }) {
  const [fit, setFit] = useState(true);
  if (!(nav && nav.tree) && !(manip && manip.tree)) return null;
  let st = nav ? nav.status[nav.tree.id] || 'idle' : 'idle';
  if (nav && nav.result === 'canceled') st = 'canceled';
  return (
    <section className="live">
      <h2>Árvores do robô ao vivo <small>as que de fato são executadas dentro do SAM; o pedido de cima as usa</small></h2>
      {manip && manip.tree && (
        <LivePanel cls="manip" title={<>Manipulação · <code>sam_fetch</code> (py_trees)</>} live={manip}
          sub="árvore real do pedido, a mesma que o Groot2 vê: recolher (sair da base, aproximar-se, buscar, até 3 tentativas de pegada) → descartar ou entregar" />
      )}
      {nav && nav.tree && (
        <div className="navbox nav">
          <h3>Navegação · Nav2 <code>bt_navigator</code> · {nav.which === 'navigate_to_pose' ? 'NavigateToPose' : 'NavigateThroughPoses'}
            <span className={`navst ${st}`}>{TXT[st]}</span>
            <button type="button" className="mini" onClick={() => setFit(!fit)}>{fit ? '⤢ tamanho real' : '⤡ ajustar à largura'}</button>
            <small>navigate_to_pose_w_replanning_and_recovery.xml, com a granularidade do guia do Nav2: classe, nome da
              instância e portas de cada nó. Usado por qualquer tarefa que navegue: ir a um lugar, recolher, limpar, base de carga.</small>
          </h3>
          <Nav2Tree tree={nav.tree} status={nav.status} fit={fit} />
        </div>
      )}
    </section>
  );
}
