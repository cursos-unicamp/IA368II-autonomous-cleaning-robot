import React from 'react';

// Resumo para a apresentação: o que o orquestrador raciocina e o que a biblioteca de árvores economiza.
export default function Summary() {
  return (
    <article className="summary">
      <p className="kicker">Resumo</p>
      <h2 className="big">Dois LLM diferentes em um pedido</h2>
      <p className="lead">
        A biblioteca de árvores <b>não</b> tira trabalho do orquestrador: ele continua raciocinando em cada pedido.
        O que ela economiza são as chamadas ao <b>planejador de árvores</b>, que só trabalha quando a tarefa é nova.
      </p>

      <div className="tablewrap">
        <table>
          <thead>
            <tr><th></th><th className="c-orq">Orquestrador <small>(nosso agente principal)</small></th>
              <th className="c-plan">Planejador de árvores <small>(versão B)</small></th></tr>
          </thead>
          <tbody>
            <tr><th>O que raciocina</th><td>O que a pessoa quer, como responder e qual tool chamar</td>
              <td>Como montar a subárvore de uma tarefa <b>nova</b> com as primitivas do SAM</td></tr>
            <tr><th>Quando é chamado?</th><td><b>Em cada pedido</b></td>
              <td>Só se a tarefa não estiver na biblioteca</td></tr>
            <tr><th>A biblioteca economiza chamadas dele?</th><td className="no">Não</td>
              <td className="yes">Sim: se o ramo existe, ele não é chamado</td></tr>
          </tbody>
        </table>
      </div>

      <h3>Exemplo: «SAM, limpe a mesa» pela segunda vez</h3>
      <div className="cards">
        <div className="card orq"><b>Orquestrador</b><p>Raciocina igual à primeira vez (“quer que eu limpe a mesa →
          <code>clear_surface(mesa)</code>”) e conversa.</p><p className="num">1 chamada, como sempre</p></div>
        <div className="card plan"><b>Planejador</b><p>O ramo <code>LimparSuperficie</code> já está na
          biblioteca: ele não é chamado.</p><p className="num">0 chamadas: aí está a economia</p></div>
      </div>

      <h3>Duas versões do sistema de árvores</h3>
      <div className="tablewrap">
        <table>
          <thead><tr><th></th><th>A · Observador</th><th>B · Memória ativa</th></tr></thead>
          <tbody>
            <tr><th>O que faz</th><td>Observa cada pedido, registra a árvore executada e faz a biblioteca crescer sem repetir</td>
              <td>Além disso executa a partir da biblioteca: reutiliza e só pede um ramo novo se não existir</td></tr>
            <tr><th>Mexe no orquestrador?</th><td>Não</td><td>Não (fica entre a tool e a execução)</td></tr>
            <tr><th>Muda o que o robô faz?</th><td>Não: é monitoramento e memória</td><td>Sim: reutiliza e economiza chamadas ao planejador</td></tr>
            <tr><th>No Kervin-Backend</th><td><code>KERVIN_MODE=observador</code> (escuta o ROS 2, não publica)</td>
              <td><code>KERVIN_MODE=simulador</code> hoje; com o robô, trabalho futuro</td></tr>
          </tbody>
        </table>
      </div>

      <h3>Quem faz o quê</h3>
      <div className="tablewrap">
        <table>
          <thead><tr><th>Papel</th><th>LLM ou código?</th><th>Por quê</th></tr></thead>
          <tbody>
            <tr><th>Entender o pedido</th><td>Orquestrador (regras + Gemini)</td><td>Já existe: <code>intents.py</code> e as tools do Gemini</td></tr>
            <tr><th>Buscar na biblioteca</th><td>Código</td><td>Comparar assinaturas (intenção + argumento) é exato, instantâneo e grátis</td></tr>
            <tr><th>Criar um ramo novo</th><td>LLM planejador</td><td>A única coisa que exige raciocinar: montar a tarefa com as primitivas</td></tr>
            <tr><th>Validá-lo</th><td>Código</td><td>Que não entre uma ação que o SAM não tem nem se quebre uma pré-condição</td></tr>
            <tr><th>Executar</th><td>py_trees / o robô</td><td>Já existe (<code>fetch_tree.py</code>, Nav2, autodock…)</td></tr>
            <tr><th>Aprovar e salvar</th><td>Monitor (2.º agente) + código</td><td>Só entra o que terminou em SUCCESS; o LLM explica, não se avalia a si mesmo</td></tr>
          </tbody>
        </table>
      </div>
      <p className="note">Atenção: hoje algumas ordens simples são resolvidas com regras (<code>intents.py</code>) sem chamar o Gemini.
        Esse atalho já existia e não é uma contribuição da biblioteca de árvores.</p>
    </article>
  );
}
