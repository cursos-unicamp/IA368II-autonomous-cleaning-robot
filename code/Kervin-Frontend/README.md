# Kervin-Frontend · painel de árvores do SAM (React + Vite)

Duas seções: **Biblioteca** (persistente: cresce a cada tarefa nova, uma tarefa repetida só acende seus
quadros) e **Pedido atual** (efêmera: a árvore deste pedido com seus estados ao vivo; fica visível até o
próximo). Aba **Resumo**: orquestrador vs planejador, versões A/B e quem faz o quê.

```bash
npm install
npm run dev        # http://localhost:5173 → conecta-se ao Kervin-Backend em http://localhost:8765
npm run build      # dist/ (servido pelo backend em / e publicado na Vercel em /panel/)
```

- Sem backend, roda um **demo no navegador** com o mesmo fluxo e os mesmos eventos (`src/demo/engine.js`;
  `src/demo/catalog.json` é exportado de `Kervin-Backend/kervin_bt/catalog.py`).
- `?api=http://IP:8765` outro backend · `?demo` força o demo · `?autoplay` dispara os 8 pedidos de exemplo ·
  `#resumen` abre o resumo.

| Arquivo | O quê |
|---|---|
| `src/App.jsx` | abas, conexão, ações |
| `src/state.js` | reducer de eventos (`snapshot`, `request`, `branch`, `library`, `mission`, `status`, `log`, `done`) |
| `src/connection.js` | WebSocket + REST com o backend, ou demo local |
| `src/components/LibraryPane.jsx` | biblioteca (EM TESTE / ✚ NOVA, usos, argumentos, linhas acesas) |
| `src/components/MissionPane.jsx` | árvore do pedido em SVG + registro |
| `src/components/Summary.jsx` | resumo para a apresentação |
