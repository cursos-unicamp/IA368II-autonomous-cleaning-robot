# Kervin-Backend · sistema de árvores de comportamento do SAM

Recebe a decisão do **orquestrador** (a tool que ele escolheu + seu argumento), monta ou reutiliza o ramo da árvore,
executa-o (simulador) ou observa o robô (ROS 2), e um **agente monitor** decide se um ramo novo entra na
**biblioteca persistente**. O orquestrador não é alterado: continua raciocinando a cada pedido.

```
orquestador (Gemini, igual a hoje) ──tool + argumento──► Kervin-Backend
   ① assinatura = intenção + argumento normalizado      (código)
   ② está na biblioteca?  sim → reutiliza (0 chamadas ao planejador)
   ③ não → o planejador propõe o ramo                   (Gemini ou modelo)
   ④ validador: primitivas, argumentos, pré/pós         (código; se falhar, devolve ao LLM)
   ⑤ executa (simulador) / observa o robô (ROS 2)
   ⑥ monitor: SUCCESS → "aprovada"; falhas sem sucesso → "rejeitada"   (2.º agente, opcional com Gemini)
   ⑦ biblioteca JSON sem duplicatas → painel (WebSocket)
```

## Iniciar

```bash
./run.sh                          # http://localhost:8765  (painel + API)
KERVIN_PLANNER=llm ./run.sh       # planejador = Gemini 3.5 Flash via Vertex (ADC do gcloud, .env do projeto)
KERVIN_MONITOR_LLM=1 ./run.sh     # o monitor também pede ao Gemini uma explicação de cada execução
KERVIN_MODE=observador ./run.sh   # versão A: escuta /pepper/fetch, /pepper/go_to, /pepper/clean_cmd,
                                  # /pepper/dock_cmd e seus *_status. Não publica nada.
```

Outras variáveis: `KERVIN_LIBRARY` (por padrão `data/biblioteca.json`), `KERVIN_SPEED` (simulador, 1.5),
`PORT` (8765).

## API

| | |
|---|---|
| `GET /api/estado` | biblioteca + pedido atual |
| `GET /api/biblioteca` · `GET /api/biblioteca.xml` | biblioteca (JSON do painel / XML BehaviorTree.CPP 4 para o Groot2) |
| `DELETE /api/biblioteca` | esvaziá-la |
| `GET /api/primitivas` | catálogo de primitivas, intenções e modelos |
| `POST /api/peticion` | `{"texto": "SAM, limpe o sofá"}` ou `{"intent": "clear_surface", "arg": "sofa"}` (só simulador) |
| `WS /ws` | eventos: `snapshot`, `request`, `branch`, `library`, `mission`, `status`, `log`, `done` |

## Arquivos (`kervin_bt/`)

| Arquivo | O quê |
|---|---|
| `catalog.py` | primitivas do SAM (pré/pós), intenções (= tools do orquestrador), modelos, apelidos |
| `trees.py` | validador determinístico, visão da biblioteca, expansão da árvore do pedido |
| `library.py` | biblioteca persistente (JSON atômico), assinaturas, estados teste/aprovada/rejeitada, XML |
| `planner.py` | planejador: Gemini com rodada de correção pelo validador, ou modelos |
| `monitor.py` | 2.º agente: veredito objetivo (SUCCESS) + opinião opcional do Gemini |
| `system.py` | fluxo de um pedido, simulador com semântica de BT, cursor do modo observador |
| `ros_adapter.py` | nó rclpy que só escuta ordens e estados do robô |
| `nlu.py` | só para o simulador: frase → intenção (no robô quem faz isso é o orquestrador) |
| `server.py` | FastAPI (REST + WebSocket) e serve `../Kervin-Frontend/dist` |

## Testado (2026-12-01)

- Simulador: 6 pedidos (mesa, cozinha, sofá, mesa de novo, cama com uma pegada que falha e é repetida,
  trazer garrafa) → 3 ramos, 3 reutilizações, 3 chamadas ao planejador; XML gerado.
- Planejador Gemini (`bring_object`): ramo válido na 1.ª rodada, 8.2 s.
- **Não testado com o robô**: o modo observador (`ros_adapter.py`) foi escrito contra os tópicos de
  `sam_fetch`, `place_navigator`, `cleaner` e `autodock`, mas não foi executado com a simulação.
