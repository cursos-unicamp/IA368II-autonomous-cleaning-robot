# pepper_app

App Flutter para controlar e interagir com o Pepper (simulado no Gazebo) pelo celular.
Conversa com `bridge/pepper_bridge.py`, um nó ROS 2 que serve HTTP na porta 8080.

Abas:

- **Câmera & Controle**: câmera frontal (normal, com YOLO ou inferior), direcional, cabeça, telemetria.
- **Chat Pepper**: texto ou voz → Gemini 3.5 Flash (Vertex AI) com a imagem da câmera e
  ferramentas para mover a base e a cabeça, e para ir a um lugar com nome do museu
  ("vamos até a mesa", "corre até a entrada", "volte ao início": `go_to_place` → `place_navigator`
  → Nav2; os lugares estão em `pepper_museum/maps/museum_places.yaml`). Ao chegar, "Cheguei a…"
  aparece sozinho no chat (o app o atualiza a cada 2 s); "pare" cancela.
- **Visitante**: o mesmo microfone, mas quem fala é "um visitante do museu". A frase vai para
  `/pepper/visitor_call`: `visitor_approach` procura com a câmera a pessoa parada mais próxima,
  aproxima-se a ~1 m com o Nav2 e fica de frente (corpo e cabeça). Depois conversa com ela (Gemini como
  guia) até que o visitante agradeça ou se despeça. Precisa de `visitors_demo.launch.py`.

```bash
# PC: bridge (e voice_listener para a voz)
source /opt/ros/jazzy/setup.bash && source ~/pepper_ws/install/setup.bash
python3 pepper_app/bridge/pepper_bridge.py
ros2 run pepper_visitors voice_listener --ros-args -p source:=topic

# App (os ícones novos precisam de --no-tree-shake-icons)
flutter build apk --release --split-per-abi --target-platform android-arm64 --no-tree-shake-icons
flutter build linux --release --no-tree-shake-icons   # desktop, para testar sem emulador
```

Endpoints do bridge: `GET /stream/{front,bottom,yolo}`, `/snapshot/front`, `/api/status` (com `place_status`),
`/api/chat`, `/api/visitor`; `POST /api/cmd_vel`, `/api/head`, `/api/say`, `/api/chat`,
`/api/voice` (WAV → texto), `/api/visitor_voice` (WAV → texto → `/pepper/visitor_call`, ou durante a
conversa → resposta do Gemini), `/api/visitor_end` (encerra a conversa).

Configuração do Gemini em `.env` (raiz do projeto, fora do git). Detalhes no `CLAUDE.md`
do projeto.
