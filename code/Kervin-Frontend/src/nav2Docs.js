// O que faz cada nó da árvore de navegação do Nav2, segundo o guia oficial
// "Detailed Behavior Tree Walkthrough" (docs.nav2.org, Jazzy) e a referência de nós BT do Nav2.
export const NAV2_DOC = {
  MainTree: 'Árvore que o bt_navigator executa para a ação NavigateToPose (navigate_to_pose_w_replanning_and_recovery.xml).',
  NavigateRecovery: 'RecoveryNode raiz. Filho 1 = navegar; se devolve FAILURE, roda o filho 2 (recuperações do sistema) e tenta navegar de novo, até number_of_retries = 6 vezes. SUCCESS assim que o filho 1 chega à meta.',
  NavigateWithReplanning: 'PipelineSequence (subárvore de navegação): escolhe controlador e planejador, calcula o caminho e o segue. Diferente de Sequence, volta a dar "tick" nos filhos anteriores enquanto o último roda: assim o caminho é recalculado enquanto o robô avança.',
  ControllerSelector: 'Escolhe qual plugin de controlador usar (por padrão FollowPath, aqui MPPI) lendo o tópico controller_selector; deixa-o no blackboard como {selected_controller}.',
  PlannerSelector: 'Escolhe qual plugin de planejador usar (por padrão GridBased) lendo o tópico planner_selector; deixa-o em {selected_planner}.',
  RateController: 'Decorador: deixa passar o tick para o filho no máximo hz = 1.0 vezes por segundo. Replaneja a 1 Hz para não sobrecarregar o planner_server.',
  ComputePathToPose: 'RecoveryNode (number_of_retries = 1) que envolve a ação ComputePathToPose: se falhar ao calcular o caminho, tenta sua recuperação de contexto (limpar o costmap global) e repete uma vez.',
  'ComputePathToPose·action': 'Ação do planner_server: calcula o caminho da pose atual até {goal} com {selected_planner} e o deixa em {path}. Se falhar, escreve o código em {compute_path_error_code}.',
  FollowPath: 'RecoveryNode (number_of_retries = 1) que envolve a ação FollowPath: se o controlador falhar, limpa o costmap local e repete uma vez.',
  'FollowPath·action': 'Ação do controller_server: segue {path} com {selected_controller} (MPPI no SAM) publicando velocidades. Fica RUNNING até chegar; se travar, erro em {follow_path_error_code}.',
  WouldAPlannerRecoveryHelp: 'Condição: o código de erro do planejador é dos que uma recuperação pode resolver? Se não, não vale a pena limpar costmaps.',
  WouldAControllerRecoveryHelp: 'Condição: o erro do controlador é dos que uma recuperação pode resolver?',
  'ClearGlobalCostmap-Context': 'Recuperação de contexto do planejador: apaga o costmap global (global_costmap/clear_entirely_global_costmap).',
  'ClearLocalCostmap-Context': 'Recuperação de contexto do controlador: apaga o costmap local (local_costmap/clear_entirely_local_costmap).',
  RecoveryFallback: 'ReactiveFallback: em cada tick verifica primeiro GoalUpdated; se chegou uma meta nova, corta as recuperações e devolve SUCCESS para navegar até a meta nova.',
  GoalUpdated: 'Condição: SUCCESS se a meta mudou (chegou um goal novo para a ação).',
  RecoveryActions: 'RoundRobin: cada vez que entra, tenta A PRÓXIMA recuperação da lista (limpar costmaps → Spin → Wait → BackUp → …). Se uma tiver sucesso, tenta navegar de novo.',
  ClearingActions: 'Sequence: limpa o costmap local e depois o global.',
  'ClearLocalCostmap-Subtree': 'Recuperação do sistema: apaga o costmap local.',
  'ClearGlobalCostmap-Subtree': 'Recuperação do sistema: apaga o costmap global.',
  Spin: 'Ação do behavior_server: gira no lugar spin_dist = 1.57 rad (90°) para ver de novo ao redor.',
  Wait: 'Ação do behavior_server: espera wait_duration = 5 s (por exemplo, que uma pessoa saia do caminho).',
  BackUp: 'Ação do behavior_server: recua backup_dist = 0.30 m a 0.15 m/s para sair de um travamento.',
  Sequence: 'Sequence: executa os filhos em ordem; FAILURE assim que um falha, SUCCESS se todos terminam bem.',
  Fallback: 'Fallback: tenta os filhos em ordem até que um dê SUCCESS. Aqui: alguma recuperação (de controlador ou de planejador) poderia ajudar?',
  RemovePassedGoals: 'Remove da lista as metas intermediárias que o robô já passou (NavigateThroughPoses).',
  ComputePathThroughPoses: 'Calcula um caminho que passa por todas as metas {goals} (NavigateThroughPoses).',
};

export function nav2Doc(n) {
  if (!n) return '';
  if (n.kind === 'main') return NAV2_DOC.MainTree;
  if (n.kind === 'action' && (n.cls === 'ComputePathToPose' || n.cls === 'FollowPath') && !n.name)
    return NAV2_DOC[`${n.cls}·action`];
  return NAV2_DOC[n.name] || NAV2_DOC[n.cls] || `${n.cls}: nó do Nav2.`;
}
