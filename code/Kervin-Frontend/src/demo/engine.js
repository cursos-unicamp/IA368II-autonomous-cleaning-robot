// Demo en el navegador (sin backend): el mismo flujo que Kervin-Backend en modo simulador con planificador de
// plantillas, emitiendo los mismos eventos. La biblioteca se guarda en localStorage. catalog.json se exporta del
// backend (kervin_bt/catalog.py), así las ramas son idénticas.
import CAT from './catalog.json';
import NAV from './nav2_tree.json';

const KEY = 'kervin_demo_biblioteca_v2';   // v2: nomes em português
const FAIL = { 'Pegar(botella_cama_1)': 1 };
const CONTROL = { secuencia: 'seq', fallback: 'fb', reintentar: 'retry', por_cada_objeto: 'each' };
const LEAF = { accion: 'act', condicion: 'cond' };
const empty = () => ({ order: [], branches: {}, stats: { requests: 0, reused: 0, planner_calls: 0 } });
const sleep = ms => new Promise(r => setTimeout(r, ms));

const ty = n => CONTROL[n.tipo] || LEAF[n.tipo] || 'act';
function label(n, subst) {
  if (n.tipo === 'secuencia') return 'Sequência';
  if (n.tipo === 'fallback') return 'Fallback';
  if (n.tipo === 'reintentar') return `Repetir ×${n.intentos || 3}`;
  if (n.tipo === 'por_cada_objeto') return 'ParaCadaObjeto';
  const args = (n.args || []).map(subst).join(', ');
  if (n.tipo === 'condicion') return args ? `${n.primitiva}(${args})?` : `${n.primitiva}?`;
  return `${n.primitiva}(${args})`;
}
function display(root) {
  const subst = a => (a.startsWith('{') ? `‹${a.slice(1, -1)}›` : a);
  const conv = (n, k) => ({ k, label: label(n, subst), ty: ty(n), kids: (n.hijos || []).map((c, i) => conv(c, `${k}.${i}`)) });
  return (root.hijos || []).map((c, i) => conv(c, String(i)));
}
let nid = 0;
function expand(root, intent, lbl, param, arg, objects, planner) {
  const mk = (l, t, ref, kids = [], extra = {}) => ({ id: `d${nid++}`, label: l, ty: t, ref, kids, ...extra });
  const conv = (n, path, obj) => {
    const subst = a => (a === '{obj}' ? obj || 'objeto' : a === `{${param}}` ? arg : a);
    const ref = `${intent}/${path}`;
    if (n.tipo === 'por_cada_objeto')
      return (objects.length ? objects : ['objeto']).map(o =>
        mk(`Objeto: ${o}`, 'seq', ref, n.hijos.flatMap((c, i) => conv(c, `${path}.${i}`, o))));
    const kids = (n.hijos || []).flatMap((c, i) => conv(c, `${path}.${i}`, obj));
    return [mk(label(n, subst), ty(n), ref, kids, { intentos: n.intentos || 3 })];
  };
  return mk('Pedido', 'seq', null, [
    mk(`Entender: ${planner}`, 'cond', null),
    mk(`${lbl}(${arg})`, 'sub', intent, (root.hijos || []).flatMap((c, i) => conv(c, String(i)))),
    mk('Responder (voz)', 'act', null),
  ]);
}

const PLACES = { quarto: 'dormitorio', cozinha: 'cocina', banheiro: 'bano', 'sala de jantar': 'comedor' };
// Frases em português ou em espanhol (igual a kervin_bt/nlu.py)
export function parse(text) {
  const s = text.toLowerCase();
  const m = s.match(/sala de jantar|dormitorio|habitaci[oó]n|cuarto|quarto|cozinha|cocina|banheiro|sala|comedor|ba[ñn]o|entrada|recibidor/);
  const place = m ? PLACES[m[0]] || m[0] : null;
  if (/carg|carreg|enchuf|tomada|\bbase\b/.test(s)) return ['charge', 'base'];
  if (/tr[aá]e|traga|traz|dame|me d[aê]|alc[aá]nza|ll[eé]vame|leve/.test(s)) { const o = s.match(/botella|garrafa|banana|manzana|ma[çc][ãa]|lata|vaso|copo/); return ['bring_object', o ? o[0] : 'objeto']; }
  if (/sof[aá]/.test(s)) return ['clear_surface', 'sofa'];
  if (s.includes('cama')) return ['clear_surface', 'cama'];
  if (s.includes('mesa')) return ['clear_surface', 'mesa_cocina'];
  if (/casa|barre|aspira|piso|varr|ch[aã]o/.test(s)) return ['clean_area', 'casa'];
  if (/limp/.test(s) && place) return ['clean_area', place];
  if (place) return ['go_to_place', place];
  return null;
}
const norm = a => { const x = String(a || '').trim().toLowerCase(); return CAT.aliases[x] || x.replace(/ /g, '_') || '-'; };

export function createDemo(dispatch) {
  let lib;
  try { lib = JSON.parse(localStorage.getItem(KEY)) || empty(); } catch (_) { lib = empty(); }
  if (!lib.branches) lib = empty();
  const save = () => { try { localStorage.setItem(KEY, JSON.stringify(lib)); } catch (_) {} };
  const pub = () => ({
    order: [...lib.order], stats: { ...lib.stats },
    branches: Object.fromEntries(lib.order.map(i => { const b = lib.branches[i]; return [i, { ...b, root: undefined, steps: display(b.root) }]; })),
  });
  const emit = ev => dispatch(ev);
  const log = (m, c) => emit({ t: 'log', m, c, ts: Date.now() / 1000 });
  const pushLib = () => { save(); emit({ t: 'library', library: pub() }); };

  // Simulación del árbol de Nav2 (bt_navigator) en cada desplazamiento: mismas transiciones que publica Nav2.
  const N = (name, i = 0) => (NAV.by_name[name] || [])[i];
  async function simNav(withRecovery) {
    const tree = NAV.tree;
    emit({ t: 'nav', nav: { which: 'navigate_to_pose', tree, status: {} } });
    const set = async (pairs, ms = 0) => { for (const [id, st] of pairs) if (id) emit({ t: 'navstatus', id, s: st }); if (ms) await sleep(ms); };
    await set([[tree.kids[0].id && N('NavigateRecovery'), 'running'], [tree.id, 'running'], [N('NavigateWithReplanning'), 'running'],
      [N('ControllerSelector'), 'success'], [N('PlannerSelector'), 'success'], [N('RateController'), 'running'],
      [N('ComputePathToPose', 0), 'running'], [N('ComputePathToPose', 1), 'running']], 600);
    await set([[N('ComputePathToPose', 1), 'success'], [N('ComputePathToPose', 0), 'success'], [N('RateController'), 'success'],
      [N('FollowPath', 0), 'running'], [N('FollowPath', 1), 'running']], 900);
    if (withRecovery) {          // el controlador se traba: recuperación de contexto (limpiar el costmap local) y reintento
      log('Nav2: FollowPath falhou (travado) → WouldAControllerRecoveryHelp → limpar o costmap local e tentar de novo', 'bad');
      await set([[N('FollowPath', 1), 'failure'], [N('WouldAControllerRecoveryHelp', 0), 'success'], [N('ClearLocalCostmap-Context'), 'running']], 600);
      await set([[N('ClearLocalCostmap-Context'), 'success'], [N('FollowPath', 1), 'running']], 700);
    }
    await set([[N('RateController'), 'running'], [N('ComputePathToPose', 0), 'running'], [N('ComputePathToPose', 1), 'running']], 350);
    await set([[N('ComputePathToPose', 1), 'success'], [N('ComputePathToPose', 0), 'success'], [N('RateController'), 'success']], 900);
    await set([[N('FollowPath', 1), 'success'], [N('FollowPath', 0), 'success'], [N('NavigateWithReplanning'), 'success'],
      [N('NavigateRecovery'), 'success'], [tree.id, 'success']]);
    emit({ t: 'navresult', result: 'success' });
  }
  let recoveryOnce = false;

  async function tick(n, fails, trace) {
    emit({ t: 'status', id: n.id, s: 'running' });
    let ok = true;
    if (n.ty === 'seq' || n.ty === 'sub') { for (const k of n.kids) if (!(await tick(k, fails, trace))) { ok = false; break; } }
    else if (n.ty === 'fb') { ok = false; for (const k of n.kids) if (await tick(k, fails, trace)) { ok = true; break; } }
    else if (n.ty === 'retry') {
      ok = false; let i = 0;
      for (i = 1; i <= n.intentos; i++) {
        if (await tick(n.kids[0], fails, trace)) { ok = true; break; }
        log(`${n.kids[0].label}: falhou a tentativa ${i}/${n.intentos}, tenta de novo`, 'bad'); await sleep(300);
      }
      if (i > 1) trace.retries.push(`${n.kids[0].label} (${i - 1})`);
    } else if (/^(IrPara|PercorrerFaixas)/.test(n.label)) {
      const rec = !recoveryOnce && n.label === 'IrPara(cama)';
      if (rec) recoveryOnce = true;
      await simNav(rec);
    } else {
      await sleep(n.ty === 'cond' ? 350 : 700);
      if (fails[n.label] > 0) { fails[n.label]--; ok = false; }
    }
    emit({ t: 'status', id: n.id, s: ok ? 'success' : 'failure' });
    return ok;
  }

  async function handle(text) {
    const p = parse(text);
    if (!p) { log(`Não entendi “${text}” (tente com mesa, sofá, cama, casa, carregar, um lugar ou trazer algo)`, 'bad'); return; }
    const [intent, arg0] = p, arg = norm(arg0), meta = CAT.intents[intent];
    const b0 = lib.branches[intent];
    const mode = !b0 ? 'new' : b0.args[arg] ? 'reuse' : 'variant';
    emit({ t: 'request', text, intent, arg, mode, source: 'panel', ts: Date.now() / 1000 });
    log(`Pedido “${text}” → assinatura ${intent}(${arg})`);
    await sleep(400);
    let calls = 0;
    if (mode === 'new') {
      calls = 1;
      log(`Planejador (modelo, sem LLM) monta o ramo de '${intent}'`, 'llm'); await sleep(900);
      log('Validador: cada nó é uma primitiva do SAM e cumpre suas pré-condições ✔', 'ok'); await sleep(300);
      lib.branches[intent] = { intent, label: meta.label, param: meta.param, doc: meta.doc, root: CAT.templates[intent],
        source: 'plantilla', state: 'prueba', args: {}, uses: 0, ok: 0, fail: 0 };
      lib.order.push(intent);
      emit({ t: 'branch', intent, state: 'prueba' });
    } else log(mode === 'variant'
      ? `O ramo ${b0.label} já existe: é reutilizado com “${arg}” (0 chamadas ao planejador)`
      : 'Assinatura já vista: o ramo é reutilizado tal como está (0 chamadas ao planejador)', 'ok');
    const b = lib.branches[intent];
    lib.stats.requests++; lib.stats.planner_calls += calls; if (mode !== 'new') lib.stats.reused++;
    b.uses++; b.args[arg] = (b.args[arg] || 0) + 1;
    pushLib();
    const tree = expand(b.root, intent, b.label, b.param, arg, CAT.surfaceObjects[arg] || [], mode === 'new' ? 'modelo' : 'biblioteca');
    emit({ t: 'mission', tree });
    const trace = { retries: [] };
    const ok = await tick(tree, { ...FAIL }, trace);
    b[ok ? 'ok' : 'fail']++;
    if (trace.retries.length) log('Monitor: houve novas tentativas em ' + trace.retries.join(', '), 'bad');
    if (b.state === 'prueba' && ok) {
      b.state = 'aprobada';
      log(`Monitor: ${b.label} terminou em SUCCESS → aprovado e salvo na biblioteca`, 'ok');
      emit({ t: 'branch', intent, state: 'aprobada' });
    } else log(`Monitor: ramo ${b.label} ${b.state === 'aprobada' ? 'aprovado' : 'em teste'}; resultado ${ok ? 'SUCCESS' : 'FAILURE'} registrado`, ok ? 'ok' : 'bad');
    pushLib();
    emit({ t: 'done', ok, ts: Date.now() / 1000 });
  }

  let chain = Promise.resolve();
  return {
    start: () => emit({ t: 'snapshot', library: pub(), current: null, mode: 'demo en el navegador', planner: 'plantilla' }),
    request: text => { chain = chain.then(() => handle(text)); return chain; },
    clear: () => { lib = empty(); pushLib(); },
    xml: async () => {
      const node = (n, pad) => {
        if (n.tipo === 'reintentar') return `${pad}<RetryUntilSuccessful num_attempts="${n.intentos || 3}">\n${n.hijos.map(k => node(k, pad + '  ')).join('')}${pad}</RetryUntilSuccessful>\n`;
        if (n.hijos) { const tag = n.tipo === 'fallback' ? 'Fallback' : 'Sequence'; const nm = n.tipo === 'por_cada_objeto' ? ' name="ParaCadaObjeto"' : '';
          return `${pad}<${tag}${nm}>\n${n.hijos.map(k => node(k, pad + '  ')).join('')}${pad}</${tag}>\n`; }
        const args = (n.args || []).map((a, j) => ` arg${j}="${a}"`).join('');
        return `${pad}<${n.tipo === 'condicion' ? 'Condition' : 'Action'} ID="${n.primitiva}"${args}/>\n`;
      };
      let x = '<?xml version="1.0" encoding="UTF-8"?>\n<root BTCPP_format="4" main_tree_to_execute="SAM">\n  <BehaviorTree ID="SAM">\n    <Fallback name="PorIntencao">\n';
      lib.order.forEach(i => { x += `      <SubTree ID="${lib.branches[i].label}"/>\n`; });
      x += '    </Fallback>\n  </BehaviorTree>\n';
      lib.order.forEach(i => { x += `  <BehaviorTree ID="${lib.branches[i].label}">\n${node(lib.branches[i].root, '    ')}  </BehaviorTree>\n`; });
      return x + '</root>\n';
    },
  };
}
