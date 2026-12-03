// Estado del panel. Todos los cambios llegan como eventos (del backend por WebSocket o del demo local):
// snapshot · library · request · branch · mission · status · log · done

export const initialState = {
  conn: 'conectando',          // conectando | backend | demo
  mode: '',                    // simulador | observador | demo en el navegador
  planner: '',
  library: { order: [], branches: {}, stats: { requests: 0, reused: 0, planner_calls: 0 } },
  req: null,                   // petición actual (efímera)
  tree: null,
  status: {},
  log: [],
  result: null,
  born: null,                  // {intent, state} rama creada en esta petición
  nav: null,                   // árbol de Nav2 en vivo {which, tree, status}
  manip: null,                 // árbol de sam_fetch (manipulación) en vivo {tree, status}
};

export function reducer(s, ev) {
  switch (ev.t) {
    case 'conn':
      return { ...s, conn: ev.conn };
    case 'snapshot': {
      const c = ev.current || {};
      return {
        ...s, library: ev.library, mode: ev.mode, planner: ev.planner,
        req: c.request || null, tree: c.tree || null, status: c.status || {}, log: c.log || [],
        result: c.result || null, born: c.branch || null, nav: ev.nav || null, manip: ev.manip || null,
      };
    }
    case 'library':
      return { ...s, library: ev.library };
    case 'request':
      return { ...s, req: ev, tree: null, status: {}, log: [], result: null, born: null };
    case 'branch':
      return { ...s, born: { intent: ev.intent, state: ev.state } };
    case 'mission':
      return { ...s, tree: ev.tree, status: {} };
    case 'status':
      return { ...s, status: { ...s.status, [ev.id]: ev.s } };
    case 'log':
      return { ...s, log: [...s.log.slice(-199), ev] };
    case 'done':
      return { ...s, result: ev };
    case 'nav':
      return { ...s, nav: { ...ev.nav, status: { ...(ev.nav.status || {}) } } };
    case 'navstatus':
      return s.nav ? { ...s, nav: { ...s.nav, status: { ...s.nav.status, [ev.id]: ev.s } } } : s;
    case 'navresult':
      return s.nav ? { ...s, nav: { ...s.nav, result: ev.result } } : s;
    case 'manip':
      return { ...s, manip: { ...ev.manip, status: { ...(ev.manip.status || {}) } } };
    case 'manipstatus':
      return s.manip ? { ...s, manip: { ...s.manip, status: { ...s.manip.status, ...ev.status } } } : s;
    default:
      return s;
  }
}

// Qué filas de la biblioteca encender: se deriva del árbol de la petición y sus estados.
export function libraryMarks(tree, status) {
  const lit = new Set(), used = new Set(), bad = new Set();
  const walk = n => {
    const st = status[n.id];
    if (n.ref && st) {
      used.add(n.ref);
      if (st === 'running') lit.add(n.ref);
      if (st === 'failure') bad.add(n.ref);
    }
    n.kids.forEach(walk);
  };
  if (tree) walk(tree);
  return { lit, used, bad };
}
