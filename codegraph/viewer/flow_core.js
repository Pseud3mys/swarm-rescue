// ============================================================================ vue locale : cœur (pur, testable)
(function (CG) {
  const { D, sIn, sOut, fIn, under, fileOfNode } = CG, CL = D.clusters;
  // ============================================================== vue locale : lire un mécanisme
  // La carte (vue d'ensemble) dit où sont les choses ; la vue locale dit comment elles marchent. On lit le squelette
  // d'une fonction (ses appels vers le dépôt dans l'ordre du source, avec les si / boucles autour) et on déplie un
  // appel sur place quand on en a besoin (lecture « au besoin », comme le font la plupart des développeurs). Une
  // classe : son état (qui écrit / lit chaque attribut) et ses méthodes dans l'ordre de lecture. Un fichier : ses
  // définitions dans l'ordre de lecture. Une boîte : ses points d'entrée, puis ses fichiers.
  const summaryOf = r => {
    if (r in CL) return CL[r].desc || "";
    if (r in D.files) return D.files[r].resume || D.files[r].doc || "";
    const S = D.symbols[r]; return S ? (S.r || S.d || "") : "";
  };
  const boxOf = r => { const F = D.files[r in D.files ? r : fileOfNode(r)]; return F ? F.path[F.path.length - 1] : null; };
  const classOf = t => { const i = t.indexOf("::"); if (i < 0) return null; const q = t.slice(i + 2); return q.includes(".") ? t.slice(0, i + 2) + q.split(".")[0] : null; };
  const methodsOf = c => (D.files[fileOfNode(c)] || { syms: [] }).syms.filter(x => x.startsWith(c + "."));
  function steps(ref) {
    if (ref in D.files) return D.files[ref].sk || [];
    const S = D.symbols[ref]; if (!S) return [];
    if (S.k === "class") { const i = D.symbols[ref + ".__init__"]; return (i && i.sk) || []; }
    return S.sk || [];
  }
  // ordre de lecture d'un ensemble de définitions : d'abord ce que le code du module appelle, puis les points
  // d'entrée (appelés de l'extérieur de l'ensemble, les plus appelés d'abord), chacun suivi en profondeur de ce qu'il
  // appelle dans l'ensemble, dans l'ordre des appels ; à la fin, ce que rien n'appelle ici.
  function readingOrder(ids, seed = []) {
    const set = new Set(ids);
    const lift = t => set.has(t) ? t : (classOf(t) && set.has(classOf(t)) ? classOf(t) : null);
    const callees = id => {
      const out = [], src = D.symbols[id] && D.symbols[id].k === "class" ? methodsOf(id) : [id];
      for (const s of src) for (const st of steps(s)) for (const t of st[4]) { const x = lift(t); if (x && x !== id && !out.includes(x)) out.push(x); }
      return out;
    };
    const ext = id => {
      const src = D.symbols[id] && D.symbols[id].k === "class" ? [id, ...methodsOf(id)] : [id];
      const who = new Set();
      for (const s of src) for (const [a] of sIn[s] || []) if (!lift(a) && !(a in D.files && seed.length && a === fileOfNode(id))) who.add(a);
      return who.size;
    };
    const out = [], seen = new Set();
    const visit = (id, why, from) => {
      if (seen.has(id)) return; seen.add(id); out.push({ id, why, from });
      for (const c of callees(id)) visit(c, "appelée par", id);
    };
    for (const st of seed) for (const t of st[4]) { const x = lift(t); if (x) visit(x, "code du module", null); }
    const entries = ids.map(id => [id, ext(id)]).filter(x => x[1] > 0).sort((a, b) => b[1] - a[1]);
    for (const [id, n] of entries) visit(id, `entrée : ${n} appelant${n > 1 ? "s" : ""} hors d'ici`, null);
    for (const id of ids) visit(id, "rien ne l'appelle ici", null);
    return out;
  }
  // état d'une classe et de sa famille (bases, mixins assemblés avec elle) : attribut -> écrivains, lecteurs
  function stateOf(c) {
    const fam = [c], add = x => { if (D.symbols[x] && !fam.includes(x)) fam.push(x); };
    for (const [b, , k] of sOut[c] || []) if (k === "i") add(b);
    for (const [a, , k] of sIn[c] || []) if (k === "i") { add(a); for (const [b, , k2] of sOut[a] || []) if (k2 === "i") add(b); }
    const st = {};
    for (const x of fam) for (const [attr, [w, r]] of Object.entries(D.symbols[x].st || {})) {
      const e = st[attr] = st[attr] || { w: [], r: [] };
      const nm = m => (x === c ? "" : D.symbols[x].n + ".") + m;
      for (const m of w) if (!e.w.includes(nm(m))) e.w.push(nm(m));
      for (const m of r) if (!e.r.includes(nm(m))) e.r.push(nm(m));
    }
    return { fam, st };
  }
  function callersOf(ref) {
    const src = D.symbols[ref] && D.symbols[ref].k === "class" ? [ref, ...methodsOf(ref)] : [ref];
    const c = {};
    for (const s of src) for (const [a, w] of sIn[s] || []) if (!src.includes(a)) c[a] = (c[a] || 0) + w;
    return Object.entries(c).sort((x, y) => y[1] - x[1]).map(x => x[0]);
  }
  // ---- ce qui entoure chaque pas du déroulé : est-il sous une condition ? dans une boucle ?
  function context(sk) {
    const open = [], out = [];
    for (const [d, kind] of sk) {
      open.length = Math.min(open.length, d);
      out.push({ cond: open.some(k => k && k !== "boucle" && k !== "avec"), loop: open.includes("boucle") });
      if (kind !== "appel" && kind !== "renvoie") open[d] = kind;
    }
    return out;
  }
  const short = (s, n) => !s ? "" : s.length > n ? s.slice(0, n - 1).replace(/\s+\S*$/, "") + "…" : s;
  // ---- schéma interne : les fonctions d'une classe (ou d'un fichier) et qui appelle qui, dans quel ordre.
  // De gauche à droite : ce qu'on appelle de l'extérieur (▶), puis ce que chaque appel déclenche ; le numéro sur une
  // flèche est le rang de l'appel dans le code de l'appelant, pointillé = sous une condition, ↻ = dans une boucle.
  // Pour une classe, les méthodes de sa famille (bases, mixins) qu'elle appelle directement sont ajoutées dans leur cadre.
  function innerGraph(ref, cap = 60) {
    const S = D.symbols[ref], isFile = ref in D.files;
    const cls = !isFile && S ? (S.k === "class" ? ref : classOf(ref)) : null;
    const f = isFile ? ref : fileOfNode(ref);
    let ids = cls ? methodsOf(cls) : (D.files[f] ? D.files[f].syms.filter(s => D.symbols[s].k !== "class") : []);
    const own = new Set(ids), fam = new Set(cls ? stateOf(cls).fam : []);
    const extra = [];
    if (cls) for (const s of ids) for (const st of steps(s)) for (const t of st[4]) {
      const k = classOf(t);
      if (k && k !== cls && fam.has(k) && D.symbols[t] && !own.has(t) && !extra.includes(t)) extra.push(t);
    }
    const all = [...ids, ...extra].slice(0, cap), set = new Set(all), hidden = ids.length + extra.length - all.length;
    const callers = s => (sIn[s] || []).filter(([a, , k]) => k !== "i" && !set.has(a)).map(x => x[0]);
    const nodes = [], edges = [];
    for (const s of all) {
      const sk = steps(s), ctx = context(sk);
      let k = 0;
      sk.forEach((st, i) => {
        const tg = st[4].filter(t => set.has(t) && t !== s);
        if (!tg.length) return;
        k++;
        for (const t of tg) {
          const id = s + ">" + t;
          if (edges.some(e => e.id === id)) continue;
          edges.push({ id, source: s, target: t, w: 1.4, n: k + (ctx[i].loop ? " ↻" : ""),
                       cls: (ctx[i].cond ? "cond" : "") + (ctx[i].loop ? " loop" : "") });
        }
      });
    }
    // une fonction : seulement son mécanisme (ce qui la déclenche ici, elle, ce qu'elle appelle et le niveau suivant)
    let keepIds = all;
    if (S && S.k !== "class" && !isFile && set.has(ref)) {
      const keep = new Set([ref]);
      let front = [ref];
      for (let d = 0; d < 2; d++) {                  // deux niveaux s'ils tiennent en 20 cases, sinon les appels directs
        const nx = [];
        for (const s of front) for (const e of edges) if (e.source === s && !keep.has(e.target) && !nx.includes(e.target)) nx.push(e.target);
        if (d > 0 && keep.size + nx.length > 20) break;
        nx.forEach(x => keep.add(x));
        front = nx;
      }
      for (const e of edges) if (e.target === ref) keep.add(e.source);
      keepIds = all.filter(s => keep.has(s));
      for (let i = edges.length - 1; i >= 0; i--) if (!keep.has(edges[i].source) || !keep.has(edges[i].target)) edges.splice(i, 1);
    }
    // cases dans l'ordre des appels (en profondeur depuis les entrées) : ELK garde cet ordre de haut en bas.
    // Pas de cadres de classe (ils déforment la mise en page) : une méthode de la famille porte sa classe en petit.
    const ext = {}; for (const s of keepIds) ext[s] = callers(s).length;
    const order = [], seen = new Set();
    const visit = s => {
      if (seen.has(s)) return; seen.add(s); order.push(s);
      for (const e of edges.filter(e => e.source === s).sort((a, b) => parseInt(a.n) - parseInt(b.n))) visit(e.target);
    };
    for (const e of edges) if (e.target === ref) visit(e.source);
    for (const s of keepIds) if (ext[s] && own.has(s)) visit(s);
    for (const s of keepIds) visit(s);
    for (const s of order) {
      const entry = ext[s] > 0 && own.has(s), p = classOf(s);
      const lab = (entry ? "▶ " : "") + D.symbols[s].n + (cls && p && p !== cls ? "\n" + D.symbols[p].n : "");
      nodes.push(Object.assign(CG.node(s, lab, { minW: 60 }), { ref: s, kind: s === ref ? "center" : !own.has(s) ? "fam" : entry ? "entry" : "fn",
                                                               color: CG.color[D.files[fileOfNode(s)].g] || "#9aa3b2", ext: ext[s] }));
    }
    return { mode: "layers", nodes, edges, hidden, ids: order };
  }
  // ---- de quoi l'objet est fait : les attributs créés dans __init__ à partir d'une classe du dépôt
  function components(c) {
    const init = D.symbols[c + ".__init__"], out = [];
    for (const [, , text, line, tg] of (init && init.sk) || []) {
      const m = /^self\.(\w+)\s*(?::[^=]+)?=/.exec(text);
      if (!m || out.some(o => o.attr === m[1])) continue;
      const t = tg.find(x => D.symbols[x] && D.symbols[x].k === "class") || tg[0];
      if (t) out.push({ attr: m[1], ref: t, line });
    }
    return out;
  }
  // ---- l'état qui relie des méthodes : écrit dans l'une (hors __init__), lu ou réécrit dans une autre. C'est le flux
  // caché d'une classe : ce que le schéma des appels ne montre pas.
  function sharedState(c) {
    const { st } = stateOf(c);
    return Object.entries(st).map(([attr, e]) => ({ attr, w: e.w, r: e.r.filter(m => !e.w.includes(m)), n: new Set([...e.w, ...e.r]).size }))
      .filter(x => x.n >= 2 && x.w.some(m => !/__init__$/.test(m)))
      .sort((a, b) => b.n - a.n || (a.attr < b.attr ? -1 : 1));
  }
  // chaque niveau répond à une question ; la page commence par elle
  const QUESTION = {
    "boîte": "Que fait ce sous-système, de quoi est-il fait, qu'offre-t-il au reste et sur quoi s'appuie-t-il ?",
    "fichier": "Qu'apporte ce fichier, comment ses fonctions s'enchaînent, et par où commencer à le lire ?",
    "classe": "De quoi l'objet est fait, par où on y entre, comment ses méthodes s'enchaînent et quel état elles partagent ?",
    "méthode": "Que fait-elle, dans quel ordre, sous quelles conditions, et qui la déclenche ?",
    "fonction": "Que fait-elle, dans quel ordre, sous quelles conditions, et qui la déclenche ?",
  };
  // ============================================================== boîte (sous-système)
  // De quoi elle est faite (ses parties : sous-boîtes et fichiers posés directement dedans), ce qu'elle offre au reste
  // du dépôt, ce qu'elle utilise, et comment ses parties s'appuient les unes sur les autres.
  const boxParts = cid => [...(CL[cid].children || []), ...(CL[cid].files || [])];
  function sepOf(cid, b) {                                   // la boîte qui sépare le fichier b de la boîte cid
    const pb = D.files[b].path, mine = CG.pathOf(cid);
    let l = 0; while (l < pb.length && l < mine.length && pb[l] === mine[l]) l++;
    return l < pb.length ? pb[l] : null;
  }
  function boxNeighbors(cid) {
    const fs = under[cid] || [], inside = new Set(fs), uses = {}, usedBy = {};
    for (const f of fs) {
      for (const [b, w] of CG.fOut[f] || []) if (!inside.has(b)) { const x = sepOf(cid, b); if (x) uses[x] = (uses[x] || 0) + w; }
      for (const [a, w] of fIn[f] || []) if (!inside.has(a)) { const x = sepOf(cid, a); if (x) usedBy[x] = (usedBy[x] || 0) + w; }
    }
    const top = o => Object.keys(o).sort((a, b) => o[b] - o[a]).slice(0, 4);
    return { uses: top(uses), usedBy: top(usedBy) };
  }
  function boxOffers(cid, n = 8) {                           // ce que le reste du dépôt appelle ici
    const fs = under[cid] || [], inside = new Set(fs), score = {};
    for (const s of fs.flatMap(f => D.files[f].syms.filter(s => D.symbols[s].k !== "method"))) {
      const src = D.symbols[s].k === "class" ? [s, ...methodsOf(s)] : [s];
      const who = new Set(); for (const x of src) for (const [a] of sIn[x] || []) if (!inside.has(fileOfNode(a))) who.add(fileOfNode(a));
      if (who.size) score[s] = who.size;
    }
    return Object.keys(score).sort((a, b) => score[b] - score[a]).slice(0, n).map(id => ({ id, n: score[id] }));
  }
  // ---- schéma d'une boîte : les objets qui collaborent (pas les fichiers, déjà sur la carte). Une case = une classe,
  // avec les mixins et bases qu'elle seule utilise (un seul objet à l'exécution), ou une fonction libre. Une flèche
  // A → B porte les méthodes de B que A appelle : ce que chaque objet demande aux autres.
  const label = calls => {                                    // « crée » seulement si rien d'autre n'est appelé
    const m = calls.filter(c => c !== "création");
    return !m.length ? "crée" : m.slice(0, 2).join(", ") + (m.length > 2 ? ` +${m.length - 2}` : "");
  };
  function collabGraph(cid, cap = 24) {
    const isTest = f => /(^|\/)(tests?\/|test_[^/]*$|conftest\.py$)/.test(f);   // les tests ne font pas partie de la logique
    const fs = new Set((under[cid] || []).filter(f => !isTest(f)));
    const inBox = s => D.symbols[s] && fs.has(D.symbols[s].f);
    const subs = {};                                          // classe -> classes de la boîte qui en héritent
    for (const [a, b, , k] of D.sedges) if (k === "i" && inBox(a) && inBox(b)) (subs[b] = subs[b] || []).push(a);
    const merged = c => { let x = c; for (let i = 0; i < 6 && subs[x] && subs[x].length === 1; i++) x = subs[x][0]; return x; };
    const unitOf = s => { const S = D.symbols[s]; if (!S) return null; const c = S.k === "class" ? s : classOf(s); return c ? merged(c) : s; };
    const E = {}, ext = {}, members = {};
    for (const s of Object.keys(D.symbols)) {
      if (!inBox(s)) continue;
      const S = D.symbols[s], u = unitOf(s);
      if (S.k === "class" && u !== s) (members[u] = members[u] || []).push(s);
      for (const [a, , k] of sIn[s] || []) if (k !== "i" && !fs.has(fileOfNode(a)) && !isTest(fileOfNode(a))) (ext[u] = ext[u] || new Set()).add(fileOfNode(a));
      if (S.k === "class") continue;
      for (const st of S.sk || []) for (const t of st[4]) {
        if (!inBox(t)) continue;
        const v = unitOf(t);
        if (!v || v === u) continue;
        const e = E[u + ">" + v] = E[u + ">" + v] || { id: u + ">" + v, source: u, target: v, calls: [], raw: 0 };
        const nm = D.symbols[t].k === "class" ? "création" : D.symbols[t].n;
        if (!e.calls.includes(nm)) e.calls.push(nm);
        e.raw++;
      }
    }
    // les données : ce qu'on crée sans jamais rien lui demander (énumérations, enregistrements). Hors du schéma, en liste.
    const asked = new Set(), acts = new Set();
    for (const e of Object.values(E)) { acts.add(e.source); if (e.calls.some(c => c !== "création")) asked.add(e.target); }
    const data = Object.keys(D.symbols).filter(s => inBox(s) && D.symbols[s].k === "class" && unitOf(s) === s && !asked.has(s) && !acts.has(s));
    const dataSet = new Set(data);
    for (const k of Object.keys(E)) if (dataSet.has(E[k].target) || dataSet.has(E[k].source)) delete E[k];
    for (const d of data) delete ext[d];
    const score = {};
    for (const e of Object.values(E)) { score[e.source] = (score[e.source] || 0) + e.raw; score[e.target] = (score[e.target] || 0) + e.raw; }
    for (const u in ext) score[u] = (score[u] || 0) + 3 * ext[u].size;
    const ranked = Object.keys(score).sort((a, b) => score[b] - score[a]);
    const keep = new Set(ranked.slice(0, cap));
    const n = u => ext[u] ? ext[u].size : 0;
    const ids = ranked.filter(u => keep.has(u)).sort((a, b) => n(b) - n(a));   // ce qui est utilisé de l'extérieur d'abord
    const nodes = ids.map(u => {
      const S = D.symbols[u], label = (n(u) ? "▶ " : "") + (S.k === "class" ? S.n : S.n + "()");
      return Object.assign(CG.node(u, label, { minW: 70 }), { ref: u, kind: n(u) ? "entry" : "fn", ext: n(u),
                                                            color: CG.color[D.files[S.f].g] || "#9aa3b2", members: members[u] || [] });
    });
    const edges = Object.values(E).filter(e => keep.has(e.source) && keep.has(e.target)).map(e => Object.assign(e, {
      w: Math.min(4, 1 + Math.log1p(e.raw) / 2), n: label(e.calls) }));
    return { mode: "layers", nodes, edges, hidden: ranked.length - ids.length, ids, members, data };
  }
  function boxSpec(cid) {
    const fs = under[cid] || [];
    const scripts = fs.filter(f => (D.files[f].sk || []).length && !(fIn[f] || []).length);
    return Object.assign({ kind: "boîte", question: QUESTION["boîte"], ref: cid, parts: boxParts(cid), offers: boxOffers(cid),
                           scripts, graph: collabGraph(cid), sections: [] }, boxNeighbors(cid));
  }
  function flowSpec(ref) {
    if (ref in CL) return boxSpec(ref);
    if (ref in D.files) {                                    // fichier : schéma, code du module, ordre de lecture
      const ids = D.files[ref].syms.filter(s => D.symbols[s].k !== "method");
      const classes = ids.filter(s => D.symbols[s].k === "class");
      return { kind: "fichier", question: QUESTION["fichier"], ref, steps: D.files[ref].sk || [], graph: innerGraph(ref),
               components: classes.length === 1 ? components(classes[0]) : [], mainClass: classes.length === 1 ? classes[0] : null,
               sections: [{ title: "Définitions", note: "ce que le module lance, puis les points d'entrée et ce qu'ils appellent", items: readingOrder(ids, D.files[ref].sk || []) }] };
    }
    const S = D.symbols[ref];
    if (S && S.k === "class") {
      const { fam } = stateOf(ref);
      return { kind: "classe", question: QUESTION["classe"], ref, family: fam.filter(x => x !== ref), graph: innerGraph(ref),
               components: components(ref), shared: sharedState(ref), callers: callersOf(ref),
               sections: [{ title: "Méthodes", note: "dans l'ordre de lecture : les entrées, chacune suivie de ce qu'elle appelle",
                            items: readingOrder(methodsOf(ref).filter(m => !m.endsWith(".__init__"))) }] };
    }
    const kind = S ? (S.k === "method" ? "méthode" : "fonction") : "?";
    const sk = steps(ref);
    return { kind, question: QUESTION[kind] || "", ref, steps: sk, context: context(sk), callers: callersOf(ref),
             graph: S ? innerGraph(ref) : null, sections: [] };
  }

  Object.assign(CG, { boxSpec, collabGraph, flowSpec, innerGraph, components, sharedState, context, steps, readingOrder, stateOf, callersOf, summaryOf, boxOf, classOf, methodsOf });
})(CG);
