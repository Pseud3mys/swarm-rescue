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
    "boîte": "Qu'est-ce que ce sous-système offre au reste du dépôt, et par où commence-t-il ?",
    "fichier": "Qu'apporte ce fichier, comment ses fonctions s'enchaînent, et par où commencer à le lire ?",
    "classe": "De quoi l'objet est fait, par où on y entre, comment ses méthodes s'enchaînent et quel état elles partagent ?",
    "méthode": "Que fait-elle, dans quel ordre, sous quelles conditions, et qui la déclenche ?",
    "fonction": "Que fait-elle, dans quel ordre, sous quelles conditions, et qui la déclenche ?",
  };
  function flowSpec(ref) {
    if (ref in CL) {                                         // boîte : points d'entrée, puis fichiers
      const fs = under[ref] || [], inside = new Set(fs);
      const syms = fs.flatMap(f => D.files[f].syms.filter(s => D.symbols[s].k !== "method"));
      const score = {};
      for (const s of syms) {
        const src = D.symbols[s].k === "class" ? [s, ...methodsOf(s)] : [s];
        const who = new Set(); for (const x of src) for (const [a] of sIn[x] || []) if (!inside.has(fileOfNode(a))) who.add(fileOfNode(a));
        if (who.size) score[s] = who.size;
      }
      const entries = Object.keys(score).sort((a, b) => score[b] - score[a]).slice(0, 15)
        .map(id => ({ id, why: `utilisée par ${score[id]} fichier${score[id] > 1 ? "s" : ""} hors de la boîte` }));
      const scripts = fs.filter(f => (D.files[f].sk || []).length && !(fIn[f] || []).length)
        .map(id => ({ id, why: "script : se lance seul" }));
      const fo = fs.slice().sort((a, b) => ((fIn[b] || []).filter(([x]) => !inside.has(x)).length - (fIn[a] || []).filter(([x]) => !inside.has(x)).length) || (a < b ? -1 : 1))
        .map(id => ({ id, why: `${(fIn[id] || []).filter(([x]) => !inside.has(x)).length} utilisateurs hors de la boîte` }));
      return { kind: "boîte", question: QUESTION["boîte"], ref, sections: [
        { title: "Points d'entrée", note: "ce que le reste du dépôt appelle ici", items: entries },
        ...(scripts.length ? [{ title: "Scripts", note: "à lancer seuls ; leur code de module se lit comme une fonction", items: scripts }] : []),
        { title: "Fichiers", note: "les plus utilisés de l'extérieur d'abord", items: fo }] };
    }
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

  Object.assign(CG, { flowSpec, innerGraph, components, sharedState, context, steps, readingOrder, stateOf, callersOf, summaryOf, boxOf, classOf, methodsOf });
})(CG);
