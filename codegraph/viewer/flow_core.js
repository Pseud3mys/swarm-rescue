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
      return { kind: "boîte", ref, sections: [
        { title: "Points d'entrée", note: "ce que le reste du dépôt appelle ici", items: entries },
        ...(scripts.length ? [{ title: "Scripts", note: "à lancer seuls ; leur code de module se lit comme une fonction", items: scripts }] : []),
        { title: "Fichiers", note: "les plus utilisés de l'extérieur d'abord", items: fo }] };
    }
    if (ref in D.files) {                                    // fichier : code du module puis définitions
      const ids = D.files[ref].syms.filter(s => D.symbols[s].k !== "method");
      return { kind: "fichier", ref, steps: D.files[ref].sk || [],
               sections: [{ title: "Ordre de lecture", note: "ce que le module lance, puis les points d'entrée et ce qu'ils appellent", items: readingOrder(ids, D.files[ref].sk || []) }] };
    }
    const S = D.symbols[ref];
    if (S && S.k === "class") {
      const ms = methodsOf(ref), { fam, st } = stateOf(ref);
      return { kind: "classe", ref, family: fam.filter(x => x !== ref), state: st, steps: steps(ref), callers: callersOf(ref),
               sections: [{ title: "Méthodes dans l'ordre de lecture", note: "__init__ (l'état de départ) est en haut ; puis les points d'entrée et ce qu'ils appellent", items: readingOrder(ms.filter(m => !m.endsWith(".__init__"))) }] };
    }
    return { kind: S ? (S.k === "method" ? "méthode" : "fonction") : "?", ref, steps: steps(ref), callers: callersOf(ref), sections: [] };
  }

  Object.assign(CG, { flowSpec, steps, readingOrder, stateOf, callersOf, summaryOf, boxOf, classOf, methodsOf });
})(CG);
