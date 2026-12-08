// ============================================================================ cœur : index et vues (pur, testable)
const CG = (function (D) {
  const PALETTE = ["#4e79a7", "#f28e2b", "#59a14f", "#e15759", "#76b7b2", "#edc948", "#b07aa1", "#ff9da7",
                   "#9c755f", "#86bcb6", "#d37295", "#a0cbe8", "#8cd17d", "#f1ce63", "#79706e", "#bab0ac"];
  const gnum = id => parseInt(String(id).replace(/\D/g, "") || "0", 10);
  const groupIds = Object.keys(D.groups).sort((a, b) => gnum(a) - gnum(b));
  const archIds = Object.keys(D.archs).sort((a, b) => gnum(a) - gnum(b));
  const color = {};
  groupIds.forEach(g => color[g] = PALETTE[(gnum(g) - 1 + PALETTE.length) % PALETTE.length]);
  const fw = k => (k.imports ? 1 : 0) + Math.log1p(k.uses || 0) + (k.runs ? 1 : 0) + (k.mentions ? 0.5 : 0);
  const base = p => p.split("/").pop();
  const dir = p => p.includes("/") ? p.slice(0, p.lastIndexOf("/")) : ".";
  const fileOfNode = id => id.split("::")[0];

  // ---- index
  const fOut = {}, fIn = {};
  for (const [a, b, k] of D.fedges) {
    if (!(a in D.files) || !(b in D.files)) continue;
    const w = fw(k);
    if (w <= 0) continue;
    (fOut[a] = fOut[a] || []).push([b, w, k]);
    (fIn[b] = fIn[b] || []).push([a, w, k]);
  }
  const sOut = {}, sIn = {};
  for (const [a, b, w, kind] of D.sedges) {
    const ww = Math.log1p(w) + (kind === "i" ? 1 : 0);
    (sOut[a] = sOut[a] || []).push([b, ww, kind]);
    (sIn[b] = sIn[b] || []).push([a, ww, kind]);
  }
  const gEdge = {};                                    // "ga|gb" -> poids
  for (const [a, b, k] of D.fedges) {
    const fa = D.files[a], fb = D.files[b];
    if (!fa || !fb || fa.g === fb.g) continue;
    const key = fa.g + "|" + fb.g;
    gEdge[key] = (gEdge[key] || 0) + fw(k);
  }

  // ---- taille des boîtes d'après le texte
  function box(label, minW = 70) {
    const lines = String(label).split("\n");
    const w = Math.max(minW, Math.max(...lines.map(l => l.length)) * 6.6 + 18);
    return { w: Math.min(w, 340), h: lines.length * 15 + 12 };
  }
  function node(id, label, opt = {}) {
    const b = box(label, opt.minW);
    return Object.assign({ id, label, w: b.w, h: b.h }, opt);
  }
  const shortLabel = (s, n = 38) => s.length > n ? s.slice(0, n - 1) + "…" : s;
  const symLabel = s => { const x = D.symbols[s]; return x ? (x.doc ? x.n : x.k === "class" ? x.q : x.q + "()") : (s.endsWith("::<module>") ? modLabel(fileOfNode(s)) : s.split("::").pop()); };
  // une section de doc se montre par son titre ; une classe « class X », une fonction « f() »
  const clsLabel = S => S.doc ? S.n : "class " + S.q;
  const fnLabel = (S, short) => S.doc ? S.n : (short ? S.n : S.q) + "()";
  const modLabel = f => D.files[f] && D.files[f].kind === "doc" ? "(début)" : "(code du module)";

  // ============================================================== vue récursive
  // Un écran = une boîte (le dépôt, un bloc, un groupe, un sous-groupe) et ses DEUX niveaux suivants : ses
  // sous-boîtes, et dans chacune son contenu (sous-sous-boîtes ou fichiers). Double-clic sur n'importe quelle boîte :
  // elle devient l'écran et se redivise. Les liens sont agrégés au niveau visible ; à côté, en pointillés, les boîtes
  // voisines hors de l'écran (la plus grande boîte qui les sépare), pour marcher de côté.
  const CL = D.clusters;
  const under = {};
  for (const f in D.files) for (const c of D.files[f].path) (under[c] = under[c] || []).push(f);
  const depthOf = c => { let d = 0; while (CL[c] && CL[c].parent) { c = CL[c].parent; d++; } return d; };
  const pathOf = c => { const p = []; while (c) { p.unshift(c); c = CL[c] ? CL[c].parent : null; } return p; };
  const clColor = c => (CL[c] && CL[c].g) ? color[CL[c].g] : "#9aa3b2";
  function descend(cid) {                         // une boîte qui ne contient qu'une boîte : on entre dedans
    while (CL[cid] && CL[cid].children.length === 1 && CL[cid].files.length === 0) cid = CL[cid].children[0];
    return cid;
  }
  // une boîte, à tous les niveaux : son nom, rien d'autre (sur deux lignes au plus)
  function wrap(s, n = 24) {
    const out = [""];
    for (const w of String(s).split(" ")) {
      const last = out[out.length - 1];
      if (last && (last + " " + w).length > n) out.push(w); else out[out.length - 1] = last ? last + " " + w : w;
    }
    return out.length > 2 ? out[0] + "\n" + shortLabel(out.slice(1).join(" "), n) : out.join("\n");
  }
  const leafLabel = K => wrap(K.name);

  const fileOf = id => id.startsWith("F:") ? id.slice(2) : under[id.slice(2)][0];   // un fichier sous la case
  // ordre de lecture d'une grille : partir de la case la plus liée, puis prendre chaque fois la plus liée aux deux
  // dernières posées (voisines dans la grille), à défaut l'ordre d'origine
  function seriate(ids, W) {
    const left = ids.slice(), out = [];
    const tot = id => ids.reduce((s, o) => s + W(id, o), 0);
    let cur = left.reduce((b, id) => tot(id) > tot(b) ? id : b, left[0]);
    while (left.length) {
      left.splice(left.indexOf(cur), 1); out.push(cur);
      if (!left.length) break;
      const last = out.slice(-2), score = id => 2 * W(last[last.length - 1], id) + (last.length > 1 ? W(last[0], id) : 0);
      cur = left.reduce((b, id) => score(id) > score(b) ? id : b, left[0]);
    }
    return out;
  }
  // Rôle d'une case dans l'écran, d'après tous ses liens (même non tracés) : « haut » utilise surtout, « socle » est
  // surtout utilisé, « cœur » les deux. Un socle utilisé par au moins 3 cases le dit, et ses liens entrants ne se
  // dessinent qu'au clic (voir drawEdges). links : [de, vers, poids], de / vers pouvant être hors de l'écran.
  const SOCLE_USERS = 3;
  function markRoles(nodes, links, ok, word) {
    const io = {}, users = {};
    const bump = (id, k, w) => { (io[id] = io[id] || [0, 0])[k] += w; };
    for (const [a, b, w] of links) { bump(a, 1, w); bump(b, 0, w); (users[b] = users[b] || new Set()).add(a); }
    for (const n of nodes) {
      if (!ok(n) || !io[n.id]) continue;
      const [i, o] = io[n.id], r = i / (i + o);
      n.role = r > 0.75 ? "socle" : r < 0.25 ? "haut" : "cœur";
      const u = users[n.id] ? users[n.id].size : 0;
      if (n.role === "socle" && u >= SOCLE_USERS) { n.users = u; n.label += `\n${word} par ${u}`; Object.assign(n, box(n.label, n.minW)); }
    }
  }
  // ordre de départ des cases sœurs : liées côte à côte (poids porté par les deux sœurs qui contiennent les bouts)
  function seriateSiblings(nodes, edges) {
    const par = {}, w = {};
    for (const n of nodes) par[n.id] = n.parent || "";
    const chain = id => { const c = []; while (id) { c.push(id); id = par[id]; } return c; };
    for (const e of edges) {
      if (!(e.source in par) || !(e.target in par)) continue;
      const ca = chain(e.source), cb = chain(e.target), sb = new Set(cb), i = ca.findIndex(x => sb.has(x));
      const a = i < 0 ? ca[ca.length - 1] : ca[i - 1], b = i < 0 ? cb[cb.length - 1] : cb[cb.indexOf(ca[i]) - 1];
      if (!a || !b || a === b) continue;
      w[a + "|" + b] = (w[a + "|" + b] || 0) + (e.w || 1); w[b + "|" + a] = (w[b + "|" + a] || 0) + (e.w || 1);
    }
    const order = {}, byParent = {};
    nodes.forEach((n, i) => { order[n.id] = i; (byParent[par[n.id]] = byParent[par[n.id]] || []).push(n.id); });
    for (const ids of Object.values(byParent)) seriate(ids, (a, b) => w[a + "|" + b] || 0).forEach((id, i) => order[id] = order[ids[0]] + i / 1000);
    nodes.sort((p, q) => order[p.id] - order[q.id]);
  }
  const MAX_CASES = 400;
  function viewSize(cid, d) {
    let n = 0;
    const file = (f, lvl) => {
      n++;
      const F = D.files[f], syms = F.syms || [];
      if (!(lvl < d && (syms.length || sOut[f]))) return;
      const classes = new Set(syms.filter(x => D.symbols[x].k === "class"));
      for (const x of syms) { const S = D.symbols[x]; if (S.k === "class" || !(S.k === "method" && classes.has(f + "::" + S.q.split(".")[0])) || lvl + 1 < d) n++; }
      if (sOut[f]) n++;
    };
    const bx = (c, lvl) => { n++; if (lvl >= d) return; for (const g of CL[c].children) bx(g, lvl + 1); for (const f of CL[c].files) file(f, lvl + 1); };
    const C = CL[descend(cid)];
    for (const c of C.children) bx(c, 1);
    for (const f of C.files) file(f, 1);
    return n;
  }
  function maxDepth(cid) {                        // le curseur va jusque-là
    let d = 1, n = viewSize(cid, 1);
    while (d < 12) { const m = viewSize(cid, d + 1); if (m === n || m > MAX_CASES) break; d++; n = m; }
    return d;
  }
  function clusterView(cid0, capExt = 8, depth = 2) {      // depth : niveaux montrés sous la boîte (2 par défaut)
    const cid = descend(cid0);
    const K = CL[cid], nodes = [], edges = [];
    const d0 = depthOf(cid), myPath = pathOf(cid);
    const rep = {};
    const lv = {}, par = {};                       // niveau de chaque case (1 = boîte du premier niveau) et parent
    const put = (n, lvl) => { nodes.push(n); lv[n.id] = lvl; par[n.id] = n.parent; };
    // Un fichier au niveau lvl < depth s'ouvre : ses classes et fonctions au niveau suivant, puis les méthodes d'une
    // classe si la profondeur le permet (même découpe que boîtes → fichiers, un cran plus bas).
    const repS = {}, opened = new Set();
    const fileLeaf = (f, parent, lvl) => {
      const F = D.files[f], syms = F.syms || [], P = "F:" + f;
      const open = lvl < depth && (syms.length > 0 || !!sOut[f]);
      put(node(P, open ? base(f) : base(f) + (F.titre ? "\n" + shortLabel(F.titre, 34) : ""),
               { kind: "file", parent, color: color[F.g], ref: f, heat: F.health.score, doc: F.kind === "doc" ? 1 : 0 }), lvl);
      rep[f] = P;
      if (!open) return;
      opened.add(f);
      const classes = new Set(syms.filter(x => D.symbols[x].k === "class"));
      for (const x of classes) { put(node("S:" + x, clsLabel(D.symbols[x]), { kind: "class", parent: P, ref: x, color: color[F.g] }), lvl + 1); repS[x] = "S:" + x; }
      for (const x of syms) {
        const S = D.symbols[x]; if (S.k === "class") continue;
        const cls = S.k === "method" ? f + "::" + S.q.split(".")[0] : null;
        if (cls && classes.has(cls)) {
          if (lvl + 1 < depth) { put(node("S:" + x, fnLabel(S, true), { kind: "sym", parent: "S:" + cls, ref: x, color: color[F.g] }), lvl + 2); repS[x] = "S:" + x; }
          else repS[x] = "S:" + cls;
        } else { put(node("S:" + x, fnLabel(S, S.k === "method"), { kind: "sym", parent: P, ref: x, color: color[F.g] }), lvl + 1); repS[x] = "S:" + x; }
      }
      if (sOut[f]) { const m = f + "::<module>"; put(node("S:" + m, modLabel(f), { kind: "sym", parent: P, ref: m, color: color[F.g] }), lvl + 1); repS[f] = "S:" + m; }
    };
    const addBox = (c, parent, lvl) => {          // une boîte au niveau lvl : dépliée tant que lvl < depth
      const C = CL[c];
      if (lvl >= depth) {
        put(node("C:" + c, leafLabel(C), { kind: "cluster", parent, ref: c, color: clColor(c), minW: 130 }), lvl);
        for (const f of under[c]) rep[f] = "C:" + c;
        return;
      }
      put({ id: "C:" + c, label: shortLabel(C.name, 50), kind: lvl === 1 ? "box" : "sub", parent, ref: c, color: clColor(c) }, lvl);
      for (const gc of C.children) addBox(gc, "C:" + c, lvl + 1);
      for (const f of C.files) fileLeaf(f, "C:" + c, lvl + 1);
    };
    for (const c of K.children) addBox(c, null, 1);
    for (const f of K.files) fileLeaf(f, null, 1);
    // Liens. Ils vont directement sur la bonne case, sans descendre plus bas que le niveau n-1 (n = niveaux montrés,
    // au moins 2) : au-delà, le détail n'apparaît qu'au clic. Les traits de boîte à boîte, invisibles, servent à la
    // mise en page (qui utilise au-dessus ; liées proches, sans lien écartées : voir relax). Un fichier ouvert parle
    // par ses appels (symbole à symbole) ; ce qu'il utilise sans appel (import, mention) part du fichier lui-même.
    const L = Math.max(2, depth - 1);
    const att = id => { while (lv[id] > L) id = par[id]; return id; };
    const topOf = id => { while (par[id]) id = par[id]; return id; };
    const inside = new Set(under[cid]);
    const lnk = {}, det = {}, box = {}, ext = {}, extTot = {}, extTop = {}, wIn = {};
    const add = (m, k, w) => { m[k] = (m[k] || 0) + w; };
    const link = (p, q, w) => {                   // de la case p à la case q
      if (p === q) return;
      const a1 = att(p), b1 = att(q);
      if (a1 !== b1) add(lnk, a1 + "|" + b1, w);
      if (a1 !== p || b1 !== q) add(det, p + "|" + q, w);
      const ta = topOf(p), tb = topOf(q);
      if (ta !== tb) add(box, ta + "|" + tb, w);
      let x = p, y = q;                           // pour ranger les cases : le poids va aux deux sœurs qui les portent
      while (lv[x] > lv[y]) x = par[x];
      while (lv[y] > lv[x]) y = par[y];
      while (par[x] !== par[y]) { x = par[x]; y = par[y]; }
      if (x !== y) { add(wIn, x + "|" + y, w); add(wIn, y + "|" + x, w); }
    };
    for (const f of under[cid]) {
      const byCall = new Set(), fromCall = new Set();
      if (opened.has(f)) for (const x of [...D.files[f].syms, f]) {     // f : le code du module
        const from = repS[x] || rep[f];
        for (const [t, w] of sOut[x] || []) {
          const b = fileOfNode(t); if (!D.files[b]) continue;
          byCall.add(b);
          if (!inside.has(b)) addExt(from, b, w, "o");
          else link(from, opened.has(b) ? repS[t] || rep[b] : rep[b], w);
        }
        for (const [a, w] of sIn[x] || []) { const b = fileOfNode(a); if (D.files[b] && !inside.has(b)) { fromCall.add(b); addExt(from, b, w, "i"); } }
      }
      for (const [b, w] of fOut[f] || []) {
        if (byCall.has(b)) continue;
        if (!inside.has(b)) addExt(rep[f], b, w, "o"); else link(rep[f], rep[b], w);
      }
      for (const [a, w] of fIn[f] || []) if (!inside.has(a) && !fromCall.has(a)) addExt(rep[f], a, w, "i");
    }
    function addExt(p, b, w, dirn) {             // la plus grande boîte qui sépare b de l'écran ; p : la case d'ici
      const pb = D.files[b].path;
      let l = 0; while (l < pb.length && l < myPath.length && pb[l] === myPath[l]) l++;
      const x = l < pb.length ? "C:" + pb[l] : "F:" + b;
      add(ext, att(p) + "|" + x + "|" + dirn, w); add(extTop, topOf(p) + "|" + x + "|" + dirn, w); add(extTot, x, w);
    }
    const max = Math.max(1, ...Object.values(lnk));
    let hidden = 0;
    // 3 liens les plus forts par case, plus les très forts
    const prune = (m, cls, scale) => {
      const bySrc = {};
      for (const [k, w] of Object.entries(m)) { const [a, b] = k.split("|"); (bySrc[a] = bySrc[a] || []).push([b, w]); }
      for (const [a, lst] of Object.entries(bySrc)) {
        lst.sort((x, y) => y[1] - x[1]);
        lst.forEach(([b, w], i) => {
          if (i < 3 || w >= 0.3 * max) edges.push({ id: `${a}->${b}`, source: a, target: b, w: 1 + scale * Math.sqrt(w / max), cls });
          else if (cls !== "detail") hidden++;
        });
      }
    };
    // dans une boîte : 3 liens par case ; entre deux boîtes : les 3 plus forts, les autres au clic
    const inBox = {}, between = {};
    for (const [k, w] of Object.entries(lnk)) {
      const [a, b] = k.split("|"), ta = topOf(a), tb = topOf(b);
      if (ta === tb) inBox[k] = w; else { const p = ta < tb ? ta + "|" + tb : tb + "|" + ta; (between[p] = between[p] || []).push([a, b, w]); }
    }
    prune(inBox, "", 5);
    for (const lst of Object.values(between)) {
      lst.sort((x, y) => y[2] - x[2]);
      lst.forEach(([a, b, w], i) => edges.push({ id: `${a}->${b}`, source: a, target: b, w: 1 + (i < 3 ? 5 : 3) * Math.sqrt(w / max), cls: i < 3 ? "" : "detail" }));
    }
    prune(det, "detail", 3);
    for (const [k, w] of Object.entries(box))
      { const [a, b] = k.split("|"); edges.push({ id: `${a}=>${b}`, source: a, target: b, w: Math.sqrt(w / max), cls: "box" }); }
    const keepExt = Object.keys(extTot).sort((x, y) => extTot[y] - extTot[x]).slice(0, capExt);
    hidden += Object.keys(extTot).length - keepExt.length;
    for (const x of keepExt.slice().sort()) {
      const isC = x.startsWith("C:"), id = x.slice(2);
      const label = isC ? `${wrap(CL[id].name)}\nhors de l'écran` : base(id);
      put(node("X" + x, label, { kind: isC ? "extgroup" : "extfile", parent: null, ref: id, color: isC ? clColor(id) : color[D.files[id].g] }), 1);
    }
    const keepSet = new Set(keepExt);
    for (const [k, w] of Object.entries(extTop)) {
      const [t, x, d] = k.split("|"); if (!keepSet.has(x)) continue;
      const [s, e] = d === "o" ? [t, "X" + x] : ["X" + x, t];
      edges.push({ id: `${s}=>${e}`, source: s, target: e, w: Math.sqrt(w / max), cls: "box" });
    }
    const extBy = {};
    for (const [k, w] of Object.entries(ext)) { const [r, x, d] = k.split("|"); if (keepSet.has(x)) (extBy[r] = extBy[r] || []).push([x, d, w]); }
    for (const [r, lst] of Object.entries(extBy)) {
      lst.sort((p, q) => q[2] - p[2]);
      lst.forEach(([x, d, w], i) => {
        if (i >= 2) { hidden++; return; }
        const [s, e] = d === "o" ? [r, "X" + x] : ["X" + x, r];
        edges.push({ id: `${s}->${e}`, source: s, target: e, w: 1 + 3 * Math.sqrt(w / max), cls: "ext" });
      });
    }
    // rôle des fichiers (seuls les fichiers : une boîte utilisée partout est le sujet même, elle ne s'efface pas)
    const links = Object.entries(lnk).map(([k, w]) => [...k.split("|"), w]);
    for (const [k, w] of Object.entries(ext)) { const [r, x, d] = k.split("|"); links.push(d === "o" ? [r, x, w] : [x, r, w]); }
    markRoles(nodes, links, n => n.kind === "file", "utilisé");
    markRoles(nodes, links, n => n.kind === "sym", "appelée");
    // dans chaque boîte, les cases liées côte à côte (la grille se remplit dans l'ordre)
    const order = {}, byParent = {};
    nodes.forEach((n, i) => { order[n.id] = i; (byParent[n.parent || ""] = byParent[n.parent || ""] || []).push(n.id); });
    for (const ids of Object.values(byParent)) seriate(ids, (a, b) => wIn[a + "|" + b] || 0).forEach((id, i) => order[id] = order[ids[0]] + i / 1000);
    nodes.sort((p, q) => order[p.id] - order[q.id]);
    return { nodes, edges, hidden, cid, mode: "boxes", wIn };
  }

  function fileView(f, cap = 10) {
    const F = D.files[f], nodes = [], edges = [];
    const own = new Set(F.syms);
    const modId = f + "::<module>";
    const classes = new Set(F.syms.filter(s => D.symbols[s].k === "class"));
    for (const s of F.syms) {
      const S = D.symbols[s];
      if (S.k === "class") nodes.push({ id: "S:" + s, label: clsLabel(S), kind: "class", parent: null, ref: s });
      else {
        const cls = S.k === "method" ? f + "::" + S.q.split(".")[0] : null;
        nodes.push(node("S:" + s, fnLabel(S, S.k === "method"), { kind: "sym", parent: cls && classes.has(cls) ? "S:" + cls : null, ref: s, color: color[F.g] }));
      }
    }
    if (sOut[f]) { nodes.push(node("S:" + modId, modLabel(f), { kind: "sym", parent: null, ref: modId, color: color[F.g] })); own.add(modId); }
    const src = s => s === f ? modId : s;
    // pour qu'un lien vers une classe vide reste visible : les classes sans méthode sont des feuilles
    const ext = {};
    const extW = {};
    const addExt = (s, b, w, dirn) => {
      const k = s + "|" + b + "|" + dirn; ext[k] = (ext[k] || 0) + w; extW[b] = (extW[b] || 0) + w;
    };
    for (const s of own) {
      const sid = s === modId ? f : s;
      for (const [t, w] of sOut[sid] || []) {
        if (own.has(t)) edges.push({ id: `S:${src(sid)}->S:${t}`, source: "S:" + src(sid), target: "S:" + t, w: 1 + Math.min(3, w), n: w, cls: "" });
        else addExt(src(sid), fileOfNode(t), w, "o");
      }
      for (const [a, w] of sIn[sid] || []) {
        if (!own.has(a) && fileOfNode(a) !== f) addExt(src(sid), fileOfNode(a), w, "i");
      }
    }
    const keep = new Set(Object.keys(extW).sort((x, y) => extW[y] - extW[x]).slice(0, cap));
    // les autres fichiers : une case chacun, posée au bord du côté de ceux qui l'appellent (voir relax) ; chaque
    // fonction garde ses 2 liens les plus forts vers l'extérieur, les autres apparaissent au clic
    for (const b of [...keep].sort()) if (D.files[b]) nodes.push(node("X:" + b, base(b), { kind: "extfile", parent: null, color: color[D.files[b].g], ref: b, doc: D.files[b].kind === "doc" ? 1 : 0 }));
    const extBy = {};
    for (const [k, w] of Object.entries(ext)) { const [s, b, d] = k.split("|"); if (keep.has(b) && D.files[b]) (extBy[s] = extBy[s] || []).push([b, d, w]); }
    for (const [s, lst] of Object.entries(extBy)) {
      lst.sort((p, q) => q[2] - p[2]);
      lst.forEach(([b, d, w], i) => {
        const [a, z] = d === "o" ? ["S:" + s, "X:" + b] : ["X:" + b, "S:" + s];
        edges.push({ id: `${a}->${z}`, source: a, target: z, w: 1 + Math.min(3, w / 2), n: w, cls: i < 2 ? "ext" : "detail" });
      });
    }
    fixEmptyParents(nodes);
    // rôle des fonctions et méthodes (les classes, comme les boîtes, ne s'effacent pas) ; liées côte à côte
    markRoles(nodes, edges.map(e => [e.source, e.target, e.n]), n => n.kind === "sym", "appelée");
    seriateSiblings(nodes, edges);
    return { nodes, edges, hidden: Object.keys(extW).length - keep.size, mode: "boxes" };
  }

  // voisinage à k sauts d'un fichier ou d'un symbole, voisins rangés dans la boîte de leur groupe
  function egoView(id, k = 1, cap = 14) {
    const isFile = id in D.files;
    const OUT = isFile ? fOut : sOut, IN = isFile ? fIn : sIn;
    const fileOf = x => isFile ? x : fileOfNode(x);
    const label = x => isFile ? base(x) : `${base(fileOfNode(x))} · ${symLabel(x)}`;
    const nodes = [], edges = [], seen = new Map();
    seen.set(id, 0);
    let frontier = [id];
    const edgeSet = new Set();
    let hidden = 0;
    for (let hop = 1; hop <= k; hop++) {
      const next = [];
      for (const x of frontier) {
        const lim = hop === 1 ? cap : Math.max(3, Math.floor(cap / 3));
        const outs = (OUT[x] || []).slice().sort((a, b) => b[1] - a[1]);
        const ins = (IN[x] || []).slice().sort((a, b) => b[1] - a[1]);
        hidden += Math.max(0, outs.length - lim) + Math.max(0, ins.length - lim);
        for (const [y, w] of outs.slice(0, lim)) { if (!seen.has(y)) { seen.set(y, hop); next.push(y); } edgeSet.add(JSON.stringify([x, y, w])); }
        for (const [y, w] of ins.slice(0, lim)) { if (!seen.has(y)) { seen.set(y, hop); next.push(y); } edgeSet.add(JSON.stringify([y, x, w])); }
      }
      frontier = next;
    }
    if (isFile) {                                   // voisins par le texte (pointillés), seulement au centre
      for (const [y, s] of D.files[id].text.slice(0, 5)) {
        if (!seen.has(y)) seen.set(y, 1);
        edgeSet.add(JSON.stringify([id, y, -s]));
      }
    }
    const groupsSeen = new Set();
    for (const [x, hop] of [...seen.entries()].sort((a, b) => a[0] < b[0] ? -1 : 1)) {
      const f = fileOf(x);
      if (!D.files[f]) continue;
      const g = D.files[f].g;
      if (!groupsSeen.has(g)) { groupsSeen.add(g); nodes.push({ id: "XG:" + g, label: D.groups[g] ? D.groups[g].name : "Docs générales", kind: "extbox", parent: null, color: color[g] }); }
      nodes.push(node("E:" + x, shortLabel(label(x), 48), { kind: x === id ? "center" : (isFile ? "extfile" : "sym"), parent: "XG:" + g, color: color[g], ref: x, hop }));
    }
    const ids = new Set(nodes.map(n => n.id));
    for (const e of edgeSet) {
      const [a, b, w] = JSON.parse(e);
      if (!ids.has("E:" + a) || !ids.has("E:" + b) || a === b) continue;
      edges.push({ id: `E:${a}->E:${b}${w < 0 ? "~" : ""}`, source: "E:" + a, target: "E:" + b, w: w < 0 ? 1 : 1 + Math.min(4, w), cls: w < 0 ? "text" : "" });
    }
    return { nodes, edges, mode: "layers", hidden };
  }

  function fixEmptyParents(nodes) {                 // une boîte sans enfant devient une feuille (ELK veut une taille)
    const hasChild = new Set(nodes.filter(n => n.parent).map(n => n.parent));
    for (const n of nodes) if (!n.w && !hasChild.has(n.id)) { const b = box(n.label); n.w = b.w; n.h = b.h; n.leafBox = true; }
  }

  // ============================================================== ELK
  // deux mises en page, une seule allure :
  //   « pack »    vues d'ensemble, de groupe, de fichier : boîtes rangées en grille compacte aux proportions de
  //               l'écran (rectpacking), dans l'ordre stable des identifiants ; les liens sont dessinés par-dessus
  //   « boîtes »  vue d'une boîte : la grille, cases liées côte à côte, puis relâchée (relax) : liées proches
  //   « couches » voisinage : appelants à gauche, appelés à droite (layered), voisins dans la boîte de leur groupe
  function toElk(spec, aspect = 1.5) {
    fixEmptyParents(spec.nodes);
    const pack = spec.mode !== "layers";
    const byId = {}, roots = [];
    for (const n of spec.nodes) byId[n.id] = { id: n.id, children: [], labels: [{ text: n.label }] };
    const parents = new Set(spec.nodes.filter(n => n.parent).map(n => n.parent));
    for (const n of spec.nodes) {
      const e = byId[n.id];
      if (!parents.has(n.id)) { e.width = n.w; e.height = n.h; delete e.children; }
      else {
        const k = spec.nodes.filter(m => m.parent === n.id).length;
        e.layoutOptions = pack ? { "elk.algorithm": "rectpacking", "elk.aspectRatio": String(Math.max(1, Math.min(aspect, Math.sqrt(k)))),
                                   "elk.spacing.nodeNode": "10", "elk.padding": "[top=28,left=10,bottom=10,right=10]",
 }
                               : { "elk.padding": "[top=28,left=10,bottom=10,right=10]" };
      }
      if (n.parent && byId[n.parent]) byId[n.parent].children.push(e); else roots.push(e);
    }
    const leafIds = new Set(spec.nodes.filter(n => !parents.has(n.id)).map(n => n.id));
    const root = pack
      ? { "elk.algorithm": "rectpacking", "elk.aspectRatio": String(aspect), "elk.spacing.nodeNode": "22",
          "elk.hierarchyHandling": "SEPARATE_CHILDREN" }
      : { "elk.algorithm": "layered", "elk.direction": "RIGHT", "elk.hierarchyHandling": "INCLUDE_CHILDREN",
          "elk.spacing.nodeNode": "12", "elk.layered.spacing.nodeNodeBetweenLayers": "40",
          "elk.spacing.componentComponent": "24", "elk.layered.considerModelOrder.strategy": "NODES_AND_EDGES",
          "elk.aspectRatio": String(aspect), "elk.randomSeed": "1" };
    return {
      id: "root", layoutOptions: root, children: roots,
      edges: pack ? [] : spec.edges.filter(e => leafIds.has(e.source) && leafIds.has(e.target))
                                   .map(e => ({ id: e.id, sources: [e.source], targets: [e.target] })),
    };
  }
  function positions(laid) {                       // centres absolus des feuilles
    const pos = {};
    (function walk(n, ox, oy) {
      for (const c of n.children || []) {
        const x = ox + c.x, y = oy + c.y;
        if (!c.children || !c.children.length) pos[c.id] = { x: x + c.width / 2, y: y + c.height / 2 };
        walk(c, x, y);
      }
    })(laid, 0, 0);
    return pos;
  }

  // Les traits tels qu'on les dessine (la mise en page, elle, voit tous les liens) : deux cases qui s'utilisent l'une
  // l'autre ont deux traits côte à côte, chacun de son épaisseur ; les liens qui entrent dans un socle n'apparaissent
  // qu'au survol.
  function drawEdges(spec) {
    const ids = new Set(spec.nodes.map(n => n.id)), socle = new Set(spec.nodes.filter(n => n.users).map(n => n.id));
    const es = spec.edges.filter(e => ids.has(e.source) && ids.has(e.target)).map(e => Object.assign({}, e));
    const shown = e => !e.cls || e.cls === "ext", key = new Set();
    for (const e of es) if (shown(e)) key.add(e.source + "|" + e.target);
    return es.map(e => {
      if (shown(e) && key.has(e.target + "|" + e.source)) e.cls = ((e.cls || "") + " pair").trim();
      else if (shown(e) && socle.has(e.target)) e.cls = ((e.cls || "") + " tosocle").trim();
      return e;
    });
  }

  return { D, color, fOut, fIn, sOut, sIn, gEdge, clusterView, maxDepth, drawEdges, descend, pathOf, under, fileView, egoView, toElk, positions, node, fIn, sOut, sIn, gEdge, clusterView, descend, pathOf, under, fileView, egoView, toElk, positions, node,
           base, dir, fileOfNode, symLabel, groupIds, archIds, gnum };
})(DATA);
