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
  const symLabel = s => { const x = D.symbols[s]; return x ? (x.k === "class" ? x.q : x.q + "()") : (s.endsWith("::<module>") ? "(code du module)" : s.split("::").pop()); };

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
  const boxSize = box;                                      // (clusterView a sa propre variable box)
  const SOCLE_USERS = 3;                                     // un socle utilisé par au moins 3 cases : liens entrants au survol
  function clusterView(cid0, capExt = 8, depth = 2) {      // depth : niveaux montrés sous la boîte (2 par défaut)
    const cid = descend(cid0);
    const K = CL[cid], nodes = [], edges = [];
    const d0 = depthOf(cid), myPath = pathOf(cid);
    const rep = {};
    const lv = {}, par = {};                       // niveau de chaque case (1 = boîte du premier niveau) et parent
    const put = (n, lvl) => { nodes.push(n); lv[n.id] = lvl; par[n.id] = n.parent; };
    const fileLeaf = (f, parent, lvl) => {
      const F = D.files[f];
      put(node("F:" + f, base(f) + (F.titre ? "\n" + shortLabel(F.titre, 34) : ""),
               { kind: "file", parent, color: color[F.g], ref: f, heat: F.health.score }), lvl);
      rep[f] = "F:" + f;
    };
    const addBox = (c, parent, lvl) => {          // une boîte au niveau lvl : dépliée tant que lvl < depth
      const C = CL[c];
      if (lvl >= depth && parent) {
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
    // mise en page (qui utilise au-dessus ; liées proches, sans lien écartées : voir relax).
    const L = Math.max(2, depth - 1);
    const att = id => { while (lv[id] > L) id = par[id]; return id; };
    const topOf = id => { while (par[id]) id = par[id]; return id; };
    const inside = new Set(under[cid]);
    const lnk = {}, det = {}, box = {}, ext = {}, extTot = {}, extTop = {}, wIn = {};
    const add = (m, k, w) => { m[k] = (m[k] || 0) + w; };
    for (const f of under[cid]) {
      for (const [b, w] of fOut[f] || []) {
        if (!inside.has(b)) { addExt(f, b, w, "o"); continue; }
        if (rep[b] === rep[f]) continue;
        const a1 = att(rep[f]), b1 = att(rep[b]);
        if (a1 !== b1) add(lnk, a1 + "|" + b1, w);
        if (a1 !== rep[f] || b1 !== rep[b]) add(det, rep[f] + "|" + rep[b], w);
        const ta = topOf(rep[f]), tb = topOf(rep[b]);
        if (ta !== tb) add(box, ta + "|" + tb, w);
        let x = rep[f], y = rep[b];                // pour ranger les cases : le poids va aux deux sœurs qui les portent
        while (lv[x] > lv[y]) x = par[x];
        while (lv[y] > lv[x]) y = par[y];
        while (par[x] !== par[y]) { x = par[x]; y = par[y]; }
        if (x !== y) { add(wIn, x + "|" + y, w); add(wIn, y + "|" + x, w); }
      }
      for (const [a, w] of fIn[f] || []) if (!inside.has(a)) addExt(f, a, w, "i");
    }
    function addExt(f, b, w, dirn) {             // la plus grande boîte qui sépare b de l'écran
      const pb = D.files[b].path;
      let l = 0; while (l < pb.length && l < myPath.length && pb[l] === myPath[l]) l++;
      const x = l < pb.length ? "C:" + pb[l] : "F:" + b;
      add(ext, att(rep[f]) + "|" + x + "|" + dirn, w); add(extTop, topOf(rep[f]) + "|" + x + "|" + dirn, w); add(extTot, x, w);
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
    // Rôle de chaque fichier dans cet écran, d'après tous ses liens (même non tracés) : « haut » utilise surtout,
    // « socle » est surtout utilisé, « cœur » les deux. Un socle dit par combien il est utilisé. Seuls les fichiers :
    // un fichier utilisé partout est un outil (il peut s'effacer) ; une boîte utilisée partout est le sujet même.
    const io = {}, users = {};
    const bump = (id, k, w) => { (io[id] = io[id] || [0, 0])[k] += w; };
    const used = (id, by) => (users[id] = users[id] || new Set()).add(by);
    for (const [k, w] of Object.entries(lnk)) { const [a, b] = k.split("|"); bump(a, 1, w); bump(b, 0, w); used(b, a); }
    for (const [k, w] of Object.entries(ext)) { const [r, x, d] = k.split("|"); bump(r, d === "o" ? 1 : 0, w); if (d === "i") used(r, x); }
    const isParent = new Set(nodes.map(n => n.parent).filter(Boolean));
    for (const n of nodes) {
      if (n.kind !== "file" || !io[n.id]) continue;
      const [i, o] = io[n.id], r = i / (i + o);
      n.role = r > 0.75 ? "socle" : r < 0.25 ? "haut" : "cœur";
      const u = users[n.id] ? users[n.id].size : 0;
      if (n.role === "socle" && u >= SOCLE_USERS) { n.users = u; n.label += `\nutilisé par ${u}`; Object.assign(n, boxSize(n.label, n.minW)); }
    }
    // dans chaque boîte, les cases liées côte à côte (la grille se remplit dans l'ordre)
    const order = {}, byParent = {};
    nodes.forEach((n, i) => { order[n.id] = i; (byParent[n.parent || ""] = byParent[n.parent || ""] || []).push(n.id); });
    for (const ids of Object.values(byParent)) seriate(ids, (a, b) => wIn[a + "|" + b] || 0).forEach((id, i) => order[id] = order[ids[0]] + i / 1000);
    nodes.sort((p, q) => order[p.id] - order[q.id]);
    return { nodes, edges, hidden, cid, mode: "boxes", wIn };
  }

  function fileView(f, cap = 16) {
    const F = D.files[f], nodes = [], edges = [];
    const own = new Set(F.syms);
    const modId = f + "::<module>";
    nodes.push({ id: "P:" + f, label: f, kind: "dir", parent: null });
    const classes = new Set(F.syms.filter(s => D.symbols[s].k === "class"));
    for (const s of F.syms) {
      const S = D.symbols[s];
      if (S.k === "class") nodes.push({ id: "S:" + s, label: "class " + S.q, kind: "class", parent: "P:" + f, ref: s });
      else {
        const cls = S.k === "method" ? f + "::" + S.q.split(".")[0] : null;
        nodes.push(node("S:" + s, S.k === "method" ? S.n + "()" : S.q + "()", { kind: "sym", parent: cls && classes.has(cls) ? "S:" + cls : "P:" + f, ref: s, color: color[F.g] }));
      }
    }
    if (sOut[f]) { nodes.push(node("S:" + modId, "(code du module)", { kind: "sym", parent: "P:" + f, ref: modId, color: color[F.g] })); own.add(modId); }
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
        if (own.has(t)) edges.push({ id: `S:${src(sid)}->S:${t}`, source: "S:" + src(sid), target: "S:" + t, w: 1 + Math.min(3, w) });
        else addExt(src(sid), fileOfNode(t), w, "o");
      }
      for (const [a, w] of sIn[sid] || []) {
        if (!own.has(a) && fileOfNode(a) !== f) addExt(src(sid), fileOfNode(a), w, "i");
      }
    }
    const keep = new Set(Object.keys(extW).sort((x, y) => extW[y] - extW[x]).slice(0, cap));
    const groupsSeen = new Set();
    for (const b of [...keep].sort()) {
      const g = D.files[b] ? D.files[b].g : null;
      if (!g) continue;
      if (!groupsSeen.has(g)) { groupsSeen.add(g); nodes.push({ id: "XG:" + g, label: D.groups[g].name, kind: "extbox", parent: null, color: color[g] }); }
      nodes.push(node("X:" + b, base(b), { kind: "extfile", parent: "XG:" + g, color: color[g], ref: b }));
    }
    for (const [k, w] of Object.entries(ext)) {
      const [s, b, d] = k.split("|");
      if (!keep.has(b) || !D.files[b]) continue;
      if (d === "o") edges.push({ id: `S:${s}->X:${b}`, source: "S:" + s, target: "X:" + b, w: 1 + Math.min(3, w / 2), cls: "ext" });
      else edges.push({ id: `X:${b}->S:${s}`, source: "X:" + b, target: "S:" + s, w: 1 + Math.min(3, w / 2), cls: "ext" });
    }
    fixEmptyParents(nodes);
    return { nodes, edges, hidden: Object.keys(extW).length - keep.size };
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
      if (!groupsSeen.has(g)) { groupsSeen.add(g); nodes.push({ id: "XG:" + g, label: D.groups[g].name, kind: "extbox", parent: null, color: color[g] }); }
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
    const shown = e => e.cls === "" || e.cls === "ext", key = new Set();
    for (const e of es) if (shown(e)) key.add(e.source + "|" + e.target);
    return es.map(e => {
      if (shown(e) && key.has(e.target + "|" + e.source)) e.cls = (e.cls + " pair").trim();
      else if (shown(e) && socle.has(e.target)) e.cls = (e.cls + " tosocle").trim();
      return e;
    });
  }

  return { D, color, fOut, fIn, sOut, sIn, gEdge, clusterView, drawEdges, descend, pathOf, under, fileView, egoView, toElk, positions, node, fIn, sOut, sIn, gEdge, clusterView, descend, pathOf, under, fileView, egoView, toElk, positions, node,
           base, dir, fileOfNode, symLabel, groupIds, archIds, gnum };
})(DATA);
