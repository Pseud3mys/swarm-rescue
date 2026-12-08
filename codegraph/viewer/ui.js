// ============================================================================ interface (DOM)
(function () {
  if (typeof document === "undefined") return;
  const D = CG.D, $ = s => document.querySelector(s), UI = window.UI = window.UI || {};
  const esc = s => String(s ?? "").replace(/[&<>"]/g, c => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));
  const vs = (path, line) => D.meta.root ? `<a class="vs" href="vscode://file/${encodeURI(D.meta.root + "/" + path)}${line ? ":" + line : ""}">ouvrir dans VS Code</a>` : "";
  $("#meta").textContent = `${D.meta.repo} · ${D.meta.rev} · généré ${D.meta.generated} · ${D.meta.method}`;

  const cy = cytoscape({
    container: $("#cy"), wheelSensitivity: 0.25, minZoom: 0.05, maxZoom: 3,
    style: [
      { selector: "node", style: { "label": "data(label)", "font-size": 11, "text-wrap": "wrap", "text-valign": "center", "text-halign": "center",
          "shape": "round-rectangle", "background-color": "data(color)", "background-opacity": 0.18,
          "border-width": 1, "border-color": "data(color)", "color": "#1f2328" } },
      { selector: "node[w]", style: { "width": "data(w)", "height": "data(h)" } },
      { selector: "node[kind='cluster']", style: { "background-opacity": 0.28, "border-width": 2, "font-size": 12 } },
      { selector: "node[kind='center']", style: { "background-opacity": 0.55, "border-width": 3, "font-weight": 600 } },
      { selector: "node[kind='extgroup'], node[kind='extfile']", style: { "background-opacity": 0.08, "border-style": "dashed" } },
      // rôle dans l'écran : foncé utilise les autres, clair (socle) est utilisé ; un seul réglage, l'intensité
      { selector: "node[role='haut']", style: { "background-opacity": 0.42, "border-width": 2 } },
      { selector: "node[role='socle']", style: { "background-opacity": 0.06, "border-opacity": 0.55, "color": "#6b7280" } },
      { selector: "node[doc = 1]", style: { "shape": "cut-rectangle", "font-style": "italic", "background-opacity": 0.1, "border-style": "solid" } },     // une doc
      { selector: "node[kind='file'][heat >= 2]", style: { "border-width": 2, "border-color": "#d97706" } },
      { selector: ":parent", style: { "text-valign": "top", "text-halign": "center", "text-margin-y": -4, "background-color": "#f0f0ec",
          "background-opacity": 0.6, "border-color": "#cfcfc8", "border-width": 1, "font-size": 11, "color": "#667085", "padding": 8 } },
      { selector: "node[kind='box']:parent", style: { "font-size": 13, "font-weight": 600, "background-color": "data(color)", "background-opacity": 0.07,
          "border-color": "data(color)", "border-width": 1.5, "color": "#3b4250" } },
      { selector: "node[kind='extbox']:parent", style: { "background-color": "data(color)", "background-opacity": 0.06, "border-color": "data(color)", "border-style": "dashed" } },
      { selector: "node[kind='file']:parent", style: { "background-color": "#fff", "background-opacity": 0.7, "border-color": "data(color)", "color": "#3b4250", "font-weight": 600 } },
      { selector: "node[kind='class']:parent", style: { "background-color": "#fff", "border-color": "#9aa3b2", "color": "#3b4250", "font-weight": 600 } },
      { selector: "edge", style: { "events": "no", "width": "data(w)", "line-color": "#9aa3b2", "target-arrow-color": "#9aa3b2", "target-arrow-shape": "triangle",
          "arrow-scale": 1.15, "curve-style": "straight", "opacity": 0.65, "z-compound-depth": "top" } },
      { selector: "edge.ext", style: { "line-style": "dashed", "opacity": 0.45 } },
      { selector: "edge.box, edge.tosocle", style: { "display": "none" } },
      { selector: "edge.tosocle.on", style: { "display": "element", "line-color": "#2f6feb", "target-arrow-color": "#2f6feb", "opacity": 0.85 } },
      { selector: "edge.detail", style: { "display": "none" } },
      { selector: "edge.detail.on", style: { "display": "element", "line-color": "#2f6feb", "target-arrow-color": "#2f6feb", "opacity": 0.85 } },
      { selector: "edge.text", style: { "line-style": "dotted", "line-color": "#b07aa1", "target-arrow-shape": "none", "opacity": 0.7 } },
      { selector: ".faded", style: { "opacity": 0.12 } },
      { selector: "node:selected", style: { "border-width": 3, "border-color": "#2f6feb" } },
      { selector: "node.hl", style: { "border-width": 4, "border-color": "#2f6feb", "border-style": "solid", "background-opacity": 0.4 } },
    ],
  });
  const elk = new ELK();
  const hist = [];
  let cur = null, k2 = false, depth = 2, drawToken = 0;

  // les docs : jamais la couleur d'une boîte de code (gris « papier »), et un bouton pour les ôter de la carte
  const DOC = "#6b7280";
  const isDoc = r => !!r && ((D.files[r] || {}).kind === "doc" || !!(D.symbols[r] || {}).doc
    || (r.endsWith("::<module>") && (D.files[CG.fileOfNode(r)] || {}).kind === "doc"));
  let showDocs = store("cg.docs") !== "0";
  async function draw(spec) {
    if (!showDocs) {
      const keep = spec.nodes.filter(n => !isDoc(n.ref)), ids = new Set(keep.map(n => n.id));
      spec = Object.assign({}, spec, { nodes: keep, edges: spec.edges.filter(e => ids.has(e.source) && ids.has(e.target)) });
    }
    const tok = ++drawToken;
    $("#busy").style.display = "block";
    const el = $("#cy"), aspect = Math.max(0.8, Math.min(2.5, el.clientWidth / Math.max(1, el.clientHeight)));
    const laid = await elk.layout(CG.toElk(spec, aspect));
    if (tok !== drawToken) return;
    if (spec.mode === "boxes") CG.relax(laid, spec);
    const pos = CG.positions(laid);
    cy.batch(() => {
      cy.elements().remove();
      cy.add(spec.nodes.map(n => ({ group: "nodes", data: Object.assign({}, n, { parent: n.parent || undefined, color: isDoc(n.ref) ? DOC : n.color || "#9aa3b2", doc: isDoc(n.ref) ? 1 : 0 }),
                                    position: pos[n.id] })));
      cy.add(CG.drawEdges(spec).map(e => ({ group: "edges", data: e, classes: e.cls || "" })));
    });
    cy.edges(".pair").forEach(placePair);           // après l'ajout : la taille des cases est alors connue
    fitReadable();
    if (UI.onDraw) UI.onDraw();                    // marques posées par d'autres modules (changements)
    $("#busy").style.display = "none";
  }

  // aller et retour : deux traits droits côte à côte, chacun décalé de son côté (à gauche de son sens), qui
  // partent et arrivent au bord des cases (les courbes de cytoscape dépassent leur cible quand les cases sont proches)
  function placePair(e) {
    const a = e.source(), b = e.target(), pa = a.position(), pb = b.position();
    let ux = pb.x - pa.x, uy = pb.y - pa.y; const L = Math.hypot(ux, uy) || 1; ux /= L; uy /= L;
    const d = 2 + (e.data("w") || 1) / 2, ox = uy * d, oy = -ux * d;
    const end = (n, sx, sy, k) => {                // sortie de la case, depuis son centre décalé, dans le sens (sx, sy)
      const hw = n.outerWidth() / 2, hh = n.outerHeight() / 2, x0 = k * ox, y0 = k * oy;
      let t = Infinity;
      if (Math.abs(sx) > 1e-6) t = Math.min(t, ((sx > 0 ? hw : -hw) - x0) / sx);
      if (Math.abs(sy) > 1e-6) t = Math.min(t, ((sy > 0 ? hh : -hh) - y0) / sy);
      return `${(x0 + t * sx).toFixed(1)}px ${(y0 + t * sy).toFixed(1)}px`;
    };
    e.style({ "source-endpoint": end(a, ux, uy, 1), "target-endpoint": end(b, -ux, -uy, 1) });
  }
  // cadrer, mais jamais au point de rendre le texte illisible : en dessous de 0,55 on garde 0,55 et on montre le
  // haut à gauche (le reste se parcourt à la souris)
  function fitReadable() {
    cy.fit(undefined, 24);
    cy.panBy({ x: 0, y: 14 }); cy.zoom({ level: cy.zoom() * 0.96, renderedPosition: { x: cy.width() / 2, y: cy.height() } });   // place pour la barre du haut
    if (cy.zoom() < 0.55) {
      const bb = cy.elements().boundingBox();
      cy.zoom(0.55);
      cy.pan({ x: 24 - bb.x1 * 0.55, y: 48 - bb.y1 * 0.55 });
    }
  }

  function go(view, arg, push = true) {
    $("#pop").style.display = "none";
    if (view === "overview") { view = "cluster"; arg = "root"; }
    if (view === "group") view = "cluster";
    if (view === "flow") {
      if (push && cur && !(cur.view === view && cur.arg === arg)) hist.push(cur);
      cur = { view, arg };
      $("#flow").style.display = "block"; tools("flow");
      crumbs(); UI.renderFlow(arg);
      if (arg in D.clusters) showCluster(arg); else if (arg in D.files) showFile(arg); else showSymbol(arg);
      $("#hint").textContent = "clic sur un nom : le déplier — Échap : retour";
      side(); toUrl();
      return;
    }
    $("#flow").style.display = "none";
    let spec;
    if (view === "cluster") {                    // le curseur va jusqu'au dernier niveau utile de cette boîte
      const mx = CG.maxDepth(arg || "root"); $("#r-depth").max = mx; if (depth > mx) setDepth(mx);
      spec = CG.clusterView(arg || "root", 8, depth); arg = spec.cid;
    }
    else if (view === "file") spec = CG.fileView(arg);
    else spec = CG.egoView(arg, k2 ? 2 : 1);
    if (push && cur && !(cur.view === view && cur.arg === arg)) hist.push(cur);
    cur = { view, arg };
    crumbs();
    draw(spec).then(() => { if (cur.view === view && cur.arg === arg) markOnScreen(); });
    if (view === "cluster") showCluster(arg); else if (view === "file") showFile(arg);
    else (arg in D.files ? showFile(arg) : showSymbol(arg));
    tools(view);
    const base = view === "ego" ? "à gauche ce qui l'utilise, à droite ce qu'il utilise · Échap : retour"
               : view === "file" ? "clic : détails · double-clic : lire · Échap : retour"
               : "clic : détails · double-clic : entrer dans la boîte · Échap : retour";
    $("#hint").textContent = spec.hidden ? `${spec.hidden} lien(s) plus faibles masqués · ${base}` : base;
    side(); toUrl();
  }
  // barre : carte / lire dit où l'on est ; les réglages propres à une vue sont à la fin (ils ne poussent rien)
  function tools(view) {
    $("#b-map").classList.toggle("on", view !== "flow"); $("#b-read").classList.toggle("on", view === "flow");
    $("#g-depth").style.display = view === "cluster" ? "" : "none";
    $("#b-k2").parentNode.style.display = view === "ego" ? "" : "none";
    $("#b-fit").parentNode.style.display = view === "flow" ? "none" : "";
    $("#legend").style.display = view === "flow" ? "none" : "";
    if (view !== "flow") legend(view);
  }
  // l'adresse de la page dit où l'on est : recharger la page y ramène
  function toUrl() {
    const q = new URLSearchParams({ v: cur.view, a: cur.arg || "root" });
    if (cur.view === "cluster") q.set("n", depth);
    if (cur.view === "ego" && k2) q.set("k", 2);
    try { history.replaceState(null, "", "#" + q); } catch (err) { /* page sans adresse modifiable */ }
  }
  function fromUrl() {
    const q = new URLSearchParams(location.hash.slice(1)), v = q.get("v"), a = q.get("a");
    const known = a && (a in D.clusters || a in D.files || a in D.symbols);
    if (!known || !["cluster", "file", "ego", "flow"].includes(v)) return ["cluster", "root"];
    if (q.get("n")) depth = Math.max(1, Math.min(12, +q.get("n") || 2));
    k2 = q.get("k") === "2";
    return [v, a];
  }
  function back() { if (hist.length) { const h = hist.pop(); go(h.view, h.arg, false); } }

  // le dernier niveau de l'arbre où se trouve l'écran courant
  function screenCluster() {
    if (!cur) return "root";
    if (cur.view === "cluster" || cur.arg in D.clusters) return cur.arg;
    const f = cur.arg in D.files ? cur.arg : CG.fileOfNode(cur.arg);
    return D.files[f] ? D.files[f].path[D.files[f].path.length - 1] : "root";
  }
  function crumbs() {
    const cl = screenCluster();
    const parts = CG.pathOf(cl).map(c => `<a data-go="cluster:${esc(c)}">${esc(c === "root" ? D.meta.repo : D.clusters[c].name)}</a>`);
    if (cur.view !== "cluster" && !(cur.arg in D.clusters)) {
      const f = cur.arg in D.files ? cur.arg : CG.fileOfNode(cur.arg);
      parts.push(`<a data-go="file:${esc(f)}">${esc(CG.base(f))}</a>`);
      if (cur.view === "flow" && !(cur.arg in D.files)) parts.push(`<a data-go="flow:${esc(cur.arg)}">${esc(CG.symLabel(cur.arg))}</a>`);
      if (cur.view === "ego") parts.push(`voisinage${cur.arg in D.files ? "" : " de " + esc(CG.symLabel(cur.arg))}${k2 ? " (2 sauts)" : ""}`);
    }
    if (cur.view === "flow") parts.push("lecture");
    $("#crumbs").innerHTML = parts.join(" › ");
  }

  // ---- panneau de détails
  const fileLink = f => `<span class="go" data-go="file:${esc(f)}"><span class="sw" style="background:${CG.color[D.files[f].g]}"></span>${esc(CG.base(f))}</span>`;
  const symLink = s => `<span class="go" data-go="flow:${esc(s)}">${esc(CG.symLabel(s))}</span>`;
  const clLink = c => `<span class="go" data-go="cluster:${esc(c)}"><span class="sw" style="background:${D.clusters[c].g ? CG.color[D.clusters[c].g] : "#9aa3b2"}"></span>${esc(c === "root" ? D.meta.repo : D.clusters[c].name)}</span>`;
  const groupLink = g => clLink(g);
  Object.assign(UI, { $, esc, clLink, symLink, fileLink, go, cur: () => cur, cy });
  function list(items, n = 12) {
    if (!items.length) return `<div class="mute small">aucun</div>`;
    return `<ul class="l">${items.slice(0, n).map(([h, v]) => `<li>${h}<span class="n">${v ?? ""}</span></li>`).join("")}</ul>` +
      (items.length > n ? `<div class="mute small">+ ${items.length - n} autres</div>` : "");
  }
  function showCluster(c) {
    const K = D.clusters[c];
    const isRoot = c === "root";
    const files = CG.under[c] || [];
    // liens vers les autres boîtes du même niveau (frères), et vers le reste du dépôt
    const myPath = CG.pathOf(c), outW = {}, inW = {};
    const sepOf = b => { const pb = D.files[b].path; let l = 0; while (l < pb.length && l < myPath.length && pb[l] === myPath[l]) l++; return l < pb.length ? pb[l] : null; };
    const inside = new Set(files);
    for (const f of files) {
      for (const [b, w] of CG.fOut[f] || []) if (!inside.has(b)) { const x = sepOf(b); if (x) outW[x] = (outW[x] || 0) + w; }
      for (const [a, w] of CG.fIn[f] || []) if (!inside.has(a)) { const x = sepOf(a); if (x) inW[x] = (inW[x] || 0) + w; }
    }
    const srt = o => Object.entries(o).sort((a, b) => b[1] - a[1]);
    const G = K.g ? D.groups[K.g] : null;
    const views = (G && G.views || []).map(v => `<div><a class="vs" href="${esc(v.href)}">${esc(v.title)}</a></div>`).join("");
    const health = files.filter(f => D.files[f].health.score > 0).sort((a, b) => D.files[b].health.score - D.files[a].health.score);
    const moved = isRoot && D.meta.moved.length ? `<div class="reason">${D.meta.moved.length} fichier(s) ont changé de groupe depuis la génération précédente : ${D.meta.moved.slice(0, 8).map(esc).join(", ")}</div>` : "";
    $("#details").innerHTML = `<h2>${esc(isRoot ? D.meta.repo : K.name)}</h2>
      <div class="mute small">${isRoot ? "dépôt entier" : esc(c) + " · dans " + CG.pathOf(c).slice(0, -1).map(clLink).join(" › ")}</div>
      ${K.desc ? `<div class="doc">${esc(K.desc)}</div>` : ""}${views}${moved}
      <div><button data-go="flow:${esc(c)}">lire</button></div>
      <div class="kpi"><div><b>${K.n}</b> fichiers</div><div><b>${(K.lines / 1000).toFixed(1)}</b> k lignes</div>${isRoot ? `<div><b>${Object.keys(D.symbols).length}</b> symboles</div>` : ""}</div>
      ${isRoot ? `<div class="small mute">Boîtes trouvées automatiquement d'après les liens entre fichiers (imports, appels), avec une légère préférence pour garder ensemble les fichiers d'un même dossier ; elles restent stables d'une génération à l'autre. Noms et résumés : écrits par un petit modèle quand il y en a (codegraph/describe.py), sinon tirés des dossiers et des fichiers. Double-clic sur une boîte : elle devient l'écran et se redivise.</div>` : ""}
      <h3>Contenu</h3>${list(K.children.map(x => [clLink(x), D.clusters[x].n + " f."]).concat(K.files.map(f => [fileLink(f), D.files[f].lines + " l."])), 30)}
      ${!isRoot ? `<h3>Fichiers représentatifs</h3><div class="small mute">au milieu de la boîte : utilisés et utilisateurs</div>${list(K.central.map(f => [fileLink(f), D.files[f].role]))}` : ""}
      ${!isRoot ? `<h3>Dossiers</h3>${list(K.dirs.map(([d, n]) => [esc(d), n]), 6)}` : ""}
      ${!isRoot ? `<h3>Utilise</h3>${list(srt(outW).map(([x, w]) => [clLink(x), w.toFixed(1)]), 8)}` : ""}
      ${!isRoot ? `<h3>Utilisé par</h3>${list(srt(inW).map(([x, w]) => [clLink(x), w.toFixed(1)]), 8)}` : ""}
      ${health.length ? `<h3>Fichiers à revoir</h3>${list(health.map(f => [fileLink(f), D.files[f].health.score]), 8)}` : ""}`;
  }
  function showFile(f) {
    const F = D.files[f], H = F.health;
    const outs = (CG.fOut[f] || []).slice().sort((a, b) => b[1] - a[1]);
    const ins = (CG.fIn[f] || []).slice().sort((a, b) => b[1] - a[1]);
    const kinds = k => Object.entries(k).map(([a, b]) => a).join(", ");
    const syms = F.syms.filter(s => D.symbols[s].k !== "method").map(s => [symLink(s), "l." + D.symbols[s].l]);
    $("#details").innerHTML = `<h2>${esc(CG.base(f))}</h2><div class="mute small">${esc(f)} · ${vs(f, 1)}</div>
      <div class="small">dans ${CG.pathOf(F.path[F.path.length - 1]).slice(1).map(clLink).join(" › ")}</div>
      ${F.titre ? `<div class="sub"><b>${esc(F.titre)}</b></div>` : ""}${F.resume ? `<div class="doc">${esc(F.resume)}</div>` : ""}${F.doc && F.doc !== F.resume ? `<div class="doc">${esc(F.doc)}</div>` : ""}${F.error ? `<div class="reason">${esc(F.error)}</div>` : ""}
      <div class="kpi"><div><b>${F.lines}</b> lignes</div><div>rôle <b>${F.role}</b></div><div>dépendu <b>#${F.rank}</b></div><div><b>${H.units}</b> unités</div>
        ${H.cohesion != null ? `<div>cohésion <b>${H.cohesion}</b></div>` : ""}<div><b>${H.commits}</b> commits</div></div>
      <div><button data-go="flow:${esc(f)}">lire</button> <button data-go="ego:${esc(f)}">voisinage</button> <button data-go="file:${esc(f)}">intérieur</button></div>
      ${H.reasons.length ? "<h3>Rangement : à revoir ?</h3>" + H.reasons.map(r => `<div class="reason">${esc(r)}</div>`).join("") : ""}
      <h3>Utilise</h3>${list(outs.map(([b, w, k]) => [fileLink(b), kinds(k)]))}
      <h3>Utilisé par</h3>${list(ins.map(([a, w, k]) => [fileLink(a), kinds(k)]))}
      <h3>Proches par le texte</h3>${list(F.text.map(([b, s]) => [fileLink(b), s.toFixed(2)]), 6)}
      ${H.cochange.length ? "<h3>Change souvent avec</h3>" + list(H.cochange.map(([b, n]) => [D.files[b] ? fileLink(b) : esc(b), n + "×"]), 6) : ""}
      <h3>Contenu</h3>${list(syms, 40)}`;
  }
  function showSymbol(s) {
    const S = D.symbols[s];
    const f = CG.fileOfNode(s);
    const outs = (CG.sOut[s] || []).slice().sort((a, b) => b[1] - a[1]);
    const ins = (CG.sIn[s] || []).slice().sort((a, b) => b[1] - a[1]);
    const lbl = x => `${symLink(x)} <span class="mute small">${esc(CG.base(CG.fileOfNode(x)))}</span>`;
    const methods = S && S.k === "class" ? D.files[f].syms.filter(x => x.startsWith(s + ".")).map(x => [symLink(x), "l." + D.symbols[x].l]) : [];
    $("#details").innerHTML = `<h2>${esc(CG.symLabel(s))}</h2><div class="mute small">${S ? S.k + " · " : ""}${fileLink(f)}${S ? " · l." + S.l + "-" + S.e + " · " + vs(f, S.l) : ""}</div>
      ${S && S.r ? `<div class="doc">${esc(S.r)}</div>` : ""}${S && S.d && S.d !== S.r ? `<div class="doc">${esc(S.d)}</div>` : ""}
      <div><button data-go="flow:${esc(s)}">lire</button> <button data-go="ego:${esc(s)}">voisinage</button> <button data-go="file:${esc(f)}">fichier</button></div>
      ${methods.length ? "<h3>Méthodes</h3>" + list(methods, 60) : ""}
      <h3>Appelle / utilise</h3>${list(outs.map(([x, w, k]) => [lbl(x), k === "i" ? "hérite" : ""]), 20)}
      <h3>Appelé par</h3>${list(ins.map(([x, w, k]) => [lbl(x), k === "i" ? "hérite" : ""]), 20)}`;
  }

  // ---- liste de gauche
  let tab = "tree";
  // arbre = la même hiérarchie que le graphe ; ouvert sur l'écran courant ; survol d'une ligne = la boîte s'allume
  function sideTree() {
    const here = screenCluster(), open = new Set(CG.pathOf(here));
    const curFile = cur && cur.view !== "cluster" ? (cur.arg in D.files ? cur.arg : CG.fileOfNode(cur.arg)) : null;
    const pad = d => `padding-left:${6 + d * 13}px`;
    function rowC(c, d) {
      const K = D.clusters[c], col = K.g ? CG.color[K.g] : "#9aa3b2";
      const kids = K.children.length + K.files.length;
      const cls = "row" + (c === here ? " here" : "");
      const head = `<div class="${cls}" data-go="cluster:${esc(c)}" data-ref="${esc(c)}" style="${pad(d)}"><span class="car">${kids ? (open.has(c) ? "▾" : "▸") : ""}</span><span class="sw" style="background:${col}"></span><span class="nm" title="${esc(K.name + (K.desc ? "\n" + K.desc : ""))}">${esc(c === "root" ? D.meta.repo : K.name)}</span><span class="ct">${K.n}</span></div>`;
      if (!open.has(c)) return head;
      return head + K.children.map(x => rowC(x, d + 1)).join("") + K.files.map(f => rowF(f, d + 1)).join("");
    }
    function rowF(f, d) {
      const F = D.files[f];
      return `<div class="row file${f === curFile ? " here" : ""}" data-go="file:${esc(f)}" data-ref="${esc(f)}" style="${pad(d)}" title="${esc(f + (F.titre ? "\n" + F.titre : "") + (F.resume ? "\n" + F.resume : ""))}"><span class="car"></span><span class="sw" style="background:${F.kind === "doc" ? DOC : CG.color[F.g]};opacity:.45"></span><span class="nm">${esc(CG.base(f))}</span><span class="ct">${F.lines}</span></div>`;
    }
    $("#list").innerHTML = `<div class="tree">${rowC("root", 0)}</div>`;
    const h = $("#list .row.here"); if (h) h.scrollIntoView({ block: "nearest" });
  }
  // la boîte visible qui représente un élément de l'arbre (lui-même, ou la boîte qui le contient à l'écran)
  function visibleNodeFor(ref) {
    const direct = cy.nodes().filter(n => n.data("ref") === ref);
    if (direct.length) return direct;
    const p = ref in D.files ? D.files[ref].path : CG.pathOf(ref);
    for (let i = p.length - 1; i >= 0; i--) { const n = cy.nodes().filter(x => x.data("ref") === p[i]); if (n.length) return n; }
    return cy.collection();
  }
  function markOnScreen() {
    document.querySelectorAll("#list .row[data-ref]").forEach(r => {
      const vis = cy.nodes().some(n => n.data("ref") === r.dataset.ref);
      r.classList.toggle("onscreen", vis); r.classList.toggle("dim", !vis && !r.classList.contains("here"));
    });
  }
  function sideHealth() {
    const fs = Object.keys(D.files).filter(f => D.files[f].health.score > 0).sort((a, b) => D.files[b].health.score - D.files[a].health.score);
    $("#list").innerHTML = `<div class="small mute" style="margin-bottom:6px">${fs.length} fichiers avec au moins un indice (cohésion, unités mal placées, dossier ≠ groupe, co-changements, taille). Des pistes à relire, pas des erreurs.</div>` +
      fs.map(f => `<div class="res" data-go="file:${esc(f)}"><b>${D.files[f].health.score}</b> ${esc(CG.base(f))}<span class="k">${esc(CG.dir(f))}</span><div class="small mute">${esc(D.files[f].health.reasons[0] || "")}</div></div>`).join("");
  }
  function sideSearch(q) {
    q = q.toLowerCase();
    const res = [];
    for (const f in D.files) if (f.toLowerCase().includes(q)) res.push(["file:" + f, CG.base(f), CG.dir(f), 2 + (CG.base(f).toLowerCase().startsWith(q) ? 2 : 0)]);
    for (const s in D.symbols) { const S = D.symbols[s]; if (S.q.toLowerCase().includes(q)) res.push(["ego:" + s, S.q, CG.base(S.f), 1 + (S.n.toLowerCase().startsWith(q) ? 2 : 0) + (S.k === "class" ? 1 : 0)]); }
    res.sort((a, b) => b[3] - a[3] || a[1].length - b[1].length);
    $("#list").innerHTML = res.slice(0, 60).map(([go, n, k]) => `<div class="res" data-go="${esc(go)}">${esc(n)}<span class="k">${esc(k)}</span></div>`).join("") || `<div class="mute">rien</div>`;
  }
  // les dossiers tels qu'ils sont rangés (l'autre arborescence) ; ouverts sur le fichier courant
  function sideDirs() {
    const curFile = cur && cur.arg && !(cur.arg in D.clusters) ? (cur.arg in D.files ? cur.arg : CG.fileOfNode(cur.arg)) : null;
    const tree = {};
    for (const f of Object.keys(D.files).sort()) { let t = tree; const p = f.split("/"); for (const d of p.slice(0, -1)) t = t[d + "/"] = t[d + "/"] || {}; t[p[p.length - 1]] = f; }
    const pad = d => `padding-left:${6 + d * 13}px`;
    const rec = (t, d, prefix) => Object.keys(t).sort((a, b) => (b.endsWith("/") - a.endsWith("/")) || (a < b ? -1 : 1)).map(k => {
      if (typeof t[k] === "string") { const f = t[k]; return `<div class="row file${f === curFile ? " here" : ""}" data-go="flow:${esc(f)}" data-ref="${esc(f)}" style="${pad(d)}" title="${esc(D.files[f].titre || "")}"><span class="car"></span><span class="sw" style="background:${D.files[f].kind === "doc" ? DOC : CG.color[D.files[f].g]};opacity:.45"></span><span class="nm">${esc(k)}</span><span class="ct">${D.files[f].lines}</span></div>`; }
      const full = prefix + k, open = curFile && curFile.startsWith(full);
      return `<details${open ? " open" : ""}><summary class="row dirrow" style="${pad(d)}"><span class="nm">${esc(k)}</span></summary>${rec(t[k], d + 1, full)}</details>`;
    }).join("");
    $("#list").innerHTML = `<div class="tree ftree">${rec(tree, 0, "")}</div>`;
    const h = $("#list .row.here"); if (h) h.scrollIntoView({ block: "nearest" });
  }
  function side() { const q = $("#q").value.trim(); if (q) sideSearch(q); else if (tab === "tree") sideTree(); else if (tab === "dirs") sideDirs(); else if (tab === "changes" && UI.sideChanges) UI.sideChanges(); else sideHealth(); }

  // ---- événements
  document.addEventListener("click", e => {
    const t = e.target.closest("[data-go]");
    if (!t) return;
    e.preventDefault();
    const v = t.getAttribute("data-go"), i = v.indexOf(":");
    go(v.slice(0, i), v.slice(i + 1) || null);
  });
  $("#q").addEventListener("input", side);
  const setTab = t => { tab = t; for (const x of ["tree", "dirs", "health", "changes"]) $("#tab-" + x).classList.toggle("on", x === t); side(); };
  $("#tab-tree").onclick = () => setTab("tree");
  $("#tab-dirs").onclick = () => setTab("dirs");
  $("#tab-health").onclick = () => setTab("health");
  $("#tab-changes").onclick = () => setTab("changes");
  $("#b-read").onclick = () => cur && cur.view !== "flow" && go("flow", cur ? (cur.view === "cluster" ? cur.arg : cur.arg) : "root");
  $("#b-map").onclick = () => { if (!cur || cur.view !== "flow") return; const a = cur.arg; if (a in D.clusters) go("cluster", a); else go("file", a in D.files ? a : CG.fileOfNode(a)); };
  $("#b-back").onclick = back;
  $("#b-top").onclick = () => go("cluster", "root");
  $("#list").addEventListener("mouseover", e => {
    const r = e.target.closest(".row[data-ref]"); cy.nodes().removeClass("hl");
    if (r) visibleNodeFor(r.dataset.ref).addClass("hl");
  });
  $("#list").addEventListener("mouseleave", () => cy.nodes().removeClass("hl"));
  $("#b-fit").onclick = () => cy.fit(undefined, 24);
  $("#b-docs").classList.toggle("on", showDocs);
  $("#b-docs").onclick = () => { showDocs = !showDocs; store("cg.docs", showDocs ? "1" : "0"); $("#b-docs").classList.toggle("on", showDocs); if (cur && cur.view !== "flow") go(cur.view, cur.arg, false); };
  // niveaux montrés : un curseur ; entrer dans une boîte (double-clic) en consomme un
  function setDepth(d) { depth = Math.max(1, Math.min(+$("#r-depth").max || 12, d)); $("#r-depth").value = depth; $("#v-depth").textContent = depth; }
  $("#r-depth").oninput = () => { setDepth(+$("#r-depth").value); if (cur && cur.view === "cluster") go("cluster", cur.arg, false); };
  $("#b-k2").onclick = () => { k2 = !k2; $("#b-k2").classList.toggle("on", k2); if (cur && cur.view === "ego") go("ego", cur.arg, false); };
  document.addEventListener("keydown", e => { if (e.key === "Escape" && document.activeElement !== $("#q")) back(); });
  // bulle au clic simple : nom et description de l'élément, à côté de lui
  function pop(n) {
    const d = n.data(), r = d.ref, el = $("#pop");
    if (!r) { el.style.display = "none"; return; }
    let name, kind, title = "", desc = "";
    if (r in D.clusters) { const K = D.clusters[r]; name = r === "root" ? D.meta.repo : K.name; kind = `${K.n} fichiers · ${(K.lines / 1000).toFixed(1)} k lignes`; desc = K.desc || ""; }
    else if (r in D.files) { const F = D.files[r]; name = CG.base(r); kind = `fichier · ${F.lines} lignes · ${F.role}`; title = F.titre || ""; desc = F.resume || F.doc || ""; }
    else { const S = D.symbols[r]; name = CG.symLabel(r); kind = S ? `${S.k} · ${CG.base(S.f)} l.${S.l}` : ""; desc = S ? (S.r || S.d || "") : ""; }
    el.innerHTML = `<b>${esc(name)}</b><div class="mute small">${esc(kind)}</div>${title ? `<div class="t">${esc(title)}</div>` : ""}` +
      `<div class="d">${desc ? esc(desc) : '<span class="mute">pas encore de description</span>'}</div>` +
      `<div class="h">double-clic : ${r in D.clusters ? "entrer" : r in D.files ? "lire (schéma et déroulés)" : "lire"}</div>`;
    el.style.display = "block";
    try {
      const bb = n.renderedBoundingBox(), W = $("#main").clientWidth, H = $("#main").clientHeight;
      const w = el.offsetWidth || 300, h = el.offsetHeight || 80;
      let x = bb.x2 + 10, y = bb.y1;
      if (x + w > W - 8) x = Math.max(8, bb.x1 - w - 10);
      el.style.left = x + "px"; el.style.top = Math.max(8, Math.min(y, H - h - 8)) + "px";
    } catch (err) { el.style.left = "10px"; el.style.top = "10px"; }
  }
  const unpop = () => { $("#pop").style.display = "none"; };
  cy.on("viewport", unpop);
  cy.on("tap", "node", e => {
    pop(e.target);
    const d = e.target.data();
    cy.elements().removeClass("faded");
    cy.edges(".detail, .tosocle").removeClass("on");          // les liens case à case de ce qu'on a cliqué
    const inner = e.target.union(e.target.descendants());
    if (e.target.isParent()) {                     // un grand carré : les liens entre ce qu'il contient, rien d'autre
      const ed = inner.connectedEdges().filter(x => inner.contains(x.source()) && inner.contains(x.target()));
      ed.filter(".detail, .tosocle").addClass("on");
      cy.elements().not(inner).not(ed).not(e.target.ancestors()).addClass("faded");
    } else {
      inner.connectedEdges(".detail, .tosocle").addClass("on");
      const nb = e.target.closedNeighborhood().union(e.target.ancestors());
      cy.elements().not(nb).not(nb.ancestors()).addClass("faded");
    }
    document.querySelectorAll("#list .row.sel").forEach(r => r.classList.remove("sel"));
    if (!d.ref) return;
    const row = document.querySelector(`#list .row[data-ref="${CSS.escape(d.ref)}"]`);
    if (row) { row.classList.add("sel"); row.scrollIntoView({ block: "nearest" }); }
    if (d.ref in D.clusters) showCluster(d.ref);
    else if (d.ref in D.files) showFile(d.ref);
    else showSymbol(d.ref);
  });
  cy.on("tap", e => { if (e.target === cy) { cy.elements().removeClass("faded"); cy.edges(".detail, .tosocle").removeClass("on"); unpop(); } });
  cy.on("mouseover", "node", e => {
    const r = e.target.data("ref"); if (!r) return;
    const row = document.querySelector(`#list .row[data-ref="${CSS.escape(r)}"]`); if (row) row.classList.add("sel");
  });
  cy.on("mouseout", "node", e => {
    const r = e.target.data("ref"); if (!r) return;
    const row = document.querySelector(`#list .row[data-ref="${CSS.escape(r)}"]`); if (row && !e.target.selected()) row.classList.remove("sel");
  });
  // double-clic : la boîte devient l'écran ; un fichier montre son intérieur ; un symbole, son voisinage
  cy.on("dbltap", "node", e => {
    const d = e.target.data();
    if (!d.ref) return;
    if (d.ref in D.clusters) { setDepth(depth - 1); go("cluster", d.ref); }
    else if (d.ref in D.files && D.files[d.ref].kind === "doc") go(cur.view === "file" && cur.arg === d.ref ? "ego" : "file", d.ref);
    else if (d.ref in D.files) go(cur.view === "file" && cur.arg === d.ref ? "ego" : "flow", d.ref);   // un fichier : sa lecture (schéma, déroulés)
    else if (D.symbols[d.ref] && D.symbols[d.ref].doc) go("ego", d.ref);       // une section : ce qu'elle cite
    else go("flow", d.ref);
  });
  // réglages gardés d'une visite à l'autre (si le navigateur le permet)
  function store(k, v) { try { if (v === undefined) return localStorage.getItem(k); localStorage.setItem(k, v); } catch (err) { return null; } }
  // panneaux de gauche et de droite : on peut les fermer pour agrandir la carte (le choix est gardé)
  const panes = { left: "noleft", right: "noright" };
  const setPane = (k, show, redraw = true) => {
    $("#app").classList.toggle(panes[k], !show); $("#b-" + k).classList.toggle("on", show);
    store("cg.pane." + k, show ? "1" : "0");
    if (!redraw) return;
    cy.resize(); if (window.__fcy) window.__fcy.resize();
    if (!cur || cur.view !== "flow") fitReadable();
  };
  for (const k of Object.keys(panes)) {
    setPane(k, store("cg.pane." + k) !== "0", false);
    $("#b-" + k).onclick = () => setPane(k, $("#app").classList.contains(panes[k]));
  }
  // légende des liens, repliable (le choix est gardé)
  const line = (o = {}) => `<svg width="38" height="12"><line x1="2" y1="6" x2="29" y2="6" stroke="${o.c || "#9aa3b2"}" stroke-width="${o.w || 2}"` +
    `${o.dash ? ` stroke-dasharray="${o.dash}"` : ""}/>${o.noArrow ? "" : `<path d="M28 1.5 L37 6 L28 10.5 z" fill="${o.c || "#9aa3b2"}"/>`}</svg>`;
  const pair = `<svg width="38" height="12"><line x1="2" y1="3" x2="29" y2="3" stroke="#9aa3b2" stroke-width="3"/><path d="M28 0 L37 3 L28 6 z" fill="#9aa3b2"/>` +
    `<line x1="9" y1="9.5" x2="36" y2="9.5" stroke="#9aa3b2" stroke-width="1"/><path d="M10 7 L2 9.5 L10 12 z" fill="#9aa3b2"/></svg>`;
  const sq = (op, bw, bo = 1) => `<span class="sq" style="background:rgba(78,121,167,${op});border:${bw}px solid rgba(78,121,167,${bo})"></span>`;
  // les mots suivent la vue : la carte parle de fichiers qui s'utilisent, un fichier de fonctions qui s'appellent
  const LEG = {
    cluster: { v: "utilise", vv: "s'utilisent", out: "vers une boîte hors de l'écran", r: "est utilisé", soc: "un fichier socle (clair)", heat: 1 },
    file: { v: "appelle", vv: "s'appellent", out: "vers un autre fichier", r: "est appelée", soc: "une fonction outil (claire)", cls: 1 },
    ego: { v: "utilise", vv: "s'utilisent", text: 1 },
  };
  function legend(view) {
    const L = LEG[view] || LEG.cluster;
    $("#leg-body").innerHTML = [
      [line({ w: 1 }) + line({ w: 4 }), `${L.v} (plus épais : plus souvent)`],
      [pair, `${L.vv} l'un l'autre (un trait par sens)`],
      L.out && [line({ dash: "4 3" }), L.out],
      [line({ c: "#2f6feb" }), "liens de la case cliquée"],
      L.soc && [sq(0.42, 2) + sq(0.18, 1) + sq(0.06, 1, 0.55), `${L.v} · les deux · ${L.r}`],
      L.soc && ["", `<span class='mute'>${L.soc} : ses liens au clic</span>`],
      L.cls && [`<span class="sq" style="background:#fff;border:1px solid #9aa3b2;width:26px"></span>`, "une classe et ses méthodes"],
      L.heat && [sq(0.18, 2).replace(/border:[^"]*/, "border:2px solid #d97706"), "fichier à revoir"],
      L.text && [line({ c: "#b07aa1", dash: "1.5 3", noArrow: 1 }), "proches par le texte"],
    ].filter(Boolean).map(([k, t]) => `<div class="li"><span class="k">${k}</span>${t}</div>`).join("");
  }
  const setLeg = show => { $("#legend").classList.toggle("closed", !show); store("cg.legend", show ? "1" : "0"); };
  setLeg(store("cg.legend") !== "0");
  $("#b-leg").onclick = () => setLeg($("#legend").classList.contains("closed"));

  const [v0, a0] = fromUrl();
  setDepth(depth); $("#b-k2").classList.toggle("on", k2);
  go(v0, a0, false);
})();
