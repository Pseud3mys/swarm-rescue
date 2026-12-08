// ============================================================================ vue locale : interface (DOM)
// Deux façons de regarder le même élément (la question du niveau est en tête, voir QUESTION dans flow_core.js) :
//   Lecture : linéaire. Une ligne par appel : qui est appelé et ce qu'il fait ; le code et la ligne au survol ;
//             si / boucles en blocs ; ▸ déplie un appel sur place.
//   Schéma  : qui appelle qui dans une classe ou un fichier, dans l'ordre (numéros), sous condition (pointillés),
//             en boucle (bleu) ; un clic montre le déroulé de la case dans le panneau de droite.
(function () {
  if (typeof document === "undefined") return;
  const D = CG.D, { $, esc, clLink } = UI;
  const short = (s, n) => !s ? "" : s.length > n ? s.slice(0, n).replace(/[\s,;:]+\S*$/, "") + "…" : s;
  // l'idée principale d'une description (dans les listes) : ce qui vient avant « : », « ; » ou une parenthèse
  const gist = s => short(String(s || "").split(/\s[:;(]|\.\s/)[0].replace(/\.$/, ""), 90);
  const fcol = r => { const f = r in D.files ? r : CG.fileOfNode(r); return D.files[f] ? CG.color[D.files[f].g] : "#9aa3b2"; };
  const nameOf = r => r in D.clusters ? D.clusters[r].name : r in D.files ? CG.base(r) : CG.symLabel(r);
  const link = r => `<span class="go" data-go="flow:${esc(r)}" title="${esc(CG.summaryOf(r) || "")}">${esc(nameOf(r))}</span>`;
  const jump = r => `<span class="go" data-go="flow:${esc(r)}" title="ouvrir">↗</span>`;
  let mode = "lecture";

  function chip(t, from) {
    const where = CG.boxOf(t) ? D.clusters[CG.boxOf(t)].name : "";
    const ext = from && CG.boxOf(t) !== CG.boxOf(from);
    return `<span class="tg${ext ? " ext" : ""}" data-x="${esc(t)}" title="${esc((CG.summaryOf(t) || "") + (where ? " · " + where : ""))}">` +
      `<span class="sw" style="background:${fcol(t)}"></span>${esc(CG.symLabel(t))}</span>`;
  }
  const slot = stack => `<div class="slot" data-stack="${esc(stack.join("|"))}"></div>`;

  // ---- lecture : une ligne par appel
  function stepLine([, kind, text, line, tg], from, stack) {
    const main = tg[0], what = main ? CG.summaryOf(main) : "";
    return `<div class="st" title="l.${line} · ${esc(text)}">${kind === "renvoie" ? `<span class="kw ret">renvoie</span>` : ""}` +
      (main ? chip(main, from) : `<code>${esc(short(text, 60))}</code>`) +
      (what ? `<span class="sm">${esc(gist(what))}</span>` : "") +
      tg.slice(1).map(t => chip(t, from)).join("") + `</div>` + slot(stack);
  }
  function stepsHTML(sk, from, stack) {
    if (!sk.length) return "";
    let html = "";
    const open = [];
    for (const st of sk) {
      const [d, kind, text, line, tg] = st;
      while (open.length && open[open.length - 1] >= d) { html += "</div></div>"; open.pop(); }
      if (kind === "appel" || kind === "renvoie") { html += stepLine(st, from, stack); continue; }
      html += `<div class="blk k-${kind}"><div class="bh" title="l.${line}"><span class="kw">${esc(short(text, 80))}${kind === "boucle" ? " ↻" : ""}</span>` +
        tg.map(t => chip(t, from)).join("") + `</div>` + slot(stack) + `<div class="bb">`;
      open.push(d);
    }
    while (open.length) { html += "</div></div>"; open.pop(); }
    return html;
  }
  function expandChip(el) {
    const t = el.dataset.x, row = el.closest(".st, .fitem, .bh"), s = row && row.nextElementSibling;
    if (!s || !s.classList.contains("slot")) return;
    const box = s.querySelector(`:scope > .sub[data-x="${CSS.escape(t)}"]`);
    if (box) { box.remove(); el.classList.remove("open"); return; }
    const stack = (s.dataset.stack || "").split("|").filter(Boolean);
    const inner = stack.includes(t) ? "" : stepsHTML(CG.steps(t), t, stack.concat([t]));
    const html = stack.includes(t) ? `<div class="lead">déjà ouvert plus haut</div>` : inner || `<div class="lead">rien d'autre dans le dépôt</div>`;
    s.insertAdjacentHTML("beforeend", `<div class="sub" data-x="${esc(t)}">${html}</div>`);
    el.classList.add("open");
  }
  function itemsHTML(items) {
    return items.map(({ id }) => {
      const sum = CG.summaryOf(id);
      if (id in D.files) return `<div class="fitem">${link(id)}${D.files[id].titre ? ` <span class="sm">${esc(D.files[id].titre)}</span>` : ""}</div>`;
      return `<div class="fitem">${chip(id, null)}${sum ? `<span class="sm">${esc(gist(sum))}</span>` : ""}</div>` + slot([]);
    }).join("");
  }
  function componentsHTML(F) {
    return `<div class="sec"><h3>Composants</h3><table class="state">` +
      F.components.map(c => `<tr><td>${esc(c.attr)}</td><td>${link(c.ref)}</td><td class="sm">${esc(gist(CG.summaryOf(c.ref)))}</td></tr>`).join("") + `</table></div>`;
  }
  function sharedHTML(F) {
    const famId = n => F.family.find(x => D.symbols[x].n === n);
    const meth = m => {
      const i = m.indexOf("."), id = i < 0 ? F.ref + "." + m : (famId(m.slice(0, i)) || "") + "." + m.slice(i + 1);
      return D.symbols[id] ? `<span class="go" data-go="flow:${esc(id)}">${esc(m)}</span>` : esc(m);
    };
    const rows = F.shared.slice(0, 40).map(x => `<tr><td>${esc(x.attr)}</td><td>${x.w.map(meth).join(", ")}</td><td>${x.r.slice(0, 6).map(meth).join(", ")}${x.r.length > 6 ? ` +${x.r.length - 6}` : ""}</td></tr>`).join("");
    return `<details class="sec"><summary><h3 style="display:inline">État partagé (${F.shared.length})</h3></summary>` +
      `<table class="state"><tr><th></th><th>écrit dans</th><th>lu dans</th></tr>${rows}</table></details>`;
  }

  // ---- schéma (cytoscape + ELK en couches, de gauche à droite)
  let fcy = null, elk = null, drawTok = 0;
  const FSTYLE = [
    { selector: "node", style: { "label": "data(label)", "font-size": 12, "text-wrap": "wrap", "text-valign": "center", "text-halign": "center",
        "shape": "round-rectangle", "background-color": "data(color)", "background-opacity": 0.14, "border-width": 1,
        "border-color": "data(color)", "color": "#1f2328", "width": "data(w)", "height": "data(h)" } },
    { selector: "node[kind='entry']", style: { "border-width": 2.5, "font-weight": 600 } },
    { selector: "node[kind='fam']", style: { "border-style": "dashed", "background-opacity": 0.06 } },
    { selector: "node[kind='center']", style: { "border-width": 3, "border-color": "#2f6feb", "background-opacity": 0.35 } },
    { selector: "edge", style: { "width": 1.3, "line-color": "#8b93a1", "target-arrow-color": "#8b93a1", "target-arrow-shape": "triangle",
        "arrow-scale": 0.8, "curve-style": "bezier", "label": "data(n)", "font-size": 10, "color": "#3b4250",
        "text-background-color": "#fff", "text-background-opacity": 1, "text-background-padding": 1 } },
    { selector: "edge.cond", style: { "line-style": "dashed" } },
    { selector: "edge.loop", style: { "line-color": "#4e79a7", "target-arrow-color": "#4e79a7" } },
    { selector: "node.sel", style: { "border-width": 3, "border-color": "#d97706" } },
    { selector: ".faded", style: { "opacity": 0.15 } },
  ];
  async function drawGraph(G, focus) {
    const tok = ++drawTok, el = $("#fcy");
    if (fcy) { fcy.destroy(); fcy = null; }
    if (!el) return;
    elk = elk || new ELK();
    const laid = await elk.layout(CG.toElk(G, el.clientWidth / Math.max(1, el.clientHeight) || 1.6));
    if (tok !== drawTok) return;
    const pos = CG.positions(laid);
    fcy = window.__fcy = cytoscape({ container: el, style: FSTYLE, wheelSensitivity: 0.25, minZoom: 0.2, maxZoom: 2 });
    fcy.add(G.nodes.map(n => ({ group: "nodes", data: n, position: pos[n.id] })));
    fcy.add(G.edges.map(e => ({ group: "edges", data: e, classes: e.cls })));
    fcy.fit(undefined, 20);
    if (fcy.zoom() < 0.85) {                       // jamais illisible : on garde 0,85 et on part du haut à gauche (les entrées)
      const bb = fcy.elements().boundingBox(); fcy.zoom(0.85); fcy.pan({ x: 20 - bb.x1 * 0.85, y: 20 - bb.y1 * 0.85 });
    }
    fcy.on("tap", "node", e => {
      fcy.nodes().removeClass("sel"); e.target.addClass("sel");
      fcy.elements().removeClass("faded");
      fcy.elements().not(e.target.closedNeighborhood()).addClass("faded");
      showSel(e.target.data("ref"));
    });
    fcy.on("tap", e => { if (e.target === fcy) fcy.elements().removeClass("faded"); });
    fcy.on("dbltap", "node", e => UI.go("flow", e.target.data("ref")));
    if (focus && fcy.getElementById(focus).length) fcy.getElementById(focus).addClass("sel");
  }
  // la case choisie : son déroulé dans le panneau de droite
  function showSel(r) {
    const el = $("#details");
    el.innerHTML = `<h2>${esc(CG.symLabel(r))} ${jump(r)}</h2>` + (CG.summaryOf(r) ? `<div class="doc">${esc(CG.summaryOf(r))}</div>` : "") +
      `<h3>Déroulé</h3><div id="selsteps">${stepsHTML(CG.steps(r), r, [r])}</div>`;
  }

  // ---- page
  function renderFlow(ref) {
    const F = CG.flowSpec(ref), el = $("#flow");
    const G = F.graph && F.graph.ids.length > 1 ? F.graph : null;
    const m = G ? mode : "lecture";
    const fileTitle = ref in D.files && D.files[ref].titre ? ` — ${esc(D.files[ref].titre)}` : "";
    let html = `<h2>${esc(nameOf(ref))}${fileTitle}<span class="kindtag" title="${esc(F.question || "")}">${esc(F.kind)}</span></h2>` +
      (CG.summaryOf(ref) ? `<div class="doc">${esc(CG.summaryOf(ref))}</div>` : "");
    if (F.callers && F.callers.length)
      html += `<div class="small"><span class="mute">appelée par</span> ${F.callers.slice(0, 5).map(c => c in D.symbols ? link(c) : `<span class="go" data-go="flow:${esc(c)}">${esc(CG.base(c))}</span>`).join(", ")}${F.callers.length > 5 ? ` +${F.callers.length - 5}` : ""}</div>`;
    if (G) html += `<div class="modes"><button data-mode="lecture" class="${m === "lecture" ? "on" : ""}">Lecture</button>` +
      `<button data-mode="schema" class="${m === "schema" ? "on" : ""}">Schéma</button></div>`;
    if (m === "schema") {
      html += `<div class="note">1, 2, 3 : ordre des appels — pointillés : sous condition — bleu : en boucle</div><div id="fcy"></div>`;
    } else {
      if (F.components && F.components.length) html += componentsHTML(F);
      if (F.steps && F.steps.length)
        html += `<div class="sec"><h3>${ref in D.files ? "Au lancement" : "Déroulé"}</h3>${stepsHTML(F.steps, ref, [ref])}</div>`;
      for (const s of F.sections) if (s.items.length)
        html += `<div class="sec"><h3 title="${esc(s.note)}">${esc(s.title)}</h3>${itemsHTML(s.items.slice(0, 60))}${s.items.length > 60 ? `<div class="mute small">+ ${s.items.length - 60}</div>` : ""}</div>`;
      if (F.shared && F.shared.length) html += sharedHTML(F);
    }
    el.innerHTML = html;
    el.scrollTop = 0;
    if (m === "schema") drawGraph(G, ref);
    else if (fcy) { fcy.destroy(); fcy = null; }
  }
  $("#flow").addEventListener("click", e => {
    const b = e.target.closest("button[data-mode]");
    if (b) { mode = b.dataset.mode; renderFlow(UI.cur().arg); return; }
    const t = e.target.closest(".tg[data-x]");
    if (t) { e.stopPropagation(); expandChip(t); }
  });
  $("#details").addEventListener("click", e => {
    const t = e.target.closest("#selsteps .tg[data-x]");
    if (t) { e.stopPropagation(); expandChip(t); }
  });
  UI.renderFlow = renderFlow;
})();
