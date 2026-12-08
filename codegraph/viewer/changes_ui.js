// ============================================================================ changements (onglet, marques sur la carte)
// Lit out/changes.js (window.CG_CHANGES, écrit par python -m codegraph.changes et par la construction) :
// le travail en cours puis les derniers commits. On choisit un ou plusieurs ensembles (préréglages, clic,
// Maj+clic pour une plage) ; la carte marque ce qui a changé, et en pointillé ce qui l'utilise sans avoir changé.
(function () {
  if (typeof document === "undefined" || !window.UI) return;
  const D = CG.D, UI = window.UI, { $, esc, cy } = UI;
  const VIOLET = "#7c3aed";
  let sel = new Set(), anchor = null, show = true, mk = null;

  const store = (k, v) => { try { if (v === undefined) return localStorage.getItem(k); localStorage.setItem(k, v); } catch (err) { return null; } };
  const sets = () => (window.CG_CHANGES && window.CG_CHANGES.sets) || [];
  const pad = n => String(n).padStart(2, "0");
  const stamp = d => `${d.getFullYear()}-${pad(d.getMonth() + 1)}-${pad(d.getDate())} ${pad(d.getHours())}:${pad(d.getMinutes())}`;

  // dernière visite : la précédente ouverture de la page, si elle date de plus d'une demi-heure
  const visit = (() => {
    const now = stamp(new Date()), last = store("cg.visit.last"), prev = store("cg.visit.prev");
    if (!last || (Date.now() - new Date(last.replace(" ", "T")).getTime()) > 30 * 60e3) { store("cg.visit.prev", last || ""); store("cg.visit.last", now); return last || ""; }
    store("cg.visit.last", now); return prev || "";
  })();

  const PRESETS = [
    ["en cours", "le travail non commité", S => S.filter(s => s.id === "wip")],
    ["dernier commit", "", S => S.filter(s => s.id !== "wip").slice(0, 1)],
    ["aujourd'hui", "le travail en cours et les commits du jour", S => { const d = stamp(new Date()).slice(0, 10); return S.filter(s => s.date.startsWith(d)); }],
    ["7 jours", "le travail en cours et les commits des 7 derniers jours", S => { const d = stamp(new Date(Date.now() - 7 * 864e5)); return S.filter(s => s.date >= d); }],
    ["depuis ma visite", "depuis la précédente ouverture de cette page", S => visit ? S.filter(s => s.date >= visit) : []],
  ];

  // ---- ensembles choisis -> par fichier (lignes, fonctions), du plus ancien au plus récent
  function merged() {
    const out = {};
    for (const s of sets().filter(s => sel.has(s.id)).reverse())
      for (const [p, f] of Object.entries(s.files)) {
        const m = out[p] = out[p] || { st: f.st, add: 0, del: 0, syms: {} };
        m.add += f.add; m.del += f.del;
        m.st = m.st === "A" && f.st !== "D" ? "A" : f.st;
        for (const [q, st] of Object.entries(f.syms || {})) { const o = m.syms[q]; m.syms[q] = o === "+" && st !== "-" ? "+" : st; }
      }
    return out;
  }
  // ce qui est marqué : fichiers, symboles, boîtes qui contiennent un changement ; et ce qui utilise un symbole changé
  function marks() {
    const files = merged(), chg = new Set(), neu = new Set(), imp = new Map();
    for (const [p, f] of Object.entries(files)) {
      if (!(p in D.files)) continue;
      chg.add(p); if (f.st === "A") neu.add(p);
      for (const c of D.files[p].path || []) chg.add(c);
      for (const [q, st] of Object.entries(f.syms)) {
        if (!q) continue;
        const sid = p + "::" + q; chg.add(sid); if (st === "+") neu.add(sid);
        if (st === "+") continue;
        for (const [a] of CG.sIn[sid] || []) {
          const b = CG.fileOfNode(a);
          if (!(b in D.files) || b in files) continue;
          imp.set(b, (imp.get(b) || 0) + 1); imp.set(a, (imp.get(a) || 0) + 1);
        }
      }
    }
    return { files, chg, neu, imp };
  }

  cy.style()
    .selector("node.chg").style({ "border-color": VIOLET, "border-width": 3, "border-opacity": 1 })
    .selector("node.chg:parent").style({ "border-width": 2.5 })
    .selector("node.chgnew").style({ "border-style": "double", "border-width": 5 })
    .selector("node.imp").style({ "border-color": VIOLET, "border-style": "dashed", "border-width": 2, "border-opacity": 0.9 })
    .selector("node:selected").style({ "border-width": 3, "border-color": "#2f6feb" })
    .selector("node.hl").style({ "border-width": 4, "border-color": "#2f6feb", "border-style": "solid" })
    .update();

  function paint() {
    cy.nodes().removeClass("chg chgnew imp");
    document.querySelectorAll("#leg-body .li.chg").forEach(x => x.remove());
    if (!show || !sel.size) return;
    mk = marks();
    cy.nodes().forEach(n => {
      const r = n.data("ref"); if (!r) return;
      if (mk.chg.has(r)) n.addClass(mk.neu.has(r) ? "chg chgnew" : "chg");
      else if (mk.imp.has(r)) n.addClass("imp");
    });
    const sq = st => `<span class="sq" style="background:rgba(124,58,237,.12);border:${st}"></span>`;
    const leg = $("#leg-body");
    if (leg) leg.insertAdjacentHTML("beforeend",
      `<div class="li chg"><span class="k">${sq(`3px solid ${VIOLET}`)}${sq(`4px double ${VIOLET}`)}</span>changé · nouveau</div>` +
      `<div class="li chg"><span class="k">${sq(`2px dashed ${VIOLET}`)}</span>utilise du code changé, pas changé lui-même</div>`);
  }
  UI.onDraw = paint;

  // ---- l'onglet
  const symList = syms => {
    const xs = Object.entries(syms).filter(([q]) => q), o = { "+": 0, "~": 1, "-": 2 };
    xs.sort((a, b) => o[a[1]] - o[b[1]]);
    return xs.slice(0, 4).map(([q, st]) => `<span class="cs s${st === "+" ? "a" : st === "-" ? "d" : "c"}">${esc(st)}${esc(q.split(".").pop())}</span>`).join(" ")
      + (xs.length > 4 ? ` <span class="mute">+${xs.length - 4}</span>` : "");
  };
  // ce que contient la sélection : fichiers par boîte (docs comprises), ce qui est à vérifier
  function summary() {
    const { files, imp } = mk || marks(), paths = Object.keys(files);
    const add = paths.reduce((t, p) => t + files[p].add, 0), del = paths.reduce((t, p) => t + files[p].del, 0);
    const byBox = {}, other = [];
    for (const p of paths) { if (p in D.files) (byBox[D.files[p].g] = byBox[D.files[p].g] || []).push(p); else other.push(p); }
    const row = p => { const f = files[p];
      return `<div class="row file" data-go="file:${esc(p)}" data-ref="${esc(p)}" title="${esc(p)}"><span class="nm">${esc(CG.base(p))}${f.st === "A" ? ' <span class="cs sa">nouveau</span>' : f.st === "D" ? ' <span class="cs sd">supprimé</span>' : ""}</span><span class="ct">+${f.add} −${f.del}</span></div>`
        + (Object.keys(f.syms).some(q => q) ? `<div class="csyms">${symList(f.syms)}</div>` : ""); };
    let h = `<div class="small mute" style="margin:10px 0 2px">${paths.length} fichiers · +${add} −${del} lignes</div>`;
    for (const g of Object.keys(byBox).sort((a, b) => byBox[b].length - byBox[a].length)) {
      const G = D.groups[g];
      h += `<div class="chead"><span class="sw" style="background:${CG.color[g] || "#9aa3b2"}"></span><a data-go="cluster:${esc(g)}">${esc(G ? G.name : "Racine")}</a></div>`
        + byBox[g].sort((a, b) => (files[b].add + files[b].del) - (files[a].add + files[a].del)).map(row).join("");
    }
    const impF = [...imp].filter(([k]) => k in D.files).sort((a, b) => b[1] - a[1]);
    if (impF.length)
      h += `<div class="chead">À vérifier : ${impF.length} fichier(s) utilisent ce qui a changé</div>`
        + impF.slice(0, 12).map(([p, n]) => `<div class="row file" data-go="file:${esc(p)}" data-ref="${esc(p)}" title="${esc(p)}"><span class="nm">${esc(CG.base(p))}</span><span class="ct">${n}</span></div>`).join("");
    if (other.length)
      h += `<div class="chead">Pas sur la carte</div><div class="small mute">fichiers nouveaux pas encore construits, autres types</div>`
        + other.map(p => `<div class="small" title="${esc(p)}">${esc(p)} <span class="mute">+${files[p].add} −${files[p].del}</span></div>`).join("");
    return h;
  }
  // un message de commit lisible : ses sauts de ligne gardés ; une ligne longue coupée à ses « ; », un point par morceau
  const fmtBody = b => b.split("\n").map(l => l.length < 160 ? esc(l)
    : l.split(/;\s+/).map((x, i) => i ? `<div class="cpt">${esc(x)}</div>` : esc(x)).join("")).join("\n");
  // panneau de droite : le commit courant en entier (titre, message), ou la liste des titres si plusieurs
  function showSel() {
    const S = sets(), picked = S.filter(s => sel.has(s.id));
    if (!picked.length) { $("#details").innerHTML = `<div class="mute">rien de choisi : un préréglage, un jour de la frise ou une ligne de la liste</div>`; return; }
    const nav = `<div class="cnav"><button data-step="1" title="plus ancien (← ou ↓)">◀ plus ancien</button><button data-step="-1" title="plus récent (→ ou ↑)">plus récent ▶</button></div>`;
    let h = nav;
    if (picked.length === 1) {
      const s = picked[0];
      h += `<h2>${esc(s.title)}</h2><div class="mute small"><code>${esc(s.short)}</code> · ${esc(s.date)}</div>`
        + (s.body ? `<div class="cbody">${fmtBody(s.body)}</div>` : "");
    } else {
      h += `<h2>${picked.length} ensembles</h2><div class="mute small">du ${esc(picked[picked.length - 1].date)} au ${esc(picked[0].date)}</div>`
        + `<div class="ctitles">${picked.slice(0, 40).map(s => `<div class="crow" data-id="${esc(s.id)}" title="${esc(s.body)}"><code>${esc(s.short)}</code><span class="cd">${esc(s.date.slice(5))}</span><span class="nm">${esc(s.title)}</span></div>`).join("")}</div>`
        + (picked.length > 40 ? `<div class="small mute">… ${picked.length - 40} autres</div>` : "");
    }
    $("#details").innerHTML = h + summary();
    $("#details").scrollTop = 0;
  }
  // ---- frise : lignes changées par jour ou par heure ; clic sur un jour (une heure) : ses commits ; Maj+clic : jusqu'à lui
  let scale = store("cg.chg.scale") || "jour", lastB = [], bAnchor = null;
  const keyOf = (d, sc) => sc === "jour" ? d.slice(0, 10) : d.slice(0, 13);
  const toDate = k => new Date(k.slice(0, 10) + "T" + (k.length > 10 ? k.slice(11, 13).padStart(2, "0") + ":00" : "00:00"));
  const lab = k => k.slice(8, 10) + "/" + k.slice(5, 7) + (k.length > 10 ? " " + k.slice(11, 13) + "h" : "");
  function buckets() {
    const S = sets(); if (!S.length) return [];
    const step = scale === "jour" ? 864e5 : 36e5, now = new Date();
    let t0, t1 = now;
    if (scale === "jour") { t0 = toDate(S[S.length - 1].date); if ((now - t0) / step > 45) t0 = new Date(now - 44 * step); }
    else {                                          // heures : les jours choisis s'ils tiennent en 4 jours, sinon les 72 dernières heures
      const ds = S.filter(s => sel.has(s.id)).map(s => s.date.slice(0, 10)).sort();
      if (ds.length && (toDate(ds[ds.length - 1]) - toDate(ds[0])) <= 3 * 864e5) { t0 = toDate(ds[0]); t1 = new Date(+toDate(ds[ds.length - 1]) + 864e5 - 1); }
      else t0 = new Date(now - 71 * step);
    }
    const out = [], idx = {};
    for (let t = +t0; t <= +t1; t += step) {
      const k = keyOf(stamp(new Date(t)), scale);
      if (!(k in idx)) { idx[k] = out.length; out.push({ k, n: 0, lines: 0, ids: [] }); }
    }
    for (const s of S) {
      const b = out[idx[keyOf(s.date, scale)]]; if (!b) continue;
      b.n++; b.ids.push(s.id);
      for (const f of Object.values(s.files)) b.lines += f.add + f.del;
    }
    return out;
  }
  function timeline() {
    const B = lastB = buckets(); if (!B.length) return "";
    const W = 266, H = 54, bw = W / B.length, gap = bw > 5 ? 2 : 1, mx = Math.max(1, ...B.map(b => b.lines));
    const bars = B.map((b, i) => {
      const x = i * bw, h = b.lines ? Math.max(2, Math.sqrt(b.lines / mx) * (H - 4)) : 0;
      const x0 = x + gap / 2, w = Math.max(1, bw - gap), y = H - h, r = Math.min(2, w / 2, h);
      const bar = h ? `<path d="M${x0},${H}V${y + r}Q${x0},${y} ${x0 + r},${y}H${x0 + w - r}Q${x0 + w},${y} ${x0 + w},${y + r}V${H}Z"`
        + ` fill="${b.ids.some(id => sel.has(id)) ? VIOLET : "#c4c4cc"}"/>` : "";
      const tip = `${lab(b.k)} : ${b.n ? `${b.n} ensemble(s), ${b.lines} lignes changées` : "rien"}`;
      return `<g data-b="${i}"><rect x="${x}" y="0" width="${bw}" height="${H}" fill="transparent"/>${bar}<title>${esc(tip)}</title></g>`;
    }).join("");
    const mid = B[Math.floor(B.length / 2)].k;
    return `<div class="tl-h"><span class="small mute">lignes changées par ${scale}</span><span class="seg"><button data-sc="jour"${scale === "jour" ? ' class="on"' : ""}>jours</button><button data-sc="heure"${scale === "heure" ? ' class="on"' : ""}>heures</button></span></div>`
      + `<svg class="tl" width="${W}" height="${H + 1}" viewBox="0 0 ${W} ${H + 1}">${bars}<line x1="0" x2="${W}" y1="${H + 0.5}" y2="${H + 0.5}" stroke="#d0d0d8"/></svg>`
      + `<div class="tl-ax"><span>${lab(B[0].k)}</span><span>${lab(mid)}</span><span>${lab(B[B.length - 1].k)}</span></div>`;
  }

  function sideChanges() {
    const S = sets(), C = window.CG_CHANGES;
    if (!C) { $("#list").innerHTML = `<div class="mute">pas de relevé : lancer <code>python -m codegraph.changes</code></div>`; return; }
    if (!sel.size && !store("cg.chg.none")) { choose(S.some(s => s.id === "wip") ? 0 : 1, false); paint(); }
    mk = sel.size ? marks() : null;
    const pre = PRESETS.map(([n, t], i) => `<button data-pre="${i}" title="${esc(t)}">${esc(n)}</button>`).join("");
    const rows = S.map((s, i) => `<div class="crow${sel.has(s.id) ? " on" : ""}${i === cursor ? " cur" : ""}" data-i="${i}" title="${esc(s.title + (s.body ? "\n\n" + s.body : ""))}"><code>${esc(s.short)}</code><span class="cd">${esc(s.date.slice(5))}</span><span class="nm">${esc(s.title)}</span></div>`).join("");
    $("#list").innerHTML = `<div class="cpre">${pre}</div>` + timeline()
      + `<div class="csets">${rows}</div>`
      + `<div class="small mute">← → : commit précédent, suivant · Maj : étendre · Ctrl+clic : ajouter</div>`
      + `<div class="small mute" style="margin-top:4px">relevé ${esc(C.at || "")} · <a id="c-reload" href="#">relire</a> · <label><input id="c-show" type="checkbox"${show ? " checked" : ""}> sur la carte</label> · <a id="c-none" href="#">aucun</a></div>`;
    const c = $("#list .crow.cur") || $("#list .crow.on"); if (c) c.scrollIntoView({ block: "nearest" });
  }
  UI.sideChanges = sideChanges;

  let cursor = null;                                 // l'ensemble courant (flèches) ; anchor : l'autre bout d'une plage
  const tabOn = () => !!document.querySelector("#tab-changes.on");
  function choose(i, redraw = true) {               // un préréglage
    const S = sets(), pick = PRESETS[i][2](S);
    sel = new Set(pick.map(s => s.id)); store("cg.chg.none", "");
    cursor = anchor = pick.length ? S.indexOf(pick[0]) : null;
    if (redraw) refresh();
  }
  function refresh() { mk = null; paint(); if (tabOn()) { sideChanges(); showSel(); } }
  function pickRange(a, b) { const S = sets(); sel = new Set(S.slice(Math.min(a, b), Math.max(a, b) + 1).map(s => s.id)); }
  function step(d, extend) {                         // d = +1 : plus ancien ; -1 : plus récent
    const S = sets(); if (!S.length) return;
    if (cursor === null) cursor = anchor = Math.max(0, S.findIndex(s => sel.has(s.id)));
    const j = Math.max(0, Math.min(S.length - 1, cursor + d));
    if (extend) { if (anchor === null) anchor = cursor; pickRange(anchor, j); }
    else { sel = new Set([S[j].id]); anchor = j; }
    cursor = j; store("cg.chg.none", ""); refresh();
  }

  $("#list").addEventListener("click", e => {
    const p = e.target.closest("[data-pre]");
    if (p) { choose(+p.dataset.pre); return; }
    const sc = e.target.closest("[data-sc]");
    if (sc) { scale = sc.dataset.sc; store("cg.chg.scale", scale); sideChanges(); return; }
    if (e.target.id === "c-none") { e.preventDefault(); sel.clear(); cursor = anchor = null; store("cg.chg.none", "1"); refresh(); return; }
    if (e.target.id === "c-reload") { e.preventDefault(); reload(); return; }
    if (e.target.id === "c-show") { show = e.target.checked; paint(); return; }
    const g = e.target.closest("svg.tl g[data-b]");
    if (g) {                                         // un jour (une heure) de la frise
      const i = +g.dataset.b, from = e.shiftKey && bAnchor !== null ? Math.min(bAnchor, i) : i, to = e.shiftKey && bAnchor !== null ? Math.max(bAnchor, i) : i;
      if (!e.shiftKey) bAnchor = i;
      const ids = new Set(lastB.slice(from, to + 1).flatMap(x => x.ids)); if (!ids.size) return;
      const S = sets(); sel = ids; cursor = anchor = S.findIndex(s => ids.has(s.id));
      store("cg.chg.none", ""); refresh(); return;
    }
    const r = e.target.closest(".crow"); if (!r) return;
    const S = sets(), i = +r.dataset.i, id = S[i].id;
    if (e.shiftKey && anchor !== null) pickRange(anchor, i);
    else if (e.ctrlKey || e.metaKey) { sel.has(id) ? sel.delete(id) : sel.add(id); anchor = i; }
    else { sel = new Set([id]); anchor = i; }
    cursor = i; store("cg.chg.none", ""); refresh();
  });
  $("#details").addEventListener("click", e => {
    const b = e.target.closest("[data-step]"); if (b) { step(+b.dataset.step, e.shiftKey); return; }
    const r = e.target.closest(".crow[data-id]"); if (!r) return;
    const S = sets(), i = S.findIndex(s => s.id === r.dataset.id); sel = new Set([r.dataset.id]); cursor = anchor = i; refresh();
  });
  document.addEventListener("keydown", e => {
    if (!tabOn() || /^(INPUT|TEXTAREA|SELECT)$/.test((document.activeElement || {}).tagName || "")) return;
    const d = { ArrowLeft: 1, ArrowDown: 1, ArrowRight: -1, ArrowUp: -1 }[e.key];
    if (d === undefined) return;
    e.preventDefault(); step(d, e.shiftKey);
  });
  $("#tab-changes").addEventListener("click", () => setTimeout(() => { if (tabOn()) showSel(); }));
  // relire le fichier (après python -m codegraph.changes) sans recharger la page
  function reload() {
    const s = document.createElement("script");
    s.src = "out/changes.js?t=" + Date.now();
    s.onload = () => { const ids = new Set(sets().map(x => x.id)); sel = new Set([...sel].filter(x => ids.has(x))); refresh(); s.remove(); };
    s.onerror = () => { $("#list").insertAdjacentHTML("afterbegin", `<div class="mute">out/changes.js introuvable</div>`); s.remove(); };
    document.head.appendChild(s);
  }
  // détails : ce qui a changé dans l'élément cliqué
  cy.on("tap", "node", e => {
    const r = e.target.data("ref"); if (!r || !show || !sel.size) return;
    const files = (mk || marks()).files, f = files[r in D.files ? r : CG.fileOfNode(r)];
    if (!f || (r in D.clusters)) return;
    const q = r in D.files ? null : r.split("::")[1];
    const txt = q ? (f.syms[q] ? { "+": "ajouté", "~": "modifié", "-": "supprimé" }[f.syms[q]] : "fichier changé, pas cette partie")
                  : `+${f.add} −${f.del} lignes${Object.keys(f.syms).some(x => x) ? " · " + symList(f.syms) : ""}`;
    $("#details").insertAdjacentHTML("afterbegin", `<div class="cnote">changé dans la sélection : ${txt}</div>`);
  });
})();
