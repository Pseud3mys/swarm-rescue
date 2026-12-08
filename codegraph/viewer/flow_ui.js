// ============================================================================ vue locale : interface (DOM)
(function () {
  if (typeof document === "undefined") return;
  const D = CG.D, { $, esc, clLink } = UI;
  // ---- vue locale : lecture
  const fcol = r => { const f = r in D.files ? r : CG.fileOfNode(r); return D.files[f] ? CG.color[D.files[f].g] : "#9aa3b2"; };
  function chip(t, from) {
    const ext = from && CG.boxOf(t) !== CG.boxOf(from);
    const where = ext && CG.boxOf(t) ? ` · ${D.clusters[CG.boxOf(t)].name}` : "";
    const sum = CG.summaryOf(t);
    return `<span class="tg${ext ? " ext" : ""}" data-x="${esc(t)}" title="${esc((sum || "pas de description") + where)}"><span class="sw" style="background:${fcol(t)}"></span>▸ ${esc(CG.symLabel(t))}${esc(where)}</span>`;
  }
  const jump = r => `<span class="go" data-go="flow:${esc(r)}" title="lire cet élément">↗</span>`;
  function stepsHTML(sk, from, stack) {
    if (!sk.length) return `<div class="lead">aucun appel vers le dépôt</div>`;
    return sk.map(([d, kind, text, line, tg]) => {
      const ctl = kind !== "appel" && kind !== "renvoie";
      const kw = ctl ? kind === "sinon" ? "sinon" : text.split(" ")[0] + (text.startsWith("sinon si") ? " si" : "") : (kind === "renvoie" ? "renvoie" : "");
      const body = ctl ? text.slice(kw.length).trim() : text;
      const first = tg[0] ? CG.summaryOf(tg[0]) : "";
      return `<div class="st${ctl ? " ctl" : ""}" style="padding-left:${d * 18}px"><span class="ln">l.${line}</span>${kw ? `<span class="kw">${esc(kw)}</span>` : ""}` +
        (body ? `<code>${esc(body)}</code>` : "") + tg.map(t => chip(t, from)).join(" ") +
        (!ctl && first ? `<span class="sm">— ${esc(first.length > 110 ? first.slice(0, 109) + "…" : first)}</span>` : "") +
        `</div><div class="slot" data-stack="${esc(stack.join("|"))}"></div>`;
    }).join("");
  }
  function expandChip(el) {
    const t = el.dataset.x, row = el.closest(".st, .fitem"), slot = row.nextElementSibling;
    if (!slot || !slot.classList.contains("slot")) return;
    const box = slot.querySelector(`:scope > .sub[data-x="${CSS.escape(t)}"]`);
    if (box) { box.remove(); el.classList.remove("open"); return; }
    const stack = (slot.dataset.stack || "").split("|").filter(Boolean);
    let html;
    if (stack.includes(t)) html = `<div class="lead">↺ déjà ouvert plus haut (appel récursif)</div>`;
    else {
      const S = D.symbols[t];
      const lead = CG.summaryOf(t);
      const st = S && S.k === "class" ? `<div class="lead">classe — ${S.k === "class" ? "à la création (__init__) :" : ""}</div>` : "";
      html = `<div class="lead">${esc(lead || "pas de description")} ${jump(t)}</div>` + st + stepsHTML(CG.steps(t), t, stack.concat([t]));
    }
    slot.insertAdjacentHTML("beforeend", `<div class="sub" data-x="${esc(t)}">${html}</div>`);
    el.classList.add("open");
  }
  function itemsHTML(items, from) {
    return items.map(({ id, why }) => {
      const label = id in D.files ? CG.base(id) : CG.symLabel(id);
      const sum = CG.summaryOf(id);
      const clickable = id in D.files ? `<span class="go" data-go="flow:${esc(id)}">${esc(label)}</span>` : chip(id, null);
      return `<div class="fitem">${clickable} ${jump(id)} <span class="why">${esc(why)}</span>${sum ? `<span class="sm">— ${esc(sum.length > 140 ? sum.slice(0, 139) + "…" : sum)}</span>` : ""}</div><div class="slot" data-stack=""></div>`;
    }).join("");
  }
  function renderFlow(ref) {
    const F = CG.flowSpec(ref), el = $("#flow");
    const title = ref in D.clusters ? D.clusters[ref].name : ref in D.files ? CG.base(ref) : CG.symLabel(ref);
    const box = CG.boxOf(ref) || ref;
    const where = (ref in D.clusters ? CG.pathOf(ref).slice(1, -1) : CG.pathOf(box).slice(1)).map(clLink).join(" › ");
    const fileTitle = ref in D.files && D.files[ref].titre ? ` — ${esc(D.files[ref].titre)}` : "";
    let html = `<h2>${esc(title)}${fileTitle}<span class="kindtag">${esc(F.kind)}</span></h2>` +
      (where ? `<div class="small mute">dans ${where}</div>` : "") +
      (CG.summaryOf(ref) ? `<div class="doc">${esc(CG.summaryOf(ref))}</div>` : "");
    if (F.callers && F.callers.length)
      html += `<div class="small"><b>appelée par</b> ${F.callers.slice(0, 10).map(c => c in D.symbols ? `<span class="go" data-go="flow:${esc(c)}">${esc(CG.symLabel(c))}</span>` : `<span class="go" data-go="flow:${esc(c)}">${esc(CG.base(c))} (module)</span>`).join(", ")}${F.callers.length > 10 ? ` (+${F.callers.length - 10})` : ""}</div>`;
    if (F.family && F.family.length) html += `<div class="small"><b>famille</b> ${F.family.map(x => `<span class="go" data-go="flow:${esc(x)}">${esc(CG.symLabel(x))}</span>`).join(", ")}</div>`;
    if (F.state && Object.keys(F.state).length) {
      const rows = Object.entries(F.state).sort((a, b) => (b[1].r.length + b[1].w.length) - (a[1].r.length + a[1].w.length));
      html += `<div class="sec"><h3>État</h3><div class="note">les attributs de l'objet : qui les écrit, qui les lit (classe et sa famille)</div><table class="state"><tr><th>attribut</th><th>écrit dans</th><th>lu dans</th></tr>` +
        rows.slice(0, 60).map(([a, e]) => `<tr><td>${esc(a)}</td><td>${esc(e.w.join(", "))}</td><td>${esc(e.r.slice(0, 8).join(", "))}${e.r.length > 8 ? ` (+${e.r.length - 8})` : ""}</td></tr>`).join("") + `</table></div>`;
    }
    if (F.steps && F.steps.length)
      html += `<div class="sec"><h3>${ref in D.files ? "Ce que lance le module" : F.kind === "classe" ? "À la création (__init__)" : "Déroulé"}</h3><div class="note">les appels vers le dépôt dans l'ordre du code, avec les conditions et boucles autour ; ▸ pour déplier</div>${stepsHTML(F.steps, ref, [ref])}</div>`;
    else if (!(ref in D.clusters) && F.kind !== "classe" && F.kind !== "fichier") html += `<div class="sec"><div class="note">aucun appel vers d'autres fonctions du dépôt</div></div>`;
    for (const s of F.sections) if (s.items.length)
      html += `<div class="sec"><h3>${esc(s.title)}</h3><div class="note">${esc(s.note)}</div>${itemsHTML(s.items.slice(0, 60), ref)}${s.items.length > 60 ? `<div class="mute small">+ ${s.items.length - 60}</div>` : ""}</div>`;
    el.innerHTML = html;
    el.scrollTop = 0;
  }
  $("#flow").addEventListener("click", e => {
    const t = e.target.closest(".tg[data-x]");
    if (t) { e.stopPropagation(); expandChip(t); }
  });
  UI.renderFlow = renderFlow;
})();
