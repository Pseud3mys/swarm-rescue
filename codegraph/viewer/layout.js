// ============================================================================ mise en page des boîtes (pur, testable)
// Après ELK (grille compacte) : chaque rectangle se range en grille selon ses liens, puis se relâche ; voir relax.
Object.assign(CG, (function () {
  // Entre la grille et le dessin par liens. On part de la grille compacte (cases liées rangées côte à côte), puis on
  // relâche, de l'intérieur vers l'extérieur : dans chaque rectangle, les cases liées se rapprochent (écart NEAR),
  // celles sans lien gardent un petit écart (FAR), une gravité garde l'ensemble serré ; jamais de chevauchement.
  // Le rectangle prend ensuite la taille de son contenu.
  const PAD = { top: 28, left: 10, right: 10, bottom: 10 };
  function siblingWeights(spec) {                   // {parent ou "": {"i|j": poids}} entre cases sœurs
    const parOf = {}; spec.nodes.forEach(n => parOf[n.id] = n.parent || null);
    const chain = id => { const c = [id]; while (parOf[id]) { id = parOf[id]; c.push(id); } return c; };
    const W = {};
    // les poids de tous les liens réels (pas seulement ceux qu'on dessine) : une boîte se range pareil, qu'on la
    // regarde de l'intérieur ou du niveau au-dessus
    if (spec.wIn) {
      for (const [k, w] of Object.entries(spec.wIn)) {
        const [a, b] = k.split("|");
        if (!(a < b) || !(a in parOf)) continue;
        const m = W[parOf[a] || ""] = W[parOf[a] || ""] || {};
        m[k] = (m[k] || 0) + w;
      }
    }
    for (const e of spec.edges) {
      if (e.cls === "detail" || !(e.source in parOf) || !(e.target in parOf)) continue;
      if (spec.wIn && !e.source.startsWith("X") && !e.target.startsWith("X")) continue;   // déjà comptés
      const ca = chain(e.source), cb = chain(e.target), sb = new Set(cb);
      const i = ca.findIndex(x => sb.has(x)), lca = i < 0 ? "" : ca[i];
      const a = i < 0 ? ca[ca.length - 1] : ca[i - 1], b = i < 0 ? cb[cb.length - 1] : cb[cb.indexOf(lca) - 1];
      if (!a || !b || a === b) continue;
      const k = a < b ? a + "|" + b : b + "|" + a, m = W[lca] = W[lca] || {};
      m[k] = (m[k] || 0) + (e.w || 1);
    }
    return W;
  }
  // Ranger des cases sœurs. A : liens vers l'extérieur du rectangle, [case, x, y, poids] (bout extérieur, en
  // coordonnées du rectangle).
  //  1) grille : proportions visées ~ O.aspect, places vides permises (un triangle dans un 2 x 2) ; on échange les
  //     cases entre places (vides comprises) tant que ça baisse le coût = longueur des liens + cases traversées par un
  //     lien + distance aux bouts extérieurs ; les colonnes prennent la largeur de leur plus grande case (alignement) ;
  //  2) léger relâchement : les cases liées se rapprochent (NEAR), celles sans lien gardent un écart (FAR) ;
  //  3) aucun chevauchement, à coup sûr.
  // L'intérieur d'un rectangle ne bouge pas pour ses liens vers l'extérieur : on choisit seulement son orientation
  // (tel quel, retourné gauche-droite, haut-bas, ou les deux) pour tourner chaque case du côté de ses partenaires.
  function orient(T, A, O) {
    let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity;
    for (const n of T) { x0 = Math.min(x0, n.x); y0 = Math.min(y0, n.y); x1 = Math.max(x1, n.x + n.width); y1 = Math.max(y1, n.y + n.height); }
    const cx = (x0 + x1) / 2, cy = (y0 + y1) / 2;
    const P = T.map(n => ({ x: n.x + n.width / 2, y: n.y + n.height / 2, w: n.width, h: n.height }));
    const size = P.reduce((s, p) => s + (p.w + p.h) / 2, 0) / P.length;
    let best = null;
    for (const [fx, fy] of [[1, 1], [-1, 1], [1, -1], [-1, -1]]) {
      const Q = P.map(p => ({ x: cx + fx * (p.x - cx), y: cy + fy * (p.y - cy), w: p.w, h: p.h }));
      let c = 0;
      for (const [i, x, y, w] of A) {
        c += w * Math.hypot(Q[i].x - x, Q[i].y - y);
        for (let k = 0; k < Q.length; k++) if (k !== i) c += w * O.cross * size * hits(Q[i], { x, y }, Q[k]);
      }
      if (!best || c < best[0] - 1e-6) best = [c, fx, fy];
    }
    const [, fx, fy] = best;
    T.forEach((n, i) => { n.x = cx + fx * (P[i].x - cx) - n.width / 2; n.y = cy + fy * (P[i].y - cy) - n.height / 2; });
  }
  function hits(a, b, c) {                          // le trait a-b passe-t-il dans la case c ?
    const dx = b.x - a.x, dy = b.y - a.y, L2 = dx * dx + dy * dy; if (L2 < 1) return 0;
    const t = ((c.x - a.x) * dx + (c.y - a.y) * dy) / L2; if (t <= 0 || t >= 1) return 0;
    const L = Math.sqrt(L2), nx = -dy / L, ny = dx / L;
    return Math.abs((c.x - a.x) * nx + (c.y - a.y) * ny) < Math.abs(nx) * c.w / 2 + Math.abs(ny) * c.h / 2 ? 1 : 0;
  }
  function relaxSiblings(T, W, NEAR, FAR, O, A = [], ITER = 120) {
    if (!T.length) return;
    const k = T.length;
    const LAB = 22;                                  // le titre d'un rectangle est dessiné au-dessus de son cadre
    const P = T.map(n => { const l = n.children && n.children.length ? LAB : 0;
      return { x: n.x + n.width / 2, y: n.y - l + (n.height + l) / 2, w: n.width, h: n.height + l, l }; });
    if (P.some(p => p.l)) { NEAR = Math.max(NEAR, O.nearBox); FAR = Math.max(FAR, O.farBox); }   // entre rectangles : place pour les liens
    const ix = {}; T.forEach((n, i) => ix[n.id] = i);
    const pairs = Object.entries(W || {}).map(([key, w]) => { const [a, b] = key.split("|"); return [ix[a], ix[b], w]; })
                                         .filter(([i, j]) => i != null && j != null);
    const linked = new Set(pairs.map(([i, j]) => Math.min(i, j) + "|" + Math.max(i, j)));
    const maxW = Math.max(1e-9, ...pairs.map(p => p[2]), ...A.map(a => a[3]));
    const gap = (a, b) => [Math.abs(b.x - a.x) - (a.w + b.w) / 2, Math.abs(b.y - a.y) - (a.h + b.h) / 2];
    const size = P.reduce((s, p) => s + (p.w + p.h) / 2, 0) / k;
    const cost = Q => {
      let c = 0;
      for (const [i, j, w] of pairs) {
        c += (w / maxW) * Math.hypot(Q[i].x - Q[j].x, Q[i].y - Q[j].y);
        for (let m = 0; m < k; m++) if (m !== i && m !== j) c += O.cross * size * hits(Q[i], Q[j], Q[m]);
      }
      for (const [i, x, y, w] of A) {
        const o = { x, y };
        c += (w / maxW) * Math.hypot(Q[i].x - x, Q[i].y - y);
        for (let m = 0; m < k; m++) if (m !== i) c += O.cross * size * hits(Q[i], o, Q[m]);
      }
      return c;
    };
    if (O.swap && k > 1) {
      // 1) la grille
      const mw = Math.max(...P.map(p => p.w)), mh = Math.max(...P.map(p => p.h));
      let cols = 1, best = Infinity;
      for (let c = 1; c <= k; c++) {
        const r = Math.ceil(k / c), d = Math.abs(Math.log((c * (mw + FAR)) / (r * (2 * mh + FAR)) / O.aspect));
        if (d < best) { best = d; cols = c; }
      }
      const rows = Math.ceil(k / cols), S = cols * rows;
      // place de chaque case : on part de l'ordre de la vue (cases liées voisines), le même qu'on soit dans la boîte
      // ou au-dessus : l'intérieur d'une boîte est dessiné pareil aux deux niveaux
      const order = P.map((p, i) => i);
      const slot = new Array(k);
      order.forEach((i, s) => slot[i] = s);
      const cellW = mw + FAR, cellH = 2 * mh + FAR;          // les rangées plus espacées : place pour les liens
      const center = s => ({ x: (s % cols) * cellW, y: Math.floor(s / cols) * cellH });
      const Q = P.map((p, i) => Object.assign({}, p, center(slot[i])));
      if ((pairs.length || A.length) && k > 1) {
        // les bouts extérieurs sont en coordonnées du rectangle : on les ramène à l'échelle de la grille
        let bx0 = Infinity, by0 = Infinity, bx1 = -Infinity, by1 = -Infinity;
        for (const p of P) { bx0 = Math.min(bx0, p.x); by0 = Math.min(by0, p.y); bx1 = Math.max(bx1, p.x); by1 = Math.max(by1, p.y); }
        const sx = ((cols - 1) * cellW || 1) / Math.max(1, bx1 - bx0), sy = ((rows - 1) * cellH || 1) / Math.max(1, by1 - by0);
        const A0 = A; A = A0.map(([i, x, y, w]) => [i, (x - bx0) * sx, (y - by0) * sy, w]);
        let cur = cost(Q);
        for (let pass = 0; pass < 6; pass++) {
          let better = false;
          for (let i = 0; i < k; i++) for (let s = 0; s < S; s++) {
            if (slot[i] === s) continue;
            const j = slot.indexOf(s), si = slot[i];            // j : la case qui occupe s (ou -1 : place vide)
            slot[i] = s; Object.assign(Q[i], center(s));
            if (j >= 0) { slot[j] = si; Object.assign(Q[j], center(si)); }
            const c = cost(Q);
            if (c < cur - 1e-6) { cur = c; better = true; }
            else { slot[i] = si; Object.assign(Q[i], center(si)); if (j >= 0) { slot[j] = s; Object.assign(Q[j], center(s)); } }
          }
          if (!better) break;
        }
        A = A0;
      }
      // colonnes et rangées à la taille de leur plus grande case ; lignes et colonnes vides retirées
      const used = slot.map(s => [s % cols, Math.floor(s / cols)]);
      const cw = new Array(cols).fill(0), rh = new Array(rows).fill(0);
      used.forEach(([c, r], i) => { cw[c] = Math.max(cw[c], P[i].w); rh[r] = Math.max(rh[r], P[i].h); });
      const cx = [], ry = [];
      for (let c = 0, x = 0; c < cols; c++) { cx.push(x + cw[c] / 2); if (cw[c]) x += cw[c] + FAR; }
      for (let r = 0, y = 0; r < rows; r++) { ry.push(y + rh[r] / 2); if (rh[r]) y += rh[r] + FAR + Math.min(rh[r], 60); }
      used.forEach(([c, r], i) => { P[i].x = cx[c]; P[i].y = ry[r]; });
      // une case seule sur sa rangée (place vide à côté) se centre entre ses voisines liées
      for (let r = 0; r < rows; r++) {
        const inRow = used.map((u, i) => u[1] === r ? i : -1).filter(i => i >= 0);
        if (inRow.length !== 1 || cols < 2) continue;
        const i = inRow[0], nb = pairs.filter(p => p[0] === i || p[1] === i).map(p => p[0] === i ? p[1] : p[0]);
        if (nb.length) P[i].x = nb.reduce((s, j) => s + P[j].x, 0) / nb.length;
      }
    }
    // 2) léger relâchement
    for (let it = 0; it < ITER; it++) {
      const s = 1 - it / ITER;
      for (const [i, j, w] of pairs) {
        const a = P[i], b = P[j], [gx, gy] = gap(a, b), g = Math.hypot(Math.max(0, gx), Math.max(0, gy));
        if (g <= NEAR) continue;
        const dx = b.x - a.x, dy = b.y - a.y, d = Math.hypot(dx, dy) || 1;
        const f = O.pull * s * (0.3 + 0.7 * w / maxW) * (g - NEAR) / 2;
        a.x += dx / d * f; a.y += dy / d * f; b.x -= dx / d * f; b.y -= dy / d * f;
      }
      for (let i = 0; i < k; i++) for (let j = i + 1; j < k; j++) {
        const a = P[i], b = P[j], m = linked.has(i + "|" + j) ? NEAR : FAR;
        const [gx, gy] = gap(a, b), ox = m - gx, oy = m - gy;
        if (ox <= 0 || oy <= 0) continue;
        if (ox < oy) { const d = (b.x >= a.x ? 1 : -1) * ox / 2; a.x -= d; b.x += d; }
        else { const d = (b.y >= a.y ? 1 : -1) * oy / 2; a.y -= d; b.y += d; }
      }
    }
    // 3) aucun chevauchement, à coup sûr
    for (let pass = 0; pass < 40; pass++) {
      let moved = false;
      for (let i = 0; i < k; i++) for (let j = i + 1; j < k; j++) {
        const a = P[i], b = P[j], [gx, gy] = gap(a, b), ox = NEAR / 2 - gx, oy = NEAR / 2 - gy;
        if (ox <= 0 || oy <= 0) continue;
        moved = true;
        if (ox < oy) { const d = (b.x >= a.x ? 1 : -1) * (ox / 2 + 0.5); a.x -= d; b.x += d; }
        else { const d = (b.y >= a.y ? 1 : -1) * (oy / 2 + 0.5); a.y -= d; b.y += d; }
      }
      if (!moved) break;
    }
    T.forEach((n, i) => { n.x = P[i].x - P[i].w / 2; n.y = P[i].y - P[i].h / 2 + P[i].l; });
  }
  // les boîtes hors de l'écran : sur le bord, du côté de ce qu'elles relient (pas au milieu des liens)
  function placeOutside(T, X, W) {
    let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity;
    for (const c of T) { x0 = Math.min(x0, c.x); y0 = Math.min(y0, c.y); x1 = Math.max(x1, c.x + c.width); y1 = Math.max(y1, c.y + c.height); }
    const cx = (x0 + x1) / 2, cy = (y0 + y1) / 2, M = 36, at = {};
    for (const c of T) at[c.id] = [c.x + c.width / 2, c.y + c.height / 2];
    const sides = { left: [], right: [], top: [], bottom: [] };
    for (const x of X) {
      let sx = 0, sy = 0, sw = 0;
      for (const [k, w] of Object.entries(W || {})) {
        const [a, b] = k.split("|"), o = a === x.id ? b : b === x.id ? a : null;
        if (o && at[o]) { sx += at[o][0] * w; sy += at[o][1] * w; sw += w; }
      }
      const mx = sw ? sx / sw : cx, my = sw ? sy / sw : cy;
      const rx = (mx - cx) / Math.max(1, x1 - x0), ry = (my - cy) / Math.max(1, y1 - y0);
      const side = Math.abs(rx) >= Math.abs(ry) ? (rx >= 0 ? "right" : "left") : (ry >= 0 ? "bottom" : "top");
      sides[side].push([x, side === "left" || side === "right" ? my : mx]);
    }
    for (const [side, lst] of Object.entries(sides)) {
      lst.sort((p, q) => p[1] - q[1]);
      const vert = side === "left" || side === "right";
      let next = -Infinity;
      for (const [x, want] of lst) {
        const len = vert ? x.height : x.width, start = Math.max(want - len / 2, next);
        if (vert) { x.y = start; x.x = side === "right" ? x1 + M : x0 - M - x.width; }
        else { x.x = start; x.y = side === "bottom" ? y1 + M : y0 - M - x.height; }
        next = start + len + 12;
      }
    }
  }
  function relax(laid, spec, O = {}) {                // même règle à tous les niveaux, écran compris
    O = Object.assign({ near: 14, far: 40, nearBox: 44, farBox: 60, pull: 0.12, aspect: 1.6, cross: 1, swap: true }, O);
    const W = siblingWeights(spec);
    const fit = (n, isRoot) => {                    // le rectangle prend la taille de son contenu
      const T = n.children || [];
      let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity;
      for (const c of T) { x0 = Math.min(x0, c.x); y0 = Math.min(y0, c.y - (c.children && c.children.length ? 22 : 0)); x1 = Math.max(x1, c.x + c.width); y1 = Math.max(y1, c.y + c.height); }
      const p = isRoot ? { top: 12, left: 12, right: 12, bottom: 12 } : PAD;
      for (const c of T) { c.x += p.left - x0; c.y += p.top - y0; }
      n.width = x1 - x0 + p.left + p.right; n.height = y1 - y0 + p.top + p.bottom;
    };
    const split = (n, isRoot) => {
      const T = n.children || [];
      return isRoot ? [T.filter(c => !c.id.startsWith("X")), T.filter(c => c.id.startsWith("X"))] : [T, []];
    };
    // 1) de l'intérieur vers l'extérieur : chaque rectangle se range, puis prend sa taille
    (function walk(n, isRoot) {
      const T = n.children || [];
      if (!T.length) return;
      for (const c of T) walk(c, false);
      const [inn, out] = split(n, isRoot);
      relaxSiblings(inn, W[isRoot ? "" : n.id], O.near, O.far, O);
      if (out.length) placeOutside(inn, out, W[""]);
      fit(n, isRoot);
    })(laid, true);
    if (!O.swap) return laid;
    // 2) de l'extérieur vers l'intérieur : dans chaque rectangle, une case va du côté où partent ses liens
    const parOf = {}; spec.nodes.forEach(n => parOf[n.id] = n.parent || null);
    const drawn = spec.edges.filter(e => e.cls !== "detail" && e.cls !== "box");
    const abs = {};
    const locate = () => (function w(n, ox, oy) { for (const c of n.children || []) { const x = ox + c.x, y = oy + c.y; abs[c.id] = [x, y, c.width, c.height]; w(c, x, y); } })(laid, 0, 0);
    (function down(n, isRoot) {
      const T = n.children || [];
      if (!T.length) return;
      if (!isRoot) {
        locate();
        const ix = {}; T.forEach((c, i) => ix[c.id] = i);
        const childOf = id => { while (id && parOf[id] !== n.id) id = parOf[id]; return id ? ix[id] : undefined; };
        const [ox, oy] = abs[n.id], A = [];
        for (const e of drawn) for (const [s, t] of [[e.source, e.target], [e.target, e.source]]) {
          const i = childOf(s);
          if (i === undefined || childOf(t) !== undefined || !abs[t]) continue;
          A.push([i, abs[t][0] + abs[t][2] / 2 - ox, abs[t][1] + abs[t][3] / 2 - oy, e.w || 1]);
        }
        if (A.length) orient(T, A, O);
        fit(n, false);
      }
      for (const c of T) down(c, false);
    })(laid, true);
    // 3) de nouveau de l'intérieur vers l'extérieur : les tailles ont pu changer, on enlève les chevauchements
    (function up(n, isRoot) {
      const T = n.children || [];
      if (!T.length) return;
      for (const c of T) up(c, false);
      const [inn, out] = split(n, isRoot);
      relaxSiblings(inn, null, O.near, O.far, Object.assign({}, O, { swap: false }), [], 0);
      if (out.length) placeOutside(inn, out, W[""]);
      fit(n, isRoot);
    })(laid, true);
    return laid;
  }
  return { relax };
})());
