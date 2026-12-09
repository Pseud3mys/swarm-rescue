"""Hook PostToolUse de Claude Code : après un grep de l'agent (outil Grep, ou grep / rg / Select-String dans Bash ou
PowerShell), ajoute en quelques lignes ce que le graphe sait et que grep ne montre pas :
- un nom de fonction ou de méthode : ses vrais appelants (homonymes d'autres classes écartés), ou le fait qu'il y a des
  homonymes que grep mélange, et les docs qui le décrivent ;
- un attribut, un paramètre : où il est écrit, remis à zéro, lu, dans tout le dépôt (`self.world.x`, `p.x`…) ;
- des mots (« amas suspect ») : les symboles que les commentaires et les docs relient à ces mots, le lien entre eux
  (appel, état passé de l'un à l'autre) et les noms du code qui vont avec ;
- les blocs (fonction, lignes) où tombent les résultats du grep.
Rien si le graphe n'a rien à ajouter. Toujours la sortie 0 (une sortie 2 bloquerait l'agent), jamais plus de ~600
caractères. Arrêt : créer codegraph/out/hook.off. Voir RECHERCHE.md § M."""
from __future__ import annotations

import contextlib
import io
import json
import re
import shlex
import sys
from collections import Counter
from pathlib import Path

HERE = Path(__file__).resolve().parent
OFF = HERE / "out" / "hook.off"
MAX = 700
GREP_WORDS = {"grep", "egrep", "rg", "Select-String", "sls"}
STOP = {"def", "class", "self", "return", "import", "from", "for", "while", "elif", "else", "true", "false",
        "none", "and", "not", "the", "lambda", "print", "pass"}
WITH_ARG = {"-A", "-B", "-C", "-m", "-f", "-g", "-t", "-d", "--include", "--exclude", "--exclude-dir", "--glob",
            "--type", "--max-count", "-Path", "-Include", "-Exclude", "-Context"}
IDENT = re.compile(r"[A-Za-z_][A-Za-z0-9_]*(?:\.[A-Za-z_][A-Za-z0-9_]*)*$")
HIT = re.compile(r"([\w./\\-]+\.py)[:-](\d+)[:-]")


def patterns(tool: str, inp: dict) -> list[str]:
    if tool == "Grep":
        return [inp.get("pattern") or ""]
    cmd = inp.get("command") or ""
    if "codegraph" in cmd:
        return []
    try:
        lex = shlex.shlex(cmd, posix=True, punctuation_chars="|;&()")
        lex.whitespace_split = True
        toks = list(lex)
    except ValueError:
        toks = cmd.split()
    out, i = [], 0
    while i < len(toks):
        if toks[i] not in GREP_WORDS and not (toks[i] == "grep" or toks[i].endswith("/grep")):
            i += 1
            continue
        i += 1
        pat = None
        while i < len(toks) and not set(toks[i]) <= set("|;&()"):
            a = toks[i]
            if a in ("-e", "--regexp", "-Pattern"):
                pat = toks[i + 1] if i + 1 < len(toks) else None
                i += 2
                break
            if a in WITH_ARG:
                i += 2
                continue
            if a.startswith("-"):
                i += 1
                continue
            pat = a
            i += 1
            break
        if pat:
            out.append(pat)
    return out


def terms(pat: str) -> list[str]:
    p = re.sub(r"\\[bBsSwWdD][*+?]?|\.\*|\.\+|\[[^\]]*\]|[\^$()?{}]|\\\(|\\\)", " ", pat)
    p = p.replace("\\.", ".").replace("\\|", "|")
    return [t.strip() for t in re.split(r"[|\s]+", p) if len(t.strip()) >= 3 and t.strip().lower() not in STOP]


def quiet(fn, *a) -> str:
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        fn(*a)
    return buf.getvalue()


def about_name(q, t: str, by_name: dict) -> str | None:
    head, _, name = t.rpartition(".")
    sids = by_name.get(name, [])
    if head:
        sids = [s for s in sids if head.split(".")[-1] in (q.S[s]["q"].split(".")[0], Path(q.S[s]["f"]).stem)] or sids
    sids = [s for s in sids if q.S[s]["k"] in ("function", "method", "class")]
    if not sids:
        return None
    if len(sids) > 1:
        labs = ", ".join(q.label(s).rstrip("()") for s in sids[:4])
        return (f"`{t}` : {len(sids)} définitions homonymes ({labs}{' …' if len(sids) > 4 else ''}) que grep mélange ; "
                f"les vrais appelants d'une seule : refs <Classe.{name}>")
    s = sids[0]
    S = q.S[s]
    ins = list(dict.fromkeys(a for a, _, k in q.sin[s] if k == "u" and a in q.S))
    who = ", ".join(f"{q.label(a).rstrip('()')} ({Path(q.S[a]['f']).name})" for a in ins[:4])
    txt = f"`{t}` = {q.label(s)} {S['f']}:{S['l']}-{S.get('e', S['l'])}, {len(ins)} vrais appelants"
    txt += f" : {who}{' …' if len(ins) > 4 else ''}" if ins else ""
    try:
        hits = q.docs().about({S["f"]}, {s})
        named = [h for h, _ in hits if name in " ".join([h["h"], h.get("first", "")]) or s in h.get("syms", ())]
        if named:
            txt += " ; docs : " + ", ".join(f"{h['doc']}:{h['l']}" for h in named[:2])
    except Exception:
        pass
    return txt + f" (refs {q.label(s).rstrip('()')})"


def about_state(q, t: str) -> str | None:
    out = quiet(q.state, t)
    kinds, cur = {}, None
    for line in out.splitlines():
        m = re.match(r"# (écrit|remis à zéro|modifié|lu) \(\d+\)", line)
        if m:
            cur = m.group(1)
            continue
        b = re.search(r"\[(\S+) \d+-\d+\]", line)
        if cur and b and not line.startswith("#"):
            f = Path(line.split(":", 1)[0]).name
            kinds.setdefault(cur, Counter())[f"{b.group(1).split('.')[-1]} ({f})"] += 1
    if not kinds or set(kinds) == {"lu"} and len(kinds["lu"]) < 2:
        return None
    parts = [f"{k} dans " + ", ".join(list(c)[:3]) + (" …" if len(c) > 3 else "") for k, c in kinds.items()]
    return f"`{t}` (état) : " + " ; ".join(parts) + f" (state {t})"


def about_words(q, words: list[str]) -> str | None:
    """Les mots d'un grep sont des alternatives (a|b|c) : une ligne compte dès qu'elle en contient un."""
    r = q.concept(" ".join(words), any_word=len(words) > 1)
    if not r or not r.get("top"):
        return None
    top = r["top"][:3]
    txt = f"« {' '.join(words)} » dans les commentaires et docs → " + ", ".join(
        f"{q.label(s).rstrip('()')} ({Path(q.S[s]['f']).name}:{q.S[s]['l']})"
        for s in top)
    links = q.links(top)
    if links:
        txt += " ; lien : " + links[0].split("  →")[0]
    if r.get("names"):
        txt += " ; noms du code : " + ", ".join(r["names"][:4])
    return txt + f" (search {' '.join(words)})"


def about_hits(q, text: str) -> str | None:
    blocks = Counter()
    for f, l in HIT.findall(text[:200000]):
        f = f.replace("\\", "/")
        f = next((x for x in q.F if x == f or x.endswith("/" + f) or f.endswith("/" + x)), None)
        if f:
            b = q._block_at(f, int(l))
            if b:
                blocks[f"{b[2]} ({Path(f).name}:{b[0]}-{b[1]})"] += 1
    if len(blocks) < 2:
        return None
    return "résultats rangés par bloc : " + ", ".join(f"{b} ×{n}" for b, n in blocks.most_common(5)) \
        + (f" … +{len(blocks) - 5}" if len(blocks) > 5 else "")


def answer(ev: dict) -> str:
    tool, inp = ev.get("tool_name", ""), ev.get("tool_input") or {}
    pats = patterns(tool, inp)
    ts = list(dict.fromkeys(t for p in pats for t in terms(p)))[:6]
    if not ts:
        return ""
    sys.path.insert(0, str(HERE.parent))
    from codegraph.query import Q, load
    q = Q(load())
    by_name = {}
    for s, S in q.S.items():
        by_name.setdefault(S["n"], []).append(s)
    lines, words = [], []
    for t in ts:
        if not IDENT.match(t):
            words += re.findall(r"\w{3,}", t)
            continue
        line = about_name(q, t, by_name)
        if line is None and (("_" in t or "." in t or t.islower()) and len(t) > 3):
            line = about_state(q, t)
        if line:
            lines.append(line)
        elif t.isalpha() and t.lower() == t:
            words.append(t)
    if words and len(lines) < 3:
        line = about_words(q, words[:4])
        if line:
            lines.append(line)
    resp = ev.get("tool_response")
    text = resp if isinstance(resp, str) else json.dumps(resp, ensure_ascii=False) if resp else ""
    h = about_hits(q, text)
    if h:
        lines.append(h)
    if not lines:
        return ""
    out, size = [], 0
    for l in lines:
        l = l if len(l) <= 330 else l[:327] + "…"
        if size + len(l) > MAX:
            break
        out.append("- " + l)
        size += len(l)
    return "codegraph (graphe du dépôt, `python -m codegraph.query …`) ajoute à ce grep :\n" + "\n".join(out)


def main() -> int:
    try:
        if OFF.exists():
            return 0
        ev = json.loads(sys.stdin.buffer.read().decode("utf-8", errors="replace"))
        ctx = answer(ev)
        if ctx:
            sys.stdout.write(json.dumps({"hookSpecificOutput": {"hookEventName": "PostToolUse",
                                                                "additionalContext": ctx}}))
    except Exception:
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
