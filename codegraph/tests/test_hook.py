"""Le hook après un grep : lit le motif dans Grep, Bash ou PowerShell, ne casse jamais, ajoute peu."""
from __future__ import annotations

import pytest

from codegraph import hook, query

pytestmark = pytest.mark.skipif(not query.MODEL.exists(), reason="carte non construite")


def test_patterns_from_tools():
    assert hook.patterns("Grep", {"pattern": "a|b"}) == ["a|b"]
    cmd = r'cd x && grep -rniE "amas|suspect" src --include=*.py | head -5'
    assert hook.patterns("Bash", {"command": cmd}) == ["amas|suspect"]
    assert hook.patterns("Bash", {"command": r"grep -n -A 3 -e set_state world.py"}) == ["set_state"]
    assert hook.patterns("Bash", {"command": "ls && wc -l *.py"}) == []
    assert hook.patterns("Bash", {"command": "python -m codegraph.query refs X | grep foo"}) == []


def test_terms_split_alternatives_and_drop_noise():
    assert hook.terms(r"def set_state|set_state\(") == ["set_state", "set_state"]
    assert hook.terms(r"world\.near\b|check_near") == ["world.near", "check_near"]


def test_answer_is_short_and_safe():
    q = query.Q(query.load())
    name = next(S["n"] for S in sorted(q.S.values(), key=lambda S: -S.get("pr", 0))
                if S["k"] == "method" and not S["n"].startswith("_") and len(S["n"]) > 5
                and sum(1 for T in q.S.values() if T["n"] == S["n"]) == 1)
    out = hook.answer({"tool_name": "Grep", "tool_input": {"pattern": name}, "tool_response": {"content": ""}})
    assert out.startswith("codegraph") and name in out and len(out) < 900
    assert hook.answer({"tool_name": "Bash", "tool_input": {"command": "echo hi"}}) == ""
