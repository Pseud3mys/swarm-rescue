"""Le découpage d'une doc en sections pour la carte (codegraph/docmap.py)."""
from codegraph.docmap import md_heads, md_ranges, md_units

SHORT = """# Titre

Intro.

## Un. Premier

texte

### détail

```
## pas un titre (code)
```

## Deux

fin
"""


def test_main_level_and_folding():
    heads = md_heads(SHORT)
    assert [h[1] for h in heads] == ["Titre", "Un. Premier", "détail", "Deux"]   # le titre dans le code ne compte pas
    us = md_units(heads, SHORT.count("\n") + 1)
    assert [u["q"] for u in us] == ["Un· Premier", "Deux"]   # le # seul est le titre ; point -> « · »
    assert us[0]["parent"] is None and us[0]["e"] == us[1]["l"] - 1
    assert len(us[0]["heads"]) == 2                            # « détail » compte avec sa section (courte)


def test_long_section_opens():
    body = "\n".join(["# T", "## Grande"] + ["x"] * 30 + ["### A"] + ["y"] * 30 + ["### B", "z", "## Petite", "w"])
    rs = md_ranges(body)
    names = [q for q, _, _ in rs]
    assert names == ["Grande", "Grande.A", "Grande.B", "Petite"]
    big, a = rs[0], rs[1]
    assert big[1] < a[1] <= a[2] < rs[2][1] <= big[2]


def test_duplicates_and_no_heading():
    us = md_units(md_heads("## X\na\n## X\nb\n"), 4)
    assert [u["q"] for u in us] == ["X", "X (2)"]
    assert md_units([], 10) == []
