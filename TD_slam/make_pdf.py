"""Reponses_TP_ICP_GraphSLAM.md -> PDF (compact layout), printed by headless Chrome.

Needs: pip install markdown-it-py pygments
Usage: python make_pdf.py [output.pdf]
"""
import os
import re
import subprocess
import sys
import tempfile
from pathlib import Path

from markdown_it import MarkdownIt
from pygments import highlight
from pygments.formatters import HtmlFormatter
from pygments.lexers import get_lexer_by_name

HERE = Path(__file__).resolve().parent
SRC = HERE / "Reponses_TP_ICP_GraphSLAM.md"
CHROME = r"C:\Program Files\Google\Chrome\Application\chrome.exe"

CSS = """
@page { size: A4; margin: 12mm 14mm;
        @bottom-center { content: counter(page) " / " counter(pages); font: 8pt 'Segoe UI', sans-serif; color: #555; } }
body { font: 9.5pt/1.32 'Segoe UI', sans-serif; margin: 0; color: #111; }
h1 { font-size: 16pt; margin: 0 0 4pt; }
h2 { font-size: 12.5pt; margin: 9pt 0 3pt; border-bottom: 0.5pt solid #bbb; }
h3 { font-size: 10.5pt; margin: 6pt 0 2pt; }
h1, h2, h3 { break-after: avoid; }
p { margin: 3pt 0; orphans: 2; widows: 2; }
ul, ol { margin: 2pt 0; padding-left: 16pt; }
li { margin: 0.5pt 0; }
ul, ol, li, p { break-inside: avoid; }
p.intro { break-after: avoid; }
blockquote { margin: 4pt 0; padding: 1pt 8pt; border-left: 2pt solid #bbb; color: #333; }
hr { display: none; }
code { font: 8.5pt Consolas, monospace; }
pre { background: #f5f5f5; padding: 4pt 6pt; margin: 4pt 0; white-space: pre-wrap;
      break-inside: avoid; }
pre, pre code { font: 7.8pt/1.25 Consolas, monospace; }
table { border-collapse: collapse; margin: 4pt auto; font-size: 8.5pt; line-height: 1.2;
        break-inside: avoid; }
th, td { border: 0.5pt solid #ccc; padding: 1pt 6pt; }
th { background: #f0f0f0; }
table.figs { width: 100%; table-layout: fixed; }
table.figs th, table.figs td { border: 0; background: none; padding: 0 2pt; text-align: center; }
table.figs img { width: 100%; display: block; }
table.figs.n2 { width: 84%; }
p.fig { text-align: center; break-inside: avoid; }
p.fig:has(+ p > em:only-child) { break-after: avoid; }
p.fig img { max-width: 100%; max-height: 62mm; }
p.fig img[src*="fr079_reference"] { max-height: 34mm; }
p.fig img[src*="debug_t650"] { max-height: 78mm; }
p.fig img[src*="demo"] { max-height: 130mm; }
p.fig + p:has(> em:only-child) { font-size: 8.5pt; line-height: 1.25; break-inside: avoid; }
pre.long { break-inside: auto; }
h2.appendix { break-before: page; }
"""


def code(text, lang, _):
    if not lang:
        return ""
    return highlight(text, get_lexer_by_name(lang), HtmlFormatter(nowrap=True))


def figure_table(m):
    """Tables that hold images: no borders, one equal column per image."""
    n = m.group(0).count("<img")
    return m.group(0).replace("<table>", f'<table class="figs n{n}">', 1) if n else m.group(0)


def build_html():
    md = MarkdownIt("commonmark", {"highlight": code}).enable("table")
    body = md.render(SRC.read_text(encoding="utf-8"))
    body = re.sub(r"<table>.*?</table>", figure_table, body, flags=re.S)
    # "...:" stays with the list it introduces; only long listings may be cut
    body = re.sub(r"<p>(?=(?:(?!</p>).)*:</p>)", '<p class="intro">', body, flags=re.S)
    body = re.sub(r"<pre>(?=(?:(?!</pre>).){4000})", '<pre class="long">', body, flags=re.S)
    body = body.replace("<p><img", '<p class="fig"><img')
    body = body.replace("<h2>Appendix", '<h2 class="appendix">Appendix')
    return (f'<!DOCTYPE html><html lang="en"><head><meta charset="utf-8"><title>TP ICP GraphSLAM</title>'
            f'<base href="{HERE.as_uri()}/"><style>{HtmlFormatter().get_style_defs("pre")}{CSS}</style>'
            f"</head><body>{body}</body></html>")


def main():
    out = Path(sys.argv[1] if len(sys.argv) > 1 else SRC.with_suffix(".pdf")).resolve()
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as tmp:
        page = Path(tmp) / "report.html"
        page.write_text(build_html(), encoding="utf-8")
        subprocess.run([CHROME, "--headless", "--disable-gpu", "--no-pdf-header-footer",
                        f"--user-data-dir={os.path.join(tmp, 'profile')}",
                        f"--print-to-pdf={out}", page.as_uri()], check=True, capture_output=True)
    print(out)


if __name__ == "__main__":
    main()
