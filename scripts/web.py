"""Builds the website in docs/ from docs/_web: one frame, one file per page and language.

python scripts/web.py          writes the pages and the sitemap
python scripts/web.py --check  fails if a written page is out of date or a local link is broken

Each page starts with "key: value" lines, a blank line and then the HTML of its body.
{{root}} is the way back to the top folder, {{page:name}} the address of another page.
"""
import html
import re
import sys
from pathlib import Path

DOCS = Path(__file__).resolve().parent.parent / "docs"
SITE = "https://terracorsa.org/"
# name of the page -> address in each language
PAGES = {
    "inicio": {"es": "", "en": "en/"},
    "como": {"es": "como-funciona/", "en": "en/how-it-works/"},
    "pistas": {"es": "pistas/", "en": "en/roads/"},
    "guia": {"es": "guia/", "en": "en/guide/"},
    "paises": {"es": "paises/", "en": "en/countries/"},
    "preguntas": {"es": "preguntas/", "en": "en/questions/"},
}
OTHER = {"es": "en", "en": "es"}


def read_page(lang, name):
    head, body = (DOCS / "_web" / lang / f"{name}.html").read_text("utf-8").split("\n\n", 1)
    return dict(line.split(": ", 1) for line in head.splitlines()), body


def build():
    out = {}
    for lang in ("es", "en"):
        frame = (DOCS / "_web" / f"marco.{lang}.html").read_text("utf-8")
        heads = {name: read_page(lang, name) for name in PAGES}
        for name, (meta, body) in heads.items():
            path = PAGES[name][lang]
            root = "../" * path.count("/")
            link = lambda m: (root + PAGES[m.group(1)][lang]) or "./"
            menu = "".join(
                '<a href="{{page:%s}}"%s>%s</a>'
                % (n, ' aria-current="page"' if n == name else "", heads[n][0]["menu"])
                for n in PAGES
                if n != "inicio"
            )
            text = frame.replace("{{body}}", body.rstrip()).replace("{{menu}}", menu)
            for key in ("title", "description"):
                text = text.replace("{{%s}}" % key, html.escape(meta[key]))
            text = text.replace("{{image}}", SITE + "img/" + meta.get("image", "carretera.jpg"))
            text = text.replace("{{url}}", SITE + path)
            text = text.replace("{{url_es}}", SITE + PAGES[name]["es"])
            text = text.replace("{{url_en}}", SITE + PAGES[name]["en"])
            text = text.replace("{{other}}", (root + PAGES[name][OTHER[lang]]) or "./")
            text = re.sub(r"\{\{page:(\w+)\}\}", link, text).replace("{{root}}", root)
            assert "{{" not in text, f"{lang}/{name}: unknown mark"
            out[path + "index.html"] = text
    urls = "".join(f"  <url><loc>{SITE}{p[lang]}</loc></url>\n" for lang in ("es", "en") for p in PAGES.values())
    out["sitemap.xml"] = (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        f'<urlset xmlns="http://www.sitemaps.org/schemas/sitemap/0.9">\n{urls}</urlset>\n'
    )
    return out


def check(pages):
    bad = [p for p, t in pages.items() if not (DOCS / p).is_file() or (DOCS / p).read_text("utf-8") != t]
    bad = [f"out of date: {p}" for p in bad]
    for path, text in pages.items():
        ids = set(re.findall(r'\bid="([^"]+)"', text))
        for ref in re.findall(r'(?:href|src)="([^"]+)"', text):
            if re.match(r"[a-z]+:", ref):
                continue
            file, _, anchor = ref.partition("#")
            if not file:
                if anchor not in ids:
                    bad.append(f"{path}: #{anchor}")
                continue
            target = (DOCS / path).parent / file
            if not (target / "index.html" if file.endswith("/") else target).is_file():
                bad.append(f"{path}: {ref}")
    return bad


if __name__ == "__main__":
    pages = build()
    if "--check" not in sys.argv:
        for path, text in pages.items():
            (DOCS / path).parent.mkdir(parents=True, exist_ok=True)
            (DOCS / path).write_text(text, "utf-8", newline="\n")
    problems = check(pages)
    print("\n".join(problems) or f"{len(pages)} files ok")
    sys.exit(bool(problems))
