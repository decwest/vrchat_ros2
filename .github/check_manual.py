"""Check Sphinx output under a GitHub Pages project subpath."""
from html.parser import HTMLParser
from pathlib import Path
import sys
from urllib.parse import unquote, urlsplit


class Page(HTMLParser):
    def __init__(self, path):
        super().__init__()
        self.ids = set()
        self.urls = set()
        self.feed(path.read_text(encoding="utf-8"))
        self.close()

    def handle_starttag(self, tag, attrs):
        for key, value in attrs:
            if key == "id":
                self.ids.add(value)
            elif key in ("href", "src") and value:
                self.urls.add(value)


def check(root):
    pages = {path: Page(path) for path in root.rglob("*.html")}
    errors = []
    for name in ("index.html", "search.html", "searchindex.js", "license.html"):
        if not (root / name).is_file():
            errors.append(f"Missing {name}")
    for source, page in pages.items():
        for url in sorted(page.urls):
            parts = urlsplit(url)
            if parts.scheme or parts.netloc:
                continue
            target = (source.parent / unquote(parts.path)).resolve() if parts.path else source
            if not target.is_relative_to(root) or not target.is_file():
                errors.append(f"{source.relative_to(root)}: invalid project URL {url}")
            elif parts.fragment and target in pages and unquote(parts.fragment) not in pages[target].ids:
                errors.append(f"{source.relative_to(root)}: unknown anchor {url}")
    if errors:
        raise SystemExit("\n".join(errors))
    print(f"Checked {len(pages)} HTML pages and their local links.")


if __name__ == "__main__":
    check(Path(sys.argv[1]).resolve())
