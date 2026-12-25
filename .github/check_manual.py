"""Check Sphinx output under a GitHub Pages project subpath."""
from html.parser import HTMLParser
import json
from pathlib import Path
import re
import xml.etree.ElementTree as ET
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


def check_versions(repo):
    version = (repo / "VERSION").read_text(encoding="ascii").strip()
    if not re.fullmatch(r"[0-9]+[.][0-9]+[.][0-9]+", version):
        raise SystemExit("Expected a numeric major.minor.patch in VERSION")
    versions = {p: ET.parse(p).findtext("version") for p in (repo / "ros2").glob("*/package.xml")}
    if not versions:
        raise SystemExit("No ROS package manifests found")
    unity = repo / "unity/VRChatROS2/package.json"
    versions[unity] = json.loads(unity.read_text(encoding="utf-8"))["version"]
    for path, actual in versions.items():
        if actual != version:
            raise SystemExit(f"{path}: expected {version}, got {actual}")
    for file, text in (("README.md", f"/releases/tag/v{version})"), ("CHANGELOG.md", f"## v{version} ")):
        if text not in (repo / file).read_text(encoding="utf-8"):
            raise SystemExit(f"{file}: missing v{version} release reference")
    print(f"Verified version {version} in {len(versions)} packages.")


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
    check_versions(Path(__file__).resolve().parents[1])
    check(Path(sys.argv[1]).resolve())
