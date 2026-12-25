"""Build with python -m sphinx -W docs docs/_build/html."""
from pathlib import Path

project = "vrchat_ros2"
author = "decwest"
copyright = "2026, decwest"
release = (Path(__file__).resolve().parents[1] / "VERSION").read_text(encoding="ascii").strip()
language = "en"
extensions = ["myst_parser", "sphinx_rtd_theme"]
myst_heading_anchors = 4
include_patterns = ["index.rst", "license.rst", "guide/*.md", "guide/ai-setup.rst"]
exclude_patterns = ["_build"]
html_theme = "sphinx_rtd_theme"
html_title = f"{project} {release}"
html_theme_options = {"navigation_depth": 3, "style_nav_header_background": "#16475a"}
html_static_path = ["_static"]
html_css_files = ["guide.css"]
html_show_sourcelink = False
