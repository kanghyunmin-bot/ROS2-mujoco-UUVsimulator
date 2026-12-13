"""Build an import graph from the same Python modules as the API page."""

import ast
import json
import os
import re
import subprocess
from pathlib import Path
from urllib.parse import quote

from mkdocs.structure.files import File


def on_config(config, **kwargs):
    """Point edits at the branch being documented, including Actions checkouts."""
    branch = os.getenv("GITHUB_HEAD_REF") or os.getenv("GITHUB_REF_NAME")
    if not branch:
        ref = subprocess.run(
            ["git", "branch", "--show-current"], capture_output=True, text=True
        )
        branch = ref.stdout.strip()
    config.edit_uri = f"edit/{quote(branch, safe='/')}/docx/" if branch else ""
    return config


def on_page_context(context, page, config, **kwargs):
    """Doxygen and other synthetic pages have no editable Markdown source."""
    if not (Path(config.docs_dir) / page.file.src_uri).is_file():
        page.edit_url = None
    return context


def on_files(files, config, **kwargs):
    page = Path(config.docs_dir, "api/python.md").read_text(encoding="utf-8")
    modules = re.findall(r"^::: ([\w.]+)$", page, re.MULTILINE)
    if not modules:
        raise ValueError("No Python modules registered in docx/api/python.md")
    root = Path(config.plugins["mkdocstrings"].config["handlers"]["python"]["paths"][0])
    graph = ['digraph {', 'rankdir=LR; bgcolor="transparent"; nodesep=0.18;',
             'node [shape=box style="filled,rounded" fontname="sans" fontsize=12 '
             'fillcolor="#e3f5f3" color="#17766c" fontcolor="#163b43"];',
             'edge [color="#638590" arrowsize=0.6];']
    for module in modules:
        path = root.joinpath(*module.split(".")).with_suffix(".py")
        tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
        source = json.dumps(module)
        graph.append(f'{source} [fillcolor="#17364b" fontcolor="white"];')
        for item in tree.body:
            if isinstance(item, ast.ImportFrom):
                parts = module.split(".")[:-item.level] if item.level else []
                names = [".".join(parts + [item.module])] if item.module else [
                    ".".join(parts + [alias.name]) for alias in item.names]
            elif isinstance(item, ast.Import):
                names = [alias.name for alias in item.names]
            else:
                continue
            for name in names:
                local = root.joinpath(*name.split("."))
                if local.with_suffix(".py").is_file() or (local / "__init__.py").is_file():
                    graph.append(f"{source} -> {json.dumps(name)};")
    svg = subprocess.check_output(["dot", "-Tsvg"], input="\n".join(graph + ["}"]).encode())
    files.append(File.generated(config, "assets/imports.svg", content=svg))
    return files

def on_page_markdown(markdown, page, **kwargs):
    if page.file.src_uri == "architecture.md":
        return markdown.replace(
            "<!-- imports -->", "![Direct dependencies of T200 and sensor modules](assets/imports.svg)"
        )
    return markdown
