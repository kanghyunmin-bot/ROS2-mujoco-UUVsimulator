"""Build an import graph from the same Python modules as the API page."""

import ast
import json
import re
import subprocess
from pathlib import Path

from mkdocs.structure.files import File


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
            "<!-- imports -->", "![T200 및 센서 모듈의 직접 의존성](assets/imports.svg)"
        )
    return markdown
