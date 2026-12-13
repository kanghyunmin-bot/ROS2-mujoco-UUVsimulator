"""Compare the documented Python and C++ surface, not implementation bodies."""

import argparse
import ast
import json
import re
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

MANIFEST = Path("docx/api/signatures.json")
MIGRATION = Path("docx/migration.md")
API_PAGE = Path("docx/api/python.md")


def python_api(module, code):
    """Read source without importing ROS nodes or native libraries."""
    result = {}

    def visit(scope, prefix):
        for item in scope.body:
            if isinstance(scope, ast.ClassDef) and isinstance(item, ast.AnnAssign):
                if isinstance(item.target, ast.Name) and not item.target.id.startswith("_"):
                    result[prefix + item.target.id] = ast.unparse(item)
                continue
            if not isinstance(item, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
                continue
            if item.name.startswith("_") and item.name != "__init__":
                continue
            key = prefix + item.name
            if not ast.get_docstring(item) and item.name != "__init__":
                raise ValueError(f"{key} is missing a docstring")
            decorators = [ast.unparse(d) for d in item.decorator_list]
            if isinstance(item, ast.ClassDef):
                signature = "class(" + ", ".join(map(ast.unparse, item.bases)) + ")"
                visit(item, key + ".")
            else:
                signature = "async " if isinstance(item, ast.AsyncFunctionDef) else ""
                signature += "(" + ast.unparse(item.args) + ")"
                if item.returns:
                    signature += " -> " + ast.unparse(item.returns)
            result[key] = " ".join(["@" + d for d in decorators] + [signature])

    visit(ast.parse(code), module + ".")
    return result


def cpp_api(folder):
    """Follow only the current XML index, never stale cached XML files."""
    functions = {}
    for compound in ET.parse(folder / "index.xml").findall("compound"):
        if compound.get("kind") not in {"class", "struct", "file", "namespace"}:
            continue
        xml = ET.parse(folder / (compound.attrib["refid"] + ".xml"))
        for node in xml.findall(".//memberdef[@kind='function'][@prot='public']"):
            name = node.findtext("qualifiedname") or node.findtext("name")
            if not any(node.findall(tag + "/para") for tag in ("briefdescription", "detaileddescription")):
                raise ValueError(f"{name} is missing Doxygen documentation")
            returns = "".join(node.find("type").itertext())
            signature = returns + " " + node.findtext("argsstring", "")
            functions.setdefault("cpp:" + name, set()).add(" ".join(signature.split()))
    if not functions:
        raise ValueError("Doxygen produced no public functions. Check the registered headers.")
    return {key: sorted(values) for key, values in functions.items()}


def collect():
    plugins = yaml.safe_load(Path("mkdocs.yml").read_text())["plugins"]
    plugin = next(p["mkdocstrings"] for p in plugins if isinstance(p, dict) and "mkdocstrings" in p)
    root = Path(plugin["handlers"]["python"]["paths"][0])
    api = cpp_api(Path(".docs-build/doxygen/cpp/xml"))
    for module in re.findall(r"^::: ([\w.]+)$", API_PAGE.read_text(), re.MULTILINE):
        path = root.joinpath(*module.split(".")).with_suffix(".py")
        api.update(python_api(module, path.read_text()))
    return api


def compare(old, new, migration_updated):
    added = sorted(new.keys() - old.keys())
    removed = sorted(old.keys() - new.keys())
    changed = sorted(k for k in old.keys() & new.keys() if old[k] != new[k])
    for label, names in (("Added", added), ("Removed", removed), ("Changed", changed)):
        if names:
            print(label, *names, sep="\n  ")
    if (removed or changed) and not migration_updated:
        raise ValueError("Review compatibility and update docx/migration.md in the same change.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--base", default="HEAD")
    parser.add_argument("--update", action="store_true")
    args = parser.parse_args()
    api = collect()
    if args.update:
        MANIFEST.write_text(json.dumps(api, indent=2, sort_keys=True, ensure_ascii=False) + "\n")
    elif api != json.loads(MANIFEST.read_text()):
        compare(json.loads(MANIFEST.read_text()), api, True)
        raise SystemExit("Run make docs-api and review the resulting API diff.")
    rev = subprocess.check_output(
        ["git", "rev-parse", "--verify", "--end-of-options", args.base + "^{commit}"], text=True
    ).strip()
    tracked = subprocess.check_output(["git", "ls-tree", "--name-only", rev, str(MANIFEST)])
    if tracked:
        previous = json.loads(subprocess.check_output(["git", "show", f"{rev}:{MANIFEST}"]))
        old_note = subprocess.check_output(["git", "show", f"{rev}:{MIGRATION}"])
        if not args.update:
            compare(previous, api, old_note.strip() != MIGRATION.read_bytes().strip())
    else:
        print("Initial API inventory; no previous manifest at", rev[:10])
    print(f"Verified {len(api)} documented API entries including public fields.")


if __name__ == "__main__":
    main()
