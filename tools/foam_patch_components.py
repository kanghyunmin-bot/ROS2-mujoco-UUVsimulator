"""Count shared-edge components of the hull patch in an ASCII OpenFOAM mesh."""
from collections import Counter, defaultdict
from pathlib import Path
import re
import sys


def hull_components(folder):
    """Return connected face counts and the edge incidence histogram."""
    mesh = folder / "constant/polyMesh"
    patch = re.search(r"\bhull\s*\{([^{}]+)\}", (mesh / "boundary").read_text())
    if not patch:
        raise ValueError("Expected one hull boundary")
    n, first = (int(re.search(key + r"\s+(\d+);", patch[1])[1]) for key in ("nFaces", "startFace"))
    raw = re.findall(r"^(\d+)\(([\d ]+)\)[ \t]*$", (mesh / "faces").read_text(), flags=re.M)
    faces = [(int(size), list(map(int, r.split()))) for size, r in raw[first:first+n]]
    if not n or len(faces) != n or any(size != len(f) or len(set(f)) != size or size < 3 for size, f in faces):
        raise ValueError("Missing or invalid ASCII faces")
    edges = defaultdict(list)
    neighbors = [set() for _ in faces]
    for i, (_, face) in enumerate(faces):
        for a, b in zip(face, face[1:] + face[:1], strict=True):
            edges[tuple(sorted((a, b)))].append(i)
    for group in edges.values():
        for f in group:
            neighbors[f].update(group)
    unseen = set(range(n))
    counts = []
    while unseen:
        pending = [unseen.pop()]
        before = len(unseen) + 1
        while pending:
            new = neighbors[pending.pop()] & unseen
            pending.extend(new)
            unseen.difference_update(new)
        counts.append(before - len(unseen))
    return sorted(counts), dict(Counter(map(len, edges.values())))


if __name__ == "__main__":
    for path in sys.argv[1:]:
        print(path, *hull_components(Path(path)))
