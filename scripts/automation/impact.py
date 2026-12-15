"""Select checks for changed UUV-SIM paths and inspect source without modifying it."""
from __future__ import annotations

import ast
import json
from pathlib import Path, PurePosixPath
import re
from urllib.parse import unquote, urlsplit


# Keep quick checks small and independent of the GPU, ROS, SITL and real bags.
_RULES = (
    (('uuv_mujoco/physics/', 'uuv_mujoco/sim/physics/', 'uuv_mujoco/sim/runtime/underwater_'),
     'physics', ('tests/test_displacement.py', 'tests/test_hull_invariants.py'),
     ('benchmark', 'cuda'), ('context/project/validation.md',)),
    (('uuv_mujoco/sim/runtime/model_', 'uuv_mujoco/scenes/', 'uuv_mujoco/assets/bluerov2_standard/'),
     'geometry', ('tests/test_blue_collision.py', 'tests/test_blue_displacement.py'),
     ('benchmark', 'integration', 'cuda'), ('context/project/validation.md',)),
    (('uuv_mujoco/bridge/', 'uuv_mujoco/sim/runtime/simulation_step_', 'ros2/'),
     'communication', ('tests/test_sensor_timing_transport.py', 'tests/test_rigid_sensors.py'),
     ('integration', 'jazzy'), ('context/project/architecture.md',)),
    (('uuv_mujoco/station/', 'uuv_mujoco/viser_', 'tools/zenoh_view'),
     'station', ('tests/test_station_device.py', 'tests/test_web_view.py'),
     ('gui', 'integration'), ('context/project/architecture.md',)),
    (('uuv_mujoco/real2sim/', 'tools/calibr', 'tools/refit_', 'tools/yaw_refit', 'tools/blue_initial_fit'),
     'calibration', ('tests/test_blue_initial_fit.py', 'tests/test_vehicle_trial.py'),
     ('integration', 'benchmark'), ('context/project/validation.md',)),
    (('uuv_mujoco/config/',),
     'configuration', ('tests/test_device_selection.py', 'tests/test_vehicle_inputs.py'),
     ('integration', 'benchmark'), ('context/project/architecture.md',)),
    (('hooks/', 'scripts/automation/', '.agents/skills/', 'context/', 'templates/', '.github/'),
     'automation', (), ('selftest',), ('context/project/status.md',)),
)
_EXCLUDED = frozenset({'.git', '.agent-local', '.omx', '.venv', '.venv-docs', '.pytest_cache',
                       '__pycache__', 'logs', 'outputs', 'generated', '.docs-build', 'build', 'install', 'log'})
_CONFLICT = re.compile(r'^(?:<{7}(?:\s|$)|={7}\s*$|>{7}(?:\s|$)|\|{7}(?:\s|$))', re.MULTILINE)
_HANGUL = re.compile(r'[\u1100-\u11ff\u3130-\u318f\ua960-\ua97f\uac00-\ud7ff\uffa0-\uffdc]')
_PRIVATE_KEY = re.compile(r'-----BEGIN (?:RSA |EC |OPENSSH |DSA )?PRIVATE KEY-----')
_SECRET = re.compile(r'(?i)\b(?:api[_-]?key|secret[_-]?key|access[_-]?token|password)\s*[:=]\s*[\'"]([A-Za-z0-9_+/.=-]{24,})[\'"]')
_LINK = re.compile(r'!?\[[^\]\n]*\]\(([^\s)]+)(?:\s+[\'"][^\n]*[\'"])?\)')
_TEXT = frozenset({'.py', '.md', '.rst', '.txt', '.yaml', '.yml', '.json', '.toml', '.sh', '.bash',
                   '.js', '.html', '.css', '.xml', '.csv', '.h', '.hpp', '.c', '.cpp', '.ini'})
_MAX_BYTES = 10 * 1024 * 1024


def _ignored(path: str) -> bool:
    parts = PurePosixPath(path).parts
    return not parts or any(p in _EXCLUDED or p.startswith('.venv') for p in parts)


def plan(paths: list[str], *, quick: bool) -> dict:
    """Return relevant modules, existing checks, optional wider actions and context."""
    modules: set[str] = set()
    tests: set[str] = set()
    actions: set[str] = set()
    context: set[str] = set()
    root = Path(__file__).resolve().parents[2]
    relevant = sorted({p.replace('\\', '/') for p in paths if p and not _ignored(p)})
    for path in relevant:
        matched = False
        if path.startswith('tests/') and path.endswith('.py'):
            modules.add('tests')
            tests.add(path)
            matched = True
        if path.endswith(('.md', '.rst')) or path == 'mkdocs.yml':
            modules.add('documentation')
            actions.add('docs')
            matched = True
        if path.startswith('requirements') or path in ('Makefile', 'pytest.ini', 'ros2/env.bash'):
            modules.add('environment')
            actions.update(('environment', 'build', 'full'))
            matched = True
        if path in ('AGENTS.md', '.gitignore', '.gitattributes'):
            modules.add('project')
            actions.update(('selftest', 'full'))
            matched = True
        for prefixes, module, selected, wider, references in _RULES:
            if path.startswith(prefixes):
                modules.add(module)
                tests.update(selected)
                actions.update(wider)
                context.update(references)
                matched = True
        # A same-name test is useful for single-module changes and checked for existence.
        if path.endswith('.py'):
            candidate = f'tests/test_{Path(path).stem}.py'
            if (root / candidate).is_file():
                tests.add(candidate)
                matched = True
        if not matched:
            modules.add('unmapped')
            actions.add('full')
    if 'unmapped' in modules:
        tests.add('tests/test_engine_migration.py::test_default_pool_and_legacy_routes')
    if quick:
        # GPU test files, device-specific tests and long experiments must never run on save.
        replacements = {
            'tests/test_blue_displacement.py': [
                'tests/test_blue_displacement.py::test_cad_separates_four_floats_from_open_motor_wells',
                'tests/test_blue_displacement.py::test_tilted_cad_complement_and_volume_moments',
            ],
            'tests/test_device_selection.py': [
                'tests/test_device_selection.py::test_device_and_graph_selection',
                'tests/test_device_selection.py::test_unavailable_cuda_cannot_fall_back_to_cpu',
            ],
        }
        selected = set()
        for test in tests:
            if any(x in test for x in ('cuda', 'gpu', 'warp_')):
                continue
            selected.update(replacements.get(test, [test]))
        tests = selected
        actions &= {'selftest', 'build'}
    # New test paths are allowed even if they are only staged, while mapped tests must exist.
    tests = {p for p in tests if p.split('::', 1)[0] in relevant or (root / p.split('::', 1)[0]).is_file()}
    return dict(modules=sorted(modules), tests=sorted(tests), actions=sorted(actions), context=sorted(context))


def inspect_files(root: Path, paths: list[str]) -> list[str]:
    """Inspect files within a complete tree or staged snapshot and return concise errors."""
    root = root.resolve()
    errors: list[str] = []
    for name in sorted(set(paths)):
        relative = PurePosixPath(name)
        if relative.is_absolute() or '..' in relative.parts or _ignored(name):
            continue
        if _HANGUL.search(name):
            errors.append(f'{name}: project paths must use English')
        path = root.joinpath(*relative.parts)
        # Deleted files and symlinks need no source-content inspection.
        if not path.is_file() or path.is_symlink():
            continue
        if not path.resolve().is_relative_to(root):
            errors.append(f'{name}: path resolves outside the checked tree')
            continue
        if path.stat().st_size > _MAX_BYTES:
            errors.append(f'{name}: file exceeds the 10 MiB review threshold')
            continue
        if (path.name in {'.env', 'id_rsa', 'id_dsa', 'id_ed25519', 'id_ecdsa', '.netrc', '.pypirc'}
                or path.suffix.lower() in {'.pfx', '.p12', '.key', '.pem'}
                or path.name.startswith('.env.') and not path.name.endswith(('.example', '.sample', '.template'))):
            errors.append(f'{name}: possible credential file. Keep private inputs outside Git')
            continue
        source = path.suffix.lower() in _TEXT or path.name in ('Makefile', 'AGENTS.md', '.gitignore')
        try:
            data = path.read_text(encoding='utf-8')
        except UnicodeError:
            if source:
                errors.append(f'{name}: expected UTF-8 text')
            continue
        if _PRIVATE_KEY.search(data) or _SECRET.search(data):
            errors.append(f'{name}: possible embedded credential')
        if '\0' in data:
            if source:
                errors.append(f'{name}: unexpected binary data')
            continue
        if _CONFLICT.search(data):
            errors.append(f'{name}: unresolved merge marker')
        if not source:
            continue
        if _HANGUL.search(data):
            errors.append(f'{name}: project text must use English')
        if any(line.endswith((' ', '\t')) for line in data.splitlines()):
            errors.append(f'{name}: trailing whitespace')
        if data and not data.endswith('\n'):
            errors.append(f'{name}: missing final newline')
        if path.suffix == '.py':
            try:
                ast.parse(data, filename=name)
            except (SyntaxError, ValueError) as exc:
                errors.append(f'{name}:{getattr(exc, "lineno", "?")}: invalid Python syntax')
        if path.suffix == '.json':
            try:
                json.loads(data)
            except (ValueError, RecursionError) as exc:
                errors.append(f'{name}:{getattr(exc, "lineno", "?")}: invalid JSON')
        if path.suffix == '.md':
            # Ignore fenced examples and links with templates or shell expansions.
            visible = re.sub(r'(?ms)^\s*(`{3,}|~{3,}).*?^\s*\1\s*$', '', data)
            for raw in _LINK.findall(visible):
                target = unquote(raw.strip('<>'))
                url = urlsplit(target)
                if (not url.path or url.scheme or url.netloc or url.path.startswith('/')
                        or any(c in url.path for c in ('{', '}', '$', '*'))):
                    continue
                dest = (path.parent / url.path).resolve()
                if dest.is_relative_to(root) and not dest.exists():
                    errors.append(f'{name}: missing local link {url.path}')
    return errors
