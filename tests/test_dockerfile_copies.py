"""Every file a driver Dockerfile names must actually exist.

These Dockerfiles `COPY` sources by name rather than by directory, so a file
that is renamed, moved or deleted leaves a line pointing at nothing — and the
build fails at that layer, after everything above it has already run.

It has happened: `lifecycle.py` was added to Tianyi's COPY list, then moved to
`common/` (which is copied wholesale) and deleted from the driver directory. The
COPY line kept naming it, and the image stopped building with
`"/lifecycle.py": not found`.

The reverse is checked in test_common_lifecycle.py: a module that *is* imported
has to be in the list. This file checks the other direction.

Run: python3 -m pytest tests/test_dockerfile_copies.py -q
"""
from __future__ import annotations

import ast
import re
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]

DOCKERFILES = sorted(
    p for p in ROOT.glob('*/*/Dockerfile')
    if not any(part.startswith('.') for part in p.relative_to(ROOT).parts)
)


def _instructions(dockerfile: Path, runtime_only: bool):
    text = dockerfile.read_text(errors='ignore')
    lines = re.sub(r'\\\n\s*', ' ', text).splitlines()
    if not runtime_only:
        return lines
    # A runtime can inherit an earlier stage. A separate builder does not
    # ship its sources. Match the entire FROM, not Python heredoc imports.
    stages, current = {}, []
    for line in lines:
        stage = re.fullmatch(r'\s*FROM\s+(?:--platform=\S+\s+)?(\S+)(?:\s+AS\s+(\S+))?\s*', line, re.I)
        if stage:
            current = list(stages.get(stage[1].lower(), ()))
            if stage[2]:
                stages[stage[2].lower()] = current
        else:
            current.append(line)
    return current


def _copied_sources(dockerfile: Path, *, runtime_only=False):
    """The source operands of each COPY, minus flags and the destination."""
    out = []
    for line in _instructions(dockerfile, runtime_only):
        line = line.strip()
        if not line.upper().startswith('COPY '):
            continue
        # `--from=<stage>` copies out of another build stage, so its source is a
        # path inside that stage and says nothing about this directory.
        if '--from=' in line:
            continue
        parts = [p for p in line.split()[1:] if not p.startswith('--')]
        if len(parts) < 2:
            continue
        for src in parts[:-1]:          # last operand is the destination
            out.append((line, src))
    return out


# These pin the original paths and indirectly loaded adapters. Direct preview
# imports (including future drivers) are discovered separately below.
@pytest.mark.parametrize('bundle, location, modules', [
    ('agibot/A3', '/work/agibot/A3', ('loco_servo.py',)),
    ('agibot/AimDK_X2', '/work/agibot/AimDK_X2', ('x2_feedback.py',)),
    ('booster/k1', '/work', ('k1_feedback.py',)),
    ('deep_robotics/lynx_m20', '/work/deep_robotics/lynx_m20', ('loco_servo.py', 'domain_bridge.py')),
    ('engineai/t800', '/work', ('main.py', 'device.py')),
    ('limx/tron2', '/work', ('loco_servo.py', 'wf_odom.py')),
    ('pndbotics/adam', '/work', ('loco_feedback.py',)),
    ('rokae/helios', '/driver/rokae/helios', ('odometry.py',)),
    ('unitree/go1', '/work', ('controllers.py',)),
])
def test_navi_preview_modules_reach_the_runtime_image(bundle, location, modules):
    """Include dynamic imports and common/control even for selective COPYs."""
    context = ROOT / bundle
    copied = set()
    for line, source in _copied_sources(context / 'Dockerfile', runtime_only=True):
        target = line.split()[-1]
        if target.endswith('/') and not source.endswith('/'):
            target += Path(source).name
        copied.add((source.rstrip('/'), target.rstrip('/')))
    for filename in modules:
        assert (context / filename).is_file()
        assert (filename, f'{location}/{filename}') in copied
    common = '/driver/common' if location.startswith('/driver/') else '/work/common'
    assert (ROOT / 'common/control/navi_preview.py').is_file()
    assert ('common', common) in copied or ('common/control', common + '/control') in copied


@pytest.mark.parametrize('dockerfile', DOCKERFILES, ids=lambda p: str(p.relative_to(ROOT)))
def test_every_copied_path_exists(dockerfile):
    context = dockerfile.parent
    missing = []
    for line, src in _copied_sources(dockerfile):
        # Globs and build-ARG interpolation (`${REV}`) both resolve at build
        # time, so the literal string is not expected to exist on disk.
        if any(ch in src for ch in '*?[') or '${' in src or '$' in src:
            continue
        # A COPY source is relative to the build context. These images are built
        # from the driver directory, with common/ staged in beforehand.
        candidate = context / src
        if candidate.exists() or (ROOT / src).exists():
            continue
        missing.append((src, line[:90]))
    assert not missing, (
        f'{dockerfile.relative_to(ROOT)} copies paths that do not exist: '
        + '; '.join(f'{s!r} (in: {l}…)' for s, l in missing)
    )


def _copied_names(dockerfile: Path, *, runtime_only=False) -> set:
    """Every bare source name a COPY names, plus the directories it copies whole."""
    names, whole_dirs = set(), set()
    for _line, src in _copied_sources(dockerfile, runtime_only=runtime_only):
        if src in ('.', './', '*.py', './*.py'):
            names.update(path.name for path in dockerfile.parent.glob('*.py'))
            continue
        if any(ch in src for ch in '*?[') or '$' in src:
            continue
        if src.endswith('/'):
            whole_dirs.add(src.rstrip('/'))
        else:
            names.add(Path(src).name)
    return names | {d + '/' for d in whole_dirs}


def _is_test_module(stem: str) -> bool:
    return stem.startswith('test_') or stem.endswith('_test') or stem == 'conftest'


def _imports(source):
    for node in ast.walk(ast.parse(source.read_bytes(), filename=str(source))):
        if isinstance(node, ast.ImportFrom) and node.module:
            yield node.module
        elif isinstance(node, (ast.Import, ast.ImportFrom)):
            # Includes comma-separated imports and "from . import module".
            yield from (alias.name for alias in node.names)


def _preview_importers(context):
    for source in context.glob('*.py'):
        if _is_test_module(source.stem) or b'navi_preview' not in source.read_bytes():
            continue
        if 'common.control.navi_preview' in _imports(source):
            yield source.name


def test_preview_importers_ship_with_common(tmp_path):
    # An unshipped adapter cannot be found by walking shipped modules alone.
    source = tmp_path / 'adapter.py'
    source.write_text('from common.control.navi_preview import NaviPreview\n')
    (tmp_path / 'test_adapter.py').write_bytes(source.read_bytes())
    dockerfile = tmp_path / 'Dockerfile'
    dockerfile.write_text('FROM base AS build\nCOPY *.py /work/\nFROM base\n')
    assert _missing_runtime_modules(dockerfile) == [
        'adapter.py (Navi preview)', 'common/control/navi_preview.py (Navi preview)']
    with dockerfile.open('a') as stream:
        stream.write('COPY *.py /work/\nCOPY common/ /work/common/\n')
    assert _missing_runtime_modules(dockerfile) == []


def _sibling_imports(driver_dir: Path, shipped: set) -> dict:
    """`{module: [files that import it]}` for imports of sibling modules.

    A driver's entry point runs with its own directory on sys.path, so it
    imports its neighbours by bare name — `from servo import ...`. That reads
    identically to a third-party import, which is what makes the failure mode
    here so quiet.

    Dotted package imports count too. A bundle laid out as a package writes
    `from simulator.generic.suite import SuiteRunner`, whose first component is
    the package rather than the module — so matching only the first component
    silently sees `simulator`, finds no sibling by that name, and passes. That
    is exactly how `suite.py` shipped absent from a COPY list and took the
    container down on startup, with this test green.
    """
    modules = {p.stem for p in driver_dir.glob('*.py')}
    found: dict = {}
    for source in driver_dir.glob('*.py'):
        # An unshipped standalone script does not make its dependencies
        # runtime requirements. Check every shipped module, not just main.py.
        if source.name not in shipped or _is_test_module(source.stem):
            continue
        for dotted in _imports(source):
            # Bare name, or the last component of a dotted path — either can name
            # a sibling module in this directory.
            for name in {dotted.split('.')[0], dotted.rsplit('.', 1)[-1]}:
                if name in modules and name != source.stem:
                    found.setdefault(name, []).append(source.name)
    return found


def _entry_modules(dockerfile: Path) -> set:
    """Check Python startup scripts even when no other file imports them."""
    commands = '\n'.join(line for line in _instructions(dockerfile, True)
                         if re.match(r'^\s*(CMD|ENTRYPOINT)\s+', line, re.I))
    for script in set(re.findall(r'[\w.-]+\.sh\b', commands)):
        for path in (dockerfile.parent / script, dockerfile.parent / 'deploy' / script):
            if path.is_file():
                commands += '\n' + path.read_text(errors='ignore')
    names = set(re.findall(r'\b(\w+\.py)\b', commands))
    for module in re.findall(r"-m[\s\"',]+([\w.]+)", commands):
        names.add(module.rsplit('.', 1)[-1] + '.py')
    return names & {p.name for p in dockerfile.parent.glob('*.py')}


def _missing_runtime_modules(dockerfile: Path):
    copied = _copied_names(dockerfile, runtime_only=True)
    missing = [f'{name} (entry point)' for name in sorted(_entry_modules(dockerfile) - copied)]
    previews = set(_preview_importers(dockerfile.parent))
    missing.extend(f'{name} (Navi preview)' for name in sorted(previews - copied))
    if previews and not {'common/', 'common/control/'} & copied:
        missing.append('common/control/navi_preview.py (Navi preview)')
    for module, importers in sorted(_sibling_imports(dockerfile.parent, copied).items()):
        if f'{module}.py' not in copied:
            missing.append(f'{module}.py (imported by {", ".join(sorted(importers))})')
    return missing


@pytest.mark.parametrize('dockerfile', DOCKERFILES, ids=lambda p: str(p.relative_to(ROOT)))
def test_every_imported_sibling_is_copied(dockerfile):
    """A module the driver imports by bare name has to be in the COPY list.

    The other direction of test_every_copied_path_exists, and the more dangerous
    one: a COPY naming a file that does not exist fails the build loudly, while a
    file that exists but is never copied builds a perfectly good image that dies
    on startup with `ModuleNotFoundError`. That is how `servo.py` shipped — added
    to two drivers and registered in their bundles, absent from both Dockerfiles,
    and every test still passed.
    """
    missing = _missing_runtime_modules(dockerfile)
    assert not missing, (
        f'{dockerfile.relative_to(ROOT)} does not copy modules the driver '
        f'imports: ' + '; '.join(missing)
    )


@pytest.mark.parametrize('stage, files, command, missing', [
    ('clean', 'other.py', 'CMD python3 other.py', []),
    ('clean', 'main.py', 'CMD python3 main.py', ['worker.py (imported by main.py)']),
    ('clean', 'main.py worker.py', 'CMD python3 main.py', ['codec.py (imported by worker.py)']),
    ('clean', 'worker.py codec.py', 'CMD ["python3", "/work/main.py"]', ['main.py (entry point)']),
    ('clean', 'worker.py codec.py', 'ENTRYPOINT ["python3", "-m", "pkg.main"]', ['main.py (entry point)']),
    ('clean', 'worker.py codec.py start.sh', 'CMD bash /work/start.sh', ['main.py (entry point)']),
    ('parent', 'main.py worker.py', 'CMD python3 main.py', []),
])
def test_runtime_imports_and_entries(tmp_path, stage, files, command, missing):
    (tmp_path / 'main.py').write_text('from . import worker')
    (tmp_path / 'worker.py').write_text('from pkg.codec import encode')
    (tmp_path / 'codec.py').touch()
    (tmp_path / 'other.py').touch()
    (tmp_path / 'start.sh').write_text('exec python3 /work/main.py')
    dockerfile = tmp_path / 'Dockerfile'
    dockerfile.write_text('FROM clean AS parent\nCOPY codec.py /work/\n'
                          f'FROM {stage}\nCOPY {files} /work/\n{command}\n')
    assert _missing_runtime_modules(dockerfile) == missing


def _sibling_files_named(driver_dir: Path, shipped: set) -> dict:
    """`{file: [shipped files naming it]}` for sibling `.py` files named as strings.

    Not every neighbour is imported. `ext_devices.py` reaches `audio_sender.py`
    as `Path(__file__).parent / "audio_sender.py"` and copies it to another
    computer over SSH, which the import check above cannot see — so the Tianyi
    image shipped the deploy code without the file it deploys, and a new robot's
    remote mic never got a sender. Only shipped files count: a file that is not
    in the image cannot need anything at runtime.
    """
    siblings = {p.name for p in driver_dir.glob('*.py')}
    pattern = re.compile(r'''["']([A-Za-z_][A-Za-z0-9_]*\.py)["']''')
    found: dict = {}
    for source in driver_dir.glob('*.py'):
        if source.name not in shipped or _is_test_module(source.stem):
            continue
        for name in set(pattern.findall(source.read_text(errors='ignore'))):
            if name in siblings and name != source.name:
                found.setdefault(name, []).append(source.name)
    return found


@pytest.mark.parametrize('dockerfile', DOCKERFILES, ids=lambda p: str(p.relative_to(ROOT)))
def test_every_sibling_file_named_by_shipped_code_is_copied(dockerfile):
    copied = _copied_names(dockerfile)
    missing = [
        f'{name} (named in {", ".join(sorted(users))})'
        for name, users in sorted(_sibling_files_named(dockerfile.parent, copied).items())
        if name not in copied
    ]
    assert not missing, (
        f'{dockerfile.relative_to(ROOT)} does not copy files its code refers to by '
        f'name: ' + '; '.join(missing)
    )
