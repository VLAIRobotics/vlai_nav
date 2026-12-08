#!/usr/bin/env python3
"""Source-only checks. No ROS, compiler, sensor, network or CAN process is started."""
import argparse
import ast
import hashlib
import os
from pathlib import Path
import re
import subprocess
from urllib.parse import unquote
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[3]
WORKSPACE = ROOT / "publish/modules"
SKIP = {'.git', 'build', 'install', 'log', 'logs', '.cache', '__pycache__', '.pytest_cache', '.venv'}
DATA_SUFFIXES = {'.pcd', '.bin', '.bag', '.db3', '.mcap', '.npz', '.pgm'}


def candidates():
    if (ROOT / '.git').is_dir():
        result = subprocess.run(['git', '-C', str(ROOT), 'ls-files', '--cached', '--others',
                                 '--exclude-standard', '-z'], check=True, capture_output=True)
        return sorted({ROOT / name for name in result.stdout.decode().split('\0') if name})
    files = []
    for directory, dirs, names in os.walk(ROOT):
        dirs[:] = [name for name in dirs if name not in SKIP]
        for name in names:
            p = Path(directory) / name
            rel = p.relative_to(ROOT)
            if str(rel) == 'publish/modules/config/robot_hardware.yaml' or p.suffix in DATA_SUFFIXES:
                continue
            if str(rel).startswith('publish/modules/PCD/') and rel != Path('publish/modules/PCD/README.md'):
                continue
            if str(rel).startswith(('publish/modules/src/FAST_LIO_ROS2/Log/', 'publish/modules/src/FAST_LIO_ROS2/PCD/')) and name != '.gitkeep':
                continue
            files.append(p)
    return sorted(files)


def digest(p):
    h = hashlib.sha256()
    with p.open('rb') as f:
        for data in iter(lambda: f.read(1024 * 1024), b''):
            h.update(data)
    return h.hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check-release', action='store_true', help='Also verify the source release manifest')
    args = parser.parse_args()
    errors = []
    files = candidates()
    for p in files:
        rel = p.relative_to(ROOT)
        if not p.is_file() or p.is_symlink():
            errors.append(f'Unexpected missing file/symlink: {rel}')
            continue
        if any(part in SKIP for part in rel.parts) or p.suffix in DATA_SUFFIXES or str(rel) == 'publish/modules/config/robot_hardware.yaml':
            errors.append(f'Generated/site/private file in source set: {rel}')
        if p.stat().st_size > 10 * 1024 * 1024:
            errors.append(f'Over this source repo\'s 10 MiB per-file policy: {rel}')
        try:
            if p.suffix == '.py':
                ast.parse(p.read_text(), str(rel))
            elif p.suffix == '.xml':
                ET.parse(p)
            elif p.suffix == '.sh':
                result = subprocess.run(['bash', '-n', str(p)], capture_output=True, text=True)
                if result.returncode:
                    errors.append(result.stderr)
        except (SyntaxError, ET.ParseError) as exc:
            errors.append(f'{rel}: {exc}')
    visible = set(files)
    for p in (WORKSPACE / 'src').rglob('*'):
        if p.is_file() and (p.suffix in ('.cpp', '.hpp', '.h', '.cmake', '.in') or p.name in ('CMakeLists.txt', 'package.xml')):
            if p not in visible:
                errors.append(f'Build source hidden from the source/Git set: {p.relative_to(ROOT)}')
    packages = list((WORKSPACE / 'src').rglob('package.xml'))
    names = {ET.parse(p).getroot().findtext('name') for p in packages}
    expected = {'bbs3d_ros2', 'bringup', 'fast_lio', 'fastdem', 'fastdem_ros2', 'livox_ros_driver2',
                'nav2_terrain_layer', 'nav2_theta_star_planner', 'patchworkpp', 'small_gicp',
                'small_gicp_relocalization', 'teb_local_planner', 'teb_msgs'}
    if len(packages) != 13 or names != expected:
        errors.append(f'Unexpected runtime package set: {sorted(names)}')
    docs = [ROOT / 'README.md', ROOT / 'CHANGELOG.md', ROOT / 'LICENSE.md', ROOT / 'THIRD_PARTY.md',
            WORKSPACE / 'README.md', WORKSPACE / 'PCD/README.md',
            *sorted((ROOT / 'docs/用户使用文档').glob('*.md'))]
    links = blocks = 0
    for doc in docs:
        if not doc.exists():
            errors.append(f'Missing documentation: {doc.name}')
            continue
        content = doc.read_text()
        for _, dest in re.findall(r'\[([^\]]+)\]\(([^)]+)\)', content):
            if '://' in dest or dest.startswith('mailto:'):
                continue
            links += 1
            path, sep, anchor = unquote(dest).partition('#')
            target = (doc.parent / path).resolve() if path else doc
            if not target.is_file():
                errors.append(f'{doc.name}: missing link {dest}')
            elif sep:
                anchors = [re.sub(r'[^\w\- ]', '', x.lower()).replace(' ', '-')
                           for x in re.findall(r'^#{1,6}\s+(.+)$', target.read_text(), re.M)]
                if anchor not in anchors:
                    errors.append(f'{doc.name}: missing anchor {dest}')
        for block in re.findall(r'```bash\n(.*?)```', content, re.S):
            blocks += 1
            result = subprocess.run(['bash', '-n'], input=block, text=True, capture_output=True)
            if result.returncode:
                errors.append(f'{doc.name}: {result.stderr}')
    if args.check_release:
        seen = set()
        for line in (ROOT / 'RELEASE.sha256').read_text().splitlines():
            sha, name = line.split('  ', 1)
            p = ROOT / name
            if Path(name).is_absolute() or '..' in Path(name).parts or name in seen or name == 'RELEASE.sha256':
                errors.append(f'Invalid manifest entry: {name}')
                continue
            seen.add(name)
            if not p.is_file() or p.is_symlink() or digest(p) != sha:
                errors.append(f'Release mismatch: {name}')
        expected_files = {str(p.relative_to(ROOT)) for p in files if p.name != 'RELEASE.sha256'}
        if seen != expected_files:
            errors.append(f'Release coverage differs: {sorted(seen ^ expected_files)}')
    if errors:
        raise SystemExit('\n'.join(errors))
    print(f'PASS {len(files)} source files; 13 packages; {links} links; {blocks} shell blocks')
    print('No ROS build or hardware test executed. Per-component license review remains separate.')


if __name__ == '__main__':
    main()
