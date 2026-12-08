#!/usr/bin/env python3
"""Verify and package only the files named by RELEASE.sha256, plus the manifest."""
import argparse
import hashlib
from pathlib import Path
import tarfile

ROOT = Path(__file__).resolve().parents[3]


def digest(path):
    result = hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b''):
            result.update(chunk)
    return result.hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, help='New archive outside the workspace')
    args = parser.parse_args()
    version = (ROOT / 'VERSION.txt').read_text().strip()
    output = (args.output or ROOT.parent / f'vlai_nav-{version}-source.tar.gz').resolve()
    if output.is_relative_to(ROOT) or output.exists():
        parser.error('output must be a new file outside the workspace')
    files = []
    for line in (ROOT / 'RELEASE.sha256').read_text().splitlines():
        checksum, name = line.split('  ', 1)
        path = ROOT / name
        if (Path(name).is_absolute() or '..' in Path(name).parts or name in files
                or path.is_symlink() or not path.is_file() or not path.resolve().is_relative_to(ROOT)):
            raise SystemExit(f'Invalid manifest entry: {name}')
        if digest(path) != checksum:
            raise SystemExit(f'Checksum mismatch: {name}')
        files.append(name)
    if not files or 'RELEASE.sha256' in files:
        raise SystemExit('Manifest must be nonempty and must not include itself')
    output.parent.mkdir(parents=True, exist_ok=True)
    partial = output.with_name(output.name + '.partial')
    if partial.exists():
        raise SystemExit(f'Remove or inspect unfinished archive first: {partial}')
    try:
        with tarfile.open(partial, 'x:gz', compresslevel=6) as archive:
            for name in [*files, 'RELEASE.sha256']:
                archive.add(ROOT / name, arcname=name, recursive=False)
        partial.rename(output)
    except BaseException:
        partial.unlink(missing_ok=True)
        raise
    checksum_file = output.with_name(output.name + '.sha256')
    checksum_file.write_text(f'{digest(output)}  {output.name}\n')
    print(f'Packaged {len(files) + 1} files: {output}')
    print(f'Archive checksum: {checksum_file}')


if __name__ == '__main__':
    main()
