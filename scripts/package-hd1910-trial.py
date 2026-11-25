#!/usr/bin/env python3
"""Package ARM64 HD1910 bench-trial executables with a pinned ONNX Runtime wheel."""
import argparse
import hashlib
import io
import json
from pathlib import Path
import struct
import tarfile
import zipfile


def digest(data):
    return hashlib.sha256(data).hexdigest()


def arm64(data, name):
    if len(data) < 20 or data[:6] != b'\x7fELF\x02\x01' or struct.unpack('<H', data[18:20])[0] != 183:
        raise ValueError('not an ARM64 ELF: ' + name)


def package(source, binaries, wheel, expected, revision, output):
    source, binaries, wheel, output = map(Path, (source, binaries, wheel, output))
    if digest(wheel.read_bytes()) != expected or 'aarch64' not in wheel.name:
        raise ValueError('ONNX Runtime wheel hash / architecture mismatch')
    blobs = {f'bin/{name}': (binaries / relative).read_bytes() for name, relative in (
        ('robotd', 'robotd'), ('robotctl', 'robotctl'), ('policy-preflight', 'examples/policy-preflight'))}
    with zipfile.ZipFile(wheel) as archive:
        names = archive.namelist()
        library = [n for n in names if n.endswith('/libonnxruntime.so.1.23.2')]
        if len(library) != 1:
            raise ValueError('wheel must carry exactly ONNX Runtime 1.23.2 C API library')
        blobs['lib/libonnxruntime.so'] = archive.read(library[0])
        for name in names:
            if name.endswith('/libonnxruntime_providers_shared.so'):
                blobs['lib/libonnxruntime_providers_shared.so'] = archive.read(name)
            if name in ('onnxruntime/LICENSE', 'onnxruntime/ThirdPartyNotices.txt') or (
                '.dist-info/' in name and ('/licenses/' in name or name.endswith(('LICENSE', 'LICENSE.txt', 'ThirdPartyNotices.txt')))
            ):
                if not name.endswith('/'):
                    blobs['licenses/onnxruntime/' + Path(name).name] = archive.read(name)
    if not any(n.startswith('licenses/') for n in blobs):
        raise ValueError('runtime wheel license notices are required')
    for name, data in blobs.items():
        if name.startswith(('bin/', 'lib/')):
            arm64(data, name)
    # Covers Rust and Cargo inputs; runtime provenance does not pretend to be a signed release.
    inputs = {}
    for file in sorted(source.rglob('*')):
        rel = file.relative_to(source)
        if any(p in ('.git', '.codegraph', 'target', '__pycache__', 'dist', 'trial-policies') for p in rel.parts):
            continue
        if file.is_file() and (file.suffix == '.rs' or file.name in ('Cargo.toml', 'Cargo.lock')):
            inputs[rel.as_posix()] = digest(file.read_bytes())
    blobs['source-provenance.json'] = (json.dumps(inputs, sort_keys=True, indent=2) + '\n').encode()
    # Native independent delivery contract consumed by device-image, not a second build.
    for name, relative in [('systemd/robotd.service', 'robotd/systemd/robotd.service'),
                           ('config/robotd.toml', 'deploy/robotd.toml')]:
        blobs[name] = (source / relative).read_bytes().replace(b'\r\n', b'\n')
    manifest = {'schema': 'zelux.robotd-trial/v1', 'version': '0.15.0+hd1910.walk.v2.20261125.r3',
                'api_version': 42, 'signed_release': False, 'motion_validated': False,
                'source_base_revision': revision, 'source_inputs_sha256': digest(blobs['source-provenance.json']),
                'onnxruntime': {'version': '1.23.2', 'wheel': wheel.name, 'sha256': expected,
                                'origin': 'https://pypi.org/project/onnxruntime/1.23.2/'},
                'files': {name: {'sha256': digest(data), 'size': len(data)} for name, data in blobs.items()}}
    blobs['runtime-manifest.json'] = (json.dumps(manifest, indent=2) + '\n').encode()
    component = {'schema': 'zelux.robotd-component/v1', 'version': manifest['version'],
                 'source': 'zelux-robotd independent ARM64 candidate', 'source_revision': revision,
                 'api_version': 42, 'execution_profiles': ['native', 'hd1910-walk-v2'],
                 'motion_validated': False,
                 'files': {name: digest(data) for name, data in blobs.items()}}
    blobs['robotd-component.json'] = (json.dumps(component, sort_keys=True, indent=2) + '\n').encode()
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open('xb') as stream, tarfile.open(fileobj=stream, mode='w:gz') as archive:
        for name, data in blobs.items():
            info = tarfile.TarInfo(name)
            info.size, info.mtime = len(data), 0
            info.mode = 0o755 if name.startswith('bin/') else 0o644
            archive.addfile(info, io.BytesIO(data))
    with Path(str(output) + '.sha256').open('x', encoding='utf-8') as f:
        f.write(digest(output.read_bytes()) + '  ' + output.name + '\n')
    print(output)
    print('SHA256:', digest(output.read_bytes()))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--bin-dir', type=Path, required=True)
    parser.add_argument('--ort-wheel', type=Path, required=True)
    parser.add_argument('--ort-sha256', required=True, help='trusted PyPI wheel SHA256')
    parser.add_argument('--source-revision', required=True, help='base Git revision; dirty input hashes are recorded separately')
    parser.add_argument('--output', type=Path, required=True)
    a = parser.parse_args()
    package(a.source, a.bin_dir, a.ort_wheel, a.ort_sha256, a.source_revision, a.output)
