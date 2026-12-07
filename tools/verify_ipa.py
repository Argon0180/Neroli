"""Inspect an unsigned iOS IPA without extracting or executing it (Python standard library)."""
import argparse
import hashlib
import json
import plistlib
import re
import struct
import zipfile
from pathlib import Path, PurePosixPath


def inspect(path):
    errors = []
    with zipfile.ZipFile(path) as archive:
        names = archive.namelist()
        if len(names) != len(set(names)):
            errors.append("Duplicate ZIP paths")
        for name in names:
            parts = PurePosixPath(name).parts
            if name.startswith("/") or ".." in parts or "\\" in name:
                errors.append(f"Unsafe ZIP path: {name}")
        bad = archive.testzip()
        if bad:
            errors.append(f"ZIP CRC failure: {bad}")
        roots = sorted({n.split('/')[1] for n in names
                        if n.startswith('Payload/') and len(n.split('/')) > 2
                        and n.split('/')[1].endswith('.app')})
        if len(roots) != 1:
            raise ValueError(f"Expected one top-level app, found {roots}")
        root = 'Payload/' + roots[0] + '/'
        info = plistlib.loads(archive.read(root + 'Info.plist'))
        executable = info.get('CFBundleExecutable', '')
        if '/' in executable or not executable:
            raise ValueError('Invalid CFBundleExecutable')
        binary = archive.read(root + executable)
        if len(binary) < 32 or binary[:4] != bytes.fromhex('cffaedfe'):
            errors.append('Expected a 64-bit little-endian Mach-O executable')
            cpu_type = None
        else:
            cpu_type = struct.unpack_from('<I', binary, 4)[0]
            if cpu_type != 0x0100000C:
                errors.append('Main executable is not arm64')
        for key in ('CFBundleShortVersionString', 'CFBundleVersion'):
            if not re.fullmatch(r'\d+(?:\.\d+){0,2}', str(info.get(key, ''))):
                errors.append(f'{key} must be numeric: {info.get(key)}')
        licenses = [n for n in names if n.startswith(root) and n.endswith('/Licenses.txt')]
        if not licenses or any(len(archive.read(n)) < 100 for n in licenses):
            errors.append('Missing or empty bundled license notice')
        # This extension/name scan is only a packaging check, not a provenance audit.
        suspicious = [n for n in names if PurePosixPath(n).suffix.lower() in
                      {'.3ds', '.cci', '.cxi', '.cia', '.3dsx', '.bcia', '.bcci', '.bcxi'}
                      or PurePosixPath(n).name.lower() in {'aes_keys.txt', 'boot9.bin', 'boot11.bin'}]
        if suspicious:
            errors.append('Unexpected game/key/system data filenames in IPA')
        return {
            'file': str(path.resolve()), 'size_bytes': path.stat().st_size,
            'sha256': hashlib.sha256(path.read_bytes()).hexdigest(),
            'bundle_id': info.get('CFBundleIdentifier'),
            'version': info.get('CFBundleShortVersionString'),
            'build_version': info.get('CFBundleVersion'),
            'minimum_ios': info.get('MinimumOSVersion'),
            'device_family': info.get('UIDeviceFamily'),
            'mach_o_cpu_type': cpu_type, 'license_files': licenses,
            'extensions': [n for n in names if n.endswith('.appex/Info.plist')],
            'unexpected_data_filenames': suspicious, 'errors': errors,
            'scope': 'Static packaging checks only; signing, launch, offline use and game compatibility NOT tested.'
        }


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('ipa', type=Path)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    report = inspect(args.ipa)
    text = json.dumps(report, ensure_ascii=False, indent=2) + '\n'
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(text, encoding='utf-8')
    print(text)
    raise SystemExit(bool(report['errors']))
