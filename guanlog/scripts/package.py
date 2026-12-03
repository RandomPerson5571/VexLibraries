"""Build a deterministic, header-only PROS Conductor template."""
import hashlib
import json
from pathlib import Path
import re
import zipfile

ROOT = Path(__file__).resolve().parents[1]


def build():
    version = (ROOT / 'VERSION').read_text().strip()
    if not re.fullmatch(r'\d+\.\d+\.\d+', version):
        raise ValueError('Invalid VERSION')
    payload = {}
    for path in sorted((ROOT / 'include/guanlog').glob('*.hpp')):
        payload[path.relative_to(ROOT).as_posix()] = path.read_bytes()
    for name in ('README.md', 'LICENSE', 'VERSION', 'examples/pros_example.cpp',
                 'tools/bridge.py', 'tools/requirements.txt'):
        payload['share/guanlog/' + name] = (ROOT / name).read_bytes()
    manifest = {'name': 'guanlog', 'version': version, 'target': 'v5',
                'supported_kernels': '^4.2.1', 'system_files': sorted(payload),
                'user_files': [], 'metadata': {'description': 'Bounded PROS telemetry with Foxglove bridge'}}
    payload['template.pros'] = (json.dumps(manifest, indent=2) + '\n').encode()
    dist = ROOT / 'dist'
    dist.mkdir(exist_ok=True)
    archive = dist / f'guanlog@{version}.zip'
    with zipfile.ZipFile(archive, 'w') as z:
        for name, data in sorted(payload.items()):
            info = zipfile.ZipInfo(name, (2026, 1, 1, 0, 0, 0))
            info.create_system = 3
            info.external_attr = 0o100644 << 16
            info.compress_type = zipfile.ZIP_DEFLATED
            z.writestr(info, data)
    (dist / 'SHA256SUMS').write_text(hashlib.sha256(archive.read_bytes()).hexdigest() + '  ' + archive.name + '\n')
    return archive


if __name__ == '__main__':
    print(build())
