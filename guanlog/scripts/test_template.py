"""Install the archive into a new consumer and build both PROS firmware formats."""
import argparse
import os
from pathlib import Path
import shutil
import subprocess
import zipfile
import json

p = argparse.ArgumentParser(description=__doc__)
p.add_argument('destination', type=Path)
p.add_argument('archive', type=Path)
a = p.parse_args()
destination, archive = a.destination.resolve(), a.archive.resolve()
if destination.exists():
    p.error('destination must not exist')
with zipfile.ZipFile(archive) as z:
    manifest = json.loads(z.read('template.pros'))
    assert set(z.namelist()) == set(manifest['system_files']) | {'template.pros'}
pros = os.environ.get('PROS', 'pros')
subprocess.run([pros, 'conduct', 'new-project', str(destination), 'v5', '4.2.2', '--no-default-libs'], check=True)
assert (destination/'project.pros').is_file()
def run(*args):
    subprocess.run([pros, *args], cwd=destination, check=True)
run('conduct', 'fetch', str(archive))
run('conduct', 'apply', 'guanlog@'+manifest['version'])
shutil.copy2(destination/'share/guanlog/examples/pros_example.cpp', destination/'src/telemetry_example.cpp')
(destination/'src/main.cpp').write_text('''#include "guanlog/pros.hpp"
void initialize() { guanlog::Telemetry<2, 8> t; t.publish("test", 1); t.service(0); }
void disabled() {}
void competition_initialize() {}
void autonomous() {}
void opcontrol() {}
''')
for mode in ('0', '1'):
    run('make', 'all', 'USE_PACKAGE='+mode)
    names = ('monolith.bin',) if mode == '0' else ('cold.package.bin', 'hot.package.bin')
    for name in names:
        assert (destination/'bin'/name).is_file(), name
print('Conductor import and both PROS firmware formats passed; no upload performed')
