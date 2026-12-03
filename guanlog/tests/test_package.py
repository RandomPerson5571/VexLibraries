import importlib.util
import json
from pathlib import Path
import unittest
import zipfile

spec = importlib.util.spec_from_file_location('package', Path(__file__).resolve().parents[1] / 'scripts/package.py')
package = importlib.util.module_from_spec(spec)
spec.loader.exec_module(package)

class PackageTests(unittest.TestCase):
    def test_reproducible_and_complete(self):
        archive = package.build()
        original = archive.read_bytes()
        self.assertEqual(original, package.build().read_bytes())
        with zipfile.ZipFile(archive) as z:
            manifest = json.loads(z.read('template.pros'))
            self.assertEqual(set(z.namelist()), set(manifest['system_files']) | {'template.pros'})
            self.assertEqual(manifest['user_files'], [])
            for name in z.namelist():
                self.assertNotIn('..', Path(name).parts)
                self.assertFalse(name.startswith('/'))
            self.assertEqual(set(manifest['system_files']), {
                'include/guanlog/pros.hpp',
                'include/guanlog/telemetry.hpp',
                'share/guanlog/LICENSE',
                'share/guanlog/README.md',
                'share/guanlog/VERSION',
                'share/guanlog/examples/pros_example.cpp',
            })
