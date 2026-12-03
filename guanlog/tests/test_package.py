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
            self.assertIn('include/guanlog/pros.hpp', manifest['system_files'])
            self.assertIn('share/guanlog/tools/bridge.py', manifest['system_files'])
