import importlib.util
import io
from pathlib import Path
import unittest

spec = importlib.util.spec_from_file_location('bridge', Path(__file__).resolve().parents[1] / 'tools/bridge.py')
bridge = importlib.util.module_from_spec(spec)
spec.loader.exec_module(bridge)

class BridgeTests(unittest.TestCase):
    def test_corruption(self):
        for line in ('hello\n', 'GT1,1,2,x,nan\n', 'GT1,1,2,x,inf\n',
                     'GT1,4294967296,2,x,1\n', 'GT1,1,2,x,1,extra\n'):
            self.assertIsNone(bridge.parse(line))
        self.assertEqual(bridge.parse('GT1,1,2,pose.x,1.5\r\n')[1]['value'], 1.5)

    def test_bounded_records(self):
        stream = io.StringIO('x' * 300 + 'GT1,1,2,x,99\nGT1,2,3,x,4\n')
        self.assertEqual([r[1]['value'] for r in bridge.records(stream)], [4])

    def test_wrap_and_out_of_order_channels(self):
        t = bridge.Timeline(epoch=10**18)
        first = t.stamp(0xfffffffe)
        self.assertEqual(t.stamp(1) - first, 3_000_000)
        self.assertEqual(t.stamp(0xffffffff) - first, 1_000_000)
        self.assertEqual(t.stamp(2) - first, 4_000_000)

if __name__ == '__main__':
    unittest.main()
