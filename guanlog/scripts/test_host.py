import os
from pathlib import Path
import subprocess
import tempfile
ROOT = Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory() as tmp:
    binary = str(Path(tmp) / 'buffer-test')
    subprocess.run([os.environ.get('CXX', 'c++'), '-std=c++17', '-Wall', '-Wextra', '-Werror',
                    '-fsanitize=address,undefined', '-I'+str(ROOT/'include'),
                    str(ROOT/'tests/buffer.cpp'), '-o', binary], check=True)
    subprocess.run([binary], check=True)
