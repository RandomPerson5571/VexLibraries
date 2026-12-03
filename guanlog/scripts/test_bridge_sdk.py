"""Exercise the real Foxglove SDK and read back timestamps and payloads from MCAP."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
from mcap.reader import make_reader
ROOT = Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory() as tmp:
    recording = Path(tmp)/'input.gt1'
    output = Path(tmp)/'output.mcap'
    recording.write_text('noise\nGT1,4294967294,0,drive.rpm,12.5\nGT1,1,1,drive.rpm,13.5\n')
    subprocess.run([sys.executable, str(ROOT/'tools/bridge.py'), '--input', str(recording),
                    '--no-server', '--mcap', str(output)], check=True)
    with output.open('rb') as f:
        messages = list(make_reader(f).iter_messages())
    assert len(messages) == 2
    assert messages[1][2].log_time - messages[0][2].log_time == 3_000_000
    assert messages[0][1].topic == '/guanlog/drive.rpm'
    assert json.loads(messages[1][2].data)['value'] == 13.5
    # Refuse overwrite and retain the original recording.
    original = output.read_bytes()
    result = subprocess.run([sys.executable, str(ROOT/'tools/bridge.py'), '--input', str(recording),
                             '--no-server', '--mcap', str(output)], capture_output=True)
    assert result.returncode != 0 and output.read_bytes() == original
print('Foxglove SDK / MCAP integration passed')
