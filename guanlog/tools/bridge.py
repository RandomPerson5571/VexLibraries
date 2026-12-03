"""Bridge PROS terminal stdin (or an SD recording) to Foxglove and MCAP."""
import argparse
from contextlib import ExitStack
import math
import re
import sys
import time

PATTERN = re.compile(r"GT1,(\d{1,10}),(\d{1,10}),([A-Za-z0-9_.-]{1,47}),([^,\s]+)\s*$")


def parse(line):
    match = PATTERN.fullmatch(line)
    if not match:
        return None
    stamp, sequence, name, raw = match.groups()
    try:
        value = float(raw)
    except ValueError:
        return None
    stamp, sequence = int(stamp), int(sequence)
    if not math.isfinite(value) or max(stamp, sequence) > 0xffffffff:
        return None
    return name, {"robot_time_ms": stamp, "sequence": sequence, "value": value}


def records(stream):
    # Bounded line reads: discard oversized/corrupt records, never parse a tail.
    while True:
        line = stream.readline(257)
        if not line:
            return
        if len(line) > 256:
            while line and not line.endswith('\n'):
                line = stream.readline(257)
            continue
        record = parse(line)
        if record is not None:
            yield record


class Timeline:
    """Per-channel robot timestamps: snapshots can arrive out of time order."""
    def __init__(self, epoch=None):
        self.epoch = time.time_ns() if epoch is None else epoch
        self.first = None
        self.latest = 0

    def stamp(self, raw):
        if self.first is None:
            self.first = raw
        # Unwrap relative to the latest observed timestamp, allowing old samples
        # from other channels. A new robot boot must use a new bridge session.
        base = self.latest & ~0xffffffff
        relative = (raw - self.first) & 0xffffffff
        candidates = (base + relative, base + relative - (1 << 32), base + relative + (1 << 32))
        elapsed = min(candidates, key=lambda x: abs(x - self.latest))
        self.latest = max(self.latest, elapsed)
        return self.epoch + elapsed * 1_000_000


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', help='SD .gt1 recording; default: PROS terminal stdin')
    parser.add_argument('--mcap', help='Write an MCAP file (will not overwrite)')
    parser.add_argument('--no-server', action='store_true', help='Offline conversion only')
    parser.add_argument('--port', type=int, default=8765)
    args = parser.parse_args()
    if args.no_server and not args.mcap:
        parser.error('--no-server requires --mcap')
    import foxglove
    schema = {"type": "object", "properties": {
        "robot_time_ms": {"type": "integer"},
        "sequence": {"type": "integer"}, "value": {"type": "number"}}}
    channels = {}
    timeline = Timeline()
    count = 0
    with ExitStack() as stack:
        source = stack.enter_context(open(args.input, encoding='ascii', errors='replace')) if args.input else sys.stdin
        if not args.no_server:
            server = foxglove.start_server(host='127.0.0.1', port=args.port)
            stack.callback(server.stop)
            print(f'Foxglove: ws://localhost:{args.port}', file=sys.stderr)
        if args.mcap:
            stack.enter_context(foxglove.open_mcap(args.mcap))
        try:
            for name, sample in records(source):
                if name not in channels:
                    if len(channels) >= 128:
                        raise ValueError('More than 128 channels; check the input source')
                    channels[name] = foxglove.Channel('/guanlog/' + name, schema=schema)
                channels[name].log(sample, log_time=timeline.stamp(sample['robot_time_ms']))
                count += 1
        except KeyboardInterrupt:
            pass
    print(f'Forwarded {count} samples', file=sys.stderr)
    if count == 0:
        raise SystemExit('No GT1 telemetry received; check the PROS terminal connection')


if __name__ == '__main__':
    main()
