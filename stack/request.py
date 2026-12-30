#!/usr/bin/env python3
"""Hand one task to the pick-and-place server: drop its JSON in the server's queue folder.

Brio calls this once per test with one argument, JSON {"robot", "instruction", "job", "start"}.
It returns as soon as the task is queued, not when it is done.
"""
import json
import os
import sys
import time

QUEUE = os.environ.get("PICK_PLACE_QUEUE", "/tmp/pick_place_queue")


def main() -> int:
    raw = sys.argv[-1] if len(sys.argv) > 1 else "{}"
    try:
        json.loads(raw)
    except ValueError as error:
        print(f"request.py: not JSON ({error}): {raw!r}", file=sys.stderr)
        return 2
    os.makedirs(QUEUE, exist_ok=True)
    name = f"{time.time():.6f}.json"
    tmp = os.path.join(QUEUE, "." + name)
    with open(tmp, "w") as f:
        f.write(raw)
    os.rename(tmp, os.path.join(QUEUE, name))
    print(f"request.py: queued {name}: {raw}", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
