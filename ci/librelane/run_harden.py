#!/usr/bin/env python3
"""Run LibreLane Classic flow with chip-conductor's custom PDN/MacroStripes plugin."""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import librelane_plugin_chip  # noqa: F401,E402  (registers Chip.MacroStripes & Chip.CheckStripes + patches)
from librelane.__main__ import cli  # noqa: E402


def main() -> int:
    pdk_root = os.environ.get("PDK_ROOT", os.path.expanduser("~/.ciel"))
    run_tag = os.environ.get("RUN_TAG", "ci")
    cfg = os.path.join(HERE, "config.json")
    args = [
        "--pdk-root",
        pdk_root,
        "--pdk",
        "ihp-sg13cmos5l",
        "--run-tag",
        run_tag,
        cfg,
    ]
    res = cli.main(args=args, standalone_mode=False)
    return 0 if res is None else int(res)


if __name__ == "__main__":
    raise SystemExit(main())
