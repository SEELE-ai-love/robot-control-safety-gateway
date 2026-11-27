#!/usr/bin/env python3
"""Repository integrity & anti-fabrication checker invoked by `make check`."""

import csv
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
BANNED_WORDS = ["实飞", "视觉定位", "自研协议栈", "超越"]


def main():
    errors = []

    # 1. Required files & ADRs
    required = [
        "README.md",
        "LICENSE",
        "THIRD_PARTY.md",
        "Makefile",
        "gateway/include/gateway/gateway_fsm_core.hpp",
        "gateway/src/gateway_cmd_whitelist.cpp",
        "gateway/test/test_gateway_fsm.cpp",
        "tools/analyze.py",
        "results/summary.csv",
        "docs/state_machine.md",
        "docs/rules.md",
        "docs/fault_table.md",
        "docs/test_report.md",
        "docs/tables/summary.md",
        "docs/tables/shadow_isolation.md",
        "docs/adr/0001-heartbeat-setpoint-separation.md",
        "docs/adr/0002-three-tier-modes.md",
        "docs/adr/0003-manual-takeover-latch.md",
        "docs/adr/0004-no-auto-resume-after-recovery.md",
        "docs/adr/0005-default-deny-command-whitelist.md",
        "videos/README.md",
    ]
    for rel in required:
        p = ROOT / rel
        if not p.exists() or p.stat().st_size == 0:
            errors.append(f"Missing or empty required file: {rel}")

    # 2. Verify every row in results/summary.csv references an existing file under results/
    csv_path = ROOT / "results/summary.csv"
    row_count = 0
    if csv_path.exists():
        with csv_path.open(encoding="utf-8") as f:
            for idx, r in enumerate(csv.DictReader(f), 1):
                row_count += 1
                src = r.get("source_file", "")
                if not src.startswith("results/") or not (ROOT / src).exists():
                    errors.append(f"summary.csv row {idx}: missing source_file '{src}'")
        if row_count == 0:
            errors.append("results/summary.csv has 0 data rows")

    # 3. Check README banned words & verify all embedded figures exist
    readme_path = ROOT / "README.md"
    if readme_path.exists():
        txt = readme_path.read_text(encoding="utf-8")
        for w in BANNED_WORDS:
            if w in txt:
                errors.append(f"README.md contains banned word: '{w}'")
        for m in re.finditer(r"!\[[^\]]*\]\(([^)]+)\)", txt):
            img = m.group(1)
            if not img.startswith("http") and not (ROOT / img).exists():
                errors.append(f"README.md references missing image: '{img}'")

    # 4. Check mission_follow architectural boundary (0 /fmu/in/* publishers)
    mf_cpp = ROOT / "mission_follow/src/mission_follow_node.cpp"
    if mf_cpp.exists():
        mf_txt = mf_cpp.read_text(encoding="utf-8")
        for m in re.finditer(r'create_publisher[^(]*\([^;]*?"([^"]+)"', mf_txt):
            topic = m.group(1)
            if topic.startswith("/fmu/in/"):
                errors.append(f"mission_follow_node.cpp violates boundary by publishing {topic}")

    if errors:
        print("[CHECK FAILED]")
        for e in errors:
            print(f"  - {e}")
        sys.exit(1)

    print(f"[CHECK PASSED] {len(required)} required files present, {row_count} summary.csv rows verified against results/, 0 banned words in README.md.")


if __name__ == "__main__":
    main()
