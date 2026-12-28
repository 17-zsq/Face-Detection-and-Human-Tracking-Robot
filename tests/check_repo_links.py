"""
Automated Markdown Link & Image Integrity Verifier.
Scans README.md, AI_USAGE_LOG.md, PROJECT_PLAN.md, and docs/*.md to verify
every local relative link and image resolves to a non-empty file on disk.
"""

import os
import re
import sys

PROJ_ROOT = r"D:\MathWorks比赛"
MD_FILES = [
    "README.md",
    "AI_USAGE_LOG.md",
    "PROJECT_PLAN.md",
    os.path.join("docs", "architecture.md"),
    os.path.join("docs", "DEMO_VIDEO_SCRIPT.md"),
    os.path.join("docs", "SUBMISSION_CHECKLIST.md"),
    os.path.join("docs", "SAFETY_AND_ENERGY_FORMAL_ANALYSIS.md"),
]

LINK_RE = re.compile(r"!?\[[^\]]*\]\(([^)]+)\)")


def main():
    checked = 0
    broken = []
    for rel_md in MD_FILES:
        md_path = os.path.join(PROJ_ROOT, rel_md)
        if not os.path.exists(md_path):
            broken.append((rel_md, "<FILE MISSING>"))
            continue
        base_dir = os.path.dirname(md_path)
        text = open(md_path, "r", encoding="utf-8").read()
        for m in LINK_RE.finditer(text):
            target = m.group(1).strip()
            if target.startswith(("http://", "https://", "mailto:", "#")):
                continue
            target_clean = target.split("#")[0].strip()
            if not target_clean:
                continue
            full_target = os.path.normpath(os.path.join(base_dir, target_clean))
            checked += 1
            if not os.path.exists(full_target):
                broken.append((rel_md, f"{target} -> MISSING ({full_target})"))
            elif os.path.isfile(full_target) and os.path.getsize(full_target) == 0:
                broken.append((rel_md, f"{target} -> EMPTY 0 BYTES"))

    print(f"=== Markdown Link & Image Audit: Checked {checked} local targets across {len(MD_FILES)} docs ===")
    if broken:
        for src, msg in broken:
            print(f"[BROKEN] {src}: {msg}")
        sys.exit(1)
    print("[PASS] 100% of local links and embedded images exist and are non-empty!")


if __name__ == "__main__":
    main()
