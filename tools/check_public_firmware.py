"""Reject manufacturing images before packaging a public SP140 release."""

import sys
from pathlib import Path

FACTORY_MARKERS = (
    b"openppg-factory",
    b"run_qc",
    b"FACTORY QC START",
    b"SQUEEZE FULL",
    b"E5C0C0DE-0007-4A5C-9B21-7E5C0F1A2B30",
)


if __name__ == "__main__":
    image = Path(sys.argv[1]).read_bytes()
    if not image.startswith(b"\xe9") or b"OPPGFWV1" not in image:
        sys.exit("Expected an OpenPPG ESP application image")
    found = [marker.decode() for marker in FACTORY_MARKERS if marker in image]
    if found:
        sys.exit("Factory QC found in public firmware: " + ", ".join(found))
    print("Public firmware contains no factory QC markers")
