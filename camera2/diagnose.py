"""Read-only RealSense device and firmware diagnostic."""
from __future__ import annotations
import json
from camera2.realsense_d455f import RealSenseD455f


def main():
    devices = RealSenseD455f.enumerate_devices()
    print(json.dumps(devices, indent=2, ensure_ascii=False))
    if not devices:
        raise SystemExit("No RealSense device enumerated")
    d455f = [d for d in devices if RealSenseD455f._is_d455f(d)]
    if not d455f:
        raise SystemExit("No D455f identified from SDK device descriptors")
    print("D455f device detected. Check firmware against the SDK release notes before production use.")


if __name__ == "__main__":
    main()
