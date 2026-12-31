# SPDX-License-Identifier: AGPL-3.0-or-later
"""Load OpenCV for Python tools without requiring any scanner calibration."""
import importlib.util
from pathlib import Path

_opencv_path = Path(__file__).with_name("opencv.local.txt")
if importlib.util.find_spec("cv2") is None and _opencv_path.is_file():
    # Reuse existing OpenCV without mixing the two environments' other libraries.
    import sys
    cv_path=Path(_opencv_path.read_text(encoding="utf-8-sig").strip())
    if not cv_path.is_absolute():
        raise ValueError("opencv.local.txt needs an absolute path to a trusted site-packages directory")
    spec=importlib.util.spec_from_file_location("cv2",cv_path/"cv2/__init__.py")
    mod=importlib.util.module_from_spec(spec)
    sys.modules['cv2']=mod
    spec.loader.exec_module(mod)
import cv2
cv2.setNumThreads(2)
