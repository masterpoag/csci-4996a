"""
The real file is code/vision/vision_config.py. This stub keeps `from vision_config import ...`
working for basic.py
"""
import sys
from pathlib import Path

_CODE_DIR = str(Path(__file__).resolve().parents[1])
if _CODE_DIR not in sys.path:
    sys.path.insert(0, _CODE_DIR)

from vision.vision_config import *

if __name__ == "__main__":
    main()
