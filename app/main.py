"""main.py -- 启动入口：python -m nxai.app.main"""

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from nxai.app.window import run

if __name__ == "__main__":
    sys.exit(run(sys.argv))
