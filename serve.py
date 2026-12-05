"""nxai MCP 启动器：不依赖 cwd，直接给 MCP 客户端当 command 用。

用法（MCP 配置）:
    command: <python.exe>
    args: ["D:/deepsekk AIgzq1/nxai/serve.py"]
"""

import os
import sys

_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _ROOT not in sys.path:
    sys.path.insert(0, _ROOT)

from nxai.mcp_server import main  # noqa: E402

if __name__ == "__main__":
    main()
