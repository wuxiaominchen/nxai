"""nxai Studio —— AI 原生 CAD（OCCT 内核 + PySide6 + three.js 视口）。

三个入口共用同一份 doc + engine：
  - 界面（nxai/app/window.py）
  - 本地 HTTP 控制面（nxai/app/api_server.py，GET /api/spec 等）
  - MCP stdio 服务器（nxai/mcp_server.py，cad.* 工具）
"""

__version__ = "0.4.0"
