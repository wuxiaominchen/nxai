"""viewport.py -- QWebEngineView 里跑 three.js，Python 侧只做两件事：

1. 下发模型：page.runJavaScript("NXAI.loadModel({...})")
2. 接收事件：重载 javaScriptConsoleMessage，认 'NXAI_EVT:' 前缀

不用 QWebChannel：少一个 js 文件、少一条要调试的通道。
"""

import json
import os
from pathlib import Path

from PySide6.QtCore import QUrl, Signal
from PySide6.QtWebEngineCore import QWebEnginePage, QWebEngineSettings
from PySide6.QtWebEngineWidgets import QWebEngineView
from PySide6.QtWidgets import QVBoxLayout, QWidget

WEB_DIR = Path(__file__).resolve().parent / "web"


class _Page(QWebEnginePage):
    def __init__(self, on_console, parent=None):
        super().__init__(parent)
        self._on_console = on_console

    def javaScriptConsoleMessage(self, level, message, line, source):
        try:
            self._on_console(str(message), int(line), str(source))
        except Exception:
            pass


class Viewport(QWidget):
    ready = Signal()
    picked = Signal(dict)
    console = Signal(str)

    def __init__(self, parent=None):
        super().__init__(parent)
        self._ready = False
        self._pending = []

        lay = QVBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        self.view = QWebEngineView(self)
        lay.addWidget(self.view)

        self._page = _Page(self._on_console, self)
        self.view.setPage(self._page)

        s = self.view.settings()
        s.setAttribute(QWebEngineSettings.LocalContentCanAccessFileUrls, True)
        s.setAttribute(QWebEngineSettings.LocalContentCanAccessRemoteUrls, True)
        s.setAttribute(QWebEngineSettings.WebGLEnabled, True)
        s.setAttribute(QWebEngineSettings.Accelerated2dCanvasEnabled, True)
        s.setAttribute(QWebEngineSettings.JavascriptEnabled, True)
        s.setAttribute(QWebEngineSettings.ShowScrollBars, False)

        self.view.load(QUrl.fromLocalFile(str(WEB_DIR / "index.html")))

    # ---------------------------------------------------------------- events
    def _on_console(self, message, line, source):
        if message.startswith("NXAI_EVT:"):
            try:
                evt = json.loads(message[len("NXAI_EVT:"):])
            except Exception:
                return
            kind = evt.get("type")
            if kind == "ready":
                self._ready = True
                for js in self._pending:
                    self.view.page().runJavaScript(js)
                self._pending = []
                self.ready.emit()
            elif kind == "pick":
                self.picked.emit(evt)
            else:
                self.console.emit(json.dumps(evt, ensure_ascii=False))
        else:
            self.console.emit(message)

    def run(self, js):
        if not self._ready:
            self._pending.append(js)
            return
        self.view.page().runJavaScript(js)

    # ---------------------------------------------------------------- api
    def load_model(self, payload):
        self.run("NXAI.loadModel(%s);" % json.dumps(payload, separators=(",", ":")))

    def fit(self):
        self.run("NXAI.fit();")

    def set_view(self, name):
        self.run("NXAI.setView('%s');" % name)

    def set_wireframe(self, on):
        self.run("NXAI.setWireframe(%s);" % ("true" if on else "false"))

    def set_projection(self, kind):
        self.run("NXAI.setProjection('%s');" % kind)
