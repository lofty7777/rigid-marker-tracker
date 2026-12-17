"""Launch the local browser control panel; no command-line interaction is needed."""

from __future__ import annotations

import argparse
import threading
import webbrowser
from pathlib import Path

from rigid_tracker.web_server import TrackerWebServer, WebTrackerRuntime


def main() -> int:
    parser = argparse.ArgumentParser(description="Rigid tracker browser control panel")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--no-browser", action="store_true")
    args = parser.parse_args()
    runtime = WebTrackerRuntime(Path(__file__).resolve().parent)
    try:
        server = TrackerWebServer(("127.0.0.1", args.port), runtime)
    except OSError as error:
        print(f"无法启动网页控制台：端口 {args.port} 不可用：{error}")
        return 2
    address = f"http://127.0.0.1:{args.port}/"
    print("=" * 60)
    print("视觉刚体追踪网页控制台已启动")
    print(f"浏览器地址：{address}")
    print("关闭此窗口或按 Ctrl+C 可停止后台服务。")
    print("=" * 60)
    if not args.no_browser:
        threading.Timer(0.5, lambda: webbrowser.open(address)).start()
    try:
        server.serve_forever(poll_interval=0.25)
    except KeyboardInterrupt:
        pass
    finally:
        runtime.shutdown()
        server.stereo.shutdown()
        server.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
