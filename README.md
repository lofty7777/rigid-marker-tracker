# Rigid Marker Tracker

基于普通 USB RGB 摄像头、AprilTag 标记和平面刚体几何的 6DoF 位姿追踪原型。项目使用 OpenCV，主要面向 Windows 10/11 与 Python 3.12。

![双目标合成 HUD 预览](rigid_tracker_poc/generated/dual_target_hud_preview.jpg)

## 当前能力

- 检测任意多个 `DICT_APRILTAG_36h11` 标记，并把同一目标的所有可见角点送入联合 PnP。
- 单相机同时追踪 1 个或 2 个独立刚体目标，输出毫米级 XYZ、单位四元数、RPY、重投影误差和可见标记。
- 支持 SQPnP、IPPE 候选、LM 精化、连续性与滤波；可用标记不足时会明确报告无法求解。
- 提供本机网页控制台、棋盘标定、可打印 A4 标定板与目标板、CSV 日志和实验分析工具。
- 附带 Android 手机摄像头 MJPEG 推流源码及调试 APK，可用于向电脑提供网络视频流。

## 快速开始

在 Windows PowerShell 中进入应用目录并安装固定依赖：

```powershell
cd rigid_tracker_poc
uv venv --python 3.12 .venv
uv pip install --python .venv\Scripts\python.exe -r requirements.txt
uv pip install --python .venv\Scripts\python.exe -e .
```

双击 `rigid_tracker_poc\start_web_ui.bat`，或运行 `.venv\Scripts\python.exe web_app.py`，然后在浏览器打开 `http://127.0.0.1:8765/`。完整的标定、追踪、打印和实验步骤见 [项目使用说明](rigid_tracker_poc/README.md)。

## 仓库内容

| 路径 | 内容 |
|---|---|
| [`rigid_tracker_poc/`](rigid_tracker_poc/) | 追踪器、网页控制台、测试、标定与实验分析工具 |
| [`rigid_tracker_poc/print/`](rigid_tracker_poc/print/) | 带实际尺寸的 A4 目标板与标定棋盘 |
| [`rigid_tracker_poc/phone_streamer_android/`](rigid_tracker_poc/phone_streamer_android/) | Android 手机网络摄像头推流端 |
| [`optical-tracking-project-research.md`](optical-tracking-project-research.md) | 纯视觉多目标 6DoF 开源项目的技术调研 |

## 验证与分支

安装测试依赖后可运行 `python -m pytest -vv`。合成渲染验证结果见 [SYNTHETIC_VALIDATION.md](rigid_tracker_poc/generated/SYNTHETIC_VALIDATION.md)；这些数字只说明合成投影与算法基线，不代表实物相机精度。

`master` 保留稳定的单相机追踪快照。`codex/single-camera-audit` 分支包含额外的单相机审计工具，以及 Redmi 手机摄像头的原始与滤波实测数据说明。
