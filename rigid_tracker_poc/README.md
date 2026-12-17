# Rigid Marker Tracker — Windows 第一阶段原型

单台普通 USB RGB 摄像头、平面刚体标记板、全部可见标记角点联合 PnP 的 6DoF 原型。当前已支持单相机下1或2个独立刚体目标；仍没有多相机融合、VRChat、OSC、IK 或 ReboCap。

## 已实现

- OpenCV `DICT_APRILTAG_36h11`（6×6 AprilTag 风格字典）检测任意多个 ID；演示板含 10、11、12、13。
- JSON 定义刚体标记的物理尺寸、ID、中心位置和姿态；一个目标可以包含任意数量的标记。
- 每个有效帧把**所有当前可见标记的全部四角**变到刚体坐标系，共同估计一个 `T_camera_target`。
- SQPnP 主解、平面 IPPE 双候选、LM 精化和有界时间连续性消歧；非共面配置自动使用 SQPnP。
- 默认至少看到 2 个标记；3/4、2/4 等子集可继续求解，只剩 1 个时明确拒绝。四标记板首选 3 个以上可见，两个相邻/对角标记也能计算但可观测性较弱。
- 实时 HUD：毫米 XYZ、`xyzw` 单位四元数、ZYX 内旋 RPY、重投影 RMSE/max、可见 ID、角点数、FPS、滤波状态和标定状态。
- 画面显示 ArUco 轮廓、标记 ID、青色投影角点及目标三维轴。
- 可选 SLERP 旋转/LERP 平移滤波；`F` 可切换，CSV 同时记录原始和滤波结果。
- 相机内参标定工具、可打印目标板/棋盘格生成工具、CSV 统计工具。
- 自带本机网页控制台：图形化选择输入、查看处理中间画面、采集棋盘样本、标定、追踪、切换滤波及开始/停止记录，不必逐项输入命令。
- 单摄实时控制台支持目标1单目标或“目标1＋目标2”双目标同时追踪；每目标采用独立PoseEstimator、连续性状态、滤波器和日志列。

## 最简单的启动方式：双击网页控制台

双击项目根目录的 `start_web_ui.bat`。后台会启动本机 Python 服务，并自动打开：

```text
http://127.0.0.1:8765/
```

保持出现的黑色服务窗口运行，最小化即可；浏览器页面可以关掉后重开这个地址。页面操作顺序：

1. **打开画面**：选择“手机网络流”，填手机 App 显示的完整 URL，点“打开画面”；USB/虚拟相机则选择“本机 USB / 虚拟相机”和对应编号。中间区域将显示实际捕获并加过处理标记的 MJPEG 画面。
2. **实时预览**：先确认画面清晰、方向正确、手机保持亮屏前台。
3. **棋盘标定**：点“棋盘标定”，让棋盘完整可见；顶部状态变绿后按界面提示移动棋盘并多次点“采集当前帧”。采 20–30 帧后点“计算并保存内参”。页面右侧会显示标定 RMS；只有同一输入方向和分辨率下才能使用该内参。
4. **开始追踪**：把目标板完整放入画面，点“开始追踪”。右侧实时显示 XYZ、四元数、RPY、重投影误差、可见 ID、联合角点、处理 FPS；中间画面显示轴和投影角点。
5. **记录**：在“记录标签”填 `static`、`translation`、`rotation`、`occlusion` 等，点“开始记录 CSV”，测试后点“停止记录”。文件保存在 `logs/web_日期时间_标签.csv`，原始与滤波位姿均有记录。
6. **延迟**：网页默认关闭滤波，直接显示每帧联合 PnP 的坐标轴；如果开启“低延迟平滑”，使用较快的 LERP `alpha=0.65`、SLERP `alpha=0.60`，仍会有少量滞后。页面顶部实时显示处理 FPS 和每帧处理毫秒数。
7. 可随时“保存当前画面”；“关闭摄像头”会释放输入。网页服务本身在没有摄像头时也可打开用于检查界面。

网页只监听本机 `127.0.0.1`，不会把控制接口暴露到局域网。摄像头识别和标定仍在本机 CPU 上完成，网页只负责控制和显示处理结果。

## 依赖与安装

Windows 10/11、Python 3.12、普通 UVC USB RGB 相机。CPU 计算，不需要 CUDA、ROS、IMU 或 NVIDIA。

```powershell
cd rigid_tracker_poc
uv venv --python 3.12 .venv
uv pip install --python .venv\Scripts\python.exe -r requirements.txt
uv pip install --python .venv\Scripts\python.exe -e .
```

固定版本：`opencv-contrib-python==4.11.0.86`、`numpy==1.26.4`，测试工具 `pytest==8.3.5`。

以下命令均在 `rigid_tracker_poc` 目录、PowerShell 中运行。`$py` 只是命令行变量：

```powershell
$py = ".\.venv\Scripts\python.exe"
```

## 坐标与输出约定

- 相机坐标：OpenCV 光心为原点，X 向右、Y 向下、Z 沿镜头向前，单位米。
- 目标坐标：原点在 JSON 板中心，X 向右、Y 向下、Z 指向板内；这是 OpenCV 标记角点的右手系。板正面平行于像平面时旋转接近单位阵、RPY 接近 0。
- 位姿方向是 `target -> camera`：`p_camera = R * p_target + t`。
- 四元数顺序 `[x,y,z,w]`；`q` 与 `-q` 表示同一旋转，HUD 统一选 `w >= 0`。
- RPY 为 `R = Rz(yaw) @ Ry(pitch) @ Rx(roll)` 的 roll(X)、pitch(Y)、yaw(Z)，单位度。
- 重投影 RMSE 是选定**原始** PnP 姿态在所有当前可见标记角点上的欧氏像素误差；命令行界面默认使用 SLERP/LERP 滤波结果，HUD 的 `Filter` 明确显示模式。网页低延迟控制台默认关闭滤波，直接显示与当前帧对应的原始 PnP 轴。

因此实物板向右移动，X 增大；向下移动，Y 增大；远离相机，Z 增大。由于 Y 向下，正向偏航在相机画面中是视觉顺时针。后续做世界坐标/VRChat 时再显式转换，第一阶段不混入那个变换。

## 打印与制作目标板

### 直接打印 A4 图片（推荐）

`print` 目录已经生成两张内置 300 DPI 物理尺寸信息的 A4 PNG，不必手工调整页面大小：

- `print/A4_target_board_300dpi.png`：A4 **纵向**，2480×3508；目标板居中，标记外缘名义边长 40 mm。
- `print/A4_target_1_labelled_300dpi.png`：带顶部巨大数字 **1** 和 `TARGET 1 IDs: 10 11 12 13` 的目标1板；标记几何与旧目标1完全相同，旧板仍可用。
- `print/A4_target_2_labelled_300dpi.png`：带顶部巨大数字 **2** 和 `TARGET 2 IDs: 20 21 22 23` 的新目标2板；与目标1使用不重复ID，几何同为40 mm标记、90×90 mm中心间距。
- `print/A4_camera_calibration_300dpi.png`：A4 **横向**，3508×2480；9×6 内角点、25 mm 方格，黑色棋盘外边界约 250×175 mm，距纸张左右约 23.5 mm、上下约 17.5 mm，避开常见打印机不可打印边距。

打印设置：纸张 A4；目标板选纵向、棋盘格选横向；缩放选择“实际大小 / 100% / 原始大小”，关闭“适合页面 / 缩小到可打印区域 / 无边距放大”。优先黑白激光或高质量黑白喷墨，使用哑光纸。打印后测量：棋盘单个方格应约 25 mm；目标标记外缘约 40 mm，四个标记中心呈 90×90 mm 方形。尺寸偏差明显时先检查打印机缩放，不要直接拿偏小的板按标称尺寸运行。可用 `tools/generate_a4_print_sheets.py` 重新生成这两张图。

## 双目标追踪使用方法

配置为 `configs/demo_target.json`（A：ID 10–13）和 `configs/demo_target_b.json`（B：ID 20–23），跨目标重复ID会在加载时被拒绝。重启 `start_web_ui.bat` 后，主追踪页“追踪目标”默认选中“双目标1＋2”；也可以单选目标1。点击“开始实时追踪”后，每帧只进行一次标记检测，然后把角点路由给两个独立求解器。画面使用黄色A、蓝色B原点标记，右侧分别显示两套XYZ、四元数、RPY、RMSE、可见ID、角点及有效性。

目标2的物理板需要新打印；只拿旧目标1时仍可先用单目标模式。两块板在镜头中不要重叠；60 cm距离先在水平方向隔开约20–30 cm。某个目标只剩0–1个标记时只有该目标无效，另一目标继续；遮住一个或两个标记时按各自可见子集独立PnP。预期ID：A=`10,11,12,13`，B=`20,21,22,23`。

双目标记录自动使用独立宽表 schema：每行同一时间戳，包含 `detected_ids`、全局 `filter_enabled`，以及 `a_valid/a_visible_ids/.../a_raw_*/a_filtered_*`、`b_valid/.../b_raw_*/b_filtered_*`。单选目标1继续使用旧版单目标CSV，保证原实验工作台及单目标分析器兼容；实验工作台开始前会自动切换到目标1单目标。当前新分析器/实验向导尚只解析旧单目标CSV，双目标专用统计工具是后续工作。合成双目标HUD示例见 `generated/dual_target_hud_preview.jpg`。

## 两部手机双摄实验台

安卓 App 已升级到 **1.2（versionCode 3）**：两部手机都需安装 `phone_streamer_android/dist/MarkerPhoneCamera-debug.apk`（可直接覆盖旧版）。1.2 在 `/info` 报告厂商、型号、App 版本、随机设备 ID 和摄像头活跃状态；切后台会关闭旧视频连接并清掉缓存帧，回到前台后重新供帧。PC 双摄页点“发现同网络手机”会扫描当前 IPv4 `/24` 的 8080–8090 端口，按设备 ID/MAC 合并同一手机的多个地址，并列出型号；选中一台后点“设为 Camera 1/2”即可，不用手抄 IP。旧版 App 仍能被发现（有反向域名时显示主机名），但准确型号、暂停状态和断流修复需要安装 1.2。重启 `start_web_ui.bat` 后进入主页右上角“双摄实验台 →”，或访问 `http://127.0.0.1:8765/stereo`。

实时追踪 `/`、真实实验 `/experiments` 和双摄 `/stereo` 三页共用 `web/phone_discovery.js`：主页和实验页显示“使用这台手机”，双摄页显示“设为 Camera 1/2”。所有页面都调用同一个只读发现接口 `/api/cameras/discover`；发现列表显示厂商、Build.MODEL、Windows 局域网主机名（若可解析，例如 `Redmi Note 9 Pro`）、App 版本、IP、在线/旧版状态。被拒绝的浏览器/其他 HTTP 服务不会混入列表。Windows 上网页服务禁用 `SO_REUSEADDR` 共享：已有 `web_app.py` 持有时再次启动会报端口占用并返回，防止两个新旧进程同时监听 8765 导致页面时好时坏或显示旧版本。

1. 两路 URL 必须是不同手机，分辨率必须一致。推荐先用“发现同网络手机”分配两台；手动输入仍保留为备用。两台手机须亮屏并停留在 Marker Phone Camera 预览，连接同一个 Wi‑Fi（关闭访客隔离）。PC 直接解析两路 HTTP MJPEG；单摄和双摄运行时会互斥，打开双摄会先关闭单摄页面持有的输入。
2. 固定两部手机，点“打开两路画面”。页面并排显示 Camera1、Camera2 处理画面、帧号、主机到达时间差和FPS。时间戳是PC完整收到帧的时间，不是手机传感器曝光时间。
   已收到首帧后的网络抖动、临时断流或手机切换前后台，由 PC 的 HTTP MJPEG 读取器在后台指数退避重连（约 0.2 秒起步，最长 2 秒）；界面显示“自动重连中”，恢复后继续用同一路 URL 接收新帧，不会因一次读超时永久停掉该相机。若手机整个 App 被系统杀掉或 IP 已变更，需重新发现并选择。
3. 点“双摄棋盘标定”，让同一块9×6、25mm棋盘完整同时出现在两路中，两个相机状态都变绿后点“两侧都识别时采集一对”。静止时采15–25对不同姿态（至少10对）。
4. 点“计算并保存标定”。PC先分别用所有A/B配对视图估计两相机内参初值，再用 `cv2.stereoCalibrate` 联合优化内参和相对外参，写入 `generated/stereo_calibration.json`；约定 `p_camera2 = R_camera1_to_camera2 * p_camera1 + t_camera1_to_camera2_m`。任一手机移动或换镜头/分辨率必须重新采集。
5. 点“世界坐标追踪”。世界先定义为 Camera1 光学坐标；Camera1 PnP直接是该世界姿态，Camera2 PnP用标定外参的逆变换转换到Camera1世界。页面分别显示每个目标两路世界XYZ/xyzw、Δ位置mm、Δ姿态deg和主机帧时间差。两路 PnP 都有效后，`rigid_tracker/stereo_fusion.py` 使用**两路可见标记的全部角点**、两套内参畸变和固定相对外参，对同一个板的 6DoF 做有阻尼 Gauss-Newton 联合重投影优化。它不是姿态平均；重投影 RMSE 用两路像素残差一起计算。世界追踪要求标定保存且两路图像尺寸匹配。
6. 可选择仅目标1或双目标1＋2；每路每帧只检测一次再路由到目标独立PnP。建议先用仅目标1验证两路一致性，再做双目标。
7. 页面“三维空间与双路联合估计”绘制标定得到的两个摄像头位置、目标板、标记 ID、目标 RGB 坐标轴和三种轨迹：Camera1 估计、Camera2 转到世界后的估计、两路联合估计。拖动旋转、滚轮缩放、双击复位。联合结果以绿色显示。
8. 做静止精密度实验时，先拿稳标记板并选“仅目标1”，进入世界坐标追踪；等两路有效后点“清零静止统计”，保持板子和手机不动 10–30 秒。表格只统计不经时间平滑的 Raw 输出，给出三个来源各轴标准差、三维合成抖动 `sqrt(varX+varY+varZ)` 和相对各自均值的四元数测地姿态 RMS，并显示联合相对两路单摄的位置抖动降低/增加百分比。轨迹可在真实尺度和 ×10/×25/×50/×100 抖动放大间切换；放大只作用于轨迹，不改变坐标和统计。没有外部长度真值时这些数字只代表稳定性/精密度，不能称为绝对精度或 VRChat 端到端精度。
9. “开始记录双摄CSV”输出 `logs/stereo_时间_标签.csv`。每行由Camera1新帧触发，配对该时刻最新Camera2帧，包含两路帧时间/帧号/时间差、每目标两路有效标志、两路原始与滤波世界姿态、RMSE和Δ位置/Δ姿态，以及 `*_valid`、`*_raw_x_m/...quaternion/euler`、总/分路重投影和角点数等联合字段。两路时间差大时这些联合数字仍是异步到达帧的结果，不能当作同步融合精度；目前没有曝光时间同步或时间偏置补偿。

两路单摄结果仍分别显示，便于检查标定一致性和拒绝异常联合结果；联合优化也以两路单摄结果作为两个初值，选总重投影较低者。双摄CSV为独立schema，现有单目标分析器不解析它。自动化验证包括无噪声已知位姿联合求解、合成两路 MJPEG 的联合输出、无噪声 12 对棋盘联合标定和双摄 CSV 列对齐；这些是代码/数学验证，不是实物精度报告。

### 单目标 PNG / SVG 矢量素材

```powershell
& $py tools\generate_target_board.py
```

生成：

- `generated/demo_target.svg`：交给浏览器/支持毫米尺寸的打印程序，选择 **100% / Actual size**，关闭 fit-to-page。
- `generated/demo_target.png`：1540×1540 栅格备份。
- `configs/demo_target.json`：运行时唯一几何依据。

演示板名义尺寸：40 mm 标记，中心位于 `(±45, ±45) mm`，含 12 mm 静区的外框 154×154 mm。打印在哑光纸后粘到薄铝板、亚克力或硬泡沫板，保持完全平整；避免反光膜、折弯和软基材。打印后至少用卡尺测一个标记外缘边长和两个标记中心距。若打印机统一缩放，必须按相同比例同时修改 `marker_size_m` 和每个 `x_m/y_m`；只改标记尺寸会破坏刚体几何。相机看到的黑色方块外缘是配置中的 40 mm。

## 首次相机内参标定

未标定也能运行，但位姿只有像素正确性，公制深度不可靠，HUD 会显示 `UNCALIBRATED`。生成 9×6 内角点、25 mm 方格的棋盘：

```powershell
& $py tools\generate_calibration_board.py
& $py tools\calibrate_camera.py --camera 0 --width 1280 --height 720 --output generated\camera_calibration.json
```

打印 `generated/calibration_checkerboard.svg`，实测格子尺寸；如果打印不是 25 mm，传入实测 `--square-mm`。运行标定工具后：

1. 同一分辨率下让棋盘出现在画面中心、四角、近、远、水平/垂直/倾斜等位置。
2. 棋盘格被绿色覆盖时按 `Space`，每帧间隔至少 0.35 秒；推荐 20–30 帧，最低 15 帧。
3. 按 `C` 保存；确认报告 RMS 约 1 px 以内再实际测试。`R` 清空，`Q/Esc` 退出。
4. 不要把标定用于另一分辨率或缩放模式；工具保存实际 DirectShow 捕获尺寸，运行时尺寸必须一致。

## 运行

```powershell
& $py run_tracker.py --camera 0 --width 1280 --height 720 --calibration generated\camera_calibration.json --record logs\session.csv
```

快捷操作：`Q/Esc` 退出；`F` 切换原始/滤波；`S` 保存当前 HUD 画面到 `generated/snapshots`。相机索引失败时尝试 `--camera 1` 等；部分 UVC 不支持 1280×720 MJPG，可降低到 `--width 640 --height 480 --fps 30`，然后必须用该实际尺寸重新标定。建议手动/固定焦距、低运动模糊、均匀可见光；DirectShow 设置是否生效取决于相机驱动。

## 用同一 Wi-Fi 下的手机当相机

### Android：直接读取 IP Webcam 的 MJPEG 流（推荐）

1. 手机和电脑连接同一个 Wi-Fi；手机安装 [IP Webcam](https://play.google.com/store/apps/details?id=com.pas.webcam)。选择摄像头、分辨率、对焦和方向后，在应用底部点 `Start server`。
2. 记住手机显示的地址，例如 `http://192.168.1.23:8080`。先在电脑浏览器打开该地址，再确认 `http://192.168.1.23:8080/video` 可显示 MJPEG 画面。路由器若启用 AP Isolation/访客网络隔离，两台设备不能互访；也可让电脑连接手机热点。
3. 锁定手机横竖方向，保持亮屏供电；先对这个手机流重新做内参标定，不要复用 USB 相机标定：

```powershell
& $py tools\calibrate_camera.py --url http://192.168.1.23:8080/video --output generated\phone_calibration.json
& $py run_tracker.py --url http://192.168.1.23:8080/video --calibration generated\phone_calibration.json --record logs\phone_session.csv
```

`--url` 对 `http://...` MJPEG 使用内置 HTTP 客户端直接寻找 JPEG 起止标记并 `cv2.imdecode` 解码，绕过 FFmpeg 为普通视频增加的探测/排队缓冲；RTSP 等其他协议仍回退到 OpenCV FFmpeg。网络流的实际分辨率由手机应用决定，`--width/--height/--fps` 只控制本地 DirectShow 设备。程序会打印网络流实际返回的尺寸；网络流标定和运行必须用同一手机分辨率、方向和后置/前置镜头。手机视角和焦距变化后内参失效。

### Android/iPhone：DroidCam 虚拟摄像头（不改现有 `--camera` 用法）

手机安装 DroidCam 应用，Windows 安装 [DroidCam 官方客户端](https://droidcam.app/windows/)并允许其虚拟摄像头驱动。两端处于同一网络，在 Windows 客户端选择 Wi-Fi、输入手机应用显示的 IP/端口并连接/Activate；客户端预览正常后，它会在本机注册一个 DirectShow 视频设备。先枚举设备：

```powershell
& $py tools\list_cameras.py
& $py run_tracker.py --camera 1 --calibration generated\phone_calibration.json
```

上例索引 1 只是示例，以 `list_cameras.py` 输出为准，可能是 0、1、2 等。DroidCam 对 iPhone 也可用，但分辨率、水印和可用设置取决于客户端版本；标定与运行必须使用同一客户端模式。该路线会多经过虚拟摄像头驱动，延迟通常略高，但当前追踪器无需知道来源是物理 USB 还是虚拟设备。

### 手机画面延迟偏高

手机 App 1.1 起默认使用低延迟模式，1.2 保持该设置：640×480、JPEG 质量 70，NV21 转 JPEG 队列只保留最新一帧，TCP 不延迟并限制发送缓冲。PC 端 HTTP MJPEG 也由自带的直接 JPEG 读取器处理，不再让 FFmpeg 缓冲整段视频。使用时先确认手机按钮显示 `Low latency: 640x480`，等待1–2秒对焦，再用网页重新标定（从720p切到640×480后旧内参不能继续使用）。

若仍觉得延迟高：让手机尽量靠近路由器、优先使用路由器的5 GHz频段；关闭手机的省电/后台限制、VPN、热点共享和投屏；避免手机与PC隔着墙或路由器访客隔离。室内光线尽量充足，降低曝光时间和运动模糊；旧 Camera API 的自动曝光/对焦本身可能贡献一至数帧延迟。进一步降低延迟需要换成 CameraX/Camera2 硬件 H.264/HEVC 编码＋WebRTC/低延迟 RTP 接收，MJPEG 方案的改善有上限。

## 自动验证结果

当前电脑的本机 DirectShow 索引 0 虽能打开，但返回几乎全黑的 640×480 占位/不可用画面。已执行的是本目录数值核心、真实 OpenCV 检测链路和本机模拟 HTTP MJPEG 流的捕获验证；**实体镜头、打印板和实际网络延迟仍需手机/相机接入后完成**。

```powershell
& $py -m pytest -vv
& $py tools\validate_synthetic.py
```

完整结果及限制见 [generated/SYNTHETIC_VALIDATION.md](generated/SYNTHETIC_VALIDATION.md)。当前结果摘要：

- 26 项测试通过，包括配置几何、四元数/SLERP、平移、三轴旋转、3/4 与 2/4 个标记、静止噪声、距离扫描，以及真实 OpenCV 检测器处理生成的 1280×720 图像。
- 无噪声已知位姿的平移/旋转误差处于浮点数值精度；这只验证算法，不是相机精度。
- 固定姿态每角点加 0.2 px 独立高斯噪声、1000 帧：原始位置 XYZ 标准差约 `0.042/0.045/0.381 mm`，滤波后 `0.019/0.021/0.182 mm`；原始 roll/pitch/yaw 标准差约 `0.336/0.319/0.037°`，滤波后 `0.124/0.123/0.013°`。
- 每角点 0.15 px 噪声，0.35 m 到 1.50 m：原始 Z 标准差由 `0.081 mm` 增至 `1.648 mm`；1.50 m 时原始 Z 均值偏差约 `-0.739 mm`。这体现了远距离深度受角点噪声和平面标记尺寸限制，真实相机还会受模糊、畸变、标定和滚动快门影响。
- 实际检测生成的倾斜目标帧：4/4 标记、16 角点，位置误差约 `0.14 mm`、旋转误差约 `0.50°`、重投影 RMSE `0.525 px`。这些误差主要包含位图栅格和亚像素检测误差。
- 实际遮挡生成帧中的一个标记后：检测 ID `[10,11,13]`，使用 12 个角点仍输出有效姿态，位置误差约 `1.04 mm`、旋转误差约 `0.97°`，RMSE `0.185 px`。

这些数字证明代码路径、PnP 符号和遮挡逻辑正确；不能替代实物精度报告。

## 真实实验数据分析工具

`tools/analyze_experiment.py` 是独立、只读的分析器。它不导入或修改核心检测/PnP/滤波算法，按列名读取实际 CSV；每次生成独立报告目录。已确认实际 schema 有 `time_s` 而没有独立 FPS 列，因此帧间隔来自 `time_s` 差分，FPS 为 `1/帧间隔`。`filtered` 是是否启用平滑的标志；关闭滤波时 CSV 中 `filtered_*` 只是原始值的副本，分析器只使用 `filtered=1` 的完整有效帧评价滤波效果。

所有位置统一为毫米、旋转误差为度、重投影为像素。重投影残差只说明角点在图像中的拟合误差，绝不当作真实三维位置误差。未提供物理真值时只评价稳定性和追踪连续性，不计算或声称绝对精度。

### 无真值：静止/追踪稳定性

```powershell
& $py tools\analyze_experiment.py `
  logs\web_日期时间_static.csv `
  --experiment-type static `
  --condition "手机640x480，0.6m，室内照明"
```

会分别统计原始和滤波姿态的 XYZ 均值、标准差、最大绝对偏差、偏差95%中心区间、三维合成抖动、四元数测地姿态角波动，以及有效率、无效原因、重投影分布、可见标记数量、帧间隔/FPS 和丢失恢复段。

### 带实际位置真值：平移准确度

记录格式：先把目标在起点稳定保持至少 `baseline-samples` 帧（默认10），移动到已知位置后不再移动，稳定保持至少 `end-samples` 帧（默认10）。输入的是从初态到末态的有符号实际位移（毫米）：

```powershell
& $py tools\analyze_experiment.py `
  logs\web_日期时间_translation_x.csv `
  --experiment-type position `
  --condition "沿相机X向右50mm" `
  --position-axis x `
  --actual-distance-mm 50 `
  --baseline-samples 15 --end-samples 15
```

相机坐标向右/向下/远离分别为 +X/+Y/+Z；反方向输入负数。分析器以首尾有效窗口的中位位置估计位移，报告各轴有符号误差、向量 MAE/RMSE/最大绝对误差、首尾窗口样本误差、线性拟合斜率和 R²。线性拟合仅使用初态0与末态输入位移两个真实水平；没有输入的中间位置不作真值假设。

### 带实际旋转真值：四元数准确度

旋转实验同样需要起点和终点稳定保持。轴角从初态到末态的有符号实际旋转用度输入：

```powershell
& $py tools\analyze_experiment.py `
  logs\web_日期时间_rotation_yaw.csv `
  --experiment-type rotation `
  --condition "绕板Z轴正向20度" `
  --rotation-axis z `
  --actual-rotation-deg 20 `
  --rotation-frame target `
  --baseline-samples 15 --end-samples 15
```

`target` 表示绕目标自身固定轴旋转，测量相对四元数为 `conj(q_start) * q_end`；`camera` 表示绕相机坐标固定轴旋转，使用 `q_end * conj(q_start)`。真实轴角构造四元数，再与测量相对四元数求测地角误差 `2*acos(|dot|)`，不会直接相减三个欧拉角。报告另有实测有符号轴角和四元数误差旋转向量 X/Y/Z 分量。

### 滤波效果和相位滞后

要评价滤波，录制时必须开启网页“启用低延迟平滑”，使 CSV 的 `filtered=1`。分析器在相同的 `filtered=1` 有效帧上比较原始与滤波位置/姿态抖动，并降低到百分比。运动日志会再对平滑后的速度/角速度做互相关，估计滤波相对原始的滞后毫秒数；正值为滤波更晚。若无大幅快速运动或没有配对滤波帧，会明确报告“不适用”，不会凭空给滞后。

### 输出

默认写入 `reports\<CSV文件名>_<时间戳>`，也可用 `--output-dir` 指定：

- `analysis.json`：完整嵌套统计、单位、方法、条件、schema 审计和源 CSV SHA-256。
- `statistics_summary.csv`：UTF-8 BOM 扁平摘要，可直接用 Excel 打开。
- `figures/position_vs_time.png`、`rotation_vs_time.png`、`reprojection_vs_time.png`、`raw_filtered_stability.png`、`error_histograms.png`、`reprojection_histogram.png`；提供位置真值时增加 `position_accuracy_windows.png`。
- `report.md`：Markdown 中文实验报告，内嵌图表。

源 CSV 只读打开，分析前后 SHA-256 必须一致。旋转曲线作图时对 Euler 做展开只为避免±180°跳线，姿态抖动和准确度始终用四元数计算。真实实验应按静止、平移、旋转、遮挡分别保存日志，不要把运动过程中的整段离散度称为“静止抖动”。

## 真实实验工作台（向导式 UI）

重启 `start_web_ui.bat` 后，在实时追踪页右上角点“真实实验工作台 →”，或直接打开 `http://127.0.0.1:8765/experiments`。页面预览见 `generated/experiment_ui_preview.png`。

1. **打开摄像头**：填手机 URL 或选择本机相机编号，确认实时画面。工作台开始任何实验前会自动进入 tracking 模式并开启平滑，以便日志中同时有原始 PnP 与滤波列；HUD 平滑不影响原始列。
2. **① 静止精度**：默认板距60 cm、稳定等待后自动记录60秒，只生成静止噪声报告，不声称绝对精度。
3. **② XYZ 准确度**：选轴、正向/反向、距离列表与重复次数。默认 X=`50,100,150,200 mm`、Y=`50,100,150 mm`、Z=`50,100,200,300 mm`，每档默认5次。每次按口令先保持初态、移动到指定距离、再保持末态；自动按有符号真值和四元数窗口运行分析。
4. **③ 旋转角度**：默认每轴15/30/45°、重复3次。每次先保持初态、绕选定轴旋转、保持末态；原始和滤波误差均由四元数计算。当前向导覆盖单轴 Roll/Pitch/Yaw 表；未知方向的复合旋转需要真实旋转向量/四元数真值，不能仅凭三个设定欧拉角冒充独立测量。
5. **④ 距离扫描**：默认35/50/75/100/125/150 cm，各30秒；自动汇总每个距离的原始/滤波抖动、旋转RMS、RMSE、有效率和平均Z。
6. **⑤ 标记遮挡**：固定板，依次提示4个全可见、遮ID12留3个、只留相邻10/11、只留对角10/13、全部遮挡0个；可选“全部遮挡后重新出现”恢复试验。汇总相对全可见基准的位置/姿态偏移、有效率、丢失段、恢复时间。
7. **⑥ 快速运动/滞后**：按屏幕口令快速左右/上下/旋转/反向和急停；日志同时含原始与滤波。分析器给出速度互相关相位滞后；这是相对于原始输出的滞后估计，不是手机/相机玻璃到玻璃延迟。

开始后大号口令框和进度条会自动提示每一步，并显示倒计时；可终止。每条试验自动保存 `logs/web_时间_实验标签.csv`，随后生成 `reports/web_experiments/时间_标签/` 完整报告。页面表格汇总当前实验所有重复试验；每条试验旁的链接可打开 `report.md`、`analysis.json`、统计CSV和图。右上“导出汇总 JSON”保存表格和全部分析。注意这些自动试验会真实耗时：完整默认位置测试 X/Y/Z 各5次需要较长时间，可先减少距离列表或重复次数验证流程。

## 实物测试步骤

每次都传 `--calibration` 和 `--record`，每个动作之间留 1–2 秒静止，用不同文件名保存。命令行版本默认滤波开启，网页低延迟版本默认关闭；静止指标用分析工具的 raw 与 filtered 两列比较，运动响应同时观察 filtered 的跟随和滞后。

| 测试 | 操作 | 通过标准/观察 |
|---|---|---|
| 静止抖动 | 板正对相机，中心约 0.5–0.65 m，完全可见，不动 30 秒 | 有效帧接近连续；XYZ/RPY 围绕固定均值，无持续漂移或翻转。原始噪声水平取决于相机和标定，先记录基线，不能把合成数字当实物指标。 |
| 平移 X | 先右移约 50 mm，回中心，再左移约 50 mm | 右移 X 增大、左移 X 减小；Y/Z 只出现较小串扰，回中心可重复。 |
| 平移 Y | 下移约 40 mm，回中心，再上移约 40 mm | 下移 Y 增大、上移 Y 减小；板倾斜导致 Y 变化是平面板的真实几何耦合。 |
| 平移 Z | 沿镜头轴远离约 100 mm，再回到近处 | Z 随距离增大，尺度与皮尺/标定尺对照；近距离过大/出画或标记太小会导致失败。 |
| Roll/Pitch/Yaw | 分别绕板 X/Y/Z 轴缓慢正转至约 20°、回零、再反转 | 对应主要 RPY 分量按 `Rz@Ry@Rx` 变化，四元数模为 1；快速翻过约 60–90° 且平面姿态接近二义区时，检查是否误翻到另一解；用回到零位确认可恢复。 |
| 不同距离 | 约 0.35、0.50、0.65、1.00、1.50 m，各静止 15 秒；按实际可检测范围调整 | 每个距离的均值 Z 与卷尺/刻度对照，标准差随距离和倾斜变化的趋势；记录最远有效距离和首次丢失距离。 |
| 单标记遮挡 | 用哑光不透明卡片完全盖住一个标记，保持可见 3 个，持续移动/旋转 | HUD `Visible` 变为 3/4、`Joint corners=12`，姿态连续且 RMSE 正常；移开恢复 4/4。 |
| 两标记遮挡 | 分别遮挡到只剩相邻两个和只剩对角两个 | 默认仍输出 8 角点姿态，但翻转/深度抖动可能增加；每帧几何误差单独记录。 |
| 信息不足 | 只留一个标记可见 | 显示 `NO VALID POSE`，原因 `need >= 2 visible markers`；不能输出伪造 6DoF。 |

静止日志示例：

```powershell
& $py run_tracker.py --camera 0 --calibration generated\camera_calibration.json --record logs\01_static_raw_filtered.csv
& $py tools\analyze_pose_log.py logs\01_static_raw_filtered.csv --exclude-first-s 1.0
```

分析器输出有效率、原始/滤波位置的均值/标准差/范围、RPY 统计、四元数模和重投影误差；对平移、旋转日志可看各轴范围及回零误差。多个摄像头接入时，只需让每个相机产生相同的 `MarkerDetection`/`PoseEstimate`；当前求解器本身不假设数据来自哪个相机，尚未实现的是跨相机同步和联合优化。

## 模块边界与后续扩展

| 模块 | 当前职责 | 后续扩展点 |
|---|---|---|
| `targets.py` / `geometry.py` | JSON 目标、安装变换、角点、四元数 | 每刚体一份定义；不改求解接口 |
| `markers.py` | 一帧内检测所有 ID | 每相机一个实例/与捕获线程绑定 |
| `pose.py` | 当前相机的一个目标观测与误差 | 每 `(camera,body)` 一个估计器；世界姿态作为融合输入 |
| `filtering.py` | 单目标原始观测后处理 | 多目标各自状态对象；跨相机融合应在滤波之前完成 |
| `application.py` | 当前单相机单目标编排 | 抽取每路帧队列与每目标状态；不要复制三套程序 |
| `logging_io.py` / `tools` | 验证、打印和诊断 | 多相机时间戳和真值评估数据格式 |

平面板的根本限制是单帧 IPPE 可能有两个局部极小值；当前用 SQPnP/全可见角和最多 0.5 秒连续性偏好来选。若实物快速翻面后选错，先增加可见标记基线、改善倾斜/非共面安装和照明，或多相机观测；不要把时间先验无限加大来掩盖测量问题。
