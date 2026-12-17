# Marker Phone Camera（安卓端）

这是与 `rigid_tracker_poc` 配套的最小原生 Android 摄像头流应用。手机负责采集后置相机、把 NV21 预览帧编码成 JPEG，并通过内置 HTTP MJPEG 服务发送；PC 负责标记检测、联合 PnP、HUD 和 CSV。无需 IP Webcam、DroidCam、AndroidX、Kotlin 或额外运行库。

## 直接安装

已构建并签名的调试 APK：[dist/MarkerPhoneCamera-debug.apk](dist/MarkerPhoneCamera-debug.apk)（同版本副本 `dist/MarkerPhoneCamera-v1.2-debug.apk`）。

- 包名：`dev.rigidtracker.phonecamera`，版本 1.2（versionCode 3）。直接覆盖安装旧版即可更新。
- 最低 Android 7.0（API 24），目标 API 35。
- 把 APK 传到手机后允许该文件管理器“安装未知应用”，安装并打开。
- 这是 Android debug key 签名的开发测试包，不是应用商店发布包。
- APK SHA-256：`7D59563AFAE28E1AA6F959A8CE180E61D1F2A61950616A71B8F0E685AD5C44F4`。

## 手机与 PC 使用

1. 手机和 PC 连接同一个 Wi-Fi。关闭访客网络隔离；不能互访时可让 PC 连接手机热点。
2. 打开 `Marker Phone Camera`，首次启动允许相机权限。应用锁定横屏，保持这个界面在前台并接电源。
3. 屏幕标题显示 App 版本和厂商/型号，下方显示类似 `http://192.168.1.23:8080/video` 的 URL、编码 FPS 和对焦/延迟模式。点 `Copy stream URL` 可复制。双摄页点“发现同网络手机”即可选择；不必手动抄 URL。
4. 在 PC 浏览器打开该 URL，应看到手机后置摄像头画面。这是服务器在本机监听，不需要外网或云服务。
5. 在 PC 项目目录先标定这部手机，再运行追踪器：

```powershell
cd C:\Users\str09\Documents\ChatGPT\视觉识别物体空间位置\rigid_tracker_poc
$py = ".\.venv\Scripts\python.exe"
$url = "http://192.168.1.23:8080/video"  # 换成手机屏幕实际显示的 URL

& $py tools\calibrate_camera.py --url $url --output generated\phone_calibration.json
& $py run_tracker.py --url $url --calibration generated\phone_calibration.json --record logs\phone_physical.csv
```

运行参数不需要手机 IP 参数以外的配置。`--width/--height` 不控制网络流；手机应用会从可用预览尺寸中选择不超过 1280×720、接近 16:9 的模式，PC 会打印实际读到的大小。标定与运行时使用相同方向和分辨率。

## 实现结构

- `MainActivity.java`：权限、后置相机预览、NV21 采集、JPEG 编码 worker、URL/状态界面。
- `FrameHub.java`：只保留最新 JPEG 帧的线程安全交接；客户端慢时跳过旧帧。App 切到后台时停止发布并关闭视频连接，回到前台后只发布新帧，不重放旧缓存。
- `MjpegServer.java`：8080–8090 内选择空闲端口，`/video` 输出 `multipart/x-mixed-replace` MJPEG，`/info` 返回 App 1.2 协议、持久化随机设备 ID、厂商、型号、设备代号和摄像头是否活跃。`/video` 响应也带 `X-Rigid-Camera-Id` 和 `X-Rigid-Camera-App`。
- `AndroidManifest.xml`：CAMERA、INTERNET、网络状态权限；固定横屏。

安卓使用系统旧 `android.hardware.Camera` API，优点是零依赖且设备覆盖面广；`Camera2/CameraX` 是后续产品化升级方向。启动时会按 `CONTINUOUS_VIDEO → CONTINUOUS_PICTURE → AUTO → MACRO` 的优先顺序选择手机支持的自动对焦模式，并在屏幕显示实际模式。版本 1.1 默认选择 **低延迟 640×480 / JPEG 70**，减少 NV21→JPEG 编码、Wi-Fi 带宽和浏览器解码负担；点手机上的 `Low latency` 按钮可切换到最高 1280×720 / JPEG 78，再点一次切回。该模式改变预览分辨率，切换后必须在 PC 重新标定。JPEG 编码在线程池中运行，排队超过一帧会丢弃较旧帧；TCP 发送缓冲限制为 64 KB。IEEE 802.11 带宽、手机编码速度和 USB 充电功率决定实际 FPS；不会受 PC 显卡性能影响。

## 构建

工程已包含 Gradle Wrapper 8.9、Android Gradle Plugin 8.7.3，Java 源文件为 Java 17 语法。需要 JDK 17 或以上、Android SDK Platform 35 和 Build-Tools。设置 `ANDROID_HOME` 后：

```powershell
.\gradlew.bat assembleDebug
```

输出在 `app/build/outputs/apk/debug/app-debug.apk`。Android Studio 可直接打开本目录并同步。项目所在路径含中文时，本工程在 `gradle.properties` 中启用了 `android.overridePathCheck=true`；当前 GCC/JDK 工具链已实际完成构建。

## 已验证与未验证

已验证：

- 实际通过 Gradle 编译、资源合并、DEX、打包和 APK v2 调试签名验证。
- 把 APK 中同一份 `FrameHub.java`、`MjpegServer.java` 直接放到桌面 JVM 运行：验证 1.2 `/info` 返回型号和活跃状态、`/video` 有版本响应头、暂停后旧流不再发送帧且新连接拿不到缓存帧、恢复后重新供帧、未知路径返回 404。
- PC 的 HTTP MJPEG 读取器经过“第一连接发送一帧后主动断开、第二连接继续发送”的测试，会自动重连并继续取得新帧；重连不会把整路相机线程永久停掉。
- PC 端相机标定/追踪参数、URL 读取和 26 项视觉测试保持通过。

未验证：当前环境没有连接 Android 真机。因此手机相机权限弹窗、具体机型的后置传感器朝向、实际编码 FPS 和 Wi-Fi 延迟要装 APK 后实测。程序强制横屏；若个别机型画面上下颠倒，需要在 `MainActivity` 中按 `CameraInfo.orientation` 对 NV21/JPEG 做补偿旋转。

此应用只用于可信局域网内原型：MJPEG 没有认证或加密，不包含音频、手电筒、手动曝光/对焦、后台前台服务或云/NAT 穿透。不要把端口映射到公网。
