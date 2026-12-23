# 纯视觉多目标 6DoF 开源项目技术研究

研究日期：2026-12-17。结论以当时 GitHub `HEAD` 的源码为准，不以 README 的功能列表代替实现证据。

| 仓库 | 固定提交 | 根许可证/仓库元数据 |
|---|---|---|
| AsterTrack/AsterTrack | `8c19ffd85763da42f4509141098f12ec71000b5b` | GPL-3.0；源码按文件另有 MPL-2.0、MIT |
| muehlenb/Mocap-Pi | `48f0778d41708c37fb15f8fcaae438721d49d923` | 仓库没有项目许可证文件 |
| hhanoo/AprilTag_Pose_ROS2 | `ddb73aa55d9c27b27538fbd054d7ddc18c052264` | MIT |
| kirandoshi/tag_pose_estimation | `fee38e3295907a52a388b790654da1b2133c2d70` | MIT |
| magician-project/…multicamera_object_tracking | `3027cbea7e0be6d26c9a6d002449662507c6b34c` | 无 LICENSE 文件；`package.xml` 声明 MIT |
| AprilRobotics/apriltag | `8948f956fe271014948eeb87f7f9bbc25646fd0a` | BSD-2-Clause |

## 1. 结论

**没有一个项目可以直接满足“四台普通 USB RGB＋三个独立多标记刚体＋真联合融合＋实时 VRChat”全部条件。**

- **Mocap-Pi 是整体架构最值得研究的项目。**它确实同时追踪多个多标记刚体，确实把多相机射线融合成统一世界坐标中的三维点，再做三维刚体匹配；内参、外参、软件时间同步、精度和延迟证据也最完整。但它原生需要带 NoIR 相机和红外照明的 Raspberry Pi 节点，且项目代码没有许可证。
- **AprilTag_Pose_ROS2 是普通 RGB 路线中最干净、最值得直接复用的多标记刚体前端。**它在同一相机帧中同时处理多个标记组，把所有标记角点送入一次 PnP，并以四元数 SLERP 滤波。但它只是单相机估计器，没有相机外参、世界坐标融合或跨相机同步。
- **AsterTrack 的联合多视姿态算法比 AprilTag_Pose_ROS2 更接近最终目标**，工程规模也最大；它依赖自研相机、控制器和光学标记生态，主体又是 GPL-3.0，不适合作为低成本普通 USB 原型的第一块积木。
- **tag_pose_estimation 是最有用的辅助代码库。**它已有对象板构建、相机内参、单摄/双摄外参、统一世界坐标转换和 ZMQ 接口，但主循环没有融合多相机姿态，接收端只保留最新消息；代码成熟度和测试弱于 AprilTag_Pose_ROS2。
- **MAGICIAN 不应视为多刚体或多相机融合项目。**它逐个标记做单标记 PnP；二维码是给录像做帧对齐证据，主程序处理单个视频源并导出 CSV/视频。其 QR 同步思路可借鉴，不适合作为实时融合核心。

在“技术方向＋低成本 RGB 原型”的综合排序中，前两名是 **Mocap-Pi（架构与算法基准）**、**AprilTag_Pose_ROS2（RGB 多标记前端）**。如果只看完整联合多视追踪能力，AsterTrack 应排第二；如果只看许可清晰且可直接复用的源码，则是 MIT 的 AprilTag_Pose_ROS2 和 tag_pose_estimation。

## 2. 功能核对

“是”表示在源码执行路径中找到实际实现；“部分”表示只覆盖任务的一部分；“否”表示没有实现或只能由使用者另写。

| 项目 | 多个独立目标 | 每目标独立 XYZ | 每目标旋转四元数/矩阵 | 多标记组成刚体 | 真联合多视融合 | 内参 | 外参 | 统一世界系 | 相机时间同步 | 实时输出接口 | 延迟/精度证据 |
|---|---|---|---|---|---|---|---|---|---|---|---|
| AsterTrack | 是 | 是 | 是，变换/四元数 | 是，标定点集 | 是，联合重投影与点云匹配 | 是 | 是 | 是 | 是，自研控制器同步 | 是，VRPN、VMC、FastTrack；另有 C3D 导出 | 有记录/模拟/误差工具，未找到可复现实测报告 |
| Mocap-Pi | 是，默认同时 3 个 | 是 | 是，齐次位姿含旋转 | 是，4/5 点刚体模型 | 是，多射线三角化后再拟合 | 是 | 是 | 是，标定定义 | 是，主从时钟映射＋时间插值，非硬件曝光同步 | 部分，GUI 与实时 CSV 日志；无出站姿态协议 | 强，论文、10 组数据、OptiTrack 对照 |
| AprilTag_Pose_ROS2 | 是 | 是 | 是，`Pose` 四元数 | 是，组内角点联合 PnP | 否，每节点单图像输入 | 是，来自 `CameraInfo` | 否 | 否，仅相机光学系 | 否，只沿用本节点消息时间戳 | 是，ROS 2 话题/服务 | 合成单测与抖动探针；无真值精度/端到端延迟 |
| tag_pose_estimation | 是 | 是 | 是，旋转矩阵；监听端转四元数 | 是，GTSAM 构建对象板 | 否，逐相机独立发布 | 是 | 是，单摄/双摄工具 | 是，读取各相机外参后变换 | 否 | 是，ZMQ JSON | 无测试/基准；有重投影置信度与静态稳定度 |
| MAGICIAN | 否；可同时输出多个独立单标记 | 是，每标记 | 输出 RPY；内部有旋转向量，未以四元数/矩阵作为 CSV 接口 | 否 | 否 | 部分，读取或缩放提供的 `.calib` | 否 | 否 | 仅录像 QR 时间码，供事后对齐 | 否，批处理 CSV/视频 | 未找到 |
| AprilRobotics/apriltag | 否 | 单标记相对相机 | 是，单标记 `R,t` | 否 | 否 | 调用者提供，无相机标定流程 | 否 | 否 | 否 | C 库 API/检测数组 | 有算法和检测选项，无系统级测试 |

## 3. 项目逐项审查

### 3.1 AsterTrack

**工作方式。**AsterTrack 是完整系统，不是 USB 相机追踪脚本。Raspberry Pi 相机固件在传感器端寻找反光点/主动红外 LED 形成的光斑，控制器连接并同步相机；主机程序做多相机标定、三维重建、目标匹配和滤波。它不用 ArUco/AprilTag 的数字 ID，目标通常是无 ID 的平面反光点或主动 LED 的组合，经运动采集标定出各点在目标坐标中的三维位置。

**多目标与 6DoF。**[`TrackerTarget`/`TrackedTarget`](https://github.com/AsterTrack/AsterTrack/blob/8c19ffd85763da42f4509141098f12ec71000b5b/server/source/tracking/tracking.hpp#L76) 保存每个目标的标定、二维观测和独立滤波器。滤波器状态包含位置、四元数方向、速度及协方差，随后输出观测位姿、滤波位姿和预测位姿。另有单标记、虚拟组合目标等类型，但这不等于每个单标记都天然具有可靠 6DoF。

**多标记刚体。**[`TargetCalibration3D`](https://github.com/AsterTrack/AsterTrack/blob/8c19ffd85763da42f4509141098f12ec71000b5b/server/source/target/target.hpp#L42) 是一组有三维位置的法向、可见角度和大小属性的标记。它支持通过连续观测重建目标模型，并用目标点关系识别形状。

**真多视融合。**AsterTrack 有两条真实的多视路径：一条先把不同相机光斑三角化成三维点，再按刚体模板匹配；另一条直接用预测位姿把目标点投影到多个已标定相机，为各相机匹配观测，再用 Eigen Levenberg–Marquardt 联合优化同一目标的位姿。联合优化入口见 [`optimiseTargetPose`](https://github.com/AsterTrack/AsterTrack/blob/8c19ffd85763da42f4509141098f12ec71000b5b/server/source/target/tracking2D.cpp#L554)，多相机匹配入口见同文件 [`matchTarget2D`](https://github.com/AsterTrack/AsterTrack/blob/8c19ffd85763da42f4509141098f12ec71000b5b/server/source/target/tracking2D.cpp#L865)。这不是择优切换。

**标定和世界系。**[`CameraCalib_t`](https://github.com/AsterTrack/AsterTrack/blob/8c19ffd85763da42f4509141098f12ec71000b5b/shared/util/eigendef.hpp#L100) 同时包含相机到共同空间的变换、焦距、主点、`k1,k2,p1,p2,k3` 畸变和镜头参数。源码有相机/目标自动标定和后台重标定流程，因此满足内参、外参和统一世界系。控制器及固件使用专门定时同步设施，主机端还有时钟同步工具。

**输出与测试。**集成层实际发送 VRPN 和 VMC；其中 VMC 按一束消息发送多个 tracker。代码还包含 FastTrack、C3D 等 I/O。仓库提供模拟、回放、耗时统计和调试时对照真值打印误差的入口，但没有找到类似 Mocap-Pi 的可复现实验章节、数据集或自动化精度基准；README 中“接近消费级 VR 精度/低延迟”的目标不能当作已验证数字。

**平台。**主机服务端明确支持 Windows 10+ 与 Linux，可看到 MSVC/Windows 构建说明；自研相机和控制器固件则运行在 Raspberry Pi/微控制器上。主机没有启用的 CUDA 构建依赖，主要还是 C++、Eigen、Ceres/OpenCV、CPU 与 OpenGL；AMD 显卡电脑不是障碍。瓶颈是必须拥有或重做专用相机硬件，PC 显卡不是兼容性关键。

**复用边界。**根目录和绝大多数核心追踪代码是 GPL-3.0。`calib/camera_system.hpp` 是 MPL-2.0；`rotation.hpp`、`filters.hpp`、`kalman.hpp`、VMC/VRPN 等小模块是 MIT。闭源或宽松许可产品不能把 GPL 核心直接剪进自己的代码；MPL 文件可独立复用但须履行文件级源码义务；MIT 文件保留声明即可。作者在服务器 README 表示可联系讨论重新许可，但这不是现有授权。

### 3.2 Mocap-Pi

**工作方式。**每个 Raspberry Pi Zero 2 W 配 Camera Module 3 NoIR、850 nm 红外 LED 和带通滤光片，在相机端寻找反光标记的连通域并发送二维质心、面积、强度，而不是整幅 RGB 图。主机按统一时间轴重建未标注的三维点云，再按已知刚体点阵寻找匹配。

**多目标和多标记。**[`DataModel`](https://github.com/muehlenb/Mocap-Pi/blob/48f0778d41708c37fb15f8fcaae438721d49d923/app/src/model/DataModel.h#L169) 默认就有三个同时启用的刚体：左右手各 4 个点，头戴物 5 个点；每个 `RigidBody` 有独立点阵、距离关系和位姿。改成腰部、左脚、右脚只需输入相应标记点阵并调整可见性，不依赖人的骨骼模板。

**姿态求解。**[`RigidBodyDetector`](https://github.com/muehlenb/Mocap-Pi/blob/48f0778d41708c37fb15f8fcaae438721d49d923/app/src/processors/rigid/RigidBodyDetector.h#L96) 对匹配点对用带反射修正的 SVD 求最优刚体旋转和平移，并检查边距一致、内点数、残差均方根、点阵可观测性及第二/第三特征值比。它先用上一帧位姿局部搜索，丢失后从三维点云的兼容三点组全局搜索，再迭代重分配和拟合。每个刚体有独立状态和“本帧是否找到”标志。

**真多视融合。**[`RawMarkerTriangulator.cpp`](https://github.com/muehlenb/Mocap-Pi/blob/48f0778d41708c37fb15f8fcaae438721d49d923/app/src/processors/marker/RawMarkerTriangulator.cpp#L45) 为每台相机生成世界射线，只配对不同相机的射线，求异面射线的最近点中点，把相距阈值的交点聚类，再取聚类交点的各轴中位数作为三维点。[常量](https://github.com/muehlenb/Mocap-Pi/blob/48f0778d41708c37fb15f8fcaae438721d49d923/app/src/processors/marker/RawMarkerTriangulator.h#L13) 为射线距离 4 mm、聚类距离 10 mm、至少 2 条不同相机的射线。随后才做三维刚体检测。因此多相机确实共同决定每个标记、每个刚体，不是画面选择。

**标定和世界系。**相机模型包含内外参、焦距、主点和径向/切向畸变。标定用精确已知长度的三点标定棒：先粗略初值，再以 Ceres 做外参优化，最后同时优化外参与内参；[`CameraCalibrator.cpp`](https://github.com/muehlenb/Mocap-Pi/blob/48f0778d41708c37fb15f8fcaae438721d49d923/app/src/processors/calibration/CameraCalibrator.cpp#L431) 中可见两步残差块和 Huber loss。所有相机最终位于同一个标定空间；该空间不等于 Unity/VRChat 坐标，需要在输出端对齐。

**时间同步。**相机与主机没有共用硬件触发。[`NetworkManager.h`](https://github.com/muehlenb/Mocap-Pi/blob/48f0778d41708c37fb15f8fcaae438721d49d923/cam/src/NetworkManager.h#L102) 把相机单调时钟的采集时间换算到主机时钟；主机固定延迟采样，[`CameraDataProvider::process`](https://github.com/muehlenb/Mocap-Pi/blob/48f0778d41708c37fb15f8fcaae438721d49d923/app/src/processors/input/CameraDataProvider.cpp#L377) 从每台相机的历史缓冲取目标时刻的插值观测。二帧插值还处理了相机卷帘快门读出时间。论文报告的相机无专用硬件同步方案需要约 60 ms 的重建延迟来积累足够帧。

**实时接口。**主机 GUI 实时运行；[`RigidBodyDetector::process`](https://github.com/muehlenb/Mocap-Pi/blob/48f0778d41708c37fb15f8fcaae438721d49d923/app/src/processors/rigid/RigidBodyDetector.h#L569) 在找到首个刚体后自动写 `cam_rigidBodies.csv`，列为 `Time,RigidBody,Found,Position,Quaternion`。未找到源码中的 OSC、VRPN、ZMQ 或外部 UDP 姿态发布器；网络代码主要是自定义相机输入和控制。DummyMarkerSender 可向主机注入外部二维质心流，是一个可供自定义 RGB 前端输出的协议适配点。

**论文证据，不等同于四 USB 相机保证。**ACM MIG 2026 论文在 12 个 Raspberry Pi 红外节点上追踪两个 4 点手部刚体和一个 5 点头部刚体，与 12 相机 OptiTrack 对齐后得到头部/左手/右手位置中位误差 1.57/2.99/3.57 mm，旋转中位误差 0.94/1.03/1.15°；平均标定重投影误差 0.298 px。主机在 Ryzen 7 5800H（AMD CPU）上稳定 120 Hz 处理插值后的数据，标记观测约 35–40 ms 到达主机，二维重建结果约代表曝光开始后 60 ms 的场景。仓库附有 10 组标定/运动回放及 OptiTrack 参考数据。高速、边缘、标记较少或四相机配置会降低覆盖和精度，论文自己把端到端延迟、遮挡和高速动态列为主要局限。

**Windows/GPU。**主机有 Windows x64 预编译版本，构建也支持 MSVC/vcpkg；相机节点是另一套 Raspberry Pi OS/libcamera 程序。主机的重活是 CPU 三角化/刚体匹配/Ceres，论文在 AMD CPU 笔记本测得性能；CMake 中 CUDA 段是注释，未启用 NVIDIA 依赖。AMD 显卡电脑可用，但这并不意味着 Windows 主程序能读取任意 UVC 相机。

**许可证。**仓库没有根 LICENSE、文件头版权许可或项目代码许可声明。论文页面标注 CC BY 4.0 只明确覆盖论文作品，不能自动推出源码也是 CC BY。当前公开仓库可用于阅读、研究和独立验证，但在作者补充许可证前，不应复制其代码到再分发或商用产品；若打算直接采用，应先向作者确认并取得书面许可。

### 3.3 AprilTag_Pose_ROS2

**多目标。**[`PoseEstimatorNode::imageCallback`](https://github.com/hhanoo/AprilTag_Pose_ROS2/blob/ddb73aa55d9c27b27538fbd054d7ddc18c052264/apriltag_pose_estimator/src/pose_estimator_node.cpp#L138) 每张图只检测一遍，然后按 `group_names` 循环，将属于当前组的检测筛选出来。每组有独立估计器、滤波和状态。输出是一个 `PoseArray`，顺序对应组，失败位置放 NaN，另有 `group_status`。

**真正的刚体多标记 PnP。**[`MultiTagPoseEstimator::estimate`](https://github.com/hhanoo/AprilTag_Pose_ROS2/blob/ddb73aa55d9c27b27538fbd054d7ddc18c052264/apriltag_pose_estimator/src/multi_tag_pose_estimator.cpp#L81) 用 YAML 中每标记相对基准标记的 `[x,y,z,roll,pitch,yaw]` 把每个标记四角变到基准标记坐标系，再把这些三维点/检测角点一起送入一次 `solvePnP`，一次求出 `T_camera_base`。因此它没有前一个项目“标记互相求相对位姿”的概念错误。当前实现要求该组所有 `marker_ids` 全部同时可见；少一个就记一次 miss。

**噪声处理。**平均重投影误差超过 15 px 时复用上次有效位姿，最多 5 帧；随后清空缓存。旋转用四元数 SLERP，平移用 LERP，按运动幅度在 `alpha=0.05…0.8` 间自适应。实现见 [`slerp_pose_filter.cpp`](https://github.com/hhanoo/AprilTag_Pose_ROS2/blob/ddb73aa55d9c27b27538fbd054d7ddc18c052264/apriltag_pose_estimator/src/slerp_pose_filter.cpp#L16)。缺点是全组要么成功、要么失败，不能利用“四个中看到三个”；异常剔除按整组平均误差，非逐角点 RANSAC。

**多相机结论。**节点只有一个 `camera_topic` 和一个 `camera_info_topic`；每次回调输出 `frame_id=camera_frame_` 的相机坐标系位姿。代码没有第二路图像输入、相机相对位姿、相机时间戳匹配或世界变换。启动多个节点可以同时得到多个独立单视估计，但它们是分开的节点输出，没有任何联合三维重建。

**标定。**首次 `CameraInfo` 时读取 `K` 和 `D`；若输入已去畸变可把畸变设为零。支持输入原始像素时使用 `D` 做 PnP。没有标定工具或外参工具，依赖相机驱动/外部流程提供内参。

**测试证据。**[`test_multi_tag_pose_estimator.cpp`](https://github.com/hhanoo/AprilTag_Pose_ROS2/blob/ddb73aa55d9c27b27538fbd054d7ddc18c052264/apriltag_pose_estimator/test/test_multi_tag_pose_estimator.cpp#L15) 用合成角点测试复用上限、复用不画轴、检测缺失后重置，不是实际光学精度实验。`jitter_probe.py` 周期调用服务并对多次响应作 mm/deg 统计；它没有外部真值，也不是相机曝光到最终控制的延迟测试。因而它证明了核心数据结构和算法，不代表亚毫米精度或帧率承诺。

**平台与硬件。**输入只要求 ROS 2 RGB 图像和 `CameraInfo`，任意普通 UVC 相机只要有驱动即可，不依赖 RealSense、红外或 IMU。检测调用 CPU 的 `libapriltag` 四线程、PnP/滤波用 OpenCV/Eigen，无 CUDA，AMD 平台适用。官方安装面向 Ubuntu 22.04/ROS 2 Humble；源码 C++ 本身没有明显 GPU/厂商绑定，但仓库未提供 Windows 构建或验证，Windows 用户应视为移植工作或把算法抽成独立 OpenCV 程序。

**许可证。**MIT，可直接复用和改造，保留版权与许可文本即可；仓库外接的 realsense-ros 不在包内，遵守它自己的 Apache-2.0。

### 3.4 tag_pose_estimation

**多目标和多标记。**运行配置加载多个相机配置和多个 `object_board_definitions`。每个板由多个 ArUco 或 AprilTag 组成。[`BoardBuilder`](https://github.com/kirandoshi/tag_pose_estimation/blob/fee38e3295907a52a388b790654da1b2133c2d70/tag_pose_estimation/board_builder.py#L97) 从人工多次采集的标记相对位姿建图，用 GTSAM `BetweenFactorPose3`、离群边过滤、Levenberg–Marquardt 和可选稳健约束求出各标记在共同板坐标中的位置，再把结果制成 OpenCV Board。这是 repo 中很有价值的对象刚体建模工具。

**单视姿态求解。**[`detect_boards_in_camera_frame`](https://github.com/kirandoshi/tag_pose_estimation/blob/fee38e3295907a52a388b790654da1b2133c2d70/tag_pose_estimation/pose_estimator.py#L97) 对每个 board 收集当前图里属于它的标记角点及板坐标中的三维角点，使用全角点 `solvePnPRansac` 后对内点重拟合，或以上一帧为初值做全角点迭代。默认路径的进入条件实际要求至少两个检测标记。成功后乘 `camera.homogeneous_transform`，直接输出世界位置和旋转矩阵。用 RANSAC 的路径会计算内点数和重投影误差形成 confidence；初始值路径 confidence 固定为 1。

**为什么它不是多相机融合。**服务器在 [`pose_estimator_runner`](https://github.com/kirandoshi/tag_pose_estimation/blob/fee38e3295907a52a388b790654da1b2133c2d70/tag_pose_estimation/pose_estimator.py#L426) 中顺序读取相机、分别检测，并在每个有结果的相机后立即 `send_json`。每台相机独立求解自己的世界位姿，没有把两路残差放进同一姿态优化。接收端 [`BoardPoseListner`](https://github.com/kirandoshi/tag_pose_estimation/blob/fee38e3295907a52a388b790654da1b2133c2d70/tag_pose_estimation/board_pose_listener.py#L43) 设置 ZMQ `CONFLATE=1`，只留最新一条消息；同一 `board` 键只有一个 `BoardPoseFilter`，后续测量将其覆盖。因此它既不是融合，也不是明确的稳定“最佳视角”，实际是独立世界位姿流的后到者覆盖。

这段监听代码还有直接可见的成熟度问题：收到一包多目标位姿时，循环为各板创建过滤器后，却在循环外使用残留变量 `box` 更新，通常只更新最后一个目标；服务器对每个板重复调用检测器；置信度构造参数也值得重写测试。把它们当参考实现而非生产 SDK 更稳妥。

**标定和统一世界系。**内参用 ChArUco 多帧标定；单相机外参用固定 ChArUco 板估计相机在世界中的齐次变换；双相机脚本用同步按下的双帧和 `stereoCalibrate` 求相对外参。三台以上没有通用一键流程，README 要求使用者按视场重叠关系手工串接。若配置正确，所有相机都在同一世界系，这是它相对 AprilTag_Pose_ROS2 的明显优势。

**时间同步和输出接口。**Webcam 和 RealSense 取帧接口没有关联采集时间戳；主循环只是顺序 `get_frame()`，消息的 `timestamp=time.time()` 是检测和发布时打的，不是四台相机共同的曝光时刻。ZMQ PUB/SUB JSON 是实时接口，监听器可按 board 取 `[x,y,z,qw,qx,qy,qz]`，另有位置 LERP、旋转 Slerp 和 0.4 m 跳变拒绝；没有相机到输出延迟、真值精度或自动化测试。

**平台。**`WebcamCamera` 使用 `cv2.VideoCapture(..., cv2.CAP_V4L2)`，并导入 `pyrealsense2`；原生为 Linux，Windows 需要改捕获后端、依赖和测试。普通 UVC RGB 是支持的输入类型，RealSense 是可选项，不需要红外或 IMU。计算依赖纯 CPU；没有 CUDA，AMD 可用，但 GTSAM、SciPy、pyzmq、RealSense 绑定让安装明显重于 AprilTag_Pose_ROS2。

**许可证。**MIT；依赖各自许可仍须遵守。

### 3.5 MAGICIAN Multi-camera Tracking

**源码事实。**[`tracker.py`](https://github.com/magician-project/magician_learning_by_demonstration_multicamera_object_tracking/blob/3027cbea7e0be6d26c9a6d002449662507c6b34c/tracker.py#L479) 打开一个 `cv2.VideoCapture`。检测到若干 ArUco ID 后，对每个 ID 单独调用 `estimatePoseSingleMarkers`（第 612–630 行），得到各自在相机系的平移和旋转向量，转成 Roll/Pitch/Yaw 写入宽 CSV。多个 marker ID 不是一块刚体上的多个观测，也没有跨 ID 的固定几何约束。可选棋盘格也是单独一个 PnP。

**多摄像头和同步。**脚本一次只处理一个视频/摄像头。多个视频由外部脚本分别运行。`synchronization/xQRSync.c` 或 `sync.html` 让所有相机拍摄显示动态时间码的屏幕，`tracker.py` 解码 QR 并把时间字段写进 CSV，之后使用者才能做离线时间对应。源码没有解算连续相机时钟、重采样、固定延迟缓冲、硬件触发或联合三维优化。需要每台相机看见同步屏幕也限制了拍摄现场布置。

**相机模型和输出。**`.calib` 为该相机提供内参和畸变用于去畸变，未提供外参、相机间相对位姿或统一世界系。每个视频输出各自相机系轨迹。CSV、注释帧和 FFmpeg 输出是主产品；实时消息发布、姿态融合与延迟/精度验证均不存在。

**平台和许可。**OpenCV Python 标记处理本身可在 Windows 上用视频文件或普通相机运行，不需要 CUDA、NVIDIA、红外或 IMU；但 QR 生成器的 C 版本依赖 X11，跨平台实时替代品是 HTML，实时同步仍不存在。根仓库没有 LICENSE，只有 `package.xml` 写了 `<license>MIT</license>`，GitHub 也不识别许可证。若需复制代码，应让作者补充正式 MIT LICENSE 或给出书面确认，不能只凭包清单推断完整授权。

### 3.6 AprilRobotics/apriltag：基础技术

AprilTag 3 的核心是跨平台、无重依赖的 C 检测库：输入灰度图，输出每个可见 tag 的 ID、四角、解码/位姿质量、Hamming 等，一个图像可返回多个 tag。CPU 多线程检测，不需要 CUDA 或特定显卡，C API 可在 Windows 编译。

但它不是完整追踪系统。一个 `detection` 是单个 tag；[`apriltag_pose.h`](https://github.com/AprilRobotics/apriltag/blob/8948f956fe271014948eeb87f7f9bbc25646fd0a/apriltag_pose.h#L20) 的 `estimate_tag_pose` 只估计该 tag 相对相机光心的变换，并可暴露平面 PnP 的二义性。库不把多个 tag 合成刚体，不做多相机联合重建，不标定相机，也没有统一世界系、同步或 OSC。内参由调用者提供。它是所有 RGB 方案应优先复用的检测底座，必须与上层刚体建模/融合分开计数。许可证 BSD-2-Clause，保留声明即可。

## 4. 对四 USB RGB、三刚体目标架构的判断

### 4.1 各目标应如何表示

三个目标分别有独立板坐标和安装几何，例如用 12 个不重复 AprilTag ID：腰部 0–3、左脚 4–7、右脚 8–11。每块载体应尽量刚性、标记间距离可重复制造，优先有非共面的小支架或曲面布置来改善旋转和深度可观测性。每一帧每台相机只运行一次 tag 检测；按 ID 路由到三个 `BodyState`。每个状态含标记安装变换、滤波器、协方差/置信度、最后观测时间、有效位和失败计时。

这一步 AprilTag_Pose_ROS2 的多组设计可直接映射，但需要去掉“整组缺一个即失败”的限制，允许每个刚体按实际可见子集求解。单标记或仅两条射线不能冒充可靠多视 6DoF，应给出不可信状态。

### 4.2 真正融合的最小数学形式

先求每个目标 i 的 `T_Bi,Mm`，即标记 m 在刚体 i 坐标中的安装变换；再求相机 j 的内参 `Kj,Dj` 和外参 `T_W,Cj`。对刚体 i 在所有相机里的可见角点共同最小化：

```
T_W,Bi* = argmin Σ_j Σ_(m,k) ρ( || π_j(Kj,Dj, T_Cj,W · T_W,Bi · T_Bi,Mm · q_k) − u_jmk ||² )
```

`q_k` 是标记的局部四角，`u` 是图像检测角点，`ρ` 可为 Huber。初始化可来自任一好相机的多标记 PnP，之后每台有观测的相机都贡献残差；这才是同一个 `T_W,Bi` 的多视联合估计。仅有姿态级加权平均也能让多相机参与，但相机视角会影响深度和旋转不确定度，应至少在原型后段加入上述角点级优化。

对四个目标都不需要三套程序：四台捕获线程、一台或并行检测工作池、一份标定、三个独立刚体状态器、一个 OSC 发布线程即可。要求是每帧并行处理所有相机，而不是顺序切换某个相机。

### 4.3 四台 UVC 相机的现实限制

普通 USB RGB 相机通常没有曝光触发输入或共同硬件时钟，厂商驱动缓冲区延迟也不固定。最低成本方案必须接受“异步帧＋主机时间戳”，通过测得的相机延迟/偏置做时间插值。静态和慢速动作先可行；腰脚快速运动若忽略时间，会把姿态融合成拖影或假运动。四台相机应分配 USB 带宽并使用独立控制器/供电 hub；分辨率先取 720p30 或更低但保持可检测，重点是手动曝光、手动焦距、低运动模糊、均匀光和低传输延迟，而不是追求标称 60 fps。

外参标定可从一块四台都能看到的大 ChArUco 板开始，同一静止板同时定位四台相机；没有共同视场时用成对板／标定棒组成相机位姿图，再统一优化。四相机均需各自内参与畸变。每个刚体最好至少被两台有合理夹角的相机看到；只有一台时输出单视暂定值并打标，不能计入“已完成多视融合”。

### 4.4 OSC 到 VRChat

这六个仓库都没有直接发送 VRChat OSC。AsterTrack 有 VMC/VRPN、Mocap-Pi 有 CSV、tag_pose_estimation 有 ZMQ，最终都要独立的桥接模块。

本次腰部、左脚、右脚恰好对应 VRChat OSC Trackers 设计的人体角色。VRChat 的 `/tracking/trackers/<slot>/position` 和 `/rotation` 接收 Unity 世界空间的三浮点位置/欧拉角，单位米、左手系、+Y 向上，旋转为度；最多 8 个角色点，包含髋、胸、双脚、双膝、双上臂。它适合 FBT IK，不是任意道具接口。桥接端须：

1. 把相机标定世界转换到稳定的房间/追踪世界，统一米和轴/手性；
2. 将四元数或矩阵按 Unity 的约定转为欧拉角，处理 Z/X/Y 应用顺序；
3. 为腰部、左脚、右脚配置正确 tracker slot，发送位置和旋转，处理标定/正反向和丢帧保持；
4. 用 python-osc 等标准库编码，VRChat 默认接收 UDP 9000，而不是发送 CSV 或 ZMQ。

还要在目标 VRChat 客户端实测 slot 对应与自动居中，因为官方追踪器文档列出角色类型，但源码外部不能替代客户端验证。该路线驱动的是玩家身体 IK；若以后要追踪任意独立道具，应改用头像 Float 参数和 Animator/VRC 约束并自行构建 Avatar 工程。

## 5. 可复用模块和必须重写的部分

| 功能 | 可直接复用或适配的源码 | 许可证/条件 | 仍需开发 |
|---|---|---|---|
| RGB 标记检测 | AprilTag 核心；AprilTag_Pose_ROS2 的 C++ 封装 | BSD-2 / MIT | Windows 构建、四相机采集、每帧共享检测结果 |
| 单视多标记刚体 PnP | AprilTag_Pose_ROS2 `MultiTagPoseEstimator` | MIT，直接复用价值最高 | 允许部分标记可见、逐角稳健剔除、平面多解检查 |
| 对象板建模 | tag_pose_estimation `BoardBuilder` | MIT | 针对腰部/鞋面的实际标定夹具、可制造性、复核 |
| 内参/外参 | tag_pose_estimation ChArUco/单摄/双摄工具；AsterTrack MPL 标定模块作高级参考 | MIT；AsterTrack 文件须遵守 MPL | 四相机统一外参、共同世界、重投影与稳健性报告 |
| 四相机时间对齐 | 无现成 MIT 四 UVC 模块；Mocap-Pi 实现可作独立重实现参考 | Mocap-Pi 代码先取得许可 | 单调时间戳、相机偏置、缓冲、二维角点或三维观测插值 |
| 联合多视姿态 | AsterTrack 多相机目标匹配、Mocap-Pi 三角化/刚体拟合是算法参考 | AsterTrack GPL；Mocap-Pi 无许可 | 角点级 `T_W,B` 因子、信息矩阵/稳健核、可见性策略 |
| 多目标调度 | AprilTag_Pose_ROS2 分组估计思路 | MIT | 三套独立 filter/health、并行捕获、超时和首次锁定 |
| 旋转/时间滤波 | AprilTag_Pose_ROS2 SLERP EMA；AsterTrack MIT 旋转/滤波工具 | MIT | 用真实时间戳、速度/恒速模型、角度连续和延迟补偿 |
| OSC/VRChat 输出 | 无直接成品；AsterTrack MIT VMC/VRPN 可学协议层 | 自写桥接无额外限制 | OSC 消息、房间到 Unity 变换、角色槽、丢跟踪策略、实机验证 |
| 评测 | Mocap-Pi 论文/数据作为方法基准 | 论文 CC BY；源码需许可 | 四 UVC 自己的标注真值、重复性、延迟、AMD/Windows 性能数据 |

## 6. 最低成本原型路线

这里最低成本是“在已有 AMD Windows 电脑上先把四 RGB、三刚体跑通”，不是增加专用相机。

**阶段 0：两相机单刚体验证。**两台 UVC 看一个有 4–6 个 tag 的刚性载体，分别标内参和相对外参；先各做多 tag PnP，再把两相机角点放进一个世界姿态优化。用静止已知标杆和慢速六向旋转测重投影、遮挡、帧时间戳偏差和每级耗时。这一步验证坐标方向和融合增益，比一开始接 12 个 ID 便宜。

**阶段 1：四相机世界与时间。**四相机各自标定，求共同世界；捕获线程以主机单调时钟记录到达时间，后台测量各相机相对时钟/缓冲延迟。先用固定延迟缓存和最近/线性插值获得共同 tick；不要先做没有时间对齐的四路平均。计算每个目标被多少相机覆盖，输出 `single_view/fused/lost` 状态。

**阶段 2：三刚体共享系统。**分配 12 个 ID，单一检测按 ID 路由到腰部、左脚、右脚三个对象。每对象有安装表、PnP/多视角点求解、SLERP/EKF 和独立丢失计时。三目标从同一个四相机 tick 同时更新；不做三套轮换程序。对平面共面标记的翻面歧义做时间连续性检查，并靠第二、第三相机打破二义性。

**阶段 3：OSC 与 VRChat。**将三个世界位姿转换至 Unity 追踪空间和角色槽，使用 OSC UDP 9000；先在 VRChat OSC Debug 确认地址/类型/值，再用系统 Tracker 模型和自动居中，最后在腰部、双足 IK 场景测量画面延迟和丢跟踪表现。

在实现材料上，最快的起点是“OpenCV/可用的 Python AprilTag 绑定捕获＋自写角点级 SciPy/稀疏 LM 融合＋python-osc”；需要充分利用已验证 C++ 时再抽取 MIT 的 `MultiTagPoseEstimator`、检测封装和 SLERP 模块。不要从 GPL AsterTrack 或尚无许可的 Mocap-Pi 抄核心代码。

## 7. 许可结论

| 项目 | 直接复用限制 |
|---|---|
| AsterTrack | GPL-3.0 是主许可；分发基于 GPL 核心的衍生程序通常须提供对应源码并遵守 GPL。MPL-2.0 文件可在文件级合规下用于更大工程；MIT 小模块保留声明即可。最安全的独立复用对象是带 MIT/MPL 文件头的具体文件，须逐文件核对。 |
| Mocap-Pi | 没有项目源码许可证；公开可读不等于获准复制、修改、再分发。先取得作者许可。论文 CC BY 4.0 不自动覆盖代码。 |
| AprilTag_Pose_ROS2 | MIT，保留版权与许可声明；外部 realsense-ros 为 Apache-2.0。 |
| tag_pose_estimation | MIT，保留声明；第三方 AprilTag 等保留各自声明。 |
| MAGICIAN | 根目录无许可证正文，`package.xml` 虽写 MIT，开源分发证据不完整；直接复用前应要求作者补正式许可证或书面确认。 |
| AprilRobotics/apriltag | BSD-2-Clause，保留版权、条件列表和免责声明。 |

## 8. 证据入口

- AsterTrack：[主程序与多相机追踪](https://github.com/AsterTrack/AsterTrack/tree/8c19ffd85763da42f4509141098f12ec71000b5b/server)、[项目与硬件说明](https://github.com/AsterTrack/AsterTrack/tree/8c19ffd85763da42f4509141098f12ec71000b5b)、[服务端许可说明](https://github.com/AsterTrack/AsterTrack/blob/8c19ffd85763da42f4509141098f12ec71000b5b/server/README.md)。
- Mocap-Pi：[论文 DOI](https://doi.org/10.1145/3828647.3857294)、[应用源码](https://github.com/muehlenb/Mocap-Pi/tree/48f0778d41708c37fb15f8fcaae438721d49d923/app/src)、[论文回放与 OptiTrack 参考数据说明](https://github.com/muehlenb/Mocap-Pi/blob/48f0778d41708c37fb15f8fcaae438721d49d923/pub/README.md)。
- AprilTag_Pose_ROS2：[C++ 估计与节点源码](https://github.com/hhanoo/AprilTag_Pose_ROS2/tree/ddb73aa55d9c27b27538fbd054d7ddc18c052264/apriltag_pose_estimator/src)、[测试](https://github.com/hhanoo/AprilTag_Pose_ROS2/blob/ddb73aa55d9c27b27538fbd054d7ddc18c052264/apriltag_pose_estimator/test/test_multi_tag_pose_estimator.cpp)。
- tag_pose_estimation：[姿态循环](https://github.com/kirandoshi/tag_pose_estimation/blob/fee38e3295907a52a388b790654da1b2133c2d70/tag_pose_estimation/pose_estimator.py)、[监听器](https://github.com/kirandoshi/tag_pose_estimation/blob/fee38e3295907a52a388b790654da1b2133c2d70/tag_pose_estimation/board_pose_listener.py)、[对象板构建](https://github.com/kirandoshi/tag_pose_estimation/blob/fee38e3295907a52a388b790654da1b2133c2d70/tag_pose_estimation/board_builder.py)。
- MAGICIAN：[单视频追踪器](https://github.com/magician-project/magician_learning_by_demonstration_multicamera_object_tracking/blob/3027cbea7e0be6d26c9a6d002449662507c6b34c/tracker.py)、[二维码同步说明](https://github.com/magician-project/magician_learning_by_demonstration_multicamera_object_tracking/blob/3027cbea7e0be6d26c9a6d002449662507c6b34c/synchronization/README.md)、[package.xml](https://github.com/magician-project/magician_learning_by_demonstration_multicamera_object_tracking/blob/3027cbea7e0be6d26c9a6d002449662507c6b34c/package.xml)。
- AprilTag：[C 检测与姿态源码](https://github.com/AprilRobotics/apriltag/tree/8948f956fe271014948eeb87f7f9bbc25646fd0a)、[BSD-2 许可证](https://github.com/AprilRobotics/apriltag/blob/8948f956fe271014948eeb87f7f9bbc25646fd0a/LICENSE.md)。
- VRChat：[OSC 追踪器](https://docs.vrczh.org/docs.vrchat.com/docs/osc-trackers.html)、[OSC 概览](https://docs.vrczh.org/docs.vrchat.com/docs/osc-overview.html)、[OSC 模型参数](https://docs.vrczh.org/docs.vrchat.com/docs/osc-avatar-parameters.html)。
