# 目标测角与 HDMI：ROS 2 Humble / C++17

工作空间恰好包含两个 ROS 包：`target_bearing` 检测并计算 NED 视线角，`target_hdmi` 显示标注图像。

两个包各自的完整说明：

- [target_bearing：消息接口、识别流程、多目标选择、锁定状态、标定与 NED 测角](src/target_bearing/README.md)
- [target_hdmi：图像消息、全屏显示、画布与物理输出模式、自动启动及排查](src/target_hdmi/README.md)

构建安装时也会将各包 README 安装到对应的 `share/<包名>/README.md`。

## 编译运行

Ubuntu 22.04 / ROS 2 Humble / OpenCV 4：

```bash
sudo apt install ros-humble-cv-bridge ros-humble-rosidl-default-generators libopencv-dev python3-colcon-common-extensions
source /opt/ros/humble/setup.bash
cd ~/sky-ros2
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
# 已有图像源时：
ros2 launch target_bearing target.launch.py
# 使用包内 USB 采集节点时：
ros2 launch target_bearing target.launch.py camera:=true
# 没有桌面/HDMI 时：
ros2 launch target_bearing target.launch.py camera:=true hdmi:=false
# 显式使用编辑的源 YAML：
ros2 launch target_bearing target.launch.py config:=$HOME/sky-ros2/src/target_bearing/config/target.yaml
```

唯一配置文件是 `src/target_bearing/config/target.yaml`，包括话题、识别阈值、相机安装矩阵、标定、时间同步、采集尺寸/帧率/曝光、处理尺寸和 HDMI 参数，均有中文注释。参数启动时只读，修改后重启。

两个包也可单独运行：

```bash
ros2 run target_bearing bearing_node --ros-args --params-file src/target_bearing/config/target.yaml
ros2 run target_hdmi hdmi_node --ros-args --params-file src/target_bearing/config/target.yaml
```

## 对接接口

| 方向 | 默认话题 | 消息类型 | 约定 |
|---|---|---|---|
| 输入 | `/camera/image_raw` | `sensor_msgs/msg/Image` | 原始/未去畸变图像，建议 bgr8，必须有图像时间戳 |
| 输入 | `/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | 可选；与输入图像相同 frame_id、尺寸，原始相机 K、D |
| 输入 | `/aircraft/attitude_ned` | `geometry_msgs/msg/QuaternionStamped` | **FRD 机体系 → NED** 的旋转，frame_id 默认 `ned` |
| 输出 | `/target/bearings` | `target_bearing/msg/Target` | 每张处理图像一个结果，只包含最终选中的一个目标及有效标志 |
| 输出 | `/target/annotated` | `sensor_msgs/msg/Image` | bgr8；处理分辨率的标注图，保留输入图像时间戳和 frame_id |

全部数据话题用 SensorDataQoS（best effort、volatile）；图像和测角队列深度为 1。订阅端使用 best effort。显示节点只依赖 Image，可直接接其他视觉程序。

`Target.header.stamp` 是原图时间戳，`header.frame_id=aircraft_ned` 表示与飞机一起平移、轴保持 NED 的坐标系。本程序不发布 TF，也不需要飞机 NED 位置。

Target 只含 header、detected、predicted、confirmed、attitude_valid、bearing_valid、yaw_valid、pitch、yaw。内部用检测区域的面积质心作为卡尔曼测量，以滤波/短时预测中心测角，允许其落在 U 形或环形目标中间的天空里。孔洞不计入面积，像素质心、直径和 ray_ned 仅用于内部计算，不再发送。pitch/yaw 为 float64 弧度：

```text
光学单位射线 = normalize([undistort(u,v).x, undistort(u,v).y, 1])
ray_ned = R_ned_body(q) * R_body_camera * 光学单位射线
pitch = atan2(-ray_ned.z, hypot(ray_ned.x, ray_ned.y))   # 向上正，[-π/2,π/2]
yaw   = atan2(ray_ned.y, ray_ned.x)                     # 北=0，东=+π/2，[-π,π]
```

这些是**目标方向角**，不是机体 Euler pitch/yaw，也不是在像素角上直接加飞机姿态。相机居中朝上、机体水平时，pitch=+π/2，yaw 无定义，因此 `yaw=0, yaw_valid=false`（0 为数值占位）；使用方位角前应检查 `yaw_valid`。

默认旋转矩阵行优先展开：`[0,1,0, 1,0,0, 0,0,-1]`。改变安装时修改此矩阵；程序检查正交性和行列式 +1。这里视线采用相机光心与飞机原点重合的近似：仅凭一个单目像素和姿态无法补偿安装平移引起的近距离视差。若要求精确换算到机体原点，还需要目标距离和相机平移，不能靠一个旋转矩阵解决。

控制端读取规则：

1. 检查消息时间戳是否仍新鲜；输入断流时没有新结果。
2. 检查 `detected || predicted`，需要确认时再检查 `confirmed`。detected 表示当前真实匹配；predicted 表示无实测的短时预测，两者互斥。
3. 检查 `bearing_valid`；使用 yaw 前额外检查 `yaw_valid`。无标定/无姿态时角度为 NaN，缺姿态还有 `attitude_valid=false`。
4. 只有 `detected=false && predicted=false` 才表示当前无目标，此时 confirmed/bearing_valid/yaw_valid=false、pitch/yaw=NaN，应清除旧结果。预测也会发布当前图像时刻的角度，缺姿态仍不发布有效角度。

这是不兼容的接口变更：Target 新增 predicted 字段，旧数组类型已移除。订阅端需要更换消息类型并重新编译；建议使用干净的构建工作空间。完整定义与订阅示例见 [识别包 README](src/target_bearing/README.md#7-输出消息完整定义)。

## 姿态与时间戳

ROS 四元数消息按字段赋值 `x,y,z,w`。PX4 `VehicleAttitude.q` 通常是 `[w,x,y,z]`，需要重排字段；必须确认桥接后的旋转仍是 FRD→NED。MAVROS 常见 ENU/FLU 姿态不能直接接本话题。若只有 roll/pitch/yaw，应先按 NED/FRD 的 `Rz(yaw)*Ry(pitch)*Rx(roll)` 转四元数。

图像与姿态时间戳必须属于同一个 ROS 时钟。不能直接把 PX4 上电微秒时间当 Unix 时间；负责 PX4 通信的节点需要做时钟转换。姿态缓存保留最多 500 个样本，时间包围时做最短弧 SLERP，端点外只在 YAML 容差内用最近样本，不外推。姿态时间误差仅在内部检查，不作为目标消息字段输出。

可选相机节点用**读完图像时的主机时间**，不是硬件曝光时间。快速机动时应优先采用带硬件/驱动曝光时间戳的上游驱动；或测量采集延迟后调整 `timestamp_offset_ms`。滤波按图像时间差更新；预测角度用当前图像时刻的姿态计算。输入断流时不定时补发结果。

## 标定与识别范围

默认已写入 2026-09-17 用户提供的 352×288 实测内参和畸变，`calibration.confirmed=true`；更换相机或成像模式后需重新标定，也可发布有效 CameraInfo。CameraInfo 一旦收到就优先；格式错误时不会悄悄退回另一套内参。支持 plumb_bob/rational_polynomial，不支持鱼眼 equidistant、非零 ROI/binning，也不要把已去畸变图像配上原始 D。若用去畸变图，应提供该图的有效 K 和零 D。

默认背景为天空。检测支持各种连通造型，不限定目标颜色；默认关闭圆度、实心度筛选和开运算，保留细长分支；整体旋转外接矩形长短边比超过 6:1 时排除，并要求一定的局部背景色差与边界证据。圆形目标也使用同一流程。

当前处理步骤：3×3 中值滤波 → 多通道 Canny → 3×3 闭运算与轮廓层级提取 → 估计候选周围一圈天空的各通道颜色中值 → 局部背景差分与蓝天相似像素抑制 → 连通区域提取 → 面积、长宽比和边界证据筛选 → 云状候选的额外锐利边缘筛选 → 重复框/内嵌框/外侧相似小碎片抑制 → 质心卡尔曼滤波/短时预测 → 测角。外层云轮廓被过滤后，仍继续检查其内部的独立目标；外层目标已接受时跳过其内部孔洞，避免重复输出。

默认关闭强制天空场景门槛（`detector.sky_scene_gate=false`），非天空背景和纯云背景仍可检测，不会因全图/外围/候选周围的天空占比而拒绝目标。蓝天相似像素过滤、云干扰抑制和狭长形状过滤仍然启用。严格场景模式仅作为可选配置保留，`scene_*` 占比参数在开关为 false 时均不生效。

局部分割不要求接近某一种前景平均色，所以连在一起的不同颜色目标段可以保留。可调 HSV 蓝天先验兼容深蓝/浅蓝：只有偏蓝且与局部背景色差小于 32 的像素被额外排除，不直接删除所有蓝色目标。关闭 `sky_prior_enabled` 不会关闭天空场景门槛。颜色规则不能完全区分真实天空与蓝墙/天空照片；大目标遮住大量天空也可能不满足场景门槛，需按实际调整。

白色/浅灰色占比高的候选额外要求锐利轮廓，以抑制软边云团，并保留边缘清楚的白球。`sky_*`、`cloud_*` 参数和开关均在 YAML 中有注释；详细指标见识别包 README。锐利云块仍可能误检，模糊白球或与天空同色的蓝球仍可能漏检。

默认分数为 `0.65 × min(平均前景背景色差 / 60, 1) + 0.35 × 边界证据比例`。边界证据比例指分割出的边界附近具有原始 Canny 边缘的比例；既包含外边缘，也包含孔洞边缘。它减少没有清晰边界的噪声区域，却不能可靠区分云、鸟与目标。阈值、权重与可选形状筛选均在 YAML 中。

跨帧关联结合质心位置、等效直径变化、前景平均颜色与外接框重叠程度，尺寸变化门槛放宽以允许异形目标转动。内部保留候选，只跟踪并发布一个最终选中目标，不建立所有目标的永久 ID，也不根据飞机姿态补偿图像运动。默认使用恒速卡尔曼平滑中心，已确认轨迹最多补 24 个漏检帧，且距最后实测不超过 200 ms。限期内恢复匹配保留确认状态；超限则清除并重新确认。参数位于 tracking，关闭 kalman_enabled 后恢复原始质心且不补帧。目标被遮挡后断成不相连的几块时可能形成多个内部候选，程序不会强行把它们合并成一个目标；两个目标相接时也可能被当作同一区域。

它是传统外观检测，不是语义分类。云块、鸟或其他有对比的物体可能误检；与天空同色、低对比、只有几个像素宽的目标可能漏检。需要天空实拍素材验证识别精度。

默认按 IoU≥0.30 过滤重叠框，按覆盖率≥60% 排除被大框覆盖的小框，并过滤紧贴大框外侧且颜色相近的小碎片。筛选发生在跟踪与消息发布之前，保留框的质心和大小不变。真正嵌在大框内或紧邻大框的同色小目标也可能被误删；`suppress_duplicates`、`duplicate_*`、`fragment_*` 均可在 YAML 调整，详细规则见识别包 README。

352×288 / YUYV / 120FPS 是当前板端性能起点。更高分辨率有利于远小目标，但增加 USB/解码/检测开销。提高采集尺寸时同步提高 processing.width 并调整基于处理像素的 min_area、rope_open_kernel 等。HDMI 通常只需 30Hz，测角输出频率独立。

异形版本在当前室内画面采集约 120FPS，处理约 90~106FPS；天空场景的实际速度与候选数量有关，不保证每帧均处理。更多线程不一定更快，板端保留 processing.opencv_threads=2。验证细节见 `VALIDATION.md`。

结果图默认只绘制已确认轨迹的一个方框和滤波中心十字，实测为绿色、短时预测为橙色。左上角显示实际识别 FPS（每 0.5 秒更新）以及最终 pitch/yaw（度），默认隐藏缺姿态等状态文字。缺姿态但标定有效时，仅画面按飞机 roll/pitch/yaw=0 估算角度；ROS 消息仍保留姿态缺失、角度无效及 NaN，不会把估算值发给控制端。无锁定/无标定时角度为 `--`，竖直射线的 yaw 占位值显示为 `0.0`。配置见 `overlay` 参数组。

## HDMI 和开机自启

HDMI 包在已有图形桌面上显示全屏图像，物理模拟制式/PAL/NTSC 由外部转换器决定。`mode` 是真实 xrandr 输出模式；`width/height` 是软件画布，二者不同。默认保留现有输出模式并适配桌面尺寸。断流后显示 WAITING FOR FRESH IMAGE。

板端自动登录沿用此前 LightDM/XFCE 设置。已安装 `deploy/` 中的服务和桌面自启，当前使用 `target-ros.service`；更名前的工作空间及早期自启备份保存在板端 `~/sky-ros2-before-target-*/`，本次更名前的服务和桌面自启文件保存在 `~/sky-ros2/deploy/backup/`。不要同时开启旧预览和新的 USB 节点，否则抢占摄像头。自动运行脚本默认 camera:=true；接入外部图像源时，将 `deploy/run-ros.sh` 改为 camera:=false 后重启服务。

```bash
systemctl --user status target-ros.service
systemctl --user restart target-ros.service   # 修改 YAML 后
tail -f ~/sky-ros2/runtime.log
# 手动调试前停止自启服务，释放相机
systemctl --user stop target-ros.service
```

## 验证

```bash
source /opt/ros/humble/setup.bash
cd ~/sky-ros2 && source install/setup.bash
colcon test --event-handlers console_direct+
colcon test-result --verbose
python3 tools/integration_test.py
```

核心测试覆盖坐标轴符号、机体 yaw 旋转、垂直射线、四元数插值/符号、过时姿态、非法配置、9 种颜色、噪声、可选去绳和丢失目标。异形测试覆盖 8 种造型 × 9 种颜色，以及多色连接、天空渐变、噪声、连续平移旋转、面积质心与不同颜色目标的关联。蓝天/云测试覆盖深蓝、中蓝、浅蓝天空下的九色目标、软边云抑制、云旁白球、云轮廓内部目标、蓝色相似背景、全云背景及轻微模糊白球。新增 kalman_test 验证质心抖动降低、运动预测、补帧限制和重置。集成测试启动真实 ROS C++ 节点，用隔离测试话题验证消息、实测/预测测角与缺姿态处理。

`build/target_bearing/irregular_test /tmp/irregular-examples.png` 可生成合成造型的检测示例图。测试示例图的绿色十字是区域质心，环形/U 形的十字可以落在天空区域；正式标注图默认仅画锁定目标的质心十字。

可选离线线程基准（使用代码默认检测参数；只测核心算法，不包含 ROS 与 HDMI）：

```bash
g++ -O2 -std=c++17 -I src/target_bearing/include tools/benchmark_core.cpp \
  -L build/target_bearing -ltarget_core $(pkg-config --cflags --libs opencv4) -o /tmp/target-benchmark
LD_LIBRARY_PATH=$PWD/build/target_bearing:$LD_LIBRARY_PATH /tmp/target-benchmark /path/to/image.png
```
