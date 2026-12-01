# target_hdmi：ROS 图像的 HDMI 全屏显示

本包基于 ROS 2 Humble、C++17、OpenCV HighGUI。它订阅 ROS 图像，将最新帧等比例缩放、加黑边，并显示到 Linux 图形桌面的全屏窗口；系统显示驱动再将桌面画面输出到 HDMI。

锁定目标框、识别 FPS 和角度由 [target_bearing](../target_bearing/README.md) 事先画在图像上。默认只显示已确认轨迹的方框和滤波/预测中心十字：实测为绿色，短时预测为橙色，不画其他候选和编号。target_hdmi 不进行目标识别、不订阅目标消息或飞机姿态，也不需要相机标定；它可以显示其他节点发布的兼容 Image。

## 1. 数据流与节点

| ROS 包 | 可执行程序 | 默认 ROS 节点名 | 窗口名称 |
|---|---|---|---|
| `target_hdmi` | `hdmi_node` | `target_hdmi` | `Target HDMI` |

```text
target_bearing 或其他图像节点
    │ /target/annotated，sensor_msgs/msg/Image
    ▼
target_hdmi：最新帧 → 新鲜度检查 → 等比缩放 → 居中黑边
    ▼
OpenCV 全屏窗口 → Linux 桌面/显示驱动
    ▼
香橙派 HDMI → 外部 HDMI 转模拟转换器 → 模拟图传
```

当前实现通过桌面窗口显示，依赖图形会话；没有直接操作 DRM/KMS 或 framebuffer，也没有向 HDMI 口发送 ROS 消息。PAL/NTSC 等模拟制式由外部转换器控制，本程序没有相关控制接口。

## 2. ROS 消息接口

| 方向 | 默认话题 | 完整消息类型 | QoS |
|---|---|---|---|
| 输入 | `/target/annotated` | `sensor_msgs/msg/Image` | SensorDataQoS：best effort、volatile、keep last 1 |

没有图像或目标结果输出话题，没有自定义消息，也没有运行时切换画面的服务。话题名由 `target_hdmi.ros__parameters.topic` 配置。

Image 的字段：

```text
std_msgs/Header header
uint32 height
uint32 width
string encoding
uint8 is_bigendian
uint32 step
uint8[] data
```

| 字段 | 用法 |
|---|---|
| `header.stamp` | 用于判断图像是否过期，必须与显示节点的 ROS 时钟一致 |
| `header.frame_id` | 随图像传入，不用于坐标变换或显示位置计算 |
| `height/width` | 输入尺寸，可与屏幕尺寸不同 |
| `encoding` | 推荐 `bgr8`；使用 cv_bridge 转成 BGR |
| `step/data/is_bigendian` | 应与编码、尺寸匹配，由 cv_bridge 解释 |

`std_msgs/msg/Header` 包含 `builtin_interfaces/msg/Time stamp` 与 `string frame_id`；Time 为 `int32 sec`、`uint32 nanosec`。本节点不直接接收 `sensor_msgs/msg/CompressedImage`、JPEG 字节流或裸 YUYV 数据，需先转成标准 Image。

配套识别节点发布的是处理分辨率下的 bgr8 标注图，保留原图时间戳和相机 frame_id。目标角度由识别包通过 target_bearing/msg/Target 单目标消息独立发布。HDMI 节点只订阅 Image，不读取目标消息，也不重新绘制检测框或质心。

## 3. 每次显示循环如何工作

1. 执行 ROS 回调，将收到的最新 Image 保存下来，并记录主机接收时刻。队列深度 1，避免旧图积压。
2. 检查图像是否新鲜。默认超过 0.5 秒未收到新图，或图像 header.stamp 距当前 ROS 时间超过 0.5 秒，都视为过期；未来时间超过 0.1 秒也视为异常。
3. 有新图或新鲜度状态变化时，创建黑色画布，通过 cv_bridge 得到 bgr8 图像。
4. 按下式计算缩放比例，将图像完整放入画布中央，保持原始比例，不拉伸、不主动裁剪：

   ```text
   scale = min((画布宽-2*margin)/图像宽, (画布高-2*margin)/图像高)
   ```

5. 调用 `cv::imshow("Target HDMI", canvas)` 更新窗口，`cv::waitKey(1)` 处理窗口事件。
6. 按配置 fps 控制循环频率；没有新帧和状态变化时沿用已有画面。

过期/尚无图像时显示黑底 `WAITING FOR FRESH IMAGE`，不持续展示过期目标。图像转换失败时记录错误并进入等待提示。识别包默认隐藏缺姿态/缺标定等状态文字；启用其 `overlay.show_status` 后才会画出 `CALIBRATION_REQUIRED` 等状态，这不属于 HDMI 故障。

实测和短时预测的框、十字、角度均由识别节点绘制，预测过期后消失。缺姿态且标定有效时，识别包默认在画面上按飞机零姿态计算预览角度，ROS 角度仍无效。画面 FPS 是实际识别帧率，默认每 0.5 秒更新；它与图像发布或 HDMI 刷新率不同。无锁定目标或无法计算的角度显示 `--`；竖直视线的 yaw 按占位值显示 `0.0`。

强制天空场景门槛默认关闭。仅手动启用该门槛且设置 overlay.show_status=true 后，画面可能显示 `NON_SKY_SCENE`，此时表示识别包的天空背景门槛未通过：继续显示实时图像，但不输出目标框，并清除旧锁定。这是识别逻辑的状态，不是 HDMI 故障；相关配置为识别包的 `detector.sky_scene_gate` 和 `scene_*` 参数。

按 Esc 会退出显示节点。通过配套 launch 运行时，任一管线节点退出会触发整个 launch 关闭；板端用户服务设置了 Restart=always，因此通常会再启动。需要持久停止，应使用 `systemctl --user stop target-ros.service`。

## 4. 软件画布与物理 HDMI 模式

统一配置文件位于另一个包的 [target.yaml](../target_bearing/config/target.yaml)：

```yaml
target_hdmi:
  ros__parameters:
    topic: /target/annotated
    width: 800
    height: 600
    fullscreen: true
    fit_screen: true
    margin: 20
    fps: 30.0
    stale_seconds: 0.5
    output: HDMI-1
    mode: ""
    rate: ""
    opencv_threads: 1
```

| 参数 | 默认值 | 实际作用 |
|---|---|---|
| `topic` | `/target/annotated` | 图像输入话题 |
| `width/height` | 800/600 | 软件画布尺寸，不等同于 HDMI 输出模式 |
| `fullscreen` | true | 将窗口设置为全屏 |
| `fit_screen` | true | 全屏时通过 xrandr 查询当前桌面尺寸，成功后覆盖画布 width/height |
| `margin` | 20 | 画布四周最小黑边，单位为画布像素；长宽比不同会额外产生黑边 |
| `fps` | 30.0 | 软件显示循环频率，不是 HDMI 接口的物理刷新率 |
| `stale_seconds` | 0.5 | 收图超时及图像时间戳最大年龄，秒 |
| `output` | `HDMI-1` | 调用 xrandr 切换模式时使用的输出接口名 |
| `mode` | 空字符串 | 非空时设置物理输出分辨率；空则沿用系统现有模式 |
| `rate` | 空字符串 | 非空时设置物理输出刷新率，必须同时指定 mode |
| `opencv_threads` | 1 | OpenCV 内部线程数 |

例如 mode="800x600"、rate="60"，启动时执行等效操作：

```bash
xrandr --output HDMI-1 --mode 800x600 --rate 60
```

实际代码通过参数数组调用 xrandr，不将配置拼成 shell 命令。模式必须由系统支持；设置失败时节点报错退出。当前 mode/rate 默认留空，不主动切换物理模式。

当 fullscreen=true、fit_screen=true，软件会使用 `xrandr --current` 中的当前桌面尺寸。修改 width/height 不一定改变画布，因为它们会被查询值覆盖。要改变物理输出应设置 mode/rate；要固定软件画布则设置 fit_screen=false。

当前按单屏桌面设计。output 参数用于模式切换，不提供多显示器窗口定位；fit_screen 查询的是整体桌面尺寸。全屏窗口所在桌面通过系统显示配置输出到 HDMI。

采集帧率、识别处理帧率、标注图像发布帧率、显示循环频率、物理 HDMI 刷新率是不同参数。举例：识别图像每秒更新 30 张、HDMI 为 60Hz 时，系统会在没有新图时继续显示已有画面。提高 HDMI 显示 fps 不会提高识别或采集速度。

## 5. 图形环境和自动启动

目标板使用 LightDM 自动登录 XFCE。桌面自启文件启动工作空间中的 `deploy/start-ros-desktop.sh`，该脚本：

1. 获取 DISPLAY（默认回退 :0.0）和 XAUTHORITY（默认回退 ~/.Xauthority）。
2. 将 DISPLAY、XAUTHORITY、DBUS_SESSION_BUS_ADDRESS 导入 systemd 用户环境。
3. 执行 xset 关闭屏保、自动黑屏和显示省电。
4. 启动 `target-ros.service`，由服务运行采集、识别和 HDMI 显示的 launch。

相关部署文件在工作空间 [deploy](../../deploy) 中。服务默认读取源码目录的 target.yaml，Restart=always，退出后间隔 3 秒重启，日志追加到 `~/sky-ros2/runtime.log`。用户主动 stop 后不会自动重启，下一次桌面登录会重新触发自启。

该方案依赖现有桌面会话，普通 SSH shell 里只有 ROS 环境还不足以显示窗口；DISPLAY/XAUTHORITY 必须指向可访问的图形会话。

## 6. 编译和运行

工作空间已装 ROS 2 Humble、cv_bridge、OpenCV 时：

```bash
source /opt/ros/humble/setup.bash
cd ~/sky-ros2
colcon build --packages-select target_hdmi --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

单独运行显示节点（需要另一个节点发布图像）：

```bash
export DISPLAY=:0.0
export XAUTHORITY=$HOME/.Xauthority
ros2 run target_hdmi hdmi_node --ros-args \
  --params-file ~/sky-ros2/src/target_bearing/config/target.yaml
```

也可以在没有统一 YAML 的情况下单独指定话题并使用默认显示参数：

```bash
ros2 run target_hdmi hdmi_node --ros-args -p topic:=/camera/image_raw
```

本包不依赖 target_bearing 的自定义消息；只有上面的统一 YAML 路径及联合 launch 由配套工作空间提供。

运行完整管线：

```bash
ros2 launch target_bearing target.launch.py camera:=true hdmi:=true
```

先停止已有自启服务再手动运行，避免出现两个窗口和相机占用冲突：

```bash
systemctl --user stop target-ros.service
# 修改配置后恢复正式管线
systemctl --user restart target-ros.service
systemctl --user status target-ros.service
tail -f ~/sky-ros2/runtime.log
```

参数启动时只读，修改后重启节点或服务生效。

## 7. 排查显示问题

| 现象 | 检查方向 |
|---|---|
| 一直 WAITING FOR FRESH IMAGE | 话题名、Image 消息类型、QoS、发布是否持续、图像时间戳与主机时钟 |
| 窗口打不开 | 图形桌面是否启动、DISPLAY/XAUTHORITY 是否正确、OpenCV 是否带 GUI 支持 |
| 修改 width/height 没有效果 | fullscreen 与 fit_screen 同为 true 时会按桌面尺寸覆盖 |
| 图像变形或被转换器裁边 | 软件保持比例；检查物理输出模式、转换器比例设置，必要时增加 margin |
| 设置 mode 后退出 | 用 xrandr 检查接口名、连接状态及支持的模式 |
| 画面出现 CALIBRATION_REQUIRED | 图像已送达；需处理识别包的相机标定，不是 HDMI 图像接收异常 |
| Esc 后又启动 | 联合 launch 和用户服务的重启行为；用 systemctl stop 持久停止当前会话中的服务 |

在目标板图形会话环境中可以检查：

```bash
xrandr --current
ros2 topic info /target/annotated --verbose
ros2 node info /target_hdmi
```

此前软件截图已确认全屏、居中和黑边正常，但 xrandr 当时仍报告 HDMI-1 disconnected，逻辑桌面为 1024×768。软件窗口正常不能证明转换器、模拟制式和图传接收端正常；物理链路尚需实际连接验证。此记录是此前测试结果，不代表每次启动时的实时硬件状态。
