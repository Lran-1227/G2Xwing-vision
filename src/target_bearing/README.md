# target_bearing：目标识别、跟踪与 NED 测角

本包基于 ROS 2 Humble、C++17 和 OpenCV。它接收图像、飞机姿态和相机标定，检测天空背景下的目标，输出目标在北东地坐标系中的 pitch、yaw 及实测/预测标志，并发布标注图像。

当前默认适配圆形和异形目标。以整个前景区域的面积质心作为测量，测角使用其卡尔曼滤波或短时预测结果，允许质心落在孔洞或天空中，不增加内部瞄准点逻辑。

本包不读取 PX4 串口，不发送飞行控制指令，不估计目标距离，也不统计撞破数量。飞控通信和控制算法由外部节点负责。HDMI 显示由另一个包 [target_hdmi](../target_hdmi/README.md) 负责。

## 1. 程序与数据流

| 可执行程序 | 默认 ROS 节点名 | 功能 |
|---|---|---|
| `bearing_node` | `target_bearing` | 识别、关联跟踪、测角、发布结果和标注图 |
| `camera_node` | `target_camera` | 可选 USB 图像源；已有外部图像话题时不启动 |

```mermaid
flowchart TD
    A[USB 相机或外部图像节点] -->|sensor_msgs/msg/Image| B[target_bearing]
    C[外部飞控通信节点] -->|geometry_msgs/msg/QuaternionStamped| B
    D[CameraInfo 或 YAML 标定] --> B
    B -->|target_bearing/msg/Target| E[外部控制算法]
    B -->|sensor_msgs/msg/Image| F[target_hdmi]
```

## 2. 话题接口与 QoS

名称均可在 [config/target.yaml](config/target.yaml) 中修改。

| 方向（相对 bearing_node） | 默认话题 | 完整消息类型 | QoS 队列深度 |
|---|---|---|---:|
| 输入 | `/camera/image_raw` | `sensor_msgs/msg/Image` | 1 |
| 输入 | `/aircraft/attitude_ned` | `geometry_msgs/msg/QuaternionStamped` | 100 |
| 可选输入 | `/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | 1 |
| 输出 | `/target/bearings` | `target_bearing/msg/Target` | 1 |
| 输出 | `/target/annotated` | `sensor_msgs/msg/Image` | 1 |

上述接口都使用 `rclcpp::SensorDataQoS()`：best effort、volatile、keep last。订阅输出时也应使用兼容的 best effort QoS；默认 reliable 订阅无法匹配当前的 best effort 发布者。CameraInfo 建议持续发布，不能依赖订阅前只发布过一次的消息。

`target_camera` 发布 `/camera/image_raw`，同样使用深度 1 的 SensorDataQoS。它不发布 CameraInfo，不会自动完成相机标定。

## 3. 输入消息的要求

### 3.1 图像：sensor_msgs/msg/Image

消息字段：

```text
std_msgs/Header header
uint32 height
uint32 width
string encoding
uint8 is_bigendian
uint32 step
uint8[] data
```

| 字段 | 本包要求 |
|---|---|
| `header.stamp` | 图像对应时刻；必须与飞机姿态处于同一个 ROS 时钟基准 |
| `header.frame_id` | 相机光学系名称，包内采集节点默认 `camera_optical` |
| `width`、`height` | 原始输入图像的实际尺寸 |
| `encoding` | 推荐 `bgr8`；内部通过 cv_bridge 转成 BGR |
| `step`、`data` | 与编码和尺寸匹配的行步长及像素数据 |

输入类型不是 `sensor_msgs/msg/CompressedImage`。上游若发布压缩图像，应先解码为 Image。相机采集格式 YUYV/MJPG 是 USB/V4L2 层的格式，不是这里的 ROS 图像编码；包内 camera_node 发布的是已经解码的 `bgr8`。

包内采集节点默认请求 `/dev/video0`、352×288、YUYV、120 FPS、6 ms 手动曝光。图像时间戳采用“读取完成时的主机 ROS 时间 + timestamp_offset_ms”，不是硬件曝光时间。需要更准确的快速机动测角时，应使用准确曝光时间戳，或测量采集延迟后设置补偿。

### 3.2 姿态：geometry_msgs/msg/QuaternionStamped

```text
std_msgs/Header header
geometry_msgs/Quaternion quaternion
```

其中 Quaternion 的字段都是 `float64`：`x`、`y`、`z`、`w`。

必须提供将**机体 FRD 向量旋转到 NED**的四元数：

```text
v_ned = R(q) * v_body_frd

FRD：x 前，y 右，z 下
NED：x 北，y 东，z 地
```

- `header.frame_id` 默认必须等于 `ned`，可用 `geometry.attitude_frame` 修改检查值；这只是名称检查，不会自动转换坐标系。
- `header.stamp` 是姿态对应时刻，而不是随意填写的发送时刻。
- 四元数会归一化；零长度、非有限数和非正时间戳会被拒绝。
- 若上游数组顺序是 `[w,x,y,z]`，必须按消息的命名字段重排赋值。
- ENU/FLU 姿态必须先转换，不能只将 frame_id 改成 `ned`。
- 飞控上电微秒时间不能直接当 ROS 主机时间，应由通信节点转换到同一时间基准。

本节点不直接订阅 Euler 角、`sensor_msgs/msg/Imu`、`nav_msgs/msg/Odometry` 或 PX4 原生消息。使用这些上游接口时，需要通信/适配节点发布上述 QuaternionStamped。

### 3.3 标定：sensor_msgs/msg/CameraInfo 或 YAML

CameraInfo 中实际使用的字段：

| 字段 | 类型 | 用途与要求 |
|---|---|---|
| `header` | `std_msgs/msg/Header` | frame_id 必须与图像一致；标定作为固定相机模型缓存，不要求每帧 stamp 相等 |
| `width`、`height` | `uint32` | 必须与输入图像尺寸一致 |
| `k` | `float64[9]` | 行优先 3×3 相机内参；fx、fy 必须大于 0 |
| `d` | `float64[]` | OpenCV 畸变系数，当前接受长度 4、5、8、12、14 |
| `distortion_model` | `string` | 接受 `plumb_bob` 或 `rational_polynomial` |
| `binning_x`、`binning_y` | `uint32` | 当前只接受 0 或 1 |
| `roi` | `sensor_msgs/msg/RegionOfInterest` | x_offset、y_offset、width、height 必须为 0 |

CameraInfo 的 `r`、`p` 没有用于本节点的投影计算。鱼眼 `equidistant` 模型不支持。对已去畸变图像，应提供其对应的有效 K 和零 D，不能再次使用原始镜头的畸变参数。

标定来源的优先顺序：

1. `calibration.use_camera_info=true` 且已经收到 CameraInfo：优先使用该消息；消息无效时不会悄悄切换到另一套 YAML 内参。
2. 没有收到 CameraInfo，或关闭其使用：采用 YAML，但必须 `calibration.confirmed=true`。

YAML 参数为：

```yaml
calibration:
  use_camera_info: true
  confirmed: true
  width: 352
  height: 288
  intrinsics: [240.206974, 260.153311, 164.506803, 139.933197] # [fx,fy,cx,cy]
  distortion: [0.131515, -0.261911, 0.000206, 0.000524, 0.155154] # [k1,k2,p1,p2,k3]
```

`confirmed=true` 仅表示确认填写的数据可用，不会自动标定。YAML 的 width/height 是内参对应的原始图像尺寸；输入等比例变化时会调整内参，改变宽高比、裁剪或改变成像范围后不能直接沿用。

## 4. 每帧识别流程

### 4.1 最新帧处理与时间同步

图像回调保存最新帧，独立处理线程取图，忙碌期间的中间帧可被覆盖，从而避免延迟积累。姿态按时间排序缓存，最多 500 个样本。

- 图像时刻被两个姿态包围时，做最短弧四元数球面插值；近似相同时用归一化线性插值。
- 图像位于缓存端点外时，只在容差内使用最近样本，不外推姿态。
- 默认 `attitude_tolerance_ms=50`；插值时要求两端样本距离图像时刻都在容差内。
- 默认 `wait_for_attitude_ms=0`，不额外等待晚到姿态；允许按配置增加等待时间。
- 零时间戳、早于当前时间超过 200 ms，或晚于当前时间超过 50 ms 的图像，输出 `STALE_OR_INVALID_IMAGE_TIMESTAMP` 并清空跟踪。后两项分别由 max_image_age_ms 和 attitude_tolerance_ms 决定。
- 图像时间倒退、重复，或相邻处理帧间隔超过 `tracking.reset_gap_ms=250`，先清空关联，再处理当前图像。

姿态和标定缺失时仍进行检测，只将角度标记为无效。输入完全断流时没有新结果；控制端必须自行检查结果时间戳。图像格式转换等异常会记录错误，也可能不产生该帧结果。

### 4.2 降噪与粗轮廓

将输入转为 BGR，按 `processing.width` 等比例缩小，默认 352，只缩小不放大。后续检测的像素参数都基于这个处理尺寸。

**默认关闭强制天空场景门槛**（`sky_scene_gate=false`），非天空背景和纯云背景仍可检测，不再按蓝天占比整帧拒绝或清除锁定。蓝天相似像素过滤、云干扰抑制和形状筛选继续生效。

以下是保留的可选严格模式，仅手动设置 `sky_scene_gate=true` 时生效：3×3 中值降噪后先检查天空场景，通过后才提取目标轮廓：全图蓝色像素至少 5%；外围带内蓝色至少 5%、蓝色或云状白灰色合计至少 75%。外围带宽为图像短边的 10%。这样避免仅凭画面中央的蓝色物体就进入识别流程。候选提取后，其局部背景环还要求至少 70% 为蓝色或云状白灰色。

启用严格模式后，全局门槛失败时立即清除关联和确认计数，发布 `detected=false`、`confirmed=false`，内部状态为 `NON_SKY_SCENE`，标注图像继续发布；仅 overlay.show_status=true 时在图像上显示该状态。恢复天空背景后需重新累计确认帧数。仅候选局部背景不合格时丢弃该候选，其余候选继续处理。

严格模式允许部分云层，但**没有蓝天证据的纯云/阴天画面也会被拒绝**，用于减少白墙等室内背景误检。近距离目标遮住大量天空也可能触发门槛，可按需要降低占比。蓝墙、蓝色幕布或天空照片仍可能满足颜色条件；这是颜色背景门槛，不能保证语义上识别室内/室外。默认配置已关闭此模式。

| detector 参数 | 默认值 | 含义 |
|---|---:|---|
| `sky_scene_gate` | false | 默认不限制场景；true 可手动启用严格天空背景条件 |
| `scene_min_blue_fraction` | 0.05 | 全图最低蓝色占比 |
| `scene_border_fraction` | 0.10 | 外围带宽相对于图像短边的比例，范围 (0,0.5) |
| `scene_min_border_blue_fraction` | 0.05 | 外围带最低蓝色占比 |
| `scene_min_border_sky_fraction` | 0.75 | 外围带内蓝色或云状白灰色的最低合计占比 |
| `scene_min_local_sky_fraction` | 0.70 | 候选背景环内蓝色或云状白灰色的最低合计占比 |

蓝色范围复用 `sky_h_min/max`、`sky_s_min`、`sky_v_min`；云状白灰色范围复用 `cloud_s_max`、`cloud_v_min`。`sky_scene_gate` 与像素分割的 `sky_prior_enabled`、候选去云的 `cloud_filter_enabled` 是独立开关，关闭后两者不会关闭场景门槛。

执行 3×3 中值滤波、多通道 Canny（默认 25/60）、3×3 椭圆核闭运算和轮廓层级提取。多通道边缘利用颜色变化，不限定目标色相。先排除很小的粗轮廓，再分别填充粗轮廓，做后续局部分割。

按 Canny 边缘的内外成对层级处理外侧轮廓；外层候选被过滤后，继续检查其中的独立内层轮廓，使目标位于云块前方时仍有机会被找到。外层已输出目标时，不再重复输出它的内部孔洞。云与目标的边缘相连、断裂或彼此遮挡时仍可能合并/漏检。

### 4.3 局部天空背景分割

对每个粗候选，取周围一圈背景，用 B、G、R 各通道的中值估计局部天空颜色。候选内部每个像素与背景的最大通道差达到 `min_contrast=16` 时，保留为前景，再做小闭运算和 8 邻域连通区域提取。

分割阶段额外使用蓝天先验（与可选场景门槛独立）：在 HSV 中覆盖深蓝、浅蓝和偏青蓝，但只有同时与局部背景色差小于 `sky_color_tolerance=32` 的蓝色像素才被当成天空排除。亮度不设上限，不把所有蓝色一律删掉；明显区别于周围天空的蓝色目标仍可保留。与天空十分相似的蓝色目标更容易漏检，可以降低色差容差或关闭像素先验；这不会关闭前述天空场景门槛。

分割依据是“区别于局部背景”，不要求前景接近同一个平均颜色，因此同一造型中相连的不同颜色部分可以保留。孔洞中的天空通常被排除出前景面积。不同的断开区域分别作为候选，不进行语义上的强行合并。

默认 `rope_open_kernel=1`，关闭开运算；设置为 3/5/7 等正奇数可恢复，但可能损失细长目标分支。

### 4.4 候选筛选、评分和质心

| 参数 | 默认值 | 含义 |
|---|---:|---|
| `min_area` | 64 | 最小前景像素面积，孔洞不计 |
| `max_area_fraction` | 0.90 | 最大前景面积占整幅处理图像的比例 |
| `min_circularity` | 0 | 关闭圆度筛选 |
| `min_solidity` | 0 | 关闭实心度筛选 |
| `max_aspect` | 6.0 | 最小旋转外接矩形长边/短边的上限；0 为关闭 |
| `min_edge_support` | 0.35 | 前景边界附近有原始 Canny 边缘的最低比例 |
| `min_score` | 0.45 | 最低综合分数 |

默认评分：

```text
score = 0.65 * min(平均前景背景色差 / 60, 1)
      + 0.35 * 边界证据比例
```

默认仅适度排除过于狭长的整体轮廓：旋转外接矩形长短边比超过 6:1 时拒绝，水平、竖直和斜向目标均适用。此限制衡量整体造型，不按分支粗细筛选；环形、U 形、花朵和分叉造型仍可通过。确需识别更长的直条目标时，可提高 `max_aspect` 或设为 0。

背景区分要求也略有提高：像素色差门槛从 12 提到 16，边界支持率从 0.25 提到 0.35，综合分数从 0.40 提到 0.45。低反差、模糊或极细的真实目标也可能被过滤，需要结合赛场实拍调整；这些值不是目标分类概率。

边界证据同时考虑外边缘和孔洞边缘。评分是外观指标，不是识别为目标的概率。权重和归一化尺度可分别通过 contrast_weight、contrast_scale 调整。

### 4.5 蓝天与云干扰参数

普通边缘证据通过后，若候选前景或其外接框中至少 65% 的像素是低饱和、较亮的白/灰色，会进行额外的锐利边缘筛选。检查外接框是为了兼顾云体被提取成偏蓝细边、而内部仍为白色的情况。

对候选局部做一次额外高斯模糊（默认 sigma=1.5 个处理像素），分别计算模糊前后的 3×3 Sobel 最大通道梯度 `G=max通道(|SobelX|+|SobelY|)`。清晰边缘经模糊后明显变弱，原本弥散的云边变化较小。要求 `G原始 > edge_low` 且 `1-G模糊/G原始 >= cloud_min_sharpness`；默认下降至少 25%。至少 60% 的候选边界附近须满足此条件，边界附近允许 3×3 椭圆核的一像素误差。额外模糊和梯度只在疑似云的候选局部计算。

这样主要抑制软边、弥散的云团，同时保留轮廓清楚的白球和浅灰球。该指标是启发式规则，不是云分类器：锐利云块仍可能通过，失焦或运动模糊的白球可能被过滤，不能保证把云与目标完全分开。

以下参数均位于 `target_bearing.ros__parameters.detector`，修改 YAML 后重启服务：

| 参数 | 默认值 | 含义及调整方向 |
|---|---:|---|
| `sky_prior_enabled` | true | 开启蓝天相似像素抑制，false 恢复单纯局部背景差分 |
| `sky_h_min` / `sky_h_max` | 85 / 130 | OpenCV HSV 色相范围，H 为 0～179，相当于常用色相角度的一半 |
| `sky_s_min` | 25 | 蓝天像素饱和度下限，S 为 0～255，降低可覆盖更淡的蓝色 |
| `sky_v_min` | 35 | 蓝天像素亮度下限，V 为 0～255，降低可覆盖更暗的蓝天 |
| `sky_color_tolerance` | 32 | 蓝色像素与局部背景的最大 BGR 通道差小于此值时排除；提高会更容易漏蓝球 |
| `cloud_filter_enabled` | true | 开启云状候选的额外锐利边缘筛选 |
| `cloud_s_max` | 65 | 云状像素饱和度上限，提高会对更多浅色目标进行严格筛选 |
| `cloud_v_min` | 100 | 云状像素亮度下限，降低也会对较暗灰球严格筛选 |
| `cloud_fraction` | 0.65 | 前景或外接框中云状像素占比达到此值才加测锐利边缘 |
| `cloud_blur_sigma` | 1.5 | 额外高斯模糊尺度，单位为处理像素，范围 (0,5] |
| `cloud_min_sharpness` | 0.25 | 额外模糊后梯度的最低下降比例，提高会更严格排除软边，也可能漏模糊白球 |
| `cloud_min_edge_support` | 0.60 | 边界附近满足锐利度的最低比例，白球漏检时可适度降低 |

每个候选输出前景像素的面积质心及等效圆直径 `2*sqrt(前景面积/π)`。质心允许落在天空中；没有内部瞄准点修正；最终选中质心的跨帧滤波与预测见第 5 节。等效直径不是长条目标的长度，也不是实际物理尺寸。

### 4.6 重复框和大框附近小碎片抑制

IoU 定义为两框交集面积除以并集面积。默认 0.30，比旧版 0.70 更积极地过滤重叠候选；大小悬殊时 IoU 可能很小，因此另保留交集/小框面积的覆盖率规则（默认 0.60）。完全不相交时 IoU 为 0，仅可能由外侧碎片规则排除。

全部候选完成颜色、形状、云干扰筛选后，先统一去重，再进行目标关联、选中和发布。不是只隐藏画面上的小框；被排除的候选不会参与最终目标选择。

按框面积从大到小处理，面积相同优先保留评分高的框。一个保留的大框可排除以下候选：

1. 两框交并比 IoU 至少 0.30，按重复框处理。
2. 小框至少 60% 面积被大框覆盖，排除内嵌小框；此规则不要求同色。
3. 对大框外侧的小碎片，同时要求：小框面积不超过大框的 15%；小框至少 60% 落在大框向四周扩展 10 个处理像素的区域内；两者平均 BGR 颜色的最大通道差不超过 35。

已经被排除的框不会再参与抑制其他框。保留候选仍按原有顺序在内部参与关联，最终只发布选中的目标；不合并掩膜、不扩大大框，也不修改原始候选的面积质心或直径；滤波发生在后续关联阶段。

| detector 参数 | 默认值 | 含义与调整方向 |
|---|---:|---|
| `suppress_duplicates` | true | 统一重复框及小碎片筛选开关 |
| `duplicate_iou` | 0.30 | 两框交并比阈值；提高可减少误删重叠独立目标 |
| `duplicate_containment` | 0.60 | 小框被大框/扩展框覆盖的最低比例；提高更保守 |
| `fragment_area_ratio` | 0.15 | 外侧碎片相对大框的最大框面积比例；0 关闭外侧碎片抑制 |
| `fragment_margin_pixels` | 10.0 | 大框向外扩展距离，基于处理分辨率；减小可保留更多近邻小目标 |
| `fragment_color_distance` | 35.0 | 外侧碎片与大目标最大 BGR 平均通道差；减小可减少不同颜色目标被合并判断的情况 |

这种筛选可减少内外层重复轮廓和边缘碎片，但没有真实目标身份信息：真正位于大框内部的小目标，或非常靠近大目标且颜色相同的小目标，也可能被排除。异形目标的框内可能包含较多天空，内嵌筛选仍按矩形覆盖率判断。需要保留这类目标时，可提高覆盖率阈值、减小扩展距离或关闭统一去重；相邻但不满足这些条件的目标仍分别保留为内部候选。

## 5. 多目标选择与锁定切换

### 5.1 多目标选择

所有通过筛选的候选在内部参与选择和关联，消息只发送最终选中的一个目标。

尚无关联目标时，选择以下分数最高的候选：

```text
初选分数 = score - 0.25 * 中心距离 + 0.15 * 相对尺寸
中心距离 = hypot((u-W/2)/W, (v-H/2)/H)
相对尺寸 = 等效直径 / min(W,H)
```

这里 u/v/W/H 都基于处理图像。不是单纯选最大或最居中的目标；单目像素大小也不能直接当作实际距离。

已有关联目标时，不再按初选分数抢占。开启卡尔曼时，距离基准是当前时刻的预测中心，IoU 基准是平移至预测位置的上一实测框；关闭时使用上一实测位置。先进行位置和大小门限检查：

```text
质心距离 < gate_pixels + 0.25 * 上一目标外接框对角线长度
size_ratio_min < 本帧等效直径/上帧等效直径 < size_ratio_max
```

默认 gate_pixels=85、直径比范围为 0.30～3.0。符合条件者中，选择代价最小的候选：

```text
关联代价 = 质心距离/距离门限
         + 0.25 * abs(log(直径比))
         + 0.75 * 归一化平均BGR颜色差
         + 0.35 * (1 - 外接框IoU)
```

颜色差归一化为欧氏距离除以 `255*sqrt(3)`，IoU 是外接框交并比。相关权重均可在 YAML 调整。近距离交叉、遮挡或颜色相似时仍可能串目标；本包没有为所有目标建立永久 ID，也不利用飞机姿态补偿图像中的目标运动。

### 5.2 锁定状态与短时预测

默认开启卡尔曼滤波，状态如下：

| 状态 | detected | predicted | confirmed | 行为 |
|---|---|---|---|---|
| 搜索/失效 | false | false | false | 当前无目标，角度无效 |
| 待确认 | true | false | false | 实测匹配，累计连续确认帧数 |
| 实测锁定 | true | false | true | 实测修正滤波位置并测角 |
| 短时预测 | false | true | true | 沿估计速度外推，保留已有确认状态并测角 |

初选后连续匹配 3 帧才确认。已确认目标漏检时，最多预测 24 个连续处理帧，并且当前图像与最后一次真实匹配的时间差不超过 200 ms，两项限制必须同时满足。预测不会增加确认次数；限期内重新匹配保留 confirmed=true，避免一两帧漏检导致重新确认和闪框。

未确认目标漏检、预测次数/时间超限、预测中心离开图像、启用的严格天空场景门槛失败时，立即清空关联和滤波；下次获取目标重新确认。真实测量再次到来时若距上次实测已超过时间上限，也按新轨迹处理。无效/过期图像、时间倒退/重复、处理间隔超过 reset_gap_ms、相机 frame_id 或图像尺寸变化也重置。没有图像输入时不定时生成预测消息，下游仍需检查消息超时。

缺少标定或姿态不清空视觉轨迹，但实测和预测的 ROS 角度均无效。没有手动锁定/解锁/切换服务，也没有碰撞或目标破裂判定。

关闭 `tracking.kalman_enabled` 后，恢复原始面积质心且不补帧；此时 `detector.max_missed=3` 控制旧关联保留期限，任何漏检都会清零确认计数，第 4 次连续漏检清除旧关联。卡尔曼开启时使用 prediction_max_*，不使用 max_missed。

### 5.3 质心卡尔曼滤波

状态为 `[u,v,du/dt,dv/dt]`，单位为处理图像像素和秒。每帧按图像时间戳差执行恒速预测；预测中心及平移后的上一实测外接框用于关联。匹配成功后，以原始前景面积质心修正状态；原始候选轮廓、面积和质心不被滤波改写。

测角和十字使用修正后的中心，锁定方框按中心偏移平移，框尺寸仍取当前实测；漏检时沿速度移动上次实测框。每帧只有一个四维滤波器，不对整幅图像做运动滤波。测量与预测距离超过 40 个处理像素时，以当前测量重新初始化位置、速度和确认计数，避免旧轨迹拖拽新位置。

实测与预测都先映射回原图、去畸变，再使用**当前图像时刻**的飞机姿态转换至 NED。不会重复上一帧角度，也不会直接平均 yaw，所以没有 ±π 跨界平均的问题。恒速模型仅描述图像运动，不融合飞机角速度；快速转向、突然加速或遮挡时预测仍可能偏离。

参数位于 `target_bearing.ros__parameters.tracking`，启动时读取：

| 参数 | 默认值 | 调整作用 |
|---|---:|---|
| `kalman_enabled` | true | 开启质心滤波及短时预测 |
| `measurement_std_pixels` | 2.0 | 测量噪声标准差；增大更平滑，也更滞后 |
| `acceleration_std_pixels_s2` | 1200.0 | 加速度噪声标准差；增大更快响应运动，平滑减弱 |
| `initial_velocity_std_pixels_s` | 200.0 | 初始速度不确定度；增大加快初始速度学习 |
| `reset_distance_pixels` | 40.0 | 实测与预测差超过此距离，重置滤波并重新确认 |
| `prediction_max_frames` | 24 | 最多连续预测处理帧数；0 表示只平滑、不补帧 |
| `prediction_max_ms` | 200.0 | 距最后一次实测的时间上限；低帧率需相应提高，否则可能只补一帧或不断重置 |
| `reset_gap_ms` | 250.0 | 图像处理间隔超过此值重置轨迹 |

默认 24 帧按相机 120 FPS 配置覆盖 200 ms；处理帧率超过 120 FPS 时需同步提高帧数上限，否则会先触发帧数限制。图像中断时不会主动定时补发；缺少有效姿态或标定时，预测角度仍为无效。

更换处理分辨率时应同比调整像素相关噪声与距离参数。增大预测期限只能延长估算，不会提高真实检测召回率。

## 6. 标定如何用于 NED 测角

先将处理图像的滤波/预测中心映射回输入原始图像坐标，然后调用 `cv::undistortPoints()`，用内参和畸变求得归一化相机坐标。只校正质心点，不对整张图做去畸变重采样。

忽略畸变时，可写为：

```text
x = (u-cx)/fx
y = (v-cy)/fy
ray_camera = normalize([x,y,1])
```

fx/fy 是像素单位焦距，cx/cy 是主点；它们决定像素偏移对应的实际视线角。k1/k2/k3 等径向系数和 p1/p2 切向系数修正镜头畸变。

相机光学系为 x 向图像右、y 向图像下、z 沿光轴。默认相机朝机体 -z，安装矩阵为：

```text
R_body_camera = [0  1  0
                1  0  0
                0  0 -1]
```

YAML 中按行展开为 `[0,1,0, 1,0,0, 0,0,-1]`；程序验证正交性和行列式 +1。

```text
ray_ned = normalize(R_ned_body(q) * R_body_camera * ray_camera)
pitch = atan2(-ray_ned.z, hypot(ray_ned.x,ray_ned.y))
yaw   = atan2(ray_ned.y,ray_ned.x)
```

| 输出 | 单位/约定 |
|---|---|
| pitch | 弧度，向上正，范围 [-π/2, π/2] |
| yaw | 弧度，北=0，东=+π/2，范围 [-π, π] |
| ray_ned | 单位向量，x=北、y=东、z=地 |

相机居中朝上、飞机水平时，中心点 pitch=+π/2；竖直方向没有确定的 yaw。当单位射线水平分量不超过 yaw_epsilon（默认 1e-5）时，yaw=0、yaw_valid=false，pitch 仍有效；ray_ned 仅在内部计算使用。

输出是目标方向角，不是飞机 Euler 角。坐标原点按随飞机平移、方向保持 NED 解释，当前近似相机光心与飞机原点重合；单凭像素和姿态无法补偿相机安装平移，需要距离信息才能精确处理视差。本包不发布 TF。

## 7. 输出消息完整定义

以下为源 .msg 语法；在 ROS 2 CLI 中完整类型名带 `/msg/`。

### 7.1 target_bearing/msg/Target

话题仍为 `/target/bearings`，每帧只发布一个最终选中结果。源文件：[msg/Target.msg](msg/Target.msg)

```text
std_msgs/Header header
bool detected
bool predicted
bool confirmed
bool attitude_valid
bool bearing_valid
bool yaw_valid
float64 pitch
float64 yaw
```

| 字段 | 含义 |
|---|---|
| `header.stamp` | 当前输入图像的原始时间戳，不是发布时刻 |
| `header.frame_id` | 默认 `aircraft_ned`，轴为北/东/地，原点随飞机平移 |
| `detected` | 本帧存在真实匹配，角度使用滤波后的中心；与 predicted 互斥 |
| `predicted` | 本帧无真实匹配，但发布限期内预测；此时 detected=false |
| `confirmed` | 轨迹是否已连续确认；短时预测及限期内重新匹配保持 true |
| `attitude_valid` | 是否取得真实、时间匹配的飞机姿态；画面零姿态预览不算有效姿态 |
| `bearing_valid` | 实测或预测目标具备有效标定和当前姿态，测角可用；预测误差需下游自行考虑 |
| `yaw_valid` | yaw 是否具有确定方向；竖直视线为 false |
| `pitch/yaw` | 目标 NED 方向角，float64 弧度；pitch 向上正，yaw 北为 0、东为 +π/2 |

`std_msgs/msg/Header` 包含 `builtin_interfaces/msg/Time stamp` 和 `string frame_id`；Time 包含 `int32 sec`、`uint32 nanosec`。候选数组、索引、像素坐标、评分、射线及状态字符串均不再作为消息字段发送。

### 7.2 无目标和无效角度

- 无实测也无可用预测：`detected=false`、`predicted=false`、`confirmed=false`、`bearing_valid=false`、`yaw_valid=false`，pitch/yaw 为 NaN。继续发送当前帧结果，以便下游清除旧目标。
- 短时预测：`detected=false`、`predicted=true`、`confirmed=true`；标定和当前姿态有效时，bearing_valid=true，pitch/yaw 为当前时刻预测角度。
- 缺少标定或姿态：仍可选中并确认目标，但 `bearing_valid=false`、`yaw_valid=false`，pitch/yaw 为 NaN；缺姿态另有 `attitude_valid=false`。
- 图像时间无效或超龄：清空跟踪，发送 detected=false、predicted=false，全部有效标志为 false、角度 NaN。
- 有效竖直测角：`bearing_valid=true`、`yaw_valid=false`，pitch 保持有效，yaw 数值为 0。0 是方位角占位值，不表示目标在北方。
- 待确认目标仍可具有有效角度，`confirmed=false`；下游按需要决定是否等待确认。

处理状态原因保留在节点日志和可选画面状态行中，不再附带在目标消息中。输入断流时不会持续发布空消息，下游仍需自行检查时间戳和接收超时。

### 7.3 订阅与接口迁移

订阅使用 SensorDataQoS（best effort、volatile、队列深度 1）。C++ 示例（subscription 需要保存为节点成员）：

```cpp
#include <target_bearing/msg/target.hpp>

subscription_ = create_subscription<target_bearing::msg::Target>(
    "/target/bearings", rclcpp::SensorDataQoS().keep_last(1),
    [this](target_bearing::msg::Target::ConstSharedPtr msg) {
      if (!(msg->detected || msg->predicted) || !msg->confirmed || !msg->bearing_valid) {
        // 清除当前可用目标，不要继续使用上次角度。
        return;
      }
      const double pitch = msg->pitch;
      const double yaw = msg->yaw;
      // 使用前检查消息是否超时；yaw_valid=false 时 yaw=0 只是占位。
      // msg->predicted 区分预测与实测；只接受实测时再检查 detected。
      // 在此交给下游算法处理 pitch/yaw 及 yaw_valid。
    });
```

这是不兼容的接口变更：Target 新增 predicted 字段；所有订阅方都需要重新编译。旧的 TargetArray 数组消息已移除，旧版 Target 元素消息也已改为上述完整结果。订阅方需改为 `target_bearing/msg/Target`，直接读取字段，不再访问数组或选中索引。部署时建议在干净的构建工作空间重新编译本包和所有依赖本接口的包，并重新 source 安装环境；仅重启旧二进制不会更新接口。

### 7.4 标注图像：sensor_msgs/msg/Image

`/target/annotated` 为 bgr8，尺寸是处理缩小图的尺寸，保留输入图像的 stamp 和相机 frame_id。测角时内部将滤波/预测中心映射回原图并去畸变，目标消息只发送角度和有效标志。

默认只给**已确认轨迹**画一个方框和十字：当前实测为绿色（detected=true），短时预测为橙色（predicted=true）。十字位于实际测角使用的滤波/预测中心。其他候选不标注；待确认或预测过期时不画目标框。消息只携带最终选中轨迹。

左上角第一行显示 `FPS`，是实际成功处理图像的频率，每 500 ms 按单调时钟统计更新，不是相机采集 FPS、标注发布 FPS 或 HDMI 刷新率。启动后第一个统计窗口完成前显示 0。第二行显示锁定目标的 `P ... Y ... deg`（pitch/yaw，单位度）；ROS Target 中始终使用弧度。

缺少飞控姿态时，若相机标定有效，**只在画面上**按飞机 roll=0、pitch=0、yaw=0（单位四元数 w=1,x=y=z=0）和安装矩阵计算预览角度。不会把最终目标角度直接设为零，不会把四元数设为全零，也不会修改 ROS 输出：attitude_valid=false、bearing_valid=false、yaw_valid=false，消息中的角度仍为 NaN，节点日志仍报告姿态缺失。真实姿态恢复后画面自动使用实际测角。

无锁定目标、标定无效或关闭零姿态预览时，无法计算的角度显示 `--`；竖直视线的 yaw 占位值显示 `0.0`。默认不在图像上绘制缺姿态、缺标定等状态文字；ROS 有效标志和节点日志继续保留。下面参数属于 `target_bearing.ros__parameters.overlay`，修改后重启：

| 参数 | 默认值 | 含义 |
|---|---:|---|
| `locked_only` | true | 只画已确认的选中目标；false 可显示全部候选框供调试 |
| `show_centroid` | true | 显示锁定目标滤波/预测中心的十字 |
| `show_fps` | true | 显示实际识别 FPS |
| `fps_update_ms` | 500.0 | FPS 更新窗口，须为正数，单位毫秒 |
| `show_status` | false | 是否在图像第三行显示内部处理状态；默认隐藏警告/状态文字 |
| `zero_attitude_preview` | true | 缺姿态时启用仅供显示的零姿态估算，不改变 ROS 测角有效性 |

标注图像默认限速 30 FPS，只有存在图像订阅者时才绘制发布；测角结果按实际处理帧率独立发布。

## 8. 编译、启动和配置

在工作空间根目录执行：

```bash
source /opt/ros/humble/setup.bash
cd ~/sky-ros2
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

同时运行 USB 采集、识别和 HDMI：

```bash
ros2 launch target_bearing target.launch.py camera:=true
```

外部图像源 / 不显示 HDMI：

```bash
ros2 launch target_bearing target.launch.py camera:=false
ros2 launch target_bearing target.launch.py camera:=false hdmi:=false
```

单独运行识别或 USB 采集节点：

```bash
ros2 run target_bearing bearing_node --ros-args --params-file ~/sky-ros2/src/target_bearing/config/target.yaml
ros2 run target_bearing camera_node --ros-args --params-file ~/sky-ros2/src/target_bearing/config/target.yaml
```

launch 的 camera 默认 false，hdmi 默认 true；板端自启脚本显式设置 camera:=true。启用的任一管线节点退出时，launch 会关闭其余节点，用户服务按配置自动重启。手动调试前停止自启，避免两个实例抢相机：

```bash
systemctl --user stop target-ros.service
# 修改 YAML 后启动/重启正式服务
systemctl --user restart target-ros.service
tail -f ~/sky-ros2/runtime.log
```

配置文件只有一份：[config/target.yaml](config/target.yaml)，包含 target_bearing、target_camera、target_hdmi 三个节点的参数。参数启动时只读，修改后重启；改话题时要同步修改两端配置，YAML 节点名也要与实际节点名匹配。

## 9. 接口检查与测试

```bash
ros2 interface show target_bearing/msg/Target
ros2 interface show target_bearing/msg/Target
ros2 topic info /target/bearings --verbose
ros2 topic echo /target/bearings --qos-reliability best_effort --once
colcon test --event-handlers console_direct+
colcon test-result --verbose
python3 tools/integration_test.py
# 生成合成造型的检测示例图
build/target_bearing/irregular_test /tmp/irregular-examples.png
```

CTest 覆盖投影与姿态插值、异常输入，以及 8 种造型 × 9 种颜色、多色连接、天空渐变、噪声、连续平移旋转和目标关联。kalman_test 另覆盖抖动降低、恒速/变帧间隔预测、补帧和恢复、时限/帧数限制、重新确认及滤波关闭。ROS 集成测试验证消息、预测角度、预测时缺姿态、测角、孔洞中质心、断姿态、过期图像和无目标状态。

上次板端验证：352×288 YUYV 采集约 120 FPS，异形版本在当时室内画面的处理约 90～106 FPS，HDMI 同时 30Hz。帧率取决于场景和候选数量，不保证每张输入图像都处理。详见工作空间 [VALIDATION.md](../../VALIDATION.md)。

## 10. 当前适用范围

这是基于颜色差异和轮廓的传统外观检测，没有语义分类能力。云、鸟或其他明显物体可能误检；同色弱对比、极细小目标、严重遮挡可能漏检。天空背景估计也可能被大片云或其他目标污染。

两个目标相接时可能合并为一个连通区域，一个目标被遮挡而断开时可能被拆成多个候选。

## 单目棋盘格标定

已提供 [calibration.launch.py](launch/calibration.launch.py)，同时启动本包的 C++ USB 相机节点和官方 `camera_calibration/cameracalibrator` 界面。标定工具本身由官方 Python 包提供；采集和正常运行的识别仍为 C++。不启动识别和 HDMI 节点。

棋盘格配置在 [calibration.yaml](config/calibration.yaml)：**11×8 个内角点，间距 10 mm（0.01 m）**，即 12×9 个方格。尺寸指实际测量的相邻角点距离，打印时不要缩放。

在香橙派桌面终端执行：

```bash
# 首次在其他板部署时安装；当前板已安装。
sudo apt-get install ros-humble-camera-calibration

# 正常识别服务也占用相机，先停止，再运行标定。
systemctl --user stop target-ros.service
source /opt/ros/humble/setup.bash
source /home/orangepi/sky-ros2/install/setup.bash
ros2 launch target_bearing calibration.launch.py \
  config:=/home/orangepi/sky-ros2/src/target_bearing/config/target.yaml \
  calibration_config:=/home/orangepi/sky-ros2/src/target_bearing/config/calibration.yaml
```

相机设备、分辨率、帧率、曝光沿用 `target.yaml` 的 `target_camera` 段，默认原始图像为 352×288、120 FPS。棋盘格小且角点多，拍摄时要让方格边界清晰，并避免运动模糊。可以降低标定期间的采集帧率，但应保持实际使用的分辨率、裁剪模式、镜头焦距和焦点不变。不能把 1920×1200 标定结果直接用于宽高比不同的 352×288 图像。

输入接口为 `sensor_msgs/msg/Image`，话题默认 `/camera/image_raw`、编码 `bgr8`，使用采集节点的原始图像，不使用 `/target/annotated`。启动时先启动相机，默认等待 5 秒，让官方工具发现发布者并匹配 Best Effort QoS。若机器启动很慢导致无画面，可增加 `startup_delay_s` 并重启；日志里未使用的 `left`、`right` 话题没有发布者是单目标定的正常情况。

让标定板依次覆盖画面中央、四角和边缘，并改变距离及倾斜角度，每个姿态短暂停稳。界面的 X、Y、Size、Skew 进度足够后点击 **CALIBRATE**，计算完成后点击 **SAVE**。保持相机模型滑块为 **0 / pinhole**，当前识别包不支持 fisheye 的四参数模型。

官方工具将结果与采集样本保存到 `/tmp/calibrationdata.tar.gz`；请及时复制到持久目录，避免重启或后续标定覆盖：

```bash
mkdir -p /home/orangepi/sky-ros2/calibration-results
cp /tmp/calibrationdata.tar.gz /home/orangepi/sky-ros2/calibration-results/calibrationdata-$(date +%Y%m%d-%H%M%S).tar.gz
# 查看存档内容；通常包含 ost.yaml、ost.txt 和样本图像。
tar -tzf /tmp/calibrationdata.tar.gz
```

现有相机节点没有 `sensor_msgs/srv/SetCameraInfo` 服务，所以 launch 使用 `--no-service-check`；**使用 SAVE，不要点击 COMMIT**，COMMIT 依赖该服务，不能给当前驱动写入结果。此 launch 也不会自动发布标定后的 CameraInfo 或修改识别参数。

将保存文件里的 `camera_matrix.data`（行优先 K）转换为 `[K[0], K[4], K[2], K[5]]`，填写到 `target.yaml` 的 `target_bearing.ros__parameters.calibration.intrinsics`；将 `distortion_coefficients.data` 原样填写到 `distortion`，`image_width`、`image_height` 分别填写到 `width`、`height`。检查实测结果后再将 `confirmed` 改为 `true`。这里使用原始 K 和 D，不使用校正图像的 projection_matrix。当前没有 CameraInfo 发布者，因此识别节点使用这组 YAML 内参；以后接入 CameraInfo 时，它会按原有配置优先使用 CameraInfo。

标定只求相机内参和畸变，不求相机到飞机的安装旋转矩阵，`geometry.R_body_camera` 仍需单独配置。

完成保存后在启动终端按 Ctrl+C 结束，再恢复正常服务：

```bash
systemctl --user start target-ros.service
```

SSH 启动时需要可用的板端图形桌面，可先设置 `export DISPLAY=:0.0` 和 `export XAUTHORITY=/home/orangepi/.Xauthority`；界面会显示在香橙派桌面上，而不是 SSH 终端。标定要通过桌面鼠标操作。

官方操作说明：[ROS camera_calibration 单目标定教程](https://docs.ros.org/en/kilted/p/camera_calibration/doc/tutorial_mono.html)；实际参数以板上 Humble 的 `cameracalibrator --help` 为准。
