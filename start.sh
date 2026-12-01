#!/usr/bin/env bash
# sky-ros2 一键启动：/clock 桥接 + 姿态适配 + 主 launch
#
# 前提（在另一个终端里跑，它自带相机图像的 ros_gz_bridge）：
#   cd ~/Xwing1/PX4-Autopilot && make px4_sitl gz_x500_mono_cam
#
# 用法：
#   cd ~/sky-ros2 && ./start.sh
#   Ctrl+C 退出，脚本会一并停掉两个后台辅助进程。
#   后台日志：log/clock_bridge.log、log/attitude_bridge.log

ROS_DISTRO=jazzy
SKY_DIR="$HOME/sky-ros2"
WS_ROS2_DIR="$HOME/ws_ros2"
LOG_DIR="$SKY_DIR/log"

# ---------------------------------------------------------------------------
# 清掉 snapd-desktop-integration 注入的 snap 库搜索路径。
# GNOME 桌面会话会给从桌面打开的终端注入 LD_LIBRARY_PATH（含 /snap/... 和
# /var/lib/snapd/...）。hdmi_node（用 GTK/OpenGL）会因此加载到 snap 自带的
# 老 glibc（libpthread.so.0 -> GLIBC_PRIVATE 符号缺失）而崩溃。必须先过滤。
# ---------------------------------------------------------------------------
filter_snap_paths() {
    local filtered=""
    local IFS=:
    for p in $LD_LIBRARY_PATH; do
        [ -z "$p" ] && continue
        case "$p" in
            */snap/*|/var/lib/snapd/*) : ;;   # 丢弃 snap 相关路径
            *) filtered="${filtered:+$filtered:}$p" ;;
        esac
    done
    export LD_LIBRARY_PATH="$filtered"
}
if printf '%s' "$LD_LIBRARY_PATH" | grep -q 'snap'; then
    echo "[env] 检测到 snap 库路径污染，已过滤（避免 hdmi_node 加载 snap 老 glibc 崩溃）"
fi
filter_snap_paths
unset LD_PRELOAD 2>/dev/null || true

# 注意：先 source 环境再启用严格模式。ROS 的 setup.bash 会引用未定义变量
# （如 AMENT_TRACE_SETUP_FILES），用 set -u 会直接报"未绑定的变量"。
source "/opt/ros/$ROS_DISTRO/setup.bash"
source "$WS_ROS2_DIR/install/setup.bash"
source "$SKY_DIR/install/setup.bash"

set -eo pipefail
mkdir -p "$LOG_DIR"

# 后台进程 PID，退出时统一清理
PIDS=()
cleanup() {
    echo
    echo "[stop] 清理后台进程..."
    for pid in "${PIDS[@]:-}"; do
        kill "$pid" 2>/dev/null || true
    done
}
trap cleanup EXIT

echo "[start] ① /clock 桥接（仿真时间同步）..."
# 必须单向 GZ->ROS（'['）：双向桥会在 gz 侧注册 /clock 发布者，
# 导致 gz-sim 不再发布全局 /clock，ROS /clock 无数据、use_sim_time 失效。
ros2 run ros_gz_bridge parameter_bridge "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock" \
    >"$LOG_DIR/clock_bridge.log" 2>&1 &
PIDS+=($!)

echo "[start] ② 姿态适配（/fmu/out/vehicle_attitude -> /aircraft/attitude_ned）..."
python3 "$SKY_DIR/tools/attitude_bridge.py" --ros-args -p use_sim_time:=true \
    >"$LOG_DIR/attitude_bridge.log" 2>&1 &
PIDS+=($!)

# 给时钟/姿态桥 1 秒就绪时间，再起主 launch
sleep 1

echo "[start] ③ 主 launch（bearing_node + hdmi_node）..."
ros2 launch target_bearing target.launch.py
