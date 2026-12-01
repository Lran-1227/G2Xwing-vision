#!/usr/bin/env bash
# sky-ros2 一键停止：清理 sky-ros2 链路 + Gazebo/PX4 仿真的所有残留进程。
# 用于彻底重置，避免"关了再开"时残留进程互相干扰（重复 /clock、图像断流等）。
#
# 用法：
#   cd ~/sky-ros2 && ./stop.sh
# 之后重新启动：
#   终端A: cd ~/Xwing1/PX4-Autopilot && make px4_sitl gz_x500_mono_cam
#   终端B: cd ~/sky-ros2 && ./start.sh

set -uo pipefail

# 用 -x 精确匹配进程名（comm），避免误杀"命令行里恰好含这个名字"的进程
pkill_exact() {
    if pkill -x "$1" 2>/dev/null; then
        echo "[stop] 停止进程名: $1"
    fi
}

echo "[stop] 清理残留进程..."

# sky-ros2 链路（进程名精确匹配）
pkill_exact bearing_node
pkill_exact hdmi_node
pkill_exact parameter_bridge          # 所有 ros_gz_bridge（/clock 桥 + 相机图像桥）
pkill_exact px4

# 其余用完整路径/特征匹配（这些不会和本脚本自身冲突）
pkill -f 'sky-ros2/tools/attitude_bridge.py' 2>/dev/null && echo "[stop] 停止: attitude_bridge.py"
pkill -f 'target.launch.py' 2>/dev/null && echo "[stop] 停止: target.launch.py"
pkill -f 'gz sim' 2>/dev/null && echo "[stop] 停止: gz sim"
pkill -f 'make px4_sitl' 2>/dev/null && echo "[stop] 停止: make px4_sitl"

# QGroundControl 地面站（AppImage：进程名可能是 QGroundControl/qgroundcontrol，用 -f -i 匹配命令行最稳）
pkill -f -i 'qgroundcontrol' 2>/dev/null && echo "[stop] 停止: QGroundControl 地面站"

sleep 1

# 最后关闭 sim.sh 建立的 tmux 会话（进程已在上方逐个清完，这里把窗口一并关掉）
tmux kill-session -t Xwing 2>/dev/null && echo "[stop] 关闭 tmux 会话: Xwing"

echo "[stop] 完成，所有残留进程已清理。"
