#!/usr/bin/env bash
set -euo pipefail

PROJECT_DIR="$(cd "$(dirname "$0")/.." && pwd)"
INTERFACE="${1:-eth0}"
CONFIG="${2:-$PROJECT_DIR/config/go2_red_target.json}"
CONFIRMATION="ENABLE_GO2_MOTION"
ROS_SETUP="${ROS_SETUP:-/opt/ros/foxy/setup.bash}"
CYCLONEDDS_HOME="${CYCLONEDDS_HOME:-$PROJECT_DIR/.local/cyclonedds}"

cd "$PROJECT_DIR"

if [[ ! -f "$ROS_SETUP" ]]; then
  echo "错误：找不到 ROS 2 环境脚本 $ROS_SETUP" >&2
  exit 2
fi
if [[ ! -f "$PROJECT_DIR/.venv/bin/activate" ]]; then
  echo "错误：找不到项目虚拟环境 $PROJECT_DIR/.venv" >&2
  exit 2
fi
if [[ ! -f "$CYCLONEDDS_HOME/lib/libddsc.so" ]]; then
  echo "错误：找不到项目内 CycloneDDS $CYCLONEDDS_HOME/lib/libddsc.so" >&2
  exit 2
fi

echo "============================================================"
echo "即将运行真实 Go2 运动程序"
echo "网卡: $INTERFACE"
echo "配置: $CONFIG"
echo ""
echo "运行前必须确认："
echo "1. 已完整检查观察模式日志和 latest_annotated.jpg"
echo "2. 本次首次试跑接受尚未卷尺校验的 D435i 深度"
echo "3. 本次接受 camera_to_robot_front_m=0.10m 的保守估算"
echo "4. 已确认灭火器位于前方；程序会连续接近并绕行，允许短时视觉丢失"
echo "5. 场地平整空旷、允许绕行一周，路线内无人，遥控器始终在手中"
echo "============================================================"
printf "输入 %s 继续；其他输入均取消: " "$CONFIRMATION"
read -r ANSWER

if [[ "$ANSWER" != "$CONFIRMATION" ]]; then
  echo "已取消，没有启动运动接口。"
  exit 2
fi

# ROS 2 Foxy 的 setup.bash 会读取一些尚未定义的可选变量，加载期间需暂时关闭 nounset。
set +u
source "$ROS_SETUP"
source "$PROJECT_DIR/.venv/bin/activate"
set -u
export CYCLONEDDS_HOME
export CMAKE_PREFIX_PATH="$CYCLONEDDS_HOME${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
export LD_LIBRARY_PATH="$CYCLONEDDS_HOME/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export PYTHONPATH="$PROJECT_DIR/src${PYTHONPATH:+:$PYTHONPATH}"
echo "运动模式启动 | project=$PROJECT_DIR | interface=$INTERFACE | python=$(command -v python)"
python -m unitree_red_target \
  --config "$CONFIG" \
  --interface "$INTERFACE" \
  --enable-motion \
  --confirm-motion "$CONFIRMATION"
