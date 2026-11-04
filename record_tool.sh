#!/usr/bin/env bash
# ============================================================
# SkylandX C01/D03 雷达数据录制与回放工具
#
# 功能:
#   1. 数据录制:
#      进入录制菜单时自动检测雷达驱动,未运行则自动拉起
#      - 仅 IMU      -> CSV 文件
#      - 仅点云      -> rosbag
#      - 点云 + IMU  -> rosbag
#      录制时可标记设备摆放姿态(正放/侧放/倒放),写入 bag 目录
#      的 pose_info.yaml 或 CSV 注释头
#      数据统一保存到本目录下的 record/ 目录
#   2. rosbag 一键播放:
#      选择 record/ 中的 rosbag 回放 /skylandx 话题,支持话题选择、
#      倍速、循环与话题重映射(/skylandx/bag/*),用于离线验证
#   3. 启动驱动:
#      后台启动 skylandx_ros_driver,日志见 /tmp/skylandx_ros_driver_auto.log
# ============================================================
set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
TOOL_DIR="$SCRIPT_DIR/tool"
RECORD_DIR="$SCRIPT_DIR/record"

# ---------------- 加载 ROS2 环境 ----------------
if [ -z "${ROS_DISTRO:-}" ]; then
    for d in /opt/ros/humble /opt/ros/jazzy /opt/ros/rolling; do
        if [ -f "$d/setup.bash" ]; then
            # shellcheck disable=SC1090
            source "$d/setup.bash"
            break
        fi
    done
fi
if [ -z "${ROS_DISTRO:-}" ]; then
    echo "[错误] 未找到 ROS2 环境,请先安装并 source ROS2 的 setup.bash"
    exit 1
fi
# 若工作空间已安装本包,加载本地环境(使 /skylandx/imu 等话题消息类型可用)
WS_SETUP="$SCRIPT_DIR/../../install/setup.bash"
if [ -f "$WS_SETUP" ]; then
    # shellcheck disable=SC1090
    set +u   # colcon 生成的 setup.bash 内部引用了未绑定变量
    source "$WS_SETUP"
    set -u
fi

mkdir -p "$RECORD_DIR"

# ---------------- 工具函数 ----------------
stamp() { date +%Y%m%d_%H%M%S; }

check_python_deps() {
    if ! python3 -c "import numpy, yaml, rclpy" 2>/dev/null; then
        echo "[错误] 缺少 Python 依赖 numpy / pyyaml / rclpy,请先安装并 source ROS2 环境"
        exit 1
    fi
}

# ---------------- 驱动检测与自动启动 ----------------
# 自动启动的驱动日志(便于排查问题)
DRIVER_LOG="/tmp/skylandx_ros_driver_auto.log"

driver_is_up() {
    # 以 /skylandx/lidar 话题作为驱动在线标志
    timeout 3 ros2 topic list 2>/dev/null | grep -qx "/skylandx/lidar"
}

start_driver() {
    local i pid
    echo "[信息] 未检测到雷达驱动,正在自动启动 skylandx_ros_driver ..."
    if ! ros2 pkg prefix skylandx_ros_driver >/dev/null 2>&1; then
        echo "[错误] 未找到已安装的 skylandx_ros_driver 包,请先编译工作空间:"
        echo "       colcon build --packages-select skylandx_ros_driver"
        return 1
    fi
    # 后台拉起驱动,stdin 重定向避免与菜单的 read 抢占输入
    nohup ros2 launch skylandx_ros_driver skylandx_ros_driver.launch.py \
        > "$DRIVER_LOG" 2>&1 < /dev/null &
    pid=$!
    echo "[信息] 驱动启动中(PID: ${pid}),日志: $DRIVER_LOG"
    for i in $(seq 1 30); do
        sleep 1
        if driver_is_up; then
            echo "[信息] 雷达驱动已就绪(等待 ${i} 秒)"
            return 0
        fi
        if ! kill -0 "$pid" 2>/dev/null; then
            echo "[错误] 驱动进程异常退出,请查看日志: $DRIVER_LOG"
            return 1
        fi
    done
    echo "[错误] 等待雷达话题超时(30 秒),请查看日志: $DRIVER_LOG"
    return 1
}

ensure_driver_running() {
    driver_is_up && return 0
    start_driver
}

start_driver_menu() {
    local ans
    if driver_is_up; then
        echo "[信息] 雷达驱动已在运行"
        read -rp "是否重启驱动? (y/N): " ans
        case "$ans" in
            y|Y|yes|YES)
                pkill -f skylandx_ros_driver_node 2>/dev/null
                sleep 1
                ;;
            *) return 0 ;;
        esac
    fi
    ensure_driver_running
}

check_imu_topic() {
    local ans
    if ! timeout 3 ros2 topic list 2>/dev/null | grep -qx "/skylandx/imu"; then
        echo "[警告] 未检测到 /skylandx/imu 话题,请确认雷达驱动正常输出 IMU 数据"
        read -rp "仍要继续吗? (y/N): " ans
        case "$ans" in
            y|Y|yes|YES) ;;
            *) return 1 ;;
        esac
    fi
    return 0
}

read_minutes() {
    local minutes
    while true; do
        read -rp "请输入录制时长(分钟,可为小数,如 10 或 0.5): " minutes
        if [[ "$minutes" =~ ^[0-9]+(\.[0-9]+)?$ ]]; then
            if awk "BEGIN{exit !($minutes > 0)}"; then
                echo "$minutes"
                return 0
            fi
        fi
        echo "[错误] 请输入大于 0 的数字"
    done
}

# ---------------- 录制功能 ----------------
do_record_imu_csv() {
    check_imu_topic || return
    local minutes out
    minutes=$(read_minutes)
    out="$RECORD_DIR/imu_$(stamp).csv"
    echo "[信息] 开始录制 IMU 数据(${minutes} 分钟) -> $out"
    echo "[提示] Ctrl+C 可提前结束,已录数据仍会保存"
    python3 "$TOOL_DIR/record_imu_csv.py" \
        --imu-topic /skylandx/imu \
        --duration-min "$minutes" \
        --output "$out" || true
    echo "[完成] CSV 已保存: $out"
}

# ---------------- 姿态标记(正放/侧放/倒放) ----------------
POSE_LABELS=(
    "z_up:正放(Z 轴朝上)"
    "z_down:倒放(Z 轴朝下)"
    "x_up:侧放(X 轴朝上)"
    "x_down:侧放(X 轴朝下)"
    "y_up:侧放(Y 轴朝上)"
    "y_down:侧放(Y 轴朝下)"
)

pose_label_of() {
    # 给定姿态名返回中文标签,如 "正放" / "侧放" / "倒放"
    local pose="$1" entry
    for entry in "${POSE_LABELS[@]}"; do
        if [[ "$entry" == "$pose":* ]]; then
            echo "${entry#*:}"
            return 0
        fi
    done
    echo "$pose"
}

bag_pose_tag() {
    # 读取 bag 目录内 pose_info.yaml 的标记,返回 " [z_up 正放]" 或空串
    local bag="$1" info pose label
    info="$bag/pose_info.yaml"
    [ -f "$info" ] || return 0
    pose=$(grep -E "^pose:" "$info" | awk '{print $2}')
    [ -n "$pose" ] || return 0
    label=$(pose_label_of "$pose")
    echo " [${pose} ${label}]"
}

ask_and_mark_pose() {
    # 自动检测当前姿态 -> 用户确认/修正,返回姿态名(空 = 不标记)
    local pose detected
    echo "[信息] 正在识别设备当前姿态(检测 3 秒) ..."
    detected=$(python3 "$TOOL_DIR/detect_pose_live.py" \
        --imu-topic /skylandx/imu --seconds 3 2>/dev/null)
    if [ -n "$detected" ]; then
        echo "  自动识别: $detected ($(pose_label_of "$detected"))"
        echo "  可选姿态: z_up正放 / z_down倒放 / x_up|x_down|y_up|y_down侧放"
        read -rp "  确认或修正(回车=采用识别结果,输入 - 跳过标记): " pose
        pose="${pose:-$detected}"
    else
        echo "[警告] 未能自动识别姿态(设备晃动/数据不足?)"
        echo "  可选姿态: z_up正放 / z_down倒放 / x_up|x_down|y_up|y_down侧放"
        read -rp "  手动输入姿态(回车跳过标记): " pose
    fi
    case "$pose" in
        z_up|z_down|x_up|x_down|y_up|y_down) echo "$pose" ;;
        *) echo "" ;;
    esac
}

do_record_bag() {
    local topics="$1" tag="$2" minutes sec out pose ans
    minutes=$(read_minutes)
    sec=$(awk "BEGIN{print int($minutes * 60 + 0.5)}")
    pose=""
    echo "[说明] 可标记设备摆放姿态(正放/侧放/倒放),便于后续筛选/回放数据"
    read -rp "是否标记摆放姿态? (y/N): " ans
    case "$ans" in
        y|Y|yes|YES) pose=$(ask_and_mark_pose) ;;
    esac
    if [ -n "$pose" ]; then
        out="$RECORD_DIR/${tag}_${pose}_$(stamp)"
        echo "[信息] 姿态标记: $pose ($(pose_label_of "$pose"))"
    else
        out="$RECORD_DIR/${tag}_$(stamp)"
    fi
    echo "[信息] 开始录制(${minutes} 分钟) -> $out"
    echo "[提示] 时间到后自动结束,请保持雷达供电并静止"
    # 用 setsid 脱离会话: ros2 bag 为 SPACE 暂停功能会调用 tcsetattr,
    # 在脚本内启动时属于后台进程组,触发 SIGTTOU 被内核停止,导致
    # 卡死零输出、超时后被 SIGKILL 且目录被清理。setsid 后无控制终端,
    # 不再产生 SIGTTOU,录制正常进行。
    # shellcheck disable=SC2086
    setsid timeout --signal=INT --kill-after=15s "${sec}s" \
        ros2 bag record -o "$out" $topics || true
    if [ -n "$pose" ]; then
        # 录制结束后在 bag 目录内写入姿态标记
        python3 "$TOOL_DIR/mark_bag_pose.py" --bag "$out" --pose "$pose" || true
    fi
    echo "[完成] rosbag 已保存: $out$(bag_pose_tag "$out")"
}

do_mark_bag_pose() {
    # 给已有 rosbag 补写姿态标记
    collect_bags
    if [ ${#BAGS[@]} -eq 0 ]; then
        echo ""
        echo "[提示] record/ 目录下没有 rosbag"
        return
    fi
    local choice mchoice pose bag i f
    while true; do
        echo ""
        echo "============== 标记已有 rosbag 姿态 =============="
        echo "[说明] 为已录制的 rosbag 补写摆放姿态(正放/侧放/倒放)"
        echo "       自动模式会检测 bag 内最静止段 IMU 数据识别姿态"
        i=1
        for f in "${BAGS[@]}"; do
            echo "  $i) $(basename "$f")$(bag_pose_tag "$f")"
            i=$((i + 1))
        done
        echo "  0) 返回"
        read -rp "请选择 rosbag 编号 [0-${#BAGS[@]}]: " choice
        if [[ "$choice" == "0" ]]; then
            return
        fi
        if [[ "$choice" =~ ^[0-9]+$ ]] && \
           [ "$choice" -ge 1 ] && [ "$choice" -le ${#BAGS[@]} ]; then
            bag="${BAGS[$((choice - 1))]}"
            echo "  1) 自动检测姿态(推荐,取 bag 内最静止段)"
            echo "  2) 手动指定姿态"
            read -rp "  请选择 [1-2]: " mchoice
            if [[ "$mchoice" == "2" ]]; then
                echo "  姿态: z_up正放 / z_down倒放 / x_up|x_down|y_up|y_down侧放"
                read -rp "  输入姿态名: " pose
                python3 "$TOOL_DIR/mark_bag_pose.py" \
                    --bag "$bag" --pose "$pose"
            else
                python3 "$TOOL_DIR/mark_bag_pose.py" --bag "$bag" --auto
            fi
            echo ""
            echo "[完成] 当前标记: $(basename "$bag")$(bag_pose_tag "$bag")"
        else
            echo "[错误] 无效编号,请输入 1-${#BAGS[@]}"
        fi
    done
}

record_menu() {
    # 进入录制菜单时自动检测雷达驱动,未运行则自动拉起
    local choice
    ensure_driver_running || return
    while true; do
        echo ""
        echo "============== 数据录制 =============="
        echo "  1) 仅录制 IMU 数据(CSV 文件)"
        echo "  2) 仅录制雷达点云(rosbag)"
        echo "  3) 录制点云 + IMU(rosbag)"
        echo "  4) 给已有 rosbag 补标记姿态(正放/侧放/倒放)"
        echo "  0) 返回主菜单"
        read -rp "请选择 [0-4]: " choice
        case "$choice" in
            1) do_record_imu_csv ;;
            2) do_record_bag "/skylandx/lidar" "lidar" ;;
            3) do_record_bag "/skylandx/lidar /skylandx/imu" "lidar_imu" ;;
            4) do_mark_bag_pose ;;
            0) return ;;
            *) echo "[错误] 无效选择,请输入 0-4" ;;
        esac
    done
}

# ---------------- 主菜单 ----------------
main_menu() {
    local choice
    while true; do
        echo ""
        echo "=================================================="
        echo "       SkylandX C01/D03 雷达数据录制与回放工具"
        echo "=================================================="
        echo "  1) 数据录制(IMU CSV / 点云 rosbag)"
        echo "  2) rosbag 一键播放(离线回放验证)"
        echo "  3) 启动雷达驱动(后台运行)"
        echo "  0) 退出"
        read -rp "请选择 [0-3]: " choice
        case "$choice" in
            1) record_menu ;;
            2) play_menu ;;
            3) start_driver_menu ;;
            0) echo "再见!"; exit 0 ;;
            *) echo "[错误] 无效选择,请输入 0-3" ;;
        esac
    done
}

# ---------------- rosbag 一键播放 ----------------
collect_bags() {
    BAGS=()
    local f
    for f in "$RECORD_DIR"/*/; do
        [ -f "$f/metadata.yaml" ] && BAGS+=("${f%/}")
    done
}

play_one_bag() {
    local bag="$1"
    local tchoice rchoice rate ans
    local topic_args=() remap_args=() loop_args=()

    echo ""
    echo "  播放话题:"
    echo "    1) 全部话题(/skylandx/lidar + /skylandx/imu,默认)"
    echo "    2) 仅 IMU(/skylandx/imu)"
    echo "    3) 仅点云(/skylandx/lidar)"
    read -rp "  请选择 [1-3](默认 1): " tchoice
    case "$tchoice" in
        2) topic_args=("--topics" "/skylandx/imu") ;;
        3) topic_args=("--topics" "/skylandx/lidar") ;;
    esac

    if driver_is_up; then
        echo ""
        echo "[警告] 驱动正在运行,同话题播放会与实时数据混杂"
        echo "  1) 重映射到 /skylandx/bag/* 播放(推荐:与实时数据并存,互不干扰)"
        echo "  2) 原话题播放(会与实时数据混杂,请自行评估)"
        read -rp "  请选择 [1-2](默认 1): " rchoice
        if [[ "$rchoice" != "2" ]]; then
            # 全部话题:同时重映射;仅 IMU:不重映射点云,反之亦然
            if [[ "$tchoice" != "3" ]]; then
                remap_args+=("--remap" "/skylandx/imu:=/skylandx/bag/imu")
            fi
            if [[ "$tchoice" != "2" ]]; then
                remap_args+=("--remap" "/skylandx/lidar:=/skylandx/bag/lidar")
            fi
        fi
    fi

    read -rp "  播放速率(默认 1.0 原速,可输 0.5/2.0): " rate
    rate="${rate:-1.0}"

    read -rp "  是否循环播放? (y/N): " ans
    case "$ans" in
        y|Y|yes|YES) loop_args=("--loop") ;;
    esac

    echo ""
    echo "[信息] 开始播放: $(basename "$bag") (速率 ${rate}x)"
    echo "[提示] 播放中按 Ctrl+C 可提前结束"
    # stdin 接 /dev/null:rosbag2 检测到非 tty 自动禁用键盘暂停功能
    # (SPACE 暂停的 tcsetattr 在脚本后台进程组会触发 SIGTTOU 卡死),
    # 同时 Ctrl+C 仍可正常终止播放
    # shellcheck disable=SC2086
    ros2 bag play "$bag" --rate "$rate" \
        "${loop_args[@]}" "${topic_args[@]}" "${remap_args[@]}" < /dev/null
    echo "[完成] 播放结束: $(basename "$bag")"
}

play_menu() {
    local choice
    collect_bags
    if [ ${#BAGS[@]} -eq 0 ]; then
        echo ""
        echo "[提示] record/ 目录下没有 rosbag,请先录制点云 + IMU 数据"
        return
    fi
    while true; do
        echo ""
        echo "============== rosbag 一键播放(离线回放) =============="
        echo "[说明] 回放已录制 rosbag 中的 /skylandx 话题,用于离线验证:"
        echo "       查看点云/IMU 数据、测试下游算法等"
        echo "[提示] 驱动运行时默认重映射到 /skylandx/bag/*,可在另一终端用"
        echo "       ros2 topic echo /skylandx/bag/imu 查看回放数据"
        local i=1 f
        for f in "${BAGS[@]}"; do
            echo "  $i) $(basename "$f")$(bag_pose_tag "$f")"
            i=$((i + 1))
        done
        echo "  0) 返回主菜单"
        read -rp "请选择 rosbag 编号 [0-${#BAGS[@]}]: " choice
        if [[ "$choice" == "0" ]]; then
            return
        fi
        if [[ "$choice" =~ ^[0-9]+$ ]] && \
           [ "$choice" -ge 1 ] && [ "$choice" -le ${#BAGS[@]} ]; then
            play_one_bag "${BAGS[$((choice - 1))]}"
        else
            echo "[错误] 无效编号,请输入 1-${#BAGS[@]}"
        fi
    done
}

# ---------------- 入口 ----------------
check_python_deps
echo "[信息] 录制数据保存目录: $RECORD_DIR"
echo "[信息] ROS 环境: $ROS_DISTRO"
main_menu
