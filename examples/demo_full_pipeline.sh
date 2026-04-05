#!/bin/bash
# 端到端完整流水线演示
#
# 这个脚本启动完整的BEV感知流水线，包括：
# - CARLA仿真环境 (可选)
# - 传感器数据发布
# - BEV感知融合
# - 性能模式管理
# - GUI可视化
#
# 使用方法:
#     ./demo_full_pipeline.sh
#     ./demo_full_pipeline.sh --no-carla
#     ./demo_full_pipeline.sh --mode accuracy

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(dirname "$SCRIPT_DIR")"

# 默认配置
USE_CARLA=true
PERFORMANCE_MODE="balanced"
GUI_TYPE="pyqt"

# 颜色输出
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m' # No Color

print_header() {
    echo -e "${GREEN}========================================${NC}"
    echo -e "${GREEN}$1${NC}"
    echo -e "${GREEN}========================================${NC}"
}

print_info() {
    echo -e "${YELLOW}[INFO]${NC} $1"
}

print_error() {
    echo -e "${RED}[ERROR]${NC} $1"
}

# 解析参数
while [[ $# -gt 0 ]]; do
    case $1 in
        --no-carla)
            USE_CARLA=false
            shift
            ;;
        --mode)
            PERFORMANCE_MODE="$2"
            shift 2
            ;;
        --gui)
            GUI_TYPE="$2"
            shift 2
            ;;
        -h|--help)
            echo "BEV感知 - 端到端完整流水线演示"
            echo ""
            echo "使用方法:"
            echo "  ./demo_full_pipeline.sh [选项]"
            echo ""
            echo "选项:"
            echo "  --no-carla        不启动CARLA，仅使用模拟数据"
            echo "  --mode MODE       性能模式 (accuracy/balanced/speed)"
            echo "  --gui TYPE        GUI类型 (pyqt/rviz/none)"
            echo "  -h, --help        显示帮助"
            echo ""
            echo "示例:"
            echo "  ./demo_full_pipeline.sh"
            echo "  ./demo_full_pipeline.sh --no-carla --mode speed"
            exit 0
            ;;
        *)
            print_error "未知选项: $1"
            exit 1
            ;;
    esac
done

# 主函数
main() {
    print_header "BEV感知 - 端到端完整流水线演示"

    # 检查ROS 2
    if ! command -v ros2 &> /dev/null; then
        print_error "未找到ROS 2，请先安装ROS 2 Humble"
        exit 1
    fi

    # 检查工作空间
    if [ -z "$COLCON_PREFIX_PATH" ]; then
        print_info "未检测到ROS工作空间，尝试加载..."
        if [ -f "$PROJECT_ROOT/../install/setup.bash" ]; then
            source "$PROJECT_ROOT/../install/setup.bash"
        elif [ -f "$HOME/autoware/install/setup.bash" ]; then
            source "$HOME/autoware/install/setup.bash"
        else
            print_error "无法找到ROS工作空间，请先编译项目"
            exit 1
        fi
    fi

    print_info "配置:"
    print_info "  - CARLA: $USE_CARLA"
    print_info "  - 性能模式: $PERFORMANCE_MODE"
    print_info "  - GUI类型: $GUI_TYPE"
    echo ""

    # 创建临时目录存放日志
    LOG_DIR=$(mktemp -d -t bev-demo-XXXXXX)
    print_info "日志目录: $LOG_DIR"
    echo ""

    # 启动节点
    declare -a PIDS

    cleanup() {
        echo ""
        print_header "正在关闭..."
        for pid in "${PIDS[@]}"; do
            if kill -0 "$pid" 2>/dev/null; then
                kill -TERM "$pid" 2>/dev/null || true
            fi
        done
        wait 2>/dev/null || true
        print_info "清理完成"
        rm -rf "$LOG_DIR"
        exit 0
    }

    trap cleanup SIGINT SIGTERM

    # 启动模拟数据发布者
    print_header "1. 启动模拟数据发布者"
    cd "$SCRIPT_DIR"
    python demo_ros_publisher.py --mode "$PERFORMANCE_MODE" > "$LOG_DIR/publisher.log" 2>&1 &
    PIDS+=($!)
    print_info "发布者 PID: ${PIDS[-1]}"
    sleep 2

    # 启动性能模式管理器
    print_header "2. 启动性能模式管理器"
    ros2 run bev_perception_fusion performance_mode_manager.py --ros-args -p mode:="$PERFORMANCE_MODE" > "$LOG_DIR/manager.log" 2>&1 &
    PIDS+=($!)
    print_info "管理器 PID: ${PIDS[-1]}"
    sleep 1

    # 启动输出转换器
    print_header "3. 启动输出转换器"
    ros2 run bev_perception_fusion output_converter_node.py > "$LOG_DIR/converter.log" 2>&1 &
    PIDS+=($!)
    print_info "转换器 PID: ${PIDS[-1]}"
    sleep 1

    # 启动GUI
    if [ "$GUI_TYPE" != "none" ]; then
        print_header "4. 启动GUI"
        if [ "$GUI_TYPE" = "pyqt" ]; then
            cd "$SCRIPT_DIR"
            python demo_mock_data.py --mode "$PERFORMANCE_MODE" > "$LOG_DIR/gui.log" 2>&1 &
            PIDS+=($!)
            print_info "PyQt GUI PID: ${PIDS[-1]}"
        elif [ "$GUI_TYPE" = "rviz" ]; then
            print_info "RViz2 GUI - 请手动添加BEV面板"
            rviz2 > "$LOG_DIR/rviz.log" 2>&1 &
            PIDS+=($!)
            print_info "RViz2 PID: ${PIDS[-1]}"
        fi
    fi

    print_header "演示已启动！"
    echo ""
    print_info "可用操作:"
    print_info "  - 查看话题: ros2 topic list"
    print_info "  - 查看数据: ros2 topic echo /perception/bev_objects"
    print_info "  - 切换模式: ros2 param set /performance_mode_manager mode speed"
    print_info "  - 查看日志: tail -f $LOG_DIR/*.log"
    echo ""
    print_info "按 Ctrl+C 停止所有节点"
    echo ""

    # 等待
    while true; do
        sleep 1
    done
}

main "$@"
