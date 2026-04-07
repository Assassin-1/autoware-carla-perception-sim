#!/bin/bash
# 启动BEV感知模块可视化管理器

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(dirname "$SCRIPT_DIR")"

echo "============================================================"
echo "BEV感知模块 - 可视化启动管理器"
echo "============================================================"
echo ""

# 设置X11授权
echo "设置X11图形授权..."
xhost +local:docker > /dev/null 2>&1

# 添加项目路径
export PYTHONPATH="$PROJECT_ROOT/src:$PYTHONPATH"

# 检查PyQt5是否可用
echo "检查PyQt5..."
if ! /usr/bin/python3 -c "import PyQt5" 2>/dev/null; then
    echo ""
    echo "⚠ PyQt5未在系统Python中找到，尝试安装..."
    echo ""
    echo "请选择安装方式："
    echo "  1. 使用pacman安装（Arch Linux）"
    echo "  2. 使用pip安装（带--break-system-packages）"
    echo ""
    read -p "请选择 (1/2): " choice

    case $choice in
        1)
            echo "使用pacman安装python-pyqt5..."
            sudo pacman -S --noconfirm python-pyqt5
            ;;
        2)
            echo "使用pip安装..."
            pip install PyQt5 --break-system-packages
            ;;
        *)
            echo "无效选择"
            exit 1
            ;;
    esac
fi

# 启动GUI（使用系统Python，避免虚拟环境问题）
echo "启动可视化界面..."
cd "$PROJECT_ROOT"
/usr/bin/python3 "$SCRIPT_DIR/gui/launch_manager.py"
