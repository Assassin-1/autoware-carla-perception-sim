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

# 启动GUI
echo "启动可视化界面..."
cd "$PROJECT_ROOT"
python3 "$SCRIPT_DIR/gui/launch_manager.py"
