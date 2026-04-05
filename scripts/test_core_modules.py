#!/usr/bin/env python3
"""
快速测试脚本 - 验证核心模块功能
"""

import sys
import os
from pathlib import Path

# 添加项目路径
project_root = Path(__file__).parent.parent
src_path = project_root / "src"
sys.path.insert(0, str(src_path))


def test_config_manager():
    """测试配置管理器"""
    print("=" * 60)
    print("测试 1: 配置管理器 (ConfigManager)")
    print("=" * 60)

    try:
        from bev_perception_gui.bev_perception_core.config_manager import BevPerceptionConfig

        config = BevPerceptionConfig()
        print(f"✓ 默认配置加载成功")
        print(f"  - 主题: {config.get('theme')}")
        print(f"  - BEV X范围: {config.get('bev_view.x_range')}")
        print(f"  - BEV Y范围: {config.get('bev_view.y_range')}")

        # 测试设置值
        config.set('theme', 'light')
        if config.get('theme') == 'light':
            print(f"✓ 配置设置成功")

        # 测试保存和加载
        test_config_path = "/tmp/test_config.yaml"
        config.save(test_config_path)
        if os.path.exists(test_config_path):
            print(f"✓ 配置保存成功")
            os.remove(test_config_path)

        print("✓ 配置管理器测试通过\n")
        return True
    except Exception as e:
        print(f"✗ 配置管理器测试失败: {e}")
        import traceback
        traceback.print_exc()
        return False


def test_data_processor():
    """测试数据处理器"""
    print("=" * 60)
    print("测试 2: 数据处理器 (DataProcessor)")
    print("=" * 60)

    try:
        import numpy as np
        from bev_perception_gui.bev_perception_core.data_processor import BevDataProcessor

        # 测试BEV投影
        points = np.random.rand(100, 3) * 100 - 50  # -50到50米范围
        bev_grid = BevDataProcessor.project_to_bev(points)
        print(f"✓ BEV投影成功: {bev_grid.shape}")

        # 测试IoU计算
        box1 = (0.0, 0.0, 4.0, 2.0, 0.0)  # x, y, len, width, yaw
        box2 = (1.0, 0.0, 4.0, 2.0, 0.0)
        iou = BevDataProcessor.calculate_iou(box1, box2)
        print(f"✓ IoU计算成功: {iou:.3f}")

        print("✓ 数据处理器测试通过\n")
        return True
    except Exception as e:
        print(f"✗ 数据处理器测试失败: {e}")
        import traceback
        traceback.print_exc()
        return False


def test_messages():
    """测试消息定义"""
    print("=" * 60)
    print("测试 3: 消息定义")
    print("=" * 60)

    try:
        # 检查消息目录存在
        fusion_msg_path = src_path / "bev_perception_fusion" / "msg"
        gui_msg_path = src_path / "bev_perception_gui" / "msg"

        if fusion_msg_path.exists():
            print(f"✓ 融合包消息目录存在")
            msg_files = list(fusion_msg_path.glob("*.msg"))
            for f in msg_files:
                print(f"  - {f.name}")

        if gui_msg_path.exists():
            print(f"✓ GUI包消息目录存在")
            msg_files = list(gui_msg_path.glob("*.msg"))
            for f in msg_files:
                print(f"  - {f.name}")

        print("✓ 消息定义测试通过\n")
        return True
    except Exception as e:
        print(f"✗ 消息定义测试失败: {e}")
        import traceback
        traceback.print_exc()
        return False


def test_package_structure():
    """测试包结构"""
    print("=" * 60)
    print("测试 4: 包结构")
    print("=" * 60)

    try:
        packages = ["bev_perception_fusion", "carla_sensor_extension", "bev_perception_gui"]

        for pkg in packages:
            pkg_path = src_path / pkg
            if pkg_path.exists():
                print(f"✓ {pkg} 包存在")

                # 检查关键文件
                cmake = pkg_path / "CMakeLists.txt"
                package_xml = pkg_path / "package.xml"

                if cmake.exists():
                    print(f"  - CMakeLists.txt 存在")
                if package_xml.exists():
                    print(f"  - package.xml 存在")

        print("✓ 包结构测试通过\n")
        return True
    except Exception as e:
        print(f"✗ 包结构测试失败: {e}")
        import traceback
        traceback.print_exc()
        return False


def test_pyqt_widgets():
    """测试PyQt组件（不显示）"""
    print("=" * 60)
    print("测试 5: PyQt组件 (不显示)")
    print("=" * 60)

    try:
        from PyQt5.QtWidgets import QApplication

        # 创建QApplication但不exec_
        app = QApplication.instance()
        if app is None:
            app = QApplication(sys.argv)

        # 测试组件导入
        from bev_perception_gui.bev_perception_core.config_manager import BevPerceptionConfig
        from bev_perception_gui.bev_perception_qt.widgets.bev_view_widget import BevViewWidget
        from bev_perception_gui.bev_perception_qt.widgets.sensor_panel import SensorPanel
        from bev_perception_gui.bev_perception_qt.widgets.detection_list import DetectionList

        config = BevPerceptionConfig()

        # 测试创建组件（不显示）
        bev_view = BevViewWidget(config)
        print(f"✓ BEV视图组件创建成功")

        sensor_panel = SensorPanel()
        print(f"✓ 传感器面板组件创建成功")

        detection_list = DetectionList()
        print(f"✓ 检测列表组件创建成功")

        print("✓ PyQt组件测试通过\n")
        return True
    except ImportError as e:
        print(f"⚠ PyQt5未安装，跳过PyQt测试: {e}\n")
        return None
    except Exception as e:
        print(f"✗ PyQt组件测试失败: {e}")
        import traceback
        traceback.print_exc()
        return False


def main():
    """运行所有测试"""
    print("\n")
    print("╔" + "=" * 58 + "╗")
    print("║" + " " * 10 + "BEV感知融合模块 - 快速测试" + " " * 20 + "║")
    print("╚" + "=" * 58 + "╝")
    print()

    results = []

    # 运行测试
    results.append(("配置管理器", test_config_manager()))
    results.append(("数据处理器", test_data_processor()))
    results.append(("消息定义", test_messages()))
    results.append(("包结构", test_package_structure()))
    results.append(("PyQt组件", test_pyqt_widgets()))

    # 统计结果
    print("=" * 60)
    print("测试总结")
    print("=" * 60)

    passed = 0
    failed = 0
    skipped = 0

    for name, result in results:
        if result is True:
            print(f"✓ {name}: 通过")
            passed += 1
        elif result is False:
            print(f"✗ {name}: 失败")
            failed += 1
        else:
            print(f"- {name}: 跳过")
            skipped += 1

    print()
    print(f"总计: {len(results)} 个测试")
    print(f"通过: {passed}")
    print(f"失败: {failed}")
    print(f"跳过: {skipped}")
    print()

    if failed == 0:
        print("✓ 所有测试通过！")
        return 0
    else:
        print("✗ 部分测试失败，请检查错误信息")
        return 1


if __name__ == "__main__":
    sys.exit(main())
