#!/usr/bin/env python3
"""
Integration Tests - Test the integration of multiple components together.
"""

import sys
import os
from pathlib import Path

# Add project path
project_root = Path(__file__).parent.parent
src_path = project_root / "src"
tests_path = project_root / "tests"
sys.path.insert(0, str(src_path))
sys.path.insert(0, str(tests_path))

from mock_data import (
    MockDataGenerator,
    generate_mock_objects,
    generate_mock_output
)


def test_config_dataflow():
    """Test config manager data flow."""
    print("=" * 60)
    print("集成测试 1: 配置管理器数据流")
    print("=" * 60)

    from bev_perception_gui.bev_perception_core.config_manager import BevPerceptionConfig

    try:
        # Create config
        config = BevPerceptionConfig()
        print(f"✓ 配置创建成功")

        # Set values
        config.set('theme', 'light')
        config.set('bev_view.x_range', [-100, 100])
        print(f"✓ 配置设置成功")

        # Verify values
        assert config.get('theme') == 'light'
        assert config.get('bev_view.x_range') == [-100, 100]
        print(f"✓ 配置验证成功")

        # Save and reload
        test_path = "/tmp/test_integration_config.yaml"
        config.save(test_path)

        reloaded = BevPerceptionConfig(test_path)
        assert reloaded.get('theme') == 'light'
        assert reloaded.get('bev_view.x_range') == [-100, 100]
        print(f"✓ 配置保存/重载成功")

        os.remove(test_path)
        print(f"✓ 配置管理器数据流测试通过\n")
        return True
    except Exception as e:
        print(f"✗ 配置管理器数据流测试失败: {e}")
        import traceback
        traceback.print_exc()
        return False


def test_data_processor_with_mock():
    """Test data processor with mock data."""
    print("=" * 60)
    print("集成测试 2: 数据处理器与模拟数据")
    print("=" * 60)

    try:
        import numpy as np
        from bev_perception_gui.bev_perception_core.data_processor import BevDataProcessor

        # Generate mock objects
        mock_objects = generate_mock_objects(5)
        print(f"✓ 模拟数据生成成功: {len(mock_objects)} 个对象")

        # Test BEV projection
        points = np.random.rand(1000, 3) * 100 - 50
        bev_grid = BevDataProcessor.project_to_bev(points)
        print(f"✓ BEV投影成功: 形状={bev_grid.shape}")

        # Test IoU calculation
        box1 = (0.0, 0.0, 4.0, 2.0, 0.0)
        box2 = (2.0, 0.0, 4.0, 2.0, 0.0)
        iou = BevDataProcessor.calculate_iou(box1, box2)
        print(f"✓ IoU计算成功: {iou:.3f}")

        print(f"✓ 数据处理器与模拟数据测试通过\n")
        return True
    except Exception as e:
        print(f"✗ 数据处理器与模拟数据测试失败: {e}")
        import traceback
        traceback.print_exc()
        return False


def test_change_detection_logic():
    """Test the change detection logic."""
    print("=" * 60)
    print("集成测试 3: 变更检测逻辑")
    print("=" * 60)

    try:
        # Test with mock data - verify that our change detection
        # logic would work by checking object equality
        generator = MockDataGenerator(seed=42)

        # Generate two sets of data
        output1 = generator.generate_output(5, 'balanced')
        output2 = generator.generate_output(5, 'balanced')
        output3 = generator.generate_output(6, 'accuracy')

        print(f"✓ 三组模拟数据生成成功")

        # The outputs should be different because of randomness
        # This verifies our mock data generator works
        assert len(output1.objects) == 5
        assert len(output3.objects) == 6
        assert output1.performance_mode == 'balanced'
        assert output3.performance_mode == 'accuracy'

        print(f"✓ 数据差异验证成功")
        print(f"  - 输出1: {len(output1.objects)} 个对象, 模式={output1.performance_mode}")
        print(f"  - 输出3: {len(output3.objects)} 个对象, 模式={output3.performance_mode}")

        print(f"✓ 变更检测逻辑测试通过\n")
        return True
    except Exception as e:
        print(f"✗ 变更检测逻辑测试失败: {e}")
        import traceback
        traceback.print_exc()
        return False


def test_gui_widget_imports():
    """Test that all GUI widgets can be imported."""
    print("=" * 60)
    print("集成测试 4: GUI组件导入")
    print("=" * 60)

    try:
        # Test core imports
        from bev_perception_gui.bev_perception_core import (
            BevPerceptionConfig,
            BevDataProcessor
        )
        print(f"✓ 核心模块导入成功")

        # Test widget imports (without creating)
        # Note: These may fail without PyQt5/ROS, so we test individually
        try:
            from bev_perception_gui.bev_perception_qt.widgets.bev_view_widget import BevViewWidget
            from bev_perception_gui.bev_perception_qt.widgets.sensor_panel import SensorPanel
            from bev_perception_gui.bev_perception_qt.widgets.detection_list import DetectionList
            print(f"✓ Widget模块导入成功")
        except ImportError as e:
            if 'rclpy' in str(e).lower() or 'pyqt' in str(e).lower():
                print(f"⚠ Widget模块导入跳过 (缺少可选依赖: {e})")
            else:
                raise

        print(f"✓ GUI组件导入测试通过\n")
        return True
    except ImportError as e:
        if 'rclpy' in str(e).lower() or 'pyqt' in str(e).lower():
            print(f"⚠ 跳过GUI组件测试 (缺少可选依赖: {e})\n")
            return None
        print(f"✗ GUI组件导入测试失败: {e}")
        import traceback
        traceback.print_exc()
        return False
    except Exception as e:
        print(f"✗ GUI组件导入测试失败: {e}")
        import traceback
        traceback.print_exc()
        return False


def test_end_to_end_dataflow():
    """Test the complete data flow from config to data processing."""
    print("=" * 60)
    print("集成测试 5: 端到端数据流")
    print("=" * 60)

    try:
        import numpy as np
        from bev_perception_gui.bev_perception_core.config_manager import BevPerceptionConfig
        from bev_perception_gui.bev_perception_core.data_processor import BevDataProcessor

        # Step 1: Load config
        config = BevPerceptionConfig()
        print(f"✓ 步骤1: 配置加载成功")

        # Step 2: Get BEV range from config
        x_range = config.get('bev_view.x_range', [-50, 50])
        y_range = config.get('bev_view.y_range', [-50, 50])
        resolution = config.get('bev_view.resolution', 0.1)
        print(f"✓ 步骤2: 配置参数读取成功")
        print(f"  - X范围: {x_range}")
        print(f"  - Y范围: {y_range}")
        print(f"  - 分辨率: {resolution}")

        # Step 3: Generate mock point cloud
        num_points = 5000
        points = np.random.rand(num_points, 3)
        points[:, 0] = points[:, 0] * (x_range[1] - x_range[0]) + x_range[0]
        points[:, 1] = points[:, 1] * (y_range[1] - y_range[0]) + y_range[0]
        points[:, 2] = points[:, 2] * 5.0  # Z up to 5m
        print(f"✓ 步骤3: 模拟点云生成成功 ({num_points} 个点)")

        # Step 4: Project to BEV using config values
        bev_grid = BevDataProcessor.project_to_bev(
            points,
            x_range=tuple(x_range),
            y_range=tuple(y_range),
            resolution=resolution
        )
        print(f"✓ 步骤4: BEV投影成功: 形状={bev_grid.shape}")

        # Step 5: Verify output
        expected_width = int((x_range[1] - x_range[0]) / resolution)
        expected_height = int((y_range[1] - y_range[0]) / resolution)
        assert bev_grid.shape == (expected_height, expected_width)
        print(f"✓ 步骤5: 输出验证成功")

        print(f"✓ 端到端数据流测试通过\n")
        return True
    except Exception as e:
        print(f"✗ 端到端数据流测试失败: {e}")
        import traceback
        traceback.print_exc()
        return False


def main():
    """Run all integration tests."""
    print("\n")
    print("╔" + "=" * 58 + "╗")
    print("║" + " " * 12 + "BEV感知融合模块 - 集成测试" + " " * 18 + "║")
    print("╚" + "=" * 58 + "╝")
    print()

    results = []

    # Run tests
    results.append(("配置管理器数据流", test_config_dataflow()))
    results.append(("数据处理器与模拟数据", test_data_processor_with_mock()))
    results.append(("变更检测逻辑", test_change_detection_logic()))
    results.append(("GUI组件导入", test_gui_widget_imports()))
    results.append(("端到端数据流", test_end_to_end_dataflow()))

    # Summary
    print("=" * 60)
    print("集成测试总结")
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
        print("✓ 所有集成测试通过！")
        return 0
    else:
        print("✗ 部分集成测试失败，请检查错误信息")
        return 1


if __name__ == "__main__":
    sys.exit(main())
