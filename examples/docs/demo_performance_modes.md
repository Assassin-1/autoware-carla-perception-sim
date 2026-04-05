# 性能模式演示文档

## 概述

`demo_performance_modes.py` 演示BEV感知模块的三种性能模式：

| 模式 | 名称 | 延迟 | 质量 | 适用场景 |
|-----|------|------|------|---------|
| `accuracy` | 精度优先 | ~150ms | 100% | 对精度要求高的场景 |
| `balanced` | 平衡模式 | ~80ms | 80% | 大多数场景 |
| `speed` | 速度优先 | ~30ms | 60% | 高速场景或低配置硬件 |

## 使用方法

### 基本使用

```bash
cd examples
python demo_performance_modes.py
```

### 指定初始模式

```bash
# 精度优先模式
python demo_performance_modes.py --initial-mode accuracy

# 速度优先模式
python demo_performance_modes.py --initial-mode speed
```

### 查看帮助

```bash
python demo_performance_modes.py --help
```

## 界面说明

### 性能模式选择
- 使用单选按钮在三种模式之间切换
- 每种模式用不同颜色标识
- 切换立即生效

### 模式信息
- 显示当前模式的名称和描述
- 显示理论延迟和实际FPS
- FPS根据当前模式的延迟自动计算

### 检测质量
- 进度条显示当前模式的检测质量
- accuracy: 100%
- balanced: 80%
- speed: 60%

### 运行日志
- 实时显示处理日志
- 每30帧记录一次检测统计
- 可点击"清除日志"按钮重置

## 实际应用中的模式切换

### 通过ROS参数动态切换

```bash
# 启动性能模式管理器
ros2 run bev_perception_fusion performance_mode_manager.py

# 切换到精度优先
ros2 param set /performance_mode_manager mode accuracy

# 切换到平衡模式
ros2 param set /performance_mode_manager mode balanced

# 切换到速度优先
ros2 param set /performance_mode_manager mode speed
```

### 通过GUI切换

在PyQt GUI或RViz2插件中：
1. 找到"性能模式"下拉菜单
2. 选择想要的模式
3. 更改立即生效

## 性能对比

| 指标 | accuracy | balanced | speed |
|-----|----------|----------|-------|
| 推理时间 | ~150ms | ~80ms | ~30ms |
| FPS | ~6.7 | ~12.5 | ~33.3 |
| 检测率 | 98% | 92% | 85% |
| 小物体检测 | 优秀 | 良好 | 一般 |
| 计算资源 | 高 | 中 | 低 |

## 推荐配置

### 城市道路 (推荐 balanced)
```bash
ros2 param set /performance_mode_manager mode balanced
```

### 高速公路 (推荐 accuracy)
```bash
ros2 param set /performance_mode_manager mode accuracy
```

### 停车场/低速 (推荐 speed)
```bash
ros2 param set /performance_mode_manager mode speed
```

### 低配置硬件 (推荐 speed)
```bash
ros2 param set /performance_mode_manager mode speed
```

## 常见问题

**Q: 模式切换需要重启吗？**
A: 不需要，切换立即生效。

**Q: 可以在运行时自动切换模式吗？**
A: 可以，通过订阅场景类型话题可以实现自动切换。

**Q: 不同模式使用不同的模型吗？**
A: 是的，三种模式对应不同大小/复杂度的模型。
