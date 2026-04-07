# BEV感知模块 - 可视化启动管理器

可视化操作界面，用于管理CARLA仿真器、Autoware Docker容器和BEV感知模块的部署。

---

## 功能特性

### 🚗 CARLA仿真器控制
- 启动/停止CARLA仿真器
- 可配置低质量模式（提升性能）
- 可配置无头模式（无窗口显示）
- 实时显示运行状态和日志

### 🐳 Autoware Docker控制
- 启动/停止Autoware Docker容器
- 自动配置X11图形转发
- 自动挂载项目目录
- 实时显示运行状态和日志

### 🧠 BEV感知模块部署
- 一键部署BEV感知模块
- 可选仅Python包模式（推荐）
- 部署进度和结果显示
- 验证部署状态

### 📊 日志输出
- 彩色日志显示
- 时间戳标记
- 支持清空日志
- 实时输出来自子进程的日志

---

## 使用方法

### 方法一：使用启动脚本（推荐）

```bash
cd /home/ryan/autoware-carla-perception-sim
./scripts/start-gui.sh
```

### 方法二：直接运行Python

```bash
cd /home/ryan/autoware-carla-perception-sim
export PYTHONPATH="$PWD/src:$PYTHONPATH"
python3 scripts/gui/launch_manager.py
```

---

## 界面说明

### CARLA仿真器面板
- **状态标签**: 显示CARLA当前状态（未运行/运行中/启动失败）
- **启动CARLA按钮**: 使用当前配置启动CARLA
- **停止CARLA按钮**: 停止正在运行的CARLA
- **低质量模式**: 降低图形质量以提升性能
- **无头模式**: 不显示CARLA窗口，适合服务器

### Autoware Docker面板
- **状态标签**: 显示Autoware容器状态
- **启动Autoware按钮**: 启动Autoware Docker容器
- **停止Autoware按钮**: 停止Autoware容器
- 启动后会自动激活BEV模块部署按钮

### BEV感知模块面板
- **状态标签**: 显示BEV模块部署状态
- **一键部署BEV模块**: 执行部署脚本
- **验证部署**: 验证部署结果（需在容器内）
- **仅Python包**: 跳过C++包，避免编译问题（推荐）

### 日志输出面板
- 实时显示所有操作的日志
- 不同颜色表示不同类型的信息：
  - 绿色: 成功/确认
  - 红色: 错误
  - 黄色: 警告
  - 橙色: 提示
  - 青色: 操作信息
  - 白色: 普通输出
- **清空日志**: 清空当前日志显示

---

## 推荐工作流程

### 完整仿真流程

1. **启动CARLA**
   - 勾选"低质量模式"和"无头模式"
   - 点击"启动CARLA"
   - 等待日志显示CARLA已就绪

2. **启动Autoware**
   - 点击"启动Autoware"
   - 等待容器启动完成

3. **部署BEV模块**
   - 勾选"仅Python包"
   - 点击"一键部署BEV模块"
   - 等待部署完成

4. **在Autoware容器内操作**
   - 由于Docker交互限制，容器内操作需要手动执行
   - 部署后，在容器内运行：
     ```bash
     source install/setup.bash
     ros2 run bev_perception_fusion performance_mode_manager.py --ros-args -p mode:=balanced
     ```

---

## 注意事项

### Docker权限
- 需要sudo权限运行Docker
- 首次使用可能需要输入密码

### X11显示
- 自动执行`xhost +local:docker`
- 如遇显示问题，手动执行：`xhost +local:docker`

### 容器交互
- 本GUI主要用于启动/停止容器
- 容器内的具体操作需要手动进入容器执行
- 使用`docker exec -it <container_id> bash`进入容器

### 日志查看
- 详细日志会显示在日志面板
- CARLA和Autoware的输出也会实时显示

---

## 故障排除

### CARLA启动失败
- 检查CARLA目录是否存在：`~/Carla_0.9.16`
- 查看日志面板的错误信息
- 确认NVIDIA驱动正常：`nvidia-smi`

### Autoware启动失败
- 检查Docker镜像是否存在：`docker images | grep autoware`
- 检查Autoware目录：`~/autoware`
- 查看日志面板的错误信息

### BEV部署失败
- 确认Autoware容器正在运行
- 检查部署脚本是否存在
- 查看日志面板的详细输出

---

## 技术细节

### 依赖
- Python 3.10+
- PyQt5
- Docker（用于Autoware）
- CARLA（可选，用于仿真）

### 项目结构
```
scripts/gui/
├── launch_manager.py    # 主GUI程序
└── README.md            # 本文件
```

---

**最后更新**: 2026-04-07
