#!/usr/bin/env python3
"""
重置CARLA仿真状态——清理所有actors并重置世界，解决连续仿真FPS降低问题。

用法:
  python3 reset_carla.py [--host 127.0.0.1] [--port 2000]

模拟Ctrl+C后重启前执行。无需重启电脑。
"""

import argparse
import sys
import time

try:
    import carla
except ImportError:
    print("carla Python API 未安装: pip3 install carla==0.9.16")
    sys.exit(1)


def reset_carla(host, port):
    client = carla.Client(host, port)
    client.set_timeout(20.0)

    try:
        world = client.get_world()
    except Exception:
        print(f"无法连接CARLA {host}:{port}")
        return False

    settings = world.get_settings()
    was_sync = settings.synchronous_mode
    current_map = world.get_map().name

    # 1. 切换到异步模式（否则tick无法执行，destroy不会生效）
    if was_sync:
        settings.synchronous_mode = False
        settings.fixed_delta_seconds = None
        world.apply_settings(settings)
        print("已退出同步模式")
        time.sleep(0.5)

    # 2. 销毁所有交通参与者（车辆+行人）
    actors = world.get_actors()
    vehicles = []
    walkers = []
    controllers = []
    sensors = []

    for actor in actors:
        tid = actor.type_id
        if tid.startswith("vehicle."):
            vehicles.append(actor)
        elif tid.startswith("walker.pedestrian"):
            walkers.append(actor)
        elif tid.startswith("controller.ai.walker"):
            controllers.append(actor)
        elif tid.startswith("sensor."):
            sensors.append(actor)

    # 必须先停控制器再删行人
    for ctrl in controllers:
        try:
            ctrl.stop()
        except Exception:
            pass

    # 关闭车辆自动驾驶（避免traffic manager问题）
    traffic_manager = client.get_trafficmanager()
    try:
        traffic_manager.set_synchronous_mode(False)
    except Exception:
        pass

    # 按依赖顺序销毁：传感器 → 控制器 → 行人 → 车辆
    destroy_order = [sensors, controllers, walkers, vehicles]
    labels = ["传感器", "控制器", "行人", "车辆"]

    for group, label in zip(destroy_order, labels):
        count = len(group)
        for actor in group:
            try:
                if actor.is_alive:
                    actor.destroy()
            except Exception:
                pass
        if count > 0:
            print(f"已销毁 {count} 个{label}")

    # 3. 清除交通管理器状态
    try:
        traffic_manager.set_synchronous_mode(False)
    except Exception:
        pass

    # 4. 让CARLA物理引擎完成清理
    world.tick()
    time.sleep(1.0)

    # 5. 验证清理结果
    remaining = list(world.get_actors())
    alive = [a for a in remaining if a.is_alive]
    print(f"残留actors: {len(alive)} (spectator等系统actor)")

    # 6. 清理完成
    total = len(vehicles) + len(walkers) + len(controllers) + len(sensors)
    print(f"\n清理完成: 共销毁 {total} 个actors")
    print(f"地图: {current_map}")
    print(f"可以重新启动E2E仿真")

    return True


def main():
    parser = argparse.ArgumentParser(description="重置CARLA仿真状态")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    args = parser.parse_args()

    reset_carla(args.host, args.port)


if __name__ == "__main__":
    main()
