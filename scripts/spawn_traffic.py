#!/usr/bin/env python3
"""
在CARLA中生成交通参与者（车辆+行人），辅助感知测试。

用法:
  python3 spawn_traffic.py [--host 127.0.0.1] [--cars 20] [--walkers 30]

自动设置车辆自动驾驶和行人随机行走。
"""

import argparse
import random
import sys
import time

try:
    import carla
except ImportError:
    print("carla Python API 未安装: pip3 install carla==0.9.16")
    sys.exit(1)


def spawn_vehicles(client, count):
    """生成指定数量的车辆，开启自动驾驶"""
    world = client.get_world()
    bp_lib = world.get_blueprint_library()
    spawn_pts = world.get_map().get_spawn_points()
    random.shuffle(spawn_pts)

    vehicle_bps = [b for b in bp_lib.filter("vehicle.*") if not b.id.endswith("2")]
    tm = client.get_trafficmanager()
    tm.set_synchronous_mode(False)

    spawned = []
    for sp in spawn_pts[:count]:
        bp = random.choice(vehicle_bps)
        bp.set_attribute("role_name", "traffic")
        try:
            vehicle = world.spawn_actor(bp, sp)
            vehicle.set_autopilot(True, tm.get_port())
            spawned.append(vehicle)
        except RuntimeError:
            continue

    print(f"车辆: {len(spawned)}/{count}")
    return spawned


def spawn_walkers(client, count):
    """生成指定数量的行人，设置随机行走"""
    world = client.get_world()
    bp_lib = world.get_blueprint_library()
    walker_bps = bp_lib.filter("walker.pedestrian.*")
    controller_bp = bp_lib.find("controller.ai.walker")

    spawned_walkers = []
    spawned_controllers = []

    for _ in range(count):
        bp = random.choice(walker_bps)
        bp.set_attribute("role_name", "traffic")
        # 在车辆出生点附近随机偏移（行人不能直接用车位）
        spawn_pts = world.get_map().get_spawn_points()
        sp = random.choice(spawn_pts)
        loc = sp.location
        # 偏移到人行道区域
        loc.x += random.uniform(-5, 5)
        loc.y += random.uniform(-5, 5)
        loc.z += 0.5

        transform = carla.Transform(loc)
        try:
            walker = world.spawn_actor(bp, transform)
            controller = world.spawn_actor(controller_bp, carla.Transform(), attach_to=walker)
            spawned_walkers.append(walker)
            spawned_controllers.append(controller)
        except RuntimeError:
            continue

    # 启动行人AI
    world.tick()
    for controller in spawned_controllers:
        controller.start()
        controller.go_to_location(world.get_random_location_from_navigation())
        controller.set_max_speed(1.4 + random.random() * 0.5)

    print(f"行人: {len(spawned_walkers)}/{count}")
    return spawned_walkers, spawned_controllers


def main():
    parser = argparse.ArgumentParser(description="生成CARLA交通参与者")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--cars", type=int, default=20, help="车辆数量 (默认20)")
    parser.add_argument("--walkers", type=int, default=30, help="行人数量 (默认30)")
    parser.add_argument("--clean", action="store_true", help="先清空所有交通参与者再生成")
    args = parser.parse_args()

    client = carla.Client(args.host, args.port)
    client.set_timeout(30.0)
    world = client.get_world()

    # 清空现有NPC
    if args.clean:
        actors = world.get_actors()
        for actor in actors:
            if "traffic" in actor.attributes.get("role_name", ""):
                actor.destroy()
        for actor in actors:
            if actor.type_id.startswith("walker"):
                actor.destroy()
        print("已清空现有NPC")

    vehicles = spawn_vehicles(client, args.cars)
    walkers, controllers = spawn_walkers(client, args.walkers)

    total = len(vehicles) + len(walkers)
    print(f"\n共生成 {len(vehicles)} 辆车 + {len(walkers)} 个行人 = {total} 个交通参与者")
    print("按 Ctrl+C 清空并退出")

    try:
        while True:
            time.sleep(5)
            # 行人定期更换目标
            for ctrl in controllers:
                if random.random() < 0.3:
                    ctrl.go_to_location(world.get_random_location_from_navigation())
    except KeyboardInterrupt:
        print("\n正在清理...")
        for ctrl in controllers:
            ctrl.stop()
        for w in walkers:
            w.destroy()
        for v in vehicles:
            v.destroy()
        print(f"已清空 {len(vehicles)} 车 + {len(walkers)} 行人")


if __name__ == "__main__":
    main()
