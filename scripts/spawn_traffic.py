#!/usr/bin/env python3
"""
CARLA 交通参与者生成脚本 — 为感知测试生成 NPC 车辆和行人。

用法:
  # 随机位置生成 20 车 + 30 行人
  python3 spawn_traffic.py --cars 20 --walkers 30

  # 仅在 ego 车辆 50m 范围内生成 (用于 3D 检测评估)
  python3 spawn_traffic.py --cars 5 --walkers 0 --near-ego

  # 清空旧 NPC 后生成
  python3 spawn_traffic.py --cars 10 --walkers 10 --clean

工作原理:
  1. 连接 CARLA 并临时退出同步模式 (避免 spawn_actor 超时)
  2. 按出生点生成车辆 (随机型号, 开启自动驾驶)
  3. 按随机导航点生成行人 (AI控制器 + 随机行走)
  4. 恢复 CARLA 同步模式
  5. 等待 Ctrl+C (行人定期更换目标)

NPC 属性:
  车辆: role_name="traffic", autopilot=on, 随机品牌型号
  行人: role_name="traffic", 随机行走, 30%概率每5秒更换目标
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


def _exit_sync_mode(world):
    """临时退出CARLA同步模式，返回是否曾经同步。"""
    settings = world.get_settings()
    was_sync = settings.synchronous_mode
    if was_sync:
        settings.synchronous_mode = False
        world.apply_settings(settings)
        time.sleep(0.5)  # 等待carla_interface的tick周期使设置生效
    return was_sync


def _restore_sync_mode(world, was_sync, fixed_delta=0.05):
    """恢复CARLA同步模式"""
    if was_sync:
        settings = world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = fixed_delta
        world.apply_settings(settings)


def spawn_vehicles(client, count, near_ego=False, max_dist=50.0):
    """生成指定数量的车辆，开启自动驾驶。near_ego: 仅在ego附近生成"""
    world = client.get_world()
    was_sync = _exit_sync_mode(world)

    bp_lib = world.get_blueprint_library()
    spawn_pts = world.get_map().get_spawn_points()

    if near_ego:
        ego_loc = None
        for a in world.get_actors():
            if 'vehicle' in a.type_id and a.attributes.get('role_name') == 'ego_vehicle':
                ego_loc = a.get_transform().location
                break
        if ego_loc:
            spawn_pts = [sp for sp in spawn_pts
                         if sp.location.distance(ego_loc) < max_dist]
            print(f"ego附近{max_dist}m内: {len(spawn_pts)} 个出生点")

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
    parser.add_argument("--near-ego", action="store_true", help="仅在ego车辆附近生成 (距50m内)")
    parser.add_argument("--clean", action="store_true", help="先清空所有交通参与者再生成")
    args = parser.parse_args()

    client = carla.Client(args.host, args.port)
    client.set_timeout(30.0)
    world = client.get_world()

    # 退出同步模式以便执行操作
    was_sync = _exit_sync_mode(world)

    # 清空现有NPC
    if args.clean:
        actors = world.get_actors()
        for actor in actors:
            role = actor.attributes.get("role_name", "")
            if "traffic" in role:
                actor.destroy()
        for actor in world.get_actors():
            if actor.type_id.startswith("walker"):
                actor.destroy()
        # 清理多余ego车辆（保留有传感器附着的那个）
        egos = [(a, len([s for s in world.get_actors()
                if 'sensor' in s.type_id and s.is_alive
                and hasattr(s, 'parent') and s.parent is not None
                and s.parent.id == a.id]))
                for a in world.get_actors()
                if 'vehicle' in a.type_id and a.attributes.get('role_name') == 'ego_vehicle']
        egos.sort(key=lambda x: x[1], reverse=True)
        for a, n in egos[1:]:
            a.destroy()
            print(f"  已清理额外ego (传感器数={n})")
        if egos:
            print(f"  保留ego: 传感器数={egos[0][1]}")
        print("已清空现有NPC")

    vehicles = spawn_vehicles(client, args.cars, near_ego=args.near_ego)
    walkers, controllers = spawn_walkers(client, args.walkers)

    # 恢复同步模式
    _restore_sync_mode(world, was_sync)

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
