#!/usr/bin/env python3
"""窄道跟随命令行客户端 (一次性进程, 发完即退), 常驻服务端为 corridor_server_node.py.

功能:
    - start: 调用 /follow_corridor (FollowCorridor srv) 启动完整窄道编排
        - 服务端保持 corridor_viz，并顺序启动 follower 和 track
    - stop / resume / back / status / quit: 调用 /corridor_cmd (CorridorCommand srv) 下发指令

用法 1: 启动完整流程 (服务端后台编排, 本进程立即返回)
    ros2 run corridor_nav corridor_client.py start [dir] [distance] [reverse]
    dir      入口前还没看到墙时保持的航向(rad), 默认 0 = 用当前朝向
    distance 计划通行长度(m), 默认 0 = 一直走到两侧墙消失(到出口)为止
    reverse  是否倒车, true/false, 默认 false
  例:  ros2 run corridor_nav corridor_client.py start 0 2.0

用法 2: 下发指令 (大小写不敏感)
  ros2 run corridor_nav corridor_client.py <指令>
    stop   / s    停车: 中断当前跟随, 进入手动暂停 (可 resume 续走或 back 倒车)
    resume / r    继续: 从暂停点继续前进剩余路程
    back   / b    后退: 从暂停点直线倒车回到窄道起点
    status / st   查询: 状态 / 已行驶距离 / 剩余距离
    quit   / q    停车并退出跟随节点
  例:  ros2 run corridor_nav corridor_client.py status

前置: 常驻编排服务已启动
  ros2 run corridor_nav corridor_server_node.py
  或: ros2 launch corridor_nav corridor_follow.launch.py
"""

import sys

import rclpy

from corridor_nav.srv import FollowCorridor, CorridorCommand

FOLLOW_SERVICE_NAME = '/follow_corridor'
COMMAND_SERVICE_NAME = '/corridor_cmd'

# 指令别名 -> 归一化指令 (与服务端 corridor_server_node.py 保持一致)
COMMAND_ALIASES = {
    'stop': 'stop', 's': 'stop',
    'resume': 'resume', 'r': 'resume', 'c': 'resume', 'continue': 'resume',
    'back': 'back', 'b': 'back',
    'status': 'status', 'st': 'status',
    'quit': 'quit', 'q': 'quit', 'exit': 'quit',
}


def normalize_command(text):
    """把任意写法的指令归一化, 无法识别返回 None"""
    if not text:
        return None
    return COMMAND_ALIASES.get(str(text).strip().lower())


def _run_follow_client(corridor_dir, travel_distance, reverse, timeout=10.0):
    """一次性启动客户端: 调 /follow_corridor 触发完整编排, 打印结果后退出.

    返回进程退出码: 0 已启动 / 1 连接或调用失败 / 2 服务端拒绝(busy).
    """
    print(
        '[CLIENT] start request: service=%s dir=%.3f distance=%.3f reverse=%s'
        % (FOLLOW_SERVICE_NAME, corridor_dir, travel_distance, reverse),
        flush=True)
    node = rclpy.create_node('corridor_follow_client')
    cli = node.create_client(FollowCorridor, FOLLOW_SERVICE_NAME)
    try:
        print('[CLIENT] waiting for %s (timeout=%.1fs)' % (
            FOLLOW_SERVICE_NAME, timeout), flush=True)
        if not cli.wait_for_service(timeout_sec=timeout):
            print(
                f'[FAIL] 找不到跟随服务 {FOLLOW_SERVICE_NAME} (等待 {timeout}s 超时)\n'
                f'       请确认服务端已启动, 例如:\n'
                f'       ros2 run corridor_nav corridor_server_node.py',
                flush=True)
            return 1
        print('[CLIENT] service available: %s' % FOLLOW_SERVICE_NAME, flush=True)

        request = FollowCorridor.Request()
        request.corridor_dir = corridor_dir
        request.travel_distance = travel_distance
        request.reverse = reverse
        print('[CLIENT] calling %s' % FOLLOW_SERVICE_NAME, flush=True)
        future = cli.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
        if not future.done():
            print(f'[FAIL] 调用 {FOLLOW_SERVICE_NAME} 超时 ({timeout}s)', flush=True)
            return 1
        print('[CLIENT] response received from %s' % FOLLOW_SERVICE_NAME, flush=True)

        result = future.result()
        if result is None:
            print(f'[FAIL] 服务 {FOLLOW_SERVICE_NAME} 返回空响应', flush=True)
            return 1

        tag = 'OK  ' if result.success else 'FAIL'
        print(
            f'[{tag}] start dir={corridor_dir:.2f} dist={travel_distance:.2f} '
            f'reverse={reverse} | success={result.success} '
            f'distance_traveled={result.distance_traveled:.3f} '
            f'| message={result.message}',
            flush=True)
        print('[CLIENT] start command finished; orchestration continues in server',
              flush=True)
        return 0 if result.success else 2
    finally:
        node.destroy_node()


def _run_command_client(command, timeout=10.0):
    """一次性指令客户端: 连上常驻节点的指令服务, 发指令, 打印结果后退出.

    返回进程退出码: 0 成功 / 1 连接或调用失败 / 2 服务端拒绝执行.
    """
    print('[CLIENT] command request: service=%s command=%s' % (
        COMMAND_SERVICE_NAME, command), flush=True)
    node = rclpy.create_node('corridor_cmd_client')
    cli = node.create_client(CorridorCommand, COMMAND_SERVICE_NAME)
    try:
        print('[CLIENT] waiting for %s (timeout=%.1fs)' % (
            COMMAND_SERVICE_NAME, timeout), flush=True)
        if not cli.wait_for_service(timeout_sec=timeout):
            print(
                f'[FAIL] 找不到指令服务 {COMMAND_SERVICE_NAME} (等待 {timeout}s 超时)\n'
                f'       请确认服务端已启动, 例如:\n'
                f'       ros2 run corridor_nav corridor_server_node.py',
                flush=True)
            return 1
        print('[CLIENT] service available: %s' % COMMAND_SERVICE_NAME, flush=True)

        request = CorridorCommand.Request()
        request.command = command
        print('[CLIENT] calling %s' % COMMAND_SERVICE_NAME, flush=True)
        future = cli.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
        if not future.done():
            print(f'[FAIL] 调用 {COMMAND_SERVICE_NAME} 超时 ({timeout}s), 指令: {command}',
                  flush=True)
            return 1
        print('[CLIENT] response received from %s' % COMMAND_SERVICE_NAME, flush=True)

        result = future.result()
        if result is None:
            print(f'[FAIL] 服务 {COMMAND_SERVICE_NAME} 返回空响应, 指令: {command}',
                  flush=True)
            return 1

        tag = 'OK  ' if result.success else 'FAIL'
        print(f'[{tag}] {command} | success={result.success} '
              f'state={result.state} | message={result.message}', flush=True)
        if result.detail:
            print(f'       detail={result.detail}', flush=True)
        print('[CLIENT] command finished', flush=True)
        return 0 if result.success else 2
    finally:
        node.destroy_node()


def main(args=None):
    rclpy.init(args=args)
    argv = sys.argv[1:]

    try:
        if not argv:
            print(__doc__)
            return

        # 启动模式: start [dir] [distance] [reverse]
        if argv[0].strip().lower() == 'start':
            if len(argv) > 4:
                print('[FAIL] start 格式: start [dir] [distance] [reverse]')
                sys.exit(1)
            try:
                corridor_dir = float(argv[1]) if len(argv) > 1 else 0.0
                travel_distance = float(argv[2]) if len(argv) > 2 else 0.0
            except ValueError:
                print('[FAIL] start 格式错误: start [dir] [distance] [reverse]')
                sys.exit(1)
            reverse_text = argv[3].strip().lower() if len(argv) > 3 else 'false'
            if reverse_text not in ('true', 'false', '1', '0', 'yes', 'no'):
                print('[FAIL] reverse 值错误: true/false (或 1/0, yes/no)')
                sys.exit(1)
            reverse = reverse_text in ('true', '1', 'yes')
            sys.exit(_run_follow_client(corridor_dir, travel_distance, reverse))

        # 指令模式: stop / resume / status / quit
        command = normalize_command(argv[0])
        if command is not None:
            if len(argv) != 1:
                print(f'[FAIL] {argv[0]} 格式错误')
                sys.exit(1)
            sys.exit(_run_command_client(command))

        print(f'[FAIL] 无法识别的参数: {argv[0]}\n')
        print(__doc__)
        sys.exit(1)
    finally:
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
