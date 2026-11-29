"""Keyboard controls for the velocity guard in a foreground terminal."""
import os
import select
import termios
import tty

import rclpy
from std_srvs.srv import SetBool

from .runtime import initialize_runtime


def request_follow(node, client, enabled):
    if not client.service_is_ready():
        print('跟随服务尚未就绪，请稍后重试。', flush=True)
        return
    request = SetBool.Request(data=enabled)
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=1.0)
    if not future.done():
        client.remove_pending_request(future)
        print('跟随服务响应超时，操作结果未确认。', flush=True)
        return
    response = future.result()
    action = '使能跟随' if enabled else '停止跟随'
    result = '成功' if response.success else '被拒绝'
    print(f'{action}{result}，{response.message}', flush=True)


def keyboard_loop(terminal, node, client):
    fd = terminal.fileno()
    settings = termios.tcgetattr(fd)
    try:
        tty.setcbreak(fd)
        print('正在等待跟随服务，Ctrl+C 退出。', flush=True)
        while rclpy.ok() and not client.wait_for_service(timeout_sec=0.1):
            pass
        termios.tcflush(fd, termios.TCIFLUSH)
        print('Enter 使能跟随，Q 停止跟随，Ctrl+C 退出。', flush=True)
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0)
            ready, _, _ = select.select([fd], [], [], 0.05)
            if not ready:
                continue
            key = os.read(fd, 1)
            if not key:
                break
            if key in (b'\r', b'\n', b'q', b'Q'):
                request_follow(node, client, enabled=key in (b'\r', b'\n'))
    finally:
        termios.tcsetattr(fd, termios.TCSANOW, settings)


def main():
    try:
        terminal = open('/dev/tty', 'rb', buffering=0)
    except OSError as exc:
        raise SystemExit('键盘控制需要前台交互终端，SSH 登录请分配 TTY。') from exc

    with terminal:
        if os.tcgetpgrp(terminal.fileno()) != os.getpgrp():
            raise SystemExit('请在前台运行键盘控制。')
        initialize_runtime()
        node = rclpy.create_node('follow_terminal_control')
        client = node.create_client(SetBool, '/follow/enable')
        try:
            keyboard_loop(terminal, node, client)
        except KeyboardInterrupt:
            pass
        finally:
            try:
                if client.service_is_ready():
                    request_follow(node, client, enabled=False)
            finally:
                node.destroy_node()
                rclpy.try_shutdown()
