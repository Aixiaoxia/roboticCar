#!/usr/bin/env python3
"""Guide the 27 follow trials and record a ROS bag plus operator event times."""

import argparse
import csv
from math import hypot, isfinite, radians, tan
import os
from datetime import datetime
import json
from pathlib import Path
import shutil
import signal
import subprocess
import time
import sys

ROOT = Path(__file__).resolve().parents[1]
TOPICS = (
    '/follow/state', '/follow/target', '/follow/filtered_target',
    '/follow/candidate', '/cmd_vel', '/bunker_status', '/follow/guard_state',
    '/follow/depth_state', '/follow/path_clear',
)
CONDITIONS = (
    ('S1_2p4m', 2.4, 0, 'Tag 正前方静止', ()),
    ('S1_3m', 3.0, 0, 'Tag 正前方静止', ()),
    ('S2_L', 2.4, 10, 'Tag 左偏 10° 静止', ()),
    ('S2_R', 2.4, -10, 'Tag 右偏 10° 静止', ()),
    ('S3_L', 2.4, 20, 'Tag 左偏 20° 静止', ()),
    ('S3_R', 2.4, -20, 'Tag 右偏 20° 静止', ()),
    ('M1', 2.4, 0, '以 1.5 m/s 直线远离 0.75 m（约 0.50 秒）', ('Tag 到终点',)),
    ('M2_L', 2.4, 0, '以 1.5 m/s 从中线左移 1.50 m（约 1 秒）', ('Tag 到终点',)),
    ('M2_R', 2.4, 0, '以 1.5 m/s 从中线右移 1.50 m（约 1 秒）', ('Tag 到终点',)),
)


def placement(forward, angle):
    left = forward * tan(radians(angle))
    if not angle:
        return forward, left, f'起始 {forward:.2f} m / 0°'
    side = '左' if left > 0 else '右'
    return hypot(forward, left), left, (
        f'沿中心线前方 {forward:.2f} m，再向{side}横移 {abs(left):.3f} m / {angle:+d}°'
    )


def trial_plan():
    return {
        f'{name}_R{repeat}': (distance, angle, route, events)
        for name, distance, angle, route, events in CONDITIONS
        for repeat in range(1, 4)
    }


def event_time():
    return {'unix_ns': time.time_ns(), 'monotonic_ns': time.monotonic_ns()}


def open_window(ros2, session, plan, selected):
    # System Qt must use the host GTK schemas when launched from the VS Code snap.
    for key in ('GSETTINGS_SCHEMA_DIR', 'GTK_PATH', 'GTK_EXE_PREFIX',
                'GTK_IM_MODULE_FILE', 'XDG_DATA_DIRS'):
        inherited = os.environ.get(key, '').split(':')
        paths = [path for path in inherited if '/snap/code/' not in path]
        if paths != inherited:
            if any(paths):
                os.environ[key] = ':'.join(paths)
            else:
                os.environ.pop(key, None)

    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions
    from bunker_msgs.msg import BunkerStatus
    from geometry_msgs.msg import Twist, TwistStamped
    from std_msgs.msg import String
    from std_srvs.srv import SetBool
    from python_qt_binding.QtCore import QTimer
    from python_qt_binding.QtGui import QColor
    from python_qt_binding.QtWidgets import (
        QApplication, QComboBox, QDoubleSpinBox, QFormLayout, QHBoxLayout,
        QLabel, QLineEdit, QPushButton, QVBoxLayout, QWidget,
    )
    from collections import deque

    sys.path.insert(0, str(ROOT / 'src' / 'bunker_tag_follower'))
    from bunker_tag_follower.velocity_plot import VelocityPlot

    class Recorder(QWidget):
        def __init__(self, node):
            super().__init__()
            self.node = node
            self.setWindowTitle('Bunker 跟随实验录制')
            self.resize(820, 610)
            self.process = None
            self.result = None
            self.phase = 'idle'
            self.stop_future = None
            self.last_guard = None
            self.closing = False
            self.client = node.create_client(SetBool, '/follow/enable')
            self.trial = QComboBox()
            self.trial.addItems(selected)
            self.route = QLabel()
            self.status = QLabel(f'保存位置：{session}')
            self.status.setWordWrap(True)
            self.distance = QDoubleSpinBox()
            self.distance.setRange(0, 100)
            self.angle = QDoubleSpinBox()
            self.angle.setRange(-180, 180)
            self.notes = QLineEdit()
            self.plot = VelocityPlot(True)
            self.plot.series['candidate'] = ('候选', QColor('#0077b6'), deque())
            self.plot.series['reference'] = ('外环参考', QColor('#7143a0'), deque())
            self.start_button = QPushButton('开始录制')
            self.mark_button = QPushButton('标记事件')
            self.stop_button = QPushButton('停止并保存')
            self.retry_button = QPushButton('作废本次并重测')
            self.accept_button = QPushButton('接受并选择下一项')
            form = QFormLayout()
            form.addRow('工况', self.trial)
            form.addRow('实测平面直线距离 (m)', self.distance)
            form.addRow('实测偏角 (°)', self.angle)
            form.addRow('备注', self.notes)
            buttons = QHBoxLayout()
            for button, action in (
                (self.start_button, self.start), (self.mark_button, self.mark_next),
                (self.stop_button, lambda: self.finish('operator_stop')),
                (self.retry_button, self.retry), (self.accept_button, self.accept),
            ):
                buttons.addWidget(button)
                button.clicked.connect(action)
            layout = QVBoxLayout(self)
            layout.addLayout(form)
            layout.addWidget(self.route)
            layout.addWidget(self.status)
            layout.addWidget(self.plot, 1)
            layout.addLayout(buttons)
            self.trial.currentIndexChanged.connect(self.select_trial)
            self.select_trial()
            qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT)
            node.create_subscription(String, '/follow/guard_state', self.on_guard, 20)
            node.create_subscription(String, '/follow/state', self.on_follow, qos)
            node.create_subscription(TwistStamped, '/follow/candidate',
                                     lambda msg: self.on_twist('candidate', msg.twist), qos)
            node.create_subscription(Twist, '/cmd_vel',
                                     lambda msg: self.on_twist('output', msg), qos)
            node.create_subscription(BunkerStatus, '/bunker_status', self.on_speed, qos)
            self.timer = QTimer(self)
            self.timer.timeout.connect(self.tick)
            self.timer.start(25)

        def update_buttons(self):
            idle = self.phase == 'idle'
            self.trial.setEnabled(idle and self.result is None)
            self.start_button.setEnabled(idle and self.result is None)
            self.stop_button.setEnabled(self.phase in ('starting', 'recording'))
            self.mark_button.setEnabled(self.phase == 'recording' and bool(self.markers))
            self.mark_button.setText(self.markers[0] if self.mark_button.isEnabled() else '标记事件')
            self.retry_button.setEnabled(idle and self.result is not None)
            self.accept_button.setEnabled(idle and self.result is not None)

        def select_trial(self):
            forward, angle, route, _ = plan[self.trial.currentText()]
            distance, _, instructions = placement(forward, angle)
            self.distance.setValue(distance)
            self.angle.setValue(angle)
            self.route.setText(f'{instructions} · {route}')
            self.markers = []
            self.update_buttons()

        def start(self):
            if (not self.client.service_is_ready() or self.last_guard is None or
                    time.monotonic() - self.last_guard[0] > 0.5 or
                    self.last_guard[1] != 'disabled'):
                self.status.setText('请先在控制面板禁用跟随，并确认保护状态为 disabled。')
                return
            name = self.trial.currentText()
            forward, angle, route, markers = plan[name]
            distance, left, _ = placement(forward, angle)
            self.directory = session / f'{name}_{datetime.now():%H%M%S_%f}'
            self.directory.mkdir()
            self.result = {
                'trial': name, 'planned_distance_m': distance, 'planned_angle_deg': angle,
                'planned_forward_m': forward, 'planned_left_m': left,
                'measured_distance_m': self.distance.value(),
                'measured_angle_deg': self.angle.value(), 'route': route,
                'events': [], 'review': 'pending',
            }
            self.start_clock = time.monotonic()
            self.markers = ['开始口令', *markers]
            self.armed = False
            self.stale_target_pause = False
            self.last_follow_state = None
            self.stop_future = None
            self.samples = []
            self.csv_file = (self.directory / 'velocity.csv').open('w', newline='')
            self.writer = csv.writer(self.csv_file)
            self.writer.writerow(('elapsed_s', 'source', 'linear_mps', 'angular_rps'))
            for _, _, samples in self.plot.series.values():
                samples.clear()
            self.plot.history = False
            try:
                with (self.directory / 'recorder.log').open('w') as log:
                    self.process = subprocess.Popen(
                        [ros2, 'bag', 'record', '-o', str(self.directory / 'bag'), *TOPICS],
                        stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
                        start_new_session=True,
                    )
            except OSError as error:
                self.finish(f'recorder_error: {error}')
                return
            self.phase = 'starting'
            self.status.setText('正在准备录包，请保持跟随禁用。')
            self.mark('record_clicked')
            self.distance.setEnabled(False)
            self.angle.setEnabled(False)
            self.update_buttons()

        def mark(self, label):
            self.result['events'].append({'label': label, **event_time()})

        def mark_next(self):
            self.mark(self.markers.pop(0))
            self.update_buttons()

        def sample(self, source, linear, angular):
            if self.phase not in ('starting', 'recording', 'stopping'):
                return
            if isfinite(linear) and isfinite(angular):
                elapsed = time.monotonic() - self.start_clock
                self.samples.append((source, elapsed, linear, angular))
                self.writer.writerow((f'{elapsed:.6f}', source, linear, angular))
                self.plot.record(source, elapsed, linear, angular)

        def on_twist(self, source, twist):
            self.sample(source, twist.linear.x, twist.angular.z)

        def on_speed(self, msg):
            self.sample('measured', msg.linear_velocity, msg.angular_velocity)

        def on_guard(self, msg):
            state = msg.data
            self.last_guard = (time.monotonic(), state)
            if self.phase not in ('starting', 'recording'):
                return
            if state == 'enabled':
                if not self.armed or self.stale_target_pause:
                    self.armed = True
                    self.stale_target_pause = False
                    self.mark('guard_enabled')
                    if self.phase == 'starting':
                        self.mark('enabled_before_recorder_ready')
                        self.status.setText('跟随已使能，正在准备录包。rosbag 可能缺少起步片段。')
            elif state == 'stale_command_stamp':
                if not self.stale_target_pause:
                    self.stale_target_pause = True
                    self.mark('guard: stale_command_stamp')
                    self.status.setText('目标观测已过期，录制继续。恢复识别后可重新使能。')
            elif state == 'disabled' and self.stale_target_pause:
                return
            elif state != 'disabled' or self.armed:
                self.finish(f'guard: {state}')

        def on_follow(self, msg):
            if self.phase not in ('starting', 'recording', 'stopping'):
                return
            state = json.loads(msg.data)
            linear = state.get('reference_linear_mps')
            angular = state.get('reference_angular_rps')
            if isinstance(linear, (int, float)) and isinstance(angular, (int, float)):
                self.sample('reference', linear, angular)
            previous_state = self.last_follow_state
            follow_state = state['state']
            self.last_follow_state = follow_state
            if self.phase == 'stopping' or not self.armed:
                return
            if follow_state in ('target_missing_or_rejected', 'observation_timeout', 'target_timeout'):
                if follow_state != previous_state:
                    self.mark(f'follow: {follow_state}')
                    self.status.setText('有效目标观测中断，录制继续。')
            elif self.phase == 'recording' and follow_state in (
                'too_close', 'waiting_for_speed_feedback', 'out_of_range',
                'invalid_or_behind', 'invalid_position', 'invalid_filter_measurement',
            ):
                self.finish(f'follow: {follow_state}')

        def finish(self, reason):
            if self.phase in ('stopping', 'finalizing') or self.result is None:
                return
            self.result['outcome'] = reason
            self.mark(reason)
            request = SetBool.Request(data=False)
            self.stop_future = self.client.call_async(request) if self.client.service_is_ready() else None
            self.phase = 'stopping'
            self.deadline = time.monotonic() + 1.0
            self.status.setText(f'结束试次：{reason}。正在请求禁用跟随并保存。')
            self.update_buttons()

        def tick(self):
            if shutdown_requested and not self.closing:
                self.close()
                return
            for _ in range(24):
                rclpy.spin_once(self.node, timeout_sec=0)
            now = time.monotonic()
            if self.phase == 'starting':
                output = (self.directory / 'recorder.log').read_text(errors='replace')
                if self.process.poll() is not None or now - self.start_clock > 15:
                    self.finish('recorder_not_ready')
                elif 'Recording...' in output and all(
                        f"Subscribed to topic '{topic}'" in output for topic in TOPICS):
                    self.phase = 'recording'
                    self.mark('recorder_ready')
                    if self.stale_target_pause:
                        self.status.setText('录制中。目标观测已过期，恢复识别后可重新使能。')
                    elif self.armed:
                        self.status.setText('录制中。跟随已提前使能，rosbag 可能缺少起步片段。')
                    else:
                        self.status.setText('录制中。移动工况先静止 2 秒，再用开始口令标记，'
                                            '同时在控制面板使能跟随。')
                    self.update_buttons()
            elif self.phase == 'recording':
                if self.process.poll() is not None:
                    self.finish('recorder_exited')
                elif self.last_guard is None or now - self.last_guard[0] > 0.5:
                    self.finish('guard_heartbeat_missing')
            elif self.phase == 'stopping' and now >= self.deadline:
                if self.process is not None and self.process.poll() is None:
                    self.process.send_signal(signal.SIGINT)
                self.deadline = now + 15
                self.phase = 'finalizing'
            elif self.phase == 'finalizing':
                if self.process is None or self.process.poll() is not None:
                    self.save()
                elif now >= self.deadline:
                    self.process.kill()
            if self.phase in ('starting', 'recording', 'stopping'):
                self.plot.refresh(now - self.start_clock)

        def save_result(self):
            self.result['notes'] = self.notes.text()
            (self.directory / 'trial.json').write_text(
                json.dumps(self.result, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')

        def save(self):
            self.csv_file.close()
            self.result['bag_complete'] = (self.directory / 'bag' / 'metadata.yaml').is_file()
            self.result['disable_confirmed'] = False
            if self.stop_future is not None and self.stop_future.done():
                response = self.stop_future.result()
                self.result['disable_confirmed'] = bool(response and response.success)
            self.save_result()
            for _, _, samples in self.plot.series.values():
                samples.clear()
            if self.samples:
                self.plot.show_history(self.samples)
                self.plot.repaint()
                self.result['plot_saved'] = self.plot.grab().save(str(self.directory / 'velocity.png'))
                self.save_result()
            self.phase = 'idle'
            self.distance.setEnabled(True)
            self.angle.setEnabled(True)
            self.process = None
            stop_status = ('已收到禁用确认，请确认车已停。' if self.result['disable_confirmed']
                           else '禁用未确认，请立即在控制面板禁用并确认车辆已停。')
            self.status.setText(f'{self.result["outcome"]} · {stop_status}\n{self.directory}')
            self.update_buttons()
            if self.closing:
                self.close()

        def retry(self):
            self.result['review'] = 'rejected'
            self.save_result()
            self.result = None
            self.notes.clear()
            self.status.setText('原试次已标记作废。重新摆位并确认停车后，点击开始录制。')
            self.update_buttons()

        def accept(self):
            self.result['review'] = 'accepted'
            self.save_result()
            self.result = None
            self.notes.clear()
            index = self.trial.currentIndex()
            if index + 1 < self.trial.count():
                self.trial.setCurrentIndex(index + 1)
                self.status.setText('请准备下一工况，点击开始录制后开始。')
            else:
                self.status.setText('已到最后一个工况，可通过下拉框选择其他试次。')
            self.update_buttons()

        def closeEvent(self, event):
            if self.phase != 'idle':
                self.closing = True
                self.finish('window_closed')
                event.ignore()
                return
            event.accept()

    shutdown_requested = False

    def request_shutdown(signum, frame):
        nonlocal shutdown_requested
        shutdown_requested = True

    app = QApplication([])
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('follow_experiment_recorder')
    previous_handlers = {
        sig: signal.signal(sig, request_shutdown) for sig in (signal.SIGINT, signal.SIGTERM)
    }
    try:
        window = Recorder(node)
        window.show()
        app.exec_()
    finally:
        for sig, handler in previous_handlers.items():
            signal.signal(sig, handler)
        node.destroy_node()
        rclpy.shutdown()


def main():
    plan = trial_plan()
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--list', action='store_true', help='仅列出试次')
    parser.add_argument('--trial', nargs='+', choices=plan, help='只录指定试次')
    parser.add_argument('--output', type=Path, default=Path.home() / '.ros/follow_experiments')
    args = parser.parse_args()
    if args.list:
        for name, (forward, angle, route, _) in plan.items():
            _, _, instructions = placement(forward, angle)
            print(f'{name:10s}  {instructions} · {route}')
        return
    ros2 = shutil.which('ros2')
    if ros2 is None:
        parser.error('找不到 ros2，请先执行 source setup_humble.bash')
    selected = list(dict.fromkeys(args.trial or plan))
    session = args.output.expanduser().resolve() / datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    session.mkdir(parents=True)
    shutil.copy2(ROOT / 'follow_config.yaml', session / 'follow_config.yaml')
    print(f'本轮录制 {len(selected)} 次，输出目录 {session}')
    open_window(ros2, session, plan, selected)


if __name__ == '__main__':
    main()
