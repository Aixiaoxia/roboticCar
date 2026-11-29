"""Single-window image, status and explicit enable/stop controls."""
import csv
from datetime import datetime
import json
from math import isfinite
from pathlib import Path
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from bunker_msgs.msg import BunkerStatus
from geometry_msgs.msg import Twist, TwistStamped
from sensor_msgs.msg import Image
from std_msgs.msg import String
from std_srvs.srv import SetBool
from python_qt_binding.QtCore import Qt, QTimer
from python_qt_binding.QtGui import QImage, QPixmap
from python_qt_binding.QtWidgets import (
    QApplication, QDialog, QFileDialog, QGridLayout, QWidget, QLabel, QPushButton,
    QVBoxLayout, QHBoxLayout)


from .velocity_plot import VelocityPlot

HISTORY_DIR = Path.home() / '.ros' / 'follow_velocity'
CSV_FIELDS = ('elapsed_s', 'source', 'linear_mps', 'angular_rps')


class ControlPanel(QWidget):
    def __init__(self, node):
        super().__init__()
        self.node = node
        self.setWindowTitle('Bunker AprilTag 跟随')
        self.resize(1100, 680)
        self.client = node.create_client(SetBool, '/follow/enable')
        self.pending = None
        hardware = node.declare_parameter('hardware', False).value
        self.history_output_source = 'output' if hardware else 'guarded_preview'
        self.warning = QLabel('实车模式：使能后车辆可能立即移动' if hardware else '预览模式：仅计算速度')
        self.warning.setStyleSheet('font-size: 18px; font-weight: bold;')
        self.picture = QLabel('等待 /apriltag/image_overlay')
        self.picture.setAlignment(Qt.AlignCenter)
        self.picture.setMinimumSize(480, 360)
        self.proximity_alert = QLabel()
        self.proximity_alert.setStyleSheet(
            'background-color: #a61b1b; color: white; font-size: 20px; '
            'font-weight: bold; padding: 8px 16px;')
        self.proximity_alert.setAttribute(Qt.WA_TransparentForMouseEvents)
        self.proximity_alert.hide()
        self.proximity_alerts = {}
        camera_view = QWidget()
        camera_layout = QGridLayout(camera_view)
        camera_layout.setContentsMargins(0, 0, 0, 0)
        camera_layout.addWidget(self.picture, 0, 0)
        camera_layout.addWidget(self.proximity_alert, 0, 0, Qt.AlignTop | Qt.AlignHCenter)
        self.velocity_plot = VelocityPlot(hardware)
        self.history_file = None
        self.record_button = QPushButton('开始记录速度')
        self.record_button.clicked.connect(self.toggle_recording)
        self.history_status = QLabel()
        self.history_dialog = None
        load_button = QPushButton('加载历史曲线')
        load_button.clicked.connect(self.load_history)
        history_buttons = QHBoxLayout()
        history_buttons.addWidget(self.record_button)
        history_buttons.addWidget(load_button)
        history_buttons.addWidget(self.history_status, 1)
        self.guard = QLabel('保护：等待状态')
        self.follow = QLabel('目标：等待状态')
        self.depth = QLabel('深度：等待状态')
        self.result = QLabel('启动后默认未使能')
        self.enable = QPushButton('使能跟随')
        self.stop = QPushButton('停止 / 禁用')
        self.stop.setStyleSheet('background-color: #c83232; color: white; font-size: 20px;')
        self.enable.setMinimumHeight(45)
        self.stop.setMinimumHeight(45)
        self.enable.clicked.connect(lambda: self.request(True))
        self.stop.clicked.connect(lambda: self.request(False))
        buttons = QHBoxLayout()
        buttons.addWidget(self.enable)
        buttons.addWidget(self.stop)
        layout = QVBoxLayout(self)
        layout.addWidget(self.warning)
        monitoring = QHBoxLayout()
        monitoring.addWidget(camera_view, 3)
        monitoring.addWidget(self.velocity_plot, 2)
        layout.addLayout(monitoring, 1)
        layout.addLayout(history_buttons)
        for widget in (self.guard, self.follow, self.depth, self.result):
            layout.addWidget(widget)
        layout.addLayout(buttons)
        self.last = {}
        output_topic = '/cmd_vel' if hardware else '/follow/cmd_vel_guarded_preview'
        velocity_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.subscriptions = [
            node.create_subscription(TwistStamped, '/follow/candidate',
                                     lambda msg: self.record_twist('candidate', msg.twist), velocity_qos),
            node.create_subscription(Twist, output_topic,
                                     lambda msg: self.record_twist('output', msg), velocity_qos),
            node.create_subscription(String, '/follow/guard_state', self.on_guard, 1),
            node.create_subscription(String, '/follow/state', self.on_follow, 1),
            node.create_subscription(String, '/follow/depth_state', self.on_depth, 1),
            node.create_subscription(Image, '/apriltag/image_overlay', self.on_image,
                                     QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))]
        if hardware:
            self.subscriptions.append(node.create_subscription(
                BunkerStatus, '/bunker_status', self.on_speed, velocity_qos))
        self.plot_timer = QTimer(self)
        self.plot_timer.timeout.connect(lambda: self.velocity_plot.refresh(time.monotonic()))
        self.plot_timer.start(100)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.poll)
        self.timer.start(20)

    def record_twist(self, source, msg):
        self.record_velocity(source, msg.linear.x, msg.angular.z)

    def on_speed(self, msg):
        self.record_velocity('measured', msg.linear_velocity, msg.angular_velocity)

    def record_velocity(self, source, linear, angular):
        if not (isfinite(linear) and isfinite(angular)):
            return
        received = time.monotonic()
        self.velocity_plot.record(source, received, linear, angular)
        if self.history_file is not None:
            try:
                if source == 'output':
                    source = self.history_output_source
                self.history_writer.writerow((f'{received - self.recording_start:.6f}',
                                              source, linear, angular))
            except OSError as error:
                self.stop_recording()
                self.history_status.setText(f'记录写入失败：{error}')

    def toggle_recording(self):
        if self.history_file is not None:
            self.stop_recording()
            return
        path = HISTORY_DIR / datetime.now().strftime('velocity_%Y%m%d_%H%M%S_%f.csv')
        try:
            HISTORY_DIR.mkdir(parents=True, exist_ok=True)
            self.history_file = path.open('x', encoding='utf-8', newline='', buffering=1)
            self.history_writer = csv.writer(self.history_file)
            self.history_writer.writerow(CSV_FIELDS)
        except OSError as error:
            self.stop_recording()
            self.history_status.setText(f'无法开始记录：{error}')
            return
        self.recording_start = time.monotonic()
        self.record_button.setText('停止记录')
        self.history_status.setText(f'正在记录：{path.name}')

    def stop_recording(self):
        if self.history_file is None:
            return
        file = self.history_file
        self.history_file = None
        self.record_button.setText('开始记录速度')
        try:
            file.close()
            self.history_status.setText(f'已保存：{file.name}')
        except OSError as error:
            self.history_status.setText(f'保存失败：{error}')

    def load_history(self):
        dialog = QFileDialog(self, '加载速度历史', str(HISTORY_DIR), 'CSV (*.csv)')
        dialog.setAttribute(Qt.WA_DeleteOnClose)
        dialog.setFileMode(QFileDialog.ExistingFile)
        dialog.fileSelected.connect(self.open_history)
        dialog.show()

    def open_history(self, path):
        samples = []
        hardware = False
        try:
            with open(path, encoding='utf-8', newline='') as file:
                rows = csv.DictReader(file)
                if tuple(rows.fieldnames or ()) != CSV_FIELDS:
                    raise ValueError('CSV 列与速度记录格式不符')
                for row in rows:
                    values = tuple(float(row[key]) for key in ('elapsed_s', 'linear_mps', 'angular_rps'))
                    source = row['source']
                    if source not in ('candidate', 'output', 'guarded_preview', 'measured'):
                        raise ValueError('未知的速度来源')
                    if not all(map(isfinite, values)) or values[0] < 0:
                        raise ValueError('时间或速度数值无效')
                    hardware |= source in ('output', 'measured')
                    samples.append(('output' if source == 'guarded_preview' else source, *values))
            if not samples:
                raise ValueError('文件没有速度样本')
        except (OSError, UnicodeError, csv.Error, ValueError, TypeError) as error:
            self.history_status.setText(f'加载失败：{error}')
            return
        if self.history_dialog is not None:
            self.history_dialog.close()
        dialog = QDialog(self)
        dialog.setWindowTitle(f'速度历史 · {Path(path).name}')
        dialog.resize(960, 580)
        plot = VelocityPlot(hardware)
        plot.show_history(samples)
        QVBoxLayout(dialog).addWidget(plot)
        self.history_dialog = dialog
        dialog.show()

    def request(self, enabled):
        if not self.client.service_is_ready():
            self.result.setText('控制服务尚未就绪，请检查跟随节点')
            return None
        request = SetBool.Request()
        request.data = enabled
        future = self.client.call_async(request)
        self.result.setText('正在请求使能' if enabled else '正在请求停止')
        def done(result):
            try:
                response = result.result()
                self.result.setText(('成功：' if response.success else '未通过：') + response.message)
            except Exception as error:
                self.result.setText('服务调用失败：' + str(error))
        future.add_done_callback(done)
        return future

    def on_guard(self, msg):
        self.last['guard'] = time.monotonic()
        self.guard.setText('保护：' + msg.data)

    def on_follow(self, msg):
        self.last['follow'] = time.monotonic()
        alert = None
        try:
            state = json.loads(msg.data)
            forward = state.get('forward_m')
            distance = '--' if forward is None else f'{forward:.2f}'
            position_label = 'KF前方' if state.get('kf_enabled') else '前方'
            self.follow.setText(f"目标：{state['state']} | {position_label} {distance} m | "
                                f"期望前进 {state['linear_mps']:.3f} m/s | "
                                f"转向 {state['angular_rps']:.3f} rad/s")
            if state['state'] == 'too_close':
                alert = 'Tag 距离过近'
        except (ValueError, KeyError, TypeError):
            self.follow.setText('目标状态格式异常')
        self.set_proximity_alert('follow', alert)

    def on_depth(self, msg):
        self.last['depth'] = time.monotonic()
        alert = None
        try:
            state = json.loads(msg.data)
            nearest = state.get('nearest_m')
            text = '--' if nearest is None else f'{nearest:.2f} m'
            self.depth.setText(f"深度：{'通过' if state['clear'] else '停车'} | "
                               f"{state['reason']} | 最近 {text}")
            if state['reason'] == 'near_obstacle':
                alert = f'深度近障 {text}'
        except (ValueError, KeyError, TypeError):
            self.depth.setText('深度状态格式异常')
        self.set_proximity_alert('depth', alert)

    def set_proximity_alert(self, source, text):
        if text:
            self.proximity_alerts[source] = text
        else:
            self.proximity_alerts.pop(source, None)
        if self.proximity_alerts:
            reasons = ' / '.join(self.proximity_alerts.values())
            self.proximity_alert.setText(f'触发过近保护 · {reasons}')
        self.proximity_alert.setVisible(bool(self.proximity_alerts))

    def on_image(self, msg):
        if msg.encoding not in ('bgr8', 'rgb8'):
            return
        self.last['image'] = time.monotonic()
        image = QImage(bytes(msg.data), msg.width, msg.height, msg.step,
                       QImage.Format_RGB888)
        image = image.rgbSwapped() if msg.encoding == 'bgr8' else image.copy()
        self.picture.setPixmap(QPixmap.fromImage(image).scaled(
            self.picture.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation))

    def poll(self):
        if not rclpy.ok():
            self.timer.stop()
            self.close()
            return
        for _ in range(6):
            rclpy.spin_once(self.node, timeout_sec=0)
        now = time.monotonic()
        self.enable.setEnabled(self.client.service_is_ready()
                               and now-self.last.get('guard', 0) < 1)
        for key, widget in [('guard', self.guard), ('follow', self.follow), ('depth', self.depth)]:
            if key in self.last and now-self.last[key] > 1:
                widget.setText(key + '：数据已过期')
                if key in self.proximity_alerts:
                    self.set_proximity_alert(key, None)
        if 'image' in self.last and now-self.last['image'] > 1:
            self.picture.clear()
            self.picture.setText('画面已停止更新')

    def closeEvent(self, event):
        # Closing the panel requests a stop; the terminal owns node lifetimes.
        self.timer.stop()
        self.plot_timer.stop()
        future = self.request(False) if rclpy.ok() else None
        end = time.monotonic()+1.0
        while future is not None and not future.done() and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=.02)
        self.stop_recording()
        event.accept()


def main():
    rclpy.init()
    node = None
    panel = None
    try:
        application = QApplication(sys.argv)
        node = Node('follow_control_panel')
        panel = ControlPanel(node)
        panel.show()
        application.exec_()
    except KeyboardInterrupt:
        pass
    finally:
        if panel is not None:
            panel.stop_recording()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
