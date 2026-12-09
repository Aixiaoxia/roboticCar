"""Adapt fresh AprilTag observations into preview commands; never drive hardware."""
import json
import math
import time
from collections import deque
from copy import deepcopy
from dataclasses import replace

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped, Twist, TwistStamped
from rcl_interfaces.msg import SetParametersResult
from std_msgs.msg import String
from apriltag_msgs.msg import AprilTagDetectionArray
from bunker_follow_msgs.msg import VelocityCandidate
from tf2_ros import Buffer, TransformListener, TransformException

from .kalman import PlanarKalmanFilter
from .follow_pi import (FollowPI, KI_PARAMETERS, OUTER_PI_KP_PARAMETERS, PD_PARAMETERS,
                        SPEED_PD_PARAMETERS, PIConfig)
from .runtime import initialize_runtime
from .policy import Command, FollowConfig, follow_target, optical_to_planar


def twist(command):
    msg = Twist()
    msg.linear.x, msg.angular.z = command.linear, command.angular
    return msg


class TagFollower(Node):
    def __init__(self):
        super().__init__('tag_follower')
        defaults = dict(mode='handheld', camera_frame='camera_color_optical_frame',
                        base_frame='base_link', tag_frame='target_tag', tag_id=0,
                        detections_topic='/apriltag/detections', observation_timeout=0.25,
                        minimum_margin=20.0, acquire_frames=1, control_rate=20.0,
                        centered_forward_mount=False, hardware=False)
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.settings = {name: self.get_parameter(name).value for name in defaults}
        if self.settings['mode'] not in ('handheld', 'mounted'):
            raise ValueError('mode must be handheld or mounted')
        if (self.settings['acquire_frames'] < 1 or self.settings['observation_timeout'] <= 0
                or self.settings['control_rate'] <= 0):
            raise ValueError('Invalid tracking timing parameters')
        values = {}
        for name, value in vars(FollowConfig()).items():
            self.declare_parameter(name, value)
            values[name] = self.get_parameter(name).value
        self.config = FollowConfig(**values)
        pi_values = {}
        for name, value in vars(PIConfig()).items():
            self.declare_parameter(name, value)
            pi_values[name] = self.get_parameter(name).value
        self.pi_config = PIConfig(**pi_values)
        self.controller = None
        self.speed_feedback = self.speed_acceleration = self.guard_state = self.guard_output = None
        self.previous_candidate = Command()
        self.last_control_time = None
        if self.pi_config.controller_mode != 'proportional':
            self.controller = FollowPI(self.config, self.pi_config)
        from bunker_msgs.msg import BunkerStatus
        self.create_subscription(BunkerStatus, '/bunker_status', self.on_speed, 1)
        if self.settings['hardware']:
            self.create_subscription(String, '/follow/guard_state', self.on_guard, 1)
            self.create_subscription(Twist, '/cmd_vel', self.on_guard_output, 1)
        for name, value in {'kf.enabled': True, 'kf.position_std': .04,
                            'kf.acceleration_std': 2., 'kf.initial_velocity_std': 1.}.items():
            self.declare_parameter(name, value)
        self.kf_enabled = self.get_parameter('kf.enabled').value
        self.kf = PlanarKalmanFilter(
            position_std=self.get_parameter('kf.position_std').value,
            acceleration_std=self.get_parameter('kf.acceleration_std').value,
            initial_velocity_std=self.get_parameter('kf.initial_velocity_std').value,
            max_gap=self.settings['observation_timeout'])
        self.raw_position = None
        self.relative_velocity = None
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.pending = deque(maxlen=16)
        self.observation = None
        self.last_seen_stamp = -1
        self.last_accepted_stamp = -1
        self.stable_count = 0
        self.reason = 'waiting_for_target'
        self.sub = self.create_subscription(
            AprilTagDetectionArray, self.settings['detections_topic'], self.on_detection,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.candidate_pub = self.create_publisher(TwistStamped, '/follow/candidate', 1)
        self.guard_pub = self.create_publisher(VelocityCandidate, '/follow/guard_candidate', 1)
        self.preview_pub = self.create_publisher(Twist, '/follow/cmd_vel_preview', 1)
        self.target_pub = self.create_publisher(PoseStamped, '/follow/target', 1)
        self.filtered_target_pub = self.create_publisher(PoseStamped, '/follow/filtered_target', 1)
        self.state_pub = self.create_publisher(String, '/follow/state', 1)
        self.add_on_set_parameters_callback(self.update_control_parameters)
        self.timer = self.create_timer(1.0/self.settings['control_rate'], self.tick)
        self.get_logger().info('Mode: %s; output is preview only' % self.settings['mode'])

    def update_control_parameters(self, parameters):
        editable = ('controller_mode', *OUTER_PI_KP_PARAMETERS, *PD_PARAMETERS,
                    *KI_PARAMETERS, *SPEED_PD_PARAMETERS)
        changes = {p.name: p.value for p in parameters if p.name in editable}
        if not changes:
            return SetParametersResult(successful=True)
        if self.settings['hardware'] and (
                self.guard_state is None or self.guard_state[0] == 'enabled'
                or time.monotonic() - self.guard_state[1] > 0.2):
            return SetParametersResult(successful=False, reason='请先禁用跟随并确认保护节点在线')
        try:
            config = replace(self.pi_config, **changes)
        except (TypeError, ValueError) as error:
            return SetParametersResult(successful=False, reason=str(error))
        self.pi_config = config
        self.controller = (None if config.controller_mode == 'proportional'
                           else FollowPI(self.config, config))
        self.previous_candidate = Command()
        self.last_control_time = self.speed_acceleration = None
        return SetParametersResult(successful=True)

    def reset_target(self, reason):
        self.pending.clear()
        self.observation = None
        self.kf.reset()
        self.raw_position = self.relative_velocity = None
        self.stable_count = 0
        self.reason = reason
        if self.controller:
            self.controller.reset()

    def on_speed(self, msg):
        speed = Command(msg.linear_velocity, msg.angular_velocity)
        if not all(math.isfinite(value) for value in (speed.linear, speed.angular)):
            self.speed_feedback = self.speed_acceleration = None
            return
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        previous = self.speed_feedback
        received = time.monotonic()
        self.speed_feedback = (speed, stamp, received)
        if previous is not None and self.controller and self.controller.pid:
            last_speed, last_stamp, last_received = previous
            dt = (stamp - last_stamp) / 1e9
            timeout = self.pi_config.speed_feedback_timeout
            if 0.001 <= dt <= timeout and received - last_received <= timeout:
                # First-order low-pass filter on the acceleration estimate (100 ms).
                filtered = self.speed_acceleration or Command()
                retention = 0.1 / (0.1 + dt)
                self.speed_acceleration = Command(
                    retention * filtered.linear + (speed.linear - last_speed.linear) / (0.1 + dt),
                    retention * filtered.angular + (speed.angular - last_speed.angular) / (0.1 + dt))
                return
        self.speed_acceleration = None

    def measured_speed(self, ros_now, steady_now):
        if self.speed_feedback is not None:
            speed, stamp, received = self.speed_feedback
            timeout = self.pi_config.speed_feedback_timeout
            if -0.05 <= (ros_now - stamp) / 1e9 <= timeout and steady_now - received <= timeout:
                return speed
        return None

    def on_guard(self, msg):
        self.guard_state = (msg.data, time.monotonic())
        if self.controller and msg.data != 'enabled':
            self.controller.reset()

    def on_guard_output(self, msg):
        self.guard_output = (Command(msg.linear.x, msg.angular.z), time.monotonic())

    def integration_periods(self, ros_now, steady_now):
        previous_time = self.last_control_time
        self.last_control_time = ros_now
        dt = 0.0 if previous_time is None else (ros_now - previous_time) / 1e9
        dt = max(0.0, min(dt, 2.0 / self.settings['control_rate']))
        if not self.settings['hardware']:
            return dt, dt
        if (self.guard_state is None or self.guard_state[0] != 'enabled'
                or steady_now - self.guard_state[1] > 0.2):
            self.controller.reset()
            return 0.0, 0.0
        if self.guard_output is None or steady_now - self.guard_output[1] > 0.2:
            return 0.0, 0.0
        applied = self.guard_output[0]
        # Suspend integration on axes still limited by the independent guard.
        return (dt if math.isclose(applied.linear, self.previous_candidate.linear, abs_tol=1e-6) else 0.0,
                dt if math.isclose(applied.angular, self.previous_candidate.angular, abs_tol=1e-6) else 0.0)

    def on_detection(self, msg):
        stamp = msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec
        age = (self.get_clock().now().nanoseconds-stamp)/1e9
        if not -0.05 <= age <= self.settings['observation_timeout']:
            return  # A late frame cannot replace the last accepted observation.
        if stamp <= self.last_seen_stamp:
            return  # Repeated messages must not keep a stale target alive.
        self.last_seen_stamp = stamp
        valid = [d for d in msg.detections if d.id == self.settings['tag_id']
                 and d.family == 'tag36h11' and d.hamming == 0
                 and math.isfinite(d.decision_margin)
                 and d.decision_margin >= self.settings['minimum_margin']]
        if len(valid) > 1 or msg.header.frame_id != self.settings['camera_frame']:
            self.reset_target('target_missing_or_rejected')
            return
        if not valid:
            # A missed frame does not renew the last observation's deadline.
            if self.observation is None and not self.pending:
                self.reason = 'target_missing_or_rejected'
            return
        self.pending.append((stamp, msg.header, time.monotonic()))

    def update_target(self):
        if not self.pending:
            return
        now = self.get_clock().now().nanoseconds
        steady_now = time.monotonic()
        timeout = self.settings['observation_timeout']
        while self.pending:
            stamp, _, received = self.pending[0]
            if -0.05 <= (now-stamp)/1e9 <= timeout and steady_now-received <= timeout:
                break
            self.pending.popleft()
        if not self.pending:
            if self.observation is None:
                self.reset_target('observation_timeout')
            return

        optical_planar = (self.settings['mode'] == 'handheld'
                          or self.settings['centered_forward_mount'])
        # Detection and TF arrive on separate topics. Keep newer pending frames
        # when an earlier, still-fresh frame is the newest one with a transform.
        for stamp, header, received in reversed(self.pending):
            frame = header.frame_id if optical_planar else self.settings['base_frame']
            try:
                transform = self.buffer.lookup_transform(
                    frame, self.settings['tag_frame'], Time.from_msg(header.stamp)).transform
                break
            except TransformException:
                continue
        else:
            self.reason = 'waiting_for_matching_tf'
            return
        t = transform.translation
        forward, left = optical_to_planar(t.x, t.y, t.z) if optical_planar else (t.x, t.y)
        if not all(math.isfinite(v) for v in (forward, left, t.z)):
            self.reset_target('invalid_position')
            return
        if self.last_accepted_stamp >= 0 and (stamp-self.last_accepted_stamp)/1e9 > timeout:
            self.stable_count = 0
        self.raw_position = (forward, left)
        if self.kf_enabled:
            try:
                forward, left, vf, vl = self.kf.update(forward, left, stamp/1e9)
            except ValueError:
                self.reset_target('invalid_filter_measurement')
                return
            self.relative_velocity = (vf, vl)
        else:
            self.relative_velocity = None
        self.last_accepted_stamp = stamp
        self.stable_count += 1
        self.observation = (forward, left, header, received)
        while self.pending and self.pending[0][0] <= stamp:
            self.pending.popleft()
        pose = PoseStamped()
        pose.header.stamp = header.stamp
        pose.header.frame_id = frame
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = t.x, t.y, t.z
        pose.pose.orientation = transform.rotation
        self.target_pub.publish(pose)
        filtered_pose = deepcopy(pose)
        if optical_planar:
            filtered_pose.pose.position.x = -left
            filtered_pose.pose.position.z = forward
        else:
            filtered_pose.pose.position.x = forward
            filtered_pose.pose.position.y = left
        self.filtered_target_pub.publish(filtered_pose)

    def tick(self):
        self.update_target()
        command = Command()
        reference = Command()
        forward = left = None
        control_position = (None, None)
        now = self.get_clock().now()
        steady_now = time.monotonic()
        stamp = now.to_msg()
        if self.observation:
            forward, left, header, received = self.observation
            age = (now.nanoseconds-header.stamp.sec*10**9-header.stamp.nanosec)/1e9
            if (not -0.05 <= age <= self.settings['observation_timeout']
                    or time.monotonic()-received > self.settings['observation_timeout']):
                self.reset_target('target_timeout')
            elif self.stable_count < self.settings['acquire_frames']:
                self.reason = 'acquiring'
            else:
                control_position = (forward, left)
                command, self.reason = follow_target(forward, left, self.config)
                # Smoothing must not delay raw close/range stops or large-angle alignment.
                raw_command, raw_reason = follow_target(*self.raw_position, self.config)
                if raw_reason in ('invalid_or_behind', 'too_close', 'out_of_range',
                                  'holding_distance', 'aligning'):
                    command, self.reason = raw_command, raw_reason
                    control_position = self.raw_position
                stamp = header.stamp
        if self.controller:
            linear_dt, angular_dt = self.integration_periods(now.nanoseconds, steady_now)
            measured = self.measured_speed(now.nanoseconds, steady_now)
            rates = None
            if self.controller.pd and self.relative_velocity is not None and forward is not None:
                radius = math.hypot(forward, left)
                if radius > 0:
                    vx, vy = self.relative_velocity
                    rates = Command((forward * vx + left * vy) / radius,
                                    (forward * vy - left * vx) / radius**2)
            command, reference, self.reason = self.controller.step(
                *control_position, self.reason, linear_dt, angular_dt, measured, rates=rates,
                acceleration=self.speed_acceleration if measured is not None else None)
            self.previous_candidate = command
        else:
            reference = command
        candidate = TwistStamped()
        candidate.header.stamp = stamp
        candidate.header.frame_id = 'handheld_preview' if self.settings['mode'] == 'handheld' else self.settings['base_frame']
        candidate.twist = twist(command)
        guarded = VelocityCandidate()
        guarded.header = candidate.header
        guarded.twist = candidate.twist
        guarded.tracking_valid = self.reason in ('following', 'aligning', 'holding_distance')
        self.guard_pub.publish(guarded)
        self.candidate_pub.publish(candidate)
        self.preview_pub.publish(candidate.twist)
        raw_forward, raw_left = self.raw_position or (None, None)
        vf, vl = self.relative_velocity or (None, None)
        derivative = self.controller.derivative if self.controller else Command()
        speed_d = self.controller.speed_derivative if self.controller else Command()
        state = dict(mode=self.settings['mode'], kf_enabled=self.kf_enabled,
                     raw_forward_m=raw_forward, raw_left_m=raw_left,
                     relative_forward_velocity_mps=vf, relative_left_velocity_mps=vl,
                     centered_forward_mount=self.settings['centered_forward_mount'], state=self.reason,
                     forward_m=forward, left_m=left, acquired_frames=self.stable_count,
                     controller_mode=self.pi_config.controller_mode,
                     outer_pi_kp_parameters={name: getattr(self.pi_config, name)
                                             for name in OUTER_PI_KP_PARAMETERS},
                     pd_parameters={name: getattr(self.pi_config, name) for name in PD_PARAMETERS},
                     ki_parameters={name: getattr(self.pi_config, name) for name in KI_PARAMETERS},
                     speed_pd_parameters={name: getattr(self.pi_config, name)
                                          for name in SPEED_PD_PARAMETERS},
                     linear_speed_d_term_mps=speed_d.linear,
                     angular_speed_d_term_rps=speed_d.angular,
                     pd_distance_term_mps=derivative.linear,
                     pd_heading_term_rps=derivative.angular,
                     reference_linear_mps=reference.linear, reference_angular_rps=reference.angular,
                     linear_mps=command.linear, angular_rps=command.angular)
        self.state_pub.publish(String(data=json.dumps(state, allow_nan=False)))


def main():
    initialize_runtime()
    node = TagFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.guard_pub.publish(VelocityCandidate())
        node.candidate_pub.publish(TwistStamped())
        node.preview_pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
