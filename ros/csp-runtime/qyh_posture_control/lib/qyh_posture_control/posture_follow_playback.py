#!/usr/bin/env python3
"""Play a timestamped base_link/C4 pose CSV through a dedicated follow session."""
import argparse
import bisect
import csv
import json
import math
import sys
import time
import uuid

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from qyh_posture_msgs.msg import PostureServoTarget, WholeBodyState
from qyh_posture_msgs.srv import WholeBodyControl

AXES = ('x_mm', 'z_mm', 'pitch_deg', 'yaw_deg')
PERIOD = 10_000_000
DEFAULT_PREVIEW_MS = 100.


def read_poses(path):
    times, poses = [], []
    with open(path, newline='', encoding='utf-8-sig') as source:
        for row in csv.DictReader(source):
            stamp = float(row['t_ms'])
            pose = tuple(float(row[k]) for k in AXES)
            if not all(math.isfinite(v) for v in (stamp, *pose)):
                raise ValueError('CSV 包含非有限数值')
            if (not times and stamp != 0) or (times and stamp <= times[-1]):
                raise ValueError('CSV 时间必须从 0 ms 开始并严格递增')
            if not -180 <= pose[3] <= 180 or not -180 <= pose[2] <= 180:
                raise ValueError('CSV 角度超出 ±180°')
            times.append(stamp)
            poses.append(pose)
    if len(times) < 2:
        raise ValueError('CSV 至少需要两个位姿')
    return times, poses


def interpolate(times, poses, t):
    i = bisect.bisect_right(times, t) - 1
    if i >= len(poses) - 1:
        return poses[-1]
    a, b = poses[i:i + 2]
    u = (t - times[i]) / (times[i + 1] - times[i])
    yaw = math.remainder(a[3] + u * math.remainder(b[3] - a[3], 360), 360)
    return (*(a[k] + u * (b[k] - a[k]) for k in range(3)), yaw)


def playback_time(elapsed_ms, duration_ms, rate, preview_ms):
    # Advance only the file lookup. The source stamp and the action clock stay
    # causal. Taper at both boundaries to preserve the exact first/last pose.
    def taper(distance_ms):
        u = min(1., max(0., distance_ms / (10. * preview_ms)))
        return u*u*(3. - 2.*u)

    duration_wall_ms = duration_ms / rate
    if preview_ms == 0. or elapsed_ms >= duration_wall_ms:
        return min(duration_ms, elapsed_ms*rate)
    advance = preview_ms*taper(elapsed_ms)*taper(duration_wall_ms-elapsed_ms)
    return min(duration_ms, (elapsed_ms + advance)*rate)


def near(state, goal):
    actual = state.actual_pose
    return (state.connected and state.actual_pose_valid and
            abs(actual.x_mm - goal[0]) <= 2 and abs(actual.z_mm - goal[1]) <= 2 and
            abs(actual.pitch_deg - goal[2]) <= 1 and
            abs(math.remainder(actual.yaw_deg - goal[3], 360)) <= 1)


class Playback(Node):
    def __init__(self):
        super().__init__('posture_follow_playback')
        self.state = None
        self.received = 0
        self.stream = ''
        self.session = uuid.uuid4().hex
        self.sequence = 0
        self.client = self.create_client(WholeBodyControl, '/posture/wbc/control')
        self.create_subscription(WholeBodyState, '/posture/wbc/state', self.on_state, 1)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.pub = self.create_publisher(PostureServoTarget, '/posture/wbc/servo/target', qos)

    def on_state(self, state):
        self.state, self.received = state, time.monotonic_ns()

    def request(self, command, **kwargs):
        req = WholeBodyControl.Request()
        req.source, req.control_session_id = 'action_player', self.session
        req.command = command
        req.arguments_json = json.dumps(kwargs)
        return self.client.call_async(req)

    def wait_for(self, predicate, timeout):
        deadline = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < deadline:
            if predicate():
                return
            rclpy.spin_once(self, timeout_sec=.02)
        raise RuntimeError('等待主控确认超时')

    @staticmethod
    def result(future):
        response = future.result()
        if not response.accepted:
            raise RuntimeError(f'{response.code}: {response.message}')
        return json.loads(response.data_json or '{}')

    def frame(self, stamp, pose, valid=True):
        self.sequence += 1
        msg = PostureServoTarget()
        msg.header.frame_id = 'base_link'
        msg.header.stamp = Time(nanoseconds=stamp).to_msg()
        msg.producer_id, msg.stream_id = 'action_player', self.stream
        msg.seq, msg.target_kind, msg.valid = self.sequence, msg.POSE, valid
        for k, v in zip(AXES, pose):
            setattr(msg.pose, k, v)
        self.pub.publish(msg)

    def play(self, times, poses, rate, preview_ms=DEFAULT_PREVIEW_MS):
        if not math.isfinite(preview_ms) or not 0 <= preview_ms <= 150:
            raise ValueError('回放预读必须在 0～150 ms 范围内')
        self.wait_for(lambda: self.state is not None and self.client.service_is_ready(), 3)
        if (time.monotonic_ns()-self.received > 250_000_000 or not near(self.state, poses[0]) or self.state.motion_mode != 'point' or
                self.state.requested_mode != 'point' or self.state.owner):
            raise RuntimeError('请先就位到 CSV 首点，退出原控制会话后再播放')
        start = self.request('set_motion_mode', mode='follow', producer_id='action_player',
                             target_kind='pose', source_mode='playback', request_id=uuid.uuid4().hex)
        self.wait_for(start.done, 2)
        self.stream = self.result(start)['stream_id']
        self.wait_for(lambda: self.state.stream_id == self.stream and self.state.follow_phase == 'waiting', 2)
        # Resolve DDS discovery before the first live sample starts the watchdog.
        self.wait_for(lambda: self.pub.get_subscription_count() > 0, 2)
        steady0 = time.monotonic_ns()
        ros0 = self.get_clock().now().nanoseconds
        slot = 0
        previous_slot = None
        first_tracking = final_seq = settled_since = None
        renew = None
        next_renew = steady0
        while rclpy.ok():
            deadline = steady0 + slot * PERIOD
            now = time.monotonic_ns()
            if now < deadline:
                # Keep a callback which wakes near the deadline out of the
                # final 1.5 ms of the slot. Absolute deadlines still skip
                # missed slots if the host scheduler suspends this thread.
                remaining = (deadline-now)*1e-9
                if remaining <= .0015:
                    time.sleep(remaining)
                else:
                    rclpy.spin_once(self, timeout_sec=min(.0025, remaining-.0015))
                continue
            if now - deadline >= 50_000_000:
                raise RuntimeError('播放线程错过有效时间窗')
            slot = (now - steady0) // PERIOD
            # The watchdog expires relative to the last effective sample, one
            # period earlier than a timeout relative to the next deadline.
            if previous_slot is not None and (slot-previous_slot)*PERIOD >= 50_000_000:
                raise RuntimeError('上一帧已超出 50 ms 有效窗口')
            stamp = ros0 + slot * PERIOD
            state = self.state
            if state.fault_latched:
                raise RuntimeError(f'{state.error_code}: {state.message}')
            if (now - self.received > 250_000_000 or state.stream_id != self.stream or
                    state.follow_phase not in ('waiting','preparing','aligning','tracking')):
                raise RuntimeError(state.follow_reason or '跟随会话已中止或反馈过期')
            if renew is not None and renew.done():
                self.result(renew)
                renew = None
            if now >= next_renew:
                if renew is not None:
                    raise RuntimeError('控制会话续租超时')
                renew = self.request('renew', stream_id=self.stream)
                next_renew = now + 1_000_000_000
            if state.follow_phase == 'tracking' and first_tracking is None:
                first_tracking = slot
                self.action_start_steady_ns = steady0 + slot*PERIOD
            if first_tracking is None and now-steady0 > 4_000_000_000:
                raise RuntimeError('首点对齐超时')
            t = 0 if first_tracking is None else (slot-first_tracking)*PERIOD*rate/1e6
            lookup = playback_time(t/rate, times[-1], rate, preview_ms)
            target = interpolate(times, poses, lookup)
            if time.monotonic_ns() - (steady0 + slot*PERIOD) >= 50_000_000:
                raise RuntimeError('本拍目标已过期')
            self.frame(stamp, target)
            previous_slot = slot
            if t >= times[-1]:
                if final_seq is None:
                    final_seq = self.sequence
                if state.last_applied_seq >= final_seq and near(state, poses[-1]) and all(
                        m.has_feedback and abs(m.output_velocity_rpm) <= .02 for m in state.motors):
                    if settled_since is None:
                        settled_since = now
                    if now-settled_since >= 200_000_000:
                        return
                else:
                    settled_since = None
                if (t-times[-1])/rate > 10000:
                    raise RuntimeError('末点在收尾时间内未到位')
            slot += 1
        raise RuntimeError('ROS 上下文已关闭')

    def release(self, pose):
        if not self.stream or not rclpy.ok():
            return
        self.frame(self.get_clock().now().nanoseconds, pose, valid=False)
        for attempt in range(2):
            try:
                release = self.request('release', stream_id=self.stream)
                self.wait_for(release.done, 1)
                self.result(release)
                self.wait_for(lambda: self.state.stream_id != self.stream and
                              not self.state.owner and
                              self.state.disable_confirmed_mask == 15, 8)
                break
            except RuntimeError:
                if attempt:
                    raise
        if self.state.fault_latched:
            raise RuntimeError(f'{self.state.error_code}: {self.state.message}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv')
    parser.add_argument('--rate', type=float, default=1.)
    parser.add_argument('--preview-ms', type=float, default=DEFAULT_PREVIEW_MS, help='按实际播放时钟预读 0～150 ms，默认 100 ms')
    args = parser.parse_args()
    if not math.isfinite(args.rate) or args.rate <= 0:
        parser.error('播放倍率必须为正有限数值')
    times, poses = read_poses(args.csv)
    # Let Ctrl-C unwind through the scoped release before shutting down ROS.
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    player = Playback()
    try:
        player.play(times, poses, args.rate, args.preview_ms)
    finally:
        try:
            player.release(poses[-1])
        finally:
            player.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    try:
        main()
    except (ValueError, KeyError, RuntimeError, OSError, KeyboardInterrupt) as exc:
        sys.exit(f'播放结束: {exc}')
