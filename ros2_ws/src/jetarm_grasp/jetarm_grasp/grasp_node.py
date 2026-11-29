#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Three-view model-driven grasp with bounded recovery suggestions."""

from array import array
import json
import math
import threading
import os
from pathlib import Path
import sys
import time

import cv2
import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from std_srvs.srv import Trigger

from jetarm_interfaces.srv import (Grasp, GraspPreview, Grip, MoveJoints,
                                   MovePose, ReadState)

import jetarm_arm.driver as _driver_pkg  # 复用同一份 kinematics.py

DRIVER_DIR = os.path.dirname(os.path.abspath(_driver_pkg.__file__))
if DRIVER_DIR not in sys.path:
    sys.path.insert(0, DRIVER_DIR)

import kinematics as KIN  # noqa: E402
from jetarm_grasp.model_grasp import Segmenter, observe, select  # noqa: E402
from jetarm_grasp.vision import annotate  # noqa: E402

JOINT_ORDER = (1, 2, 3, 4, 5, 10)
VIEWS = ('center', 'left', 'right')


class GraspNode(Node):

    def __init__(self):
        super().__init__('grasp_node')

        arm_share = get_package_share_directory('jetarm_arm')
        cam_share = get_package_share_directory('jetarm_camera')
        self.declare_parameter('robot_file',
                               os.path.join(arm_share, 'config', 'robot.json'))
        self.declare_parameter('handeye_file',
                               os.path.join(cam_share, 'config', 'handeye.json'))
        self.declare_parameter('model_path', '')
        self.declare_parameter('model_class_count', 1)
        self.declare_parameter('model_class_id', 0)
        self.declare_parameter('model_confidence', 0.35)
        self.declare_parameter('single_view_confidence', 0.50)
        self.declare_parameter('vision_threads', 4)
        self.declare_parameter('enable_motion', False)
        self.declare_parameter('execute_pick', False)
        self.declare_parameter('capture_directory', '')
        self.declare_parameter('match_distance_mm', 30.0)
        self.declare_parameter('jaw_width_mm', 55.0)
        self.declare_parameter('z_hover_mm', 120.0)
        self.declare_parameter('height_mm', 70.0)
        self.declare_parameter('tool_deg', 170.0)
        self.declare_parameter('z_try_mm', 30.0)
        self.declare_parameter('min_grasp_z_mm', 0.0)
        self.declare_parameter('z_lift_mm', 160.0)
        self.declare_parameter('min_area', 8000.0)
        self.declare_parameter('lift_delta_tick', 8.0)
        self.declare_parameter('photo_duration_ms', 2500)
        self.declare_parameter('smooth_photo_motion', False)

        self.robot = self._load_json(
            str(self.get_parameter('robot_file').value))
        with open(os.path.join(arm_share, 'config', 'arm_poses.yaml'), encoding='utf-8') as f:
            self.photo_poses = yaml.safe_load(f)
        self.handeye = self._load_json(
            str(self.get_parameter('handeye_file').value))
        self.k = np.array(self.handeye['camera_matrix'])
        self.dist = np.array(self.handeye['dist_coeffs'])
        self.open_pos = int(self.robot['joints']['10']['open'])
        self.close_pos = int(self.robot['joints']['10']['close'])

        self.model = None
        self.operation = threading.Lock()
        self.cancelled = threading.Event()
        self.frame = None
        self.capture_active = False
        self._photo_profile_active = threading.Event()

        group = ReentrantCallbackGroup()
        self.create_subscription(
            CompressedImage, '/camera/image_raw/compressed',
            self.on_image, qos_profile_sensor_data, callback_group=group)

        self.photo_cli = self.create_client(MoveJoints, '/arm/move_joints', callback_group=group)
        self.photo_profile_cli = self.create_client(
            MoveJoints, '/arm/move_photo_joints', callback_group=group)
        self.photo_cancel_cli = self.create_client(
            Trigger, '/arm/cancel_photo_motion', callback_group=group)
        self.move_cli = self.create_client(MovePose, '/arm/move_pose', callback_group=group)
        self.grip_cli = self.create_client(Grip, '/arm/grip', callback_group=group)
        self.carry_cli = self.create_client(Trigger, '/arm/carry', callback_group=group)
        self.state_cli = self.create_client(ReadState, '/arm/read_state', callback_group=group)

        self.pub_debug = self.create_publisher(
            CompressedImage, '/grasp/debug/compressed', 2)
        self.create_service(Grasp, '/grasp',
                            lambda rq, rs: self.on_grasp(rq, rs),
                            callback_group=group)
        self.create_service(GraspPreview, '/grasp/preview',
                            lambda rq, rs: self.on_preview(rq, rs),
                            callback_group=group)

        self.create_service(Trigger, '/grasp/cancel', self.on_cancel,
                            callback_group=group)
        self.get_logger().info('grasp_node 启动（三视角模型推理）')

    # ---------- 基础 ----------
    @staticmethod
    def _load_json(path):
        with open(path, encoding='utf-8') as f:
            return json.load(f)

    def _subscribe_image(self):
        self.frame = None
        self.capture_active = True
        return True

    def _unsubscribe_image(self, active):
        if active:
            self.capture_active = False
            self.frame = None

    def on_image(self, msg):
        if self.capture_active:
            self.frame = (time.monotonic(), msg)

    def _wait_frame(self, since, timeout=5.0, stamp_ns=0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self._check_cancelled()
            sample = self.frame
            if sample is not None and sample[0] >= since:
                frame = sample[1]
                stamp = frame.header.stamp
                if stamp.sec * 1_000_000_000 + stamp.nanosec >= stamp_ns:
                    return frame
            time.sleep(0.05)
        return None

    def _call(self, client, request, wait=5.0, response_timeout=20.0):
        self._check_cancelled()
        if not client.wait_for_service(timeout_sec=wait):
            raise RuntimeError('服务未就绪: %s' % client.srv_name)
        self._check_cancelled()
        future = client.call_async(request)
        deadline = time.monotonic() + response_timeout
        try:
            while not future.done():
                self._check_cancelled()
                if time.monotonic() >= deadline:
                    raise RuntimeError('服务响应超时: %s' % client.srv_name)
                time.sleep(0.02)
            return future.result()
        finally:
            if not future.done():
                future.cancel()

    @staticmethod
    def _ticks_of(state):
        ticks = list(state.tick)
        if len(ticks) != 6 or any(not np.isfinite(t) for t in ticks):
            return None
        return {sid: int(round(ticks[i])) for i, sid in enumerate(JOINT_ORDER)}

    def _read_ticks(self):
        last = '未知'
        for _ in range(3):
            res = self._call(self.state_cli, ReadState.Request())
            if res.ok:
                pose = self._ticks_of(res.state)
                if pose is not None:
                    return pose
                last = '关节读数缺失'
            else:
                last = res.message
            time.sleep(0.2)
        raise RuntimeError('读取机械臂状态失败: %s' % last)

    def _goto_photo(self, name):
        self._check_cancelled()
        pose = self.photo_poses[name]
        if len(pose) != len(JOINT_ORDER):
            raise ValueError('拍照位关节数量不正确: ' + name)
        req = MoveJoints.Request()
        # NaN tells arm_node to omit ID10 from the motion command.
        req.tick = [float(value) for value in pose[:-1]] + [float('nan')]
        if self._param('smooth_photo_motion'):
            self._photo_profile_active.set()
            try:
                res = self._call(self.photo_profile_cli, req)
            except Exception:
                if self.photo_cancel_cli.service_is_ready():
                    self.photo_cancel_cli.call_async(Trigger.Request())
                raise
            finally:
                self._photo_profile_active.clear()
            if res.ok:
                return res
            if res.message != 'PHOTO_APPROACH_REQUIRED':
                raise RuntimeError('到拍照位失败: %s' % res.message)
            if not name.startswith('photo_center'):
                raise RuntimeError('当前姿态不允许直接转到侧拍位')
            self.get_logger().info('当前位置不在示教拍照范围内，沿用回中入口')

        req.duration_ms = int(self._param('photo_duration_ms'))
        res = self._call(self.photo_cli, req)
        if not res.ok:
            raise RuntimeError('到拍照位失败: %s' % res.message)
        time.sleep(0.6)
        return res

    def _move_pose(self, x, y, z, tool_deg, duration_ms=0, elbow='up'):
        self._check_cancelled()
        req = MovePose.Request()
        req.x_mm, req.y_mm, req.z_mm = float(x), float(y), float(z)
        req.tool_deg = float(tool_deg)
        req.elbow = elbow
        req.duration_ms = int(duration_ms)
        return self._call(self.move_cli, req)

    def _grip(self, close, verified=True, target=0.0):
        self._check_cancelled()
        req = Grip.Request()
        req.close = bool(close)
        req.verified = bool(verified)
        req.target_tick = float(target)
        return self._call(self.grip_cli, req)

    def on_cancel(self, req, res):
        del req
        self.cancelled.set()
        res.success = True
        res.message = '已请求停止抓取'
        return res

    def _check_cancelled(self):
        if self.cancelled.is_set():
            raise RuntimeError('抓取已取消')

    def _param(self, name):
        return self.get_parameter(name).value

    def _load_model(self):
        if self.model is None:
            path = str(self._param('model_path'))
            if not path:
                raise RuntimeError('必须配置已验证的方块 ONNX 分割模型')
            self.model = Segmenter(
                path, int(self._param('model_class_count')),
                int(self._param('model_class_id')),
                float(self._param('model_confidence')),
                int(self._param('vision_threads')),
                float(self._param('single_view_confidence')))
        return self.model

    def _observations(self, view, msg, pose, height, min_area):
        frame = cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_COLOR)
        if frame is None or frame.shape[:2] != (720, 1280):
            raise RuntimeError('图像解码失败或尺寸与 1280×720 手眼标定不符')
        items = observe(view, frame, pose, self._load_model(), self.robot, self.handeye,
                        self.k, self.dist, height, min_area)
        annotated = None
        if items:
            best = max(items, key=lambda obs: obs.score)
            annotated = CompressedImage()
            annotated.header = msg.header
            annotated.format = 'jpeg'
            annotated.data = array('B', annotate(frame, best.contour, *best.pixel, best.center))
            self.pub_debug.publish(annotated)
        return items, annotated

    def _scan(self, raised, height, min_area):
        observations = []
        suffix = '_raised' if raised else ''
        directory = self._param('capture_directory')
        capture = Path(directory) / (str(time.time_ns()) + suffix) if directory else None
        if capture is not None:
            capture.mkdir(parents=True, exist_ok=False)
        photographs = []
        scan_start = time.monotonic()
        for view in VIEWS:
            move_start = time.monotonic()
            photo = self._goto_photo('photo_' + view + suffix)
            pose = self._ticks_of(photo.state) or self._read_ticks()
            stopped = time.monotonic()
            stamp = self.get_clock().now().nanoseconds
            msg = self._wait_frame(stopped, stamp_ns=stamp)
            if msg is None:
                raise RuntimeError('%s 拍照位没有新图像' % view)
            timings = {
                'move_and_settle_ms': round((stopped - move_start) * 1000),
                'fresh_frame_ms': round((time.monotonic() - stopped) * 1000),
            }
            photographs.append((view, msg, pose, timings))
            if capture is not None:
                (capture / (view + '.jpg')).write_bytes(bytes(msg.data))

        self.get_logger().info('三视角采集 %.2f 秒' % (time.monotonic() - scan_start))
        for view, msg, pose, timings in photographs:
            self._check_cancelled()
            inference_start = time.monotonic()
            items, _ = self._observations(view, msg, pose, height, min_area)
            timings['inference_ms'] = round((time.monotonic() - inference_start) * 1000)
            if capture is not None:
                metadata = {'pose': pose, 'timings': timings, 'targets': [
                    {'center_mm': obs.center, 'confidence': obs.score,
                     'complete': obs.complete, 'width_mm': obs.width_mm}
                    for obs in items]}
                (capture / (view + '.json')).write_text(
                    json.dumps(metadata, ensure_ascii=False) + '\n')
            observations.extend(items)
            self.get_logger().info('%s%s 识别到 %d 个候选' % (view, suffix, len(items)))
        return observations

    def _reachable(self, x, y, tool, heights):
        for elbow in ('up', 'down'):
            solutions = [KIN.ik(self.robot, x, y, z, tool_deg=tool, elbow=elbow)
                         for z in heights]
            if all(solution['reachable'] and not solution['problems']
                   for solution in solutions):
                return elbow
        return None

    def _suggest_recovery(self, res, reason, center, reachable):
        x, y = center
        yaw = math.atan2(y, x)
        max_yaw = math.radians(8.0)
        turn = max(-max_yaw, min(max_yaw, yaw))
        if reason == 'incomplete':
            # Re-center a cropped observation, or back up to widen the field of view.
            movement = (0.0, 0.0, turn) if abs(turn) > math.radians(3.0) else (-45.0, 0.0, 0.0)
        else:
            movement = None
            for angle in (0.0, turn):
                ca, sa = math.cos(angle), math.sin(angle)
                rotated_x, rotated_y = ca * x + sa * y, -sa * x + ca * y
                for dx in (0.0, 50.0, -50.0):
                    if dx == angle == 0:
                        continue
                    if reachable(rotated_x - dx, rotated_y):
                        movement = (dx, 0.0, angle)
                        break
                if movement is not None:
                    break
            if movement is None:
                return
        dx, _, dyaw = movement
        res.recovery_available = True
        res.recovery_forward_m = dx / 1000.0
        res.recovery_yaw_rad = dyaw

    def on_preview(self, req, res):
        if not self.operation.acquire(blocking=False):
            res.message = '视觉抓取忙'
            return res
        sub = None
        try:
            self.cancelled.clear()
            self._load_model()
            sub = self._subscribe_image()
            stamp = self.get_clock().now().nanoseconds
            image = self._wait_frame(time.monotonic(), stamp_ns=stamp)
            if image is None:
                raise RuntimeError('没有新图像')
            height = float(req.height_mm or self._param('height_mm'))
            min_area = float(req.min_area or self._param('min_area'))
            items, annotated = self._observations(
                'preview', image, self._read_ticks(), height, min_area)
            if not items:
                raise RuntimeError('模型未检出目标')
            best = max(items, key=lambda item: item.score)
            res.pixel_u, res.pixel_v = best.pixel
            res.area = cv2.contourArea(best.contour)
            res.target_mm.x, res.target_mm.y = best.center
            res.target_mm.z = height
            res.annotated = annotated
            res.ok = True
            res.message = '模型置信度 %.2f，轮廓%s' % (
                best.score, '完整' if best.complete else '不完整')
        except Exception as exc:
            res.message = str(exc)
        finally:
            self._unsubscribe_image(sub)
            self.operation.release()
        return res

    def _attempt_pick(self, req, res, x, y, elbow, tool, hover_z, grasp_z, lift_z):
        opened = self._grip(close=False, target=self.open_pos)
        if not opened.ok:
            raise RuntimeError('夹爪张开失败：' + opened.message)
        for label, z in (('上方', hover_z), ('下探', grasp_z)):
            motion = self._move_pose(x, y, z, tool, elbow=elbow)
            if not motion.ok:
                raise RuntimeError('%s失败：%s' % (label, motion.message))
        res.holding_possible = True
        grip = self._grip(close=True, target=self.close_pos)
        if not grip.ok:
            raise RuntimeError('夹爪反馈故障：' + grip.message)
        if not grip.contact_candidate:
            opened = self._grip(close=False, target=self.open_pos)
            if not opened.ok:
                raise RuntimeError('重新开爪失败：' + opened.message)
            res.holding_possible = False
            retreat = self._move_pose(x, y, hover_z, tool, elbow=elbow)
            if not retreat.ok:
                raise RuntimeError('重新拍照前抬升失败：' + retreat.message)
            return False
        lift = self._move_pose(x, y, lift_z, tool, elbow=elbow)
        if not lift.ok:
            raise RuntimeError('已接触但抬升失败：' + lift.message)
        pose = self._ticks_of(lift.state)
        if pose is None or abs(pose[10] - grip.final_tick) > self._param('lift_delta_tick'):
            raise RuntimeError('抬升后夹爪反馈异常，可能滑脱')
        res.final_tick = float(pose[10])
        if req.lift_after:
            self._check_cancelled()
            carry = self._call(self.carry_cli, Trigger.Request())
            if not carry.success:
                raise RuntimeError('已夹住但收拢失败：' + carry.message)
        res.ok = True
        res.message = '模型抓取成功'
        return True

    def on_grasp(self, req, res):
        if not self.operation.acquire(blocking=False):
            res.message = '已有取件或预览请求'
            return res
        sub = None
        try:
            self.cancelled.clear()
            if not self._param('enable_motion'):
                raise RuntimeError('隔离实机运动开关未启用')
            self._load_model()
            height = float(req.height_mm or self._param('height_mm'))
            tool = float(req.tool_deg or self._param('tool_deg'))
            grasp_z = float(req.z_try_mm or self._param('z_try_mm'))
            min_area = float(req.min_area or self._param('min_area'))
            hover_z = float(self._param('z_hover_mm'))
            lift_z = float(self._param('z_lift_mm'))
            if (not all(math.isfinite(n) for n in (height, tool, grasp_z, min_area, hover_z, lift_z))
                    or not (float(self._param('min_grasp_z_mm')) <= grasp_z < hover_z < lift_z
                            and height > 0 and min_area > 0)):
                raise ValueError('抓取高度、工具角或轮廓参数无效')

            def reachable(x, y):
                return self._reachable(x, y, tool, (hover_z, grasp_z, lift_z))

            sub = self._subscribe_image()
            res.arm_moved = True
            for attempt in range(2):
                selection_args = (
                    float(self._param('match_distance_mm')), float(self._param('jaw_width_mm')),
                    reachable, float(self._param('single_view_confidence')))
                reason, result = select(self._scan(False, height, min_area), *selection_args)
                if (reason in ('missing', 'weak') and
                        not (req.skip_raised_search or res.used_raised_search)):
                    res.used_raised_search = True
                    reason, result = select(self._scan(True, height, min_area), *selection_args)
                if reason == 'too_wide':
                    res.message = '目标估算宽度 %.1f mm，开口上限 %.1f mm' % (
                        result, self._param('jaw_width_mm'))
                    return res
                if reason != 'grasp':
                    res.message = {'missing': '三视角未定位目标',
                                   'incomplete': '三视角未确认完整轮廓',
                                   'ambiguous': '多视角定位冲突或有多个目标',
                                   'weak': '只有单视角低置信目标，无法确认',
                                   'unreachable': '模型候选抓点均不可达'}[reason]
                    if (self._param('execute_pick') and
                            reason in ('incomplete', 'unreachable')):
                        self._suggest_recovery(res, reason, result, reachable)
                    return res
                (x, y), elbow, _ = result
                res.target_mm.x, res.target_mm.y, res.target_mm.z = x, y, grasp_z
                self.get_logger().info('模型抓点 %.1f, %.1f, %.1f，逆解 %s' %
                                       (x, y, grasp_z, elbow))
                if not self._param('execute_pick'):
                    res.message = '仅观察：已选出抓点，夹取动作未启用'
                    return res
                res.attempts = attempt + 1
                if self._attempt_pick(req, res, x, y, elbow, tool, hover_z, grasp_z, lift_z):
                    return res
            res.message = '重新拍照后仍未确认夹爪接触'
        except Exception as exc:
            res.message = str(exc)
            self.get_logger().warn(res.message)
        finally:
            self._unsubscribe_image(sub)
            self.operation.release()
        return res


def main(args=None):
    rclpy.init(args=args)
    node = GraspNode()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()