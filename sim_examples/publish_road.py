#!/usr/bin/env python3
"""将运行中的 Gazebo 场景与 ROS 联动，无需另外启动 ros_gz_bridge。

车辆：原生三维里程计 -> /odom、/localization；原生 IMU -> /imu/data，
      IMU 比力经过坐标转换和重力补偿 -> /vehicle/acceleration（仅 linear）。
道路：scene/info 读取 road_surface 的矩形几何，pose/info 实时更新其位姿，
      生成 /road_info/reference_line、left_bound、right_bound。支持平面或箱体路面。
时钟：默认将 Gazebo 时钟转发到 /clock；已有时钟桥接时设置 publish_clock:=false。
控制：订阅 /sim_cmd_vel（geometry_msgs/Twist），将 linear.x（m/s）和
      angular.z（rad/s）直接转发到 /model/<model_name>/cmd_vel。
障碍物：向 /obstacles/boxes 发布 map 下各碰撞箱中心的位姿、速度、加速度。
      横穿箱体用 Gazebo 里程计和 IMU，其余箱体根据带仿真时间的中心位置差分。
      start_delay 指定横穿箱体从仿真零时刻起等待的秒数，默认 3.0。
      默认包含路缘等实体箱体，排除地面、道路涂装及自车，不包含非 box 几何。
所有输出时间戳均来自 Gazebo。base_link 表示模型参考点，IMU 配置在同一点。
"""

import math
import subprocess
import threading
import time
import xml.etree.ElementTree as ET

import rclpy
from google.protobuf import text_format
from geometry_msgs.msg import AccelStamped, PoseStamped, Twist
from gz.msgs10.clock_pb2 import Clock as GzClock
from gz.msgs10.empty_pb2 import Empty
from gz.msgs10.imu_pb2 import IMU as GzImu
from gz.msgs10.joint_trajectory_pb2 import JointTrajectory
from gz.msgs10.odometry_pb2 import Odometry as GzOdometry
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.scene_pb2 import Scene
from gz.msgs10.sdf_generator_config_pb2 import SdfGeneratorConfig
from gz.msgs10.stringmsg_pb2 import StringMsg
from gz.msgs10.twist_pb2 import Twist as GzTwist
from gz.transport13 import Node as GazeboNode
from igv_msgs.msg import Location, ObstacleBox, ObstacleBoxArray
from nav_msgs.msg import Odometry, Path
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock as RosClock
from sensor_msgs.msg import Imu


def vector(message):
    return message.x, message.y, message.z


def quaternion(message):
    q = (message.x, message.y, message.z, message.w)
    norm = math.sqrt(sum(value * value for value in q))
    return tuple(value / norm for value in q) if norm > 1e-12 else (0., 0., 0., 1.)


def rotate_vector(q, values):
    x, y, z, w = q
    vx, vy, vz = values
    tx, ty, tz = 2*(y*vz-z*vy), 2*(z*vx-x*vz), 2*(x*vy-y*vx)
    return (vx+w*tx+y*tz-z*ty, vy+w*ty+z*tx-x*tz, vz+w*tz+x*ty-y*tx)


def compose_pose(parent, child):
    """Gazebo pose/info 中各实体位姿相对于其父实体，需逐级组合。"""
    p, q = parent
    c, r = child
    offset = rotate_vector(q, c)
    x, y, z, w = q
    rx, ry, rz, rw = r
    return (tuple(a+b for a, b in zip(p, offset)),
            (w*rx+x*rw+y*rz-z*ry, w*ry-x*rz+y*rw+z*rx,
             w*rz+x*ry-y*rx+z*rw, w*rw-x*rx-y*ry-z*rz))


def pose_values(message):
    return vector(message.position), quaternion(message.orientation)


def map_velocity(odom):
    return rotate_vector(quaternion(odom.pose.orientation), vector(odom.twist.linear))


def map_acceleration(imu, gravity):
    force = rotate_vector(quaternion(imu.orientation), vector(imu.linear_acceleration))
    return tuple(f + g for f, g in zip(force, gravity))


def box_motion(previous, stamp, position):
    """对 map 中的碰撞箱中心差分。速度对应采样区间中点，允许非等间隔采样。"""
    zero = (0., 0., 0.)
    if previous is None or not 0 < stamp - previous[0] <= 500_000_000:
        return stamp, position, zero, zero, None
    last_stamp, last_position, last_velocity, _, last_dt = previous
    dt = (stamp - last_stamp) * 1e-9
    velocity = tuple((x - old) / dt for x, old in zip(position, last_position))
    acceleration = zero if last_dt is None else tuple(
        2 * (v - old) / (dt + last_dt) for v, old in zip(velocity, last_velocity))
    return stamp, position, velocity, acceleration, dt


def set_vector(message, values):
    message.x, message.y, message.z = values


def set_pose(message, values):
    position, q = values
    set_vector(message.position, position)
    message.orientation.x, message.orientation.y, message.orientation.z, message.orientation.w = q


def stamp_ns(message):
    return message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nsec


def set_header(header, stamp, frame):
    header.stamp.sec, header.stamp.nanosec = divmod(stamp, 1_000_000_000)
    header.frame_id = frame


def sdf_pose(element):
    """解析 Gazebo 在线生成的 SDF 碰撞体局部位姿。"""
    if element is None:
        return (0., 0., 0.), (0., 0., 0., 1.)
    values = tuple(float(value) for value in (element.text or '').split())
    if not all(math.isfinite(value) for value in values):
        raise ValueError('碰撞体位姿包含无效数值')
    if element.get('rotation_format') == 'quat_xyzw' and len(values) == 7:
        norm = math.sqrt(sum(value * value for value in values[3:]))
        if norm < 1e-12:
            raise ValueError('碰撞体姿态四元数无效')
        return values[:3], tuple(value / norm for value in values[3:])
    if len(values) != 6:
        raise ValueError('碰撞体位姿必须为 xyz/rpy 或 xyz/xyzw')
    roll, pitch, yaw = values[3:]
    if element.get('degrees', 'false').lower() in ('true', '1'):
        roll, pitch, yaw = map(math.radians, (roll, pitch, yaw))
    cr, sr = math.cos(roll/2), math.sin(roll/2)
    cp, sp = math.cos(pitch/2), math.sin(pitch/2)
    cy, sy = math.cos(yaw/2), math.sin(yaw/2)
    return values[:3], (sr*cp*cy-cr*sp*sy, cr*sp*cy+sr*cp*sy,
                        cr*cp*sy-sr*sp*cy, cr*cp*cy+sr*sp*sy)


def scene_box_descriptors(scene, world, excluded):
    """碰撞体尺寸来自在线 SDF；实体 ID 用于关联实时 pose/info，不使用外观尺寸。"""
    scene_models = {}

    def index_models(models, parent=(), chain=()):
        for model in models:
            key = parent + (model.name,)
            entities = chain + (model,)
            scene_models[key] = model, entities
            index_models(model.model, key, entities)

    index_models(scene.model)
    boxes = []

    def visit_models(parent, names=()):
        for model in parent.findall('model'):
            name = model.get('name')
            if name in excluded:
                continue
            key = names + (name,)
            match = scene_models.get(key)
            if match is None:
                continue
            scene_model, model_chain = match
            links = {link.name: link for link in scene_model.link}
            for link in model.findall('link'):
                scene_link = links.get(link.get('name'))
                if scene_link is None:
                    continue
                for collision in link.findall('collision'):
                    size_text = collision.findtext('geometry/box/size')
                    if size_text is None:
                        continue
                    size = tuple(float(value) for value in size_text.split())
                    if len(size) != 3 or not all(math.isfinite(value) and value > 0 for value in size):
                        raise ValueError(f'碰撞体 {collision.get("name")} 的 box 尺寸无效')
                    pose = collision.find('pose')
                    relative_to = pose.get('relative_to', '') if pose is not None else ''
                    if relative_to in ('', link.get('name')):
                        chain = model_chain + (scene_link,)
                    elif relative_to in ('__model__', name):
                        chain = model_chain
                    else:
                        raise ValueError(f'碰撞体 {collision.get("name")} 使用了尚未支持的参考帧 {relative_to}')
                    entities = tuple((entity.id, pose_values(entity.pose)) for entity in chain)
                    identifier = '::'.join(key + (link.get('name'), collision.get('name')))
                    boxes.append((identifier, entities, sdf_pose(pose), size))
            visit_models(model, key)

    visit_models(world)
    return boxes


def query_gazebo_service(service, request, response_type):
    """隔离低频场景查询，避免同步服务等待阻塞同进程的高频消息回调。"""
    response = response_type()
    try:
        result = subprocess.run(
            ['gz', 'service', '-s', service, '--reqtype', request.DESCRIPTOR.full_name,
             '--reptype', response.DESCRIPTOR.full_name, '--timeout', '2000',
             '--req', text_format.MessageToString(request)],
            capture_output=True, text=True, timeout=4, check=False)
        if result.returncode != 0 or not result.stdout.strip():
            return False, response
        text_format.Parse(result.stdout, response)
        return True, response
    except (OSError, subprocess.TimeoutExpired, text_format.ParseError):
        return False, response


class RoadPublisher(Node):
    def __init__(self):
        super().__init__('straight_road_publisher')
        model = self.declare_parameter('model_name', 'vehicle_blue').value
        world = self.declare_parameter('world_name', 'straight_road').value
        self.road_name = self.declare_parameter('road_model_name', 'road_surface').value
        self.spacing = float(self.declare_parameter('path_spacing', 0.2).value)
        if not math.isfinite(self.spacing) or self.spacing <= 0:
            raise ValueError('path_spacing 必须为正数')
        self.publish_clock = self.declare_parameter('publish_clock', True).value
        delay = self.declare_parameter('start_delay', 3.0, ParameterDescriptor(
            description='横穿箱体的启动延时（仿真秒）', read_only=True, dynamic_typing=True)).value
        if type(delay) not in (int, float) or not math.isfinite(delay) or delay < 0:
            raise ValueError('start_delay 必须为非负有限秒数')
        self.box_start_ns = round(delay * 1_000_000_000)
        self.box_scheduled = False
        excluded = self.declare_parameter(
            'exclude_obstacle_models', ['ground', 'ground_plane', 'road_surface', 'edge_lines']).value
        self.excluded_obstacle_models = set(excluded) | {model, self.road_name}
        self.world_prefix = f'/world/{world}'
        self.paths = [self.create_publisher(Path, f'/road_info/{name}', 10)
                      for name in ('reference_line', 'left_bound', 'right_bound')]
        self.location_pub = self.create_publisher(Location, '/localization', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.imu_pub = self.create_publisher(Imu, '/imu/data', 10)
        self.acceleration_pub = self.create_publisher(AccelStamped, '/vehicle/acceleration', 10)
        self.obstacle_pub = self.create_publisher(ObstacleBoxArray, '/obstacles/boxes', 5)
        clock_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.clock_pub = (self.create_publisher(RosClock, '/clock', clock_qos)
                          if self.publish_clock else None)
        self.lock = threading.Lock()
        self.latest_odom = self.latest_imu = self.sim_time_ns = None
        self.sent_odom = self.sent_imu = self.sent_clock = None
        self.poses = {}
        self.pose_stamp = self.last_box_stamp = None
        self.box_history = {}
        self.box_odom = self.box_imu = None
        self.road = None
        self.boxes = None
        self.gravity = None
        self.scene_available = False
        self.road_was_published = False
        self.last_warning = 0.
        self.stop_event = threading.Event()
        self.gz_node = GazeboNode()
        self.gz_cmd_topic = f'/model/{model}/cmd_vel'
        self.gz_cmd_pub = self.gz_node.advertise(self.gz_cmd_topic, GzTwist)
        self.box_target_pub = self.gz_node.advertise(
            '/model/dynamic_box/cross_road/trajectory', JointTrajectory)
        self.cmd_sub = self.create_subscription(Twist, '/sim_cmd_vel', self.forward_command, 1)
        subscriptions = [
            (GzOdometry, f'/model/{model}/ground_truth/odometry', self.receive_odometry),
            (GzImu, f'/model/{model}/imu', self.receive_imu),
            (GzOdometry, '/model/dynamic_box/ground_truth/odometry', self.receive_box_odometry),
            (GzImu, '/model/dynamic_box/imu', self.receive_box_imu),
            (Pose_V, f'{self.world_prefix}/pose/info', self.receive_poses),
            (GzClock, f'{self.world_prefix}/clock', self.receive_clock),
        ]
        self.gz_topics = []
        for message_type, topic, callback in subscriptions:
            self.gz_node.subscribe(message_type, topic, callback)
            self.gz_topics.append(topic)
        # 通信定时器使用单调时钟，仿真暂停时仍可查询场景，不依赖 /clock 自举。
        self.communication_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.state_timer = self.create_timer(0.01, self.publish_vehicle_state,
                                            clock=self.communication_clock)
        self.road_timer = self.create_timer(0.1, self.publish_paths,
                                           clock=self.communication_clock)
        self.obstacle_timer = self.create_timer(0.1, self.publish_obstacles,
                                               clock=self.communication_clock)
        self.scene_thread = threading.Thread(target=self.refresh_scene_loop, daemon=True)
        self.scene_thread.start()
        self.get_logger().info(f'等待 Gazebo {world}：读取 {model} 里程计/IMU，联动道路 {self.road_name}。')
        self.get_logger().info(f'控制转发：/sim_cmd_vel -> {self.gz_cmd_topic}（速度 m/s，角速度 rad/s）。')
        self.get_logger().info('箱体障碍物：Gazebo 碰撞体 -> /obstacles/boxes（map，完整长宽高，10Hz）。')
        self.get_logger().info(f'横穿箱体将在 Gazebo 仿真时间 {delay:g} 秒时启动。')

    def forward_command(self, message):
        speed, yaw_rate = message.linear.x, message.angular.z
        if not (math.isfinite(speed) and math.isfinite(yaw_rate)):
            self.get_logger().warning('忽略无效控制指令：速度和角速度必须为有限数值。')
            return
        command = GzTwist()
        command.linear.x = speed
        command.angular.z = yaw_rate
        self.gz_cmd_pub.publish(command)

    def receive_odometry(self, message):
        with self.lock:
            self.latest_odom = message

    def receive_imu(self, message):
        with self.lock:
            self.latest_imu = message

    def receive_box_odometry(self, message):
        with self.lock:
            self.box_odom = message

    def receive_box_imu(self, message):
        with self.lock:
            self.box_imu = message

    def receive_poses(self, message):
        with self.lock:
            self.poses = {pose.id: pose_values(pose) for pose in message.pose}
            self.pose_stamp = stamp_ns(message)

    def receive_clock(self, message):
        stamp = message.sim.sec * 1_000_000_000 + message.sim.nsec
        with self.lock:
            if self.sim_time_ns is not None and stamp < self.sim_time_ns:
                self.latest_odom = self.latest_imu = None
                self.box_odom = self.box_imu = self.pose_stamp = None
                self.sent_odom = self.sent_imu = None
                self.box_scheduled = False
            self.sim_time_ns = stamp

    def schedule_crossing(self, stamp):
        # Gazebo 按仿真步执行：第一个目标保持至截止时刻，随后持续控制到路中心。
        # 若 Python 晚于 Gazebo 启动，只等待从仿真零时刻算起的剩余时间。
        remaining = max(0, self.box_start_ns - stamp)
        trajectory = JointTrajectory(joint_names=['cross_road'])
        if remaining:
            hold = trajectory.points.add(positions=[0.0])
            hold.time_from_start.sec, hold.time_from_start.nsec = divmod(remaining, 1_000_000_000)
        cross = trajectory.points.add(positions=[-2.0])
        cross.time_from_start.sec, cross.time_from_start.nsec = divmod(remaining + 1, 1_000_000_000)
        return self.box_target_pub.publish(trajectory)

    def warn_waiting(self, text):
        if time.monotonic() - self.last_warning > 5:
            self.get_logger().warning(text)
            self.last_warning = time.monotonic()

    def refresh_scene_loop(self):
        """查询运行中的 Gazebo，绝不读取磁盘上的场景文件作为状态来源。"""
        scene_snapshot = world_snapshot = None
        while not self.stop_event.is_set():
            try:
                scene_ok, scene = query_gazebo_service(f'{self.world_prefix}/scene/info',
                                                      Empty(), Scene)
                road = None
                if scene_ok:
                    scene_snapshot = scene
                    model = next((m for m in scene.model if m.name == self.road_name), None)
                    if model is not None:
                        for link in model.link:
                            for visual in link.visual:
                                geometry = visual.geometry
                                if geometry.HasField('plane'):
                                    length, width = geometry.plane.size.x, geometry.plane.size.y
                                elif geometry.HasField('box'):
                                    length, width = geometry.box.size.x, geometry.box.size.y
                                else:
                                    continue
                                if not (math.isfinite(length) and math.isfinite(width)
                                        and length > 0 and width > 0):
                                    continue
                                road = (tuple((entity.id, pose_values(entity.pose))
                                              for entity in (model, link, visual)), length, width)
                                break
                            if road is not None:
                                break
                    with self.lock:
                        self.road = road
                        self.scene_available = True
                    if road is None:
                        self.warn_waiting(f'Gazebo 中未找到有效矩形路面 {self.road_name}，不生成假定道路。')
                else:
                    with self.lock:
                        self.scene_available = False
                    self.warn_waiting('等待 Gazebo scene/info 服务，请确认场景已启动且 world_name 一致。')
                if self.stop_event.is_set():
                    break
                # 从在线世界描述读取实际重力，不把 9.8 写死在 Python 中。
                ok, sdf = query_gazebo_service(f'{self.world_prefix}/generate_world_sdf',
                                              SdfGeneratorConfig(), StringMsg)
                if ok:
                    world = ET.fromstring(sdf.data).find('world')
                    if world is None:
                        raise ValueError('Gazebo 在线 SDF 缺少 world')
                    world_snapshot = world
                    gravity = world.findtext('gravity')
                    if gravity:
                        values = tuple(float(value) for value in gravity.split())
                        if len(values) == 3 and all(math.isfinite(value) for value in values):
                            with self.lock:
                                self.gravity = values
                # 两个服务可能交替超时，分别缓存成功快照，不要求同一轮同时成功。
                if (scene_ok or ok) and scene_snapshot is not None and world_snapshot is not None:
                    boxes = scene_box_descriptors(scene_snapshot, world_snapshot,
                                                  self.excluded_obstacle_models)
                    with self.lock:
                        self.boxes = boxes
            except (ET.ParseError, ValueError, RuntimeError) as error:
                self.warn_waiting(f'读取 Gazebo 场景失败：{error}')
            self.stop_event.wait(1.)

    def publish_vehicle_state(self):
        with self.lock:
            odom, imu, stamp, gravity = (self.latest_odom, self.latest_imu,
                                        self.sim_time_ns, self.gravity)
            if stamp is not None and not self.box_scheduled and self.box_target_pub.has_connections():
                self.box_scheduled = self.schedule_crossing(stamp)
        if stamp is not None and self.clock_pub and stamp != self.sent_clock:
            clock = RosClock()
            clock.clock.sec, clock.clock.nanosec = divmod(stamp, 1_000_000_000)
            self.clock_pub.publish(clock)
            self.sent_clock = stamp
        if odom is not None and stamp_ns(odom) != self.sent_odom:
            self.sent_odom = stamp_ns(odom)
            output = Odometry()
            set_header(output.header, self.sent_odom, 'map')
            output.child_frame_id = 'base_link'
            set_pose(output.pose.pose, pose_values(odom.pose))
            set_vector(output.twist.twist.linear, vector(odom.twist.linear))
            set_vector(output.twist.twist.angular, vector(odom.twist.angular))
            self.odom_pub.publish(output)
            location = Location()
            location.timestamp = self.sent_odom // 1000
            location.status = 1
            location.state = 'gazebo_odometry'
            location.car_pose = output.pose.pose
            set_vector(location.vel, map_velocity(odom))
            location.gyr = output.twist.twist.angular
            self.location_pub.publish(location)
        if imu is not None and stamp_ns(imu) != self.sent_imu:
            self.sent_imu = stamp_ns(imu)
            output = Imu()
            set_header(output.header, self.sent_imu, 'base_link')
            q = quaternion(imu.orientation)
            output.orientation.x, output.orientation.y, output.orientation.z, output.orientation.w = q
            set_vector(output.angular_velocity, vector(imu.angular_velocity))
            set_vector(output.linear_acceleration, vector(imu.linear_acceleration))
            self.imu_pub.publish(output)
            if gravity is not None:
                acceleration = AccelStamped()
                set_header(acceleration.header, self.sent_imu, 'map')
                set_vector(acceleration.accel.linear, map_acceleration(imu, gravity))
                # IMU 不提供角加速度，此消息仅 linear 有效，不再对角速度做差分。
                self.acceleration_pub.publish(acceleration)

    def publish_paths(self):
        with self.lock:
            road, poses, stamp = self.road, self.poses, self.sim_time_ns
            available = self.scene_available
        if not available or stamp is None:
            return
        # pose/info 为完整实体快照；实体删除后清空原有道路显示。
        if road is None or any(entity not in poses for entity, _ in road[0]):
            if self.road_was_published:
                for publisher in self.paths:
                    empty = Path()
                    set_header(empty.header, stamp, 'map')
                    publisher.publish(empty)
                self.road_was_published = False
            return
        entities, length, width = road
        road_pose = ((0., 0., 0.), (0., 0., 0., 1.))
        for entity, initial_pose in entities:
            road_pose = compose_pose(road_pose, poses.get(entity, initial_pose))
        intervals = max(1, math.ceil(length / self.spacing))
        for publisher, y in zip(self.paths, (0., width / 2, -width / 2)):
            path = Path()
            set_header(path.header, stamp, 'map')
            for index in range(intervals + 1):
                local = (-length / 2 + length * index / intervals, y, 0.)
                point = PoseStamped()
                point.header = path.header
                set_pose(point.pose, compose_pose(road_pose, (local, (0., 0., 0., 1.))))
                path.poses.append(point)
            publisher.publish(path)
        self.road_was_published = True

    def publish_obstacles(self):
        with self.lock:
            boxes, poses, stamp = self.boxes, self.poses, self.pose_stamp
            odom, imu, gravity = self.box_odom, self.box_imu, self.gravity
        if boxes is None or stamp is None or stamp == self.last_box_stamp:
            return
        self.last_box_stamp = stamp
        history = {}
        output = ObstacleBoxArray()
        set_header(output.header, stamp, 'map')
        for identifier, entities, local_pose, size in boxes:
            # 被删除实体不再出现在 pose/info 中，下一帧立即从快照移除。
            if any(entity not in poses for entity, _ in entities):
                continue
            world_pose = ((0., 0., 0.), (0., 0., 0., 1.))
            for entity, initial_pose in entities:
                world_pose = compose_pose(world_pose, poses.get(entity, initial_pose))
            box = ObstacleBox()
            box.id = identifier
            center = compose_pose(world_pose, local_pose)
            set_pose(box.pose, center)
            set_vector(box.size, size)
            # 同名箱体删除重建时 Gazebo 实体 ID 会变化，不能沿用旧运动历史。
            key = (identifier, entities[-1][0])
            sample = box_motion(self.box_history.get(key), stamp, center[0])
            history[key] = sample
            velocity, acceleration = sample[2:4]
            # 此模型的里程计原点和 IMU 均在碰撞箱中心。传感器失联时回退到位姿差分。
            if identifier == 'dynamic_box::link::collision':
                if odom is not None and abs(stamp_ns(odom) - stamp) <= 50_000_000:
                    velocity = map_velocity(odom)
                if (imu is not None and gravity is not None
                        and abs(stamp_ns(imu) - stamp) <= 50_000_000):
                    acceleration = map_acceleration(imu, gravity)
            set_vector(box.velocity, velocity)
            set_vector(box.acceleration, acceleration)
            output.boxes.append(box)
        self.box_history = history
        self.obstacle_pub.publish(output)

    def destroy_node(self):
        self.stop_event.set()
        self.scene_thread.join(timeout=5.)
        for topic in self.gz_topics:
            self.gz_node.unsubscribe(topic)
        return super().destroy_node()


def main():
    rclpy.init()
    node = RoadPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
