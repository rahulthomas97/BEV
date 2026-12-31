"""Build a car-centered bird's-eye view from four Gazebo cameras."""

from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image


VIEWS = ('front', 'rear', 'left', 'right')
BEV_SIZE_PX = 500
BEV_SIZE_M = 10.0
CAR_BGR = (204, 102, 26)


class BevPublisher(Node):
    def __init__(self):
        super().__init__('bev_publisher')
        self.bridge = CvBridge()
        self.images = {}
        self.bev_to_camera_pixels = {}

        # Fixed geometry. The car frame moves with the cameras.
        self.camera_to_car, self.occluders, half_size = read_car_model()
        self.ground = map_bev_to_car_frame()
        self.car_mask = ((np.abs(self.ground[..., 0]) <= half_size[0]) &
                         (np.abs(self.ground[..., 1]) <= half_size[1]))
        self.divisor = None

        self.bev_publisher = self.create_publisher(Image, '/car/bev/image', 10)
        for view in VIEWS:
            self.create_subscription(
                CameraInfo, f'/car/{view}/camera_info',
                lambda msg, view=view: self.on_info(view, msg), qos_profile_sensor_data)
            self.create_subscription(
                Image, f'/car/{view}/image',
                lambda msg, view=view: self.on_image(view, msg), qos_profile_sensor_data)
        self.create_timer(0.1, self.publish_bev)

    def on_info(self, view, info):
        """Build this camera's lookup once, when its intrinsics arrive."""
        if view in self.bev_to_camera_pixels:
            return

        camera_pose = self.camera_to_car[view]
        pixels = car_points_to_camera_pixels(self.ground, np.linalg.inv(camera_pose), info)
        blocked = blocked_by_car(self.ground, camera_pose[:3, 3], self.occluders)
        pixels[blocked] = -1
        self.bev_to_camera_pixels[view] = pixels

        if len(self.bev_to_camera_pixels) == len(VIEWS):
            # Unseen pixels have a zero color sum. Dividing by one keeps them black.
            counts = sum(p[..., 0] >= 0 for p in self.bev_to_camera_pixels.values())
            self.divisor = np.maximum(counts, 1).astype(np.float32)[..., None]
            self.get_logger().info('All four BEV maps ready')

    def on_image(self, view, msg):
        self.images[view] = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

    def make_bev(self):
        """Sample each view and average the visible colors at each BEV pixel."""
        color_sum = np.zeros(self.ground.shape, dtype=np.float32)
        for view in VIEWS:
            # The constant black border makes (-1, -1) contribute zero.
            pixels = self.bev_to_camera_pixels[view]
            color_sum += cv2.remap(self.images[view], pixels, None, cv2.INTER_LINEAR,
                                   borderMode=cv2.BORDER_CONSTANT, borderValue=0)

        bev = np.rint(color_sum / self.divisor).astype(np.uint8)
        bev[self.car_mask] = CAR_BGR
        return bev

    def publish_bev(self):
        if self.divisor is None or len(self.images) < len(VIEWS):
            return

        rgb = cv2.cvtColor(self.make_bev(), cv2.COLOR_BGR2RGB)
        message = self.bridge.cv2_to_imgmsg(rgb, encoding='rgb8')
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = 'car'
        self.bev_publisher.publish(message)


def map_bev_to_car_frame():
    """Map each pixel center to (x forward, y left, z = 0) in meters."""
    rows, cols = np.indices((BEV_SIZE_PX, BEV_SIZE_PX))
    resolution = BEV_SIZE_M / BEV_SIZE_PX
    x = BEV_SIZE_M / 2 - (rows + 0.5) * resolution
    y = BEV_SIZE_M / 2 - (cols + 0.5) * resolution
    return np.stack((x, y, np.zeros_like(x)), axis=-1)


def read_car_model():
    """Read the camera poses, occluders and straight-wheel footprint from our SDF."""
    path = Path(get_package_share_directory('car_sim')) / 'models/car/model.sdf'
    model = ET.parse(path).getroot().find('model')
    chassis = model.find("link[@name='chassis']")
    chassis_to_car = sdf_transform(chassis)

    camera_to_car = {}
    for view in VIEWS:
        sensor = chassis.find(f"sensor[@name='{view}_camera']")
        camera_to_car[view] = chassis_to_car @ sdf_transform(sensor)

    body = chassis.find("collision[@name='body_collision']")
    body_to_car = chassis_to_car @ sdf_transform(body)
    half_size = np.fromstring(body.findtext('geometry/box/size'), sep=' ') / 2
    if half_size.size != 3:
        raise ValueError(f'Expected three body dimensions in {path}')

    # The rectangle spans the body length and the outer edges of the straight tires.
    half_length, half_width = half_size[:2]
    padding = 0.01  # meters, for the occlusion checks only
    wheels = []
    for name in ('front_left', 'front_right', 'rear_left', 'rear_right'):
        link = model.find(f"link[@name='{name}_wheel']")
        tire = link.find("collision[@name='tire_collision']")
        tire_to_car = sdf_transform(link) @ sdf_transform(tire)
        center = tire_to_car[:3, 3]
        radius = float(tire.findtext('geometry/cylinder/radius'))
        half_tire_width = float(tire.findtext('geometry/cylinder/length')) / 2
        half_width = max(half_width, abs(center[1]) + half_tire_width)

        # A sphere encloses the tire through the full steering range.
        wheels.append((center, np.hypot(radius, half_tire_width) + padding))

    occluders = ((body_to_car, half_size + padding), wheels)
    return camera_to_car, occluders, (half_length, half_width)


def sdf_transform(element):
    """Convert a parent-relative SDF pose (x, y, z, roll, pitch, yaw) to a 4×4 matrix."""
    if element is None:
        raise ValueError('Missing camera, link or collision in car model')
    pose = element.find('pose')
    if pose is None:
        return np.eye(4)
    if pose.get('relative_to') is not None:
        raise ValueError(f"Expected a parent-relative pose for {element.get('name')}")
    x, y, z, roll, pitch, yaw = map(float, (pose.text or '').split())
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)

    roll_rotation = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    pitch_rotation = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    yaw_rotation = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])

    transform = np.eye(4)
    transform[:3, :3] = yaw_rotation @ pitch_rotation @ roll_rotation
    transform[:3, 3] = (x, y, z)
    return transform


def car_points_to_camera_pixels(points_car, car_to_camera, info):
    """Project an (H, W, 3) car-frame grid into an (H, W, 2) camera pixel map.

    Invalid projections are (-1, -1). The camera images must be undistorted.
    """
    if any(abs(coefficient) > 1e-9 for coefficient in info.d):
        raise ValueError('Camera images must be undistorted before pinhole projection')
    fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
    if fx <= 0 or fy <= 0 or info.width <= 0 or info.height <= 0:
        raise ValueError('CameraInfo must contain valid intrinsics and image dimensions')

    # Apply R p + t to the whole grid. NumPy stores each point as a row.
    rotation = car_to_camera[:3, :3]
    sensor = points_car @ rotation.T + car_to_camera[:3, 3]

    # Gazebo uses (forward, left, up). The optical axes are (right, down, forward).
    depth = sensor[..., 0]
    with np.errstate(divide='ignore', invalid='ignore'):
        u = cx - fx * (sensor[..., 1] / depth)
        v = cy - fy * (sensor[..., 2] / depth)

    valid = (depth > 0) & (u >= 0) & (u < info.width) & (v >= 0) & (v < info.height)
    pixels = np.full((*depth.shape, 2), -1, dtype=np.float32)
    # Keep bilinear sampling at the last row or column inside the image.
    pixels[valid, 0] = np.minimum(u[valid], info.width - 1)
    pixels[valid, 1] = np.minimum(v[valid], info.height - 1)
    return pixels


def blocked_by_car(points_car, camera_position, occluders):
    """Return True for each ground point hidden by the chassis or a wheel."""
    body, wheels = occluders
    rays = points_car - camera_position

    blocked = hits_chassis(camera_position, rays, body)
    for center, radius in wheels:
        blocked |= hits_wheel(camera_position, rays, center, radius)
    return blocked


def hits_chassis(camera, rays, body):
    """Check where the segments pass inside all three bounds of the chassis box."""
    body_to_car, half_size = body
    rotation = body_to_car[:3, :3]
    origin = (camera - body_to_car[:3, 3]) @ rotation
    direction = rays @ rotation

    # A segment parallel to a pair of faces cannot enter from outside them.
    parallel = np.abs(direction) < 1e-12
    outside = np.abs(origin) > half_size
    parallel_miss = np.any(parallel & outside, axis=-1)

    # Find the interval of t inside each pair of faces. Parallel axes add no limits.
    safe_direction = np.where(parallel, 1.0, direction)
    first = (-half_size - origin) / safe_direction
    second = (half_size - origin) / safe_direction
    axis_entry = np.where(parallel, -np.inf, np.minimum(first, second))
    axis_exit = np.where(parallel, np.inf, np.maximum(first, second))

    # The three intervals must overlap between the camera (t=0) and ground (t=1).
    enter = axis_entry.max(axis=-1)
    leave = axis_exit.min(axis=-1)
    return ~parallel_miss & (enter <= leave) & (enter < 1) & (leave > 0)


def hits_wheel(camera, rays, center, radius):
    """Find the closest point on each camera-to-ground segment to the wheel center."""
    length_squared = np.sum(rays * rays, axis=-1)
    safe_length_squared = np.where(length_squared > 0, length_squared, 1)
    t = (rays @ (center - camera)) / safe_length_squared
    t = np.clip(t, 0, 1)
    closest = camera + t[..., None] * rays
    distance = np.linalg.norm(closest - center, axis=-1)

    # Touching only the camera or ground endpoint does not block the segment.
    interior = (t > 0) & (t < 1)
    hit = np.where(interior, distance <= radius, distance < radius)
    return (length_squared > 0) & hit


def main():
    rclpy.init()
    node = BevPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception:
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
