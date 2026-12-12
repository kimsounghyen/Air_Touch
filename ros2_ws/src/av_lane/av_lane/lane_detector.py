"""차선 인식 노드

구독: /camera/image_raw (sensor_msgs/Image), /camera/camera_info (있으면 내부 파라미터 사용)
발행:
  /lane/target       geometry_msgs/PointStamped  base_link 기준 목표점 (차선 중심, lookahead 거리)
  /lane/heading      std_msgs/Float32            차선 중심 방향 (rad, 왼쪽 +)
  /lane/detected     std_msgs/Bool
  /lane/debug_image  sensor_msgs/Image           버드아이뷰 + 검출 결과 (RViz/rqt_image_view로 확인)

카메라 장착값(cam_height, cam_pitch, cam_x)은 URDF(av_bot.urdf.xacro)와 같게 맞춰야 합니다.
"""
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, Float32

from av_lane.lane_core import CameraModel, LaneDetector, LaneParams


class LaneDetectorNode(Node):
    def __init__(self):
        super().__init__('lane_detector')
        d = self.declare_parameter
        # 카메라 장착 (샤시 v1: 렌즈 높이 148mm, 수평, 렌즈면 base_link 앞 117mm)
        d('cam_height', 0.1482)
        d('cam_pitch', 0.0)
        d('cam_x', 0.117)
        d('hfov', 1.36)               # camera_info 없을 때만 사용
        d('process_width', 320)       # 처리 해상도(가로). 1080p 웹캠도 줄여서 처리
        # 차선/BEV
        lp = LaneParams()
        for k in ('fwd_min', 'fwd_max', 'lat_max', 'res', 'lane_width', 'window_half_w', 'lookahead'):
            d(k, getattr(lp, k))
        for k in ('white_thresh', 'n_windows', 'min_pix'):
            d(k, getattr(lp, k))
        d('publish_debug', True)
        d('base_frame', 'base_link')

        self.bridge = CvBridge()
        self.info = None
        self.det = None
        self.pub_target = self.create_publisher(PointStamped, '/lane/target', 10)
        self.pub_heading = self.create_publisher(Float32, '/lane/heading', 10)
        self.pub_ok = self.create_publisher(Bool, '/lane/detected', 10)
        self.pub_dbg = self.create_publisher(Image, '/lane/debug_image', qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/image_raw', self.on_image, qos_profile_sensor_data)
        self.frames = 0
        self.hits = 0
        self.create_timer(5.0, self.report)

    def on_info(self, msg):
        self.info = msg

    def _build(self, w, h):
        g = lambda k: self.get_parameter(k).value  # noqa: E731
        pw = g('process_width')
        scale = pw / float(w) if pw and w > pw else 1.0
        W, H = int(round(w * scale)), int(round(h * scale))
        if self.info is not None and self.info.k[0] > 0:
            k = self.info.k
            cam = CameraModel(k[0] * scale, k[4] * scale, k[2] * scale, k[5] * scale, W, H,
                              g('cam_height'), g('cam_pitch'))
            src = 'camera_info'
        else:
            cam = CameraModel.from_fov(W, H, g('hfov'), g('cam_height'), g('cam_pitch'))
            src = 'hfov 파라미터'
        lp = LaneParams(**{k: g(k) for k in LaneParams.__dataclass_fields__})
        self.det = LaneDetector(cam, lp)
        self.get_logger().info(f'차선 인식 준비: 입력 {w}x{h} → 처리 {W}x{H}, 내부 파라미터={src}, '
                               f'BEV {self.det.bev_w}x{self.det.bev_h}px')

    def on_image(self, msg):
        if self.det is None:
            self._build(msg.width, msg.height)
        img = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        want_dbg = self.get_parameter('publish_debug').value and self.pub_dbg.get_subscription_count() > 0
        r = self.det.process(img, want_debug=want_dbg)
        self.frames += 1
        self.hits += int(r.ok)
        self.pub_ok.publish(Bool(data=r.ok))
        if r.ok:
            t = PointStamped()
            t.header.stamp = msg.header.stamp
            t.header.frame_id = self.get_parameter('base_frame').value
            t.point.x = self.det.p.lookahead + self.get_parameter('cam_x').value
            t.point.y = r.center_lat
            self.pub_target.publish(t)
            self.pub_heading.publish(Float32(data=r.heading))
        if want_dbg and r.debug is not None:
            m = self.bridge.cv2_to_imgmsg(r.debug, 'bgr8')
            m.header = msg.header
            self.pub_dbg.publish(m)

    def report(self):
        if self.frames:
            self.get_logger().info(f'최근 5초: {self.frames}프레임, 검출률 {100 * self.hits / self.frames:.0f}%')
        self.frames = self.hits = 0


def main():
    rclpy.init()
    node = LaneDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
