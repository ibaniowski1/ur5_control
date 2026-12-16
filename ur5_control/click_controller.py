#!/usr/bin/env python3
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration

# Kolejnosc przegubow UR5 (tak samo jak w komendach testowych)
JOINT_NAMES = [
    'shoulder_pan_joint',   # 0 - obrot podstawy
    'shoulder_lift_joint',  # 1 - ramie gora/dol
    'elbow_joint',
    'wrist_1_joint',
    'wrist_2_joint',
    'wrist_3_joint',
]


class ClickController(Node):

    def __init__(self):
        super().__init__('click_controller')

        # Parametry (mozna zmienic przy uruchomieniu: --ros-args -p nazwa:=wartosc)
        self.declare_parameter('joint_index', 1)    # 0 = podstawa, 1 = ramie gora/dol
        self.declare_parameter('step', 0.2)         # o ile radianow ruszyc na klikniecie
        self.declare_parameter('move_time', 2)      # w ile sekund wykonac ruch
        self.declare_parameter('topic', '/scaled_joint_trajectory_controller/joint_trajectory')

        self.joint_index = self.get_parameter('joint_index').value
        self.step = self.get_parameter('step').value
        self.move_time = self.get_parameter('move_time').value
        topic = self.get_parameter('topic').value

        # Okno
        self.width = 640
        self.height = 480
        self.window_name = 'UR5 control'
        self.last_click = None
        self.status = 'Kliknij w okno'

        # Aktualne pozycje przegubow (None dopoki nie przyjdzie /joint_states)
        self.current_positions = None

        # Publisher trajektorii i subscriber pozycji przegubow
        self.publisher = self.create_publisher(JointTrajectory, topic, 10)
        self.subscription = self.create_subscription(
            JointState, '/joint_states', self.joint_states_callback, 10)

        cv2.namedWindow(self.window_name)
        cv2.setMouseCallback(self.window_name, self.mouse_callback)

        # Timer odswiezajacy okno 20 razy na sekunde
        self.timer = self.create_timer(0.05, self.draw_window)

        self.get_logger().info('Click controller uruchomiony')

    def joint_states_callback(self, msg):
        # /joint_states moze miec inna kolejnosc - ukladamy po nazwach
        positions = dict(zip(msg.name, msg.position))
        if all(name in positions for name in JOINT_NAMES):
            self.current_positions = [positions[name] for name in JOINT_NAMES]

    def mouse_callback(self, event, x, y, flags, param):
        if event != cv2.EVENT_LBUTTONDOWN:
            return
        self.last_click = (x, y)
        if y < self.height // 2:
            self.move(up=True)
        elif y > self.height // 2:
            self.move(up=False)

    def move(self, up):
        if self.current_positions is None:
            self.status = 'Brak /joint_states - czy sterownik dziala?'
            self.get_logger().warn(self.status)
            return

        delta = self.step if up else -self.step
        # Dla shoulder_lift_joint ruch w gore to zmniejszanie kata
        if self.joint_index == 1:
            delta = -delta

        target = list(self.current_positions)
        target[self.joint_index] += delta

        point = JointTrajectoryPoint()
        point.positions = target
        point.time_from_start = Duration(sec=self.move_time)

        msg = JointTrajectory()
        msg.joint_names = JOINT_NAMES
        msg.points = [point]
        self.publisher.publish(msg)

        self.status = 'W gore' if up else 'W dol'
        self.get_logger().info(
            f'{self.status}: {JOINT_NAMES[self.joint_index]} -> {target[self.joint_index]:.2f} rad')

    def draw_window(self):
        img = np.zeros((self.height, self.width, 3), np.uint8)
        mid = self.height // 2
        img[:mid] = (60, 40, 20)
        img[mid:] = (20, 20, 60)
        cv2.line(img, (0, mid), (self.width, mid), (255, 255, 255), 2)
        cv2.putText(img, 'GORA', (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1, (255, 255, 255), 2)
        cv2.putText(img, 'DOL', (20, self.height - 50), cv2.FONT_HERSHEY_SIMPLEX, 1, (255, 255, 255), 2)
        cv2.putText(img, f'Status: {self.status}', (20, self.height - 15),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 1)
        if self.last_click is not None:
            cv2.circle(img, self.last_click, 8, (0, 255, 0), -1)
        cv2.imshow(self.window_name, img)
        cv2.waitKey(1)


def main(args=None):
    rclpy.init(args=args)
    node = ClickController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
