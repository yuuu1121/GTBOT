#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
thruster_bridge_node
편대 제어 스택(gtbot_formation velocity_loop)의 출력 thrusters
(Float64MultiArray 4ch [E,W,N,S] setpoint, -1..1, 시뮬 규약)를
cascade_controller 가 받는 cmd_vel(Twist, cmd 단위)로 바꾼다.

  velocity_loop ─thrusters─▶ thruster_bridge ─cmd_vel─▶ cascade_controller(헤딩 유지 OFF)
                                                          └─thruster_pwm_cmd─▶ pwm_node

믹서·배선 부호·데드존 보정·포화·타임아웃은 실기에서 맞춘 cascade_controller 것을 그대로 쓴다.
헤딩은 velocity_loop 가 잡으므로 cascade_controller 는 hold_enabled=false, manual_yaw_gain=1.0
(angular.z 가 곧 N)으로 띄워야 한다 — gtbot_formation pwm_agent.launch.py 가 그렇게 띄운다.

변환: 시뮬 믹서(gtbot_formation/mixer.py setpoints)의 역산
  sx = (s[3]-s[2])/2   # 선수 방향 병진
  sy = (s[1]-s[0])/2   # 우현 방향 병진 (제어 프레임은 z-아래)
  sw = mean(s)         # 요. 시뮬 실측: sw>0 이면 z-아래 yaw 감소 = 위에서 보아 반시계
이를 FLU(X+ 전진, Y+ 좌측, N+ 반시계)로: X = gx*sx, Y = gy*sy, N = gn*sw.

캘리브레이션 노브 axis_gain [gx, gy, gn] (부호 + 크기, 물에서 재보정):
  기본 [0.3, -0.3, 1.0] — 우현→좌측이라 gy 음수. 크기는 출발점이다.
  전진 지령에 후진하면 gx, 횡이동이 반대면 gy, 헤딩이 발산하면 gn 부호를 뒤집을 것.
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64MultiArray


def setpoints_to_xyn(s, axis_gain, xy_max=float('inf')):
    """4ch [E,W,N,S] setpoint -> (X, Y, N).

    cascade_controller 는 X, Y 를 축마다 xy_max 로 잘라 병진 방향이 틀어진다.
    여기서 같은 비율로 줄여 방향을 유지한다."""
    sx = (s[3] - s[2]) / 2.0
    sy = (s[1] - s[0]) / 2.0
    sw = sum(s[:4]) / 4.0
    x, y = axis_gain[0] * sx, axis_gain[1] * sy
    peak = max(abs(x), abs(y))
    if peak > xy_max:
        x, y = x * xy_max / peak, y * xy_max / peak
    return x, y, axis_gain[2] * sw


class ThrusterBridgeNode(Node):

    def __init__(self):
        super().__init__('thruster_bridge')
        self.axis_gain = list(self.declare_parameter('axis_gain', [0.3, -0.3, 1.0]).value)
        self.xy_max = self.declare_parameter('xy_max', 0.15).value
        in_topic = self.declare_parameter('setpoint_topic', 'thrusters').value
        out_topic = self.declare_parameter('cmd_vel_topic', 'cmd_vel').value
        if len(self.axis_gain) != 3:
            raise ValueError(f'axis_gain 은 3개여야 합니다 (받음: {self.axis_gain})')
        self.pub = self.create_publisher(Twist, out_topic, 10)
        self.create_subscription(Float64MultiArray, in_topic, self.on_setpoints, 10)
        self.get_logger().info(
            f'bridge 시작: {in_topic}(4ch setpoint) -> {out_topic}(Twist), axis_gain={self.axis_gain}')

    def on_setpoints(self, msg):
        if len(msg.data) < 4:
            self.get_logger().error(f'setpoint 4개가 필요합니다 (받음: {len(msg.data)})')
            return
        t = Twist()
        t.linear.x, t.linear.y, t.angular.z = setpoints_to_xyn(msg.data, self.axis_gain, self.xy_max)
        self.pub.publish(t)


def main(args=None):
    rclpy.init(args=args)
    node = ThrusterBridgeNode()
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
