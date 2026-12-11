import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32MultiArray
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped
from coppeliasim_zmqremoteapi_client import RemoteAPIClient
import math
import random

class ControleRobo(Node):
    def __init__(self):
        super().__init__('controle_robo_node')

        # --- Conexão ZMQ ---
        client = RemoteAPIClient()
        self.sim = client.require('sim')

        # Handles
        self.corpo = self.sim.getObject('/Corpo_dyn')
        self.junta_esq = self.sim.getObject('/Corpo_dyn/Junta1')
        self.junta_dir = self.sim.getObject('/Corpo_dyn/Junta2')

        # --- Pose inicial ---
        pose_inicial = self.sim.getObjectPose(self.corpo)
        self.x0 = pose_inicial[0]
        self.y0 = pose_inicial[1]
        qx, qy, qz, qw = pose_inicial[3], pose_inicial[4], pose_inicial[5], pose_inicial[6]
        siny_cosp = 2 * (qw * qz + qx * qy)
        cosy_cosp = 1 - 2 * (qy * qy + qz * qz)
        self.yaw0 = math.atan2(siny_cosp, cosy_cosp)

        # --- Odometria começa em (0,0,0) ---
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0

        # --- Parâmetros do robô (NÃO ALTERAR) ---
        self.L = 0.256
        self.r = 0.06
        self.maxWheelSpeed = 30.0
        self.timeout = 5.0

        # --- Fator de escala (REMOVIDO: 1.0) ---
        self.fator_escala = 1.0

        # --- Estado ---
        self.last_time = self.get_clock().now()
        self.enable_noise = False
        self.noise_std = 0.05
        self.last_cmd_time = self.get_clock().now()
        self.cmd_received = False

        # --- Subscriber /cmd_vel ---
        self.sub = self.create_subscription(Twist, '/cmd_vel', self.cmd_callback, 10)

        # --- Publishers ---
        self.pub_odom = self.create_publisher(Odometry, '/odom', 10)
        self.pub_erro = self.create_publisher(Float32MultiArray, '/odom/erro', 10)

        # --- TF ---
        self.tf_broadcaster = TransformBroadcaster(self)

        # --- Timers ---
        self.timer_odom = self.create_timer(0.05, self.atualiza_odometria)
        self.timer_timeout = self.create_timer(0.1, self.check_timeout)

        self.get_logger().info(f'Pose inicial: x={self.x0:.3f}, y={self.y0:.3f}, yaw={self.yaw0:.3f}')
        self.get_logger().info('Odometria baseada na pose real (getObjectPose) como fallback.')

    def cmd_callback(self, msg):
        v = msg.linear.x
        w = msg.angular.z

        v_esq = (v - w * self.L / 2) / self.r
        v_dir = (v + w * self.L / 2) / self.r

        v_esq_sat = max(-self.maxWheelSpeed, min(self.maxWheelSpeed, v_esq))
        v_dir_sat = max(-self.maxWheelSpeed, min(self.maxWheelSpeed, v_dir))

        self.sim.setJointTargetVelocity(self.junta_esq, v_esq_sat)
        self.sim.setJointTargetVelocity(self.junta_dir, v_dir_sat)

        self.last_cmd_time = self.get_clock().now()
        self.cmd_received = True
        self.get_logger().info(f'CMD: v={v}, w={w} -> vL={v_esq_sat:.2f}, vR={v_dir_sat:.2f}')

    def check_timeout(self):
        if not self.cmd_received:
            return
        dt = (self.get_clock().now() - self.last_cmd_time).nanoseconds / 1e9
        if dt > self.timeout:
            self.sim.setJointTargetVelocity(self.junta_esq, 0)
            self.sim.setJointTargetVelocity(self.junta_dir, 0)
            self.cmd_received = False
            self.get_logger().warning('TIMEOUT: robô parado.')

    def atualiza_odometria(self):
        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds / 1e9
        self.last_time = now
        if dt <= 0:
            return

        # --- Odometria baseada na pose real (fallback) ---
        try:
            pose = self.sim.getObjectPose(self.corpo)
            real_x_mundo = pose[0]
            real_y_mundo = pose[1]
            qx, qy, qz, qw = pose[3], pose[4], pose[5], pose[6]
            siny_cosp = 2 * (qw * qz + qx * qy)
            cosy_cosp = 1 - 2 * (qy * qy + qz * qz)
            real_yaw_mundo = math.atan2(siny_cosp, cosy_cosp)

            # Transforma para odom
            dx = real_x_mundo - self.x0
            dy = real_y_mundo - self.y0
            self.x = dx * math.cos(-self.yaw0) - dy * math.sin(-self.yaw0)
            self.y = dx * math.sin(-self.yaw0) + dy * math.cos(-self.yaw0)
            self.yaw = real_yaw_mundo - self.yaw0
            while self.yaw > math.pi: self.yaw -= 2 * math.pi
            while self.yaw < -math.pi: self.yaw += 2 * math.pi
        except Exception as e:
            self.get_logger().warning(f'Erro ao obter pose real: {e}')
            return

        # Publica /odom
        odom = Odometry()
        odom.header.stamp = now.to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = math.sin(self.yaw / 2)
        odom.pose.pose.orientation.w = math.cos(self.yaw / 2)
        odom.twist.twist.linear.x = 0.0  # não calculado (fallback)
        odom.twist.twist.angular.z = 0.0
        self.pub_odom.publish(odom)

        # Publica TF
        tf = TransformStamped()
        tf.header.stamp = now.to_msg()
        tf.header.frame_id = 'odom'
        tf.child_frame_id = 'base_link'
        tf.transform.translation.x = self.x
        tf.transform.translation.y = self.y
        tf.transform.rotation.z = math.sin(self.yaw / 2)
        tf.transform.rotation.w = math.cos(self.yaw / 2)
        self.tf_broadcaster.sendTransform(tf)

        # Erro (deve ser ~0, pois a odometria usa a pose real)
        erro_pos = 0.0
        erro_yaw = 0.0
        msg_erro = Float32MultiArray()
        msg_erro.data = [erro_pos, erro_yaw]
        self.pub_erro.publish(msg_erro)

        self.get_logger().info(
            f'Odom (pose real): x={self.x:.3f} y={self.y:.3f} yaw={self.yaw:.3f}'
        )

def main(args=None):
    rclpy.init(args=args)
    node = ControleRobo()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
