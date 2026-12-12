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

        # --- Pose inicial (para transformar ground truth para odom) ---
        pose_inicial = self.sim.getObjectPose(self.corpo)
        self.x0 = pose_inicial[0]
        self.y0 = pose_inicial[1]
        qx, qy, qz, qw = pose_inicial[3], pose_inicial[4], pose_inicial[5], pose_inicial[6]
        siny_cosp = 2 * (qw * qz + qx * qy)
        cosy_cosp = 1 - 2 * (qy * qy + qz * qz)
        self.yaw0 = math.atan2(siny_cosp, cosy_cosp)

        # --- Odometria começa em (0,0,0) no referencial odom ---
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0

        # --- Parâmetros do robô ---
        self.L = 0.256   # distância entre rodas (m)
        self.r = 0.06    # raio da roda (m)
        self.maxWheelSpeed = 30.0
        self.timeout = 5.0

        # --- Ruído configurável ---
        self.enable_noise = False
        self.noise_std = 0.05

        # --- Estado ---
        self.last_time = self.get_clock().now()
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
        self.get_logger().info(f'Odometria pelas rodas iniciada. Ruído: {self.enable_noise}')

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

        # --- Odometria pelas rodas ---
        v_esq = self.sim.getJointVelocity(self.junta_esq)
        v_dir = self.sim.getJointVelocity(self.junta_dir)

        if self.enable_noise:
            v_esq += self.noise_std * (2 * random.random() - 1)
            v_dir += self.noise_std * (2 * random.random() - 1)

        v = (v_esq + v_dir) * self.r / 2
        w = (v_dir - v_esq) * self.r / self.L

        self.x += v * math.cos(self.yaw) * dt
        self.y += v * math.sin(self.yaw) * dt
        self.yaw += w * dt

        # --- Publica /odom (pose estimada) ---
        odom = Odometry()
        odom.header.stamp = now.to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = math.sin(self.yaw / 2)
        odom.pose.pose.orientation.w = math.cos(self.yaw / 2)
        odom.twist.twist.linear.x = v
        odom.twist.twist.angular.z = w
        self.pub_odom.publish(odom)

        # --- Publica TF odom -> base_link ---
        tf = TransformStamped()
        tf.header.stamp = now.to_msg()
        tf.header.frame_id = 'odom'
        tf.child_frame_id = 'base_link'
        tf.transform.translation.x = self.x
        tf.transform.translation.y = self.y
        tf.transform.rotation.z = math.sin(self.yaw / 2)
        tf.transform.rotation.w = math.cos(self.yaw / 2)
        self.tf_broadcaster.sendTransform(tf)

        # --- Ground truth (pose real transformada para odom) ---
        try:
            pose = self.sim.getObjectPose(self.corpo)
            real_x_mundo = pose[0]
            real_y_mundo = pose[1]
            qx, qy, qz, qw = pose[3], pose[4], pose[5], pose[6]
            siny_cosp = 2 * (qw * qz + qx * qy)
            cosy_cosp = 1 - 2 * (qy * qy + qz * qz)
            real_yaw_mundo = math.atan2(siny_cosp, cosy_cosp)

            # Transforma para odom (relativo à pose inicial)
            dx = real_x_mundo - self.x0
            dy = real_y_mundo - self.y0
            real_x_odom = dx * math.cos(-self.yaw0) - dy * math.sin(-self.yaw0)
            real_y_odom = dx * math.sin(-self.yaw0) + dy * math.cos(-self.yaw0)
            real_yaw_odom = real_yaw_mundo - self.yaw0
            while real_yaw_odom > math.pi: real_yaw_odom -= 2 * math.pi
            while real_yaw_odom < -math.pi: real_yaw_odom += 2 * math.pi

            # --- Erro (odometria vs. ground truth) ---
            erro_x = self.x - real_x_odom
            erro_y = self.y - real_y_odom
            erro_pos = math.sqrt(erro_x**2 + erro_y**2)
            erro_yaw = self.yaw - real_yaw_odom
            while erro_yaw > math.pi: erro_yaw -= 2 * math.pi
            while erro_yaw < -math.pi: erro_yaw += 2 * math.pi

            msg_erro = Float32MultiArray()
            msg_erro.data = [erro_pos, erro_yaw]
            self.pub_erro.publish(msg_erro)

            self.get_logger().info(
                f'Odom: x={self.x:.3f} y={self.y:.3f} yaw={self.yaw:.3f} | '
                f'Real: x={real_x_odom:.3f} y={real_y_odom:.3f} yaw={real_yaw_odom:.3f} | '
                f'Erro: pos={erro_pos:.3f} yaw={erro_yaw:.3f}'
            )
        except Exception as e:
            self.get_logger().warning(f'Erro ao obter ground truth: {e}')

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
