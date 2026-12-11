import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Range, PointCloud2, PointField
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster, Buffer, TransformListener
from coppeliasim_zmqremoteapi_client import RemoteAPIClient
import math
import struct

class Sonares(Node):
    def __init__(self):
        super().__init__('sonares_node')

        # --- Conexão ZMQ ---
        client = RemoteAPIClient()
        self.sim = client.require('sim')

        # Handles dos sensores
        self.sonar1 = self.sim.getObject('/proximitySensor1')  # frontal
        self.sonar2 = self.sim.getObject('/proximitySensor2')  # traseiro

        # --- Publishers ---
        self.pub_frontal = self.create_publisher(Range, '/sonar/frontal', 10)
        self.pub_traseiro = self.create_publisher(Range, '/sonar/traseiro', 10)
        self.pub_pontos_base = self.create_publisher(PointCloud2, '/sonar/pontos_base', 10)
        self.pub_pontos_odom = self.create_publisher(PointCloud2, '/sonar/pontos_odom', 10)

        # --- TF estática ---
        self.tf_static = StaticTransformBroadcaster(self)
        self.publish_static_tf()

        # --- TF listener ---
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # --- Timer ---
        self.timer = self.create_timer(0.05, self.ler_sonares)  # 20 Hz

        self.get_logger().info('Nó de sonares iniciado (frontal e traseiro).')

    def publish_static_tf(self):
        # Sensor frontal: x = -0.1, y = 0, z = 0.175
        tf1 = TransformStamped()
        tf1.header.stamp = self.get_clock().now().to_msg()
        tf1.header.frame_id = 'base_link'
        tf1.child_frame_id = 'sonar_frontal_link'
        tf1.transform.translation.x = -0.1
        tf1.transform.translation.y = 0.0
        tf1.transform.translation.z = 0.175
        tf1.transform.rotation.w = 1.0
        self.tf_static.sendTransform(tf1)

        # Sensor traseiro: x = +0.1, y = 0, z = 0.175
        tf2 = TransformStamped()
        tf2.header.stamp = self.get_clock().now().to_msg()
        tf2.header.frame_id = 'base_link'
        tf2.child_frame_id = 'sonar_traseiro_link'
        tf2.transform.translation.x = 0.1
        tf2.transform.translation.y = 0.0
        tf2.transform.translation.z = 0.175
        tf2.transform.rotation.w = 1.0
        self.tf_static.sendTransform(tf2)

    def ler_sonares(self):
        # --- Leitura do sonar frontal ---
        result1, distance1, _, _, _ = self.sim.readProximitySensor(self.sonar1)
        range1 = distance1 if result1 > 0 else float('inf')

        msg1 = Range()
        msg1.header.stamp = self.get_clock().now().to_msg()
        msg1.header.frame_id = 'sonar_frontal_link'
        msg1.radiation_type = Range.ULTRASOUND
        msg1.field_of_view = 0.26
        msg1.min_range = 0.02
        msg1.max_range = 3.0
        msg1.range = range1
        self.pub_frontal.publish(msg1)

        # --- Leitura do sonar traseiro ---
        result2, distance2, _, _, _ = self.sim.readProximitySensor(self.sonar2)
        range2 = distance2 if result2 > 0 else float('inf')

        msg2 = Range()
        msg2.header.stamp = self.get_clock().now().to_msg()
        msg2.header.frame_id = 'sonar_traseiro_link'
        msg2.radiation_type = Range.ULTRASOUND
        msg2.field_of_view = 0.26
        msg2.min_range = 0.02
        msg2.max_range = 3.0
        msg2.range = range2
        self.pub_traseiro.publish(msg2)

        # --- Pontos no referencial do robô (base_link) ---
        # Posições reais dos sensores: frontal em x=-0.1, traseiro em x=+0.1
        # Assumindo que o sensor frontal aponta para -X e o traseiro para +X
        pontos = []
        if result1 > 0 and distance1 <= 3.0:
            x = -0.1 - distance1  # sensor frontal em x=-0.1, aponta para -X
            y = 0.0
            z = 0.175
            pontos.append((x, y, z))
        if result2 > 0 and distance2 <= 3.0:
            x = 0.1 + distance2   # sensor traseiro em x=+0.1, aponta para +X
            y = 0.0
            z = 0.175
            pontos.append((x, y, z))

        if pontos:
            cloud = self.criar_pointcloud(pontos, 'base_link')
            self.pub_pontos_base.publish(cloud)

            # --- Transformar para odom (se a TF estiver disponível) ---
            try:
                transform = self.tf_buffer.lookup_transform(
                    'odom', 'base_link', rclpy.time.Time())
                pontos_odom = []
                for (x, y, z) in pontos:
                    tx = transform.transform.translation.x
                    ty = transform.transform.translation.y
                    qz = transform.transform.rotation.z
                    qw = transform.transform.rotation.w
                    yaw = 2 * math.atan2(qz, qw)
                    x_odom = tx + x * math.cos(yaw) - y * math.sin(yaw)
                    y_odom = ty + x * math.sin(yaw) + y * math.cos(yaw)
                    pontos_odom.append((x_odom, y_odom, z))

                cloud_odom = self.criar_pointcloud(pontos_odom, 'odom')
                self.pub_pontos_odom.publish(cloud_odom)
            except Exception as e:
                # Não quebra o nó; apenas avisa (warning, não warn)
                self.get_logger().warning(f'TF odom->base_link indisponível: {e}')

    def criar_pointcloud(self, pontos, frame_id):
        cloud = PointCloud2()
        cloud.header.stamp = self.get_clock().now().to_msg()
        cloud.header.frame_id = frame_id
        cloud.height = 1
        cloud.width = len(pontos)
        cloud.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        cloud.is_bigendian = False
        cloud.point_step = 12
        cloud.row_step = cloud.point_step * cloud.width
        cloud.is_dense = True
        buffer = []
        for (x, y, z) in pontos:
            buffer.append(struct.pack('fff', x, y, z))
        cloud.data = b''.join(buffer)
        return cloud

def main(args=None):
    rclpy.init(args=args)
    node = Sonares()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
