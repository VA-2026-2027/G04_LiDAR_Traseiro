import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2

from tf2_ros import Buffer, TransformListener, TransformException


class SegmentacaoSolo(Node):

    def __init__(self):
        super().__init__('segmentacao_solo')

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.referencial = 'base_footprint'

        self.publicador_solo = self.create_publisher(
            PointCloud2, '/percecao/solo', 10
        )

        self.publicador_obstaculos = self.create_publisher(
            PointCloud2, '/percecao/obstaculos', 10
        )

        self.subscritor = self.create_subscription(
            PointCloud2,
            '/velodyne_points',
            self.processar_nuvem,
            qos_profile_sensor_data
        )

        self.contador = 0
        self.avisou_tf = False
        self.rng = np.random.default_rng(42)

        self.get_logger().info(
            'Segmentacao iniciada. A aguardar nuvens e TF...'
        )

    @staticmethod
    def matriz_rotacao(q):
        """Converte quaternion ROS (x,y,z,w) numa matriz 3x3."""
        x, y, z, w = q.x, q.y, q.z, q.w

        norma = np.sqrt(x*x + y*y + z*z + w*w)
        if norma == 0:
            raise ValueError('Quaternion com norma zero')

        x, y, z, w = x/norma, y/norma, z/norma, w/norma

        return np.array([
            [1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)],
            [2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)],
            [2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)]
        ], dtype=np.float64)

    def encontrar_solo(self, pontos):
        n = len(pontos)
        mascara_solo = np.zeros(n, dtype=bool)

        # 1. Selecionar candidatos próximos da altura da estrada.
        # A estrada foi medida aproximadamente entre -0.08 e +0.02 m.
        candidatos = (
            (pontos[:, 2] > -0.15) &
            (pontos[:, 2] < 0.08) &
            (np.abs(pontos[:, 0]) < 20.0) &
            (np.abs(pontos[:, 1]) < 20.0)
        )

        indices = np.flatnonzero(candidatos)

        if len(indices) < 30:
            return mascara_solo

        amostra = pontos[indices]

        melhor_total = 0
        melhor_mascara = None
        tolerancia = 0.05

        # 2. RANSAC: procurar um plano aproximadamente horizontal.
        for _ in range(150):
            escolha = self.rng.choice(
                len(amostra),
                size=3,
                replace=False
            )

            p1, p2, p3 = amostra[escolha]

            normal = np.cross(p2 - p1, p3 - p1)
            norma = np.linalg.norm(normal)

            if norma < 1e-6:
                continue

            normal = normal / norma

            if abs(normal[2]) < 0.98:
                continue

            d = -np.dot(normal, p1)

            altura_centro = -d / normal[2]

            # Impedir que o plano escolhido fique muito acima da estrada.
            if not (-0.12 < altura_centro < 0.06):
                continue

            distancias = np.abs(amostra @ normal + d)

            mascara = distancias < tolerancia
            total = np.count_nonzero(mascara)

            if total > melhor_total:
                melhor_total = total
                melhor_mascara = mascara

        if melhor_mascara is None or melhor_total < 30:
            return mascara_solo

        # 3. Refinar o plano usando os pontos selecionados.
        pontos_plano = amostra[melhor_mascara]

        centro = pontos_plano.mean(axis=0)

        _, _, vh = np.linalg.svd(
            pontos_plano - centro,
            full_matrices=False
        )

        normal = vh[-1]

        if normal[2] < 0:
            normal = -normal

        d = -np.dot(normal, centro)

        # 4. Classificar apenas pontos próximos do plano da estrada.
        distancias = np.abs(pontos @ normal + d)

        mascara_solo = (
            (distancias < tolerancia) &
            (np.abs(pontos[:, 0]) < 20.0) &
            (np.abs(pontos[:, 1]) < 20.0)
        )

        return mascara_solo

    def processar_nuvem(self, msg):
        try:
            transformacao = self.tf_buffer.lookup_transform(
                self.referencial,
                msg.header.frame_id,
                rclpy.time.Time.from_msg(msg.header.stamp)
            )
        except TransformException as erro:
            if not self.avisou_tf:
                self.get_logger().warn(
                    f'A aguardar TF: {erro}'
                )
                self.avisou_tf = True
            return

        self.avisou_tf = False

        pontos = point_cloud2.read_points_numpy(
            msg,
            field_names=['x', 'y', 'z'],
            skip_nans=True
        )

        if len(pontos) == 0:
            return

        pontos = np.asarray(pontos, dtype=np.float64)

        # Aplicar a transformação TF à nuvem.
        t = transformacao.transform.translation
        q = transformacao.transform.rotation

        rotacao = self.matriz_rotacao(q)
        translacao = np.array([t.x, t.y, t.z])

        pontos_nivelados = pontos @ rotacao.T + translacao

        mascara_solo = self.encontrar_solo(pontos_nivelados)

        solo = pontos_nivelados[mascara_solo]
        obstaculos = pontos_nivelados[~mascara_solo]

        # Preservar o instante da nuvem original.
        cabecalho = msg.header
        cabecalho.frame_id = self.referencial

        msg_solo = point_cloud2.create_cloud_xyz32(
            cabecalho,
            solo.astype(np.float32)
        )

        msg_obstaculos = point_cloud2.create_cloud_xyz32(
            cabecalho,
            obstaculos.astype(np.float32)
        )

        self.publicador_solo.publish(msg_solo)
        self.publicador_obstaculos.publish(msg_obstaculos)

        self.contador += 1

        if self.contador % 20 == 0:
            self.get_logger().info(
                f'Nuvem {self.contador}: '
                f'{len(solo)} pontos solo | '
                f'{len(obstaculos)} pontos nao-solo'
            )


def main(args=None):
    rclpy.init(args=args)
    node = SegmentacaoSolo()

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
