import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time

from std_msgs.msg import Header
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2

from tf2_ros import Buffer, TransformListener, TransformException


class SegmentacaoSolo(Node):
    """
    Segmentação da ESTRADA (não apenas de "solo plano") a partir de um Velodyne.

    Pipeline:
      0. Remover pontos invalidos/proximos e aplicar ROI.
      1. RANSAC de um plano horizontal com amostras do corredor central (estrada),
         refinado por SVD. Opcionalmente, quádrica ajustada aos inliers.
      2. Calcular dz = altura de cada ponto acima dessa superfície.
      3. Candidatos a estrada: dz pequeno (o passeio fica ~10-15 cm acima).
      4. Por anel do LiDAR, ficar só com o troço contínuo de candidatos que
         contém o eixo do veículo. O que está para lá do lancil fica de fora,
         mesmo que esteja à altura da estrada.
    """

    def __init__(self):
        super().__init__('segmentacao_solo')

        self.declare_parameter('alcance', 20.0)         # m, ROI em x e y
        self.declare_parameter('z_candidatos', 0.6)     # |z| máx. dos pontos usados no ajuste
        self.declare_parameter('dz_acima', 0.07)        # m acima da superfície ainda é estrada
        self.declare_parameter('dz_abaixo', 0.12)       # m abaixo da superfície ainda é estrada
        self.declare_parameter('lacuna_max', 0.5)       # m, salto máx. entre pontos consecutivos do anel
        self.declare_parameter('semente_y_max', 2.0)    # m, distância máx. ao eixo do veículo
        self.declare_parameter('passo_elevacao', 2.0)   # graus (só se a nuvem não tiver campo 'ring')
        self.declare_parameter('ransac_iter', 150)      # hipóteses RANSAC
        self.declare_parameter('ransac_tol', 0.03)      # m, distância ao plano para contar como inlier
        self.declare_parameter('usar_quadrica', True)  # refinar para superfície curva com os inliers
        # Pré-processamento (distância no sensor; ROI em base_footprint).
        self.declare_parameter('distancia_min', 0.5)
        self.declare_parameter('ativar_roi', True)
        self.declare_parameter('x_min', -20.0)
        self.declare_parameter('x_max', 5.0)
        self.declare_parameter('y_min', -10.0)
        self.declare_parameter('y_max', 10.0)
        self.declare_parameter('z_min', -1.0)
        self.declare_parameter('z_max', 3.0)
        self.rng = np.random.default_rng(42)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.referencial = 'base_footprint'

        self.publicador_solo = self.create_publisher(
            PointCloud2, '/percecao/solo', 10
        )
        self.publicador_obstaculos = self.create_publisher(
            PointCloud2, '/percecao/obstaculos', 10
        )

        self.publicador_filtrada = self.create_publisher(
            PointCloud2, '/percecao/nuvem_filtrada', 10
        )
        self.subscritor = self.create_subscription(
            PointCloud2,
            '/velodyne_points',
            self.processar_nuvem,
            qos_profile_sensor_data
        )

        self.contador = 0
        self.avisou_tf = False
        self.avisou_ring = False
        self.coef_anterior = None
        self.config_anterior = None

        self.get_logger().info(
            'Segmentacao iniciada. A aguardar nuvens e TF...'
        )

    # ------------------------------------------------------------------
    # Utilitários
    # ------------------------------------------------------------------
    @staticmethod
    def matriz_rotacao(q):
        """Converte quaternion ROS (x,y,z,w) numa matriz 3x3."""
        x, y, z, w = q.x, q.y, q.z, q.w

        norma = np.sqrt(x*x + y*y + z*z + w*w)
        if norma == 0:
            raise ValueError('Quaternion com norma zero')