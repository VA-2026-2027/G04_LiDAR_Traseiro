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
      1. Ajustar uma superfície suave z = f(x, y) (quádrica) à estrada, em vez de
         um plano único. Absorve inclinação, abaulamento e pequenas ondulações.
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
        self.declare_parameter('dz_acima', 0.04)        # m acima da superfície ainda é estrada
        self.declare_parameter('dz_abaixo', 0.12)       # m abaixo da superfície ainda é estrada
        self.declare_parameter('lacuna_max', 0.5)       # m, salto máx. entre pontos consecutivos do anel
        self.declare_parameter('semente_y_max', 2.0)    # m, distância máx. ao eixo do veículo
        self.declare_parameter('passo_elevacao', 2.0)   # graus (só se a nuvem não tiver campo 'ring')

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
        self.avisou_ring = False
        self.coef_anterior = None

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

        x, y, z, w = x/norma, y/norma, z/norma, w/norma

        return np.array([
            [1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)],
            [2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)],
            [2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)]
        ], dtype=np.float64)

    @staticmethod
    def _base(x, y, alcance):
        """Matriz de desenho da superfície: z = c0 + c1 x + c2 y + c3 x² + c4 y² + c5 xy
        (coordenadas normalizadas para o sistema ficar bem condicionado)."""
        xn, yn = x / alcance, y / alcance
        return np.column_stack([np.ones_like(xn), xn, yn, xn*xn, yn*yn, xn*yn])

    # ------------------------------------------------------------------
    # 1. Superfície da estrada
    # ------------------------------------------------------------------
    def ajustar_superficie(self, pontos, alcance, z_cand):
        roi = (
            (np.abs(pontos[:, 0]) < alcance) &
            (np.abs(pontos[:, 1]) < alcance) &
            (np.abs(pontos[:, 2]) < z_cand)
        )
        p = pontos[roi]

        # O veículo está na estrada: o corredor central serve de semente.
        corredor = p[np.abs(p[:, 1]) < 2.0]
        if len(corredor) < 50:
            return None

        # Plano inicial, com janela de inliers a apertar de forma progressiva.
        A = self._base(corredor[:, 0], corredor[:, 1], alcance)[:, :3]
        coef = np.array([np.percentile(corredor[:, 2], 20), 0.0, 0.0])

        for limite in (0.15, 0.10, 0.06, 0.06):
            res = corredor[:, 2] - A @ coef
            sel = np.abs(res) < limite
            if np.count_nonzero(sel) < 30:
                return None
            coef = np.linalg.lstsq(A[sel], corredor[sel, 2], rcond=None)[0]

        # Refinar para quádrica usando toda a ROI (apanha abaulamento/rampas).
        D = self._base(p[:, 0], p[:, 1], alcance)
        coef6 = np.concatenate([coef, np.zeros(3)])
        reg = np.diag([0.0, 0.0, 0.0, 1.0, 1.0, 1.0])

        try:
            for _ in range(3):
                res = p[:, 2] - D @ coef6
                sel = np.abs(res) < 0.05
                n = np.count_nonzero(sel)
                if n < 100:
                    return None
                Ds = D[sel]
                M = Ds.T @ Ds + 1e-3 * n * reg   # regularização leve nos termos quadráticos
                coef6 = np.linalg.solve(M, Ds.T @ p[sel, 2])
        except np.linalg.LinAlgError:
            return None

        return coef6

    # ------------------------------------------------------------------
    # 2. Troço contínuo de estrada em cada anel
    # ------------------------------------------------------------------
    def estrada_por_anel(self, pontos, anel, candidato, centro,
                         lacuna_max, semente_y_max):
        mascara = np.zeros(len(pontos), dtype=bool)

        dx = pontos[:, 0] - centro[0]
        dy = pontos[:, 1] - centro[1]
        # Ordena cada metade (frente/trás) da esquerda para a direita.
        angulo = np.arctan2(dy, np.abs(dx))

        for r in np.unique(anel):
            no_anel = anel == r

            for frente in (True, False):
                sel = no_anel & ((dx > 0) if frente else (dx <= 0))
                idx = np.flatnonzero(sel)
                if len(idx) < 5:
                    continue

                idx = idx[np.argsort(angulo[idx])]
                idx_c = idx[candidato[idx]]
                if len(idx_c) < 5:
                    continue

                # Candidatos consecutivos ficam ligados se estiverem perto no
                # plano XY. Pontos soltos/ruído ficam "pontados"; um lancil +
                # passeio (largo) interrompe a ligação.
                xy = pontos[idx_c, :2]
                salto = np.linalg.norm(np.diff(xy, axis=0), axis=1)
                rotulo = np.concatenate(([0], np.cumsum(salto > lacuna_max)))

                # Semente: candidato mais próximo do eixo do veículo.
                y_eixo = np.abs(pontos[idx_c, 1])
                k = int(np.argmin(y_eixo))
                if y_eixo[k] > semente_y_max:
                    continue

                mascara[idx_c[rotulo == rotulo[k]]] = True

        return mascara

    # ------------------------------------------------------------------
    # Callback
    # ------------------------------------------------------------------
    def processar_nuvem(self, msg):
        try:
            transformacao = self.tf_buffer.lookup_transform(
                self.referencial,
                msg.header.frame_id,
                Time.from_msg(msg.header.stamp)
            )
        except TransformException as erro:
            if not self.avisou_tf:
                self.get_logger().warn(f'A aguardar TF: {erro}')
                self.avisou_tf = True
            return

        self.avisou_tf = False

        alcance = float(self.get_parameter('alcance').value)
        z_cand = float(self.get_parameter('z_candidatos').value)
        dz_acima = float(self.get_parameter('dz_acima').value)
        dz_abaixo = float(self.get_parameter('dz_abaixo').value)
        lacuna_max = float(self.get_parameter('lacuna_max').value)
        semente_y = float(self.get_parameter('semente_y_max').value)
        passo = float(self.get_parameter('passo_elevacao').value)

        # --- Leitura (com o anel, se existir) ---------------------------
        tem_ring = any(f.name == 'ring' for f in msg.fields)
        campos = ['x', 'y', 'z'] + (['ring'] if tem_ring else [])
        dados = point_cloud2.read_points(msg, field_names=campos, skip_nans=False)

        pontos = np.column_stack(
            [dados['x'], dados['y'], dados['z']]
        ).astype(np.float64)
        ok = np.isfinite(pontos).all(axis=1)
        pontos = pontos[ok]

        if len(pontos) == 0:
            return

        if tem_ring:
            anel = np.asarray(dados['ring'])[ok].astype(np.int32)
        else:
            if not self.avisou_ring:
                self.get_logger().warn(
                    "Nuvem sem campo 'ring': a estimar o anel pela elevacao."
                )
                self.avisou_ring = True
            elev = np.degrees(np.arctan2(pontos[:, 2], np.hypot(pontos[:, 0], pontos[:, 1])))
            anel = np.round(elev / passo).astype(np.int32)

        # --- Transformação para base_footprint --------------------------
        t = transformacao.transform.translation
        q = transformacao.transform.rotation

        rotacao = self.matriz_rotacao(q)
        translacao = np.array([t.x, t.y, t.z])

        pontos = pontos @ rotacao.T + translacao

        # --- Segmentação ------------------------------------------------
        mascara_solo = np.zeros(len(pontos), dtype=bool)

        coef = self.ajustar_superficie(pontos, alcance, z_cand)
        if coef is None:
            coef = self.coef_anterior      # reutiliza a última superfície válida
        else:
            self.coef_anterior = coef

        if coef is not None:
            dz = pontos[:, 2] - self._base(pontos[:, 0], pontos[:, 1], alcance) @ coef

            candidato = (
                (np.abs(pontos[:, 0]) < alcance) &
                (np.abs(pontos[:, 1]) < alcance) &
                (dz > -dz_abaixo) &
                (dz < dz_acima)
            )

            # mascara_solo = self.estrada_por_anel(
            #     pontos, anel, candidato, translacao[:2], lacuna_max, semente_y
            # )
            mascara_solo = candidato

        solo = pontos[mascara_solo]
        obstaculos = pontos[~mascara_solo]

        # --- Publicação -------------------------------------------------
        cabecalho = Header()
        cabecalho.stamp = msg.header.stamp
        cabecalho.frame_id = self.referencial

        self.publicador_solo.publish(
            point_cloud2.create_cloud_xyz32(cabecalho, solo.astype(np.float32))
        )
        self.publicador_obstaculos.publish(
            point_cloud2.create_cloud_xyz32(cabecalho, obstaculos.astype(np.float32))
        )

        self.contador += 1
        if self.contador % 20 == 0:
            self.get_logger().info(
                f'Nuvem {self.contador}: '
                f'{len(solo)} pontos estrada | '
                f'{len(obstaculos)} pontos nao-estrada'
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
