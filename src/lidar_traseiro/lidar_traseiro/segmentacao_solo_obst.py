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
    Segmentação de ESTRADA, SOLO e OBSTÁCULOS a partir de um Velodyne.

    Saídas (todas em base_footprint):
      /percecao/estrada      só a estrada (troço contínuo que contém o eixo do veículo)
      /percecao/solo         todo o terreno: estrada + passeio + o que está a cota baixa
      /percecao/obstaculos   tudo o que não é solo
      /percecao/nuvem_filtrada  nuvem depois de distância mínima + ROI (debug)

    Pipeline (baseado em segmentacao_solo_v3 / QUAD):
      0. Remover pontos inválidos/próximos e aplicar ROI.
      1. Superfície da estrada: RANSAC de plano com o corredor central, refinado
         por mínimos quadrados e, opcionalmente, quádrica. Se a quádrica se afastar
         demasiado do plano (extrapolação), volta ao plano.
      2. dz = altura de cada ponto acima dessa superfície.
      3. Candidatos a estrada: dz pequeno. Candidatos a solo: janela de dz mais larga
         (apanha o passeio a ~10-15 cm).
      4. Por anel, a estrada é o troço contínuo de candidatos que contém o eixo do
         veículo. O que está para lá do lancil fica de fora da estrada, mas continua
         a ser solo.
    """

    def __init__(self):
        super().__init__('segmentacao_solo')

        self.declare_parameter('alcance', 20.0)         # m, ROI em x e y
        self.declare_parameter('z_candidatos', 0.6)     # |z| máx. dos pontos usados no ajuste
        self.declare_parameter('dz_acima', 0.05)        # m acima da superfície ainda é estrada
        self.declare_parameter('dz_abaixo', 0.12)       # m abaixo da superfície ainda é estrada
        self.declare_parameter('dz_solo_acima', 0.35)   # m acima da superfície ainda é solo (passeio)
        self.declare_parameter('lacuna_max', 0.5)       # m, salto máx. entre pontos consecutivos do anel
        self.declare_parameter('semente_y_max', 2.0)    # m, distância máx. ao eixo do veículo
        self.declare_parameter('passo_elevacao', 2.0)   # graus (só se a nuvem não tiver campo 'ring')
        self.declare_parameter('continuidade_por_anel', True)
        self.declare_parameter('ransac_iter', 150)
        self.declare_parameter('ransac_tol', 0.03)      # m
        self.declare_parameter('inclinacao_max', 0.15)  # declive máx. do plano (15 % ~ 8.5 graus)
        self.declare_parameter('usar_quadrica', True)
        self.declare_parameter('desvio_quadrica_max', 0.25)  # m, máx. diferença quádrica-plano
        # Pré-processamento (distância no sensor; ROI em base_footprint)
        self.declare_parameter('distancia_min', 0.5)
        self.declare_parameter('ativar_roi', True)
        self.declare_parameter('x_min', -25.0)
        self.declare_parameter('x_max', 5.0)
        self.declare_parameter('y_min', -8.0)
        self.declare_parameter('y_max', 8.0)
        self.declare_parameter('z_min', -1.0)
        self.declare_parameter('z_max', 3.0)
        # Caixa do próprio veículo (em base_footprint): pontos lá dentro são descartados
        self.declare_parameter('excluir_veiculo', True)
        self.declare_parameter('veiculo_x_min', -1.4)
        self.declare_parameter('veiculo_x_max', 1.4)
        self.declare_parameter('veiculo_y_min', -0.9)   # lado direito
        self.declare_parameter('veiculo_y_max', 0.9)    # lado esquerdo
        self.declare_parameter('veiculo_z_min', -0.3)
        self.declare_parameter('veiculo_z_max', 2.0)    # tem de cobrir a instalação do tejadilho

        self.rng = np.random.default_rng(42)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.referencial = 'base_footprint'

        self.pub_estrada = self.create_publisher(PointCloud2, '/percecao/estrada', 10)
        self.pub_solo = self.create_publisher(PointCloud2, '/percecao/solo', 10)
        self.pub_obst = self.create_publisher(PointCloud2, '/percecao/obstaculos', 10)
        self.pub_filtrada = self.create_publisher(PointCloud2, '/percecao/nuvem_filtrada', 10)

        self.subscritor = self.create_subscription(
            PointCloud2, '/velodyne_points', self.processar_nuvem, qos_profile_sensor_data
        )

        self.contador = 0
        self.avisou_tf = False
        self.avisou_ring = False
        self.coef_anterior = None

        self.get_logger().info('Segmentacao iniciada. A aguardar nuvens e TF...')

    def p(self, nome):
        return self.get_parameter(nome).value

    # ------------------------------------------------------------------
    # Utilitários
    # ------------------------------------------------------------------
    @staticmethod
    def matriz_rotacao(q):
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
        """z = c0 + c1 x + c2 y + c3 x² + c4 y² + c5 xy (coordenadas normalizadas)."""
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
        pr = pontos[roi]

        # O veículo está na estrada: o corredor central serve de semente.
        corredor = pr[np.abs(pr[:, 1]) < self.p('semente_y_max')]
        n = len(corredor)
        if n < 50:
            return None

        # --- RANSAC de plano z = c0 + c1 xn + c2 yn ---------------------
        A = self._base(corredor[:, 0], corredor[:, 1], alcance)[:, :3]
        z = corredor[:, 2]
        tol = float(self.p('ransac_tol'))
        decl_max = float(self.p('inclinacao_max'))

        melhor_sel, melhor_n = None, 0
        for _ in range(int(self.p('ransac_iter'))):
            i = self.rng.choice(n, 3, replace=False)
            try:
                c = np.linalg.solve(A[i], z[i])
            except np.linalg.LinAlgError:
                continue
            # declive em unidades físicas = coef / alcance
            if abs(c[1]) / alcance > decl_max or abs(c[2]) / alcance > decl_max:
                continue
            sel = np.abs(z - A @ c) < tol
            k = int(np.count_nonzero(sel))
            if k > melhor_n:
                melhor_n, melhor_sel = k, sel

        if melhor_sel is None or melhor_n < 30:
            return None

        coef3 = np.linalg.lstsq(A[melhor_sel], z[melhor_sel], rcond=None)[0]
        coef6 = np.concatenate([coef3, np.zeros(3)])

        if not self.p('usar_quadrica'):
            return coef6

        # --- Refinar para quádrica com toda a ROI -----------------------
        D = self._base(pr[:, 0], pr[:, 1], alcance)
        c6 = coef6.copy()
        reg = np.diag([0.0, 0.0, 0.0, 1.0, 1.0, 1.0])
        try:
            for _ in range(3):
                res = pr[:, 2] - D @ c6
                sel = np.abs(res) < 0.05
                m = int(np.count_nonzero(sel))
                if m < 100:
                    return coef6
                Ds = D[sel]
                M = Ds.T @ Ds + 1e-3 * m * reg
                c6 = np.linalg.solve(M, Ds.T @ pr[sel, 2])
        except np.linalg.LinAlgError:
            return coef6

        # Travão de segurança: a quádrica não pode afastar-se muito do plano
        # nos pontos que a suportam (evita curvar nos extremos da ROI).
        desvio = np.abs(D[sel] @ (c6 - coef6)).max()
        if desvio > float(self.p('desvio_quadrica_max')):
            return coef6
        return c6

    # ------------------------------------------------------------------
    # 2. Troço contínuo de estrada em cada anel
    # ------------------------------------------------------------------
    def estrada_por_anel(self, pontos, anel, candidato, centro):
        lacuna_max = float(self.p('lacuna_max'))
        semente_y_max = float(self.p('semente_y_max'))
        mascara = np.zeros(len(pontos), dtype=bool)

        dx = pontos[:, 0] - centro[0]
        dy = pontos[:, 1] - centro[1]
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

                xy = pontos[idx_c, :2]
                salto = np.linalg.norm(np.diff(xy, axis=0), axis=1)
                rotulo = np.concatenate(([0], np.cumsum(salto > lacuna_max)))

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
                self.referencial, msg.header.frame_id, Time.from_msg(msg.header.stamp)
            )
        except TransformException:
            try:  # reserva: última TF disponível (útil com bags / relógios desfasados)
                transformacao = self.tf_buffer.lookup_transform(
                    self.referencial, msg.header.frame_id, Time()
                )
            except TransformException as erro:
                if not self.avisou_tf:
                    self.get_logger().warn(f'A aguardar TF: {erro}')
                    self.avisou_tf = True
                return
        self.avisou_tf = False

        alcance = float(self.p('alcance'))
        z_cand = float(self.p('z_candidatos'))
        dz_acima = float(self.p('dz_acima'))
        dz_abaixo = float(self.p('dz_abaixo'))
        dz_solo = float(self.p('dz_solo_acima'))
        passo = float(self.p('passo_elevacao'))

        # --- Leitura (com o anel, se existir) ---------------------------
        tem_ring = any(f.name == 'ring' for f in msg.fields)
        campos = ['x', 'y', 'z'] + (['ring'] if tem_ring else [])
        dados = point_cloud2.read_points(msg, field_names=campos, skip_nans=False)

        pontos = np.column_stack([dados['x'], dados['y'], dados['z']]).astype(np.float64)
        ok = np.isfinite(pontos).all(axis=1)
        ok &= np.linalg.norm(np.nan_to_num(pontos), axis=1) > float(self.p('distancia_min'))
        pontos = pontos[ok]
        if len(pontos) == 0:
            return

        if tem_ring:
            anel = np.asarray(dados['ring'])[ok].astype(np.int32)
        else:
            if not self.avisou_ring:
                self.get_logger().warn("Nuvem sem campo 'ring': a estimar o anel pela elevacao.")
                self.avisou_ring = True
            elev = np.degrees(np.arctan2(pontos[:, 2], np.hypot(pontos[:, 0], pontos[:, 1])))
            anel = np.round(elev / passo).astype(np.int32)

        # --- Transformação para base_footprint --------------------------
        t = transformacao.transform.translation
        rotacao = self.matriz_rotacao(transformacao.transform.rotation)
        translacao = np.array([t.x, t.y, t.z])
        pontos = pontos @ rotacao.T + translacao

        # --- Remover o próprio veículo (tejadilho, instalação, carroçaria) -
        if self.p('excluir_veiculo'):
            no_veiculo = (
                (pontos[:, 0] > self.p('veiculo_x_min')) & (pontos[:, 0] < self.p('veiculo_x_max')) &
                (pontos[:, 1] > self.p('veiculo_y_min')) & (pontos[:, 1] < self.p('veiculo_y_max')) &
                (pontos[:, 2] > self.p('veiculo_z_min')) & (pontos[:, 2] < self.p('veiculo_z_max'))
            )
            pontos, anel = pontos[~no_veiculo], anel[~no_veiculo]
        if len(pontos) == 0:
            return

        # --- ROI --------------------------------------------------------
        if self.p('ativar_roi'):
            m = (
                (pontos[:, 0] > self.p('x_min')) & (pontos[:, 0] < self.p('x_max')) &
                (pontos[:, 1] > self.p('y_min')) & (pontos[:, 1] < self.p('y_max')) &
                (pontos[:, 2] > self.p('z_min')) & (pontos[:, 2] < self.p('z_max'))
            )
            pontos, anel = pontos[m], anel[m]
        if len(pontos) == 0:
            return

        # --- Segmentação ------------------------------------------------
        coef = self.ajustar_superficie(pontos, alcance, z_cand)
        if coef is None:
            coef = self.coef_anterior
        else:
            self.coef_anterior = coef

        n = len(pontos)
        m_estrada = np.zeros(n, dtype=bool)
        m_solo = np.zeros(n, dtype=bool)

        if coef is not None:
            dz = pontos[:, 2] - self._base(pontos[:, 0], pontos[:, 1], alcance) @ coef
            dentro = (np.abs(pontos[:, 0]) < alcance) & (np.abs(pontos[:, 1]) < alcance)

            cand_estrada = dentro & (dz > -dz_abaixo) & (dz < dz_acima)
            if self.p('continuidade_por_anel'):
                m_estrada = self.estrada_por_anel(pontos, anel, cand_estrada, translacao[:2])
            else:
                m_estrada = cand_estrada

            m_solo = (dentro & (dz > -dz_abaixo) & (dz < dz_solo)) | m_estrada

        # --- Publicação -------------------------------------------------
        cab = Header()
        cab.stamp = msg.header.stamp
        cab.frame_id = self.referencial

        def pub(publicador, mascara):
            publicador.publish(
                point_cloud2.create_cloud_xyz32(cab, pontos[mascara].astype(np.float32))
            )

        pub(self.pub_estrada, m_estrada)
        pub(self.pub_solo, m_solo)
        pub(self.pub_obst, ~m_solo)
        pub(self.pub_filtrada, np.ones(n, dtype=bool))

        self.contador += 1
        if self.contador % 20 == 0:
            self.get_logger().info(
                f'Nuvem {self.contador}: {int(m_estrada.sum())} estrada | '
                f'{int(m_solo.sum())} solo | {int((~m_solo).sum())} obstaculos'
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
