#!/usr/bin/env python3
"""Deteção geométrica de peões e veículos com VLP-16 (ROS 2 Jazzy).

Entrada: /percecao/obstaculos, em base_footprint.
Saídas: /percecao/classificacao_markers e /percecao/classificacao (JSON).
As dimensões são as observadas, não as dimensões físicas completas.
"""
import json
from time import perf_counter

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rcl_interfaces.msg import SetParametersResult
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray


PARAMETROS = {
    # Área de agrupamento com margem em torno da ROI de deteção.
    'area_x_min': -20.0, 'area_x_max': 5.0,
    'area_y_min': -10.0, 'area_y_max': 10.0,
    'roi_x_min': -18.0, 'roi_x_max': 0.5,
    'roi_y_min': -6.0, 'roi_y_max': 6.0,
    'roi_z_min': -0.2, 'roi_z_max': 3.0,
    'voxel': 0.05, 'tolerancia': 0.25, 'escala_z': 0.5,
    'min_pontos': 8,  # depois do voxel
    # Dimensões observadas: major >= minor; h = z_max - z_min.
    'peao_major_min': 0.15, 'peao_major_max': 0.75,
    'peao_minor_max': 0.65,
    'peao_h_min': 0.55, 'peao_h_max': 1.95, 'peao_z_max_min': 1.15,
    'veic_major_min': 1.35, 'veic_major_max': 5.70,
    'veic_minor_max': 2.20,
    'veic_h_min': 0.55, 'veic_h_max': 2.70, 'veic_z_max_min': 0.90,
    'diagnostico_cada': 100,  # 0 desativa
}

COR = {'peao': (1.0, 0.1, 0.1), 'veiculo': (0.1, 0.4, 1.0)}


def validar(p):
    if not all(np.isfinite(v) for v in p.values()):
        return 'Todos os parametros devem ser finitos.'
    for eixo in ('x', 'y'):
        if not (p[f'area_{eixo}_min'] <= p[f'roi_{eixo}_min'] <
                p[f'roi_{eixo}_max'] <= p[f'area_{eixo}_max']):
            return f'ROI {eixo} invalida ou fora da area de agrupamento.'
    if p['roi_z_min'] >= p['roi_z_max']:
        return 'Limites Z invalidos.'
    if p['voxel'] != 0 and p['voxel'] < 0.001:
        return 'voxel deve ser 0 (desativado) ou >= 0.001 m.'
    if p['tolerancia'] <= 0 or p['escala_z'] <= 0 or p['min_pontos'] < 3:
        return 'tolerancia e escala_z devem ser positivas; min_pontos >= 3.'
    for prefixo in ('peao', 'veic'):
        for dim in ('major', 'h'):
            if not 0 < p[f'{prefixo}_{dim}_min'] <= p[f'{prefixo}_{dim}_max']:
                return f'Limites invalidos: {prefixo}_{dim}.'
        if not 0 < p[f'{prefixo}_minor_max'] <= p[f'{prefixo}_major_max']:
            return f'Limite minor invalido: {prefixo}.'
        if not p['roi_z_min'] <= p[f'{prefixo}_z_max_min'] <= p['roi_z_max']:
            return f'Altura do topo fora da ROI: {prefixo}.'
    if p['peao_major_max'] >= p['veic_major_min']:
        return 'Os intervalos major de peao e veiculo nao devem sobrepor-se.'
    if p['diagnostico_cada'] < 0:
        return 'diagnostico_cada deve ser >= 0.'
    return ''


def nuvem_para_numpy(msg):
    dados = point_cloud2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=False)
    if dados.dtype.names:
        return np.column_stack([dados[k].reshape(-1) for k in ('x', 'y', 'z')]).astype(np.float32, copy=False)
    return np.asarray(dados, dtype=np.float32).reshape(-1, 3)


def voxel_downsample(pts, voxel):
    if voxel == 0 or len(pts) == 0:
        return pts
    # Codificação 1D sem colisões na grelha delimitada pelos pontos.
    chaves = np.floor(pts / voxel).astype(np.int64)
    chaves -= chaves.min(axis=0)
    nx, ny, nz = (int(v) + 1 for v in chaves.max(axis=0))
    if nx * ny * nz <= np.iinfo(np.int64).max:
        cod = (chaves[:, 0] * ny + chaves[:, 1]) * nz + chaves[:, 2]
        _, idx = np.unique(cod, return_index=True)
    else:
        _, idx = np.unique(chaves, axis=0, return_index=True)
    return pts[idx]


def agrupamento_euclidiano(pts, tol):
    pares = cKDTree(pts).query_pairs(r=tol, output_type='ndarray')
    if len(pares) == 0:
        return np.arange(len(pts))
    g = coo_matrix((np.ones(len(pares), dtype=bool), (pares[:, 0], pares[:, 1])),
                   shape=(len(pts), len(pts))).tocsr()
    return connected_components(g, directed=False, return_labels=True)[1]


def classificar_grupo(c, cen, p):
    z_min, z_max = float(c[:, 2].min()), float(c[:, 2].max())
    h = z_max - z_min
    # Rejeitar pela altura antes de calcular a caixa orientada.
    candidatos = [prefixo for prefixo in ('peao', 'veic')
                  if p[f'{prefixo}_h_min'] <= h <= p[f'{prefixo}_h_max']
                  and z_max >= p[f'{prefixo}_z_max_min']]
    if not candidatos:
        return None

    # PCA em XY: a matriz 2x2 não precisa de normalização para obter os eixos.
    xy = c[:, :2].astype(np.float64) - cen[:2]
    _, eixos = np.linalg.eigh(xy.T @ xy)
    u = eixos[:, 1]
    R = np.array([[u[0], -u[1]], [u[1], u[0]]])
    loc = xy @ R
    lo, hi = loc.min(axis=0), loc.max(axis=0)
    dx, dy = map(float, hi - lo)
    major, minor = max(dx, dy), min(dx, dy)

    for prefixo in candidatos:
        if (p[f'{prefixo}_major_min'] <= major <= p[f'{prefixo}_major_max']
                and minor <= p[f'{prefixo}_minor_max']):
            classe = 'peao' if prefixo == 'peao' else 'veiculo'
            centro_xy = cen[:2] + R @ ((lo + hi) / 2)
            return {
                'classe': classe, 'centroide': cen,
                'centro_caixa': np.array([*centro_xy, (z_min + z_max) / 2]),
                'yaw': float(np.arctan2(u[1], u[0])),
                'dimensoes': (dx, dy, h),
                'distancia_min': float(np.sqrt(np.min(np.sum(c[:, :2] ** 2, axis=1)))),
                'n_pontos': len(c),
            }
    return None


def detetar(pts, p):
    # Uma única filtragem antes do voxel e do agrupamento.
    m = (np.isfinite(pts).all(axis=1)
         & (pts[:, 0] >= p['area_x_min']) & (pts[:, 0] <= p['area_x_max'])
         & (pts[:, 1] >= p['area_y_min']) & (pts[:, 1] <= p['area_y_max'])
         & (pts[:, 2] >= p['roi_z_min']) & (pts[:, 2] <= p['roi_z_max']))
    pts = voxel_downsample(pts[m], p['voxel'])
    if len(pts) < p['min_pontos']:
        return []
    escala = np.array([1.0, 1.0, p['escala_z']], dtype=np.float32)
    rot = agrupamento_euclidiano(pts * escala, p['tolerancia'])
    # Excluir grupos pequenos antes de os extrair.
    idx = np.flatnonzero(np.bincount(rot)[rot] >= p['min_pontos'])
    if len(idx) == 0:
        return []
    ordem = idx[np.argsort(rot[idx], kind='stable')]
    cortes = np.flatnonzero(np.diff(rot[ordem])) + 1
    dets = []
    for idx in np.split(ordem, cortes):
        c = pts[idx]
        cen = c.mean(axis=0, dtype=np.float64)
        if (p['roi_x_min'] <= cen[0] <= p['roi_x_max']
                and p['roi_y_min'] <= cen[1] <= p['roi_y_max']):
            f = classificar_grupo(c, cen, p)
            if f is not None:
                dets.append(f)
    return dets


def marcadores(header, dets):
    apagar = Marker()
    apagar.header = header
    apagar.action = Marker.DELETEALL
    marcas = [apagar]
    for i, f in enumerate(dets):
        cx, cy, cz = map(float, f['centro_caixa'])
        cor = COR[f['classe']]
        caixa = Marker()
        caixa.header = header
        caixa.ns, caixa.id, caixa.type, caixa.action = 'caixa', i, Marker.CUBE, Marker.ADD
        caixa.pose.position.x, caixa.pose.position.y, caixa.pose.position.z = cx, cy, cz
        caixa.pose.orientation.z = float(np.sin(f['yaw'] / 2))
        caixa.pose.orientation.w = float(np.cos(f['yaw'] / 2))
        caixa.scale.x, caixa.scale.y, caixa.scale.z = (max(v, 0.05) for v in f['dimensoes'])
        caixa.color.r, caixa.color.g, caixa.color.b, caixa.color.a = (*cor, 0.4)
        caixa.lifetime.nanosec = 500000000
        marcas.append(caixa)
        texto = Marker()
        texto.header = header
        texto.ns, texto.id, texto.type, texto.action = 'texto', i, Marker.TEXT_VIEW_FACING, Marker.ADD
        texto.pose.position.x, texto.pose.position.y = cx, cy
        texto.pose.position.z = cz + f['dimensoes'][2] / 2 + 0.25
        texto.pose.orientation.w = 1.0
        texto.scale.z = 0.28
        texto.color.r, texto.color.g, texto.color.b, texto.color.a = (*cor, 1.0)
        texto.lifetime.nanosec = 500000000
        texto.text = f"{f['classe']} {f['distancia_min']:.1f}m"
        marcas.append(texto)
    return MarkerArray(markers=marcas)


def objeto_json(f, i):
    return {'id': i, 'classe': f['classe'],
            'centroide': f['centroide'].tolist(),
            'centro_caixa': f['centro_caixa'].tolist(),
            'yaw': f['yaw'], 'dimensoes': f['dimensoes'],
            'distancia_min': f['distancia_min'], 'n_pontos': f['n_pontos']}


class ClassificacaoObjetos(Node):
    def __init__(self):
        super().__init__('classificacao_objetos')
        for nome, valor in PARAMETROS.items():
            self.declare_parameter(nome, valor)
        self.nomes = list(PARAMETROS)
        erro = validar(self.parametros())
        if erro:
            raise ValueError(erro)
        self.add_on_set_parameters_callback(self.validar_alteracoes)
        self.tempos = []
        self.contador = 0
        self.last_stamp = None
        self.gaps = 0
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)
        self.pub_markers = self.create_publisher(MarkerArray, '/percecao/classificacao_markers', 1)
        self.pub_info = self.create_publisher(String, '/percecao/classificacao', 1)
        self.sub = self.create_subscription(PointCloud2, '/percecao/obstaculos', self.cb, qos)
        self.get_logger().info('Classificacao por dimensoes iniciada.')

    def parametros(self):
        return {par.name: par.value for par in self.get_parameters(self.nomes)}

    def validar_alteracoes(self, alteracoes):
        p = self.parametros()
        p.update({par.name: par.value for par in alteracoes if par.name in p})
        erro = validar(p)
        return SetParametersResult(successful=not bool(erro), reason=erro)

    def cb(self, msg):
        t0 = perf_counter()
        if msg.header.frame_id != 'base_footprint':
            self.get_logger().warn('Esperado base_footprint; nuvem ignorada.', throttle_duration_sec=5.0)
            return
        p = self.parametros()
        try:
            pts = nuvem_para_numpy(msg)
        except (ValueError, AssertionError, TypeError, KeyError) as exc:
            self.get_logger().warn(f'Nuvem invalida: {exc}', throttle_duration_sec=5.0)
            return
        dets = detetar(pts, p)
        if self.pub_markers.get_subscription_count():
            self.pub_markers.publish(marcadores(msg.header, dets))
        if self.pub_info.get_subscription_count():
            stamp = msg.header.stamp
            info = String()
            info.data = json.dumps({'frame': msg.header.frame_id,
                                    'stamp': {'sec': stamp.sec, 'nanosec': stamp.nanosec},
                                    'objetos': [objeto_json(f, i) for i, f in enumerate(dets)]},
                                   allow_nan=False, separators=(',', ':'))
            self.pub_info.publish(info)
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if self.last_stamp is not None and stamp - self.last_stamp > 60_000_000:
            self.gaps += 1
        self.last_stamp = stamp
        self.contador += 1
        if p['diagnostico_cada']:
            self.tempos.append((perf_counter() - t0) * 1000)
            if len(self.tempos) >= p['diagnostico_cada']:
                med, p95 = np.percentile(self.tempos, [50, 95])
                n_peoes = sum(f['classe'] == 'peao' for f in dets)
                self.get_logger().info(
                    f'Frames={self.contador} | callback p50={med:.2f}ms p95={p95:.2f}ms '
                    f'max={max(self.tempos):.2f}ms | intervalos>60ms={self.gaps} '
                    f'| ultimo frame: {n_peoes} peoes, {len(dets)-n_peoes} veiculos')
                self.tempos.clear()
        else:
            self.tempos.clear()


def main():
    rclpy.init()
    no = None
    try:
        no = ClassificacaoObjetos()
        rclpy.spin(no)
    except KeyboardInterrupt:
        pass
    finally:
        if no is not None:
            no.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()