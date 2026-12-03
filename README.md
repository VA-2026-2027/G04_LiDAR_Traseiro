# Visualização e perceção LiDAR do ATLASCAR2

Este procedimento permite visualizar o modelo 3D do ATLASCAR2, reproduzir os dados LiDAR gravados num ficheiro MCAP, segmentar a estrada e o solo, detetar obstáculos e classificar peões e veículos, utilizando Docker, ROS 2 Jazzy e RViz2.

**Antes de começar**, entrar na pasta do projeto:

```bash
cd ~/VA_TP1_DOCKER
```

> **Importante:** executar cada comando num terminal diferente, a partir da pasta do projeto, e manter os terminais abertos durante a execução.

## 1. Carregar o modelo 3D do ATLASCAR2

**Terminal 1**

Processar o ficheiro Xacro e iniciar o `robot_state_publisher`, responsável pelo modelo do veículo e pelas transformações TF.

```bash
docker compose run --rm --no-deps velodyne_driver \
  bash -c '
    set -e

    {
      printf "/**:\n  ros__parameters:\n    use_sim_time: true\n    robot_description: |\n"

      xacro /ws/models/atlascar2_visual.urdf.xacro | sed "s/^/      /"

    } > /tmp/atlascar2_params.yaml

    exec ros2 run robot_state_publisher robot_state_publisher \
      --ros-args \
      --params-file /tmp/atlascar2_params.yaml
  '
```

## 2. Abrir o RViz2

**Terminal 2**

Iniciar o RViz2 com a configuração previamente guardada:

```bash
docker compose run --rm --no-deps rviz \
  rviz2 -d /ws/rviz/RVIZ_VELODYNE_VA.rviz \
  --ros-args -p use_sim_time:=true
```

## 3. Iniciar a segmentação da estrada, do solo e dos obstáculos

**Terminal 3**

```bash
docker compose run --rm --no-deps velodyne_driver \
  python3 /ws/src/lidar_traseiro/lidar_traseiro/segmentacao_solo_obst.py \
  --ros-args \
  --params-file /ws/src/lidar_traseiro/lidar_traseiro/params.yaml \
  -p use_sim_time:=true \
  -p continuidade_por_anel:=true
```

Este nó realiza o pré-processamento da nuvem de pontos, a remoção dos pontos do próprio veículo, a estimação da superfície da estrada e a separação do solo e dos obstáculos.

A continuidade por anel permanece ativa para melhorar a distinção entre a estrada e o passeio.

| Tópico | Descrição |
|---|---|
| `/percecao/nuvem_filtrada` | Nuvem após pré-processamento |
| `/percecao/estrada` | Pontos da estrada |
| `/percecao/solo` | Pontos do solo |
| `/percecao/obstaculos` | Pontos dos obstáculos |

## 4. Iniciar a classificação de peões e veículos

**Terminal 4**

```bash
docker compose run --rm --no-deps velodyne_driver \
  python3 /ws/src/lidar_traseiro/lidar_traseiro/classificacao_objetos.py \
  --ros-args \
  --params-file /ws/src/lidar_traseiro/lidar_traseiro/params.yaml \
  -p use_sim_time:=true
```

Este nó recebe os obstáculos, aplica Voxel Grid, realiza o agrupamento euclidiano e classifica os objetos com base nas suas dimensões geométricas.

| Tópico | Descrição |
|---|---|
| `/percecao/classificacao_markers` | Caixas delimitadoras e etiquetas |
| `/percecao/classificacao` | Informação dos objetos em formato JSON |

As caixas vermelhas representam peões e as caixas azuis representam veículos.

## 5. Reproduzir os dados LiDAR

**Terminal 5**

```bash
docker compose run --rm --no-deps velodyne_driver \
  ros2 bag play /data/g00_velodyne_20261119_110805_teste \
  --topics /velodyne_points \
  --clock \
  --loop \
  --rate 1.0
```

Alternativamente, utilizar a segunda gravação:

```bash
docker compose run --rm --no-deps velodyne_driver \
  ros2 bag play /data/g00_velodyne_20261119_113314_teste \
  --topics /velodyne_points \
  --clock \
  --loop \
  --rate 1.0
```

| Opção | Função |
|---|---|
| `--topics /velodyne_points` | Reproduz apenas a nuvem de pontos Velodyne |
| `--clock` | Publica o tempo simulado |
| `--loop` | Reinicia automaticamente a reprodução |
| `--rate 1.0` | Velocidade original |
| `--rate 0.5` | Metade da velocidade original |

## 6. Verificar a visualização no RViz2

| Elemento | Configuração |
|---|---|
| Fixed Frame | `base_footprint` |
| RobotModel | `/robot_description` |
| Grid | `base_footprint` |
| TF | Ativo |
| Frame Rate | 15 FPS |

### Displays disponíveis

| Tipo | Tópico | Cor sugerida |
|---|---|---|
| PointCloud2 | `/velodyne_points` | Branco |
| PointCloud2 | `/percecao/nuvem_filtrada` | Cinzento |
| PointCloud2 | `/percecao/estrada` | Verde |
| PointCloud2 | `/percecao/solo` | Castanho |
| PointCloud2 | `/percecao/obstaculos` | Vermelho |
| MarkerArray | `/percecao/classificacao_markers` | Automática |

Para melhorar o desempenho, manter ativos apenas os displays necessários.

**Atenção:** não iniciar o serviço `velodyne_tf`, uma vez que o `robot_state_publisher` já publica a transformação entre o veículo e o Velodyne.

## 7. Verificar o desempenho

Num terminal do computador anfitrião:

```bash
docker stats
```

O nó de classificação apresenta automaticamente estatísticas de processamento a cada 100 frames.

Considerando a frequência aproximada de 20 Hz da gravação, pretende-se manter o tempo de processamento de cada nó abaixo dos 50 ms por frame.

## 8. Arquitetura do sistema

```text
              Gravação MCAP
                    │
                    ▼
            /velodyne_points
                    │
                    ▼
        segmentacao_solo_obst.py
                    │
         ┌──────────┼──────────┐
         ▼          ▼          ▼
      Estrada      Solo    Obstáculos
                               │
                               ▼
                  classificacao_objetos.py
                               │
                        ┌──────┴──────┐
                        ▼             ▼
                      Peões        Veículos
                        │             │
                        └──────┬──────┘
                               ▼
                             RViz2
```

A classificação é realizada frame a frame, sem recurso a odometria ou seguimento temporal de objetos. A deteção depende das dimensões observadas pelo LiDAR, podendo ocorrer falsos positivos ou falhas de classificação.

## 9. Terminar a execução

Para terminar a execução, utilizar `Ctrl + C` nos respetivos terminais.

Caso existam containers residuais:

```bash
docker compose down --remove-orphans
```

## 10. Execução rápida (um só comando)

Alternativa aos passos 1 a 5: arranca o modelo, o RViz2, a segmentação, a classificação e a reprodução da gravação com um único comando.

Requisitos: Docker, Docker Compose e ambiente gráfico X11 (`xhost`). As gravações têm de estar na pasta `data/` do projeto. Na primeira vez, construir a imagem:

```bash
cd ~/VA_TP1_DOCKER
docker compose --profile velodyne build
```

Correr com a gravação por defeito:

```bash
bash correr.sh
```

Correr com outra gravação (caminho dentro do container, em `/data`):

```bash
bash correr.sh /data/g00_velodyne_20261119_113314_teste
```

Os parâmetros dos nós estão em `src/lidar_traseiro/lidar_traseiro/params.yaml` e em `src/lidar_traseiro/launch/percecao.launch.py`.

`Ctrl + C` termina tudo e remove os containers.
