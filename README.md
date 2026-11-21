
# Visualização do ATLASCAR2 e dos dados Velodyne

Este procedimento permite visualizar o modelo 3D do ATLASCAR2 e reproduzir os dados LiDAR gravados num ficheiro MCAP, utilizando Docker, ROS 2 Jazzy e RViz2.

**Antes de começar**, abrir um terminal e entrar na pasta do projeto:

```bash
cd ~/VA_TP1_DOCKER
```

> **Importante:** executar cada comando num terminal diferente e manter os terminais abertos enquanto a visualização estiver em funcionamento.

## 1. Carregar o modelo 3D do ATLASCAR2

**Terminal 1**

Este comando processa o ficheiro Xacro e inicia o `robot_state_publisher`, responsável por disponibilizar o modelo do veículo e as suas transformações TF.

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

**Resultado esperado:** o modelo do ATLASCAR2 e os referenciais definidos no Xacro ficam disponíveis no ROS 2.

## 2. Abrir o RViz2

**Terminal 2**

Iniciar o RViz2 com a configuração previamente guardada:

```bash
docker compose run --rm --no-deps rviz \
  rviz2 -d /ws/RVIZ_VELODYNE_VA.rviz
```

O RViz deverá apresentar o modelo 3D do ATLASCAR2 e os elementos configurados, como a grelha, os eixos e os referenciais TF.

A nuvem de pontos só aparecerá depois de iniciares a reprodução da gravação.

## 3. Reproduzir os dados LiDAR

**Terminal 3**

Reproduzir a gravação MCAP:

```bash
docker compose run --rm --no-deps velodyne_driver \
  ros2 bag play /data/g00_velodyne_20261119_110805_teste \
  --topics /velodyne_points \
  --clock \
  --loop \
  --rate 0.5
```

### Significado das opções

| Opção | Função |
|---|---|
| `--topics /velodyne_points` | Reproduz apenas a nuvem de pontos Velodyne |
| `--clock` | Publica o tempo simulado da gravação |
| `--loop` | Reinicia a reprodução quando chega ao fim |
| `--rate 0.5` | Reproduz os dados a metade da velocidade original |

## 4. Verificar a visualização

No RViz2, confirmar:

| Elemento | Configuração |
|---|---|
| Fixed Frame | `base_link` |
| RobotModel | `/robot_description` |
| PointCloud2 | `/velodyne_points` |
| Grid | `base_footprint` |
| TF | Ativo |

O resultado esperado é visualizar o ATLASCAR2 juntamente com os pontos LiDAR, transformados para o referencial do veículo.

**Atenção:** o `robot_state_publisher` já publica a transformação `base_link → velodyne`. Não iniciar simultaneamente outro publicador da mesma transformação, como o serviço `velodyne_tf`.

## 5. Terminar a execução

Para parar a reprodução, o RViz2 ou o `robot_state_publisher`, utilizar:

```text
Ctrl + C
```

no respetivo terminal.
