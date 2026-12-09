# Visualização e perceção LiDAR do ATLASCAR2

**Veículos Autónomos 2026/2027 · Grupo 04**

Alexandra Alves (112998) · Nuno Loureiro (130645)

## Introdução

Este projeto tem como objetivo a perceção do ambiente na região traseira do ATLASCAR2, utilizando o sensor LiDAR Velodyne Puck VLP-16.

O processamento é realizado offline, a partir de gravações no formato MCAP, utilizando Docker, ROS 2 Jazzy e Python. Os resultados são visualizados no RViz2.

## Objetivos

- Segmentação da estrada e do solo.
- Deteção e agrupamento de obstáculos.
- Classificação de peões e veículos.
- Estimação da posição, dimensões e distância dos objetos.
- Visualização dos resultados no RViz2.

## Demonstração

[![Vídeo de demonstração](https://img.youtube.com/vi/02sa6vlGnVQ/0.jpg)](https://youtu.be/02sa6vlGnVQ)

## Instruções de execução

### 1. Requisitos

- Docker e Docker Compose.
- Ambiente gráfico X11 (`xhost`).
- Gravações MCAP na pasta `data/` do projeto.

### 2. Instalação

Clonar o repositório e construir a imagem Docker:

```bash
git clone https://github.com/x4n4/G04_LiDAR_Traseiro.git
cd G04_LiDAR_Traseiro
docker compose --profile velodyne build
```

### 3. Execução

Executar o sistema com a gravação por defeito:

```bash
bash run.sh
```

Para utilizar outra gravação:

```bash
bash run.sh /data/g00_velodyne_20261119_113314_teste
```

O script inicia automaticamente:

- Modelo 3D do ATLASCAR2 e transformações TF.
- Segmentação da estrada, do solo e dos obstáculos.
- Agrupamento e classificação de peões e veículos.
- Visualização no RViz2.
- Reprodução dos dados LiDAR.

### 4. Terminar a execução

Utilizar `Ctrl + C` para terminar a execução.

Caso existam containers residuais:

```bash
docker compose down --remove-orphans
```

## Arquitetura do sistema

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

O nó de segmentação realiza o pré-processamento da nuvem de pontos, a estimação da superfície da estrada e a separação do solo e dos obstáculos.

O nó de classificação utiliza Voxel Grid, agrupamento euclidiano e PCA para identificar e caracterizar os objetos detetados.

## Tópicos ROS 2

| Tópico | Descrição |
|---|---|
| `/velodyne_points` | Nuvem de pontos original |
| `/percecao/nuvem_filtrada` | Nuvem após pré-processamento |
| `/percecao/estrada` | Pontos da estrada |
| `/percecao/solo` | Pontos do solo |
| `/percecao/obstaculos` | Pontos dos obstáculos |
| `/percecao/classificacao_markers` | Caixas envolventes e etiquetas |
| `/percecao/classificacao` | Informação dos objetos em JSON |

## Configuração

Os parâmetros de processamento podem ser alterados nos seguintes ficheiros:

- `src/lidar_traseiro/lidar_traseiro/params.yaml`
- `src/lidar_traseiro/launch/percecao.launch.py`

Para monitorizar a utilização dos recursos computacionais:

```bash
docker stats
```

## Limitações

A classificação é realizada frame a frame, com base nas características geométricas dos objetos, sem seguimento temporal.

A reduzida densidade de pontos, a distância ao sensor e as oclusões podem originar falsas deteções ou falhas de classificação.

## Trabalho futuro

- Seguimento temporal de objetos.
- Estimação da velocidade relativa.
- Alertas de proximidade e risco de colisão.
- Planeamento de manobras de estacionamento.
- Confirmação visual das deteções através de uma câmara.

## Documentação

- [Relatório do projeto](docs/VA_Percecao_traseira.pdf)
- [Apresentação do projeto](docs/Apresentacao_VA_Percecao_Traseira.pdf)

