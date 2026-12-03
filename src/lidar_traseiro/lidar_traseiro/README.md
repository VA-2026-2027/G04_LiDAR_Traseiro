# Perceção simples — ROS2 Jazzy
Copiar os quatro ficheiros .py/.yaml para src/lidar_traseiro/lidar_traseiro/ (guardar os originais). Executar em três terminais, a partir da pasta do compose:

```bash
docker compose run --rm --no-deps velodyne_driver python3 /ws/src/lidar_traseiro/lidar_traseiro/segmentacao_solo_obst.py --ros-args --params-file /ws/src/lidar_traseiro/lidar_traseiro/params.yaml -p use_sim_time:=true
docker compose run --rm --no-deps velodyne_driver python3 /ws/src/lidar_traseiro/lidar_traseiro/classificacao_objetos.py --ros-args --params-file /ws/src/lidar_traseiro/lidar_traseiro/params.yaml -p use_sim_time:=true
docker compose run --rm --no-deps velodyne_driver python3 /ws/src/lidar_traseiro/lidar_traseiro/occupancy_grid.py --ros-args --params-file /ws/src/lidar_traseiro/lidar_traseiro/params.yaml -p use_sim_time:=true
```
Reproduzir o bag com --clock e garantir TF para base_footprint. Dependências: numpy, scipy, sensor_msgs_py, tf2_ros, nav_msgs, visualization_msgs. Se não usar relógio do bag, retirar use_sim_time.
RViz: Fixed Frame base_footprint; MarkerArray /percecao/classificacao_markers; Map /percecao/occupancy_grid (convencional ROS); Image /percecao/drivable_area_image (verde livre, vermelho bloqueado, cinzento desconhecido). /percecao/drivable_area_raw é uma OccupancyGrid com semântica personalizada -1/0/1, não usar em Nav2.

Classificador: IDs são índices por frame. Cinzento = desconhecido. Planaridade/rugosidade são calculadas e publicadas no JSON, mas os limiares iniciais são permissivos (0 e 1 m), para recolher dados antes de calibrar. Testar tolerancia_por_metro=0 e tolerancia=0.25 para comparar clustering fixo. Os limiares de peão são experimentais. Não há deskew nem tracking. Posição sensor assume base_link=base_footprint.
Segmentação: plano por defeito, opção quádrica preservada para comparação; sem reutilização indefinida de plano anterior. alcance 25 e dz_solo_acima 0.15. Grelha: sincronização exata, interpolação limitada, sombra angular BEV conservadora; não é ray casting 3D por anel. Solo não estrada é bloqueado por precaução. Não certifica espaço livre para condução. Testar com rosbag antes de usar.
