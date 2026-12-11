# Workshop ROS 2 Jazzy — código do grupo

**Disciplina:** LP — Linguagens de Programação · **Professor:** Claudio Miceli · **Data:** 11/12/2026
**Integrantes:** João Victor, Arthur dos Santos, Luiz Arthur e Felipe Bortolin

Este repositório é um fork de [gustavorvillela/ros_workshop](https://github.com/gustavorvillela/ros_workshop).
O grupo seguiu a trilha em **C++**. O relatório completo está em PDF, entregue à parte.

## O que o grupo fez em cada aula

| Aula | Arquivos | O que faz |
| --- | --- | --- |
| 1.2 | `workshop/cpp_pubsub/` | talker e listener em C++ |
| 1.4 | `workshop/ttbot/src/obstacle_avoider.cpp` | TurtleBot3 desvia de obstáculos com o lidar |
| 2.1 a 2.3 | `workshop/robo_gazebo/worlds/building_robot.sdf` | carrinho em SDF com DiffDrive e lidar |
| 2.4 e 4.3 | `workshop/robo_description/urdf/robo.urdf.xacro` | robô em xacro, com lidar, IMU e câmera |
| 2.5 | `workshop/robo_gazebo/launch/sim.launch.py`, `config/bridge.yaml` | cria o robô na sala e liga o Gazebo ao ROS 2 |
| 3.1 | `maps/tb3_world.*` | mapa do TurtleBot3 feito com o Cartographer |
| 3.2 | `workshop/robo_cartographer/config/robo_2d.lua` | Cartographer configurado para o nosso robô |
| 3.3 | `workshop/robo_lp/src/route_mapper.cpp`, `maps/sala.*` | percurso autônomo pela sala e mapa gerado |
| 4.2 | `workshop/robo_gazebo/worlds/sala.sdf` | quatro cilindros coloridos na sala |
| 4.4 | `workshop/robo_lp/src/color_masks.cpp` | uma máscara por cor (HSV) |
| 5.1 a 5.3 | `workshop/robo_lp/src/cylinder_detector.cpp` | detecção dos cilindros, caixa, centroide e ângulo |
| 5.4 | `workshop/robo_lp/launch/aula5.launch.py` | sobe tudo junto |

## Como rodar

Dentro do contêiner do workshop (veja o README principal para a instalação):

```bash
cd ~/workshop_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch robo_lp aula5.launch.py
```

O robô percorre a sala em volta da caixa central, e a janela do `rqt_image_view` mostra
a câmera com cada cilindro marcado (cor e ângulo).

Outros testes:

```bash
# Aula 1: TurtleBot3 desviando de obstáculos
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
ros2 run ttbot obstacle_avoider --ros-args -p use_sim_time:=true

# Aula 3: mapeamento da sala com o percurso autônomo
ros2 launch robo_gazebo sim.launch.py
ros2 launch robo_cartographer cartographer.launch.py
ros2 run robo_lp route_mapper --ros-args -p use_sim_time:=true
```
