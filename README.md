# Инструкция для Clover 2 Dev

## Запуск штатного симулятора

В Clover 2 используется ROS 2 Jazzy и сборка через colcon. В терминале Dev Container:

1. Перейдите в корень workspace:

   cd ~/clover2-dev

2. Подключите ROS 2:

   source /opt/ros/jazzy/setup.bash

3. Если workspace ещё не собран или вы меняли пакеты, соберите его:

   colcon build --symlink-install

4. Подключите собранные пакеты:

   source ./install/setup.bash

5. Запустите симулятор:

   ros2 launch clover2_sim gz_simple.launch.py

Это запускает штатную сцену Clover 2.

## Важно про проект ЛЭП из этого архива

Архив сейчас содержит ROS 1 пакет для catkin и Gazebo Classic: он использует rospy, ROS 1 интерфейсы Clover, clover_simulation и плагин gazebo_ros_camera. Поэтому пакет нельзя просто положить в ~/clover2-dev/src и собрать через colcon. Команды ROS 1 (catkin_make, roslaunch, rosrun) в Clover 2 не подходят.

Для запуска ЛЭП в Clover 2 пакет нужно перенести на ROS 2: заменить catkin на ament, rospy на rclpy, интерфейсы полёта на Clover 2 ROS 2 API, а модели и камеры подключить к Gazebo Sim. После этого пакет можно будет добавить в ~/clover2-dev/src, собрать через colcon, подключить через install/setup.bash и запускать ROS 2 launch-файлом.

До такого переноса команды generate_world.py и generate_stl_world.py создают файлы сцены, но они не подключены к штатному запуску clover2_sim. mission_node.py и web_bridge.py также не запустятся в окружении Clover 2.

## STL-модели

В архив включены предоставленные модели опоры, таблички и изолятора. Изолятор хранится сжатым; setup_models.sh распаковывает его и задаёт GAZEBO_MODEL_PATH для Gazebo Classic. В Clover 2 используется Gazebo Sim, поэтому этот скрипт путей к моделям для Clover 2 не настраивает.

## Источники

- [Установка Clover 2 Dev Container](https://clover2.klever-doc.tech/en/Simulator/Installation/DevContainer.html)
- [Запуск симулятора Clover 2](https://clover2.klever-doc.tech/en/Simulator/Usage.html)
