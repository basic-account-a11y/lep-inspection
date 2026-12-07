# Обследование ЛЭП для Clover 2 (ROS 2 Jazzy)

Пакет переведён с ROS 1 на ROS 2: используется ament_python, rclpy и библиотека clover2. Физические модели STL подключаются как Gazebo Sim resources. API полёта и камеры соответствует Clover 2 Dev.

## Установка в Clover 2 Dev

Откройте терминал внутри Clover 2 Dev Container или VMware VM. Поместите каталог lep-inspection в ~/clover2-dev/src/lep_inspection. Из корня workspace:

    source /opt/ros/jazzy/setup.bash
    colcon build --symlink-install
    source install/setup.bash

В отдельном терминале подготовьте ресурсы моделей из корня пакета:

    cd ~/clover2-dev/src/lep_inspection
    source setup_models.sh

Оставьте этот терминал открытым, чтобы GZ_SIM_RESOURCE_PATH сохранился. Скрипт распакует сетку изолятора.

## Карта и сцена

Сгенерируйте вариацию:

    cd ~/clover2-dev/src/lep_inspection
    python3 scripts/generate_world.py --out /tmp/lep_scene --seed 42
    python3 scripts/generate_stl_world.py /tmp/lep_scene/ground_truth.json /tmp/lep_scene/line_models.world

Генератор создаёт aruco_map.yaml для Clover 2 и map txt для совместимости/просмотра. Назначьте aruco_map.yaml как map_path через clover2-settings. Используйте map как frame_id.

Для визуализации ЛЭП добавьте модели из line_models.world в world SDF, который использует clover2_sim. Сначала узнайте аргументы штатного launch-файла:

    ros2 launch clover2_sim gz_simple.launch.py --show-args

Если launch поддерживает аргумент world, объедините SDF мира с line_models.world через scripts/merge_world.py и передайте полученный файл этому аргументу. Штатный launch запускается командой:

    ros2 launch clover2_sim gz_simple.launch.py

В Clover 2 включите main_camera для нижней навигации и front_camera для осмотра через clover2-settings. ROS-топики и TF штатно создаются Clover 2 camera nodes; ROS 1 xacro и gazebo_ros_camera в этом пакете удалены.

## Запуск приложения

Из корня workspace после source install/setup.bash запустите обе ноды:

    ros2 launch lep_inspection inspection.launch.py

Панель: http://127.0.0.1:8080. Команды миссии доступны как ROS 2 Trigger services /mission/start, /mission/stop, /mission/kill. Результаты публикуются в /insulators (std_msgs/msg/String, JSON).

## Текущее состояние

Пакет переведён на ROS 2, включая поисковую миссию, PnP/TF оценку центра опоры, HSV классификацию изоляторов, управляющие сервисы и web bridge. Точность детектора и полёта нужно подтвердить в Clover 2. Файл world нужно объединить с миром, который использует clover2_sim; путь и имя аргумента зависят от установленной сборки. Видео миссии и публикация GitHub/GitLab с контактом остаются обязательными для отправки.

## Источники

- [Clover 2 Dev Container](https://clover2.klever-doc.tech/en/Simulator/Installation/DevContainer.html)
- [Использование симулятора Clover 2](https://clover2.klever-doc.tech/en/Simulator/Usage.html)
- [API автономного полёта](https://clover2.klever-doc.tech/en/Programming/AutonomousFlight/Flight.html)
- [Камеры Clover 2](https://clover2.klever-doc.tech/en/Programming/AutonomousFlight/Camera.html)
- [Карта ArUco Clover 2](https://clover2.klever-doc.tech/en/Setup/RPi/ArucoMap.html)
