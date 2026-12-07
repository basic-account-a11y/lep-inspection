# Обследование ЛЭП: Clover ROS 1 / Gazebo Classic

Пакет подключает предоставленные STL-модели. Модели сохранены в миллиметровых единицах; SDF задаёт масштаб 0.001. STL изолятора сжат gzip, чтобы он помещался в репозиторий; перед запуском Gazebo его нужно распаковать.

## Подготовка мира

1. Склонируйте репозиторий в ~/catkin_ws/src/lep-inspection.
2. Соберите workspace: cd ~/catkin_ws && catkin_make; source devel/setup.bash.
3. Перейдите в каталог проекта и выполните source setup_models.sh. Скрипт распакует изолятор и добавит модели в GAZEBO_MODEL_PATH.
4. Создайте новую сцену: python3 scripts/generate_world.py --out /tmp/lep_scene --seed 42.
5. Создайте SDF с предоставленными STL: python3 scripts/generate_stl_world.py /tmp/lep_scene/ground_truth.json /tmp/lep_scene/line_models.world.
6. Создайте мир маркеров Clover:

   rosrun clover_simulation aruco_gen --single-model --source-world=$(rospack find clover_simulation)/resources/worlds/clover.world /tmp/lep_scene/aruco_map.txt > /tmp/lep_scene/aruco.world

7. Объедините объекты: python3 scripts/merge_world.py /tmp/lep_scene/aruco.world /tmp/lep_scene/line_models.world /tmp/lep_scene/lep.world.
8. Выберите lep.world в clover_simulation/launch/simulator.launch и запустите Gazebo.

Скрипт создаёт карту 13x13 (169 маркеров) и случайную ЛЭП из трёх опор, 12 изоляторов и восьми проводов. Карта навигации и Gazebo строятся из одного файла. Параметр --seed воспроизводит сцену. ground_truth.json предназначен для ручной проверки и не должен читаться распознавателем.

## Модели

Используются предоставленные STL-модели. Смещение сетки изолятора по вертикали учтено в генераторе; синяя лицевая поверхность таблички добавлена в SDF отдельным слоем.

## Вторая камера

Скопируйте urdf/inspection_camera.urdf.xacro в пакет описания Clover и подключите макрос внутри clover4.xacro вызовом xacro:inspection_camera. Нижнюю камеру оставьте включённой. Фронтальная камера публикует /inspection_camera/image_raw и /inspection_camera/camera_info. Перед полётом проверьте TF и изображение в RViz и rqt_image_view.

## ROS-нода и панель

После запуска Gazebo и Clover запустите в отдельных терминалах:

1. python3 scripts/mission_node.py
2. python3 scripts/web_bridge.py
3. Откройте http://127.0.0.1:8080

Нода строит поисковый маршрут по карте, определяет синюю табличку по изображению, оценивает положение её центра через PnP и TF, классифицирует цвет в окнах ожидаемых позиций изоляторов и публикует снимок состояния в /insulators как std_msgs/String с JSON. Стоп запрашивает возврат и посадку, Kill switch вызывает дизарм. Эталонный JSON не читается. Камера нужна с калиброванным camera_info и корректным TF aruco_map -> inspection_camera_optical.

## Статус сдаваемого проекта

Видео миссии и фактический запуск в Clover VM ещё не выполнены. Алгоритм распознавания использует геометрические размеры и HSV-пороги; его точность по 12 изоляторам и допуску 0.2 м нужно подтвердить прогоном на симуляторе.

Документация интерфейсов: [симулятор](https://klever-doc.tech/ROS1/en/simulation_usage.html), [карта ArUco](https://klever-doc.tech/ROS1/en/aruco_map.html), [камеры/TF](https://clover.klever-doc.tech/en/camera_setup.html), [ROS-сервисы](https://klever-doc.tech/ROS1/en/programming.html).
