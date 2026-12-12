# XGO Lite 3 в Gazebo

Модель управляется через `gz_ros2_control`. Контроллер принимает 15 целевых положений
в `/xgo_lite3/forward_position_controller/commands` (`std_msgs/msg/Float64MultiArray`).
Порядок чисел задан в `config/controllers.yaml`: рука, захват, передняя правая,
передняя левая, задняя правая и задняя левая ноги. `R_claw_joint` повторяет
движение `L_claw_joint` в противоположном направлении и команды не принимает.
Для вращательных суставов положения задаются в радианах, для захвата — в метрах.

С хоста, из каталога `dog/.host/docker`:

```bash
docker compose build simdog
docker compose run --rm --name xgo-lite3-dev simdog bash
```

После сборки файл `/opt/ros/rolling/lib/libgz_ros2_control-system.so` должен
существовать в образе. При ошибке загрузки плагина проверьте его и путь поиска:

```bash
ls -l /opt/ros/rolling/lib/libgz_ros2_control-system.so
printf '%s\n' "$GZ_SIM_SYSTEM_PLUGIN_PATH"
```

В открывшемся контейнере запустите всю динамическую сцену одной командой:

```bash
source /opt/ros/rolling/setup.bash
ros2 launch /robotrio/launch/xgo_lite3_dynamic.launch.py
```

Launch публикует `/xgo_lite3/robot_description` из `model.sdf`, запускает
`dynamic.world`, загружает оба контроллера и отправляет нейтральную команду
из 15 нулей. Без `robot_description` `controller_manager` ждёт и интерфейсы
суставов не инициализируются. Начальные значения состояний суставов — нули,
а до активации контроллера `gz_ros2_control` удерживает их текущие положения.

Проверка из второго терминала хоста:

```bash
docker exec -it xgo-lite3-dev bash
source /opt/ros/rolling/setup.bash
ros2 control list_controllers -c /xgo_lite3/controller_manager
ros2 topic echo /xgo_lite3/joint_states
```

Пробная команда поворачивает только `mainarm_joint` на 0.3 радиана:

```bash
ros2 topic pub --once /xgo_lite3/forward_position_controller/commands \
  std_msgs/msg/Float64MultiArray \
  '{data: [0.3, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]}'
```

В исходном URDF значения `effort` и `velocity` равны нулю. Они убраны из SDF,
поскольку реальные ограничения приводов неизвестны. Эти параметры нужно
измерить и добавить перед настройкой реалистичной динамики.
Исходная инерция `RL_hip` также была нулевой; в SDF она приближена по
симметричному звену и требует уточнения для реалистичной динамики.
