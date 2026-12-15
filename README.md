# Waveshare JetBot AI Kit в Gazebo
Стенд для проверки движения по маршруту с одной RGB-камерой. В папке report лежат PDF для преподавателя, редактируемый отчёт Word, первоначальный план и видеодемонстрация двух проездов. Для повторения эксперимента используется Ubuntu 24.04 с ROS 2 Jazzy и Gazebo Harmonic. Программа управляет моделью в симуляторе.

## Первый запуск
Распакуйте архив в каталог, доступный для записи. Войдите в папку проекта. На проверенном стенде выполните:

```bash
bash demo.sh cross --seconds 25 --bag
```

Команда соберёт пакет, поднимет симулятор без окна, включит запись и запустит физику. Результаты появятся в новом подкаталоге runs. В опыте с движущейся коробкой робот должен остановиться, дождаться освобождения полосы и закончить маршрут. В конце control.csv ожидается GOAL.

Для новой Ubuntu сначала установите ROS 2 Jazzy по официальной инструкции https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html и настройте его репозиторий. Минимальный набор пакетов для этого стенда:

```bash
sudo apt install ros-jazzy-ros-base ros-jazzy-ros-gz ros-jazzy-cv-bridge ros-jazzy-rosbag2 ros-jazzy-rosbag2-storage-mcap ros-jazzy-ament-cmake-test python3-colcon-common-extensions python3-opencv python3-scipy python3-numpy python3-jinja2 libgl1-mesa-dri
```

На старте должны работать рендеринг Ogre 2 и получение RGB-кадров. Исходные опыты выполнены в существующей Lima/Ubuntu ARM64 на Mac M4 с программным рендерингом. Рецепт установки пакетов с пустой ОС отдельно не проверялся.

## Другие опыты
Одна команда запускает один опыт. При параметре pose=markers по умолчанию контроллер определяет положение по меткам на стенах. Значение odom включает отдельное сравнение по колёсной одометрии симулятора.

```bash
bash demo.sh passing --avoid on --seconds 29 --bag
bash demo.sh static --seconds 11
bash demo.sh approach --halt-box-at 7 --seconds 18
bash demo.sh empty --route rectangle --seconds 41
bash demo.sh empty --route circle --pose odom --seconds 32
bash demo.sh empty --route circle --controller heading --seconds 35
bash demo.sh empty --controller timed --seconds 19
bash demo.sh dark --seconds 27
bash demo.sh blue --seconds 11
bash demo.sh empty --camera-off 3 --seconds 10
```

Имена путей: line, circle, rectangle, s_curve, eight. Для полного объезда выбран известный ровный полигон с зелёным полом, одной неподвижной коробкой и проверенной свободной стартовой площадкой. В режиме blue основание коробки другого цвета закрывает полосу видимого пола. При неизвестном состоянии полосы разрешённая скорость равна нулю. Режим contact создаёт начальное пересечение в симуляции для положительной проверки измерителя контактов.

## Нейросеть
Веса загружаются один раз из архива, указанного в jetson-inference. Загрузчик проверяет SHA-256. Для воспроизведения видео, чтения журнала и запуска базового опыта загрузка весов не нужна.

```bash
python3 experiments/fetch_model.py
bash demo.sh cross --model models/monodepth_fcn_mobilenet.onnx --seconds 30
python3 experiments/depth_study.py models/monodepth_fcn_mobilenet.onnx reproduced-depth --calibrate data/calibration/still1 data/calibration/toward1 --evaluate data/release-cross-1
```

На CPU выбран OpenCV DNN с одним и тем же файлом ONNX. В режиме с сетью обработка идёт в отдельном потоке, результат привязан к исходному кадру. При относительном сигнале в прямоугольнике ниже 2,518 ограничивается скорость. Порог получен на отдельных калибровочных кадрах как медиана для ближней группы до 0,50 м. Само число безразмерное. Геометрия коробки и видимость пола сохраняют право остановки. Численные ошибки и ограничения переноса приведены в отчёте.

## Сборка и проверка

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths jetbot_lab --symlink-install
source install/setup.bash
colcon test --base-paths jetbot_lab --event-handlers console_direct+
colcon test-result --verbose
```

Проверка поднимает два отдельных мира и читает журнал команд. В свободной сцене робот движется, в сцене с коробкой останавливается. Для метрик одного опыта укажите папку с truth.csv, control.csv и contacts.csv. Для обычной прямой длина равна 1,38 м, для конфигурации объезда 1,86 м.

```bash
python3 experiments/metrics.py data/release-cross-1 --route line
python3 experiments/metrics.py data/release-bypass-1 --route line --length 1.86
ros2 bag info data/release-cross-1/bag
```

## Файлы
- jetbot_lab содержит мир, параметры маркеров, запуск ROS и контроллер. Размеры корпуса 0,134 на 0,095 м и радиус колеса 0,026 м взяты из описания модели Waveshare. Колея 0,116 м, расположение камеры, масса, трение и инерция заданы для симуляции. Измерения конкретного экземпляра предстоят.
- data содержит журналы опытов с версиями входов, состояния, координаты оценщика и итоговые метрики. В папках release-cross-1 и release-bypass-1 есть оригинальные записи rosbag2 в формате MCAP. Внутреннее время кадра и физики дано в секундах симуляции.
- data/depth-study содержит сырое поле сети, кадр, визуализацию и результаты проверки. data/calibration содержит два независимых от контрольного опыта набора изображений. Имена final-* в data являются идентификаторами серий, включая ранние испытания. Состав защищаемой серии указан в отчёте.
- previous содержит сохранённые исходники Scilab, модель Xcos и журналы шести численных сценариев. Файл scilab/run_project.sce запускает все шесть и заново записывает CSV в соседнюю папку results. Для собственного повтора сначала сделайте копию previous. SHA-256 проверенных журналов приведены в experiments/scilab-replay.txt.
- hardware/nano_probe.py подготовлен для будущей проверки CSI и получения числового поля сети на Nano с подходящей версией jetson-inference. В нём отсутствуют обращения к моторам. Проверка на плате ожидает доступа к комплекту.
- evidence содержит вывод сборки и проверок, описание среды и ранние журналы отладки, в том числе неудачные опыты.

Данные истинного положения принимает внешний измеритель experiments/run.py. В режиме камеры контроллер получает кадр, CameraInfo и время. На итоговый топик команды пишет один узел. Координаты мира, исходное движение коробки и эталонная глубина в него не подаются.

## Внешние источники
- Waveshare, комплект и руководство: https://www.waveshare.com/wiki/JetBot_AI_Kit
- Модель шасси, версия f4be14f, параметры взяты из chassis.xacro и wheel.xacro: https://github.com/issaiass/jetbot_description/tree/f4be14f8498532d18ea53d2ff62d83b79504219f/urdf/includes/parts
- Совместимые версии ROS и Gazebo: https://gazebosim.org/docs/harmonic/ros_installation/
- Штатные демонстрации привода, камеры и моста: https://docs.ros.org/en/jazzy/p/ros_gz_sim_demos/
- OpenCV, детекция ArUco: https://github.com/opencv/opencv/blob/4.x/doc/tutorials/objdetect/aruco_detection/aruco_detection.markdown
- Jetson Inference, модель глубины и загрузчик: https://github.com/dusty-nv/jetson-inference/tree/45da40a8f3c180191b269f57f736caaa025b8a69

## Первая проверка при появлении физического комплекта

Сначала определите ревизию Jetson Nano, установленный JetPack и тип камеры IMX219 по маркировке. На Nano нужны совместимые с его JetPack пакеты jetson-inference и jetson-utils. На отдельном стенде выполните команду из папки проекта с отключённым питанием моторов.

```bash
python3 hardware/nano_probe.py nano-result
```

На плате предстоит проверить получение CSI-кадра и конечных значений в depth-relative.npy, затем измерить параметры камеры по калибровочной доске. До поездок понадобятся проверка привода с поднятыми колёсами, аппаратная возможность остановки и измерение тормозного пути на выбранном покрытии. Сборка ROS 2 Jazzy предназначена для Ubuntu 24.04 хоста. Аппаратное движение и аппаратный watchdog в эту симуляционную сборку не входят.

## Происхождение материалов

Шаблон мира, узел управления, обработка данных и сценарии подготовлены для этой работы. Исходники Scilab и Xcos взяты из сохранённого проекта. Библиотеки и плагины устанавливаются штатными пакетами ROS и Ubuntu. Точные установленные версии указаны в evidence/environment.txt. Веса FCN-Mobilenet распространяет их поставщик, контрольная сумма приведена в experiments/fetch_model.py. Код внешних репозиториев, образы ОС и веса в архиве проекта отсутствуют.

## Повтор расчёта Scilab и Xcos

В отдельной доступной для записи копии проекта выполните следующие команды. Путь к scilab-cli зависит от установки. Проверены Scilab 2027.0.0 на Mac и стандартные блоки Xcos.

```bash
scilab-cli -nb -quit -f previous/scilab/run_project.sce
scilab-cli -nb -quit -f previous/scilab/build_xcos.sce
```

Вторая команда собирает схему привода прежней 12-килограммовой платформы, запускает её и сохраняет previous/results/xcos_drive.csv. Колонки содержат время (с), линейную скорость (м/с), угловую скорость (рад/с), продольную координату (м) и курс (рад). Для просмотра схемы в графической консоли Scilab из папки previous/scilab выполните `load("drive_model.cos"); xcos(scs_m)`. В рабочей версии используется штатный SampleCLK для записи с периодом 0,01 с. Исходная архивная схема с прежним подключением регистратора и вывод её неудачного запуска сохранены в evidence/xcos-archive.
