#!/usr/bin/env python3
import os
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Int8MultiArray
from sensor_msgs.msg import Image

try:
    import yaml
except ImportError:
    yaml = None


class LEDMatrixCompositor(Node):
    def __init__(self):
        super().__init__('led_matrix_compositor')

        # ЕДИНСТВЕННЫЙ источник конфигурации — YAML-файл, путь к которому
        # передаётся параметром `config_file`. Launch-файл резолвит его с
        # приоритетом volume > install (см. led_matrix_compositor_launch.py).
        # Значения в _default_config() — только fallback для `ros2 run` без
        # параметров; они дублируют config/led_matrix_compositor.yaml и не
        # должны расходиться с ним (TD-7).
        self.declare_parameter('config_file', '')
        config_file = self.get_parameter('config_file').value

        if config_file and os.path.exists(config_file):
            config = self._load_config(config_file)
            self.get_logger().info(f"Compositor configuration loaded from YAML: {config_file}")
        else:
            if config_file:
                self.get_logger().warning(
                    f"Compositor config file not found: {config_file}; using embedded defaults"
                )
            else:
                self.get_logger().warning(
                    "No config_file parameter set; using embedded defaults. "
                    "Deployments must pass the YAML config via launch."
                )
            config = self._default_config()

        self.physical_panels = config['physical_panels']
        self.logical_groups = config['logical_groups']
        self.output_topic = config.get('output_topic', 'led_matrix/data')
        self.input_topic = config.get('input_topic', 'panel_image')

        # Проверяем корректность конфигурации
        if not self.physical_panels:
            self.get_logger().error("No physical panels configured.")
            raise ValueError("No physical panels configured")

        # Вычисляем смещения для физических панелей в общей цепочке
        self.physical_offsets = []
        self.total_leds = 0

        for panel in self.physical_panels:
            width = panel['width']
            height = panel['height']
            leds_in_panel = width * height
            self.physical_offsets.append(self.total_leds)
            self.total_leds += leds_in_panel

        self.get_logger().info(f"Configured {len(self.physical_panels)} physical panels with total {self.total_leds} LEDs")
        for i, offset in enumerate(self.physical_offsets):
            width = self.physical_panels[i]['width']
            height = self.physical_panels[i]['height']
            snake = self.physical_panels[i].get('snake_connection', False)
            self.get_logger().info(f"  Physical Panel {i}: {width}x{height}, offset={offset}, snake={snake}")

        # Создаем и индексируем логические группы
        self.logical_groups_map = {}
        # Отслеживаем неизвестные группы, для которых уже показано предупреждение
        self.warned_unknown_groups = set()
        for group in self.logical_groups:
            name = group['name']
            self.logical_groups_map[name] = group

            # Установка значений по умолчанию
            group.setdefault('flip_x', False)
            group.setdefault('flip_y', False)
            group.setdefault('snake_arrangement', False)

            arrangement = group['arrangement']
            rows = arrangement[1]
            cols = arrangement[0]

            if len(group['physical_indices']) != rows * cols:
                self.get_logger().error(
                    f"Group '{name}' has {len(group['physical_indices'])} physical panels, "
                    f"but arrangement {cols}x{rows} requires {rows * cols} panels"
                )
                raise ValueError(f"Incorrect panel count for group '{name}'")

            # Вычисляем размеры
            group_width = 0
            group_height = 0

            for r in range(rows):
                row_width = 0
                for c in range(cols):
                    # Учитываем змейку в расположении
                    if group['snake_arrangement'] and r % 2 == 1:
                        c_actual = cols - 1 - c
                    else:
                        c_actual = c
                    idx = group['physical_indices'][r * cols + c_actual]
                    row_width += self.physical_panels[idx]['width']
                group_width = max(group_width, row_width)

            for c in range(cols):
                col_height = 0
                for r in range(rows):
                    idx = group['physical_indices'][r * cols + c]
                    col_height += self.physical_panels[idx]['height']
                group_height = max(group_height, col_height)

            group['width'] = group_width
            group['height'] = group_height

            self.get_logger().info(f"  Logical Group '{name}': {group_width}x{group_height} ({cols}x{rows} arrangement)")

        # Создаем общий буфер (RGB для каждого светодиода)
        self.buffer = bytearray(self.total_leds * 3)

        # Публикуем в топик драйвера
        self.output_publisher = self.create_publisher(Int8MultiArray, self.output_topic, 10)

        # Подписываемся на топик с изображениями для логических групп.
        # Глубина 10, а не 1: каждое сообщение — СВОЯ панель, и потеря
        # одного оставила бы панель в старом кадре.
        self.image_subscription = self.create_subscription(
            Image,
            self.input_topic,
            self.image_callback,
            10)

        # Лента целиком уходит в драйвер не на каждую панель, а не чаще
        # max_publish_hz и только если что-то изменилось: один кадр лица из
        # пяти панелей — одна запись в SPI вместо пяти.
        # Таймер НЕ тикает вхолостую: он взводится приходом изображения
        # (один выстрел) и гасит себя, поэтому в статичной сцене композитор
        # не будит исполнитель rclpy (#3733). Неизменную ленту повторно не шлём;
        # раз в keepalive_s шлём её всё равно: драйвер или лента могли
        # перезапуститься и ждать картинку (0 = не повторять).
        self.max_publish_hz = float(config.get('max_publish_hz', 60.0))
        self.keepalive_s = float(config.get('keepalive_s', 2.0))
        self._dirty = False
        self._flush_armed = False
        self._last_publish_at = float('-inf')
        self._last_published = None
        self._flush_timer = None
        self._keepalive_timer = None
        if self.max_publish_hz > 0:
            self._flush_timer = self.create_timer(1.0 / self.max_publish_hz, self._flush)
            self._flush_timer.cancel()
            if self.keepalive_s > 0:
                self._keepalive_timer = self.create_timer(self.keepalive_s, self._keepalive)

        self.get_logger().info(f"Listening for panel images on topic: {self.input_topic}")
        self.get_logger().info(
            f"Publishing combined data to topic: {self.output_topic}"
            + (f" (at most {self.max_publish_hz:g} Hz)" if self._flush_timer else " (on every panel image)")
        )
        self.get_logger().info("LED Matrix Compositor is ready")

        # Публикуем начальный черный буфер чтобы инициализировать все LED
        self.publish_buffer()

    @staticmethod
    def _load_config(config_file):
        """Загружает конфигурацию композитора из YAML-файла."""
        if yaml is None:
            raise ImportError("PyYAML is required to load the compositor YAML config")

        with open(config_file, 'r', encoding='utf-8') as f:
            raw = yaml.safe_load(f)

        if not isinstance(raw, dict):
            raise ValueError(f"Invalid YAML config {config_file}: expected a mapping")

        # Поддерживаем как ROS2-обёртку (node_name: ros__parameters:), так и
        # плоский формат (ключи конфигурации на верхнем уровне).
        params = raw.get('led_matrix_compositor', raw)
        if isinstance(params, dict) and 'ros__parameters' in params:
            params = params['ros__parameters']

        required = ('physical_panels', 'logical_groups')
        missing = [key for key in required if key not in params]
        if missing:
            raise ValueError(
                f"Config {config_file} is missing required keys: {', '.join(missing)}"
            )
        return params

    @staticmethod
    def _default_config():
        """Fallback-конфигурация, идентичная config/led_matrix_compositor.yaml."""
        return {
            'physical_panels': [
                # Main Display: 5 панелей 5×5
                {'width': 5, 'height': 5, 'snake_connection': True},  # Panel 0
                {'width': 5, 'height': 5, 'snake_connection': True},  # Panel 1
                {'width': 5, 'height': 5, 'snake_connection': True},  # Panel 2
                {'width': 5, 'height': 5, 'snake_connection': True},  # Panel 3
                {'width': 5, 'height': 5, 'snake_connection': True},  # Panel 4
                # Передние панели: 2 панели 8×8
                {'width': 8, 'height': 8, 'snake_connection': False},  # Panel 5 (Front Right)
                {'width': 8, 'height': 8, 'snake_connection': False},  # Panel 6 (Front Left)
                # Задние панели: 2 панели 8×8
                {'width': 8, 'height': 8, 'snake_connection': False},  # Panel 7 (Rear Left)
                {'width': 8, 'height': 8, 'snake_connection': False},  # Panel 8 (Rear Right)
            ],
            'logical_groups': [
                # Весь перед смонтирован повёрнутым на 180° (тест-кадр с буквой F,
                # 20.10.2026): рот — панели в обратном порядке с отражением по X,
                # wheel_front_left — на том же борту, что wheel_rear_left.
                # Главный дисплей (5×25)
                {
                    'name': 'main_display',
                    'physical_indices': [4, 3, 2, 1, 0],
                    'arrangement': [5, 1],  # 5 панелей в ряд, 1 ряд
                    'flip_x': True,
                    'flip_y': False,
                    'snake_arrangement': False
                },
                # Передняя левая фара (8×8) — физическая панель 6
                {
                    'name': 'wheel_front_left',
                    'physical_indices': [6],
                    'arrangement': [1, 1],  # 1 панель
                    'flip_x': False,
                    'flip_y': False,
                    'snake_arrangement': False
                },
                # Передняя правая фара (8×8) — физическая панель 5
                {
                    'name': 'wheel_front_right',
                    'physical_indices': [5],
                    'arrangement': [1, 1],  # 1 панель
                    'flip_x': True,
                    'flip_y': True,
                    'snake_arrangement': False
                },
                # Задняя левая фара (8×8)
                {
                    'name': 'wheel_rear_left',
                    'physical_indices': [7],
                    'arrangement': [1, 1],  # 1 панель
                    'flip_x': False,
                    'flip_y': False,
                    'snake_arrangement': False
                },
                # Задняя правая фара (8×8)
                {
                    'name': 'wheel_rear_right',
                    'physical_indices': [8],
                    'arrangement': [1, 1],  # 1 панель
                    'flip_x': False,
                    'flip_y': False,
                    'snake_arrangement': False
                }
            ],
            'output_topic': 'led_matrix/data',
            'input_topic': 'panel_image',
            'max_publish_hz': 60.0,
            'keepalive_s': 2.0
        }

    def image_callback(self, msg):
        """Обрабатывает изображение для логической группы панелей.

        ``frame_id`` — имя группы или несколько имён через запятую: тогда это
        кадр целиком одним сообщением, ``data`` — картинки групп подряд в том же
        порядке, ``width`` * ``height`` = число пикселей всех групп вместе
        (``height`` = 1). Так лицо шлёт один Image на кадр вместо пяти (#3733).
        """
        try:
            frame_id = msg.header.frame_id
            if ',' in frame_id:
                self._handle_frame(msg, [name.strip() for name in frame_id.split(',')])
                return

            group_name = frame_id

            if group_name not in self.logical_groups_map:
                # Показываем предупреждение только один раз для каждой неизвестной группы
                if group_name not in self.warned_unknown_groups:
                    self.get_logger().warning(f"Unknown logical group: '{group_name}'")
                    self.warned_unknown_groups.add(group_name)
                return

            group = self.logical_groups_map[group_name]

            expected_width = group['width']
            expected_height = group['height']
            expected_size = expected_width * expected_height * 3

            if msg.width != expected_width or msg.height != expected_height:
                self.get_logger().warning(
                    f"Image size {msg.width}x{msg.height} doesn't match group '{group_name}' size {expected_width}x{expected_height}"
                )
                return

            if msg.encoding != 'rgb8':
                self.get_logger().warning(f"Unsupported image encoding: {msg.encoding}. Expected 'rgb8'")
                return

            if len(msg.data) != expected_size:
                self.get_logger().warning(f"Image data size {len(msg.data)} doesn't match expected size {expected_size}")
                return

            self._handle_logical_group(group, msg.data)
            self._request_publish()

        except Exception as e:
            self.get_logger().error(f"Error processing panel image: {str(e)}")

    def _handle_frame(self, msg, names):
        """Кадр из нескольких групп в одном Image; при любой ошибке не применяется ни одна группа."""
        unknown = [n for n in names if n not in self.logical_groups_map]
        if unknown:
            for name in unknown:
                if name not in self.warned_unknown_groups:
                    self.get_logger().warning(f"Unknown logical group: '{name}'")
                    self.warned_unknown_groups.add(name)
            return
        if msg.encoding != 'rgb8':
            self.get_logger().warning(f"Unsupported image encoding: {msg.encoding}. Expected 'rgb8'")
            return
        groups = [self.logical_groups_map[n] for n in names]
        pixels = sum(g['width'] * g['height'] for g in groups)
        if msg.height != 1 or msg.width != pixels or len(msg.data) != pixels * 3:
            self.get_logger().warning(
                f"Frame {msg.width}x{msg.height} ({len(msg.data)} bytes) doesn't match groups "
                f"{names}: expected {pixels}x1 ({pixels * 3} bytes)"
            )
            return
        data = bytes(msg.data)
        offset = 0
        for group in groups:
            size = group['width'] * group['height'] * 3
            self._handle_logical_group(group, data[offset:offset + size])
            offset += size
        self._request_publish(immediate=True)

    def _handle_logical_group(self, group, image_data):
        """Обрабатывает изображение для логической группы панелей с учётом flip и snake."""
        arrangement = group['arrangement']
        cols = arrangement[0]
        rows = arrangement[1]
        physical_indices = group['physical_indices']
        flip_x = group['flip_x']
        flip_y = group['flip_y']
        snake_arrangement = group['snake_arrangement']

        for r in range(rows):
            # Определяем порядок колонок в строке (змейка)
            if snake_arrangement and r % 2 == 1:
                c_range = range(cols - 1, -1, -1)
            else:
                c_range = range(cols)

            for c in c_range:
                group_index = r * cols + c
                physical_index = physical_indices[group_index]

                panel = self.physical_panels[physical_index]
                panel_width = panel['width']
                panel_height = panel['height']
                snake_connection = panel.get('snake_connection', False)

                # Вычисляем смещение в логической группе
                x_offset = 0
                for i in range(c):
                    i_actual = i if not (snake_arrangement and r % 2 == 1) else (cols - 1 - i)
                    idx = physical_indices[r * cols + i_actual]
                    x_offset += self.physical_panels[idx]['width']

                y_offset = 0
                for i in range(r):
                    for j in range(cols):
                        idx = physical_indices[i * cols + j]
                        y_offset += self.physical_panels[idx]['height']
                    break  # высота одинаковая по строке

                # Создаем буфер для этой панели
                panel_buffer = bytearray(panel_width * panel_height * 3)

                # Копируем данные из общего изображения в буфер панели
                for y in range(panel_height):
                    py = y if not flip_y else (panel_height - 1 - y)
                    src_y = y_offset + py
                    for x in range(panel_width):
                        px = x if not flip_x else (panel_width - 1 - x)
                        src_x = x_offset + px
                        src_idx = (src_y * group['width'] + src_x) * 3
                        dst_idx = (y * panel_width + x) * 3
                        panel_buffer[dst_idx:dst_idx+3] = image_data[src_idx:src_idx+3]

                # Учитываем змейку в физической панели
                if snake_connection:
                    snake_start_row = panel.get('snake_start_row', 0)
                    snake_invert = panel.get('snake_invert', False)
                    temp_buffer = bytearray(panel_width * panel_height * 3)
                    for y in range(panel_height):
                        row_start = y * panel_width * 3
                        pixel_row = panel_buffer[row_start:row_start + panel_width * 3]

                        # Разбиваем на пиксели
                        pixels = [pixel_row[i:i+3] for i in range(0, len(pixel_row), 3)]

                        # Определяем нужно ли переворачивать строку
                        should_flip = (y + snake_start_row) % 2 == 1
                        if snake_invert:
                            should_flip = not should_flip

                        # Переворачиваем строку пикселей если нужно
                        if should_flip:
                            pixels = pixels[::-1]

                        # Собираем обратно
                        flattened = bytearray()
                        for pixel in pixels:
                            flattened.extend(pixel)

                        temp_buffer[row_start:row_start + panel_width * 3] = flattened

                    panel_buffer = temp_buffer

                # Обновляем общий буфер
                panel_offset = self.physical_offsets[physical_index] * 3
                self.buffer[panel_offset:panel_offset + len(panel_buffer)] = panel_buffer

    def _request_publish(self, immediate=False):
        """Лента изменилась: отправить сразу (кадр пришёл целиком) или чуть позже (одна панель кадра).

        Не чаще max_publish_hz. Отложенную отправку делает одноразовый таймер, который гасит
        себя в ``_flush``; панели одного кадра, пришедшие порознь, склеиваются в одну запись.
        """
        if self._flush_timer is None:
            self.publish_buffer()
            return
        self._dirty = True
        if self._flush_armed:
            return
        if immediate and time.monotonic() - self._last_publish_at >= 1.0 / self.max_publish_hz:
            self._flush()
            return
        self._flush_armed = True
        self._flush_timer.reset()

    def _flush(self):
        """Тик одноразового таймера (или отправка сразу): записать ленту, если она менялась."""
        if self._flush_timer is not None:
            self._flush_timer.cancel()
        self._flush_armed = False
        if not self._dirty:
            return
        self._dirty = False
        self.publish_buffer()

    def _keepalive(self):
        """Редкий повтор той же ленты: драйвер мог перезапуститься и ждать кадр."""
        if time.monotonic() - self._last_publish_at >= self.keepalive_s:
            self.publish_buffer(force=True)

    def publish_buffer(self, force=False):
        """Публикует общий буфер в топик драйвера; ту же ленту повторно только с ``force``."""
        msg = Int8MultiArray()

        try:
            snapshot = bytes(self.buffer)
            if not force and snapshot == self._last_published:
                return
            self._last_published = snapshot
            self._last_publish_at = time.monotonic()
            processed_data = []
            for value in self.buffer:
                val = int(value)
                clamped_value = val - 128
                processed_data.append(clamped_value)

            msg.data = processed_data
            self.output_publisher.publish(msg)

        except Exception as e:
            self.get_logger().error(f"Error publishing buffer: {e}")
            self.get_logger().error(f"Buffer sample: {list(self.buffer[:10])}")

    def clear_group(self, group_name):
        """Очищает логическую группу (заливает черным)."""
        if group_name not in self.logical_groups_map:
            # Показываем предупреждение только один раз для каждой неизвестной группы
            if group_name not in self.warned_unknown_groups:
                self.get_logger().warning(f"Unknown logical group: '{group_name}'")
                self.warned_unknown_groups.add(group_name)
            return

        group = self.logical_groups_map[group_name]
        width = group['width']
        height = group['height']
        size = width * height * 3

        black_image = bytearray(size)
        self._handle_logical_group(group, black_image)
        self._request_publish()

    def clear_all(self):
        """Очищает все логические группы (заливает черным)."""
        for group in self.logical_groups:
            self.clear_group(group['name'])


# Причина отказа rcl, когда контекст уже закрыл обработчик SIGINT (RCL_RET_ALREADY_SHUTDOWN).
ALREADY_SHUT_DOWN = 'rcl_shutdown already called'


def shutdown_rclpy(ros=rclpy):
    """Закрыть контекст rclpy, если его ещё не закрыл обработчик SIGINT.

    ``rclpy.shutdown()`` после сигнала (и ``try_shutdown`` - гонка с потоком обработчика, rmw_zenoh
    закрывает сессию не мгновенно) падал ``RCLError: rcl_shutdown already called`` на каждой
    остановке контейнера led-matrix (krikz/rob_box_project, выкатки 16.12.2026 22:18Z и
    17.12 00:34:49Z): «process has died … exit code 1». Отказ ровно с этой причиной - штатная
    остановка; любая другая ошибка летит дальше.
    """
    try:
        ros.try_shutdown()
    except Exception as exc:  # noqa: B902 - RCLError лежит в приватном rclpy._rclpy_pybind11
        if ALREADY_SHUT_DOWN not in str(exc):
            raise


def main(args=None):
    rclpy.init(args=args)
    led_matrix_compositor = LEDMatrixCompositor()

    try:
        rclpy.spin(led_matrix_compositor)
    except KeyboardInterrupt:
        pass
    finally:
        led_matrix_compositor.destroy_node()
        shutdown_rclpy()

if __name__ == '__main__':
    main()
