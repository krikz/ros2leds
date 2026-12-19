"""Остановка контейнера led-matrix без трассы: контекст rclpy закрывает обработчик SIGINT.

Журнал робота (krikz/rob_box_project, выкатки 16.12.2026 22:18Z и 17.12 00:34:49Z): драйвер и композитор падали
на ``rclpy.shutdown()`` в ``main`` с ``RCLError: rcl_shutdown already called`` - «process has died … exit code 1».
"""

import ast
from pathlib import Path

import pytest

from led_matrix_compositor import led_matrix_compositor as comp
from led_matrix_driver import led_matrix_driver as drv

MODULES = (drv, comp)


class _Ros:
    def __init__(self, error=None):
        self.error = error
        self.calls = 0

    def try_shutdown(self):
        self.calls += 1
        if self.error is not None:
            raise self.error


@pytest.mark.parametrize('module', MODULES)
def test_context_closed_by_the_signal_handler_is_a_normal_stop(module):
    raced = _Ros(RuntimeError('failed to shutdown: %s on the given context' % module.ALREADY_SHUT_DOWN))
    module.shutdown_rclpy(raced)
    assert raced.calls == 1


@pytest.mark.parametrize('module', MODULES)
def test_open_context_is_closed_and_other_failures_still_fly(module):
    calm = _Ros()
    module.shutdown_rclpy(calm)
    assert calm.calls == 1
    with pytest.raises(RuntimeError, match='rmw_shutdown failed'):
        module.shutdown_rclpy(_Ros(RuntimeError('failed to shutdown: rmw_shutdown failed')))


@pytest.mark.parametrize('module', MODULES)
def test_main_closes_rclpy_only_through_the_helper(module):
    tree = ast.parse(Path(module.__file__).read_text(encoding='utf-8'))
    main = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'main')
    calls = [c for c in ast.walk(main) if isinstance(c, ast.Call)]
    direct = [c for c in calls if isinstance(c.func, ast.Attribute)
              and isinstance(c.func.value, ast.Name) and c.func.value.id == 'rclpy'
              and c.func.attr in ('shutdown', 'try_shutdown')]
    assert direct == []
    assert sum(isinstance(c.func, ast.Name) and c.func.id == 'shutdown_rclpy' for c in calls) == 1
