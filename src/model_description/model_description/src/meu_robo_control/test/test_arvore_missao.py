from types import SimpleNamespace
from unittest.mock import Mock
import time

from action_msgs.msg import GoalStatus
from meu_robo_control.arvore_missao import ArvoreMissao


def test_rejects_invalid_event_without_completing():
    node = SimpleNamespace(get_logger=lambda: Mock(), fail=Mock())
    ArvoreMissao.on_event(node, SimpleNamespace(data='{invalid'))
    node.fail.assert_called_once()


def test_no_completion_before_both_confirmations():
    node = SimpleNamespace(state='WAIT_ARRIVAL', entered=time.monotonic(), arrived=True,
                           nav_succeeded=False, get_parameter=lambda _: SimpleNamespace(value=10.),
                           command=Mock(), transition=Mock())
    ArvoreMissao.tick_tree(node)
    node.command.assert_not_called()
    node.nav_succeeded=True
    node.current={'id':'T1'}
    ArvoreMissao.tick_tree(node)
    node.command.assert_called_once_with(action='complete', task_id='T1')
    node.transition.assert_called_once_with('WAIT_COMPLETE')


def test_navigation_failure_and_timeout_do_not_complete():
    for status, elapsed in ((GoalStatus.STATUS_ABORTED, 0), (None, 200)):
        future=Mock(); future.done.return_value=status is not None
        future.result.return_value=SimpleNamespace(status=status)
        node=SimpleNamespace(state='NAVIGATING', entered=time.monotonic()-elapsed,
                             future=future, command=Mock(),
                             get_parameter=lambda name: SimpleNamespace(value=180. if name == 'timeout_navegacao' else 10.))
        import pytest
        with pytest.raises(ValueError): ArvoreMissao.tick_tree(node)
        node.command.assert_not_called()
