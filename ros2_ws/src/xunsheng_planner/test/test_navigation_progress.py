"""Exercise a bounded stall across repeated Nav2 internal recovery cycles."""

from types import SimpleNamespace

from xunsheng_planner.action_executor import NavigationProgress


def test_stall_does_not_reset_on_localization_jitter():
    checker = NavigationProgress()
    assert not checker.stalled(0., SimpleNamespace(x=0., y=0.))
    assert not checker.stalled(29., SimpleNamespace(x=0.03, y=0.01))
    assert checker.stalled(30., SimpleNamespace(x=0.01, y=0.))
    assert not checker.stalled(31., SimpleNamespace(x=0., y=0.2))
    assert not checker.stalled(60., None)
    assert checker.stalled(61., None)
