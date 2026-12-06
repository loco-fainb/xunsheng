"""Regression checks for the multi-goal baseline acceptance semantics."""

from xunsheng_eval.navigation_baseline import acceptance_still_possible
from xunsheng_eval.navigation_baseline import prepare_next_leg


def test_thirteen_goal_gate_requires_every_goal():
    """Prove that one failure already makes the 95 percent gate impossible."""
    assert acceptance_still_possible(13, 13, 13)
    assert not acceptance_still_possible(4, 5, 13)


def test_baseline_stops_after_first_failed_leg():
    """A single failed leg makes 95 percent impossible with 13 goals."""
    assert not acceptance_still_possible(0, 1, 13)
    assert acceptance_still_possible(18, 19, 20)


def test_baseline_clears_dynamic_costmaps_between_legs():
    """Prevent transient obstacle markings leaking into the next room leg."""
    class Navigator:
        clear_count = 0

        def clearAllCostmaps(self):
            self.clear_count += 1

    navigator = Navigator()
    sleeps = []
    assert prepare_next_leg(navigator, 4, 13, 3.0, sleeps.append)
    assert navigator.clear_count == 1
    assert sleeps == [3.0]
    assert not prepare_next_leg(navigator, 13, 13, 3.0, sleeps.append)
    assert navigator.clear_count == 1
