from warotrans_fleet.costmap_filter_guard import (STATE_ACTIVE, STATE_INACTIVE, STATE_UNCONFIGURED, TRANSITION_ACTIVATE,
                                                  TRANSITION_CONFIGURE, next_transition)


def test_a_stuck_filter_server_is_brought_up_step_by_step():
    assert next_transition(STATE_UNCONFIGURED) == TRANSITION_CONFIGURE
    assert next_transition(STATE_INACTIVE) == TRANSITION_ACTIVATE


def test_an_active_or_finalized_server_is_left_alone():
    assert next_transition(STATE_ACTIVE) is None
    assert next_transition(4) is None  # finalized
    assert next_transition(0) is None  # unknown
