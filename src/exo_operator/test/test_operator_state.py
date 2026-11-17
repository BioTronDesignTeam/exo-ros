from exo_operator.operator_state import IDLE, POLICY, TELEOP, OperatorState


def test_starts_safe():
    s = OperatorState()
    assert (s.enable, s.mode, s.blend_ratio, s.estop) == (False, IDLE, 0.0, False)


def test_enable_toggles():
    s = OperatorState()
    s.handle('e')
    assert s.enable
    s.handle('e')
    assert not s.enable


def test_estop_disables_and_blocks_enable_until_released():
    s = OperatorState()
    s.handle('e')
    s.handle(' ')
    assert s.estop and not s.enable
    s.handle('e')
    assert not s.enable          # still engaged
    s.handle('r')
    assert not s.estop and not s.enable   # release does not re-enable
    s.handle('e')
    assert s.enable


def test_modes():
    s = OperatorState()
    for key, mode in (('1', TELEOP), ('2', POLICY), ('0', IDLE)):
        s.handle(key)
        assert s.mode == mode


def test_blend_steps_and_clamps():
    s = OperatorState()
    s.handle('-')
    assert s.blend_ratio == 0.0
    for _ in range(3):
        s.handle('+')
    assert s.blend_ratio == 0.3
    for _ in range(20):
        s.handle('=')
    assert s.blend_ratio == 1.0


def test_unknown_key_changes_nothing():
    s = OperatorState()
    assert s.handle('x') == ''
    assert s == OperatorState()


def test_enable_waits_for_controller():
    s = OperatorState()
    s.handle('e', controller_ready=False)
    assert not s.enable
    s.handle('e', controller_ready=True)
    assert s.enable
    s.handle('e', controller_ready=False)  # disabling is always allowed
    assert not s.enable
