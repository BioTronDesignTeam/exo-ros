"""What the operator has asked for, changed by single key presses. No ROS here."""
from dataclasses import dataclass

IDLE, TELEOP, POLICY = 0, 1, 2          # exo_msgs/Intent MODE_*
MODE_NAMES = {IDLE: 'IDLE', TELEOP: 'TELEOP', POLICY: 'POLICY'}
BLEND_STEP = 0.1

KEYS_HELP = ('[e] enable/disable  [space] E-STOP  [r] release e-stop  '
             '[0] IDLE [1] TELEOP [2] POLICY  [+/-] blend  [q] quit')


@dataclass
class OperatorState:
    enable: bool = False
    mode: int = IDLE
    blend_ratio: float = 0.0
    estop: bool = False

    def handle(self, key: str, controller_ready: bool = True) -> str:
        """Apply one key press; returns a short note ('' if none)."""
        if key == ' ':
            self.estop, self.enable = True, False
            return 'E-STOP engaged: press r to release'
        if key == 'r':
            if not self.estop:
                return ''
            self.estop = False
            return 'e-stop released; press e to enable'
        if key == 'e':
            if self.estop:
                return 'e-stop is engaged: press r first'
            if not self.enable and not controller_ready:
                return 'controller not receiving /intent yet: wait, then press e'
            self.enable = not self.enable
            return 'enabled' if self.enable else 'disabled'
        if key in ('0', '1', '2'):
            self.mode = int(key)
            return f'mode {MODE_NAMES[self.mode]}'
        if key in ('+', '='):
            self.blend_ratio = min(1.0, round(self.blend_ratio + BLEND_STEP, 2))
            return f'blend {self.blend_ratio:.1f}'
        if key == '-':
            self.blend_ratio = max(0.0, round(self.blend_ratio - BLEND_STEP, 2))
            return f'blend {self.blend_ratio:.1f}'
        return ''
