"""Keyboard console: sends /intent at 50 Hz and shows /exo_controller/status (see README)."""
import select
import sys
import termios
import tty

import rclpy
from exo_msgs.msg import ControllerStatus, Intent
from rclpy.node import Node

from exo_operator.operator_state import KEYS_HELP, MODE_NAMES, OperatorState

GATES = ['ACTIVE', 'IDLE', 'NOT_ARMED', 'DISABLED', 'INTENT_STALE', 'COMMAND_STALE', 'FAULT']
FAULTS = ['', 'ESTOP', 'NAN_STATE', 'NAN_COMMAND']


def gate_name(g: int) -> str:
    return GATES[g] if g < len(GATES) else str(g)


class OperatorNode(Node):

    def __init__(self):
        super().__init__('exo_operator')
        rate = self.declare_parameter('publish_rate', 50.0).value
        self.state = OperatorState()
        self.status = None
        self.note = ''
        self.done = False
        self.pub = self.create_publisher(Intent, '/intent', 10)
        self.create_subscription(ControllerStatus, '/exo_controller/status',
                                 lambda m: setattr(self, 'status', m), 10)
        self.create_timer(1.0 / rate, self.tick)

    def intent(self) -> Intent:
        s = self.state
        return Intent(enable=s.enable, mode=s.mode, blend_ratio=s.blend_ratio, estop=s.estop)

    def read_keys(self):
        while select.select([sys.stdin], [], [], 0.0)[0]:
            key = sys.stdin.read(1)
            if key == 'q':
                self.done = True
                return
            note = self.state.handle(key, self.controller_ready())
            if note:
                self.note = note

    def controller_ready(self) -> bool:
        # It must have seen our enable=false first, or it won't arm.
        return self.status is not None and gate_name(self.status.gate) != 'INTENT_STALE'

    def tick(self):
        self.read_keys()
        if self.done:
            return
        self.pub.publish(self.intent())
        self.draw()

    def draw(self):
        s = self.state
        want = (f"{'E-STOP' if s.estop else 'enabled' if s.enable else 'disabled':8s} "
                f'{MODE_NAMES[s.mode]:6s} blend {s.blend_ratio:.1f}')
        if self.status is None:
            got = 'no /exo_controller/status yet'
        else:
            st = self.status
            fault = f' {FAULTS[st.fault]}' if st.fault < len(FAULTS) and st.fault else ''
            got = (f'controller {gate_name(st.gate)}{fault}  '
                   f"effort {' '.join(f'{e:+5.1f}' for e in st.effort)} Nm")
        note = self.note
        if self.status is not None and s.enable and gate_name(self.status.gate) == 'NOT_ARMED':
            note = 'controller needs re-arming: press e twice'
        sys.stdout.write(f'\r\033[K{want} | {got} | {note}')
        sys.stdout.flush()


def main():
    if not sys.stdin.isatty():
        sys.exit('exo_operator needs a terminal for keyboard input: '
                 'run `ros2 run exo_operator operator` in its own terminal')
    rclpy.init()
    node = OperatorNode()
    old = termios.tcgetattr(sys.stdin)
    print(KEYS_HELP)
    try:
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
        # Leave the controller disabled rather than just going quiet.
        node.state.enable = False
        for _ in range(5):
            node.pub.publish(node.intent())
        print('\nexo_operator: disabled and stopped')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
