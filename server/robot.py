"""Robot: the dispatcher-side robot — its record mixin'd with its own MQTT
wire (topic root uagv/<serial>), the fleet view of one machine."""
import time

from lib.rpc import AgvPosition, Program, State
from server.transport import MqttTransport

CONNECTED_TIMEOUT = 2.0  # s without a state -> robot counts as offline


class RobotRecord:
    def __init__(self, serial: str, node_id: str, x: float, y: float) -> None:
        self.serial = serial
        self.state = State(serial_number=serial, last_node_id=node_id,
                           agv_position=AgvPosition(x=x, y=y, theta=0.0))
        self.updated = 0.0
        self.program: Program | None = None
        self.task_id: str | None = None
        self.manual = False  # WASD teleoperation: untouchable obstacle
        self.stuck = False  # operator-flagged jam: same untouchable status
        self.unstable = False  # 'unstable link' demo: iptables flaps its stream
        self.msgs = 0  # states applied so far (UI 'last message' ticker)
        self.assigned_at = 0.0  # monotonic stamp of the last activation (acceptance grace)
        self.hold_since = 0.0  # gated-hold watchdog: waiting on hold_next since
        self.hold_next: str | None = None

    def apply(self, state: State) -> None:
        self.state = state
        self.updated = time.monotonic()
        self.msgs += 1

    def connected(self) -> bool:
        return (time.monotonic() - self.updated) < CONNECTED_TIMEOUT

    def idle(self) -> bool:
        # task_id set = program in flight, acceptance not yet back: not idle,
        # or the next _assign() call overwrites the pending task
        # manual = a human is driving, stuck = operator-flagged jam:
        # never hand it work
        return (self.connected() and self.task_id is None
                and not self.state.program_id
                and not self.manual and not self.stuck)


class Robot(MqttTransport, RobotRecord):
    def __init__(self, serial: str, node_id: str, x: float, y: float,
                 mqtt_client, on_state) -> None:
        self._sink = on_state  # dispatcher's _on_state
        RobotRecord.__init__(self, serial, node_id, x, y)  # first: topic needs serial
        MqttTransport.__init__(self, mqtt_client)

    @property
    def topic(self) -> str:
        return f"uagv/{self.serial}"

    def on_state(self, state: State) -> None:
        self._sink(self.serial, state)

    @property
    def status(self) -> str:
        if not self.connected():
            return "offline"
        if self.manual:
            return "control"  # stuck-like: traffic avoids it, dispatch can't
        if self.stuck:
            return "stuck"  # operator-flagged jam: traffic avoids it too
        st = self.state
        if st.errors:
            return "error"
        if st.gated and st.program_id:
            return "waiting"  # holding a node until the dispatcher confirms
        if st.waiting:
            return "waiting"
        if st.program_id:
            return "moving"
        return "idle"

    def remaining_route(self) -> tuple[list[str], list[str]]:
        """Orange highlight = not-yet-driven path only: program move nodes
        after the robot's lastNodeId; the driven tail is dropped."""
        if self.program is None or not self.state.program_id:
            return [], []
        route = self.program.route()
        head = self.state.last_node_id
        try:
            remaining = route[route.index(head) + 1:] if head in route else route
        except ValueError:
            remaining = route
        if head and (not remaining or remaining[0] != head):
            remaining = [head] + remaining  # line starts under the robot
        action_nodes = []
        if self.program.dwell_part() is not None and remaining:
            action_nodes = [remaining[-1]]  # goal stays orange until the dwell ends
        return remaining, action_nodes
