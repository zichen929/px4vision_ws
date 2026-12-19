"""PX4 MAVLink transport for a single vehicle."""
import os
import time

# Use one MAVLink 2 dialect from the first packet on PX4 USB links.
os.environ.setdefault("MAVLINK20", "1")
from pymavlink import mavutil

M = mavutil.mavlink
SITL = 'udpin:127.0.0.1:14540'


class Vehicle:
    def __init__(self, connection, baud, system):
        self.link = mavutil.mavlink_connection(connection, baud=baud, source_system=245,
                                               source_component=M.MAV_COMP_ID_MISSIONPLANNER)
        if connection == SITL:
            # Accept only the local PX4 simulator's offboard endpoint.
            self.link.port.connect(('127.0.0.1', 14580))
        self.system = system
        self.component = M.MAV_COMP_ID_AUTOPILOT1
        self.position = None
        self.last_heartbeat = self.last_position = 0
        self.pending = None
        self.armed = self.offboard = False

    def receive(self):
        msg = self.link.recv_match(blocking=False)
        if msg is None or msg.get_srcComponent() != self.component:
            return
        if self.system is not None and msg.get_srcSystem() != self.system:
            return
        kind = msg.get_type()
        now = time.monotonic()
        if kind == 'HEARTBEAT' and msg.autopilot == M.MAV_AUTOPILOT_PX4:
            self.system = msg.get_srcSystem()
            self.last_heartbeat = now
            self.armed = bool(msg.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED)
            self.offboard = (msg.custom_mode >> 16) & 255 == mavutil.PX4_CUSTOM_MAIN_MODE_OFFBOARD
        elif kind == 'LOCAL_POSITION_NED' and self.last_heartbeat:
            self.position = msg
            self.last_position = now
        elif kind == 'COMMAND_ACK' and self.pending and msg.command == self.pending[0]:
            if msg.result == M.MAV_RESULT_ACCEPTED:
                self.pending = None
            elif msg.result != M.MAV_RESULT_IN_PROGRESS:
                raise RuntimeError(f'Command {msg.command}: {M.enums["MAV_RESULT"][msg.result].name}')

    def heartbeat(self):
        self.link.mav.heartbeat_send(M.MAV_TYPE_GCS, M.MAV_AUTOPILOT_INVALID, 0, 0, M.MAV_STATE_ACTIVE)

    def command(self, command, *params):
        self.pending = command, time.monotonic()
        self.link.mav.command_long_send(self.system, self.component, command, 0,
                                        *params, *([0.] * (7 - len(params))))

    def enter_offboard(self):
        self.command(M.MAV_CMD_DO_SET_MODE, M.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                     mavutil.PX4_CUSTOM_MAIN_MODE_OFFBOARD)

    def arm(self):
        self.command(M.MAV_CMD_COMPONENT_ARM_DISARM, 1)

    def land(self):
        nan = float('nan')
        self.command(M.MAV_CMD_NAV_LAND, 0, 0, 0, nan, nan, nan, nan)

    def send_target(self, boot_ms, x, y, z, yaw):
        self.link.mav.set_position_target_local_ned_send(
            boot_ms, self.system, self.component, M.MAV_FRAME_LOCAL_NED,
            0x9f8, x, y, z, 0, 0, 0, 0, 0, 0, yaw, 0)
