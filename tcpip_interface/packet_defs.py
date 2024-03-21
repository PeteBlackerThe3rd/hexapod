import struct
import numpy as np


class BasePacket:

  PROTOCOL_ID = 0xF2
  TC_ID = 0x01
  TM_ID = 0x02

  def __init__(self):
    pass

  def serialise_header(self, direction, packet_id, payload):
    header = struct.pack("<BBBH", self.PROTOCOL_ID, direction, packet_id, len(payload) + 5)
    # print("Serialising header with dir[%d] id[%0x02X] payload_len(%d)" % (direction, packet_id, len(payload)))
    packet = header + bytes(payload)
    # print("packet length %d bytes" % len(packet))
    return packet

  @classmethod
  def matches(cls, direction, packet_id):
    return False

  @classmethod
  def deserialise(cls, buffer):

    if len(buffer) < 5:
      print("Failed to deserialise, buffer shorter than 5 bytes")
      return None

    prot_id, direction, pack_id, length = struct.unpack("<BBBH", buffer[:5])
    if prot_id != cls.PROTOCOL_ID:
      print("Failed to deserialise, protocol ID [0x%02X] is invalid" % prot_id)
      return None

    if direction not in [cls.TC_ID, cls.TM_ID]:
      print("Failed to deserialise, direction ID [0x%02X] is invalid" % direction)
      return None

    if length != len(buffer):
      print("Failed to deserialise, encoded length %d does not match buffer length %d" % (length, len(buffer)))
      return None

    # find a matching concrete packet class to this buffer
    for PacketClass in cls.__subclasses__():
      if PacketClass.matches(direction, pack_id):
        return PacketClass.deserialise(buffer[5:])

    print("Failed to find a packet class matching packet_id:0x%02F" % pack_id)
    return None


class TCGetRobotInfoPacket(BasePacket):

  PACKET_ID = 0x10

  def __init__(self):
    pass

  @classmethod
  def matches(cls, direction, packet_id):
    return direction == cls.TC_ID and packet_id == cls.PACKET_ID

  def serialise(self):
    return self.serialise_header(self.TC_ID, self.PACKET_ID, [])

  @classmethod
  def deserialise(cls, buffer):
    if len(buffer) == 0:
      return TCGetRobotInfoPacket()
    else:
      print("Failed to deserialise 'TCGetRobotInfoPacket' TC, payload not zero length")
      return None


class TCSetModePacket(BasePacket):

  PACKET_ID = 0xA3

  def __init__(self, mode):
    self.mode = mode

  @classmethod
  def matches(cls, direction, packet_id):
    return direction == cls.TC_ID and packet_id == cls.PACKET_ID

  def serialise(self):
    buffer = struct.pack("<B", self.mode)
    return self.serialise_header(self.TC_ID, self.PACKET_ID, buffer)

  @classmethod
  def deserialise(cls, buffer):
    if len(buffer) == 1:
      mode = struct.unpack("<B", buffer)
      return TCSetModePacket(mode)
    else:
      print("Failed to deserialise TCSetModePacket, payload length not 1 bytes")
      return None


class TCSetCalibrationStepPacket(BasePacket):

  PACKET_ID = 0xA4
  CAL_TYPE_NONE = 0
  CAL_TYPE_PASSIVE_MEASURE = 1
  CAL_TYPE_ACTIVE_RANGE = 2
  CAL_TYPE_ACTIVE_SWEEP = 3

  def __init__(self, cal_type, joint_id, angle_1_deg=0, angle_2_deg=0):
    self.cal_type = cal_type
    self.joint_id = joint_id
    self.angle_1_deg = angle_1_deg
    self.angle_2_deg = angle_2_deg

  @classmethod
  def matches(cls, direction, packet_id):
    return direction == cls.TC_ID and packet_id == cls.PACKET_ID

  def serialise(self):
    angle_1_micro_rads = np.radians(self.angle_1_deg) * 1000.0
    angle_2_micro_rads = np.radians(self.angle_2_deg) * 1000.0
    buffer = struct.pack("<BBhh", self.cal_type, self.joint_id, angle_1_micro_rads, angle_2_micro_rads)
    return self.serialise_header(self.TC_ID, self.PACKET_ID, buffer)

  @classmethod
  def deserialise(cls, buffer):
    if len(buffer) == 6:
      cal_type, joint_id, angle_1_micro_rads, angle_2_micro_rads = struct.unpack("<BBhh", buffer)
      angle_1_deg = np.degrees(angle_1_micro_rads / 1000.0)
      angle_2_deg = np.degrees(angle_2_micro_rads / 1000.0)
      return TCSetCalibrationStepPacket(cal_type, joint_id, angle_1_deg, angle_2_deg)
    else:
      print("Failed to deserialise TCManualJointPositionPacket, payload length not 4 bytes")
      return None


class TCManualJointPositionPacket(BasePacket):

  PACKET_ID = 0xA0

  def __init__(self, jointIdx, driveType, position):
    self.joint_idx = jointIdx
    self.drive_type = driveType
    self.position = position

  @classmethod
  def matches(cls, direction, packet_id):
    return direction == cls.TC_ID and packet_id == cls.PACKET_ID

  def serialise(self):
    buffer = struct.pack("<BBh", self.joint_idx, self.drive_type, self.position)
    return self.serialise_header(self.TC_ID, self.PACKET_ID, buffer)

  @classmethod
  def deserialise(cls, buffer):
    if len(buffer) == 4:
      joint_idx, drive_type, position = struct.unpack("<BBh", buffer)
      return TCManualJointPositionPacket(joint_idx, drive_type, position)
    else:
      print("Failed to deserialise TCManualJointPositionPacket, payload length not 4 bytes")
      return None


class TMIRobotInfoPacket(BasePacket):

  PACKET_ID = 0x11

  def __init__(self):
    self.robot_label = ""
    self.fw_version = [0, 0, 0]

  @classmethod
  def matches(cls, direction, packet_id):
    return direction == cls.TM_ID and packet_id == cls.PACKET_ID

  def __str__(self):
    desc = "Robot Info Packet: "
    desc += "Robot Label: %s " % self.robot_label
    desc += "FW version %d.%d.%d " % (self.fw_version[0], self.fw_version[1], self.fw_version[2])
    return desc

  def serialise(self):

    payload = bytearray([0] * 30)
    for char in self.robot_label[:30]:
      payload[0] = ord(char)
    payload.extend(struct.pack("<BBB", self.fw_version[0], self.fw_version[1], self.fw_version[2]))
    return self.serialise_header(self.TC_ID, self.PACKET_ID, payload)

  @classmethod
  def deserialise(cls, buffer):
    if len(buffer) == 33:
      packet = TMIRobotInfoPacket()
      packet.robot_label = buffer[:30].decode("utf-8")
      packet.fw_version = struct.unpack("<BBB", buffer[30:33])
      return packet
    else:
      print("Failed to deserialise TMIRobotInfoPacket TM, payload not zero length")
      return None


class TMHouseKeepingPacket(BasePacket):

  PACKET_ID = 0x12

  FLAG_LABELS = ["Motors On", "nvs Init Failure", "No Calibration Loaded"]

  def __init__(self):
    self.sequence_id = 0
    self.mode = 0
    self.socket_connection_count = 0
    self.flags = [False] * 32
    self.voltage100thVolt = 0

  def __str__(self):
    desc = "House Keeping Packet: "
    desc += "SeqId: %d " % self.sequence_id
    desc += "Mode: %d (%s)" % (self.mode, ["--", "Standby", "Calibration", "Manual", "Look", "Walk"][self.mode])
    desc += "Connections: %d " % self.socket_connection_count
    desc += "Flags: \n"
    for idx, label in enumerate(self.FLAG_LABELS):
      desc += "  [%s] %s\n" % (label, self.flags[idx])
    # desc += "Motors On " if self.motors_on == 1 else "Motors Off "
    desc += "Battery Voltage %.2f v" % (self.voltage100thVolt * 0.01)
    return desc

  @classmethod
  def matches(cls, direction, packet_id):
    return direction == cls.TM_ID and packet_id == cls.PACKET_ID

  def serialise(self):
    flags_value = 0
    for idx, flag in enumerate(self.flags):
      if flag:
        flags_value = flags_value | (0x1 << idx)
    return self.serialise_header(self.TC_ID, self.PACKET_ID,
                                 struct.pack("<HBBIH",
                                             self.sequence_id,
                                             self.mode,
                                             self.socket_connection_count,
                                             flags_value,
                                             self.voltage100thVolt))

  @classmethod
  def deserialise(cls, buffer):
    if len(buffer) == 10:
      hk_packet = TMHouseKeepingPacket()
      hk_packet.sequence_id, hk_packet.mode, hk_packet.socket_connection_count, \
      flags_value, hk_packet.voltage100thVolt = \
        struct.unpack("<HBBIH", buffer)

      print("Decoding flags from 0x%032X\n" % flags_value)
      for idx in range(32):
        hk_packet.flags[idx] = (flags_value >> idx) & 0x1 == 0x1

      return hk_packet
    else:
      print("Failed to deserialise House Keeping TM, payload not 6 bytes in length")
      return None


class JointState:

  def __init__(self):
    self.raw_feedback = 0
    self.feedback_angle_mrads = 0
    self.current_mA = 0
    self.drive_duty_cycle = 0
    self.goal_angle_mrads = 0


class TMRobotStatePacket(BasePacket):

  PACKET_ID = 0x13

  def __init__(self):
    self.joint_states = []
    for _ in range(18):
      self.joint_states.append(JointState())

  def __str__(self):
    desc = "RobotState Packet: "
    desc += "J0 angle: %f rads" % (self.joint_states[2].feedback_angle_mrads / 1000.0)
    return desc

  @classmethod
  def matches(cls, direction, packet_id):
    return direction == cls.TM_ID and packet_id == cls.PACKET_ID

  def serialise(self):
    buffer = bytearray()
    for joint_state in self.joint_states:
      buffer.extend(struct.pack("<HhHHh",
                                joint_state.raw_feedback,
                                joint_state.feedback_angle_mrads,
                                joint_state.current_mA,
                                joint_state.drive_duty_cycle,
                                joint_state.goal_angle_mrads))
    return self.serialise_header(self.TC_ID, self.PACKET_ID, buffer)

  @classmethod
  def deserialise(cls, buffer):
    if len(buffer) == 180:
      rs_packet = TMRobotStatePacket()
      for j in range(18):
        (rs_packet.joint_states[j].raw_feedback,
         rs_packet.joint_states[j].feedback_angle_mrads,
         rs_packet.joint_states[j].current_mA,
         rs_packet.joint_states[j].drive_duty_cycle,
         rs_packet.joint_states[j].goal_angle_mrads) = struct.unpack("<HhHHh", buffer[j*10:j*10+10])

      return rs_packet
    else:
      print("Failed to deserialise House Keeping TM, payload not 6 bytes in length")
      return None
