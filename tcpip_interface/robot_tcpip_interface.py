import socket
import threading
from .stream_packetiser import StreamPacketiser
from .packet_defs import *
import wx


class RobotTCPIPInterface:

  HOST = "192.168.4.1"  # The server's hostname or IP address
  PORT = 16523  # The port used by the server

  CON_STATE_DISCONNECTED = 0
  CON_STATE_CONNECTING = 1
  CON_STATE_CONNECTED = 2
  CON_STATE_FAILED = 3

  MODE_STANDBY = 1
  MODE_CALIBRATION = 2
  MODE_MANUAL = 3
  MODE_LOOK = 4
  MODE_WALK = 5

  def __init__(self, main_window):
    self.packetiser = StreamPacketiser()
    # self.connected = False
    self.connection_state = self.CON_STATE_DISCONNECTED
    self.socket = None
    self.main_window = main_window

    self.decoder_thread = None
    self.decoder_shutdown = threading.Event()

    self.robot_state = None
    self.robot_state_mutex = threading.Lock()

    self.i_am_alive_received = threading.Event()

  def connect(self):

    if self.connection_state in [self.CON_STATE_CONNECTED, self.CON_STATE_CONNECTING]:
      print("Error, attempting to connect to robot when the connection is connecting or already connected.")
      return False

    # if the decoder thread exist joint it here to handle the
    # case where a connection failed so the thread has completed running
    # but was not joined by a disconnect function call
    if self.decoder_thread:
      self.decoder_thread.join()

    # create and start the decoder thread which will attempt to connect to the
    # robot and terminate if it fails.
    self.decoder_thread = threading.Thread(target=self.decoder_thread_entry)
    self.connection_state = self.CON_STATE_CONNECTING
    self.main_window.set_connection_state(self.CON_STATE_CONNECTING)
    self.decoder_thread.start()

    return True

  def disconnect(self):
    self.decoder_shutdown.set()
    if self.decoder_thread:
      self.decoder_thread.join()

  def send_packet(self, packet):
    serialised_packet = packet.serialise()
    print("Sending packet: " + ''.join("{:02x} ".format(x) for x in serialised_packet))
    encapsulated_data = self.packetiser.encapsulate_packet(serialised_packet)
    self.socket.sendall(encapsulated_data)

  def decoder_thread_entry(self):

    timeout_count = 0

    # attempt to open socket to the robot
    try:
      self.socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
      self.socket.settimeout(1.0)
      self.socket.connect((self.HOST, self.PORT))

      self.send_packet(TCGetRobotInfoPacket())
    except socket.timeout as e:
      print("Failed to connect to robot: %s" % e)
      self.connection_state = self.CON_STATE_FAILED
      wx.CallAfter(self.main_window.set_connection_state, self.CON_STATE_FAILED)
      return
    except OSError as e:
      print("Failed to connect to robot: %s" % e)
      self.connection_state = self.CON_STATE_FAILED
      wx.CallAfter(self.main_window.set_connection_state, self.CON_STATE_FAILED)
      return

    self.connection_state = self.CON_STATE_CONNECTED
    wx.CallAfter(self.main_window.set_connection_state, self.CON_STATE_CONNECTED)

    while not self.decoder_shutdown.is_set():
      # read socket
      try:
        new_data = self.socket.recv(1024)

        if len(new_data) == 0:
          print("self.socket.recv returned zero length")
          break

        # if some data was received then packetise it and process packets
        new_packets = self.packetiser.process_input(new_data, return_garbage=True)
        for i, packet in enumerate(new_packets):
          if packet[0] == 'Packet':
            decoded_packet = BasePacket.deserialise(packet[1])
            packet_handled = False

            if isinstance(decoded_packet, TMIRobotInfoPacket):
              print("Robot info! packet received")
              wx.CallAfter(self.main_window.handle_robot_info, decoded_packet)
              packet_handled = True

            elif isinstance(decoded_packet, TMHouseKeepingPacket):
              print(decoded_packet)
              wx.CallAfter(self.main_window.update_hk_tm, decoded_packet)
              packet_handled = True

            elif isinstance(decoded_packet, TMRobotStatePacket):
              self.robot_state_mutex.acquire()
              self.robot_state = decoded_packet
              self.robot_state_mutex.release()
              packet_handled = True

            if not packet_handled:
              hex_str = ' '.join("{:02x}".format(x) for x in packet[1])
              print("Received raw packet [%s]" % hex_str)
              if decoded_packet is None:
                print("Failed to decode")
              else:
                print("Decoded to: %s" % str(decoded_packet))

          elif packet[0] == 'Garbage':
            hex_str = ''.join("{:02x}".format(x) for x in packet[1])
            print("Received garbase [%s]" % hex_str)

      except socket.timeout:
        print("socket timeout exception")
        timeout_count += 1
        if timeout_count >= 2:
          break
      except ConnectionAbortedError as e:
        print("ConnectionAbortedError: %s" % e)
        break

    # clear the decode_shutdown event in case that was the reason for the loop finishing
    self.decoder_shutdown.clear()
    self.connection_state = self.CON_STATE_DISCONNECTED
    self.socket.close()
    wx.CallAfter(self.main_window.set_connection_state, self.CON_STATE_DISCONNECTED)

  def is_connected(self):
    return self.connection_state == self.CON_STATE_CONNECTED
