#include "comms_thread.hpp"
#include "robot_hw_interface.hpp"
#include "configuration.hpp"

#define MAJOR_VERSION 0
#define MINOR_VERSION 1
#define REVISION_NUMBER 1 

CommsThread* commsThread;
RobotHWInterface* robotHWInterface;
RobotConfig* robotConfig;

uint32_t lastHKTMTime = 0;
uint16_t lastHKSeqId = 0;

uint32_t lastRSTMTime = 0;
uint16_t lastRSSeaId = 0;
//uint32_t lastMotorTMTime = 0;

void setup()
{
  Serial.begin(115200);
  Serial.println("\n[*] Creating AP");
  commsThread = new CommsThread;
  robotHWInterface = new RobotHWInterface;
  robotConfig = new RobotConfig(robotHWInterface);

  //robotConfig->writeStoredConfig();

  robotConfig->readStoredConfig();
}

void loop()
{
  //Serial.println("Something to stop core#1 watchdog triggering");
  delay(10);

  while (commsThread->getPacketRxQueueSize() > 0) {
    BasePacketPtr packet = commsThread->popPacket();
    Serial.print("Handling: ");
    Serial.println(packet->toString().c_str());

    if (packet->getId() == TCGetRobotInfoPacket::packetId) {
      auto getRobotInfoPacket = std::static_pointer_cast<TCGetRobotInfoPacket>(packet);
      Serial.println("Handling get robot info packet");

      BasePacketPtr robotInfo(new TMRobotInfoPacket(robotConfig->getDescription(), 
                                                    MAJOR_VERSION, MINOR_VERSION, REVISION_NUMBER));
      commsThread->sendPacket(robotInfo);
    }

    if (packet->getId() == TCManualJointPositionPacket::packetId) {
      auto manualJointPositionPacket = std::static_pointer_cast<TCManualJointPositionPacket>(packet);
      Serial.println("Handling manual joint position packet");
      Serial.println(manualJointPositionPacket->toString().c_str());
    }

    if (packet->getId() == TCWriteRobotConfig::packetId) {
      auto writeRobotConfig = std::static_pointer_cast<TCWriteRobotConfig>(packet);
      Serial.println("Handling TCWriteRobotConfig packet");
      robotConfig->setFromPacket(writeRobotConfig);
    }
  }

  // if the socket is connected then check if telemetry needs sending
  if (commsThread->socketConected()) {
    
    uint32_t timeNow = millis();
    
    // if more than 1 second has passed since the last 
    if (timeNow - lastHKTMTime > 1000) {
      lastHKTMTime = timeNow;

      //robotInterface->readJointStates();

      auto hkPacket = new TMHouseKeepingPacket(++lastHKSeqId);
      hkPacket->socketConnectionCount = 5;

      hkPacket->flags = 0;
      if (robotHWInterface->motorState == RobotHWInterface::MotorState::On)
        hkPacket->flags |= 0x1;
      if (!robotConfig->getNVSFlashInitialised())
        hkPacket->flags |= 0x2;
      if (!robotConfig->getConfigurationLoaded())
        hkPacket->flags |= 0x4;

      // Serial.print("Sending flags: 0x");
      // Serial.print(hkPacket->flags, HEX);
      // Serial.print("\n");

      hkPacket->batteryVoltage100thsVolt = robotHWInterface->jointStates[0].rawFeedback; 

      commsThread->sendPacket(BasePacketPtr(hkPacket));
    }

    if (timeNow - lastRSTMTime > 500) {
      lastRSTMTime = timeNow;

      robotHWInterface->readJointStates();

      auto robotStatePacket = new TMRobotStatePacket(robotHWInterface->jointStates);
      commsThread->sendPacket(BasePacketPtr(robotStatePacket));
    }
  }
}
