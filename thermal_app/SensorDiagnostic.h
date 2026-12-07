#pragma once

enum class SensorStage : int {
   Ready, Starting, NoAck, ReadCalibration, InvalidCalibration, SetRate,
   ReadFrame, Ambient, Subpages, InvalidPixels
};

inline const char* sensorStageLabel(SensorStage stage) {
   switch (stage) {
      case SensorStage::Ready: return "OK";
      case SensorStage::Starting: return "Starting";
      case SensorStage::NoAck: return "I2C 0x33 no reply";
      case SensorStage::ReadCalibration: return "EEPROM read";
      case SensorStage::InvalidCalibration: return "EEPROM calibration";
      case SensorStage::SetRate: return "Sensor refresh rate";
      case SensorStage::ReadFrame: return "Sensor frame read";
      case SensorStage::Ambient: return "Invalid ambient data";
      case SensorStage::Subpages: return "Missing subpage mask";
      case SensorStage::InvalidPixels: return "Invalid sensor pixels";
   }
   return "Unknown";
}
