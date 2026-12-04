#include "Ir_Sensor.h"
#include <Arduino.h>

IrSensor::IrSensor(uint8_t sensor_pins[8]){
  memcpy(this->sensor_pins,sensor_pins,sizeof(this->sensor_pins));
  qtr.setTypeRC();
  qtr.setSensorPins(this->sensor_pins,8);//
  qtr.setTimeout(2500);
}

void IrSensor::callibrate(){
  Serial.println("Calibrating QTR-8RC... Move sensors over black line and white surface.");
  for (uint16_t i = 0; i < 200; i++) {
    qtr.calibrate();
    delay(20);
  }
  Serial.println("Calibration done!");
}


uint16_t IrSensor::read_position(){
  uint16_t sensor_values[8];
  uint16_t position = qtr.readLineBlack(sensor_values);
  return position;
}

void IrSensor::read_into_array(uint16_t* sensor_values){
  qtr.readLineBlack(sensor_values);
}
