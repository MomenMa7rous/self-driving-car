#include <Arduino.h>
#include <stdlib.h>
#include "MX1508_motor.h"
#include "Ir_Sensor.h"
#include "pid.h"
#include "Ultrasonic_HC_SR04.h"

float kp = 0.05;
float ki = 0.001;
float kd = 0.001;
int base_speed = 150;
uint8_t ir_pins[8] = {12,13,14,15,16,17,18,29};

MX1508_motor left_motor(18, 19);
MX1508_motor right_motor(23, 32);
HC_SR04 front_sensor(5, 16);
HC_SR04 right_sensor(17, 21);
HC_SR04 left_sensor(4, 34);
IrSensor ir_array(ir_pins);
Pid pid(3500,3500,kp,ki,kd);


void setup() {
  Serial.begin(115200);
  left_motor.begin();
  right_motor.begin();
  ir_array.callibrate();
  front_sensor.begin();
  right_sensor.begin();
  left_sensor.begin();
}

void loop() {

  int position = ir_array.read_position();
  int signal = pid.compute_signal(position);
  
  int right_speed=base_speed+signal;
  int left_speed=base_speed-signal;

  left_motor.move(right_speed);
  right_motor.move(left_speed);

  float front_distance = front_sensor.readDistanceCm();
  float right_distance = right_sensor.readDistanceCm();
  float left_distance = left_sensor.readDistanceCm();

  if (front_distance < 0)
  {
    Serial.println("Front: No obstacles detected");
  }
  else
  {
    Serial.println("Front distance ");
    Serial.println(front_distance, 2);
    Serial.println(" Cm");
  }

  if (right_distance < 0)
  {
    Serial.println("Right: No obstacles detected");
  }
  else
  {
    Serial.println("Right distance ");
    Serial.println(right_distance, 2);
    Serial.println(" Cm");
  }  

  if (left_distance < 0)
  {
    Serial.println("Left: No obstacles detected");
  }
  else
  {
    Serial.println("Left distance ");
    Serial.println(left_distance, 2);
    Serial.println(" Cm");
  }    
  delay(100);
}
