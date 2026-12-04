#include <Arduino.h>
#include <stdlib.h>
#include "MX1508_motor.h"
#include "Ir_Sensor.h"
#include "pid.h"

float kp = 0.05;
float ki = 0.001;
float kd = 0.001;
int base_speed = 150;
uint8_t ir_pins[8] = {12,13,14,15,16,17,18,29};

MX1508_motor left_motor(18, 19);
MX1508_motor right_motor(23, 32);
IrSensor ir_array(ir_pins);
Pid pid(3500,3500,kp,ki,kd);


void setup() {
  Serial.begin(115200);
  left_motor.begin();
  right_motor.begin();
  ir_array.callibrate();
}

void loop() {

  int position = ir_array.read_position();
  int signal = pid.compute_signal(position);
  
  int right_speed=base_speed+signal;
  int left_speed=base_speed-signal;

  left_motor.move(right_speed);
  right_motor.move(left_speed);
}
