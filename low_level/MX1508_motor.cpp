#include "MX1508_motor.h"

MX1508_motor::MX1508_motor(uint8_t p_a,uint8_t p_b):pin_a(p_a),pin_b(p_b){}

void MX1508_motor::begin(){
    pinMode(pin_a,OUTPUT);
    pinMode(pin_b,OUTPUT);
    coast();
}

void MX1508_motor::move(int speed){
    speed = constrain(speed,-255,255);

    if (speed > 0)
    {
      analogWrite(pin_a,(uint8_t)speed);
      analogWrite(pin_b,0);
      
    }
    else if(speed < 0)
    {
      analogWrite(pin_a,0);
      analogWrite(pin_b,(uint8_t) abs(speed));
    }
    else
    {
      coast();
    }
}

void MX1508_motor::coast()
{
    analogWrite(pin_a,0);
    analogWrite(pin_b,0); 
}

void MX1508_motor::brake()
{
    analogWrite(pin_a,255);
    analogWrite(pin_b,255);
}