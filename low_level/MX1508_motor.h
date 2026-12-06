#ifndef MX_1508
#define MX_1508
#include <Arduino.h>
#include <stdlib.h>

class MX1508_motor
{
  private:
    uint8_t pin_a;
    uint8_t pin_b;
  
  public:
    MX1508_motor(uint8_t p_a,uint8_t p_b);

  void begin();
  void move(int speed);
  void coast();
  void brake();
  
};
#endif