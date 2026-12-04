#include<QTRSensors.h>

#ifndef ir_sensor
#define ir_sensor
class IrSensor{
    private:
        uint8_t  sensor_pins[8];
        QTRSensors qtr;
    public:
        IrSensor(uint8_t sensor_pins[8]);
        void callibrate();
        uint16_t read_position();
        void read_into_array(uint16_t* sensor_values);
};

#endif