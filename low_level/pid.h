#ifndef PID_H
#define PID_H
#include <Arduino.h>

class Pid
{
private:
    float p = 0.0f;
    float i = 0.0f;
    float d = 0.0f;

    float error = 0.0f;
    float previous_error = 0.0f;

public:
    float kp = 0.0f;
    float ki = 0.0f;
    float kd = 0.0f;

    float target = 0.0f;
    float start = 0.0f;

    float antiwindup_clamp = 55.0f;
    float overall_clamp = 255.0f;

    float dt = 0.0;

    Pid(float target, float start,
        float kp, float ki, float kd,
        float antiwindup_clamp = 55.0f,
        float overall_clamp = 255.0f,
        float dt_ms = 5);

    float compute_signal(float current_state);

    void set_kp(float kp);
    void set_ki(float ki);
    void set_kd(float kd);

    void set_target(float target);
    void set_start(float start);

    void set_antiwindup_clamp(float value);
    void set_overall_clamp(float value);

    void reset();
};

#endif