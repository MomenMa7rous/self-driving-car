#include "pid.h"
#define TARGET_DEADBAND 0.01f

Pid::Pid(float target, float start,
         float kp, float ki, float kd,
         float antiwindup_clamp,
         float overall_clamp, float dt_ms)
    : kp(kp),
      ki(ki),
      kd(kd),
      target(target),
      start(start),
      antiwindup_clamp(antiwindup_clamp),
      overall_clamp(overall_clamp),
      dt(dt_ms*1e-3)
{
    error = target - start;
    previous_error = error;
}

float Pid::compute_signal(float current_state)
{
    if (fabsf(target-current_state) <= TARGET_DEADBAND)
    {
        reset();
        return 0.0f;
    }


    error = target - current_state;

    // Proportional term
    p = kp * error;


    // Integral term
    i += ki * error * dt;

    // Integral anti-windup clamp
    if (antiwindup_clamp >= 0.0f)
    {
        i = constrain(
            i,
            -fabsf(antiwindup_clamp),
            fabsf(antiwindup_clamp));
    }

    // Derivative of error
    d = kd * (error - previous_error) / dt;

    previous_error = error;

    // Combine PID terms
    float output = p + i + d;

    // Output clamp
    if (overall_clamp >= 0.0f)
    {
        output = constrain(
            output,
            -fabsf(overall_clamp),
            fabsf(overall_clamp));
    }

    return output;
}

void Pid::set_kp(float value)
{
    if (value >= 0.0f)
        kp = value;
}

void Pid::set_ki(float value)
{
    if (value >= 0.0f)
        ki = value;
}

void Pid::set_kd(float value)
{
    if (value >= 0.0f)
        kd = value;
}

void Pid::set_target(float value)
{
    if (fabsf(value - target) > TARGET_DEADBAND)
    {
        target = value;
    }
}

void Pid::set_start(float value)
{
    start = value;
    reset();
}

void Pid::set_antiwindup_clamp(float value)
{
    antiwindup_clamp = value;
}

void Pid::set_overall_clamp(float value)
{
    overall_clamp = value;
}

void Pid::reset()
{
    error = 0.0f;
    previous_error = 0.0f;
 
    p = 0.0f;
    i = 0.0f;
    d = 0.0f;
}