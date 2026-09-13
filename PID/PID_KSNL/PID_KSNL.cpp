#include "PID_KSNL.h"
#include <Arduino.h>

PID_KSNL::PID_KSNL()
{
    // Sensor
    roll_now = 0.0f;
    pitch_now = 0.0f;
    yaw_now = 0.0f;
    throttle_input = 0;

    // Setpoint
    roll_target = 0.0f;
    pitch_target = 0.0f;
    yaw_target = 0.0f;

    // Roll PID
    roll_Kp = 0.0f;
    roll_Ki = 0.0f;
    roll_Kd = 0.0f;

    // Pitch PID
    pitch_Kp = 0.0f;
    pitch_Ki = 0.0f;
    pitch_Kd = 0.0f;

    // Yaw PID
    yaw_Kp = 0.0f;
    yaw_Ki = 0.0f;
    yaw_Kd = 0.0f;

    // Integral
    roll_integral = 0.0f;
    pitch_integral = 0.0f;
    yaw_integral = 0.0f;

    // Previous error
    roll_previous_error = 0.0f;
    pitch_previous_error = 0.0f;
    yaw_previous_error = 0.0f;

    // Output
    output_roll = 0.0f;
    output_pitch = 0.0f;
    output_yaw = 0.0f;
}

void PID_KSNL::PID_parameters(Axis axis, float Kp, float Ki, float Kd)
{
    if (axis == ROLL)
    {
        roll_Kp = Kp;
        roll_Ki = Ki;
        roll_Kd = Kd;
    }
    else if (axis == PITCH)
    {
        pitch_Kp = Kp;
        pitch_Ki = Ki;
        pitch_Kd = Kd;
    }
    else if (axis == YAW)
    {
        yaw_Kp = Kp;
        yaw_Ki = Ki;
        yaw_Kd = Kd;
    }
}

// Sensor input
void PID_KSNL::PID_sensor_input(int throttle, float roll, float pitch, float yaw)
{
    throttle_input = throttle;

    roll_now = roll;
    pitch_now = pitch;
    yaw_now = yaw;
}

// Setpoint
void PID_KSNL::PID_setpoint(float hope_roll, float hope_pitch, float hope_yaw)
{
    roll_target = hope_roll;
    pitch_target = hope_pitch;
    yaw_target = hope_yaw;
}

// PID output
PID_output PID_KSNL::pid_out()
{
    PID_output pid;
	

    // ================= ROLL =================
    float error_roll;
    float P_roll, I_roll, D_roll;

    error_roll = roll_target - roll_now;

    P_roll = roll_Kp * error_roll;

    roll_integral += roll_Ki * error_roll;
    I_roll = roll_integral;

    D_roll = roll_Kd * (error_roll - roll_previous_error);

    roll_previous_error = error_roll;

    output_roll = P_roll + I_roll + D_roll;

    pid.out_roll = output_roll;
	if(pid.out_roll>400)
	{
		pid.out_roll=400;
	} 
	else if(pid.out_roll<-400)
	{
		pid.out_roll=-400;
	}
    // ================= PITCH =================
    float error_pitch;
    float P_pitch, I_pitch, D_pitch;

    error_pitch = pitch_target - pitch_now;

    P_pitch = pitch_Kp * error_pitch;

    pitch_integral += pitch_Ki * error_pitch;
    I_pitch = pitch_integral;

    D_pitch = pitch_Kd * (error_pitch - pitch_previous_error);

    pitch_previous_error = error_pitch;

    output_pitch = P_pitch + I_pitch + D_pitch;

    pid.out_pitch = output_pitch;
		if(pid.out_pitch>400)
	{
		pid.out_pitch=400;
	} 
	else if(pid.out_pitch<-400)
	{
		pid.out_pitch=-400;
	}
    // ================= YAW =================
    float error_yaw;
    float P_yaw, I_yaw, D_yaw;

    error_yaw = yaw_target - yaw_now;

    P_yaw = yaw_Kp * error_yaw;

    yaw_integral += yaw_Ki * error_yaw;
    I_yaw = yaw_integral;

    D_yaw = yaw_Kd * (error_yaw - yaw_previous_error);

    yaw_previous_error = error_yaw;

    output_yaw = P_yaw + I_yaw + D_yaw;

    pid.out_yaw = output_yaw;
	if(pid.out_yaw >400)
	{
		pid.out_yaw =400;
	} 
	else if(pid.out_yaw <-400)
	{
		pid.out_yaw =-400;
	}
    return pid;
}

// PID + Mixer
PID_mixer_motor PID_KSNL::PID_caculator()
{
    PID_output pid = pid_out();

    PID_mixer_motor bldc;

    bldc.M1 = throttle_input - pid.out_pitch + pid.out_roll - pid.out_yaw;

    bldc.M2 = throttle_input - pid.out_pitch - pid.out_roll + pid.out_yaw;

    bldc.M3 = throttle_input + pid.out_pitch - pid.out_roll - pid.out_yaw;

    bldc.M4 = throttle_input + pid.out_pitch + pid.out_roll + pid.out_yaw;
	if (bldc.M1 < 1100) bldc.M1 = 1100;                                                //Keep the motors running.
    if (bldc.M2 < 1100) bldc.M2 = 1100;                                                //Keep the motors running.
    if (bldc.M3 < 1100) bldc.M3 = 1100;                                                //Keep the motors running.
    if (bldc.M4 < 1100) bldc.M4 = 1100;                                                //Keep the motors running.

    if (bldc.M1 > 2000)bldc.M1 = 2000;                                                 //Limit the esc-1 pulse to 2000us.
    if (bldc.M2 > 2000)bldc.M2 = 2000;                                                 //Limit the esc-2 pulse to 2000us.
    if (bldc.M3 > 2000)bldc.M3 = 2000;                                                 //Limit the esc-3 pulse to 2000us.
    if (bldc.M4 > 2000)bldc.M4 = 2000; 
    return bldc;
}
