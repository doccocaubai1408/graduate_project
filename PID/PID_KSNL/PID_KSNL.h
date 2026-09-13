#ifndef PID_KSNL_H
#define PID_KSNL_H

struct PID_mixer_motor
{
	float M1;
	float M2;
	float M3;
	float M4;
};
enum Axis 
{
	ROLL,
	PITCH,
	YAW
};
struct PID_output
{
	float out_roll;
	float out_pitch;
	float out_yaw;
};
class PID_KSNL 
{
	///////////
	public:
	PID_KSNL(); 
	///
	
	void PID_parameters(Axis  axis, float Kp,float Ki,float Kd);
	
	//sensor
	void PID_sensor_input (int throttle ,float roll, float pitch, float yaw);
	
	// setpoint 
	void PID_setpoint(float hope_roll, float hope_pitch, float hope_yaw);
	// PID+Mixer 
	PID_mixer_motor PID_caculator();
	
	/////////////
	private: 
	// Sensor
    float roll_now;
    float pitch_now;
    float yaw_now;
	int throttle_input; 


    // Setpoint
    float roll_target;
    float pitch_target;
    float yaw_target;


    // Roll PID
    float roll_Kp;
    float roll_Ki;
    float roll_Kd;


    // Pitch PID
    float pitch_Kp;
    float pitch_Ki;
    float pitch_Kd;


    // Yaw PID
    float yaw_Kp;
    float yaw_Ki;
    float yaw_Kd;


    // Integral
    float roll_integral;
    float pitch_integral;
    float yaw_integral;

	//output
	float output_roll ;
	float output_pitch ;
	float output_yaw ;
    // Previous error
    float roll_previous_error;
    float pitch_previous_error;
    float yaw_previous_error;
	
	PID_output pid_out();

};


#endif