#include "pid.h"

/* 速度环：输入为转速误差（rpm），输出为 C620 电流指令（raw，±16384 对应 ±20A）
 * 使用显式采样周期 dt：integral += error * dt，单位换算清楚，换控制频率只需改 dt。
 */
static float PID_Clamp(float value,float min,float max)
{
	if(value>max) return max;
	if(value<min) return min;
	return value;
}

void PID_Reset(PID *pid)
{
	pid->integral=0.0f;
	pid->last_error=0.0f;
	pid->last_actual=0.0f;
	pid->output=0.0f;
	pid->first_run=1;
}

void PID_Init(PID *pid,float Kp,float Ki,float Kd)
{
	pid->Kp=Kp;
	pid->Ki=Ki;
	pid->Kd=Kd;
	pid->dt=0.001f;				/* 默认 1kHz */
	pid->out_min=-1.0e9f;		/* 未设置限幅前给一个足够大的默认范围 */
	pid->out_max= 1.0e9f;
	PID_Reset(pid);
}

void PID_SetSampleTime(PID *pid,float dt)
{
	if(dt>0.0f) pid->dt=dt;
}

void PID_SetOutputLimit(PID *pid,float out_min,float out_max)
{
	if(out_min>out_max){
		float tmp=out_min;
		out_min=out_max;
		out_max=tmp;
	}
	pid->out_min=out_min;
	pid->out_max=out_max;
}

float PID_Update(PID *pid,float setpoint,float measured)
{
	float error=setpoint-measured;
	float dt=pid->dt;
	float p=pid->Kp*error;
	float d=0.0f;
	float old_integral=pid->integral;
	float new_integral;
	float i_term;
	float output;

	/* 微分先对测量值求，避免目标值突变时的微分冲击 */
	if(pid->first_run){
		pid->last_actual=measured;
		pid->first_run=0;
	}else if(dt>0.0f){
		d=-pid->Kd*(measured-pid->last_actual)/dt;
	}

	/* 积分项本身限制在输出范围内，防止积分状态无限增大 */
	new_integral=old_integral+error*dt;
	if(pid->Ki>0.0f){
		float integral_min=pid->out_min/pid->Ki;
		float integral_max=pid->out_max/pid->Ki;
		new_integral=PID_Clamp(new_integral,integral_min,integral_max);
		i_term=pid->Ki*new_integral;
	}else{
		new_integral=0.0f;
		i_term=0.0f;
	}
	output=p+i_term+d;

	/* 条件积分抗饱和：
	 * 输出已经顶到上限且误差仍为正（还在要求更大输出）时，撤销本次积分；
	 * 下限同理。这样电机堵转/起动饱和时积分不会越积越大，退饱和后不会猛冲。
	 */
	if(output>pid->out_max){
		if(error>0.0f && pid->Ki>0.0f){
			new_integral=old_integral;
			output=p+pid->Ki*new_integral+d;
		}
		if(output>pid->out_max) output=pid->out_max;
	}else if(output<pid->out_min){
		if(error<0.0f && pid->Ki>0.0f){
			new_integral=old_integral;
			output=p+pid->Ki*new_integral+d;
		}
		if(output<pid->out_min) output=pid->out_min;
	}

	pid->integral=new_integral;
	pid->last_error=error;
	pid->last_actual=measured;
	pid->output=output;
	return output;
}
