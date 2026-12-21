#ifndef __PID_H
#define __PID_H

#include <stdint.h>

/* 并联式位置型 PID（浮点，适合 Cortex-M4F 单精度 FPU）
 *   integral  : 误差对时间的积分，单位 = 误差单位 * 秒
 *   Ki        : 输出单位 / (误差单位 * 秒)
 *   dt        : 采样周期（秒），本项目速度环为 1ms
 */
typedef struct{
	float Kp,Ki,Kd;
	float integral;		/* ∫error dt */
	float last_error;
	float last_actual;	/* 用于对测量值求微分的上一次反馈 */
	float dt;			/* 采样周期，秒 */
	float out_min, out_max;	/* 输出限幅 */
	float output;		/* 最近一次限幅后的输出，便于调试观察 */
	uint8_t first_run;
}PID;

void PID_Init(PID *pid,float Kp,float Ki,float Kd);
void PID_SetSampleTime(PID *pid,float dt);
void PID_SetOutputLimit(PID *pid,float out_min,float out_max);
void PID_Reset(PID *pid);
float PID_Update(PID *pid,float setpoint,float measured);

#endif
