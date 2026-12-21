#ifndef __MOTOR_H
#define __MOTOR_H
#include "stm32f4xx_hal.h"

#define MODE_STOP 0		/* 停止：target_current=0 */
#define MODE_SPEED 1		/* 速度环：target_speed -> PID -> target_current */
#define MODE_POSITION 2	/* 位置环：target_angle -> 位置P -> target_speed -> 速度PID -> target_current */

/* 连续多久没有收到合法 CAN 反馈就判为反馈离线（TIM6 每 1ms 调用一次） */
#define MOTOR_FEEDBACK_TIMEOUT_MS 50u

typedef struct{
	/* 设定值 */
	int32_t target_angle;	/* 目标累计角度，8192 = 一圈 */
	int16_t target_speed;	/* 目标转速，rpm（速度模式给定；位置模式由位置环输出写入） */
	int16_t target_current;	/* 速度环输出，即发给 C620 的电流指令 raw（±16384 对应 ±20A） */

	/* 反馈值（全部来自 C620 的 CAN 反馈帧，大端） */
	int32_t total_angle;	/* 软件累计多圈角度；反馈离线期间保持，恢复后继续累计 */
	int16_t actual_speed;	/* 实际转速，rpm，有符号 */
	int32_t actual_angle;	/* 单圈机械角度 0~8191；反馈离线期间保持最后值 */
	int16_t actual_current;	/* 实际转矩电流反馈 raw，有符号 */
	int8_t temperature;		/* 电调温度，℃ */
	uint8_t feedback_online;	/* 1=最近 50ms 内收到合法反馈；0=离线/尚未收到 */
	uint16_t feedback_age_ms;	/* 距上一帧合法反馈的时间，ms */
	uint32_t rx_frames;		/* 收到的合法反馈帧计数 */
	uint32_t rx_errors;		/* ID 匹配但格式不合法的反馈帧计数 */

	int8_t mode;	/* MODE_STOP / MODE_SPEED / MODE_POSITION */
}Motor;


extern volatile Motor my_Motor;
void motor_Init(void);
void CAN_cmd_motor(void);
void Motor_FeedbackTick(void);


#endif
