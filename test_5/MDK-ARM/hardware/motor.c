#include "stm32f4xx_hal.h"
#include "motor.h"
#include "can.h"
#include "string.h"

/* M3508 + C620：电调 ID=1 时，控制帧 0x200，反馈帧 0x201 */
#define MOTOR_CMD_STD_ID       0x200u
#define MOTOR_FEEDBACK_STD_ID  0x201u
#define MOTOR_ANGLE_LIMIT      8192

/* 整个结构体在 CAN 中断和 TIM6 中断之间共享，加 volatile 防止编译器缓存旧值 */
volatile Motor my_Motor;

/* 编码器累计角度用的上一帧角度，仅 CAN 回调访问 */
static int16_t s_last_angle = 0;
static uint8_t s_angle_inited = 0;

void motor_Init(void)
{
	memset((void *)&my_Motor, 0, sizeof(my_Motor));
	my_Motor.mode = MODE_STOP;
	s_last_angle = 0;
	s_angle_inited = 0;
}

/**
 * @brief  发送一帧 C620 电流控制指令
 * @note   StdId=0x200，8 字节 = 4 个 int16 大端电流指令；
 *         本工程只使用电调 ID1，所以电流放在 byte0~1，其余 3 个电机填 0。
 *         速度环算出的 target_current 单位就是 C620 raw 电流：±16384 <-> ±20A。
 */
void CAN_cmd_motor(void)
{
	uint8_t Tx_Datas[8] = {0};
	uint32_t Tx_Mailbox = 0;
	CAN_TxHeaderTypeDef TxHeader = {0};
	uint16_t raw_current = (uint16_t)my_Motor.target_current;

	TxHeader.StdId = MOTOR_CMD_STD_ID;
	TxHeader.ExtId = 0;
	TxHeader.IDE = CAN_ID_STD;
	TxHeader.RTR = CAN_RTR_DATA;
	TxHeader.DLC = 8;
	TxHeader.TransmitGlobalTime = DISABLE;

	Tx_Datas[0] = (uint8_t)(raw_current >> 8);		/* 高字节在前 */
	Tx_Datas[1] = (uint8_t)(raw_current & 0xFFu);	/* 低字节在后 */

	/* 三个发送邮箱都忙时 HAL 返回 HAL_BUSY，下一个 1ms 控制周期会再发，这里不阻塞等待 */
	(void)HAL_CAN_AddTxMessage(&hcan1, &TxHeader, Tx_Datas, &Tx_Mailbox);
}

/**
 * @brief  反馈超时检测，由 TIM6 每 1ms 调用一次
 * @note   超过 MOTOR_FEEDBACK_TIMEOUT_MS 没有合法反馈就判离线并清零速度/电流/温度；
 *         主控制循环看到 offline 会复位位置环和速度环 PID 并输出 0 电流。
 *         累计角度 total_angle 和编码器对齐状态保留，作为位置环的参考坐标；
 *         重新收到反馈后从上次角度继续累计，避免位置环因坐标清零而再次移动。
 */
void Motor_FeedbackTick(void)
{
	if(my_Motor.feedback_age_ms < 0xFFFFu){
		my_Motor.feedback_age_ms++;
	}
	if(my_Motor.feedback_online && my_Motor.feedback_age_ms >= MOTOR_FEEDBACK_TIMEOUT_MS){
		my_Motor.feedback_online = 0;
		my_Motor.actual_speed = 0;
		my_Motor.actual_current = 0;
		my_Motor.temperature = 0;
		/* 保留 actual_angle / total_angle / s_last_angle / s_angle_inited：
		 * 位置环需要连续的累计角度坐标，反馈恢复后不会把当前位置当作 0 重新运动 */
	}
}

/**
 * @brief  CAN 接收中断回调：解析 M3508/C620 反馈帧
 * @note   C620 反馈 StdId=0x201，DLC=8，数据全部大端：
 *         byte0~1：机械角度 0~8191
 *         byte2~3：实际转速 rpm（有符号 int16）
 *         byte4~5：实际转矩电流 raw（有符号 int16）
 *         byte6  ：温度 ℃（有符号 int8）
 *         byte7  ：保留
 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
	CAN_RxHeaderTypeDef rx_header = {0};
	uint8_t rx_datas[8] = {0};
	uint16_t angle;
	int16_t speed;
	int16_t current;
	int16_t diff;

	if(HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_datas) != HAL_OK){
		return;
	}
	/* 只处理标准数据帧；其他 ID（如别的电调）忽略 */
	if(rx_header.IDE != CAN_ID_STD || rx_header.RTR != CAN_RTR_DATA){
		return;
	}
	if(rx_header.StdId != MOTOR_FEEDBACK_STD_ID){
		return;
	}
	if(rx_header.DLC != 8u){
		my_Motor.rx_errors++;
		return;
	}

	angle = (uint16_t)(((uint16_t)rx_datas[0] << 8) | rx_datas[1]);
	if(angle >= MOTOR_ANGLE_LIMIT){
		my_Motor.rx_errors++;
		return;
	}
	speed = (int16_t)(((uint16_t)rx_datas[2] << 8) | rx_datas[3]);
	current = (int16_t)(((uint16_t)rx_datas[4] << 8) | rx_datas[5]);

	/* 单圈角度展开为累计角度：跨 8191->0 或 0->8191 时补/减一圈 */
	if(!s_angle_inited){
		s_last_angle = (int16_t)angle;
		s_angle_inited = 1;
	}else{
		diff = (int16_t)((int16_t)angle - s_last_angle);
		if(diff > (MOTOR_ANGLE_LIMIT / 2)){
			diff = (int16_t)(diff - MOTOR_ANGLE_LIMIT);
		}else if(diff < -(MOTOR_ANGLE_LIMIT / 2)){
			diff = (int16_t)(diff + MOTOR_ANGLE_LIMIT);
		}
		my_Motor.total_angle += diff;
		s_last_angle = (int16_t)angle;
	}

	my_Motor.actual_angle = (int32_t)angle;
	my_Motor.actual_speed = speed;
	my_Motor.actual_current = current;
	my_Motor.temperature = (int8_t)rx_datas[6];
	my_Motor.feedback_age_ms = 0;
	my_Motor.feedback_online = 1;
	my_Motor.rx_frames++;
}
