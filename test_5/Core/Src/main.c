/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "can.h"
#include "dma.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "pid.h"
#include "motor.h"
#include "string.h"
#include "rc.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* ======================= 电机控制配置 ======================= */
/* 1：启用 DT7/DR16 遥控器控制：TIM7 解析 DBUS，s1 选择模式、s2 选择目标值
 * 0：不启用遥控器，上电直接进入 MOTOR_TEST_MODE 指定的独立测试模式 */
#define RC_CONTROL_ENABLE 1

/* 不启用遥控器时上电进入的模式：
 *   MODE_POSITION：位置-速度串级控制（位置环输出目标转速，速度环输出电流）
 *   MODE_SPEED   ：仅速度环，固定目标转速 MOTOR_TEST_TARGET_SPEED
 *   MODE_STOP    ：停止，电流指令固定为 0 */
#define MOTOR_TEST_MODE MODE_SPEED

#define MOTOR_TEST_TARGET_SPEED 300		/* 固定目标转速，单位 rpm（C620 反馈原始转速） */
#define MOTOR_TEST_TARGET_ANGLE 2048	/* 位置环目标：编码器累计计数，8192=一圈，2048 即 90° */
#define MOTOR_CURRENT_LIMIT 1500		/* 电流指令限幅 raw：±1500 ≈ ±1.83A（C620 ±16384≈±20A） */

/* M3508+C620 速度环（内环）初始 PID（1kHz，误差单位 rpm，输出单位 raw）
 * Kp: raw/rpm，Ki: raw/(rpm*s)，Kd: raw/(rpm/s)
 * 先保持轮子空载，用 VOFA 看“目标转速/实际转速”阶跃响应再微调：
 *   振荡/超调大 -> 降 Kp 或 Ki；稳态有静差 -> 适当增大 Ki。 */
#define SPEED_PID_KP 4.0f
#define SPEED_PID_KI 60.0f
#define SPEED_PID_KD 0.0f
#define SPEED_PID_DT 0.001f				/* TIM6 速度环控制周期 1ms */

/* 位置环（外环）参数（1kHz，输入位置误差单位：编码器计数，输出目标转速单位：rpm）
 * 默认只用 P：目标转速 = POSITION_PID_KP * (目标角度 - 实际累计角度)，再限幅到 ±MAX_SPEED。
 * 如果稳态有静差可少量加 Ki；Kd 对编码器量化噪声敏感，默认 0。 */
#define POSITION_PID_KP 15.0f			/* rpm / count */
#define POSITION_PID_KI 0.0f			/* rpm / (count*s) */
#define POSITION_PID_KD 0.0f			/* rpm / (count/s) */
#define POSITION_MAX_SPEED_RPM 100.0f	/* 位置环输出（即内环目标转速）限幅 rpm，首次测试从低速开始 */

#define VOFA_PERIOD_TICKS 10u			/* 每 10 个 1ms 控制周期发一帧：100Hz */

#define RC_SW_UP 1
#define RC_SW_MID 3
#define RC_SW_DOWN 2

/* VOFA JustFloat 每帧发送的浮点通道数 */
#define VOFA_CHANNEL_NUM 14u
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
PID pid_speed;
PID pid_position;
volatile float vofa_datas[VOFA_CHANNEL_NUM];	/* TIM6 中断填写 */
float vofa_tx_datas[VOFA_CHANNEL_NUM];			/* main 循环发送用的稳定快照 */
uint32_t cnt=0;
volatile uint8_t vofa_send_flag=0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void Filter_Init()
{
	CAN_FilterTypeDef sFilterCfg;
	sFilterCfg.FilterActivation=CAN_FILTER_ENABLE;
	sFilterCfg.FilterFIFOAssignment=CAN_FilterFIFO0;
	sFilterCfg.FilterMode=CAN_FILTERMODE_IDMASK;
	sFilterCfg.FilterScale=CAN_FILTERSCALE_32BIT;
	sFilterCfg.SlaveStartFilterBank=14;
	
	sFilterCfg.FilterBank=0;
	sFilterCfg.FilterIdHigh=0x0000;
	sFilterCfg.FilterIdLow=0x0000;
	sFilterCfg.FilterMaskIdHigh=0x0000;
	sFilterCfg.FilterMaskIdLow=0x0000;
	if(HAL_CAN_ConfigFilter(&hcan1,&sFilterCfg) !=HAL_OK)Error_Handler();
}

void VOFA_Send(float *datas,uint8_t num)
{
	static uint8_t buf[VOFA_CHANNEL_NUM*sizeof(float)+4];
	uint16_t index=0;
	if(num>VOFA_CHANNEL_NUM) num=VOFA_CHANNEL_NUM;
	memcpy(buf,datas,(uint32_t)num*sizeof(float));
	index=(uint16_t)((uint32_t)num*sizeof(float));
	
	buf[index++]=0x00;
	buf[index++]=0x00;
	buf[index++]=0x80;
	buf[index++]=0x7F;
	//JustFloat的帧尾
	HAL_UART_Transmit(&huart6,buf,index,100);
}	

#if RC_CONTROL_ENABLE
/* DT7/DR16 原始拨杆值：上=1，中=3，下=2
 * s1 选择运行模式，s2 在当前模式下选择目标值：
 *   s1 上  -> MODE_SPEED    ：s2 上=+300rpm，s2 下=-300rpm，s2 中=0rpm（速度环保持零速）
 *   s1 下  -> MODE_POSITION ：s2 上=90°，s2 下=180°，s2 中=360°（绝对累计角度，8192计数/圈）
 *   s1 中  -> MODE_STOP     ：电流指令为 0，电机不主动输出转矩
 * DBUS 无效/超时时 RC_CtrlData 全为 0，这里走 default -> MODE_STOP，保证断链安全。
 * 本函数在 TIM7 中断中每 10ms 调用一次；TIM6 的 1ms 控制环检测到模式变化会自动复位 PID。 */
void StatusMachine_Handler (void){
	if(RC_CtrlData.s1==RC_SW_UP){
		/* 速度环模式：s2 改变目标转速 target_speed */
		my_Motor.mode=MODE_SPEED;
		if(RC_CtrlData.s2==RC_SW_UP)
			my_Motor.target_speed=300;
		else if(RC_CtrlData.s2==RC_SW_DOWN)
			my_Motor.target_speed=-300;
		else
			my_Motor.target_speed=0;
	}else if(RC_CtrlData.s1==RC_SW_DOWN){
		/* 位置-速度串级模式：s2 改变目标累计角度 target_angle（位置环再生成目标转速） */
		my_Motor.mode=MODE_POSITION;
		if(RC_CtrlData.s2==RC_SW_UP)
			my_Motor.target_angle=90*8192/360;
		else if(RC_CtrlData.s2==RC_SW_DOWN)
			my_Motor.target_angle=180*8192/360;
		else
			my_Motor.target_angle=360*8192/360;
	}else{
		/* s1 中位、尚未收到有效 DBUS 或遥控断链超时：停止输出 */
		my_Motor.mode=MODE_STOP;
		my_Motor.target_speed=0;
	}
}
#endif

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
	static int8_t last_mode=-1;
	if (htim==&htim6){
		float current=0.0f;
		float speed_setpoint=0.0f;
		float position_error=0.0f;

		/* 1ms 反馈看门狗：超过 50ms 没收到合法 CAN 反馈就置离线并清零速度/电流反馈量 */
		Motor_FeedbackTick();

		/* 切换模式时清掉两个环的积分和微分历史，避免带着上一个模式的积分继续输出 */
		if (my_Motor.mode != last_mode){
			PID_Reset(&pid_speed);
			PID_Reset(&pid_position);
			last_mode=my_Motor.mode;
		}

		if (my_Motor.mode == MODE_POSITION){
			/* ================= 位置-速度串级控制 ================= */
			if (my_Motor.feedback_online){
				/* 外环（位置环）：输入目标累计角度与 CAN 反馈累计角度，输出内环目标转速 rpm
				 * PID 自带输出限幅 ±POSITION_MAX_SPEED_RPM 和抗积分饱和 */
				speed_setpoint=PID_Update(&pid_position,(float)my_Motor.target_angle,(float)my_Motor.total_angle);
				my_Motor.target_speed=(int16_t)speed_setpoint;
				/* 内环（速度环）：跟随外环给出的目标转速，输出电流指令 raw */
				current=PID_Update(&pid_speed,speed_setpoint,(float)my_Motor.actual_speed);
			}else{
				/* 没有有效反馈：两个环都复位并强制零电流 */
				PID_Reset(&pid_position);
				PID_Reset(&pid_speed);
				my_Motor.target_speed=0;
				speed_setpoint=0.0f;
				current=0.0f;
			}
		}
		else if (my_Motor.mode == MODE_SPEED){
			/* ================= 仅速度环（内环独立运行） ================= */
			speed_setpoint=(float)my_Motor.target_speed;
			if (my_Motor.feedback_online){
				current=PID_Update(&pid_speed,speed_setpoint,(float)my_Motor.actual_speed);
			}else{
				/* 没有有效反馈：清积分、强制零电流，避免无反馈时乱转或积分饱和 */
				PID_Reset(&pid_speed);
				PID_Reset(&pid_position);
				current=0.0f;
			}
		}
		else{  //STOP
			PID_Reset(&pid_speed);
			PID_Reset(&pid_position);
			my_Motor.target_speed=0;
			speed_setpoint=0.0f;
			current=0.0f;
		}

		/* 最后再限幅一次并转成 int16 发给 C620 */
		if (current >  (float)MOTOR_CURRENT_LIMIT) current =  (float)MOTOR_CURRENT_LIMIT;
		if (current < -(float)MOTOR_CURRENT_LIMIT) current = -(float)MOTOR_CURRENT_LIMIT;
		my_Motor.target_current=(int16_t)current;
		CAN_cmd_motor();

		cnt++;
		if(cnt>=VOFA_PERIOD_TICKS){
			/* VOFA JustFloat 通道顺序（14 通道，每 10ms 发一帧，100Hz）：
			 * 通道0：目标位置 target_angle，编码器累计计数
			 * 通道1：实际累计位置 total_angle（由 CAN 反馈单圈角度展开），编码器计数
			 * 通道2：位置误差 target_angle - total_angle，编码器计数
			 * 通道3：内环目标转速 speed_setpoint，rpm（位置模式下是位置环输出；速度模式下是固定目标）
			 * 通道4：实际转速 actual_speed（CAN 0x201 反馈），rpm
			 * 通道5：转速误差 speed_setpoint - actual_speed，rpm
			 * 通道6：发给 C620 的电流指令 target_current，raw
			 * 通道7：C620 反馈的实际转矩电流 actual_current，raw
			 * 通道8：CAN 反馈在线 feedback_online，1=在线，0=离线/超时
			 * 通道9：电调温度 temperature，℃
			 * 通道10：DT7 s1 拨杆原始值，上=1，中=3，下=2（0=DBUS 无效/超时）
			 * 通道11：DT7 s2 拨杆原始值，上=1，中=3，下=2（0=DBUS 无效/超时）
			 * 通道12：DBUS 接收在线标志 RC_LinkOnline，1=在线，0=断帧/超时
			 * 通道13：电机当前模式 my_Motor.mode，0=STOP，1=SPEED，2=POSITION
			 */
			position_error=(float)my_Motor.target_angle-(float)my_Motor.total_angle;
			vofa_datas[0]=(float)my_Motor.target_angle;
			vofa_datas[1]=(float)my_Motor.total_angle;
			vofa_datas[2]=position_error;
			vofa_datas[3]=speed_setpoint;
			vofa_datas[4]=(float)my_Motor.actual_speed;
			vofa_datas[5]=speed_setpoint-(float)my_Motor.actual_speed;
			vofa_datas[6]=(float)my_Motor.target_current;
			vofa_datas[7]=(float)my_Motor.actual_current;
			vofa_datas[8]=(float)my_Motor.feedback_online;
			vofa_datas[9]=(float)my_Motor.temperature;
			vofa_datas[10]=(float)RC_CtrlData.s1;
			vofa_datas[11]=(float)RC_CtrlData.s2;
			vofa_datas[12]=(float)RC_LinkOnline;
			vofa_datas[13]=(float)my_Motor.mode;

			cnt=0;
			vofa_send_flag=1;
		}
	}
#if RC_CONTROL_ENABLE
	if(htim==&htim7) //仅启用遥控器时才运行 DBUS 解析与状态机
	{
		RC_Analysis();
		StatusMachine_Handler();//控制状态
	}
#endif
}
	
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_CAN1_Init();
  MX_TIM6_Init();
  MX_TIM7_Init();
  MX_USART3_UART_Init();
  MX_USART6_UART_Init();
  /* USER CODE BEGIN 2 */
	
	/* 内环速度 PID：浮点、1ms 采样、输出限幅 ±MOTOR_CURRENT_LIMIT，带积分抗饱和 */
	PID_Init(&pid_speed,SPEED_PID_KP,SPEED_PID_KI,SPEED_PID_KD);
	PID_SetSampleTime(&pid_speed,SPEED_PID_DT);
	PID_SetOutputLimit(&pid_speed,-(float)MOTOR_CURRENT_LIMIT,(float)MOTOR_CURRENT_LIMIT);
	/* 外环位置 PID：输入角度计数误差，输出内环目标转速 rpm，限幅 ±POSITION_MAX_SPEED_RPM */
	PID_Init(&pid_position,POSITION_PID_KP,POSITION_PID_KI,POSITION_PID_KD);
	PID_SetSampleTime(&pid_position,SPEED_PID_DT);
	PID_SetOutputLimit(&pid_position,-POSITION_MAX_SPEED_RPM,POSITION_MAX_SPEED_RPM);
	
	motor_Init();
	Filter_Init();
	HAL_CAN_ActivateNotification(&hcan1,CAN_IT_RX_FIFO0_MSG_PENDING);
#if RC_CONTROL_ENABLE
	RC_Init();
#else
	/* 不启用遥控器：上电直接进入 MOTOR_TEST_MODE 指定的测试模式 */
	my_Motor.mode=MOTOR_TEST_MODE;
	my_Motor.target_speed=MOTOR_TEST_TARGET_SPEED;
	my_Motor.target_angle=MOTOR_TEST_TARGET_ANGLE;
#endif
	if(HAL_CAN_Start(&hcan1)!=HAL_OK) Error_Handler();

	HAL_TIM_Base_Start_IT(&htim6);
#if RC_CONTROL_ENABLE
	HAL_TIM_Base_Start_IT(&htim7);
#endif
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {  
	  if(vofa_send_flag==1){
		  uint32_t primask = __get_PRIMASK();
		  uint8_t i;
		  /* 短暂关中断，把全部 VOFA 通道作为同一时刻的完整帧拷出来，避免发送到一半被 TIM6 改写 */
		  __disable_irq();
		  vofa_send_flag=0;
		  for(i=0;i<VOFA_CHANNEL_NUM;i++){
			  vofa_tx_datas[i]=vofa_datas[i];
		  }
		  __set_PRIMASK(primask);
		  VOFA_Send(vofa_tx_datas,VOFA_CHANNEL_NUM);
	  }
	}			
	
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 6;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
