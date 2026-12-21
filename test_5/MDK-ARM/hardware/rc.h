#ifndef __RC_H
#define __RC_H

#include "dma.h"

#define RC_FRAME_LENGTH 18u
/* 循环 DMA 接收缓冲区。USART3 空闲标志切帧，再从环形缓冲区取整帧，不要求 18 字节帧与缓冲区边界对齐 */
#define RC_DMA_BUF_SIZE 128u
/* RC_Analysis() 在 TIM7 中断中每 10ms 调用一次，连续 100ms 无有效帧即判为断链 */
#define RC_LINK_TIMEOUT_TICKS 10u


typedef struct
{
	uint16_t ch0;		/* 右摇杆水平 X（原始值，中位约 1024） */
	uint16_t ch1;		/* 右摇杆垂直 Y（原始值，中位约 1024） */
	uint16_t ch2;		/* 左摇杆水平 X */
	uint16_t ch3;		/* 左摇杆垂直 Y */
	uint8_t s1;			/* 原代码的 s1（buf[5] bit4~5）：上=1，中=3，下=2 */
	uint8_t s2;
}RC_Ctl_t;
	
extern volatile unsigned char dbus_rx_buffer[RC_DMA_BUF_SIZE];
extern RC_Ctl_t RC_CtrlData;
/* 1：最近 100ms 内解析到过有效 DBUS 帧；0：尚未收到有效帧或已经超时断链 */
extern volatile uint8_t RC_LinkOnline;

void RC_Init(void);
void RC_Analysis(void);

#endif 
