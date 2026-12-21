#include "stm32f4xx_hal.h"
#include "rc.h"
#include "usart.h"
#include "main.h"
#include "string.h"

/* DBUS 摇杆原始值的合理范围（官方行程约 364~1684，中位 1024）。
   留一点余量，用来剔除串口误码产生的无效帧。 */
#define RC_CH_MIN 200u
#define RC_CH_MAX 1900u

/* USART3 循环 DMA 接收缓冲区，只由 DMA 写入；
   RC_Analysis() 利用 USART3 的空闲标志判断一帧结束，再从里面取整帧数据。 */
volatile unsigned char dbus_rx_buffer[RC_DMA_BUF_SIZE];

/* 解析后的遥控器数据；断链超时后会被清零 */
RC_Ctl_t RC_CtrlData;

/* 链路在线标志，给 VOFA 遥测和状态机使用 */
volatile uint8_t RC_LinkOnline = 0;

static uint16_t rc_last_idle_pos = 0;               /* 上一次检测到空闲时 DMA 的写入位置 */
static uint16_t rc_rx_age = RC_LINK_TIMEOUT_TICKS;  /* 距上一帧有效数据经过的 RC_Analysis 次数 */

/**
 * @brief  读取 DMA 当前的写入位置
 * @note   NDTR 是剩余传输次数；对于长度为 RC_DMA_BUF_SIZE 的循环缓冲区，
 *         下一次写入位置 = RC_DMA_BUF_SIZE - NDTR。NDTR 等于缓冲区长度时表示刚好回绕到 0。
 */
static uint16_t RC_DMA_WritePos(void)
{
    uint16_t remaining = (uint16_t)__HAL_DMA_GET_COUNTER(huart3.hdmarx);
    uint16_t pos;

    if (remaining > RC_DMA_BUF_SIZE) {
        remaining = RC_DMA_BUF_SIZE;
    }
    pos = (uint16_t)(RC_DMA_BUF_SIZE - remaining);
    if (pos >= RC_DMA_BUF_SIZE) {
        pos = 0;
    }
    return pos;
}

/**
 * @brief  校验并解析一帧 18 字节 DBUS 数据
 * @retval 1=帧有效并已写入 out；0=数据不合法
 * @note   DBUS 的 18 字节是直接位打包的，没有固定帧头字节！
 *         官方示例中心帧为 00 04 20 00 01 78 ...，第一个字节随 ch0 低 8 位变化。
 *         所以这里不能检查 buf[0] == 0x20，只能靠串口空闲间隔切帧 + 范围校验。
 */
static uint8_t RC_ParseFrame(const uint8_t *buf, RC_Ctl_t *out)
{
    uint16_t ch0, ch1, ch2, ch3;
    uint8_t s1, s2;

    /* 4 个 11bit 摇杆通道，小端位打包 */
    ch0 = (uint16_t)((buf[0] | ((uint16_t)buf[1] << 8)) & 0x07FF);
    ch1 = (uint16_t)((((uint16_t)buf[1] >> 3) | ((uint16_t)buf[2] << 5)) & 0x07FF);
    ch2 = (uint16_t)((((uint16_t)buf[2] >> 6) | ((uint16_t)buf[3] << 2) | ((uint16_t)buf[4] << 10)) & 0x07FF);
    ch3 = (uint16_t)((((uint16_t)buf[4] >> 1) | ((uint16_t)buf[5] << 7)) & 0x07FF);

    /* 沿用原代码的命名：buf[5] 的 bit4~5 是 RC_CtrlData.s1，bit6~7 是 s2 */
    s1 = (uint8_t)((buf[5] >> 4) & 0x03);
    s2 = (uint8_t)((buf[5] >> 6) & 0x03);

    /* 范围校验，剔除误码帧 */
    if (ch0 < RC_CH_MIN || ch0 > RC_CH_MAX ||
        ch1 < RC_CH_MIN || ch1 > RC_CH_MAX ||
        ch2 < RC_CH_MIN || ch2 > RC_CH_MAX ||
        ch3 < RC_CH_MIN || ch3 > RC_CH_MAX) {
        return 0;
    }
    if (s1 < 1 || s1 > 3 || s2 < 1 || s2 > 3) {
        return 0;
    }

    out->ch0 = ch0;
    out->ch1 = ch1;
    out->ch2 = ch2;
    out->ch3 = ch3;
    out->s1 = s1;
    out->s2 = s2;
    return 1;
}

/**
 * @brief  检查 USART3 空闲标志，一帧结束就取出一帧解析
 * @note   DR16 每 14ms 发一帧 18 字节，帧与帧之间串口线空闲。
 *         空闲标志在帧尾置位并保持，TIM7 每 10ms 检查一次不会漏掉。
 */
static void RC_ServiceIdle(void)
{
    uint16_t write_pos;
    uint16_t start_pos;
    uint16_t frame_len;
    uint16_t i;
    uint8_t frame[RC_FRAME_LENGTH];
    RC_Ctl_t parsed;

    if (!__HAL_UART_GET_FLAG(&huart3, UART_FLAG_IDLE)) {
        return;
    }
    /* F4 清 IDLE：先读 SR 再读 DR；此时处于帧间空闲，DMA 已取完上一帧 */
    __HAL_UART_CLEAR_IDLEFLAG(&huart3);

    write_pos = RC_DMA_WritePos();
    start_pos = rc_last_idle_pos;
    frame_len = (uint16_t)((write_pos + RC_DMA_BUF_SIZE - start_pos) % RC_DMA_BUF_SIZE);
    /* 无论这一帧是否合法，空闲出现的位置都是下一帧的边界，重新对齐 */
    rc_last_idle_pos = write_pos;

    if (frame_len != RC_FRAME_LENGTH) {
        return;  /* 上电时的半帧、噪声、丢字节等，丢弃，等下一帧 */
    }

    /* 从循环缓冲区拷贝整帧（可能跨越缓冲区末尾回绕） */
    for (i = 0; i < RC_FRAME_LENGTH; i++) {
        frame[i] = dbus_rx_buffer[(start_pos + i) % RC_DMA_BUF_SIZE];
    }

    if (RC_ParseFrame(frame, &parsed)) {
        RC_CtrlData = parsed;
        RC_LinkOnline = 1;
        rc_rx_age = 0;
    }
}

/**
 * @brief  启动/恢复 USART3 循环 DMA 接收
 */
static void RC_StartReceive(void)
{
    __HAL_UART_CLEAR_IDLEFLAG(&huart3);
    if (HAL_UART_Receive_DMA(&huart3, (uint8_t *)dbus_rx_buffer, RC_DMA_BUF_SIZE) != HAL_OK) {
        return;  /* 状态不允许时下个 10ms 周期再试 */
    }
    /* DMA 从缓冲区 0 开始重新写，帧边界也归零 */
    rc_last_idle_pos = 0;
}

/**
 * @brief  遥控器初始化
 * @note   UART3 和 DMA 由 CubeMX 生成，这里只负责启动 DMA 循环接收
 */
void RC_Init(void)
{
    memset((void *)dbus_rx_buffer, 0, sizeof(dbus_rx_buffer));
    memset(&RC_CtrlData, 0, sizeof(RC_CtrlData));
    RC_LinkOnline = 0;
    rc_last_idle_pos = 0;
    rc_rx_age = RC_LINK_TIMEOUT_TICKS;

    if (huart3.hdmarx == NULL) {
        Error_Handler();
    }
    RC_StartReceive();
    if (huart3.RxState != HAL_UART_STATE_BUSY_RX) {
        Error_Handler();
    }
}

/**
 * @brief  遥控器数据解析与链路检测
 * @note   在 TIM7 中断（100Hz）中调用
 */
void RC_Analysis(void)
{
    /* 1. 链路超时检测：连续 100ms 没解析到有效帧就判为断链 */
    if (rc_rx_age < RC_LINK_TIMEOUT_TICKS) {
        rc_rx_age++;
    }
    if (rc_rx_age >= RC_LINK_TIMEOUT_TICKS && RC_LinkOnline) {
        /* 清零后 s1=0，StatusMachine_Handler() 会进入 MODE_STOP，避免断链后保持旧指令 */
        memset(&RC_CtrlData, 0, sizeof(RC_CtrlData));
        RC_LinkOnline = 0;
    }

    /* 2. 如果串口噪声/断线导致 HAL 中止了 DMA，自动重新启动接收（支持热插拔） */
    if (huart3.RxState != HAL_UART_STATE_BUSY_RX) {
        RC_StartReceive();
        return;
    }

    /* 3. 帧尾空闲 -> 取帧解析 */
    RC_ServiceIdle();
}
