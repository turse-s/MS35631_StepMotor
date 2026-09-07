/**
  ******************************************************************************
  * @file    usart.h
  * @brief   This file contains all the function prototypes for
  *          the usart.c file
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under BSD 3-Clause license,
  * the "License"; You may not use this file except in compliance with the
  * License. You may obtain a copy of the License at:
  *                        opensource.org/licenses/BSD-3-Clause
  *
  ******************************************************************************
  */
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __USART_H__
#define __USART_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* USER CODE BEGIN Private defines */
#define UART_RX_BUF_SIZE        16
#define UART_TX_BUF_SIZE        16
#define UART_RX_MSG_SIZE        8
/* USER CODE END Private defines */

typedef struct {
    uint8_t len;
    uint8_t data[UART_TX_BUF_SIZE];
} sUartMsg;

typedef struct
{
    volatile uint8_t  rxHead;                      /* ISR写 */
    volatile uint8_t  rxTail;                      /* 主循环写 */
    volatile uint16_t rxOvf;                       /* 溢出计数 */
    volatile uint16_t rxErr;                       /* 非法帧长计数 */
    volatile uint16_t frameReady;
    sUartMsg          rxMsg[UART_RX_MSG_SIZE];
    unsigned char ringBuf[UART_RX_BUF_SIZE +1];
} sUart;

extern sUart uart1;
extern UART_HandleTypeDef huart1;

void MX_USART1_UART_Init(void);

/* USER CODE BEGIN Prototypes */

/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __USART_H__ */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
