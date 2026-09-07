/**
  ******************************************************************************
  * @file    can.h
  * @brief   This file contains all the function prototypes for
  *          the can.c file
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
#ifndef __CAN_H__
#define __CAN_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

#define CAN_RX_MSG_SIZE         3
#define CAN_TX_MSG_SIZE         50
#define CAN_ID_SLOT_NUM         16

// can status type
typedef enum
{
    CAN_STA_IDLE,
    CAN_STA_RX,
    CAN_STA_TX,
    CAN_STA_DON,
    CAN_STA_DON_RX,
    CAN_STA_DON_TX,
    CAN_STA_BUSY,
    CAN_STA_BUSY_TX,
    CAN_STA_BUSY_RX,
    CAN_STA_ERR,
    CAN_STA_TIMEOUT,
} eCanSta;

// can message type
typedef struct
{
    unsigned int remoteTransReq;    // 0: data; 1: remote
    unsigned int frameFormat;       // 0: std; 1: ext
    unsigned int id;                // the destination node ID
    unsigned int dataLenCode;       // data length code(0-8)
    unsigned char data[8];          // the data to trans/rec
} sCanMsg;

// can type
typedef struct
{
    unsigned char num;
    unsigned char frameReady; 
    volatile uint8_t  rxHead;       /* 写指针, 仅ISR修改 */
    volatile uint8_t  rxTail;       /* 读指针, 仅主循环修改 */
    volatile uint32_t rxOvf; 
    eCanSta sta;
    unsigned char txCnt;
    sCanMsg txMsg[CAN_TX_MSG_SIZE];
    unsigned char rxCnt;
    sCanMsg rxMsg[CAN_RX_MSG_SIZE];
} sCan;



extern CAN_HandleTypeDef hcan;
extern sCan can1;
/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

void MX_CAN_Init(void);

/* USER CODE BEGIN Prototypes */

/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __CAN_H__ */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
