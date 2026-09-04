/**
  ******************************************************************************
  * @file    can.c
  * @brief   This file provides code for the configuration
  *          of the CAN instances.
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

/* Includes ------------------------------------------------------------------*/
#include "can.h"

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

sCan can1;
CAN_HandleTypeDef hcan;

/******************************************************************************
* @brief  can filter config
* @param  *hcan: can handle
* @retval 0: ok; other: err;
*******************************************************************************/
static int canFilterConfig(CAN_HandleTypeDef *hcan)
{
    int err = 0;

    CAN_FilterTypeDef sFilterConfig;

    sFilterConfig.FilterBank           = 0; 
    sFilterConfig.FilterMode = CAN_FILTERMODE_IDMASK;                       //设置过滤器模式为ID掩码模式
    sFilterConfig.FilterScale = CAN_FILTERSCALE_32BIT;                      //设置过滤波器比特长度为32位
    sFilterConfig.FilterIdHigh = 0x0000;
    sFilterConfig.FilterIdLow = 0x0000;                                     //将滤波器的标识符和掩码分别拆分成高位与低位
    sFilterConfig.FilterMaskIdHigh = 0x0000;
    sFilterConfig.FilterMaskIdLow = 0x0000;
    sFilterConfig.FilterFIFOAssignment = CAN_RX_FIFO0;                      //将滤波器与FIFO0关联
    sFilterConfig.FilterActivation = CAN_FILTER_ENABLE;                                //启用滤波器
    sFilterConfig.SlaveStartFilterBank = 14;
    if (HAL_CAN_ConfigFilter(hcan, &sFilterConfig) != HAL_OK) {
        err++;
    }

    HAL_CAN_Start(hcan);                                   /* ← 不Start总线不开 */
    HAL_CAN_ActivateNotification(hcan, CAN_IT_RX_FIFO0_MSG_PENDING);
    return err;
}

void USB_LP_CAN1_RX0_IRQHandler(void)
{
  HAL_CAN_IRQHandler(&hcan);
}


void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan_)
{
  CAN_RxHeaderTypeDef hdr;
    uint8_t  drop[8];               /* 队列满时的丢弃缓冲 */
    uint8_t *dst;
    sCanMsg *p;
    uint8_t  next, full;

    can1.frameReady =1;
    /* FIFO0只有3格, 一次中断可能积压多帧, 循环读空 */
    while (1)
    {
        next = (uint8_t)((can1.rxHead + 1U) % CAN_RX_MSG_SIZE);
        full = (next == can1.rxTail);          /* SPSC不变量: head永不越过tail,
                                                  因此正在解析的rxMsg[tail]槽位绝不会被覆盖 */

        /* 先判断空位再决定写哪: 满时数据写drop, 硬件FIFO照样被读空 */
        dst = full ? drop : can1.rxMsg[can1.rxHead].data;

        if (HAL_CAN_GetRxMessage(hcan_, CAN_RX_FIFO0, &hdr, dst) != HAL_OK) {
            break;                              /* FIFO已空, 退出 */
        }

        if (full) { can1.rxOvf++; continue; }   /* 满: 丢新帧保旧帧 */

        /* 零拷贝: 数据已由GetRxMessage直写槽位, 只补元信息 */
        p = &can1.rxMsg[can1.rxHead];
        p->id              = (hdr.IDE == CAN_ID_EXT) ? hdr.ExtId : hdr.StdId;
        p->frameFormat     = (hdr.IDE == CAN_ID_EXT) ? 1U : 0U;
        p->remoteTransReq  = (hdr.RTR == CAN_RTR_REMOTE) ? 1U : 0U;
        p->dataLenCode     = (hdr.DLC > 8U) ? 8U : (uint8_t)hdr.DLC;

        can1.rxHead = next;                     /* ★最后才发布写指针 */
    }
}


/* CAN init function */
void MX_CAN_Init(void)
{

  /* USER CODE BEGIN CAN_Init 0 */

  /* USER CODE END CAN_Init 0 */

  /* USER CODE BEGIN CAN_Init 1 */

  /* USER CODE END CAN_Init 1 */
  hcan.Instance = CAN1;
  hcan.Init.Prescaler = 4;
  hcan.Init.Mode = CAN_MODE_NORMAL;
  hcan.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan.Init.TimeSeg1 = CAN_BS1_15TQ;
  hcan.Init.TimeSeg2 = CAN_BS2_2TQ;
  hcan.Init.TimeTriggeredMode = DISABLE;
  hcan.Init.AutoBusOff = DISABLE;
  hcan.Init.AutoWakeUp = DISABLE;
  hcan.Init.AutoRetransmission = ENABLE;
  hcan.Init.ReceiveFifoLocked = DISABLE;
  hcan.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN_Init 2 */

  /* USER CODE END CAN_Init 2 */

}

void HAL_CAN_MspInit(CAN_HandleTypeDef* canHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(canHandle->Instance==CAN1)
  {
  /* USER CODE BEGIN CAN1_MspInit 0 */

  /* USER CODE END CAN1_MspInit 0 */
    /* CAN1 clock enable */
    __HAL_RCC_CAN1_CLK_ENABLE();

    __HAL_RCC_GPIOA_CLK_ENABLE();
    /**CAN GPIO Configuration
    PA11     ------> CAN_RX
    PA12     ------> CAN_TX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_11;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = GPIO_PIN_12;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
      
    HAL_NVIC_SetPriority(USB_LP_CAN1_RX0_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(USB_LP_CAN1_RX0_IRQn);

  /* USER CODE BEGIN CAN1_MspInit 1 */

  /* USER CODE END CAN1_MspInit 1 */
  }
}

void HAL_CAN_MspDeInit(CAN_HandleTypeDef* canHandle)
{

  if(canHandle->Instance==CAN1)
  {
  /* USER CODE BEGIN CAN1_MspDeInit 0 */

  /* USER CODE END CAN1_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_CAN1_CLK_DISABLE();

    /**CAN GPIO Configuration
    PA11     ------> CAN_RX
    PA12     ------> CAN_TX
    */
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_11|GPIO_PIN_12);

  /* USER CODE BEGIN CAN1_MspDeInit 1 */

  /* USER CODE END CAN1_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
