/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : motor.h
  * @brief          : Header for motor.c file.
  *                   This file contains the prototypes of the MS35631
  *                   stepper motor driver functions.
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MOTOR_H
#define __MOTOR_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "usart.h"
#include "can.h"

/* Exported constants --------------------------------------------------------*/
#define MOTOR_NUM           2
#define COMM_MSG_LENGTH_MAX                     256

/* Exported types ------------------------------------------------------------*/
/**
  * @brief  电机运行状态枚举定义
  */
typedef enum
{
  MOTOR_STATE_IDLE = 0x00U,   /*!< 停止状态 */
  MOTOR_STATE_RUN  = 0x01U    /*!< 运行状态 */
} Motor_StateTypeDef;

/**
  * @brief  停止策略枚举定义
  */
typedef enum
{
  MOTOR_STOP_RELEASE = 0x00U, /*!< 脱机: 两相0%电流, 无保持力矩, 不发热 */
  MOTOR_STOP_HOLD    = 0x01U  /*!< 保持: 冻结最后一拍, 有锁轴力矩, 持续发热 */
} Motor_StopModeTypeDef;

/**
  * @brief  电机运行方向枚举定义
  */
typedef enum
{
  MOTOR_DIR_CW  =  1,         /*!< 正转 (Forward) */
  MOTOR_DIR_CCW = -1          /*!< 反转 (Reverse) */
} Motor_DirectionTypeDef;

/**
  * @brief  MS35631 引脚配置结构体 (每个电机一组, 6路控制线)
  */
typedef struct
{
  GPIO_TypeDef *PHASE1_Port;  uint16_t PHASE1_Pin;  /*!< 相位1方向 */
  GPIO_TypeDef *PHASE2_Port;  uint16_t PHASE2_Pin;  /*!< 相位2方向 */
  GPIO_TypeDef *IO1_Port;     uint16_t IO1_Pin;     /*!< 相位1 xI0 */
  GPIO_TypeDef *I11_Port;     uint16_t I11_Pin;     /*!< 相位1 xI1 */
  GPIO_TypeDef *IO2_Port;     uint16_t IO2_Pin;     /*!< 相位2 xI0 */
  GPIO_TypeDef *I12_Port;     uint16_t I12_Pin;     /*!< 相位2 xI1 */
} Motor_PinConfigTypeDef;

/**
  * @brief  MS35631 步进电机控制句柄结构体
  * @note   包含电机运行所需的全部状态变量, 供各模块访问
  */
typedef struct
{
  Motor_PinConfigTypeDef         Pin;          /*!< 引脚映射(Motor_Init时拷贝) */
  volatile Motor_StateTypeDef State;    /*!< 电机当前状态 */
  volatile Motor_StopModeTypeDef StopMode;     /*!< 停止策略: HOLD/RELEASE */
  volatile int32_t  StepsRemain;        /*!< 剩余步数, 0表示停止 */
  volatile int8_t   Direction;          /*!< 运行方向: +1正转 / -1反转 */
  volatile uint8_t  SpeedMs;            /*!< 步进间隔, 单位ms, 值越小转速越快 */
  volatile uint8_t  SpeedCounter;       /*!< 1ms定时器软件分频计数器 */
  uint8_t           CurrentStep;        /*!< 当前相序表索引, 范围0~15 */
  float             StepAngle;          /*!< 单步角度, 1/4步模式典型值0.45度 */
} Motor_HandleTypeDef;


typedef struct
{
    unsigned char header;
    unsigned char data1;
    int16_t data2;
    unsigned char rqAddr;
    unsigned char rqSeq;
    uint16_t cmd;
    unsigned char motorId;
    unsigned char checksum;
    unsigned char itemCnt;
    unsigned short netFnBase;
    unsigned short index;
    unsigned short length;
    unsigned short frmLen;
    unsigned char tempVal;
    unsigned char sensor_num;
    unsigned char rqData[COMM_MSG_LENGTH_MAX];
} sCommRqMsg;

typedef struct
{
    uint8_t  cmd;       /* 'A','F','R','V','S','O','H','?' */
    uint8_t  motorId;
    uint16_t data2;
} sMotorCmd;
/* Exported variables prototypes ---------------------------------------------*/
extern Motor_HandleTypeDef hMotor[MOTOR_NUM];     /*!< 电机1句柄 */
extern sCommRqMsg peMsg;

/* Exported functions prototypes ---------------------------------------------*/
void Motor_Init(void);
void Motor_StepHandler(void);
void Motor_ProcessOne(uint8_t index);
void Motor_Stop(uint8_t index);
void Motor_MoveSteps(uint8_t index, int32_t steps, int8_t dir);
void Motor_MoveAngle(uint8_t index, float angle);
void Motor_ParseCommand(sUartMsg *bus);
void Motor_ParseCanMsg(const sCanMsg *m);
void Motor_ExecCommand(const sMotorCmd *c);

#ifdef __cplusplus
}
#endif

#endif /* __MOTOR_H */
