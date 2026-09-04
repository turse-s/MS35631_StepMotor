/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : motor.c
  * @brief          : This file provides code for the control of the
  *                   MS35631 stepper motor driver (1/4 step mode).
  ******************************************************************************
  * @note           : 1/4步进相序严格依据《MS35631说明书V1.5》第12页
  *                   "步进相序设置"表格编写, L/H*(改进模式)按L处理。
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "motor.h"
#include "tim.h"
#include "gpio.h"


#include <stdlib.h>
#include <string.h>
#include <math.h>

/* Private define ------------------------------------------------------------*/
#define MOTOR_STEP_TABLE_SIZE  16U      /*!< 1/4步模式相序表长度 */

/* Private variables ---------------------------------------------------------*/
sCommRqMsg peMsg;

/**
  * @brief  电机引脚配置表 (与 main.h 中宏定义一一对应)
  * @note   列顺序: PHASE1, PHASE2, IO1(xI0), I11(xI1), IO2(xI0), I12(xI1)
  *         新增电机时: 先在main.h加引脚宏, 再在此表加一行
  */
static const Motor_PinConfigTypeDef PinCfg[MOTOR_NUM] =
{
  /* 电机1: PA0~PA5 */
  { GPIOB,    GPIO_PIN_1,     GPIOB,    GPIO_PIN_2,
    GPIOA,    GPIO_PIN_4,     GPIOA,    GPIO_PIN_5,
    GPIOA,    GPIO_PIN_3,     GPIOA,    GPIO_PIN_6 },
  /* 电机2: PB0/PB1/PB10~PB13 */
  { GPIOB,    GPIO_PIN_10,    GPIOB,    GPIO_PIN_11,
    GPIOA,    GPIO_PIN_2,     GPIOA,    GPIO_PIN_7,
    GPIOA,    GPIO_PIN_1,     GPIOB,    GPIO_PIN_0 }
};


/**
  * @brief  1/4步进相序表 (依据MS35631手册"步进相序设置")
  * @note   数组列顺序: {PHASE1, PHASE2, IO1, I11}, H=1, L=0
  */
static const uint8_t QuarterStepTable[MOTOR_STEP_TABLE_SIZE][6] =
{
  /* IO1  I11  PH1  IO2  I12  PH2 步序 */
  {  1,   1,   1,   0,   0,   0},   /* 1  : IO1=H I11=H PH1=X I11=L IO1=L PH2=0          */
  {  0,   1,   1,   0,   0,   0},   /* 2  : IO1=L I11=H PH1=1 I11=L IO1=L PH2=0          */
  {  1,   0,   1,   1,   0,   0},   /* 3  : IO1=L/H* I11=L PH1=1 I11=L/H* IO1=L PH2=0 100/66*     (改进模式按H) */
  {  0,   0,   1,   0,   1,   0},   /* 4  : IO1=L I11=L PH1=1 I11=L IO1=H PH2=0          */
  {  0,   0,   1,   1,   1,   1},   /* 5  : IO1=L I11=L PH1=1 I11=H IO1=H PH2=X          */
  {  0,   0,   1,   0,   1,   1},   /* 6  : IO1=L I11=L PH1=1 I11=L IO1=H PH2=1          */
  {  1,   0,   1,   1,   0,   1},   /* 7  : IO1=L/H* I11=L PH1=1 I11=L/H* IO1=L PH2=1 100/66*     (改进模式按H) */
  {  0,   1,   1,   0,   0,   1},   /* 8  : IO1=L I11=H PH1=1 I11=L IO1=L PH2=1          */
  {  1,   1,   1,   0,   0,   1},   /* 9  : IO1=H I11=H PH1=1 I11=L IO1=L PH2=1          */
  {  0,   1,   0,   0,   0,   1},   /* 10 : IO1=l I11=H PH1=0 I11=L IO1=L PH2=1          */
  {  1,   0,   0,   1,   0,   1},   /* 11 : IO1=L/H* I11=l PH1=0 I11=L/H* IO1=L PH2=1 100/66*     (改进模式按H) */
  {  0,   0,   0,   0,   1,   1},   /* 12 : IO1=L I11=L PH1=0 I11=L IO1=H PH2=1          */
  {  0,   0,   0,   1,   1,   1},   /* 13 : IO1=L I11=L PH1=0 I11=H IO1=H PH2=X          */
  {  0,   0,   0,   0,   1,   0},   /* 14 : IO1=L I11=L PH1=0 I11=L IO1=H PH2=0          */
  {  1,   0,   0,   1,   0,   0},   /* 15 : IO1=L/H* I11=L PH1=0 I11=L/H*L IO1=L PH2=0 100/66*    (改进模式按H) */
  {  0,   1,   0,   0,   0,   0}    /* 16 : IO1=L I11=H PH1=0 I11=L IO1=L PH2=L          */
};

/**
  * @brief  电机1句柄实例 (全局变量, 各模块通过extern访问)
  */
Motor_HandleTypeDef    hMotor[MOTOR_NUM];

/* Private function prototypes -----------------------------------------------*/
static void Motor_SetPhase(uint8_t index, uint8_t step);

/* Exported functions --------------------------------------------------------*/

/**
  * @brief  电机模块初始化
  * @param  None
  * @retval None
  * @note   初始状态全部引脚输出低电平, 电机处于停止状态
  */
void Motor_Init(void)
{
  /* USER CODE BEGIN Motor_Init 0 */

  /* USER CODE END Motor_Init 0 */

  for (uint8_t i = 0U; i < MOTOR_NUM; i++)
  {
    hMotor[i].Pin          = PinCfg[i];
    hMotor[i].State        = MOTOR_STATE_IDLE;
    hMotor[i].StopMode     = MOTOR_STOP_RELEASE;
    hMotor[i].StepsRemain  = 0;
    hMotor[i].Direction    = MOTOR_DIR_CW;
    hMotor[i].SpeedMs      = 5U;
    hMotor[i].SpeedCounter = 0U;
    hMotor[i].CurrentStep  = 0U;
    hMotor[i].StepAngle    = 0.107f;

    /* 按第0拍输出, 建立初始保持状态 */
    Motor_SetPhase(i, hMotor[i].CurrentStep);
  }
}

/**
  * @brief  按1/4步相序表输出指定拍的电平
  * @param  index: 相序表索引, 范围0~15
  * @retval None
  */
static void Motor_SetPhase(uint8_t index, uint8_t step)
{
  /* USER CODE BEGIN Motor_SetPhase 0 */

  /* USER CODE END Motor_SetPhase 0 */

    const Motor_HandleTypeDef *p = &hMotor[index];

    HAL_GPIO_WritePin(p->Pin.IO1_Port, p->Pin.IO1_Pin,
            (GPIO_PinState)QuarterStepTable[step][0]);
    HAL_GPIO_WritePin(p->Pin.I11_Port, p->Pin.I11_Pin,
            (GPIO_PinState)QuarterStepTable[step][1]);
    HAL_GPIO_WritePin(p->Pin.PHASE1_Port, p->Pin.PHASE1_Pin,
            (GPIO_PinState)QuarterStepTable[step][2]);

    HAL_GPIO_WritePin(p->Pin.IO2_Port, p->Pin.IO2_Pin,
            (GPIO_PinState)QuarterStepTable[step][3]);
    HAL_GPIO_WritePin(p->Pin.I12_Port, p->Pin.I12_Pin,
            (GPIO_PinState)QuarterStepTable[step][4]);
    HAL_GPIO_WritePin(p->Pin.PHASE2_Port, p->Pin.PHASE2_Pin,
            (GPIO_PinState)QuarterStepTable[step][5]);
}


/**
  * @brief  指定电机脱机释放 (两相电流均归0% ITripMax)
  * @param  index: 电机编号
  * @retval None
  * @note   依据手册相序表: xI0=H 且 xI1=H 时相位电流=0%,
  *         该组合不存在于16拍序列中, 属于序列外强制释放状态。
  *         释放后无保持力矩, 输出轴可用手转动, 电机不再发热。
  */
void Motor_Release(uint8_t index)
{
  const Motor_HandleTypeDef *p = &hMotor[index];

  /* 相位1: I01=H, I11=H -> 0%电流, PHASE为无关项 */
  HAL_GPIO_WritePin(p->Pin.IO1_Port, p->Pin.IO1_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(p->Pin.I11_Port, p->Pin.I11_Pin, GPIO_PIN_SET);

  /* 相位2: I02=H, I12=H -> 0%电流, PHASE为无关项 */
  HAL_GPIO_WritePin(p->Pin.IO2_Port, p->Pin.IO2_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(p->Pin.I12_Port, p->Pin.I12_Pin, GPIO_PIN_SET);
}


/**
  * @brief  停止指定电机 (按该电机的StopMode策略处理输出级)
  * @param  index: 电机编号
  * @retval None
  * @note   RELEASE策略 -> 立即脱机断电;
  *         HOLD策略    -> 冻结最后一拍, 持续通电锁轴(发热!)。
  *         注意: HOLD时电流可达100% ITripMax(本电机2.8A),
  *         静止锁轴功耗约9W/台, 两台同时锁轴约18W, 注意散热。
  */
void Motor_Stop(uint8_t index)
{
  hMotor[index].StepsRemain = 0;
  hMotor[index].State       = MOTOR_STATE_IDLE;

  if (hMotor[index].StopMode == MOTOR_STOP_RELEASE)
  {
    Motor_Release(index);
  }
  /* HOLD: 保持最后一拍电平不变, 此处不做任何操作 */
}

/**
  * @brief  指定电机走指定步数
  * @param  index: 电机编号
  * @param  steps: 步数, 大于0有效
  * @param  dir:   方向, +1=正转(CW), -1=反转(CCW)
  * @retval None
  */
void Motor_MoveSteps(uint8_t index, int32_t steps, int8_t dir)
{
  if (index >= MOTOR_NUM)
  {
    return;
  }

  if (steps > 0)
  {
    hMotor[index].Direction   = (dir >= 0) ? MOTOR_DIR_CW : MOTOR_DIR_CCW;
    hMotor[index].StepsRemain = steps;
    hMotor[index].State       = MOTOR_STATE_RUN;
  }
}


/**
  * @brief  指定电机转动指定角度
  * @param  index: 电机编号
  * @param  angle: 目标角度(度), 正数正转, 负数反转
  * @retval None
  * @note   1/4步模式步距角0.45度; 转一圈360度 = 800微步
  */
void Motor_MoveAngle(uint8_t index, float angle)
{
  int32_t steps;

  if (index >= MOTOR_NUM)
  {
    return;
  }

  steps = (int32_t)(fabsf(angle) / hMotor[index].StepAngle + 0.5f);

  if (steps > 0)
  {
    Motor_MoveSteps(index, steps,
                    (angle >= 0.0f) ? MOTOR_DIR_CW : MOTOR_DIR_CCW);
  }
}

/**
  * @brief  单个电机步进处理 (由 Motor_StepHandler 轮询调用)
  * @param  index: 电机编号
  * @retval None
  * @note   两级定时结构(每个电机独立分频, 互不影响):
  *         硬件层: TIM4固定1ms节拍
  *         软件层: 每SpeedMs个节拍输出一拍相序 -> 实际步间隔
  *         速度换算(1/4步800微步/圈):
  *           SpeedMs=1 -> 75 RPM (0.8秒/圈)
  *           SpeedMs=2 -> 37.5 RPM (1.6秒/圈)
  */
void Motor_ProcessOne(uint8_t index)
{
  if (hMotor[index].State == MOTOR_STATE_RUN)
  {
    /* 软件分频: 每SpeedMs毫秒执行一步 */
    hMotor[index].SpeedCounter++;
    if (hMotor[index].SpeedCounter >= hMotor[index].SpeedMs)
    {
      hMotor[index].SpeedCounter = 0U;

      /* 输出当前拍相序 (序列内: 至少一相保持力矩) */
      Motor_SetPhase(index, hMotor[index].CurrentStep);

      /* 拍索引递进: 正转+1/反转-1, +16取模防负数越界 */
      hMotor[index].CurrentStep =
        (uint8_t)((hMotor[index].CurrentStep + hMotor[index].Direction
                   + MOTOR_STEP_TABLE_SIZE) % MOTOR_STEP_TABLE_SIZE);

      /* 走完目标步数后按策略停止 */
      hMotor[index].StepsRemain--;
      if (hMotor[index].StepsRemain <= 0)
      {
        Motor_Stop(index);
      }
    }
  }
  else
  {
    /* 空闲状态: RELEASE策略维持脱机; HOLD策略维持最后一拍 */
    if (hMotor[index].StopMode == MOTOR_STOP_RELEASE)
    {
      Motor_Release(index);
    }
  }
}

/**
  * @brief  电机步进处理函数, 由1ms定时器中断周期性调用
  * @param  None
  * @retval None
  * @note   内部使用软件分频实现速度控制, 无需频繁修改定时器寄存器
  */
void Motor_StepHandler(void)
{
  /* USER CODE BEGIN Motor_StepHandler 0 */

  /* USER CODE END Motor_StepHandler 0 */

  for (uint8_t i = 0U; i < MOTOR_NUM; i++)
  {
    Motor_ProcessOne(i);
  }
}

/**
  * @brief  解析串口指令并控制电机
  * @param  cmd: 指令字符串 (以'\0'结尾)
  * @retval None
  * @note   支持指令格式:
  *           A90\n    正转90度
  *           A-45.5\n 反转45.5度
  *           F200\n   正转200步
  *           R100\n   反转100步
  *           V5\n     速度设为5ms/步
  *           S\n      停止
  */
void Motor_ParseCommand(sUart *bus, sCommRqMsg *rqMsg)
{
  /* USER CODE BEGIN Motor_ParseCommand 0 */

  /* USER CODE END Motor_ParseCommand 0 */
    
//    uint8_t idx = 0U;                        /* 默认电机1 */
    int32_t speed = 0;
//    unsigned long checksum = 0;
    uart1.frameReady = 0;
    uint8_t calcCs = 0;
    sMotorCmd c = {0};
    
    memset(rqMsg->rqData, 0, sizeof(rqMsg->rqData));
    memmove(rqMsg->rqData, bus->rxBuf, bus->rxCnt);
    
    rqMsg->length = bus->rxCnt;
    rqMsg->index = 0;
    rqMsg->header = rqMsg->rqData[rqMsg->index++];
    rqMsg->index++;
    rqMsg->cmd = (rqMsg->rqData[rqMsg->index]<<8) | rqMsg->rqData[rqMsg->index+1];
    rqMsg->index += 2;
    rqMsg->motorId = rqMsg->rqData[rqMsg->index++];
    rqMsg->data2 = (rqMsg->rqData[rqMsg->index]<<8) | rqMsg->rqData[rqMsg->index+1];
    rqMsg->index += 2;
    rqMsg->checksum = rqMsg->rqData[rqMsg->index++];

    calcCs = rqMsg->rqData[0];
    for (uint8_t i = 1; i < 7; i++) {
        calcCs ^= rqMsg->rqData[i];
    }
    if (calcCs != rqMsg->checksum) {
        /* 校验失败, 丢弃该帧 */
        return;
    }

    /* 帧头检查 */
    if (rqMsg->header != 0xAA) {
        return;
    }

    if (rqMsg->motorId >= MOTOR_NUM) {
        return;
    }

    c.cmd     = rqMsg->rqData[4];                /* cmd低字节, 见下方说明 */
    c.motorId = rqMsg->rqData[5];
    c.data2   = (uint16_t)((rqMsg->rqData[6] << 8) | rqMsg->rqData[7 - 1 + 1]);
    Motor_ExecCommand(&c);
}

void Motor_ParseCanMsg(const sCanMsg *m)
{
    sMotorCmd c = {0};

    if (m->frameFormat != 0U || m->remoteTransReq != 0U) return;  /* 只要标准数据帧 */
    if (m->id < 0x100U || m->id > 0x101U)                return;  /* 0x100/0x101 */
    if (m->dataLenCode < 3U)                             return;

    c.cmd     = m->data[0];                          /* CAN: [0]=cmd [1..2]=data2 */
    c.motorId = (uint8_t)(m->id - 0x100U);           /* ★CAN的电机号在ID里, 不在数据里 */
    c.data2   = (uint16_t)((m->data[1] << 8) | m->data[2]);
    Motor_ExecCommand(&c);
}

void Motor_ExecCommand(const sMotorCmd *c)
{
    int32_t speed;

    if (c->motorId >= MOTOR_NUM) return;        /* 两侧共用的合法性检查也放这 */

    switch (c->cmd)
    {
    case 'A': Motor_MoveAngle(c->motorId, (float)c->data2); break;
    case 'F': Motor_MoveSteps(c->motorId, (int32_t)c->data2, MOTOR_DIR_CW); break;
    case 'R': Motor_MoveSteps(c->motorId, (int32_t)c->data2, MOTOR_DIR_CCW); break;
    case 'V':
        speed = (int32_t)c->data2;
        if ((speed >= 1) && (speed <= 255))
            hMotor[c->motorId].SpeedMs = (uint8_t)speed;
        break;
    case 'S': Motor_Stop(c->motorId); break;
    case 'O': hMotor[c->motorId].StopMode = MOTOR_STOP_RELEASE; Motor_Stop(c->motorId); break;
    case 'H': hMotor[c->motorId].StopMode = MOTOR_STOP_HOLD; break;
    case '?': /* Motor_ReportStatus(c->motorId); */ break;
    default:  break;
    }
}

/**
  * @brief  定时器周期溢出中断回调 (HAL弱函数重载)
  * @param  htim: 指向发生中断的定时器句柄
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN HAL_TIM_PeriodElapsedCallback 0 */

  /* USER CODE END HAL_TIM_PeriodElapsedCallback 0 */

  if (htim->Instance == TIM4)
  {
    Motor_StepHandler();
  }
}
