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
#include "cmsis_os.h"
#include "Encoder.h"
#include "Motor.h"
#include "PID.h"
#include "MPU6050.h"
#include "math.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdlib.h>   /* strtof */
#include <string.h>   /* strtok / strcmp / 字符串处理 */
#include "OLED.h"     /* 0.96 寸 SSD1306，挂在 I2C2(PF0/PF1) */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

I2C_HandleTypeDef hi2c1;
I2C_HandleTypeDef hi2c2;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim5;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
UART_HandleTypeDef huart3;
DMA_HandleTypeDef hdma_usart1_rx;
DMA_HandleTypeDef hdma_usart2_rx;

/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* USER CODE BEGIN PV */

volatile uint16_t adc_raw[8];

/* ================= FreeRTOS 任务句柄与属性 =================
   stack_size 单位是"字"(4字节)，384*4 = 1536 字节。
   优先级从低到高：Idle < Low < BelowNormal < Normal < AboveNormal < High
   数值越小优先级越低，抢占式调度，高优先级就绪就立刻抢 CPU。
*/
osThreadId_t imuTaskHandle;
osThreadId_t commTaskHandle;
osThreadId_t aimTaskHandle;
osThreadId_t debugTaskHandle;
osThreadId_t uiTaskHandle;

const osThreadAttr_t imuTask_attributes = {
  .name = "imuTask",
  .stack_size = 384 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
const osThreadAttr_t commTask_attributes = {
  .name = "commTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
const osThreadAttr_t aimTask_attributes = {
  .name = "aimTask",
  .stack_size = 384 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
const osThreadAttr_t debugTask_attributes = {
  .name = "debugTask",
  .stack_size = 768 * 4,         /* sprintf 很吃栈，单独给 3KB */
  .priority = (osPriority_t) osPriorityBelowNormal,
};
const osThreadAttr_t uiTask_attributes = {
  .name = "uiTask",
  .stack_size = 384 * 4,         /* OLED 驱动 + 整数格式化，1.5KB 足够 */
  .priority = (osPriority_t) osPriorityNormal,
};

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM5_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_I2C2_Init(void);
void StartDefaultTask(void *argument);

/* USER CODE BEGIN PFP */
void StartImuTask(void *argument);
void StartCommTask(void *argument);
void StartAimTask(void *argument);
void StartDebugTask(void *argument);
void StartUiTask(void *argument);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* ==================== 底层驱动 + 平衡控制框架 ==================== */

/* ---- 引脚映射（来自 main.h 的 User Label）----
   左轮方向: LEFT_MOTOR_AIN1=PD12, LEFT_MOTOR_AIN2=PD13, PWM=TIM1_CH1(PE9)
   右轮方向: RIGHT_MOTOR_BIN1=PD14, RIGHT_MOTOR_BIN2=PD15, PWM=TIM1_CH2(PE11)
   编码器:   左轮=TIM5(PA0/PA1), 右轮=TIM2(PA15/PB3)
   8路灰度:  adc_raw[0..7] (ADC1_IN2~IN9)
*/

/* ---- 共享数据（任务与中断之间用，必须 volatile）---- */
volatile int16_t  imu_ax, imu_ay, imu_az, imu_gx, imu_gy, imu_gz; /* 六轴原始值 */
volatile float    AngleAcc;       /* 由加速度计算出得到的角度) */
volatile float    AngleGyro;      /* 由陀螺仪算出得到的角度 */
volatile float    Angle ;         /* 互补滤波后的俯仰角(度) */
volatile float    PWM_Left , PWM_Right; /* 轮速(脉冲/ms) */
volatile float    AvePWM , DifPWM;
volatile int16_t  Encoder_Left , Encoder_Right;  //左右轮编码器的值
volatile float    Speed_Left,Speed_Right;
volatile float    AveSpeed , DifSpeed;
volatile float    gray_error = 0.0f;   /* 灰度加权偏差 -1..+1 */
volatile char BlueSerial_RxPacket[100];
volatile uint8_t BlueSerial_RxFlag;

/* ---- 常量 ---- */
#define PWM_MAX        100       /* 控制量量纲 -100..100；Motor_x_Set 内部 ×84 换成 CCR(0..8400) */
#define Alpha   0.98f     /* 互补滤波：信任陀螺的比重 */
#define AngleMax     30.0f     /* 倾角超此值关电机防摔 */

/* 视觉两个专用按键（PG6/PG7 已被底盘模式占用，这两个只管云台/视觉） */
#define VIS_MODE_Pin         GPIO_PIN_8    /* 视觉模式键：FOLLOW ⇄ SCAN */
#define VIS_MODE_GPIO_Port   GPIOG
#define VIS_LETTER_Pin       GPIO_PIN_9    /* 目标字母键：A..F 循环 */
#define VIS_LETTER_GPIO_Port GPIOG

/* ---- PID 参数（后续可加蓝牙在线调参）---- */
/* 三个环的输出单位完全不同，限幅必须分开给，不能都写 100：
   - AnglePID.Out : 直接就是电机控制量(-100..100)，给 85 是为了留 15 给转向差速，
                    否则 AvePWM 打到 85 后 DifPWM/2 再加进去会被限幅切顶，转向就失效了
   - SpeedPID.Out : 送给 AnglePID.Target，单位是"度"(目标倾角)，±10° 足够把车加速起来
   - TurnPID.Out  : 差分量(-100..100)，30 表示最大 30% 满占空比的左右差速 */
PID_t AnglePID = {					//角度环PID结构体变量，定义的时候同时给部分成员赋初值
	.Kp = 5,						//比例项权重
	.Ki = 0.1,						//积分项权重
	.Kd = 5,						//微分项权重
	
	.OutMax = 85,					//输出限幅的最大值
	.OutMin = -85,					//输出限幅的最小值
	
	.OutOffset = 3,					//输出偏移
	
	.ErrorIntMax = 600,				//误差积分的最大值
	.ErrorIntMin = -600,			//误差积分的最小值
};

PID_t SpeedPID = {					//速度环PID结构体变量
	.Kp = 5,						//比例项权重
	.Ki = 0.1,						//积分项权重
	.Kd = 5,						//微分项权重
	
	.OutMax = 10,					//输出是目标倾角(度)，限 ±10°
	.OutMin = -10,					//输出是目标倾角(度)，限 ±10°
	
	.OutOffset = 3,					//输出偏移
	
	.ErrorIntMax = 600,				//误差积分的最大值
	.ErrorIntMin = -600,			//误差积分的最小值
};

PID_t TurnPID = {					//转向环PID结构体变量
	.Kp = 5,						//比例项权重
	.Ki = 0.1,						//积分项权重
	.Kd = 5,						//微分项权重
	
	.OutMax = 30,					//输出是差分控制量(-100..100)，限 ±30
	.OutMin = -30,					//输出是差分控制量(-100..100)，限 ±30
	
	.OutOffset = 3,					//输出偏移
	
	.ErrorIntMax = 600,				//误差积分的最大值
	.ErrorIntMin = -600,			//误差积分的最小值
};
volatile uint8_t RunFlag = 1;		/* 1=上电即闭环自平衡；倾角超限时会被保护逻辑清0 */

/* ================= 运行模式（循迹 / 手动）================= */
#define MODE_MANUAL   0
#define MODE_TRACK    1

volatile uint8_t g_mode = MODE_MANUAL;   /* 上电默认手动，最安全 */

/* 角度零点微调(单位:度)。机械装配不可能刚好让车直立时 pitch=0，
   差个 1~2° 就会出现"能自己站住、但一直往一个方向匀速走"。
   蓝牙发 [slider,Trim,2.5] 就能在线补掉，不用重新焊传感器。
   注意：AnglePID.Target 每一拍都被 SpeedPID.Out 覆盖，直接改它是无效的，
   所以这里在速度环输出上做叠加。 */
volatile float angle_trim = 0.0f;

/* 循迹模式参数：Target 的单位是"输出轴转/秒(r/s)"，和 Speed_Left 一致
   轮径 65mm → 周长 0.204m，所以 1 r/s ≈ 0.204 m/s，1.0 就是约 0.2m/s */
#define TRACK_SPEED     1.0f     /* 巡航速度，约 0.2m/s，先小后大 */
#define TRACK_TURN_KP   0.15f    /* 灰度偏差满量程(±1)时给出的转向目标(r/s 差速) */

/* ================= 视觉模块（USART3）解析结果 ================= */
volatile int16_t  vision_dx = 0, vision_dy = 0;   /* 像素偏差，右/下为正 */
volatile uint8_t  vision_letter = 0;              /* 识别到的字母：0=无，1..6=A..F */
volatile uint16_t vision_cnt = 0;                 /* 累计收到帧数 */
volatile uint32_t vision_tick = 0;                /* 最后一帧到达时刻(ms) */

/* 下行：告诉 K230 "只报这个字母"。letter=0 表示不限（报置信度最高的）。
   只在目标字母变化时调用，不要每帧发：2 字节 @115200 约 0.17ms，
   但 HAL_UART_Transmit 是阻塞的，放在任务里频繁调用没必要。 */
void Vision_SetTarget(uint8_t letter)
{
  uint8_t t[2];
  t[0] = 0x5A;
  t[1] = letter;
  HAL_UART_Transmit(&huart3, t, 2, 10);
}

/* ================= 视觉伺服（云台瞄准 / 跟随 / 遍寻）================= */

#define VIS_FOLLOW      0    /* 跟随：只认一个字母，丢了在原地小幅摆动找回 */
#define VIS_SCAN        1    /* 遍寻：按 A→F 顺序逐个扫描，找到停一会儿再下一个 */

volatile uint8_t g_vis_mode = VIS_FOLLOW;  /* 当前视觉模式 */
volatile uint8_t vis_target = 0;           /* 跟随模式的字母：0=不限，1..6=A..F */
volatile uint8_t vis_scan   = 1;           /* 遍寻模式当前扫到第几个字母(1..6) */

/* 伺服参数，全部在 20ms 的 aimTask 里用 */
#define VIS_DEADBAND    4        /* 偏差小于 ±4px 就算对准：激光光斑有直径，不设死区会一直抖 */
#define VIS_TIMEOUT_MS  300      /* 超过 300ms 没新帧 = 丢目标 / 视觉掉线 */

#define AIM_KP_PAN      0.6f     /* 每像素走多少步：800px/60° → 0.075°/px × 8.89step/° ≈ 0.67 */
#define AIM_KP_TILT     0.6f
#define AIM_MAX_LEAD    40       /* 目标最多超前当前位置 40 步(≈4.5°)：
                                    大偏差时目标会飙走、云台追不上而冲过头，必须夹住 */

#define PAN_LIMIT       800      /* pan 机械限位 ±800 步 ≈ ±90°，按你的实际行程改 */
#define TILT_LIMIT      400      /* tilt 机械限位 ±400 步 ≈ ±45° */

#define FOLL_SWING_STEP 160      /* 跟随模式丢失后，围绕最后位置左右摆动的幅度(步)≈18° */
#define FOLL_SWING_MS   500      /* 摆动节拍 */

#define SCAN_PAN_STEP   60       /* 遍寻每步横移 60 步 ≈ 6.75°。
                                   为什么要这么小：Axis_Move 每 20ms 最多 8 步 = 400 步/秒，
                                   60 步/150ms 正好 400 步/秒，是机构的上限；
                                   再大就会"目标跑到前面、云台追不上"，实际扫描更慢 */
#define SCAN_PAN_LIMIT  720      /* 扫描范围 ±720 步 ≈ ±81° */
#define SCAN_STEP_MS    150      /* 每 150ms 走一步 = 6.75°/150ms ≈ 45°/s */
#define SCAN_STEPS_LTR  24       /* 每个字母扫 24 步（24×60=1440，正好一趟全范围，约 3.6s） */
#define SCAN_DWELL_MS   800      /* 找到目标后停留 0.8s，看得清再换下一个 */

/* 切换模式：绝对平滑，不制造任何阶跃。
   三个跳变源逐一处理：
   1) 不清 ErrorInt / Error0 / Error1 / Out —— 它们是连续状态。
      清 ErrorInt 会让积分项从当前值瞬间跳到 0；清 Error1 会伪造一次"误差突变"，
      让 Kd 项凭空多出一个 Kd×Error0 的冲击（5° 就是 -25，占 ±85 的 30%）。
      两种都比"带着旧值过去"更不平滑。
   2) 目标归零但不在这一拍生效：1kHz 里的目标斜坡会按每拍 0.02 r/s 把它拉过去，
      1.0 r/s 大约 50ms 才降到 0，所以速度环误差是渐变的。
   3) 不调用 Motor_Stop()：那会把 CCR 在一拍内从当前值打到 0、下一拍再弹回来，
      是最硬的阶跃，比任何 PID 状态跳变都伤。 */
static void Mode_Set(uint8_t m)
{
  /* 同模式再按一次也算"使能"：按当前模式对应的键就是启动 */
  if (m == g_mode) { RunFlag = 1; return; }
  g_mode = m;
	taskENTER_CRITICAL();
  PID_Init(&AnglePID);
  PID_Init(&SpeedPID);
  PID_Init(&TurnPID);
  AvePWM = 0.0f;  DifPWM = 0.0f;
  PWM_Left = 0.0f; PWM_Right = 0.0f;
  taskEXIT_CRITICAL();

  RunFlag = 1;        /* 切模式即启动 */
}

/* 视觉帧：0xAA 0x55 | letter | dxH dxL | dyH dyL（letter 1 字节 + 两个大端 int16）
   letter = 0 表示没找到目标（此时 dx/dy 都是 0），1..6 对应 A..F。
   串口中断里逐字节喂进来；状态机自己找包头，丢一个字节后下一帧仍能对齐。
   注意 (int16_t) 强转不能省，否则负数会变成 6 万多。 */
static void Vision_RxByte(uint8_t b)
{
  static uint8_t st = 0, n = 0, buf[5];

  switch (st) {
    case 0:
      if (b == 0xAA) st = 1;
      break;
    case 1:
      st = (b == 0x55) ? 2 : ((b == 0xAA) ? 1 : 0);
      break;
    default:
      buf[n++] = b;
      if (n >= 5) {
        vision_letter = buf[0];
        vision_dx     = (int16_t)((buf[1] << 8) | buf[2]);
        vision_dy     = (int16_t)((buf[3] << 8) | buf[4]);
        vision_tick   = HAL_GetTick();
        vision_cnt++;
        n = 0;
        st = 0;
      }
      break;
  }
}   /* 平衡环总开关：默认关，站的稳再置1 */


/* ---- 8路灰度加权偏差：-1(最左) .. +1(最右) ----
   数组下标 0..7 对应车头从左到右，权重 -7..+7，OpenCV 式加权。
   当前用 adc_raw 原始值归一（黑线电压低），后续做黑白标定后替换。 */
static float Gray_CalcError(void)
{
  int i;
  float w_sum = 0.0f, v_sum = 0.0f;
  const float weight[8] = {-7,-5,-3,-1, 1, 3, 5, 7};
  const float vmin = 500.0f;   /* TODO: 用实测黑线电压标定 */
  const float vmax = 2500.0f;  /* TODO: 用实测白线电压标定 */
  for (i = 0; i < 8; i++) {
    float v = (float)adc_raw[i];
    if (v < vmin) v = vmin;
    if (v > vmax) v = vmax;
    v = (v - vmin) / (vmax - vmin);   /* 0=最黑, 1=最白 */
    float black = 1.0f - v;            /* 黑度 */
    w_sum += weight[i] * black;
    v_sum += black;
  }
  return (v_sum > 0.5f) ? (w_sum / v_sum / 7.0f) : 0.0f;
}

/* ---- 平衡控制主函数：在 TIM3 1kHz 中断里调用 ----
   只做纯计算 + 写寄存器，不调用 printf / HAL_Delay / I2C 阻塞读。 */
static void Balance_Control_1kHz(void)
{
  /*互补滤波算俯仰角（用中断前由任务刷新好的六轴缓存） 最后要根据设备的情况对gy，angleacc进行调试*/                
  AngleAcc = atan2f(imu_ax, imu_az) /3.1415926f * 180.0f;  //由加速度计换算得到的角度值
  AngleGyro = Angle + (float)imu_gy / 65.5f * 0.001f;       //陀螺仪积分得到的角度值（±500dps → 65.5 LSB/(°/s)）
	Angle = Alpha * AngleGyro+ (1.0f - Alpha) * AngleAcc;   

  /*倾角超限保护：直接关电机 */
  if (fabsf(Angle) > AngleMax) {
    Motor_Stop();
    return;
  }
	/*控制主代码*/
  if (RunFlag) 
		{ 
				/*角度环PID控制*/
				AnglePID.Actual = Angle;	//角度环实际值为Angle
				PID_Update(&AnglePID);		//调用封装好的函数，一步完成PID计算和更新
				AvePWM = -AnglePID.Out;		//角度环的输出值给到电机平均PWM，用于控制前后行进
				
				/*控制量转换*/
				PWM_Left = AvePWM + DifPWM / 2.0f;		//由平均PWM和差分PWM计算得到左轮PWM
				PWM_Right = AvePWM - DifPWM / 2.0f;		//由平均PWM和差分PWM计算得到右轮PWM
				
				/*PWM限幅*/
				/*上式计算后，PWM_Left和PWM_Right可能会超出电机允许的PWM范围，此处将PWM值范围限制在-100~100之内*/
				if (PWM_Left > PWM_MAX) {PWM_Left = PWM_MAX;} else if (PWM_Left < -PWM_MAX) {PWM_Left = -PWM_MAX;}
				if (PWM_Right > PWM_MAX) {PWM_Right = PWM_MAX;} else if (PWM_Right < -PWM_MAX) {PWM_Right = -PWM_MAX;}
				
				/*PWM输出给电机*/
				Motor_L_Set(PWM_Left);		//PWM_Left输出给左轮电机
				Motor_R_Set(PWM_Right);		//PWM_Right输出给右轮电机	
			}
		else
		{
			Motor_Stop();
		}
					/*  读编码器（直接读寄存器，快） */
			Encoder_Left = Encoder_Read(&htim5);
			Encoder_Right = Encoder_Read(&htim2);
		
			/*获取编码器的计次值增量，并计算电机输出轴转速(r/s)*/
			/*编码器 13 线 × 4 倍频 = 52 计数/圈(电机轴)，减速比 30*/
			/*采样窗口 = TIM3 中断周期 1ms = 0.001s*/
			/*输出轴转速 = 增量 / 52 / 0.001 / 30，单位 转/秒*/
			/*1 个脉冲 ≈ 0.64 r/s，低速量化偏粗；若低速抖动明显，把窗口放长到 10ms 取平均*/
			/*轮径 65mm → 1 r/s ≈ 0.204 m/s*/
			Speed_Left  = Encoder_Left  / (13.0f * 4.0f) / 0.001f / 9.6f;
			Speed_Right = Encoder_Right / (13.0f * 4.0f) / 0.001f / 9.6f;
			
			/*信号量转换*/
			AveSpeed = (Speed_Left + Speed_Right) / 2.0f;	//由左轮速度和右轮速度计算得到平均速度
			DifSpeed = Speed_Left - Speed_Right;			//由左轮速度和右轮速度计算得到差分速度
			
			/*执行PID调控程序*/
			if (RunFlag)					//RunFlag非0时，启动PID程序
			{
				/*速度环PID控制*/
				/* 循迹模式：巡航速度固定 + 灰度重心驱动转向。
				   手动模式不动目标，继续用蓝牙摇杆写进来的值。 */
				if (g_mode == MODE_TRACK) {
					gray_error      = Gray_CalcError();
					SpeedPID.Target = TRACK_SPEED;
					TurnPID.Target  = TRACK_TURN_KP * gray_error;
				}
				SpeedPID.Actual = AveSpeed;			//速度环实际值为AveSpeed
				PID_Update(&SpeedPID);				//调用封装好的函数，一步完成PID计算和更新
				AnglePID.Target = SpeedPID.Out + angle_trim;	//速度环输出(目标倾角)+零点微调，构成串级PID
				
				/*转向环PID控制*/
				TurnPID.Actual = DifSpeed;			//转向环实际值为DifSpeed
				PID_Update(&TurnPID);				//调用封装好的函数，一步完成PID计算和更新
				DifPWM = TurnPID.Out;				//转向环的输出值给到电机差分PWM，用于控制左右转弯
			}
}


/* ================= 通信模块：蓝牙指令（USART2 / PD5 PD6）================= */

static uint8_t rx_byte;                 /* HAL 中断单字节接收的落脚点 */

static uint8_t vis_byte;
/* 中断回调：每收到 1 字节就往环形缓冲塞，并立刻重新开启接收 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
	
	
  if (huart->Instance == USART2) {
		
		static uint8_t RxState = 0;		//定义表示当前状态机状态的静态变量
		static uint8_t pRxPacket = 0;	//定义表示当前接收数据位置的静态变量
		uint8_t RxData = rx_byte;			//HAL 中断模式里，UART_Receive_IT 已经把 DR 读进 rx_byte 了
		
		/*使用状态机的思路，依次处理数据包的不同部分*/
		
		/*当前状态为0，接收数据包包头*/
		if (RxState == 0)
		{
			if (RxData == '[' && BlueSerial_RxFlag == 0)		//如果数据确实是包头，并且上一个数据包已处理完毕
			{
				RxState = 1;			//置下一个状态
				pRxPacket = 0;			//数据包的位置归零
			}
		}
		/*当前状态为1，接收数据包数据，同时判断是否接收到了包尾*/
		else if (RxState == 1)
		{
			if (RxData == ']')			//如果收到包尾
			{
				RxState = 0;			//状态归0
				BlueSerial_RxPacket[pRxPacket] = '\0';			//将收到的字符数据包添加一个字符串结束标志
				BlueSerial_RxFlag = 1;	//接收数据包标志位置1，成功接收一个数据包
			}
			else						//接收到了正常的数据
			{
				BlueSerial_RxPacket[pRxPacket] = RxData;		//将数据存入数据包数组的指定位置
				pRxPacket ++;			//数据包的位置自增
			}
		}
		/* HAL 的中断接收是"一次性"的：收满 Size 个字节后自动停掉。
		   不在这里重新开，蓝牙就只能收到开机后的第一个字符，
		   后面全部丢掉，而且不报任何错。 */
		HAL_UART_Receive_IT(&huart2, &rx_byte, 1);
  }
	else if(huart->Instance==USART3){
		static uint8_t vis_RX = 0;		//定义表示当前状态机状态的静态变量
		static uint8_t vis_RXp = 0;	//定义表示当前接收数据位置的静态变量
		uint8_t RxData = vis_byte;
		Vision_RxByte(RxData);			/* 逐字节喂给视觉帧解析状态机 */			//HAL 中断模式里，UART_Receive_IT 已经把 DR 读进 rx_byte 了
		if(vis_RX == 0) //开始接受视觉识别模块的数据
		{
		
		}
		else if(vis_RX == 1)
		{
		
		}
		
		HAL_UART_Receive_IT(&huart3, &vis_byte, 1);
		}
}


/* ================= 云台模块（步进 STEP/DIR，PE2~PE5）================= */

volatile int32_t gimbal_pan_target  = 0;   /* 目标步数，视觉/上位机下发 */
volatile int32_t gimbal_tilt_target = 0;
static int32_t   pan_now = 0, tilt_now = 0;

/* 发 n 个脉冲。period_us 是"一个完整脉冲"的宽度，靠空循环近似，
   精度不高，够开环定位用；要精准后续改用定时器 PWM + DMA。 */
static void Stepper_Pulse(GPIO_TypeDef *port, uint16_t pin,
                          uint16_t n, uint16_t period_us)
{
  uint32_t d = (uint32_t)period_us * 42u;   /* 168MHz 下 1us 约 42 次循环 */
  while (n--) {
    HAL_GPIO_WritePin(port, pin, GPIO_PIN_SET);
    for (volatile uint32_t i = 0; i < d / 2; i++) { __NOP(); }
    HAL_GPIO_WritePin(port, pin, GPIO_PIN_RESET);
    for (volatile uint32_t i = 0; i < d / 2; i++) { __NOP(); }
  }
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
  MX_ADC1_Init();
  MX_I2C1_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM5_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
  MX_I2C2_Init();
  /* USER CODE BEGIN 2 */
	
	HAL_GPIO_WritePin(LASER_TTL_GPIO_Port, LASER_TTL_Pin, GPIO_PIN_RESET);
	
	HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_raw, 8);  
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);           
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);           
	HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);     
	HAL_TIM_Encoder_Start(&htim5, TIM_CHANNEL_ALL);
	
	HAL_TIM_Base_Start_IT(&htim3);     
	Int_MPU6050_Init();                 
	
	/* 蓝牙指令接收：单字节中断 + 环形缓冲，交给 commTask 解析 */
	HAL_NVIC_SetPriority(USART2_IRQn, 6, 0);
	HAL_NVIC_EnableIRQ(USART2_IRQn);

	/* PG6/PG7 是底盘模式键，PG8/PG9 是视觉模式键和目标字母键。
	   CubeMX 里前两个配的是 NOPULL，按键不按时引脚悬空，读数会乱跳、
	   模式自己来回切。这里统一改成上拉输入，按键另一端接 GND。
	   注意 PG8/PG9 不在 .ioc 里，CubeMX 生成代码不会包含它们，
	   所以这两行必须留在 USER CODE 2 区，重新生成才不会被擦掉。 */
	{
		GPIO_InitTypeDef gi;
		gi.Pin   = CHE_SCAN_Pin | CHE_CONTROL_Pin | VIS_MODE_Pin | VIS_LETTER_Pin;
		gi.Mode  = GPIO_MODE_INPUT;
		gi.Pull  = GPIO_PULLUP;
		gi.Speed = GPIO_SPEED_FREQ_LOW;
		HAL_GPIO_Init(CHE_SCAN_GPIO_Port, &gi);
	}
	HAL_UART_Receive_IT(&huart2, &rx_byte, 1);//启动接收
	HAL_UART_Receive_IT(&huart3, &vis_byte, 1);//启动接收
	
  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  imuTaskHandle   = osThreadNew(StartImuTask,   NULL, &imuTask_attributes);
  commTaskHandle  = osThreadNew(StartCommTask,  NULL, &commTask_attributes);
  aimTaskHandle   = osThreadNew(StartAimTask,   NULL, &aimTask_attributes);
  debugTaskHandle = osThreadNew(StartDebugTask, NULL, &debugTask_attributes);
  uiTaskHandle    = osThreadNew(StartUiTask,    NULL, &uiTask_attributes);
  /* 返回 NULL 说明 configTOTAL_HEAP_SIZE 不够分栈了 */
  if (imuTaskHandle == NULL || commTaskHandle == NULL ||
      aimTaskHandle == NULL || debugTaskHandle == NULL ||
      uiTaskHandle  == NULL) {
    Error_Handler();
  }
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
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
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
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

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = ENABLE;
  hadc1.Init.ContinuousConvMode = ENABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 8;
  hadc1.Init.DMAContinuousRequests = ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_2;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_3CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_3;
  sConfig.Rank = 2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_4;
  sConfig.Rank = 3;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_5;
  sConfig.Rank = 4;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_6;
  sConfig.Rank = 5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_7;
  sConfig.Rank = 6;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_8;
  sConfig.Rank = 7;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_9;
  sConfig.Rank = 8;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief I2C2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C2_Init(void)
{

  /* USER CODE BEGIN I2C2_Init 0 */

  /* USER CODE END I2C2_Init 0 */

  /* USER CODE BEGIN I2C2_Init 1 */

  /* USER CODE END I2C2_Init 1 */
  hi2c2.Instance = I2C2;
  hi2c2.Init.ClockSpeed = 400000;   /* OLED 整帧 1024 字节，100k 要 92ms，400k 降到 23ms */
  hi2c2.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 8399;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4294967295;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 83;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 999;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */
	HAL_NVIC_SetPriority(TIM3_IRQn,5,0); 
	HAL_NVIC_EnableIRQ(TIM3_IRQn);

  /* USER CODE END TIM3_Init 2 */

}

/**
  * @brief TIM5 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM5_Init(void)
{

  /* USER CODE BEGIN TIM5_Init 0 */

  /* USER CODE END TIM5_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM5_Init 1 */

  /* USER CODE END TIM5_Init 1 */
  htim5.Instance = TIM5;
  htim5.Init.Prescaler = 0;
  htim5.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim5.Init.Period = 4294967295;
  htim5.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim5.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim5, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim5, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM5_Init 2 */

  /* USER CODE END TIM5_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();
  __HAL_RCC_DMA2_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream5_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream5_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn);
  /* DMA2_Stream0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);
  /* DMA2_Stream2_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream2_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream2_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOE, YAW_STEP_Pin|YAW_DIR_Pin|PITCH_STEP_Pin|PITCH_DIR_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, LED_STATUS_Pin|LED_AIM_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, LEFT_MOTOR_AIN1_Pin|LEFT_MOTOR_AIN2_Pin|RIGHT_MOTOR_BIN1_Pin|RIGHT_MOTOR_BIN2_Pin
                          |LASER_TTL_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : YAW_STEP_Pin YAW_DIR_Pin PITCH_STEP_Pin PITCH_DIR_Pin */
  GPIO_InitStruct.Pin = YAW_STEP_Pin|YAW_DIR_Pin|PITCH_STEP_Pin|PITCH_DIR_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pins : LED_STATUS_Pin LED_AIM_Pin */
  GPIO_InitStruct.Pin = LED_STATUS_Pin|LED_AIM_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : LEFT_MOTOR_AIN1_Pin LEFT_MOTOR_AIN2_Pin RIGHT_MOTOR_BIN1_Pin RIGHT_MOTOR_BIN2_Pin
                           LASER_TTL_Pin */
  GPIO_InitStruct.Pin = LEFT_MOTOR_AIN1_Pin|LEFT_MOTOR_AIN2_Pin|RIGHT_MOTOR_BIN1_Pin|RIGHT_MOTOR_BIN2_Pin
                          |LASER_TTL_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pins : CHE_SCAN_Pin CHE_CONTROL_Pin */
  GPIO_InitStruct.Pin = CHE_SCAN_Pin|CHE_CONTROL_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOG, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* ====================== FreeRTOS 任务实现 ====================== */

/* ---- 云台单轴：把当前步数朝目标推进一步（每周期最多 max_step 步）---- */
static void Axis_Move(int32_t target, int32_t *now,
                      GPIO_TypeDef *step_port, uint16_t step_pin,
                      GPIO_TypeDef *dir_port,  uint16_t dir_pin,
                      int32_t max_step)
{
  int32_t d = target - *now;
  int32_t n;
  if (d == 0) return;
  if (d >  max_step) d =  max_step;
  if (d < -max_step) d = -max_step;
  HAL_GPIO_WritePin(dir_port, dir_pin, (d > 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);
  n = (d > 0) ? d : -d;
  Stepper_Pulse(step_port, step_pin, (uint16_t)n, 400);
  *now += d;
}

/* ---- 1) 姿态采集：200Hz 读 MPU6050，刷新全局缓存 ----
   为什么单独一个任务？I2C 读一次约 1ms 且是阻塞的，
   如果和串口发送混在一个任务里，发送卡住时角度就跟不上，
   1kHz 互补滤波会拿着旧数据积分，车直接抖。 */
void StartImuTask(void *argument)
{
  int16_t ax, ay, az, gx, gy, gz;
  uint32_t next = osKernelGetTickCount();

  for (;;) {
    if (Int_MPU6050_ReadAll(&ax, &ay, &az, &gx, &gy, &gz) == 0) {
      imu_ax = ax; imu_ay = ay; imu_az = az;
      imu_gx = gx; imu_gy = gy; imu_gz = gz;
    }
    next += 5;                                   /* 5ms = 200Hz */
    if ((int32_t)(osKernelGetTickCount() - next) > 0) {
      next = osKernelGetTickCount() + 5;         /* 落后了就重新对齐，别补跑 */
    }
    osDelayUntil(next);
  }
}

/* ---- 2) 指令解析：从环形缓冲取字节，凑成一行再解析 ----
   中断只管收货，解析放任务里做：任务里可以随便用 strtof，
   中断里做浮点解析会把 1kHz 控制环拖爆。 */
void StartCommTask(void *argument)
{
  for (;;) {
    osDelay(1);   /* 没有数据包时必须让出 CPU：commTask 是 AboveNormal，
                     纯空转会把 Normal/BelowNormal 的任务（OLED、上报）全部饿死 */
  if (BlueSerial_RxFlag == 1)		//如果收到数据包
		{
			char* Tag = strtok((char *)BlueSerial_RxPacket, ",");	//提取数据1，定义为标签Tag
			if (strcmp(Tag, "key") == 0)					//Tag为key，收到按键数据包
			{
				char *Name = strtok(NULL, ",");				//提取数据2，定义为按键名称
				char *Action = strtok(NULL, ",");			//提取数据3，定义为按键动作
				
				/* key 现在用来管视觉：换模式、换目标字母。
				   [key,vmode,F] 跟随   [key,vmode,S] 遍寻
				   [key,letter,A] 只认 A（B~F 同理），[key,letter,0] 不限 */
				if (Name != NULL && Action != NULL) {
					if (strcmp(Name, "vmode") == 0) {
						if      (Action[0] == 'F' || Action[0] == 'f') g_vis_mode = VIS_FOLLOW;
						else if (Action[0] == 'S' || Action[0] == 's') g_vis_mode = VIS_SCAN;
					}
					else if (strcmp(Name, "letter") == 0) {
						char c = Action[0];
						if      (c >= 'A' && c <= 'F') vis_target = (uint8_t)(c - 'A' + 1);
						else if (c >= 'a' && c <= 'f') vis_target = (uint8_t)(c - 'a' + 1);
						else if (c >= '1' && c <= '6') vis_target = (uint8_t)(c - '0');
						else                           vis_target = 0;   /* 其它一律当"不限" */
					}
				}
			}
			else if (strcmp(Tag, "mode") == 0)				//Tag为mode，切换运行模式
			{
				char *V = strtok(NULL, ",");				//第2段：T/Track/1 进循迹，M/Manual/0 进手动
				if (V != NULL) {
					if      (!strcmp(V, "T") || !strcmp(V, "Track")  || !strcmp(V, "1")) Mode_Set(MODE_TRACK);
					else if (!strcmp(V, "M") || !strcmp(V, "Manual") || !strcmp(V, "0")) Mode_Set(MODE_MANUAL);
				}
			}
			else if (strcmp(Tag, "slider") == 0)			//Tag为slider，收到滑杆数据包
			{
				char *Name = strtok(NULL, ",");				//提取数据2，定义为滑杆名称
				char *Value = strtok(NULL, ",");			//提取数据3，定义为滑杆值
				
				/*执行滑杆操作*/
				if (strcmp(Name, "AngleKp") == 0)			//如果滑杆名称是AngleKp
				{
					AnglePID.Kp = atof(Value);				//则把滑杆值赋值给角度环Kp
				}
				else if (strcmp(Name, "AngleKi") == 0)		//如果滑杆名称是AngleKi
				{
					AnglePID.Ki = atof(Value);				//则把滑杆值赋值给角度环Ki
				}
				else if (strcmp(Name, "AngleKd") == 0)		//如果滑杆名称是AngleKd
				{
					AnglePID.Kd = atof(Value);				//则把滑杆值赋值给角度环Kd
				}
				else if (strcmp(Name, "SpeedKp") == 0)		//如果滑杆名称是SpeedKp
				{
					SpeedPID.Kp = atof(Value);				//则把滑杆值赋值给速度环Kp
				}
				else if (strcmp(Name, "SpeedKi") == 0)		//如果滑杆名称是SpeedKi
				{
					SpeedPID.Ki = atof(Value);				//则把滑杆值赋值给速度环Ki
				}
				else if (strcmp(Name, "SpeedKd") == 0)		//如果滑杆名称是SpeedKd
				{
					SpeedPID.Kd = atof(Value);				//则把滑杆值赋值给速度环Kd
				}
				else if (strcmp(Name, "TurnKp") == 0)		//如果滑杆名称是TurnKp
				{
					TurnPID.Kp = atof(Value);				//则把滑杆值赋值给转向环Kp
				}
				else if (strcmp(Name, "TurnKi") == 0)		//如果滑杆名称是TurnKi
				{
					TurnPID.Ki = atof(Value);				//则把滑杆值赋值给转向环Ki
				}
				else if (strcmp(Name, "TurnKd") == 0)		//如果滑杆名称是TurnKd
				{
					TurnPID.Kd = atof(Value);				//则把滑杆值赋值给转向环Kd
				}
				else if (strcmp(Name, "Offset") == 0)		//如果滑杆名称是Offset
				{
					AnglePID.OutOffset = atof(Value);		//则把滑杆值赋值给OutOffset
				}
				else if (strcmp(Name, "Trim") == 0)			//如果滑杆名称是Trim
				{
					angle_trim = atof(Value);				//角度零点微调(度)，补机械装配偏差
				}
			}
			else if (strcmp(Tag, "joystick") == 0)			//Tag为joystick，收到摇杆数据包
			{
				int8_t LH = atoi(strtok(NULL , ","));		//提取数据2，定义为摇杆值LH
				int8_t LV = atoi(strtok(NULL , ","));		//提取数据3，定义为摇杆值LV
				int8_t RH = atoi(strtok(NULL , ","));		//提取数据4，定义为摇杆值RH
				int8_t RV = atoi(strtok(NULL , ","));		//提取数据5，定义为摇杆值RV
				
				/*执行摇杆操作*/
				SpeedPID.Target =LV  / 25.0f;	//摇杆值LV缩放后，控制速度环目标值，前后行进控制
				TurnPID.Target = RH / 25.0f;			//摇杆值RH缩放后，控制转向环目标值，左右转弯控制
			}
			
			BlueSerial_RxFlag = 0;				//处理完成后，标志位置0，允许接收下一个数据包
		}
  }
}
/* ---- 3) 云台：视觉伺服，20ms 一拍 ----
   两种视觉模式共用同一套 LOCK 内核，区别只在"丢了目标以后干什么"：
     跟随 FOLLOW：围绕最后锁定的位置左右摆动，等目标自己回到视野
     遍寻 SCAN  ：按 A→F 逐个字母横扫，一趟扫完换下一个
   增量式控制：图像约 30fps、本任务 50Hz，所以**每来一帧才把 Kp×偏差累加一次**。
   如果每 20ms 都加，同一个 dx 会被重复积分，云台直接冲过头来回荡。 */

static uint8_t  aim_state = 0;       /* 0=还没锁定过 1=锁定中 2=丢失搜索 */
static int32_t  aim_hold  = 0;       /* 最后瞄准的位置，丢失后围绕它找 */
static uint32_t aim_t_st  = 0;       /* 进入当前状态的时刻（遍寻用它算停留） */
static uint32_t aim_t_stp = 0;       /* 扫描/摆动节拍 */
static uint32_t aim_frame = 0;       /* 已处理过的最后一帧时刻，防重复积分 */
static int8_t   aim_dir   = 1;       /* 扫描/摆动方向 */
static uint8_t  aim_steps = 0;       /* 当前字母已经扫了几步 */
static uint8_t  aim_want  = 0xFF;    /* 已下发给 K230 的目标字母，0xFF=还没发过 */

/* 只夹机械限位：搜索、扫描时用 */
static void Aim_LimitPan(void)
{
  if (gimbal_pan_target >  PAN_LIMIT) gimbal_pan_target =  PAN_LIMIT;
  if (gimbal_pan_target < -PAN_LIMIT) gimbal_pan_target = -PAN_LIMIT;
}
static void Aim_LimitTilt(void)
{
  if (gimbal_tilt_target >  TILT_LIMIT) gimbal_tilt_target =  TILT_LIMIT;
  if (gimbal_tilt_target < -TILT_LIMIT) gimbal_tilt_target = -TILT_LIMIT;
}
/* 视觉积分时还要夹"超前量"：目标离当前位置太远，云台一晚追不上就冲过头 */
static void Aim_LeadPan(void)
{
  Aim_LimitPan();
  if (gimbal_pan_target - pan_now >  AIM_MAX_LEAD) gimbal_pan_target = pan_now + AIM_MAX_LEAD;
  if (gimbal_pan_target - pan_now < -AIM_MAX_LEAD) gimbal_pan_target = pan_now - AIM_MAX_LEAD;
}
static void Aim_LeadTilt(void)
{
  Aim_LimitTilt();
  if (gimbal_tilt_target - tilt_now >  AIM_MAX_LEAD) gimbal_tilt_target = tilt_now + AIM_MAX_LEAD;
  if (gimbal_tilt_target - tilt_now < -AIM_MAX_LEAD) gimbal_tilt_target = tilt_now - AIM_MAX_LEAD;
}

/* 遍寻：换下一个字母。从当前位置接着反向扫，不回去，省一趟行程 */
static void Aim_ScanNext(void)
{
  vis_scan++;
  if (vis_scan > 6) vis_scan = 1;
  aim_state = 2;
  aim_t_st  = HAL_GetTick();
  aim_t_stp = HAL_GetTick();
  aim_steps = 0;
}

void StartAimTask(void *argument)
{
  uint32_t now;
  uint8_t  want, fresh, hit;
  uint8_t  last_vmode = 0xFF;

  for (;;) {
    now = HAL_GetTick();

    /* ---- 0. 模式变了就重置状态机，并强制重发目标字母 ---- */
    if (g_vis_mode != last_vmode) {
      last_vmode = g_vis_mode;
      aim_state  = 0;
      aim_want   = 0xFF;
      aim_dir    = 1;
      aim_steps  = 0;
      aim_frame  = 0;
      if (g_vis_mode == VIS_SCAN) vis_scan = 1;
    }

    /* ---- 1. 本拍该要哪个字母，变了才下发（下行只在变化时发，不每帧发） ---- */
    want = (g_vis_mode == VIS_SCAN) ? vis_scan : vis_target;
    if (want != aim_want) {
      aim_want = want;
      Vision_SetTarget(want);
    }

    /* ---- 2. 这一帧到底算不算"看到目标" ---- */
    fresh = (vision_tick != 0) && ((now - vision_tick) < VIS_TIMEOUT_MS);
    if      (!fresh)   hit = 0;                                /* 视觉掉线，按丢失处理 */
    else if (want == 0) hit = (vision_letter != 0);            /* 不限：看到谁算谁 */
    else                hit = (vision_letter == want);         /* 只认指定字母 */

    /* ---- 3. 状态机 ---- */
    if (hit) {
      if (aim_state != 1) {                  /* 刚锁定 */
        aim_state = 1;
        aim_t_st  = now;
      }
      aim_hold = pan_now;                    /* 一直记住最后瞄准的位置 */

      /* 每帧只积分一次：dx 只有新帧到达时才变，重复加就是重复纠偏 */
      if (vision_tick != aim_frame) {
        aim_frame = vision_tick;
        if (vision_dx >  VIS_DEADBAND || vision_dx < -VIS_DEADBAND ||
            vision_dy >  VIS_DEADBAND || vision_dy < -VIS_DEADBAND) {
          gimbal_pan_target  += (int32_t)((float)vision_dx * AIM_KP_PAN);
          gimbal_tilt_target += (int32_t)((float)vision_dy * AIM_KP_TILT);
          Aim_LeadPan();
          Aim_LeadTilt();
        }
      }

      /* 遍寻：瞄准并停留够了，换下一个字母 */
      if (g_vis_mode == VIS_SCAN && (now - aim_t_st) >= SCAN_DWELL_MS) {
        Aim_ScanNext();
      }
    } else {
      if (aim_state == 1) {                  /* 刚丢失 */
        aim_state = 2;
        aim_t_st  = now;
        aim_t_stp = now;
        aim_dir   = 1;
        aim_steps = 0;
      }

      if (g_vis_mode == VIS_FOLLOW) {
        /* 跟随：围绕最后位置 ±FOLL_SWING_STEP 来回摆，等目标回到视野 */
        if ((now - aim_t_stp) >= FOLL_SWING_MS) {
          aim_t_stp = now;
          aim_dir   = -aim_dir;
          gimbal_pan_target = aim_hold + (int32_t)aim_dir * FOLL_SWING_STEP;
          Aim_LimitPan();
        }
      } else {
        /* 遍寻：一边等这个字母一边横扫，一趟扫完就换下一个 */
        if (aim_steps >= SCAN_STEPS_LTR) {
          Aim_ScanNext();
        } else if ((now - aim_t_stp) >= SCAN_STEP_MS) {
          aim_t_stp = now;
          aim_steps++;
          gimbal_pan_target += (int32_t)aim_dir * SCAN_PAN_STEP;
          if (gimbal_pan_target >=  SCAN_PAN_LIMIT) {
            gimbal_pan_target =  SCAN_PAN_LIMIT; aim_dir = -1;    /* 到右边界掉头 */
          }
          if (gimbal_pan_target <= -SCAN_PAN_LIMIT) {
            gimbal_pan_target = -SCAN_PAN_LIMIT; aim_dir =  1;    /* 到左边界掉头 */
          }
        }
      }
    }

    Axis_Move(gimbal_pan_target,  &pan_now,
              YAW_STEP_GPIO_Port,   YAW_STEP_Pin,
              YAW_DIR_GPIO_Port,    YAW_DIR_Pin,   8);
    Axis_Move(gimbal_tilt_target, &tilt_now,
              PITCH_STEP_GPIO_Port, PITCH_STEP_Pin,
              PITCH_DIR_GPIO_Port,  PITCH_DIR_Pin, 8);
    osDelay(20);
  }
}

/* ---- 4) 调试上报：100Hz→10Hz 打包发串口1 ----
   优先级最低：串口发送会被其他任务随时抢占，
   发不完也不影响控制，最多这一帧数据晚一点。 */
void StartDebugTask(void *argument)
{
  char buf[160];
  int  n;

  for (;;) {
    n = sprintf(buf, "SpeedLeft :%f,SpeedRight :%f,PWMLeft :%f.PWMRight :%f,Mode: %s",
		Speed_Left,Speed_Right,PWM_Left,PWM_Right,(g_mode ? "MODE_TRACK" : "MODE_MANUAL"));
                
    HAL_UART_Transmit(&huart1, (uint8_t *)buf, (uint16_t)n, 50);
    osDelay(100);
  }
}

/* ---- 5) 人机界面：按键切模式 + OLED 10Hz 刷新 ----
   OLED 走 I2C2(PF0/PF1)，和 MPU6050 的 I2C1 是两条独立总线，
   刷屏那几毫秒不会挡住 IMU 采样。 */
/* PG8：视觉模式 FOLLOW ⇄ SCAN。
   这里只改 g_vis_mode，状态机复位由 aimTask 开头那段 last_vmode 检测负责，
   重复写一遍反而会和它冲突。 */
static void Vis_ToggleMode(void)
{
  g_vis_mode = (g_vis_mode == VIS_FOLLOW) ? VIS_SCAN : VIS_FOLLOW;
}

/* PG9：目标字母循环。
   两种模式改的是不同变量，不能合成一句：
   - 跟随模式改 vis_target（0=不限，1..6=A..F），循环 不限→A→..→F→不限
   - 遍寻模式直接复用 Aim_ScanNext()，它除了字母 +1 还会重置
     aim_state / aim_steps / aim_t_stp。少了这个重置，按完键 OLED 上
     T 已经变了，但云台还在把旧字母这一趟扫完，看起来像按键没生效。 */
static void Vis_NextLetter(void)
{
  if (g_vis_mode == VIS_SCAN) {
    Aim_ScanNext();
  } else {
    vis_target = (vis_target >= 6) ? 0 : (uint8_t)(vis_target + 1);
  }
}

static void Key_Scan(void)
{
  static uint8_t c1 = 0, c2 = 0;      /* 连续按下计数 */
  static uint8_t l1 = 0, l2 = 0;      /* 触发锁存，松开才复位 */
  static uint8_t c3 = 0, c4 = 0;      /* 视觉模式键 / 字母键的计数 */
  static uint8_t l3 = 0, l4 = 0;

  if (HAL_GPIO_ReadPin(CHE_SCAN_GPIO_Port, CHE_SCAN_Pin) == GPIO_PIN_RESET) {
    if (c1 < 3) c1++;
    if (c1 >= 2 && !l1) { l1 = 1; Mode_Set(MODE_TRACK); }   /* 第2次采样仍按下 → 确认 */
  } else { c1 = 0; l1 = 0; }

  if (HAL_GPIO_ReadPin(CHE_CONTROL_GPIO_Port, CHE_CONTROL_Pin) == GPIO_PIN_RESET) {
    if (c2 < 3) c2++;
    if (c2 >= 2 && !l2) { l2 = 1; Mode_Set(MODE_MANUAL); }
  } else { c2 = 0; l2 = 0; }

  if (HAL_GPIO_ReadPin(VIS_MODE_GPIO_Port, VIS_MODE_Pin) == GPIO_PIN_RESET) {
    if (c3 < 3) c3++;
    if (c3 >= 2 && !l3) { l3 = 1; Vis_ToggleMode(); }
  } else { c3 = 0; l3 = 0; }

  if (HAL_GPIO_ReadPin(VIS_LETTER_GPIO_Port, VIS_LETTER_Pin) == GPIO_PIN_RESET) {
    if (c4 < 3) c4++;
    if (c4 >= 2 && !l4) { l4 = 1; Vis_NextLetter(); }
  } else { c4 = 0; l4 = 0; }
}

/* 字母编号 → 屏幕上的单个字符。0 表示"没有"，显示 '-' */
static const char *Vis_LetterStr(uint8_t l)
{
  static const char *tbl[7] = {"-", "A", "B", "C", "D", "E", "F"};
  if (l > 6) l = 0;
  return tbl[l];
}

static void Ui_Draw(void)
{
  /* 第1行：模式 + 平衡开关 R + 激光 L */
  OLED_ShowStr(0, 0, (g_mode == MODE_TRACK) ? "TRACK " : "MANUAL");
  OLED_ShowStr(56, 0, "R");
  OLED_ShowInt(64, 0, RunFlag, 1);
  OLED_ShowStr(80, 0, "L");
  OLED_ShowInt(88, 0, (HAL_GPIO_ReadPin(LASER_TTL_GPIO_Port, LASER_TTL_Pin) == GPIO_PIN_SET), 1);

  /* 第2行：云台两轴当前步数 */
  OLED_ShowStr(0, 2, "PN");
  OLED_ShowInt(16, 2, pan_now, 5);
  OLED_ShowStr(56, 2, "TL");
  OLED_ShowInt(72, 2, tilt_now, 5);

  /* 第3行：视觉偏差（像素） */
  OLED_ShowStr(0, 4, "DX");
  OLED_ShowInt(16, 4, vision_dx, 5);
  OLED_ShowStr(56, 4, "DY");
  OLED_ShowInt(72, 4, vision_dy, 5);

  /* 第4行：视觉模式 + 识别到的字母 + 目标字母 + 距最后一帧的毫秒数
     FOLLOW/SCAN = 视觉模式；L: 这一帧真正识别到的；T: 现在要它找的；
     最后 3 位 = 距最后一帧多少毫秒，这个数一直变大就是视觉掉线了。
     （原来的帧计数 vision_cnt 挤不下，用这个时延代替，时延小就说明在收） */
  OLED_ShowStr(0, 6, (g_vis_mode == VIS_SCAN) ? "SCAN  " : "FOLLOW");
  OLED_ShowStr(48, 6, "L:");
  OLED_ShowStr(64, 6, Vis_LetterStr(vision_letter));
  OLED_ShowStr(80, 6, "T:");
  OLED_ShowStr(96, 6, Vis_LetterStr((g_vis_mode == VIS_SCAN) ? vis_scan : vis_target));
  OLED_ShowInt(104, 6, (vision_tick == 0) ? 0 : (int32_t)(HAL_GetTick() - vision_tick), 3);
	
	/*OLED_ShowStr(0, 8, "people");
  OLED_ShowInt(8, 6, vision_cnt, 5);
  OLED_ShowStr(56, 6, "T");
  OLED_ShowInt(64, 6, (vision_tick == 0) ? 0 : (int32_t)(HAL_GetTick() - vision_tick), 5);*/
}

void StartUiTask(void *argument)
{
  uint8_t tick = 0;

  OLED_Init();
  OLED_Clear();
  OLED_Refresh();

  for (;;) {
    Key_Scan();
    if (++tick >= 5) {        /* 20ms × 5 = 100ms，10Hz */
      tick = 0;
      Ui_Draw();
      OLED_Refresh();         /* 只发内容变过的页 */
    }
    osDelay(20);
  }
}

/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN 5 */
  /* 系统监控任务（原来这里又读 IMU 又发串口，现在都拆走了）：
     只保留心跳灯：500ms 翻转一次，灯在闪 = 调度器还活着。
     倾角保护全部交给 TIM3 的 1kHz 中断（即时，且角度恢复后能自动继续闭环）。
     这里不再做锁存式强制关断——它 500ms 才检查一次，而且一旦把 RunFlag 清 0
     就永久停住，车躺下再扶起来也起不来，和"上电自动站"冲突。 */
  for (;;) {
    HAL_GPIO_TogglePin(LED_STATUS_GPIO_Port, LED_STATUS_Pin);
    osDelay(500);
  }
  /* USER CODE END 5 */
}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM6 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM6)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */
	if (htim->Instance == TIM3) {
    Balance_Control_1kHz();   /* 1kHz balance loop, pure math only */
    }

  /* USER CODE END Callback 1 */
}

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
