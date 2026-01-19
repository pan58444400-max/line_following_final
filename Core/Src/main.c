/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : 修复版 - 包含串口通信功能的循迹小车
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdlib.h> // 用于 abs() 函数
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

/* USER CODE BEGIN PV */
// --- 串口通信变量 ---
uint8_t rx_data;       // 接收缓冲 (1字节)
uint8_t command = 0;   // 存储解析出的指令 (修复了之前未定义的问题)
volatile uint8_t car_enabled = 0; // 0:禁止循迹, 1:允许循迹
// --- PID 参数 ---
float Kp = 15.0f;
float Kd = 15.0f;
int BASE_SPEED = 300;
int last_error = 0; 
// --- 电机偏差补偿 ---
float SPEED_RATIO_L = 1.0f;  
float SPEED_RATIO_R = 1.0f; 
// --- 丢线处理变量 ---
int last_valid_direction = 0; 
int lost_line_count = 0;      
#define LOST_THRESHOLD  50    
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
void Motor_SetSpeed(int speedL, int speedR);
int Read_Sensor_Error(void);
void Robot_Control_Loop(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

// 微秒级延时函数 (依赖 TIM1)
void delay_us(uint16_t us)
{
    __HAL_TIM_SET_COUNTER(&htim1, 0);
    while (__HAL_TIM_GET_COUNTER(&htim1) < us);
}

// 读取超声波距离 (单位: cm)
float Get_Distance(void)
{
    float distance = 0;
    uint32_t time_count = 0;
    
    // 1. 发送触发信号 (至少10us的高电平)
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_11, GPIO_PIN_SET); // TRIG = 1
    delay_us(15);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_11, GPIO_PIN_RESET); // TRIG = 0
    
    // 2. 等待 Echo 高电平开始 (添加超时防止死循环)
    int timeout = 10000;
    while(HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_12) == GPIO_PIN_RESET)
    {
        timeout--;
        if(timeout == 0) return 999.0; // 超时，认为无障碍或传感器故障
    }
    
    // 3. 开始计时
    __HAL_TIM_SET_COUNTER(&htim1, 0);
    
    // 4. 等待 Echo 变回低电平
    timeout = 50000; // 约50ms超时
    while(HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_12) == GPIO_PIN_SET)
    {
        timeout--;
        if(timeout == 0) break;
    }
    
    // 5. 获取时间并计算距离
    time_count = __HAL_TIM_GET_COUNTER(&htim1);
    
    // 距离 = 时间(us) * 速度(340m/s) / 2
    // 340 m/s = 0.034 cm/us
    distance = time_count * 0.017;
    
    return distance;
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
  MX_TIM2_Init();
  MX_USART1_UART_Init();
  MX_TIM1_Init();
  /* USER CODE BEGIN 2 */
  // 1. 开启 PWM
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1); 
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2); 
  // >>> 【新增】开启 TIM1 用于超声波计时 <<<
  HAL_TIM_Base_Start(&htim1);
  // 2. 初始化蜂鸣器
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_SET); 
  
  // 3. 开启串口接收中断 (核心步骤)
  HAL_UART_Receive_IT(&huart1, &rx_data, 1);
  
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    Robot_Control_Loop(); 
    HAL_Delay(10);        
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

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
/* 修改 HAL_UART_RxCpltCallback 回调函数 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    static int state = 0;
    if (huart->Instance == USART1) {
        if (state == 0 && rx_data == 0xA5) { state = 1; }
        else if (state == 1) { command = rx_data; state = 2; } 
        else if (state == 2 && rx_data == 0x5A) { 
            // --- 解析指令 ---
            if (command == 0x01) {
                // 原有的指令
            }
            // >>>【新增】收到 0x02，允许启动小车 <<<
            if (command == 0x02) {
                car_enabled = 1; 
            }
            state = 0; 
        } else { state = 0; }
        HAL_UART_Receive_IT(&huart1, &rx_data, 1);
    }
}

/* 在 USER CODE BEGIN 4 区域添加发送函数实现 */
void UART_Send_Command(uint8_t cmd) {
    uint8_t tx_buf[3];
    tx_buf[0] = 0xA5;
    tx_buf[1] = cmd;
    tx_buf[2] = 0x5A;
    // 发送数据，超时时间设为10ms
    HAL_UART_Transmit(&huart1, tx_buf, 3, 10);
}
// --- 电机底层驱动 ---
void Motor_SetSpeed(int speedL, int speedR)
{
    // 限幅
    if (speedL > 1000) speedL = 1000;
    if (speedL < -1000) speedL = -1000;
    if (speedR > 1000) speedR = 1000;
    if (speedR < -1000) speedR = -1000;

    // 左电机 (PA2, PA3)
    if (speedL >= 0) {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, GPIO_PIN_SET); 
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3, GPIO_PIN_RESET);   
    } else {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, GPIO_PIN_SET);   
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3, GPIO_PIN_RESET); 
        speedL = -speedL; 
    }

    // 计算补偿
    int final_speed_L = (int)(speedL * SPEED_RATIO_L);
    int final_speed_R = (int)(speedR * SPEED_RATIO_R);

    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, final_speed_L);

    // 右电机 (PA4, PA5)
    if (speedR >= 0) {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET); 
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);   
    } else {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);   
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET); 
        speedR = -speedR;
    }
    
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, final_speed_R); 
}

// 传感器读取
int Read_Sensor_Error(void)
{
    long weighted_sum = 0;
    int active_sensors = 0;
	
	
    
    if(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_0)) { weighted_sum += -70; active_sensors++; }
    if(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_1)) { weighted_sum += -50; active_sensors++; }
    if(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_2)) { weighted_sum += -40; active_sensors++; }
    if(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_3)) { weighted_sum += -30; active_sensors++; }
    if(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_4)) { weighted_sum += -20; active_sensors++; }
    if(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_5)) { weighted_sum += -10; active_sensors++; }
    if(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_6)) { weighted_sum += 10; active_sensors++; }
    if(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7)) { weighted_sum += 20; active_sensors++; }
    if(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_8)) { weighted_sum += 30; active_sensors++; }
    if(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_9)) { weighted_sum += 40; active_sensors++; }
    if(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_10)){ weighted_sum += 50; active_sensors++; }
    if(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_11)){ weighted_sum += 70; active_sensors++; }

    if (active_sensors == 0) return 999; 
    return weighted_sum / active_sensors;
}

// --- 3. 智能控制主循环 (含"仅触发一次"的特殊避障逻辑) ---
void Robot_Control_Loop(void)
{
	// 1. 如果还没收到 K230 的启动指令，就什么都不做，停车
    if (car_enabled == 0) {
        Motor_SetSpeed(0, 0);
        return;
    }
	// ============================================================
    // >>> 【修改】超声波避障逻辑 <<<
    // ============================================================
    static uint8_t has_sent_obstacle_signal = 0; // 静态标志位
    float dist = Get_Distance();

    if (dist > 0.1 && dist < 15.0) // 遇到障碍物
    {
        Motor_SetSpeed(0, 0); // 1. 立刻停车
        
        // 2. 仅在第一次触发时，发送指令 0x05 给 K230
        if (has_sent_obstacle_signal == 0) 
        {
            UART_Send_Command(0x05); // 发送协议: A5 05 5A
            has_sent_obstacle_signal = 1; // 标记已发送，防止刷屏
        }
        
        return; // 直接退出，保持停车状态，等待 K230 处理完毕
    }
	
    // ============================================================
    // 1. 读取传感器
    // ============================================================
    int s0 = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_0);
    int s1 = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_1);
    int s2 = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_2);
    int s3 = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_3);
    
    int s4 = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_4);
    int s5 = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_5);
    int s6 = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_6);
    int s7 = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7);
    
    int s8 = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_8);
    int s9 = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_9);
    int s10 = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_10);
    int s11 = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_11);

    int left_has_black   = s0 || s1 || s2 || s3;
    int mid_has_black    = s4 || s5 || s6 || s7;
    int right_has_black  = s8 || s9 || s10 || s11;
	
	

    // 关键标志位：记录是否已经避障过
    static int has_triggered = 0; 

    // ============================================================
    // 特殊逻辑：检测到全黑 && 且从未执行过
    // ============================================================
    if (left_has_black && mid_has_black && right_has_black && (has_triggered == 0))
    {
        has_triggered = 1;

        // --- 步骤 1: 停车 ---
        Motor_SetSpeed(0, 0);
        
        // 2. 发送开始报警指令 (对应 K230 的红灯+蜂鸣器)
        // 发送协议：头0xA5, 指令0x03, 尾0x5A
        UART_Send_Command(0x03);

        HAL_Delay(2000); // 停车 2 秒 (此时 K230 正在闪烁)

        // >>>【新增】告诉 K230：我要走了，请关闭蜂鸣器和激光 <<<
        UART_Send_Command(0x04); 
        
        // --- 步骤 2: 第一次转向 (保持原有逻辑) ---
        Motor_SetSpeed(500, -300);
        HAL_Delay(280);
        Motor_SetSpeed(300, 300);
        HAL_Delay(700);
        // --- 步骤 3: 直行直到检测到黑线 ---
        Motor_SetSpeed(650, 700);
		HAL_Delay(1875);
		Motor_SetSpeed(-240, 700);
		HAL_Delay(715);
		Motor_SetSpeed(350, 350);
        while (Read_Sensor_Error() == 999) {}
        Motor_SetSpeed(350, 350);
		HAL_Delay(50);
        // --- 步骤 4: 中间段正常循迹 ---
        while (1)
        {
            int temp_error = Read_Sensor_Error();
            if (temp_error == 999) {
				Motor_SetSpeed(-400, 900);
				HAL_Delay(100);
			if (temp_error == 999)break;}
            
            int temp_turn = (int)(Kp * temp_error + Kd * (temp_error - last_error));
            last_error = temp_error; 

            int t_speedL = 500 + temp_turn;
            int t_speedR = 500 - temp_turn;
            Motor_SetSpeed(t_speedL, t_speedR);
            HAL_Delay(1); 
        }

        // --- 步骤 5: 第二次转向 (回正) ---
        Motor_SetSpeed(-400, 900);
        HAL_Delay(800);  

        // --- 步骤 6: 直行直到再次检测到黑线 ---
        Motor_SetSpeed(520, 500);
		HAL_Delay(1520);
	    Motor_SetSpeed(500, -240);
		HAL_Delay(337);
		Motor_SetSpeed(350, 350);
        while (Read_Sensor_Error() == 999) {}
        
        Motor_SetSpeed(300, 150);
        HAL_Delay(70);

        lost_line_count = 0;
        last_error = 0;
        return;
    }

    // ==========================================
    // 正常 PID 循迹
    // ==========================================
    static int last_run_speed = 200; 
    int current_error = Read_Sensor_Error();
    int output_turn = 0;
    int speedL, speedR;
    int dynamic_speed = BASE_SPEED; 

    if (current_error != 999) 
    {
        lost_line_count = 0;
        if (current_error > 0) last_valid_direction = 1; 
        else if (current_error < 0) last_valid_direction = -1;

        int abs_error = abs(current_error);
        if (abs_error < 60) dynamic_speed = 520; else dynamic_speed = 200;
        
        last_run_speed = dynamic_speed;

        output_turn = (Kp * current_error) + (Kd * (current_error - last_error));
        last_error = current_error;

        speedL = dynamic_speed + output_turn;
        speedR = dynamic_speed - output_turn;
    }
    else 
    {
        speedL = last_run_speed;
        speedR = last_run_speed;
    }

    Motor_SetSpeed(speedL, speedR);
}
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
