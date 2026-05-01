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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "lcd.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define DHT11_PORT GPIOB	//Used for Temp sensor
#define DHT11_PIN  GPIO_PIN_6
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim5;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
uint8_t Rh_byte1, Rh_byte2, Temp_byte1, Temp_byte2, SUM, Presence;
uint8_t TEMP, RH;	//Temp Sensor variables

uint8_t SPD = 0; //These are used to control the speed and turn the system on/off
uint8_t IO = 1;
uint8_t Pow = 1;
static uint8_t lastRockerState = 0xFF;


volatile uint8_t bitCount = 0;
volatile uint8_t isStartCaptured = 0;
volatile uint32_t receivedData = 0;
static volatile uint8_t isRisingCaptured = 0;
static volatile uint32_t IC_Value = 0;
volatile uint32_t isrFireCount = 0;	//IR Reciever variables

volatile uint8_t irBusy = 0;
volatile uint32_t irDoneTime = 0;

char buffer[16]; //Used to convert variables to strings

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM5_Init(void);
/* USER CODE BEGIN PFP */
void uint32_2_hex(uint32_t data, uint8_t *pData);

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
    IC_Value = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);
    __HAL_TIM_SET_COUNTER(htim, 0);

    // Start pulse (~9ms = ~550 ticks at 10us)
    if(800 < IC_Value && 1600 > IC_Value)
    {
    	irBusy = 1;
        bitCount = 0;
        receivedData = 0;
        isStartCaptured = 1;
    }
    // Data bits
    else if(1 == isStartCaptured && 32 > bitCount)
    {
        // 0 bit (~113 ticks)
        if(90 < IC_Value && 140 > IC_Value)
            receivedData &= ~(1 << bitCount);
        // 1 bit (~224 ticks)
        if(200 < IC_Value && 260 > IC_Value)
            receivedData |= (1 << bitCount);

        bitCount++;

        if(bitCount == 32)
            HAL_TIM_IC_Stop_IT(&htim1, TIM_CHANNEL_1);
    }
}
//Function to convert HI/LO signals from IR reciever to bits

// BA45FF00 is POWER

// F807FF00 is DOWN

// F609FF00 is UP

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

void delay_us(uint16_t us) {
    __HAL_TIM_SET_COUNTER(&htim2, 0);
    while (__HAL_TIM_GET_COUNTER(&htim2) < us);
}

//Function below is used for COM port communication
void UART_SendUInt8(uint8_t val, const char *suffix) {
    uint8_t buf[8];
    uint8_t idx = 0;
    uint8_t tmp[3];
    uint8_t tlen = 0;

    if (val == 0) {
        tmp[tlen++] = '0';
    } else {
        uint8_t v = val;
        while (v > 0) {
            tmp[tlen++] = '0' + (v % 10);
            v /= 10;
        }
    }
    for (int i = tlen - 1; i >= 0; i--)
        buf[idx++] = tmp[i];

    HAL_UART_Transmit(&huart2, buf, idx, HAL_MAX_DELAY);

    uint8_t slen = 0;
    while (suffix[slen]) slen++;
    HAL_UART_Transmit(&huart2, (uint8_t*)suffix, slen, HAL_MAX_DELAY);
}

//Sets sensor to output mode
void DHT11_SetOutput(void) {
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin   = DHT11_PIN;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(DHT11_PORT, &GPIO_InitStruct);
}
//Dunction to set sensor to input mode, we dont use it but I copied the DHT11 code form a website
void DHT11_SetInput(void) {
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin  = DHT11_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(DHT11_PORT, &GPIO_InitStruct);
}

//Starts the DHT11 sensor
void DHT11_Start (void)
{
	 DHT11_SetOutput();
	    HAL_GPIO_WritePin(DHT11_PORT, DHT11_PIN, GPIO_PIN_RESET);
	    delay_us(18000);
	    HAL_GPIO_WritePin(DHT11_PORT, DHT11_PIN, GPIO_PIN_SET);
	    delay_us(30);                // host releases line high for 20-40us
	    DHT11_SetInput();
}
//Checks the response from DHT11, with failsafe error codes
uint8_t Check_Response(void)
{
    uint8_t Response = 0;
    uint32_t timeout;

    delay_us(40);

    if (!(HAL_GPIO_ReadPin(DHT11_PORT, DHT11_PIN)))
    {
        delay_us(80);
        if (HAL_GPIO_ReadPin(DHT11_PORT, DHT11_PIN))
            Response = 1;
        else
            Response = -1;
    }
    else
    {
        uint8_t m[] = "FAIL: sensor did not pull low\r\n";
        HAL_UART_Transmit(&huart2, m, sizeof(m)-1, HAL_MAX_DELAY);
        return 0;
    }

    // Wait for pin to go low with timeout
    timeout = 10000;
    while (HAL_GPIO_ReadPin(DHT11_PORT, DHT11_PIN))
    {
        if (--timeout == 0)
        {
            uint8_t m[] = "FAIL: stuck high after response\r\n";
            HAL_UART_Transmit(&huart2, m, sizeof(m)-1, HAL_MAX_DELAY);
            return 0;
        }
    }

    return Response;
}
//Reads the DHT11
uint8_t DHT11_Read(void)
{
    uint8_t i = 0;
    uint32_t timeout;

    for (int j = 0; j < 8; j++)
    {
        // Wait for pin to go high
        timeout = 10000;
        while (!(HAL_GPIO_ReadPin(DHT11_PORT, DHT11_PIN)))
        {
            if (--timeout == 0)
            {
                uint8_t m[] = "FAIL: stuck low during read\r\n";
                HAL_UART_Transmit(&huart2, m, sizeof(m)-1, HAL_MAX_DELAY);
                return 0;
            }
        }

        delay_us(40);

        if (HAL_GPIO_ReadPin(DHT11_PORT, DHT11_PIN))
            i |= (1 << (7 - j));
        else
            i &= ~(1 << (7 - j));

        // Wait for pin to go low
        timeout = 10000;
        while (HAL_GPIO_ReadPin(DHT11_PORT, DHT11_PIN))
        {
            if (--timeout == 0)
            {
                uint8_t m[] = "FAIL: stuck high during read\r\n";
                HAL_UART_Transmit(&huart2, m, sizeof(m)-1, HAL_MAX_DELAY);
                return 0;
            }
        }
    }

    return i;
}


//This function is used to transform the time spent high/low from the IR reciever and transforms that to hex
void uint32_2_hex(uint32_t data, uint8_t *pData)
{
	for (int i=7; i >= 0; i--){
			uint8_t nibble = (data >> (4 * i)) & 0xF;
			if(nibble <10){
				pData[7-i] = '0' + nibble;
			}
			else {
				pData[7-i] = 'A' + (nibble - 10);
			}
	}
	pData[8] = '\n';
	pData[9] ='\r';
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
  MX_USART2_UART_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM5_Init();
  /* USER CODE BEGIN 2 */

  uint8_t rockerNow = HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_1);

  HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_2);
 __HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_2, 0);
  HAL_TIM_IC_Start_IT(&htim1, TIM_CHANNEL_1);
  HAL_TIM_Base_Start(&htim2);
  HAL_Delay(100);
//Those lines start the timers

//This code starts the LCD
  Lcd_PortType ports[] = {GPIOC, GPIOC, GPIOC, GPIOC}	;
  Lcd_PinType pins [] = {GPIO_PIN_5, GPIO_PIN_6, GPIO_PIN_7, GPIO_PIN_8};
  Lcd_HandleTypeDef lcd;

  lcd = Lcd_create(ports, pins, GPIOC, GPIO_PIN_2, GPIOC, GPIO_PIN_4, LCD_4_BIT_MODE);
  HAL_Delay(50);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {

	  if (lastRockerState == 0xFF) {
	      // First loop iteration — just capture state, don't act
	      lastRockerState = rockerNow;
	  }
	  else if (rockerNow != lastRockerState) {
	      Pow ^= 1;
	      lastRockerState = rockerNow;
	  }

	  if (Pow == 1){

		  if (bitCount >= 32) {
	         uint8_t hexCode[10] = {0};
	         uint32_2_hex(receivedData, hexCode);
	         HAL_UART_Transmit(&huart2, hexCode, 10, HAL_MAX_DELAY);

	         //This will change the speed variable of the fan based off the IR and reset the IR variable
	        	 	      if (receivedData == 0xBA45FF00){
	        	 	    	  Pow = 0;
	        	 	    	  receivedData = 0;
	        	 	      }
	        	 	      else if (receivedData == 0xF609FF00 && SPD!=2){
	        	 	    	  SPD+= 1;
	        	 	    	  receivedData = 0;
	        	 	      }
	        	 	      else if (receivedData == 0xF807FF00 && SPD!=0) {
	        	 	    	  SPD-= 1;
	        	 	    	  receivedData = 0;
	        	 	      }

	         bitCount = 0;
	         receivedData = 0;
	         isStartCaptured = 0;
	         irBusy = 0;
	         irDoneTime = HAL_GetTick();
	         HAL_TIM_IC_Start_IT(&htim1, TIM_CHANNEL_1);
	     }


	  	  //This reads the IR scanner
	   if(32 <= bitCount)
	    {
	        uint8_t hexCode[10] = {0};
	        uint32_2_hex(receivedData, hexCode);
	        HAL_UART_Transmit(&huart2, hexCode, 10, HAL_MAX_DELAY);
	        HAL_Delay(500);
	        bitCount = 0;
	        receivedData = 0;
	        isStartCaptured = 0;
	        HAL_TIM_IC_Start_IT(&htim1, TIM_CHANNEL_1);
	    }

	   //This works with the temp and humidity sensor
	// DHT11_SetOutput();
	// HAL_GPIO_WritePin(DHT11_PORT, DHT11_PIN, GPIO_PIN_RESET);
	 	   //   uint8_t m1[] = "Pin pulled low\r\n";	//Trounleshooting
	 	   //   HAL_UART_Transmit(&huart2, m1, sizeof(m1)-1, HAL_MAX_DELAY);	//Troubleshooting
	// HAL_Delay(100);
	// HAL_GPIO_WritePin(DHT11_PORT, DHT11_PIN, GPIO_PIN_SET);
	 	  //    uint8_t m2[] = "Pin released high\r\n";	//Troubleshooting
	 	  //    HAL_UART_Transmit(&huart2, m2, sizeof(m2)-1, HAL_MAX_DELAY);  //Troubleshooting lines
	 //HAL_Delay(100);


	   static uint32_t lastDHT = 0;
	   if (HAL_GetTick() - lastDHT > 10000 && bitCount == 0 && isStartCaptured == 0 && HAL_GetTick() - irDoneTime > 200) {  // Read every 10 seconds
		    HAL_TIM_IC_Stop_IT(&htim1, TIM_CHANNEL_1);
	       lastDHT = HAL_GetTick();
	       DHT11_Start();
	 uint8_t Presence = Check_Response();   // ← fixed name

	 	      if (Presence == 1)
	 	      {
	 	          Rh_byte1   = DHT11_Read();
	 	          Rh_byte2   = DHT11_Read();
	 	          Temp_byte1 = DHT11_Read();
	 	          Temp_byte2 = DHT11_Read();
	 	          SUM        = DHT11_Read();

	 	          // Verify checksum and if passes set variables for temp and humidity
	 	          if (SUM == ((Rh_byte1 + Rh_byte2 + Temp_byte1 + Temp_byte2) & 0xFF))
	 	          {
	 	              TEMP = Temp_byte1;
	 	              RH   = Rh_byte1;

	 	              TEMP = (TEMP*1.8+32);	//Converts temp to farenheight
	 	              UART_SendUInt8(RH,   " %Humidity\r\n"); //Serial Display of humid
	 	              UART_SendUInt8(TEMP, " *F\r\n");	//Serial display of temp
	 	          }
	 	        //  else
	 	          //{
	 	            //  uint8_t err[] = "FAIL: checksum\r\n";
	 	              //HAL_UART_Transmit(&huart2, err, sizeof(err)-1, HAL_MAX_DELAY);	//Serial troubleshooting line
	 	          //}
	 	      }
	 	      //else
	 	      //{
	 	       //   uint8_t err[] = "FAIL: no response\r\n";
	 	       //   HAL_UART_Transmit(&huart2, err, sizeof(err)-1, HAL_MAX_DELAY); // Serial troubleshooting line
	 	      //}
	 	     HAL_TIM_IC_Start_IT(&htim1, TIM_CHANNEL_1);
	   }




	 	      //This writes to the LCD
	 	sprintf(buffer, "Temp:%dF ", TEMP); //Puts temp on LCD
	 	Lcd_cursor(&lcd, 0, 0);
	 	Lcd_string(&lcd, buffer);
	 	delay_us(2);

	 	sprintf(buffer, "HMD:%d", RH); //Puts humidity on LCD
	 	Lcd_string(&lcd, buffer);
	 	Lcd_cursor(&lcd, 0, 15);
	 	Lcd_string(&lcd, "%");

	 	Lcd_cursor(&lcd, 1, 0);
	 	if (SPD == 0){
	 		Lcd_string(&lcd, "Speed: Low   ");
	        __HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_2, 6000);
	 	}
	 	else if (SPD == 1){
	 		Lcd_string(&lcd, "Speed: Medium");
	        __HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_2, 7500);
	 	}
	 	else if (SPD == 2){
	 		Lcd_string(&lcd, "Speed: High  ");
	 		__HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_2, 9999);
	 	}

	 	UART_SendUInt8(SPD, "\r\n");

	 	HAL_Delay(100);
}
else {
	Lcd_cursor(&lcd, 0, 0);
	Lcd_string(&lcd, "      FAN       ");
	Lcd_cursor(&lcd, 1, 0);
	Lcd_string(&lcd, "      OFF       ");


	  if (bitCount >= 32) {
	         uint8_t hexCode[10] = {0};
	         uint32_2_hex(receivedData, hexCode);
	         HAL_UART_Transmit(&huart2, hexCode, 10, HAL_MAX_DELAY);

	        	 	      if (receivedData == 0xBA45FF00){	//Check to see if remote turns on
	        	 	    	  Pow = 1;
	        	 	    	  receivedData = 0;
	        	 	      }

	         bitCount = 0;
	         receivedData = 0;
	         isStartCaptured = 0;
	         irBusy = 0;
	         irDoneTime = HAL_GetTick();
	         HAL_TIM_IC_Start_IT(&htim1, TIM_CHANNEL_1);
	     }

	  	  //This reads the IR scanner
	   if(32 <= bitCount)
	    {
	        uint8_t hexCode[10] = {0};
	        uint32_2_hex(receivedData, hexCode);
	        HAL_UART_Transmit(&huart2, hexCode, 10, HAL_MAX_DELAY);
	        HAL_Delay(500);
	        bitCount = 0;
	        receivedData = 0;
	        isStartCaptured = 0;
	        HAL_TIM_IC_Start_IT(&htim1, TIM_CHANNEL_1);
	    }

}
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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 84;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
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
  TIM_IC_InitTypeDef sConfigIC = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 839;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 65535;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_IC_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_FALLING;
  sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
  sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
  sConfigIC.ICFilter = 8;
  if (HAL_TIM_IC_ConfigChannel(&htim1, &sConfigIC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */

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

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 83;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 0xFFFF;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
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
  * @brief TIM5 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM5_Init(void)
{

  /* USER CODE BEGIN TIM5_Init 0 */

  /* USER CODE END TIM5_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM5_Init 1 */

  /* USER CODE END TIM5_Init 1 */
  htim5.Instance = TIM5;
  htim5.Init.Prescaler = 83;
  htim5.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim5.Init.Period = 999;
  htim5.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim5.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim5) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim5, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim5) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim5, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim5, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM5_Init 2 */

  /* USER CODE END TIM5_Init 2 */
  HAL_TIM_MspPostInit(&htim5);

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
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, RS_Pin|E_Pin|D4_Pin|D5_Pin
                          |D6_Pin|D7_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(DHT_GPIO_Port, DHT_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : IO_Pin */
  GPIO_InitStruct.Pin = IO_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(IO_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : RS_Pin E_Pin D4_Pin D5_Pin
                           D6_Pin D7_Pin */
  GPIO_InitStruct.Pin = RS_Pin|E_Pin|D4_Pin|D5_Pin
                          |D6_Pin|D7_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : LD2_Pin */
  GPIO_InitStruct.Pin = LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LD2_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : DHT_Pin */
  GPIO_InitStruct.Pin = DHT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(DHT_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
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
