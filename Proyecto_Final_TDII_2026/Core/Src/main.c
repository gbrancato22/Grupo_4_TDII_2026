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
#include "string.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "bt_STM32.h"
#include <stdio.h>
#include "lcd_i2c_STM32.h"
#include <stdlib.h>
#include <string.h>
#include "servo_STM32.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* Parametros de control del brazo */

// Tiempos
#define PERIODO_CONTROL_MS       50
#define TIEMPO_SIN_DATOS_MS     500

// Inclinacion de la mano
#define UMBRAL_INCLINACION       20
#define UMBRAL_RAPIDO_XY        40
#define MARGEN_EJES              8

// Control del eje Z
#define MARGEN_INCLINACION_Z     30
#define UMBRAL_Z_LENTO          25 				/* Sensibilidad  */
#define UMBRAL_Z_RAPIDO         60

// Velocidad de los servomotores
#define PASO_BASE                1
#define PASO_HOMBRO              1
#define PASO_CODO_LENTO          1
#define PASO_CODO_RAPIDO         2
#define PASO_Z_LENTO             2
#define PASO_Z_RAPIDO            3

/* Posiciones de la pinza */
#define PINZA_CERRADA  62.0f
#define PINZA_ABIERTA 170.0f

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

ETH_TxPacketConfig TxConfig;
ETH_DMADescTypeDef  DMARxDscrTab[ETH_RX_DESC_CNT]; /* Ethernet Rx DMA Descriptors */
ETH_DMADescTypeDef  DMATxDscrTab[ETH_TX_DESC_CNT]; /* Ethernet Tx DMA Descriptors */

ETH_HandleTypeDef heth;

I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim4;

UART_HandleTypeDef huart3;
UART_HandleTypeDef huart6;

PCD_HandleTypeDef hpcd_USB_OTG_FS;

/* USER CODE BEGIN PV */
BT_Handler_t bt;
char tramaAngulos[48];
uint8_t indiceAngulos = 0;

int angX = 0;
int angY = 0;
int angZ = 0;

uint8_t angulosRecibidos = 0;
uint32_t ultimaPantalla = 0;

/* Estados: 0=esperando, 1=conectado, 2=mostrando angulos, 3=perdido */
uint8_t estadoPantalla = 0;

uint32_t ultimoDatoValido = 0;
uint32_t inicioMensaje = 0;
uint32_t ultimaAnimacion = 0;

uint8_t cantidadPuntos = 0;

uint8_t indiceCerrado = 0;
uint8_t medioCerrado  = 0;
uint8_t anularCerrado = 0;

/* Servomotores del brazo robotico */
Servo_t servoBase;
Servo_t servoHombro;
Servo_t servoCodo;
Servo_t servoMuñeca;
Servo_t servoPinza;

/* Posiciones de las articulaciones */
int posicionBase = 90;
int posicionHombro = 180;
int posicionCodo = 180;
int posicionMuñeca = 0;

/* Variables para el control del brazo */
uint32_t ultimoControl = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ETH_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_USART6_UART_Init(void);
static void MX_USB_OTG_FS_PCD_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM4_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* Limitar el recorrido de un servomotor */
static int LimitarAngulo(int angulo, int minimo, int maximo)
{
    if (angulo < minimo)
        return minimo;

    if (angulo > maximo)
        return maximo;

    return angulo;
}

/* Calcular la velocidad segun la inclinacion */
static int CalcularPaso(int angulo)
{
    if (angulo > UMBRAL_RAPIDO_XY)
        return PASO_CODO_RAPIDO;

    if (angulo > UMBRAL_INCLINACION)
        return PASO_CODO_LENTO;

    if (angulo < -UMBRAL_RAPIDO_XY)
        return -PASO_CODO_RAPIDO;

    if (angulo < -UMBRAL_INCLINACION)
        return -PASO_CODO_LENTO;

    return 0;
}


/* Procesamiento de los datos y control del brazo */
static void ControlarBrazo(void)
{
    uint32_t ahora = HAL_GetTick();

    /* Actualizar cada 50 ms */
    if (ahora - ultimoControl < PERIODO_CONTROL_MS)
        return;

    ultimoControl = ahora;

    /* Detener el control si no llegan datos */
    if (!angulosRecibidos ||
        ahora - ultimoDatoValido > TIEMPO_SIN_DATOS_MS)
    {
        return;
    }

    /* Control de la base con indice y medio */
    if (indiceCerrado && !medioCerrado)
        posicionBase -= PASO_BASE;

    else if (medioCerrado && !indiceCerrado)
        posicionBase += PASO_BASE;

    /* Hombro y codo: seleccionar el eje predominante */
    int absolutoX = abs(angX);
    int absolutoY = abs(angY);

    if (absolutoX > UMBRAL_INCLINACION &&
        absolutoX >= absolutoY + MARGEN_EJES)
    {
        posicionCodo -= CalcularPaso(angX);
    }

    else if (absolutoY > UMBRAL_INCLINACION &&
             absolutoY >= absolutoX + MARGEN_EJES)
    {
        if (angY > UMBRAL_INCLINACION)
            posicionHombro -= PASO_HOMBRO;
        else if (angY < -UMBRAL_INCLINACION)
            posicionHombro += PASO_HOMBRO;
    }



    /* Control de la muñeca mediante el giro Z */
    if (abs(angX) <= MARGEN_INCLINACION_Z &&
        abs(angY) <= MARGEN_INCLINACION_Z)
    {
        if (angZ >= UMBRAL_Z_RAPIDO)
            posicionMuñeca += PASO_Z_RAPIDO;

        else if (angZ >= UMBRAL_Z_LENTO)
            posicionMuñeca += PASO_Z_LENTO;

        else if (angZ <= -UMBRAL_Z_RAPIDO)
            posicionMuñeca -= PASO_Z_RAPIDO;

        else if (angZ <= -UMBRAL_Z_LENTO)
            posicionMuñeca -= PASO_Z_LENTO;
    }


    /* Limitar los movimientos */
    posicionBase = LimitarAngulo(posicionBase, 0, 180);
    posicionHombro = LimitarAngulo(posicionHombro, 0, 180);
    posicionCodo = LimitarAngulo(posicionCodo, 0, 180);
    posicionMuñeca = LimitarAngulo(posicionMuñeca, 0, 180);


    /* Actualizar las posiciones de los servos */
    SERVO_SetAngle(&servoBase, posicionBase);
    SERVO_SetAngle(&servoHombro, posicionHombro);
    SERVO_SetAngle(&servoCodo, posicionCodo);
    SERVO_SetAngle(&servoMuñeca, posicionMuñeca);


    /* Pinza: abrir o cerrar con el anular */
    if (anularCerrado)
        SERVO_SetAngle(&servoPinza, PINZA_CERRADA);
    else
        SERVO_SetAngle(&servoPinza, PINZA_ABIERTA);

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
  MX_ETH_Init();
  MX_USART3_UART_Init();
  MX_USART6_UART_Init();
  MX_USB_OTG_FS_PCD_Init();
  MX_I2C1_Init();
  MX_TIM1_Init();
  MX_TIM4_Init();
  /* USER CODE BEGIN 2 */

  if (BT_Init(&bt, &huart6, BT_TYPE_HC06, 100)
      != BT_OK)
  {
      Error_Handler();
  }

  char mensaje[] = "STM32 lista para recibir\r\n";

  HAL_UART_Transmit(&huart3,
                    (uint8_t*)mensaje,
                    sizeof(mensaje) - 1,
                    100);

  /* Configuracion de la pantalla LCD 16x2 */
  LCD_I2C_Config_t lcd = {
      .hi2c = &hi2c1,
      .i2c_addr = (0x27 << 1),
      .type = LCD_I2C_16X2
  };

  /* Inicializar LCD */
  LCD_I2C_Init(&lcd);
  /* Escribir en la primera fila */
  LCD_I2C_SetCursor(0, 0);
  LCD_I2C_Print(" Conectando con ");

  /* Escribir en la segunda fila */
  LCD_I2C_SetCursor(1, 0);
  LCD_I2C_Print("  el guante  ");


  /* Inicializacion de los cinco servomotores */

  /* Servos grandes */
  SERVO_InitAt(&servoBase, &htim1,
               TIM_CHANNEL_1, 500, 2500, 90.0f);

  SERVO_InitAt(&servoHombro, &htim1,
               TIM_CHANNEL_2, 500, 2500, 180.0f);

  SERVO_InitAt(&servoCodo, &htim1,
               TIM_CHANNEL_3, 500, 2500, 180.0f);

  /* SG90 de la muñeca */
  SERVO_InitAt(&servoMuñeca, &htim4,
               TIM_CHANNEL_3, 650, 2350, 0.0f);

  /* SG90 de la pinza */
  SERVO_InitAt(&servoPinza, &htim4,
               TIM_CHANNEL_4, 600, 2350, 90.0f);


  /* Limites iniciales de las articulaciones */
  SERVO_SetLimits(&servoBase, 0.0f, 180.0f);
  SERVO_SetLimits(&servoHombro, 0.0f, 180.0f);
  SERVO_SetLimits(&servoCodo, 0.0f, 180.0f);
  SERVO_SetLimits(&servoMuñeca, 0.0f, 180.0f);
  SERVO_SetLimits(&servoPinza, 10.0f, 170.0f);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

	  BT_CheckAndRecover(&bt);

	  int16_t caracterBT;

	  while ((caracterBT = BT_ReadChar(&bt)) >= 0)
	  {
	      uint8_t dato = (uint8_t)caracterBT;

	      // Seguimos mostrando los datos en el terminal
	      HAL_UART_Transmit(&huart3, &dato, 1, 100);

	      if (dato == '\n')
	      {
	          tramaAngulos[indiceAngulos] = '\0';
	          indiceAngulos = 0;


	          if (tramaAngulos[0] == 'M' &&
	              tramaAngulos[1] == ',')
	          {
	              // Buscar las cinco comas restantes
	              char *coma1 = strchr(tramaAngulos + 2, ',');
	              char *coma2 = coma1 ? strchr(coma1 + 1, ',') : NULL;
	              char *coma3 = coma2 ? strchr(coma2 + 1, ',') : NULL;
	              char *coma4 = coma3 ? strchr(coma3 + 1, ',') : NULL;
	              char *coma5 = coma4 ? strchr(coma4 + 1, ',') : NULL;

	              // Procesar solamente tramas completas
	              if (coma1 && coma2 && coma3 && coma4 && coma5)
	              {
	                  // Angulos del MPU6050
	                  angX = atoi(tramaAngulos + 2);
	                  angY = atoi(coma1 + 1);
	                  angZ = atoi(coma2 + 1);

	                  // Estados de los sensores flex
	                  indiceCerrado = atoi(coma3 + 1);
	                  medioCerrado  = atoi(coma4 + 1);
	                  anularCerrado = atoi(coma5 + 1);

	                  angulosRecibidos = 1;
	                  ultimoDatoValido = HAL_GetTick();

	                  // Mensaje cuando se establece la comunicacion
	                  if (estadoPantalla == 0 || estadoPantalla == 3)
	                  {
	                      estadoPantalla = 1;
	                      inicioMensaje = HAL_GetTick();

	                      LCD_I2C_SetCursor(0, 0);
	                      LCD_I2C_Print("Conexion        ");

	                      LCD_I2C_SetCursor(1, 0);
	                      LCD_I2C_Print("establecida!    ");
	                  }
	              }
	          }

	      }
	      else if (dato != '\r')
	      {
	          if (indiceAngulos < sizeof(tramaAngulos) - 1)
	          {
	              tramaAngulos[indiceAngulos++] = (char)dato;
	          }
	          else
	          {
	              indiceAngulos = 0;
	          }
	      }
	  }

	  uint32_t ahora = HAL_GetTick();

	  /* Animacion mientras esperamos */
	  if (estadoPantalla == 0 &&
	      ahora - ultimaAnimacion >= 500)
	  {
	      ultimaAnimacion = ahora;

	      char lineaEspera[17] = "  el guante     ";

	      for (uint8_t i = 0; i < cantidadPuntos; i++)
	      {
	          lineaEspera[11 + i] = '.';
	      }

	      LCD_I2C_SetCursor(1, 0);
	      LCD_I2C_Print(lineaEspera);

	      cantidadPuntos = (cantidadPuntos + 1) % 4;
	  }

	  /* Mostrar angulos despues del mensaje inicial */
	  if (estadoPantalla == 1 &&
	      ahora - inicioMensaje >= 1500)
	  {
	      estadoPantalla = 2;
	      ultimaPantalla = ahora - 200;
	  }

	  /* Detectar perdida de comunicacion */
	  if ((estadoPantalla == 1 || estadoPantalla == 2) &&
	      ahora - ultimoDatoValido >= 3000)
	  {
	      estadoPantalla = 3;
	      angulosRecibidos = 0;

	      LCD_I2C_SetCursor(0, 0);
	      LCD_I2C_Print("Conexion perdida");

	      LCD_I2C_SetCursor(1, 0);
	      LCD_I2C_Print("Reconectando... ");
	  }


	  if (angulosRecibidos && estadoPantalla == 2 &&
	      HAL_GetTick() - ultimaPantalla >= 200)
	  {
	      ultimaPantalla = HAL_GetTick();

	      char linea[17];

	      // Primera fila: angulos X e Y
	      snprintf(linea, sizeof(linea),
	               "X:%4d Y:%4d   ",
	               angX, angY);

	      LCD_I2C_SetCursor(0, 0);
	      LCD_I2C_Print(linea);

	      // Segunda fila: angulo Z y sensores flex
	      snprintf(linea, sizeof(linea),
	               "Z:%4d I%d M%d A%d ",
	               angZ,
	               indiceCerrado,
	               medioCerrado,
	               anularCerrado);

	      LCD_I2C_SetCursor(1, 0);
	      LCD_I2C_Print(linea);
	  }

	  /* Control del brazo desde el guante */
	  ControlarBrazo();
	  /* Actualizar los cinco servomotores */
	  SERVO_Update(&servoBase);
	  SERVO_Update(&servoHombro);
	  SERVO_Update(&servoCodo);
	  SERVO_Update(&servoMuñeca);
	  SERVO_Update(&servoPinza);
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
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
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
  * @brief ETH Initialization Function
  * @param None
  * @retval None
  */
static void MX_ETH_Init(void)
{

  /* USER CODE BEGIN ETH_Init 0 */

  /* USER CODE END ETH_Init 0 */

   static uint8_t MACAddr[6];

  /* USER CODE BEGIN ETH_Init 1 */

  /* USER CODE END ETH_Init 1 */
  heth.Instance = ETH;
  MACAddr[0] = 0x00;
  MACAddr[1] = 0x80;
  MACAddr[2] = 0xE1;
  MACAddr[3] = 0x00;
  MACAddr[4] = 0x00;
  MACAddr[5] = 0x00;
  heth.Init.MACAddr = &MACAddr[0];
  heth.Init.MediaInterface = HAL_ETH_RMII_MODE;
  heth.Init.TxDesc = DMATxDscrTab;
  heth.Init.RxDesc = DMARxDscrTab;
  heth.Init.RxBuffLen = 1524;

  /* USER CODE BEGIN MACADDRESS */

  /* USER CODE END MACADDRESS */

  if (HAL_ETH_Init(&heth) != HAL_OK)
  {
    Error_Handler();
  }

  memset(&TxConfig, 0 , sizeof(ETH_TxPacketConfig));
  TxConfig.Attributes = ETH_TX_PACKETS_FEATURES_CSUM | ETH_TX_PACKETS_FEATURES_CRCPAD;
  TxConfig.ChecksumCtrl = ETH_CHECKSUM_IPHDR_PAYLOAD_INSERT_PHDR_CALC;
  TxConfig.CRCPadCtrl = ETH_CRC_PAD_INSERT;
  /* USER CODE BEGIN ETH_Init 2 */

  /* USER CODE END ETH_Init 2 */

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

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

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
  htim1.Init.Prescaler = 167;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 19999;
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
  sConfigOC.Pulse = 1500;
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
  sConfigOC.Pulse = 0;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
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
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 83;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 19999;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 1500;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.Pulse = 0;
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */
  HAL_TIM_MspPostInit(&htim4);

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
  * @brief USART6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART6_UART_Init(void)
{

  /* USER CODE BEGIN USART6_Init 0 */

  /* USER CODE END USART6_Init 0 */

  /* USER CODE BEGIN USART6_Init 1 */

  /* USER CODE END USART6_Init 1 */
  huart6.Instance = USART6;
  huart6.Init.BaudRate = 9600;
  huart6.Init.WordLength = UART_WORDLENGTH_8B;
  huart6.Init.StopBits = UART_STOPBITS_1;
  huart6.Init.Parity = UART_PARITY_NONE;
  huart6.Init.Mode = UART_MODE_TX_RX;
  huart6.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart6.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart6) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART6_Init 2 */

  /* USER CODE END USART6_Init 2 */

}

/**
  * @brief USB_OTG_FS Initialization Function
  * @param None
  * @retval None
  */
static void MX_USB_OTG_FS_PCD_Init(void)
{

  /* USER CODE BEGIN USB_OTG_FS_Init 0 */

  /* USER CODE END USB_OTG_FS_Init 0 */

  /* USER CODE BEGIN USB_OTG_FS_Init 1 */

  /* USER CODE END USB_OTG_FS_Init 1 */
  hpcd_USB_OTG_FS.Instance = USB_OTG_FS;
  hpcd_USB_OTG_FS.Init.dev_endpoints = 4;
  hpcd_USB_OTG_FS.Init.speed = PCD_SPEED_FULL;
  hpcd_USB_OTG_FS.Init.dma_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.phy_itface = PCD_PHY_EMBEDDED;
  hpcd_USB_OTG_FS.Init.Sof_enable = ENABLE;
  hpcd_USB_OTG_FS.Init.low_power_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.lpm_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.vbus_sensing_enable = ENABLE;
  hpcd_USB_OTG_FS.Init.use_dedicated_ep1 = DISABLE;
  if (HAL_PCD_Init(&hpcd_USB_OTG_FS) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USB_OTG_FS_Init 2 */

  /* USER CODE END USB_OTG_FS_Init 2 */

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
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, LD1_Pin|LD3_Pin|LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(USB_PowerSwitchOn_GPIO_Port, USB_PowerSwitchOn_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : USER_Btn_Pin */
  GPIO_InitStruct.Pin = USER_Btn_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(USER_Btn_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : LD1_Pin LD3_Pin LD2_Pin */
  GPIO_InitStruct.Pin = LD1_Pin|LD3_Pin|LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : USB_PowerSwitchOn_Pin */
  GPIO_InitStruct.Pin = USB_PowerSwitchOn_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(USB_PowerSwitchOn_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : USB_OverCurrent_Pin */
  GPIO_InitStruct.Pin = USB_OverCurrent_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(USB_OverCurrent_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

void HAL_UART_RxCpltCallback(
    UART_HandleTypeDef *huart)
{
    if (huart == &huart6)
    {
        BT_RxISR_Callback(&bt);
    }
}

void HAL_UART_ErrorCallback(
    UART_HandleTypeDef *huart)
{
    if (huart == &huart6)
    {
        BT_ErrorISR_Callback(&bt);
    }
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
