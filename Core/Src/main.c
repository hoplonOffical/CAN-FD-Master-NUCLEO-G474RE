/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Main program body
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2025 STMicroelectronics.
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
#include "fdcan.h"
#include "tim.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
// Master to Slaves (48 Bytes)
typedef struct {
    uint8_t command_type;
    uint8_t payload[35];    // 실제 데이터 (Total 36 bytes used)
    uint8_t padding[12];    // 0x00으로 채움 (To match DLC 48)
} MasterPacket_t;

// Slave to Master (16 Bytes)
typedef struct {
    uint8_t status_code;
    float sensor_val_1;   // 4 bytes
    float sensor_val_2;   // 4 bytes
    float sensor_val_3;   // 4 bytes (Total 13 bytes used)
    uint8_t padding[3];     // 0x00으로 채움 (To match DLC 16)
} SlavePacket_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
//#define DEBUG_MODE
#ifdef DEBUG_MODE
#define DEBUG_PRINT
#define SYS_CLOCK_FREQ    160000000U // 160 MHz
#define FDCAN_CLOCK_FREQ  80000000U // 80 MHz
#endif

#ifdef DEBUG_PRINT
#define DEBUG_PRINT_MSG(msg)    printf("DEBUG: %s\n", msg)
#endif

#define SLAVE_ID_START  0x200
#define SLAVE_ID_END    0x20F
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
#ifdef DEBUG_MODE
#define SYS_CLOCK_FREQ_MHZ (SYS_CLOCK_FREQ / 1000000U)
#define FDCAN_CLOCK_FREQ_MHZ (FDCAN_CLOCK_FREQ / 1000000U)
// system clock을 확인하고 사전에 정의한 값과 비교해 틀리면 Debug Print를 날린다 
// 실제 system clock을 저장하기 위해 CURRENT_SYS_CLOCK_FREQ 변수에 계산식으로 바로 넣는 방법
#define VERIFY_SYS_CLOCK() do { \
    uint32_t current_sys_clock = HAL_RCC_GetSysClockFreq(); \
    if (current_sys_clock != SYS_CLOCK_FREQ) { \
        printf("DEBUG: System Clock Mismatch! Expected: %lu MHz, Actual: %lu MHz\n", \
               (unsigned long)SYS_CLOCK_FREQ_MHZ, (unsigned long)current_sys_clock / 1000000U); \
    } else { \
        printf("DEBUG: System Clock Verified: %lu MHz\n", (unsigned long)current_sys_clock / 1000000U); \
    } \
} while(0)
#endif
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

COM_InitTypeDef BspCOMInit;
__IO uint32_t BspButtonState = BUTTON_RELEASED;

/* USER CODE BEGIN PV */
volatile uint32_t start_tick = 0;
volatile uint32_t end_tick = 0;

volatile uint32_t node_rtt_log[3] = { 0 }; // 0x200, 0x201, 0x202의 RTT 저장
volatile uint8_t rtt_measurement_done = 0; // [추가] 플래그 변수
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
void canSetMasterFilter(void);

void Send_Broadcast_Cmd(void);
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
 * @brief  The application entry point.
 * @retval int
 */
int main(void) {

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
    MX_FDCAN1_Init();
    MX_TIM2_Init();
    /* USER CODE BEGIN 2 */
    // 1us 타이머 시작(TIM2)
    HAL_TIM_Base_Start(&htim2);

    // FDCAN 필터 설정 (Master)
    canSetMasterFilter();

    // FDCAN 인터럽트 활성화
    if (HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK) {
        Error_Handler();
    }

    // FDCAN 시작
    if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK) {
        Error_Handler();
    }

    /* USER CODE END 2 */

    /* Initialize led */
    BSP_LED_Init(LED_GREEN);

    /* Initialize USER push-button, will be used to trigger an interrupt each time it's pressed.*/
    BSP_PB_Init(BUTTON_USER, BUTTON_MODE_EXTI);

    /* Initialize COM1 port (115200, 8 bits (7-bit data + 1 stop bit), no parity */
    BspCOMInit.BaudRate = 115200;
    BspCOMInit.WordLength = COM_WORDLENGTH_8B;
    BspCOMInit.StopBits = COM_STOPBITS_1;
    BspCOMInit.Parity = COM_PARITY_NONE;
    BspCOMInit.HwFlowCtl = COM_HWCONTROL_NONE;
    if (BSP_COM_Init(COM1, &BspCOMInit) != BSP_ERROR_NONE) {
        Error_Handler();
    }

    /* USER CODE BEGIN BSP */
#ifdef DEBUG_MODE
  VERIFY_SYS_CLOCK();
  /* -- Sample board code to send message over COM1 port ---- */
  printf("Welcome to STM32 world !\n\r");

  /* -- Sample board code to switch on led ---- */
  BSP_LED_On(LED_GREEN);
#endif
    /* USER CODE END BSP */

    /* Infinite loop */
    /* USER CODE BEGIN WHILE */
    while (1) {

#ifdef DEBUG_MODE
    /* -- Sample board code for User push-button in interrupt mode ---- */
    if (BspButtonState == BUTTON_PRESSED)
    {
      /* Update button state */
      BspButtonState = BUTTON_RELEASED;
      /* -- Sample board code to toggle led ---- */
      BSP_LED_Toggle(LED_GREEN);

      /* ..... Perform your action ..... */
    }
#endif
        HAL_Delay(100);
        Send_Broadcast_Cmd(); // 전송 및 초기화

        // 약간의 시간(예: 1ms)을 주어 모든 응답이 버퍼에 찰 때까지 대기 (안전장치)
        HAL_Delay(1);

        if (rtt_measurement_done) {
            printf("--- RTT Measurement Log ---\n");

            // 0x200 (Slave 1) 확인
            if (node_rtt_log[0] != 0)
                printf("ID 0x200: %lu us\n", node_rtt_log[0]);
            else printf("ID 0x200: No Response\n");

            // 0x201 (Slave 2) 확인
            if (node_rtt_log[1] != 0)
                printf("ID 0x201: %lu us\n", node_rtt_log[1]);
            else printf("ID 0x201: No Response\n");

            // 0x202 (Slave 3) 확인
            if (node_rtt_log[2] != 0)
                printf("ID 0x202: %lu us\n", node_rtt_log[2]);
            else printf("ID 0x202: No Response\n");

            printf("---------------------------\n");
            rtt_measurement_done = 0;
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
void SystemClock_Config(void) {
    RCC_OscInitTypeDef RCC_OscInitStruct = { 0 };
    RCC_ClkInitTypeDef RCC_ClkInitStruct = { 0 };

    /** Configure the main internal regulator output voltage
     */
    HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

    /** Initializes the RCC Oscillators according to the specified parameters
     * in the RCC_OscInitTypeDef structure.
     */
    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState = RCC_HSE_ON;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV3;
    RCC_OscInitStruct.PLL.PLLN = 40;
    RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
    RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV4;
    RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
        Error_Handler();
    }

    /** Initializes the CPU, AHB and APB buses clocks
     */
    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1
            | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK) {
        Error_Handler();
    }
}

/* USER CODE BEGIN 4 */
/* FDCAN Filter Config for Master */
void canSetMasterFilter(void) {
    FDCAN_FilterTypeDef sFilterConfig;

    // 0x200 ~ 0x20F 범위의 ID를 수신하도록 설정 (Slave ID 커버)
    sFilterConfig.IdType = FDCAN_STANDARD_ID;
    sFilterConfig.FilterIndex = 0;
    sFilterConfig.FilterType = FDCAN_FILTER_RANGE; // Mask가 아닌 Range 사용
    sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    sFilterConfig.FilterID1 = 0x200; // Start ID
    sFilterConfig.FilterID2 = 0x20F; // End ID

    if (HAL_FDCAN_ConfigFilter(&hfdcan1, &sFilterConfig) != HAL_OK) {
        Error_Handler();
    }

    // 글로벌 필터 설정: 매칭되지 않는 ID는 거부(Reject)
    if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT,
    FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK) {
        Error_Handler();
    }
}

/* Broadcast Command 전송 함수 */
void Send_Broadcast_Cmd(void) {
    FDCAN_TxHeaderTypeDef TxHeader;
    uint8_t TxData[48] = { 0 }; // MasterPacket_t 구조체 데이터 복사

    // 1-1. 헤더 설정 (Broadcast ID)
    TxHeader.Identifier = 0x100;
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_48; // 36byte 이상이므로 48 선택
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_ON;
    TxHeader.FDFormat = FDCAN_FD_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0;

    // 1-2. 변수 초기화
    // rx_response_count = 0;
    // [수정] 전송 직전에 기록용 변수들 초기화
    node_rtt_log[0] = 0;
    node_rtt_log[1] = 0;
    node_rtt_log[2] = 0;
    rtt_measurement_done = 0; // 플래그 초기화

    // 1-3. 타이머 시작 & 전송 (Atomic에 가깝게)
    start_tick = __HAL_TIM_GET_COUNTER(&htim2); // 1us tick timer
    HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &TxHeader, TxData);
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs) {
    // 1. Interrupt Flag 확인
    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != 0) {
        FDCAN_RxHeaderTypeDef RxHeader;
        uint8_t RxData[16]; // 임시 버퍼

        // 2. 메시지 수신
        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &RxHeader, RxData) == HAL_OK) {

            // ID 범위 확인 (0x200 ~ 0x202)
            if (RxHeader.Identifier >= SLAVE_ID_START && RxHeader.Identifier <= SLAVE_ID_END) {

                // ID를 배열 인덱스로 변환 (0x200->0, 0x201->1, 0x202->2)
                int idx = RxHeader.Identifier - SLAVE_ID_START;

                if (idx >= 0 && idx < 3) {
                    // 현재 시간 캡처
                    uint32_t current_tick = __HAL_TIM_GET_COUNTER(&htim2);
                    uint32_t diff = 0;

                    // Overflow 보정 계산
                    if (current_tick >= start_tick)
                        diff = current_tick - start_tick;
                    else diff = (0xFFFFFFFF - start_tick) + current_tick + 1;

                    // 해당 노드의 RTT 기록
                    node_rtt_log[idx] = diff;
                }

                // (옵션) 마지막 노드(0x202)까지 다 들어왔거나,
                // 혹은 단순히 Main에서 출력하도록 플래그만 세움
                rtt_measurement_done = 1;
            }
        }
    }
}
/* USER CODE END 4 */

/**
 * @brief BSP Push Button callback
 * @param Button Specifies the pressed button
 * @retval None
 */
void BSP_PB_Callback(Button_TypeDef Button) {
    if (Button == BUTTON_USER) {
        BspButtonState = BUTTON_PRESSED;
    }
}

/**
 * @brief  This function is executed in case of error occurrence.
 * @retval None
 */
void Error_Handler(void) {
    /* USER CODE BEGIN Error_Handler_Debug */
    /* User can add his own implementation to report the HAL error return state */
    __disable_irq();
    while (1) {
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
