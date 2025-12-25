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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdlib.h>
#include <canard.h>
#include <math.h>
#include "canard_driver.h"
#include <uavcan.protocol.NodeStatus.h>
#include <uavcan.equipment.power.BatteryInfo.h>
#include <uavcan.equipment.ahrs.Solution.h>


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

FDCAN_HandleTypeDef hfdcan1;

/* USER CODE BEGIN PV */
// Memory Arena
static uint8_t memory_pool[1024]; 
CanardInstance ins;
uint8_t check = 0;
uint32_t last_heartbeat_time = 0;
uint32_t startup_time_ms = 0;
static uint8_t node_status_tid  = 0;
/* ID battery variable*/
static uint8_t battery_tid = 0;
static uint32_t last_batt_time = 0;
// AHRS Node
static uint8_t ahrs_tid = 0;
static uint32_t last_ahrs_time = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_FDCAN1_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void* memAllocate(CanardInstance* const ins, const size_t amount) {
    (void) ins;
    return malloc(amount); 
}
static void memFree(CanardInstance* const ins, void* const pointer) {
    (void) ins;
    free(pointer);
}


bool should_accept(const CanardInstance* ins, uint64_t* out_data_type_signature, uint16_t data_type_id, CanardTransferType transfer_type, uint8_t source_node_id) {
    return false; 
}
void on_reception(CanardInstance* ins, CanardRxTransfer* transfer) {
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
  MX_FDCAN1_Init();
  /* USER CODE BEGIN 2 */
  FDCAN_Config_Filter();
	HAL_FDCAN_Start(&hfdcan1);
	
	canardInit(&ins, memory_pool, sizeof(memory_pool), on_reception, should_accept, NULL);
  
  canardSetLocalNodeID(&ins, 42); // Set Node ID là 42
  
  startup_time_ms = HAL_GetTick();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
		uint32_t current_time = HAL_GetTick();

    // --- TASK 1: GENERATE HEARTBEAT (Every 1 second) ---
    if(current_time - last_heartbeat_time >= 1000)
    {
        last_heartbeat_time = current_time;

        struct uavcan_protocol_NodeStatus msg;

        msg.uptime_sec = (current_time - startup_time_ms)/1000;
        msg.health = UAVCAN_PROTOCOL_NODESTATUS_HEALTH_OK;
        msg.mode = UAVCAN_PROTOCOL_NODESTATUS_MODE_OPERATIONAL;
        msg.sub_mode = 0;
        msg.vendor_specific_status_code = 0;

        uint8_t buffer[UAVCAN_PROTOCOL_NODESTATUS_MAX_SIZE];
        int32_t len = uavcan_protocol_NodeStatus_encode(&msg, buffer);

        canardBroadcast(&ins,
                        UAVCAN_PROTOCOL_NODESTATUS_SIGNATURE,
                        UAVCAN_PROTOCOL_NODESTATUS_ID,
                        &node_status_tid,
                        CANARD_TRANSFER_PRIORITY_LOW,
                        buffer,
                        (uint16_t)len);
				node_status_tid ++;
    } // <--- End of Task 1
	
		
		// --- TASK 1: GENERATE BATTERY SIGNAL (Every 1 second) ---
		if (HAL_GetTick() - last_batt_time >= 1000)   // 1 Hz
		{
				last_batt_time = HAL_GetTick();

				struct uavcan_equipment_power_BatteryInfo batt = {0};

				batt.voltage = 22.2f;          // V (6S)
				batt.current = 5.0f;           // A
				batt.remaining_capacity_wh =  75.0f; // wh
				batt.temperature = 298.0f;     // Kelvin (~25°C)

				batt.status_flags = UAVCAN_EQUIPMENT_POWER_BATTERYINFO_STATUS_FLAG_IN_USE;
				batt.state_of_health_pct = 100;
				batt.state_of_charge_pct = 75;

				uint8_t buf[UAVCAN_EQUIPMENT_POWER_BATTERYINFO_MAX_SIZE];
				const int32_t len = uavcan_equipment_power_BatteryInfo_encode(&batt, buf);

				canardBroadcast(&ins,
						UAVCAN_EQUIPMENT_POWER_BATTERYINFO_SIGNATURE,
						UAVCAN_EQUIPMENT_POWER_BATTERYINFO_ID,
						&battery_tid,
						CANARD_TRANSFER_PRIORITY_LOW,
						buf,
						(uint16_t)len);
				battery_tid++;
		}
		
		//--- TASK 3: ---
		static float yaw = 0.0f;
		if (HAL_GetTick() - last_ahrs_time >= 100)   // 10 Hz
		{
				last_ahrs_time = HAL_GetTick();
				yaw += 0.01f;
				if (yaw > 3.14f) yaw = -3.14f;

				struct uavcan_equipment_ahrs_Solution sol = {0};

				float half_yaw = yaw * 0.5f;

				sol.orientation_xyzw[0] = 0.0f;              // x
				sol.orientation_xyzw[1] = 0.0f;              // y
				sol.orientation_xyzw[2] = sinf(half_yaw);    // z
				sol.orientation_xyzw[3] = cosf(half_yaw);    // w


				// Angular velocity (rad/s)
				sol.angular_velocity[0] = 0.0f;
				sol.angular_velocity[1] = 0.0f;
				sol.angular_velocity[2] = 0.0f;

				// Linear acceleration (m/s^2)
				sol.linear_acceleration[0] = 0.0f;
				sol.linear_acceleration[1] = 0.0f;
				sol.linear_acceleration[2] = 9.81f;

				uint8_t buf[UAVCAN_EQUIPMENT_AHRS_SOLUTION_MAX_SIZE];
				int32_t len =
						uavcan_equipment_ahrs_Solution_encode(&sol, buf);

				canardBroadcast(&ins,
						UAVCAN_EQUIPMENT_AHRS_SOLUTION_SIGNATURE,
						UAVCAN_EQUIPMENT_AHRS_SOLUTION_ID,
						&ahrs_tid,
						CANARD_TRANSFER_PRIORITY_LOW,
						buf,
						(uint16_t)len);

				ahrs_tid++;
		}


    // --- TASK 2: TRANSMIT TO HARDWARE (Run continuously) ---
    const CanardCANFrame* tx_frame = canardPeekTxQueue(&ins);
    while (tx_frame != NULL) {
        if (FDCAN_Transmit(tx_frame) == 1) { //
            canardPopTxQueue(&ins);
            tx_frame = canardPeekTxQueue(&ins); // 
        } else {
            
            break; 
        }
    }
		// --- TASK 3: CLEANUP RX FIFO ---
    if (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0) > 0) {
        FDCAN_RxHeaderTypeDef RxHeader;
        uint8_t RxData[8];
        HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0, &RxHeader, RxData);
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

  __HAL_FLASH_SET_LATENCY(FLASH_LATENCY_1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSIDiv = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief FDCAN1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_FDCAN1_Init(void)
{

  /* USER CODE BEGIN FDCAN1_Init 0 */

  /* USER CODE END FDCAN1_Init 0 */

  /* USER CODE BEGIN FDCAN1_Init 1 */

  /* USER CODE END FDCAN1_Init 1 */
  hfdcan1.Instance = FDCAN1;
  hfdcan1.Init.ClockDivider = FDCAN_CLOCK_DIV1;
  hfdcan1.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
  hfdcan1.Init.Mode = FDCAN_MODE_NORMAL;
  hfdcan1.Init.AutoRetransmission = DISABLE;
  hfdcan1.Init.TransmitPause = DISABLE;
  hfdcan1.Init.ProtocolException = DISABLE;
  hfdcan1.Init.NominalPrescaler = 6;
  hfdcan1.Init.NominalSyncJumpWidth = 1;
  hfdcan1.Init.NominalTimeSeg1 = 5;
  hfdcan1.Init.NominalTimeSeg2 = 2;
  hfdcan1.Init.DataPrescaler = 1;
  hfdcan1.Init.DataSyncJumpWidth = 1;
  hfdcan1.Init.DataTimeSeg1 = 1;
  hfdcan1.Init.DataTimeSeg2 = 1;
  hfdcan1.Init.StdFiltersNbr = 0;
  hfdcan1.Init.ExtFiltersNbr = 0;
  hfdcan1.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
  if (HAL_FDCAN_Init(&hfdcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN FDCAN1_Init 2 */

  /* USER CODE END FDCAN1_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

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

#ifdef  USE_FULL_ASSERT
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
