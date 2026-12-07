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
#include "dma.h"
#include "i2c.h"
#include "i2s.h"
#include "spi.h"
#include "tim.h"
#include "usb_device.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "usbd_cdc_if.h"
#include "usbd_core.h"
#include "cs43l22.h"
#include "math.h"

#include "stm32f4_discovery.h"
#include "stm32f4_discovery_accelerometer.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define LINE_BUFFER_SIZE 256

// Space for one stereo sine cycle.
#define SAMPLING_RATE 48000
#define AUDIO_BUFFER_LENGTH 480

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
const uint8_t ISR_FLAG_RX    = 0x01;  // Received data
const uint8_t ISR_FLAG_TIM10 = 0x02;  // Timer 10 Period elapsed
const uint8_t ISR_FLAG_TIM11 = 0x04;  // Timer 11 period elapsed
const uint8_t ISR_FLAG_BUTTON = 0x08; // Button edge

// This is the only variable that we will modify both in the ISR and in the main loop
// It has to be declared volatile to prevent the compiler from optimizing it out.
volatile uint8_t isr_flags = 0;

// Commands that we will receive from the PC
const uint8_t COMMAND_CHANGE_FREQ[] = "changefreq"; // Change the frequency
const uint8_t COMMAND_CHANGE_DUT[] = "changedut"; // Change the duty cycle
const uint8_t COMMAND_PWM_MAN[] = "pwmman"; // Set period with the button
const uint8_t COMMAND_LED_PWM[] = "ledpwm"; // Control the LED with PWM
const uint8_t COMMAND_LED_MAN[] = "ledman"; // Control the LED manually
const uint8_t COMMAND_LED_ON[] = "ledon";   // Turn the LED ON in manual mode
const uint8_t COMMAND_LED_OFF[] = "ledoff"; // Turn the LED OFF in manual mode
//turn the accelerometer on and off
const uint8_t COMMAND_ACC_ON[] = "accon";
const uint8_t COMMAND_ACC_OFF[] = "accoff";
// mute and unmute the audio
const uint8_t COMMAND_MUTE[] = "mute";
const uint8_t COMMAND_UNMUTE[] = "unmute";
// low power states
const uint8_t COMMAND_STANDBY[] = "standby";
const uint8_t COMMAND_STOP[]        = "stop"; // Go to stop mode

// Buffer for command
static uint8_t line_ready_buffer[LINE_BUFFER_SIZE]; // Stable buffer for main

// PWM periods in 0.1 ms ticks: slow(2s), medium(1s), fast(0.5s)
const uint32_t pwm_periods[] = {20000, 10000, 5000};
const uint8_t pwm_duties[] = {25, 50, 75};  // Available duty cycles (%)
uint8_t pwm_speed = 1;    // Set the signal speed (Start with the medium)
uint8_t pwm_duty = 1;     // Set the signal duty (Start at 50%)
uint8_t pwm_led_on = 1;   // Track the LED's current PWM state
uint8_t pwm_enabled = 1; // 0 = manual LED control, 1 = PWM mode
uint32_t button_last_edge_ms = 0; // Last edge time used for debouncing
uint32_t pwm_period = 10000;      // Current PWM period. initially 1 s
uint8_t pwm_manual_waiting = 0;   // 1 = Waiting for a hold to set the period
uint8_t button_measuring = 0;     // 1 = Currently measuring a button hold
uint32_t button_hold_ticks = 0;   //hold duration in timer ticks
uint32_t button_hold_ms = 0;  // hold duration in ms

// Latest accelerometer readings: X, Y, Z.
int16_t acceleration[3];
uint8_t accelerometer_ready = 0;    // 1 =initialization succeeded(BSP_ACCELERO_Init)
uint8_t accelerometer_enabled = 0;  // 1 =periodic readings enabled(set_accelerometer(1), or accon & ready==1)

// Audio buffer (sampling is interleaved: left, right, left, right, ...)
int16_t buffer_audio[2 * AUDIO_BUFFER_LENGTH];
uint32_t audio_sample_count = 0;  // Samples per channel used for one sine cycle
float audio_frequency = 0;    // Actual generated tone frequency in Hz
uint8_t audio_muted = 0;      // 1 = muted, 0 = sound enabled
uint8_t audio_ready = 0;    // 1 if codec initialization succeeded
int audio_status = HAL_OK; // Latest codec or DMA result

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

// Handle commands and periph events
void handle_new_line();   //interpret a usb command
void init_pwm(void);      //start a fresh pwm cycle
void handle_timer10(void);  //toggle LED & schedule its next edge
void handle_button(void); //handle manual toggling, or measure a hold
void handle_timer11(void);  //read acceleration, update axis LEDs
void set_accelerometer(uint8_t enabled); //enable or disable periodic readings

// Commands
void go_to_stop(void);    //enter stop and restore operation after waking
void go_to_standby(void); //enter standby, reset will start the application
void prepare_low_power(void); //shutdown everything before stop or standby
extern USBD_HandleTypeDef hUsbDeviceFS; //declare the usb handle defined in usb_device.c

// Helper functions
void init_codec_and_play(void); //initialize the codec and start the tone
void update_audio(void);    //rebuild the tone to match pwm freq

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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
  MX_I2C1_Init();
  MX_I2S3_Init();
  MX_SPI1_Init();
  MX_USB_DEVICE_Init();
  MX_TIM2_Init();
  MX_TIM10_Init();
  MX_TIM11_Init();
  /* USER CODE BEGIN 2 */
  init_codec_and_play();
  init_pwm();
  accelerometer_ready = (BSP_ACCELERO_Init() == ACCELERO_OK);
  set_accelerometer(1);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    // A pending interrupt wakes WFI, even while callbacks are held off
    __disable_irq();
    if (isr_flags == 0)
      HAL_PWR_EnterSLEEPMode(PWR_MAINREGULATOR_ON, PWR_SLEEPENTRY_WFI);
    //after waking, copy the recorded events into pending_flags, clear isr_flags and re-enable interrupts
    uint8_t pending_flags = isr_flags;
    isr_flags = 0;
    __enable_irq();
    // inside main, handle events in case they have pending interrupts: Timer10, Timer11, button, command
    if (pending_flags & ISR_FLAG_TIM10)
    {
      handle_timer10();
    }

    if (pending_flags & ISR_FLAG_TIM11)
    {
      handle_timer11();
    }

    if (pending_flags & ISR_FLAG_BUTTON)
    {
      handle_button();
    }

    // Handle a complete USB command.
    if (pending_flags & ISR_FLAG_RX)
    {
      handle_new_line();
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

/* USER CODE BEGIN 4 */

/**
  * @brief Start a fresh PWM cycle. Turn the LED ON and start TIM10 for the PWM ON duration.
  * @retval None
  */
void init_pwm(void)
{
  pwm_enabled = 1;
  HAL_TIM_Base_Stop_IT(&htim10);
  isr_flags &= ~ISR_FLAG_TIM10;
  HAL_GPIO_WritePin(LED_BLINK_GPIO_Port, LED_BLINK_Pin, GPIO_PIN_SET);
  pwm_led_on = 1;

  // CubeMX configures the clock and prescaler. We put the ARR to the calculated value based on how long it should stay on.
  TIM10->ARR = pwm_period * pwm_duties[pwm_duty] / 100 - 1;
  TIM10->CNT = 0;
  TIM10->CR1 |= TIM_CR1_OPM; // Stop at each edge.
  __HAL_TIM_CLEAR_FLAG(&htim10, TIM_FLAG_UPDATE);
  HAL_TIM_Base_Start_IT(&htim10);
}

/**
  * @brief Record a timer event for the main loop.
  * @param htim Timer handle.
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM10)
    isr_flags |= ISR_FLAG_TIM10;
  else if (htim->Instance == TIM11)
    isr_flags |= ISR_FLAG_TIM11;
}

/**
  * @brief Record a button event for the main loop.
  * @param pin GPIO pin that triggered the interrupt.
  * @retval None
  */
void HAL_GPIO_EXTI_Callback(uint16_t pin)
{
  if (pin == USER_BUTTON_Pin)
    isr_flags |= ISR_FLAG_BUTTON;
}

/**
  * @brief Toggle the PWM LED and schedule its next edge.
  * @retval None
  */
void handle_timer10(void)
{
  if (!pwm_enabled)
    return;

  uint32_t period = pwm_period;
  uint32_t on_time = period * pwm_duties[pwm_duty] / 100;

  HAL_GPIO_TogglePin(LED_BLINK_GPIO_Port, LED_BLINK_Pin);
  pwm_led_on = !pwm_led_on;

  // Select the duration of the new LED state.
  if (pwm_led_on)
    TIM10->ARR = on_time - 1;
  else
    TIM10->ARR = period - on_time - 1;

  TIM10->CNT = 0;
  TIM10->CR1 |= TIM_CR1_CEN;
}

/**
  * @brief Enable or disable periodic acceleration readings.
  * @param enabled 1 to enable readings, 0 to disable them.
  * @retval None
  */
void set_accelerometer(uint8_t enabled)
{
  HAL_TIM_Base_Stop_IT(&htim11);
  isr_flags &= ~ISR_FLAG_TIM11;
  accelerometer_enabled = enabled && accelerometer_ready;
  HAL_GPIO_WritePin(GPIOD, LED_ACC_X_Pin | LED_ACC_Y_Pin | LED_ACC_Z_Pin, GPIO_PIN_RESET);

  if (accelerometer_enabled)
  {
    TIM11->CNT = 0;
    __HAL_TIM_CLEAR_FLAG(&htim11, TIM_FLAG_UPDATE);
    HAL_TIM_Base_Start_IT(&htim11);
  }
}

/**
  * @brief Read acceleration and light the strongest axis LED.
  * @retval None
  */
void handle_timer11(void)
{
  if (!accelerometer_enabled)
    return;

  BSP_ACCELERO_GetXYZ(acceleration);

  // Compare magnitudes, including negative readings.
  int32_t x = acceleration[0];
  int32_t y = acceleration[1];
  int32_t z = acceleration[2];
  if (x < 0) x = -x;
  if (y < 0) y = -y;
  if (z < 0) z = -z;

  HAL_GPIO_WritePin(GPIOD, LED_ACC_X_Pin | LED_ACC_Y_Pin | LED_ACC_Z_Pin, GPIO_PIN_RESET);
  if (x == 0 && y == 0 && z == 0)
    return;

  // Light one LED for the strongest axis. X wins ties, then Y.
  if (x >= y && x >= z)
    HAL_GPIO_WritePin(LED_ACC_X_GPIO_Port, LED_ACC_X_Pin, GPIO_PIN_SET);
  else if (y >= z)
    HAL_GPIO_WritePin(LED_ACC_Y_GPIO_Port, LED_ACC_Y_Pin, GPIO_PIN_SET);
  else
    HAL_GPIO_WritePin(LED_ACC_Z_GPIO_Port, LED_ACC_Z_Pin, GPIO_PIN_SET);
}

/**
  * @brief Toggle the manual LED or measure a button hold.
  * @retval None
  */
void handle_button(void)
{
  if (!pwm_manual_waiting)
  {
    if (!pwm_enabled)
    {
      uint32_t now = HAL_GetTick();
      // Ignore repeated edges from button bounce.
      if (now - button_last_edge_ms >= 50)
      {
        button_last_edge_ms = now;
        if (HAL_GPIO_ReadPin(USER_BUTTON_GPIO_Port, USER_BUTTON_Pin) == GPIO_PIN_SET)
          HAL_GPIO_TogglePin(LED_BLINK_GPIO_Port, LED_BLINK_Pin);
      }
    }
    return;
  }

  if (HAL_GPIO_ReadPin(USER_BUTTON_GPIO_Port, USER_BUTTON_Pin) == GPIO_PIN_SET)
  {
    if (!button_measuring)
    {
      TIM2->CNT = 0; // Start measuring the hold.
      HAL_TIM_Base_Start(&htim2);
      button_measuring = 1;
    }
  }
  else if (button_measuring)
  {
    HAL_TIM_Base_Stop(&htim2);
    button_hold_ticks = TIM2->CNT;
    button_hold_ms = button_hold_ticks / 10;
    button_measuring = 0;

    // Keep every ON/OFF interval within TIM10's range.
    if (button_hold_ticks < 4 || button_hold_ticks > 65535)
    {
      static const char message[] = "Hold the button for up to 6.55 seconds\r\n";
      CDC_Transmit_FS((uint8_t *)message, sizeof(message) - 1);
      return;
    }

    pwm_period = button_hold_ticks;
    update_audio();
    pwm_manual_waiting = 0;
    if (pwm_enabled)
      init_pwm();
  }
}

// All of this is used to manage commands from serial interface
static uint8_t line_buffer[LINE_BUFFER_SIZE];
static uint32_t line_len = 0;
/**
  * @brief Collect USB bytes and flag complete commands.
  * @param buf Received bytes.
  * @param len Number of received bytes.
  * @retval None
  */
void CDC_ReceiveCallBack(uint8_t *buf, uint32_t len)
{
  // Prevent overflow, does not handle the command
  if (line_len + len >= LINE_BUFFER_SIZE)
  {
    line_len = 0;
    return;
  }

  // Append received chunk
  memcpy(&line_buffer[line_len], buf, len);
  line_len += len;

  // Process all complete lines
  while (1)
  {
    // Look for '\n' or '\r' inside line_buffer
    uint8_t *line_feed = memchr(line_buffer, '\n', line_len);
    if (line_feed == NULL){
      line_feed = memchr(line_buffer, '\r', line_len);
      if (line_feed == NULL)
      break;
    }

    // Replace \n or \r by terminator
    *line_feed = '\0';

    // Remove optional '\r' in case input was \r\n
    if (line_feed > line_buffer && *(line_feed - 1) == '\r')
    *(line_feed - 1) = '\0';

    uint32_t processed = (line_feed + 1) - line_buffer;

    // Signal the main that there is a new line ready to be checked
    memcpy(line_ready_buffer, line_buffer, processed);
    isr_flags |= ISR_FLAG_RX;

    // Move leftover bytes to start
    line_len -= processed;
    memmove(line_buffer, line_buffer + processed, line_len);
  }
}

/**
  * @brief Execute the received command.
  * @retval None
  */
void handle_new_line()
{
  if (memcmp(line_ready_buffer, COMMAND_CHANGE_FREQ, sizeof(COMMAND_CHANGE_FREQ)) == 0)
  {
    pwm_speed++;
    if (pwm_speed == 3)
      pwm_speed = 0;
    pwm_period = pwm_periods[pwm_speed];
    update_audio();
  }

  else if (memcmp(line_ready_buffer, COMMAND_CHANGE_DUT, sizeof(COMMAND_CHANGE_DUT)) == 0)
  {
    pwm_duty++;
    if (pwm_duty == 3)
      pwm_duty = 0;
  }

  else if (memcmp(line_ready_buffer, COMMAND_PWM_MAN, sizeof(COMMAND_PWM_MAN)) == 0)
  {
    HAL_TIM_Base_Stop(&htim2);
    button_measuring = 0;
    pwm_manual_waiting = 1; // Use the next button hold.
  }

  else if (memcmp(line_ready_buffer, COMMAND_LED_MAN, sizeof(COMMAND_LED_MAN)) == 0)
  {
    pwm_enabled = 0;
    HAL_TIM_Base_Stop_IT(&htim10);
    isr_flags &= ~ISR_FLAG_TIM10;
    HAL_TIM_Base_Stop(&htim2);
    pwm_manual_waiting = 0;
    button_measuring = 0;
  }

  else if (memcmp(line_ready_buffer, COMMAND_LED_PWM, sizeof(COMMAND_LED_PWM)) == 0)
  {
    HAL_TIM_Base_Stop(&htim2);
    pwm_manual_waiting = 0;
    button_measuring = 0;
    init_pwm();
  }

  else if (memcmp(line_ready_buffer, COMMAND_LED_ON, sizeof(COMMAND_LED_ON)) == 0)
  {
    if (!pwm_enabled)
      HAL_GPIO_WritePin(LED_BLINK_GPIO_Port, LED_BLINK_Pin, GPIO_PIN_SET);
  }

  else if (memcmp(line_ready_buffer, COMMAND_LED_OFF, sizeof(COMMAND_LED_OFF)) == 0)
  {
    if (!pwm_enabled)
      HAL_GPIO_WritePin(LED_BLINK_GPIO_Port, LED_BLINK_Pin, GPIO_PIN_RESET);
  }

  else if (memcmp(line_ready_buffer, COMMAND_ACC_ON, sizeof(COMMAND_ACC_ON)) == 0)
  {
    if (accelerometer_ready)
      set_accelerometer(1);
    else
    {
      static const char message[] = "Accelerometer unavailable\r\n";
      CDC_Transmit_FS((uint8_t *)message, sizeof(message) - 1);
    }
  }

  else if (memcmp(line_ready_buffer, COMMAND_ACC_OFF, sizeof(COMMAND_ACC_OFF)) == 0)
  {
    set_accelerometer(0);
  }

  else if (memcmp(line_ready_buffer, COMMAND_MUTE, sizeof(COMMAND_MUTE)) == 0)
  {
    audio_muted = 1;
    if (audio_ready)
      audio_status = cs43l22_mute();
  }

  else if (memcmp(line_ready_buffer, COMMAND_UNMUTE, sizeof(COMMAND_UNMUTE)) == 0)
  {
    audio_muted = 0;
    if (audio_ready)
    {
      // A frequency change while muted may have stopped DMA.
      audio_status = cs43l22_play(buffer_audio, 2 * audio_sample_count);
      if (audio_status == HAL_OK)
        audio_status = cs43l22_unmute();
    }
  }

  else if (memcmp(line_ready_buffer, COMMAND_STANDBY, sizeof(COMMAND_STANDBY)) == 0)
  {
    go_to_standby();
  }

  else if (memcmp(line_ready_buffer, COMMAND_STOP, sizeof(COMMAND_STOP)) == 0)
  {
    go_to_stop();
  }

  else
  {
    // If we receive an unknown command, we send an error message back to the PC
    CDC_Transmit_FS((uint8_t*)"Unknown command\r\n", 17);
  }
}

// Initialize the codec, check if it succeeds and call update_audio
void init_codec_and_play(void)
{
  audio_status = cs43l22_init();
  audio_ready = (audio_status == HAL_OK);
  update_audio();
}

// generates a tone who's frequency follows the PWM frequency * 1000, so changing the pwm freq also changes the sound
void update_audio(void)
{
  if (!audio_ready || pwm_period == 0)
    return;

  // Stop DMA before changing the samples it reads.
  audio_status = cs43l22_stop();
  if (audio_status != HAL_OK)
    return;

  // PWM ticks are 0.1 ms. Scale PWM frequency by 1000.
  audio_frequency = 10000000.0f / pwm_period;
  audio_sample_count = (uint32_t)(SAMPLING_RATE / audio_frequency + 0.5f);
  if (audio_sample_count < 4)
    audio_sample_count = 4; // Limit the tone to 12 kHz.
  if (audio_sample_count > AUDIO_BUFFER_LENGTH)
    audio_sample_count = AUDIO_BUFFER_LENGTH;
  audio_frequency = (float)SAMPLING_RATE / audio_sample_count;

  // Both channels play the same complete sine cycle.
  for (uint32_t i = 0; i < audio_sample_count; i++)
  {
    int16_t sample = 10000 * sinf(2 * 3.14159265f * i / audio_sample_count);
    buffer_audio[2 * i] = sample;
    buffer_audio[2 * i + 1] = sample;
  }

  if (!audio_muted)
    audio_status = cs43l22_play(buffer_audio, 2 * audio_sample_count);
}

// Turn off active peripherals before entering deep sleep.
void prepare_low_power(void)
{
  HAL_TIM_Base_Stop_IT(&htim10);
  HAL_TIM_Base_Stop(&htim2);
  set_accelerometer(0);
  pwm_manual_waiting = 0;
  button_measuring = 0;

  if (audio_ready)
    audio_status = cs43l22_stop();
  HAL_I2S_DMAStop(&hi2s3);
  HAL_I2S_DeInit(&hi2s3);
  audio_ready = 0;
  HAL_GPIO_WritePin(Audio_RST_GPIO_Port, Audio_RST_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOD, LED_BLINK_Pin | LED_ACC_X_Pin | LED_ACC_Y_Pin | LED_ACC_Z_Pin,
                    GPIO_PIN_RESET);

  // Disconnect USB; its clocks will stop too.
  USBD_DeInit(&hUsbDeviceFS);
  line_len = 0;
  HAL_Delay(20);

  __HAL_TIM_CLEAR_FLAG(&htim10, TIM_FLAG_UPDATE);
  __HAL_TIM_CLEAR_FLAG(&htim11, TIM_FLAG_UPDATE);
  HAL_NVIC_ClearPendingIRQ(TIM1_UP_TIM10_IRQn);
  HAL_NVIC_ClearPendingIRQ(TIM1_TRG_COM_TIM11_IRQn);
  HAL_NVIC_ClearPendingIRQ(DMA1_Stream5_IRQn);
  HAL_NVIC_ClearPendingIRQ(SPI3_IRQn);
  HAL_NVIC_ClearPendingIRQ(OTG_FS_IRQn);
  HAL_SuspendTick();
}

void go_to_stop(void)
{
  uint8_t restore_accelerometer = accelerometer_enabled;
  GPIO_PinState restore_led = HAL_GPIO_ReadPin(LED_BLINK_GPIO_Port, LED_BLINK_Pin);
  prepare_low_power();

  // Clear old events, then wait for a fresh button edge.
  __disable_irq();
  isr_flags = 0;
  __HAL_GPIO_EXTI_CLEAR_IT(USER_BUTTON_Pin);
  HAL_NVIC_ClearPendingIRQ(EXTI0_IRQn);
  SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk;
  HAL_PWR_EnterSTOPMode(PWR_LOWPOWERREGULATOR_ON, PWR_STOPENTRY_WFI);
  __enable_irq();

  HAL_ResumeTick();
  SystemClock_Config();
  MX_I2S3_Init();
  init_codec_and_play();

  // Consume the wake-up press before restoring normal operation.
  isr_flags &= ~ISR_FLAG_BUTTON;
  button_last_edge_ms = HAL_GetTick();
  if (pwm_enabled)
    init_pwm();
  else
    HAL_GPIO_WritePin(LED_BLINK_GPIO_Port, LED_BLINK_Pin, restore_led);
  set_accelerometer(restore_accelerometer);
  MX_USB_DEVICE_Init();
}

void go_to_standby(void)
{
  prepare_low_power();
  __disable_irq();
  HAL_NVIC_DisableIRQ(EXTI0_IRQn);
  HAL_PWR_DisableWakeUpPin(PWR_WAKEUP_PIN1); // Reset restarts the board.
  __HAL_GPIO_EXTI_CLEAR_IT(USER_BUTTON_Pin);
  HAL_NVIC_ClearPendingIRQ(EXTI0_IRQn);
  __HAL_PWR_CLEAR_FLAG(PWR_FLAG_WU);
  SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk;
  HAL_PWR_EnterSTANDBYMode();

  while (1)
    __WFI();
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
