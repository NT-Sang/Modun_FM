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
#include "arm_math.h"


/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
#define ADC_BUFFER_SIZE 1024
#define ADC_SAMPLE_RATE 168000.0f
#define FC 33000.0f
#define DELTA_F 2500.0f 
#define PI 3.14159265358979f
#define DAC_BUFFER_SIZE ADC_BUFFER_SIZE

#define DC_SCALE (1.0f - (2.0f * PI * 50.0f) / ADC_SAMPLE_RATE)//0.99813f
#define BLOCK_SIZE   512
#define DAC_SCALE 1600.0f
#define PRE_EMPH_COEFF 0.8833f // r�=50us -> fcat = 1/2PI*ro -> anpha=e^(-2PI*fcat/Fs)
#define NUM_SECTIONS  5

#define TABLE_SIZE 256
#define LPF_IQ_ALPHA  (2.0f*PI*1700.0f / (2.0f*PI*1700.0f  + ADC_SAMPLE_RATE))//0.06f//a = 1 - e^(-2pi*fc / fs)
#define DEMOD_GAIN    (ADC_SAMPLE_RATE / (2.0f * PI * DELTA_F))  
#define OUTPUT_SCALE  1600.0f  
#define DC_ALPHA     (1.0f - (2.0f * PI * 50.0f) / ADC_SAMPLE_RATE)//0.9977f//1.0f - (2.0f * PI * 50.0f) / ADC_SAMPLE_RATE)
#define DEEMPH_ALPHA 0.9237f//// r?=50us -> fcat = 1/2PI*ro -> anpha=e^(-2PI*fcat/Fs)

#define PTT_BTN_PIN GPIO_PIN_1
#define PTT_GPIO_PORT GPIOA
#define RELAY_PIN GPIO_PIN_2
#define RELAY_PORT GPIOA

#define DEBOUNCE_MS  20
#define RELAY_MUTE_MS 30

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
ADC_HandleTypeDef hadc2;
DMA_HandleTypeDef hdma_adc1;
DMA_HandleTypeDef hdma_adc2;

DAC_HandleTypeDef hdac;
DMA_HandleTypeDef hdma_dac1;
DMA_HandleTypeDef hdma_dac2;

TIM_HandleTypeDef htim2;

/* USER CODE BEGIN PV */
//buffers
static uint16_t tx_adc_buf[ADC_BUFFER_SIZE];
static uint16_t rx_adc_buf[ADC_BUFFER_SIZE];
static uint16_t rx_dac_buf[DAC_BUFFER_SIZE];
static uint16_t tx_dac_buf[DAC_BUFFER_SIZE];


//rx

 
//mode
typedef enum { MODE_RX = 0, MODE_TX = 1 }RadioMode_t;
volatile RadioMode_t radio_mode = MODE_RX;
volatile RadioMode_t prev_mode = MODE_RX;

// dma flags 
volatile uint8_t tx_dma_half =0,tx_dma_full =0;
volatile uint8_t rx_dma_half =0,rx_dma_full =0;
//lowpass 1700hz
		float32_t iir_state_lp[NUM_SECTIONS * 2];
		arm_biquad_cascade_df2T_instance_f32 S_IIR_lp;
		const float32_t iir_coeffs_lp[NUM_SECTIONS * 5] = {
    0.001120768371f, 0.002241536742f, 0.001120768371f,  1.974689722f, -0.9791727662f,
    0.001098999637f, 0.002197999274f, 0.001098999637f,  1.936335087f, -0.9407310486f,
    0.001081136754f, 0.002162273508f, 0.001081136754f,  1.904862404f, -0.9091868997f,
    0.001068518497f, 0.002137036994f, 0.001068518497f,  1.882630348f, -0.8869043589f,
    0.001062002149f, 0.002124004298f, 0.001062002149f,  1.871149063f, -0.8753970861f
};
		//bandpass
		float32_t iir_state_bp[NUM_SECTIONS * 2];
		arm_biquad_cascade_df2T_instance_f32 S_IIR_BP;
		const float32_t iir_coeffs_bp[NUM_SECTIONS * 5] = {
    0.1762297004f, 0.0f, -0.1762297004f,  0.9363149405f, -0.8992453814f,
    0.1762297004f, 0.0f, -0.1762297004f,  0.2982853651f, -0.8864234090f,
    0.1633339822f, 0.0f, -0.1633339822f,  0.7640701532f, -0.7465445399f,
    0.1633339822f, 0.0f, -0.1633339822f,  0.3912446797f, -0.7283229232f,
    0.1591057777f, 0.0f, -0.1591057777f,  0.5653149486f, -0.6817884445f
};
		//TX state
static float32_t tx_input_buf[BLOCK_SIZE];
static float32_t tx_lpf_buf  [BLOCK_SIZE];
static float32_t tx_dc_x   = 0.0f;
static float32_t tx_dc_y   = 0.0f;
static float32_t tx_x_prev = 0.0f;
static float32_t tx_phase  = 0.0f;


static const float32_t TX_WC = 2.0f * PI * FC      / ADC_SAMPLE_RATE;
static const float32_t TX_KF = 2.0f * PI * DELTA_F / ADC_SAMPLE_RATE;

// RX state

static float32_t rx_sin_table[TABLE_SIZE];
static float32_t rx_cos_table[TABLE_SIZE];
static float32_t rx_phase_osc      = 0.0f;
static float32_t rx_phase_step = 0.0f;
 
static float32_t rx_I_prev  = 1.0f;
static float32_t rx_Q_prev  = 0.0f;
static float32_t rx_lpf_I   = 0.0f;
static float32_t rx_lpf_Q   = 0.0f;
static float32_t rx_deemph  = 0.0f;
static float32_t rx_dc_prev = 0.0f;
static float32_t rx_dc_y    = 0.0f;
 
 static float32_t rx_in_sig   [BLOCK_SIZE];
static float32_t rx_bp_sig   [BLOCK_SIZE];
static float32_t rx_I_raw    [BLOCK_SIZE], rx_Q_raw    [BLOCK_SIZE];
static float32_t rx_I_f      [BLOCK_SIZE], rx_Q_f      [BLOCK_SIZE];
static float32_t rx_audio    [BLOCK_SIZE];
static float32_t rx_audio_out[BLOCK_SIZE];
float32_t mo_out[BLOCK_SIZE];
float32_t demod[BLOCK_SIZE];
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM2_Init(void);
static void MX_DAC_Init(void);
static void MX_ADC2_Init(void);
/* USER CODE BEGIN PFP */
static void init_trig_table(void);

static void Process_Block_TX(uint32_t start);
static void Process_Block_RX(uint32_t start);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */


float32_t fm_modulate(float32_t ypre)
{

    tx_phase += TX_WC + TX_KF * ypre;
        if (tx_phase >  PI) tx_phase -= 2.0f * PI;
        if (tx_phase < -PI) tx_phase += 2.0f * PI;


    return arm_cos_f32(tx_phase);
}
static void init_trig_table(void)
{
    for (int i = 0; i < TABLE_SIZE; i++) {
        float32_t a     = 2.0f * PI * i / TABLE_SIZE;
        rx_sin_table[i] = sinf(a);
        rx_cos_table[i] = cosf(a);
    }
}
static void start_rx_mode(void)
{
    /* Dừng TX path */
    HAL_ADC_Stop_DMA(&hadc1);
    HAL_DAC_Stop_DMA(&hdac, DAC_CHANNEL_2);
 
    /* Reset TX DAC buffer về mid-rail (tránh DC leak ra PA5) */
    for (int i = 0; i < DAC_BUFFER_SIZE; i++) tx_dac_buf[i] = 2048;
 
    /* Reset RX DSP state */
    rx_I_prev    = 1.0f;
    rx_Q_prev    = 0.0f;
    rx_lpf_I     = 0.0f;
    rx_lpf_Q     = 0.0f;
    rx_deemph    = 0.0f;
    rx_dc_prev   = 0.0f;
    rx_dc_y      = 0.0f;
    rx_phase_osc = 0.0f;
 
    for (int i = 0; i < NUM_SECTIONS * 2; i++) {
        iir_state_lp[i] = 0.0f;
        iir_state_bp[i] = 0.0f;
    }
 
    arm_biquad_cascade_df2T_init_f32(&S_IIR_BP, NUM_SECTIONS,
                                     (float32_t *)iir_coeffs_bp, iir_state_bp);
    arm_biquad_cascade_df2T_init_f32(&S_IIR_lp, NUM_SECTIONS,
                                     (float32_t *)iir_coeffs_lp, iir_state_lp);
 
    for (int i = 0; i < DAC_BUFFER_SIZE; i++) rx_dac_buf[i] = 2048;
 
    /* Clear stale DMA flags */
    rx_dma_half = rx_dma_full = 0;
 
    /* Khởi động RX path */
    HAL_ADC_Start_DMA(&hadc2, (uint32_t *)rx_adc_buf, ADC_BUFFER_SIZE);
    HAL_DAC_Start_DMA(&hdac, DAC_CHANNEL_1,
                      (uint32_t *)rx_dac_buf, DAC_BUFFER_SIZE, DAC_ALIGN_12B_R);
}
static void start_tx_mode(void)
{
    /* Dừng RX path */
    HAL_ADC_Stop_DMA(&hadc2);
    HAL_DAC_Stop_DMA(&hdac, DAC_CHANNEL_1);
 
    /* Reset RX DAC buffer về mid-rail (tránh tiếng pop ra loa) */
    for (int i = 0; i < DAC_BUFFER_SIZE; i++) rx_dac_buf[i] = 2048;
 
    /* Reset TX DSP state */
    tx_dc_x   = 0.0f;
    tx_dc_y   = 0.0f;
    tx_x_prev = 0.0f;
    tx_phase  = 0.0f;
 
    for (int i = 0; i < NUM_SECTIONS * 2; i++) iir_state_lp[i] = 0.0f;
 
    arm_biquad_cascade_df2T_init_f32(&S_IIR_lp, NUM_SECTIONS,
                                     (float32_t *)iir_coeffs_lp, iir_state_lp);
 
    for (int i = 0; i < DAC_BUFFER_SIZE; i++) tx_dac_buf[i] = 2048;
 
    /* Clear stale DMA flags */
    tx_dma_half = tx_dma_full = 0;
 
    /* Khởi động TX path */
    HAL_ADC_Start_DMA(&hadc1, (uint32_t *)tx_adc_buf, ADC_BUFFER_SIZE);
    HAL_DAC_Start_DMA(&hdac, DAC_CHANNEL_2,
                      (uint32_t *)tx_dac_buf, DAC_BUFFER_SIZE, DAC_ALIGN_12B_R);
}
 
static void Process_Block_TX(uint32_t start)
{
     for (int i = 0; i < BLOCK_SIZE; i++)
        tx_input_buf[i] = ((float32_t)tx_adc_buf[start + i] - 2048.0f) / 2048.0f;
    

    arm_biquad_cascade_df2T_f32(&S_IIR_lp, tx_input_buf, tx_lpf_buf, BLOCK_SIZE);
    
    for(int i = 0; i < BLOCK_SIZE; i++) {

        float32_t y = tx_lpf_buf[i] - tx_dc_x + DC_SCALE * tx_dc_y;
        tx_dc_x = tx_lpf_buf[i];
        tx_dc_y = y;
        

        float32_t ypre = y - PRE_EMPH_COEFF * tx_x_prev;
        tx_x_prev = y;
                
        if (ypre >  1.0f) ypre =  1.0f;
        if (ypre < -1.0f) ypre = -1.0f;
        
				
				mo_out[i] = fm_modulate(ypre);
			
        float32_t dac = 2048.0f + mo_out[i] * DAC_SCALE;
        if (dac < 0.0f)    dac = 0.0f;
        if (dac > 4095.0f) dac = 4095.0f;

        tx_dac_buf[i+start ] = (uint16_t)dac;
    }
}
//RX
static void Process_Block_RX(uint32_t start)
{
    for (int i = 0; i < BLOCK_SIZE; i++)
    {
        rx_in_sig[i] = ((float32_t)rx_adc_buf[start + i] - 2048.0f) / 2048.0f;
		}
		arm_biquad_cascade_df2T_f32(&S_IIR_BP, rx_in_sig, rx_bp_sig, BLOCK_SIZE);
		
		for (int i = 0; i < BLOCK_SIZE; i++) {
			
			int idx = (int)(rx_phase_osc * TABLE_SIZE / (2.0f * PI)) & (TABLE_SIZE - 1);

				rx_I_raw[i]  =  rx_bp_sig[i] * rx_cos_table[idx];
        rx_Q_raw[i]  = -rx_bp_sig[i] * rx_sin_table[idx];
        rx_phase_osc    += rx_phase_step;
        if (rx_phase_osc >= 2.0f * PI) rx_phase_osc -= 2.0f * PI;
    }

    for (int i = 0; i < BLOCK_SIZE; i++) {
        rx_I_f[i] = LPF_IQ_ALPHA * rx_I_raw[i] + (1.0f - LPF_IQ_ALPHA) * rx_lpf_I;
        rx_lpf_I  = rx_I_f[i];
        rx_Q_f[i] = LPF_IQ_ALPHA * rx_Q_raw[i] + (1.0f - LPF_IQ_ALPHA) * rx_lpf_Q;
        rx_lpf_Q  = rx_Q_f[i];
    }
		
    for (int i = 0; i < BLOCK_SIZE; i++)
    {
        float32_t Ic  = rx_I_f[i];
        float32_t Qc  = rx_Q_f[i];
        float32_t amp = Ic * Ic + Qc * Qc;
			
        
        if (amp < 0.0001f) {
            demod[i] = 0.0f;
        } else {
            float32_t ssin = Qc * rx_I_prev - Ic * rx_Q_prev;
            float32_t scos = Ic * rx_I_prev + Qc * rx_Q_prev;
            demod[i] = atan2f(ssin, scos) * DEMOD_GAIN;
        }
        rx_I_prev = Ic;
        rx_Q_prev = Qc;

        float32_t ydc = demod[i] - rx_dc_prev + DC_ALPHA * rx_dc_y;
        rx_dc_prev    = demod[i];
        rx_dc_y       = ydc;
        if (ydc >  1.0f) ydc =  1.0f;
        if (ydc < -1.0f) ydc = -1.0f;

       
        demod[i] = ydc + DEEMPH_ALPHA * rx_deemph;
        rx_deemph   = demod[i];
				
				
    }
			 arm_biquad_cascade_df2T_f32(&S_IIR_lp, demod, rx_audio_out, BLOCK_SIZE);
		
    for (int i = 0; i < BLOCK_SIZE; i++) {
        float32_t s = rx_audio_out[i];
        if (s >  6.0f) s =  6.0f;
        if (s < -6.0f) s = -6.0f;
 
        float32_t out = 2048.0f + s * OUTPUT_SCALE;
        if (out > 4095.0f) out = 4095.0f;
        if (out <    0.0f) out = 0.0f;
        rx_dac_buf[start + i] = (uint16_t)out;
    }
}
	
void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc) {
    if(hadc ->Instance == ADC1) tx_dma_half	 = 1;
		else if(hadc -> Instance == ADC2) rx_dma_half = 1;
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc) {
    if(hadc->Instance == ADC1) tx_dma_full =1;
	else if (hadc->Instance ==ADC2) rx_dma_full =1;
	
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
  MX_TIM2_Init();
  MX_DAC_Init();
  MX_ADC2_Init();
  /* USER CODE BEGIN 2 */
////	arm_biquad_cascade_df2T_init_f32(&IIR, numStages, &Coeffs_BPF[0],&State_BPF[0]);
//arm_biquad_cascade_df1_init_f32(&IIR, numStages, Coeffs_BPF, State_BPF);
		init_trig_table();
		rx_phase_step = 2.0f * PI * FC / ADC_SAMPLE_RATE;
		
		/* Khởi động ở chế độ RX (chưa nhấn PTT) */
    radio_mode = MODE_RX;
    prev_mode  = MODE_RX;
		
		arm_biquad_cascade_df2T_init_f32(&S_IIR_BP, NUM_SECTIONS,(float32_t *)iir_coeffs_bp, iir_state_bp);
	 arm_biquad_cascade_df2T_init_f32(&S_IIR_lp, NUM_SECTIONS,(float32_t *)iir_coeffs_lp, iir_state_lp);	
		
		 for (int i = 0; i < DAC_BUFFER_SIZE; i++) {
        rx_dac_buf[i] = 2048;
        tx_dac_buf[i] = 2048;
    }
		
       HAL_GPIO_WritePin(RELAY_PORT, RELAY_PIN, GPIO_PIN_RESET);
		
//		HAL_ADC_Start_DMA(&hadc1, (uint32_t *)tx_adc_buf, ADC_BUFFER_SIZE); /* mic TX */
    HAL_ADC_Start_DMA(&hadc2, (uint32_t *)rx_adc_buf, ADC_BUFFER_SIZE); /* IF  RX */
		
    HAL_DAC_Start_DMA(&hdac, DAC_CHANNEL_1,             /* PA4 → loa     RX */
                      (uint32_t *)rx_dac_buf, DAC_BUFFER_SIZE, DAC_ALIGN_12B_R);
//    HAL_DAC_Start_DMA(&hdac, DAC_CHANNEL_2,             /* PA5 → RF PA   TX */
//                      (uint32_t *)tx_dac_buf, DAC_BUFFER_SIZE, DAC_ALIGN_12B_R);
// 
    HAL_TIM_Base_Start(&htim2);
	
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
	/* ── Debounce state ── */
    static uint8_t  btn_stable  = 1;
    static uint8_t  btn_raw_old = 1;
    static uint32_t btn_tick    = 0;
 /* ── Relay mute state ── */
    typedef enum { RADIO_STABLE, RADIO_MUTING } RelayState_t;
    static RelayState_t relay_state = RADIO_STABLE;
    static uint32_t     mute_tick   = 0;
    static RadioMode_t  pending_mode = MODE_RX;
 

  while (1)
  { 

    /* ── Debounce nút PTT ── */
    uint8_t btn_raw = HAL_GPIO_ReadPin(PTT_GPIO_PORT, PTT_BTN_PIN);
    if (btn_raw != btn_raw_old) {
        btn_tick    = HAL_GetTick();
        btn_raw_old = btn_raw;
    }
    if ((HAL_GetTick() - btn_tick) >= DEBOUNCE_MS)
        btn_stable = btn_raw;

    RadioMode_t new_mode = (btn_stable == GPIO_PIN_RESET) ? MODE_TX : MODE_RX;

    /* ── Phát hiện chuyển mode ── */
    if (new_mode != prev_mode && relay_state == RADIO_STABLE)
    {
        pending_mode = new_mode;
        relay_state  = RADIO_MUTING;
        mute_tick    = HAL_GetTick();

        /* Dừng mode đang chạy NGAY, relay chưa chuyển — chờ đủ RELAY_MUTE_MS */
        if (pending_mode == MODE_TX) {
            HAL_ADC_Stop_DMA(&hadc2);
            HAL_DAC_Stop_DMA(&hdac, DAC_CHANNEL_1);
            for (int i = 0; i < DAC_BUFFER_SIZE; i++) rx_dac_buf[i] = 2048;
        } else {
            HAL_ADC_Stop_DMA(&hadc1);
            HAL_DAC_Stop_DMA(&hdac, DAC_CHANNEL_2);
            for (int i = 0; i < DAC_BUFFER_SIZE; i++) tx_dac_buf[i] = 2048;
        }
    }

    /* ── Xử lý thời gian mute relay ── */
    if (relay_state == RADIO_MUTING)
    {
        tx_dma_half = tx_dma_full = 0;
        rx_dma_half = rx_dma_full = 0;

        if ((HAL_GetTick() - mute_tick) >= RELAY_MUTE_MS)
        {
            radio_mode  = pending_mode;
            prev_mode   = pending_mode;
            relay_state = RADIO_STABLE;

            if (radio_mode == MODE_TX) {
                HAL_GPIO_WritePin(RELAY_PORT, RELAY_PIN, GPIO_PIN_SET);
                start_tx_mode();
            } else {
                HAL_GPIO_WritePin(RELAY_PORT, RELAY_PIN, GPIO_PIN_RESET);
                start_rx_mode();
            }
        }
        continue;
    }

    /* ── DSP Processing ── */
    if (radio_mode == MODE_TX)
    {
        if (tx_dma_half) { tx_dma_half = 0; Process_Block_TX(0);          }
        if (tx_dma_full) { tx_dma_full = 0; Process_Block_TX(BLOCK_SIZE); }
    }
    else
    {
        if (rx_dma_half) { rx_dma_half = 0; Process_Block_RX(0);          }
        if (rx_dma_full) { rx_dma_full = 0; Process_Block_RX(BLOCK_SIZE); }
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
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 168;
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
  hadc1.Init.ScanConvMode = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
  hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIGCONV_T2_TRGO;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DMAContinuousRequests = ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_56CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief ADC2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC2_Init(void)
{

  /* USER CODE BEGIN ADC2_Init 0 */

  /* USER CODE END ADC2_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC2_Init 1 */

  /* USER CODE END ADC2_Init 1 */

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc2.Instance = ADC2;
  hadc2.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc2.Init.Resolution = ADC_RESOLUTION_12B;
  hadc2.Init.ScanConvMode = DISABLE;
  hadc2.Init.ContinuousConvMode = DISABLE;
  hadc2.Init.DiscontinuousConvMode = DISABLE;
  hadc2.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
  hadc2.Init.ExternalTrigConv = ADC_EXTERNALTRIGCONV_T2_TRGO;
  hadc2.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc2.Init.NbrOfConversion = 1;
  hadc2.Init.DMAContinuousRequests = ENABLE;
  hadc2.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc2) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_3;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_56CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC2_Init 2 */

  /* USER CODE END ADC2_Init 2 */

}

/**
  * @brief DAC Initialization Function
  * @param None
  * @retval None
  */
static void MX_DAC_Init(void)
{

  /* USER CODE BEGIN DAC_Init 0 */

  /* USER CODE END DAC_Init 0 */

  DAC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN DAC_Init 1 */

  /* USER CODE END DAC_Init 1 */

  /** DAC Initialization
  */
  hdac.Instance = DAC;
  if (HAL_DAC_Init(&hdac) != HAL_OK)
  {
    Error_Handler();
  }

  /** DAC channel OUT1 config
  */
  sConfig.DAC_Trigger = DAC_TRIGGER_T2_TRGO;
  sConfig.DAC_OutputBuffer = DAC_OUTPUTBUFFER_ENABLE;
  if (HAL_DAC_ConfigChannel(&hdac, &sConfig, DAC_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }

  /** DAC channel OUT2 config
  */
  if (HAL_DAC_ConfigChannel(&hdac, &sConfig, DAC_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN DAC_Init 2 */

  /* USER CODE END DAC_Init 2 */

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
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 499;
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
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA2_CLK_ENABLE();
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream5_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream5_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn);
  /* DMA1_Stream6_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream6_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream6_IRQn);
  /* DMA2_Stream0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);
  /* DMA2_Stream2_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream2_IRQn, 0, 0);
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
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, GPIO_PIN_RESET);

  /*Configure GPIO pin : PA1 */
  GPIO_InitStruct.Pin = GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PA2 */
  GPIO_InitStruct.Pin = GPIO_PIN_2;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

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
