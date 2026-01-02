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

#include <string.h>
#include <stdio.h>
#include <stdbool.h>
#include <math.h>   // Necessário para a função fabs()

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

// --- Estrutura para os Dados de Calibração de Cada Sensor ---
typedef struct {
    uint16_t adc_0_deg;
    uint16_t adc_100_deg;
} SensorCalibData;

// --- Enumeração para os Estados da Máquina de Estados (Projeto 3) - REVISADA ---
typedef enum {
    STATE_INITIAL,                      // Estado inicial: espera o tempo inicial
    STATE_AGUARDANDO_TESTE,             // Aguarda a detecção do DUT ou início manual do aquecimento
    STATE_AQUECIMENTO_PREPARO,          // Aquece a câmara interna com o aquecedor interno
    STATE_AGUARDA_DUT_LIGAR,            // NOVO ESTADO: Mantém a temperatura e aguarda o DUT ligar
    STATE_ESTABILIZACAO_TESTE,          // Estabiliza a temperatura para o teste (controle PI entra aqui)
    STATE_COLETA_DADOS_ESTAVEIS,        // Coleta de dados com o sistema em equilíbrio
    STATE_RESFRIAMENTO_FINAL,           // Resfria a câmara após o teste
    STATE_FINISHED,                     // Processo de teste concluído
    STATE_ERROR                         // Estado de erro (e.g., timeout)
} SystemState_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

// --- Definições Globais e Constantes ---


// --- Parâmetros da Lógica Hierárquica da Ventoinha Interna ---
#define SATURATION_TIME_THRESHOLD_MS 90000 // 30 segundos
#define DC_ADJUST_STEP_PERCENT 5           // 5% (passo de ajuste)
#define DC_ADJUST_STEP       (PWM_PERIOD * DC_ADJUST_STEP_PERCENT / 100)
#define DC_INTERNAL_FAN_MIN  (PWM_PERIOD * 30 / 100) // 30%
#define DC_INTERNAL_FAN_MAX  (PWM_PERIOD)            // 100%
#define DC_EXTERNAL_FAN_LOW_THRESHOLD  (PWM_PERIOD * 5 / 100)  // 5%
#define DC_EXTERNAL_FAN_HIGH_THRESHOLD (PWM_PERIOD * 95 / 100) // 95%



// Configuração do PWM
#define PWM_PERIOD 999 // Período de 1000 ciclos para um clock de 1kHz

// Configuração dos Intervalos de Tempo (Não-bloqueantes)
// ATUALIZADO: Tempo de Amostragem (Ts) ajustado para 1.0s (1000ms) para coincidir com o cálculo do Matlab
#define CONTROL_INTERVAL_MS 100     // Intervalo para a lógica de controle (1000ms)
#define LOG_INTERVAL_MS 2500        // Intervalo para o envio de dados via UART (1s)
#define LED_TOGGLE_INTERVAL_MS 1000  // Intervalo para o LED de status (500ms)

// ADICIONADO: Intervalo de piscar do LED em caso de erro (pisca rápido)
#define ERROR_LED_BLINK_INTERVAL_MS 100

// --- Parâmetros de Estabilidade e Aquisição ---
#define STABILITY_BAND_DEG 1.0f                      // Banda máxima de variação para regime permanente (1°C)
#define STABILITY_CHECK_TIME_MS (30 * 60 * 1000)     // Tempo de confirmação de estabilidade: 10 minutos
#define THRESHOLD_EXT_DIFF_DEG 0.01f                 // Diferença de temperatura para o controle da câmara externa

// Limiares de Controle (em Graus Celsius)
#define THRESHOLD_HEATING_DUT_TARGET 70.0f          // Temperatura alvo para aquecimento com DUT
#define THRESHOLD_COOLING_FINAL_TARGET 25.0f        // Temperatura alvo final (ambiente)
#define THRESHOLD_HYSTERESIS_DEG 0.01f               // Banda de histerese (0.5°C)

// Tempos de Estabilização/Espera (em milissegundos)
#define INITIAL_WAIT_TIME_MS (15 * 60 * 1000)                   // Tempo inicial antes de começar (60s)
#define STABLE_TEMP_WINDOW_MS 60000                  // não usado // Tempo de espera para iniciar aquisição de potência do DUT (60 segundos) não usado
#define ACQUISITION_TIME_MS (30 * 60 * 1000)         // Tempo de coleta de dados: 30 minutos
#define ACQUISITION_COOLING_TIMEOUT_MS (3 * 60 * 60 * 1000)        // Timeout para resfriamento durante aquisição (5 minutos)

// --- Definições para Oversampling e Média Móvel ---
#define OSR 400
#define NUM_ADC_CHANNELS 5
#define MOVING_AVG_SIZE 10 // Recomendação mantida, pois 10 amostras (10s de atraso) é insignificante para a planta lenta (tau=435s)

// --- Coeficientes do Controlador PI (Discretizado via MATLAB) ---
// Obtidos da discretização ZOH (Ts = 1.0s):
#define PI_B0   -269.7349f//-0.468745f // Coeficiente b0 do numerador discreto
#define PI_B1    269.6729f//0.468637f // Coeficiente b1 do numerador discreto

// --- Variáveis do Controlador PI (Ventoinha Externa) ---
#define PI_SAT_MAX  (float)PWM_PERIOD
#define PI_SAT_MIN  0 // ele demora muito para começar a rodar

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;

UART_HandleTypeDef huart3;

/* USER CODE BEGIN PV */

// Variáveis para Lógica Hierárquica da Ventoinha Interna (Duty Cycle de faixa)
uint32_t low_saturation_start_time_ms = 0;  // Tempo que a ventoinha externa entrou em baixa saturação
uint32_t high_saturation_start_time_ms = 0; // Tempo que a ventoinha externa entrou em alta saturação

// --- Variáveis de Controle e Estado do Sistema ---
SystemState_t current_state = STATE_INITIAL;
uint32_t state_entry_time_ms = 0; // Tempo de entrada no estado atual

// Variáveis para Duty Cycles do PWM (0 a PWM_PERIOD)
uint32_t duty_pump = 0;             // duty_bomba
uint32_t duty_internal_heater = 0;  // duty_aquecedor_interno
uint32_t duty_internal_fan = 0;     // duty_ventoinha_interna
uint32_t duty_external_heater = 0;  // duty_aquecedor_externo
uint32_t duty_external_fan = 0;     // duty_ventoinha_externa // ele demota muito pra começar a rodar

// --- Definições para Oversampling/DMA ---
// Buffer de DMA para oversampling.
uint16_t dma_oversample_buf[NUM_ADC_CHANNELS * OSR];
// Array para armazenar os valores finais e médios do ADC para cada canal
volatile uint16_t oversampled_adc_values[NUM_ADC_CHANNELS]; // PA0, PA1, PA2, PA4, PA5 (5 canais)

// --- Variáveis para Média Móvel (Suavização) ---
float moving_avg_buffer_ci[MOVING_AVG_SIZE];
uint8_t moving_avg_index_ci = 0;
float smoothed_temperature_ci = 0.0f; // CI = Câmara Interna

float moving_avg_buffer_ce[MOVING_AVG_SIZE];
uint8_t moving_avg_index_ce = 0;
float smoothed_temperature_ce = 0.0f; // CE = Câmara Externa

float moving_avg_buffer_amb[MOVING_AVG_SIZE];
uint8_t moving_avg_index_amb = 0;
float smoothed_temperature_amb = 0.0f; // AMB = Ambiente

float moving_avg_buffer_water_in[MOVING_AVG_SIZE];
uint8_t moving_avg_index_water_in = 0;
float smoothed_temperature_water_in = 0.0f; // Entrada de Água

float moving_avg_buffer_water_out[MOVING_AVG_SIZE];
uint8_t moving_avg_index_water_out = 0;
float smoothed_temperature_water_out = 0.0f; // Saída de Água

// Variáveis para Armazenar as Temperaturas Convertidas (float) - Valores Instantâneos
float temperature_internal_chamber = 0.0f; // temperature_camara_interna
float temperature_external_chamber = 0.0f; // temperature_camara_externa
float temperature_ambient = 0.0f;          // temperature_ambiente
float temperature_water_in = 0.0f;         // temperature_agua_entrada
float temperature_water_out = 0.0f;        // temperature_agua_saida

// --- Variáveis de CONTROLE DE ESTABILIDADE E REGIME PERMANENTE (PARA STATE_ESTABILIZACAO_TESTE) ---
uint32_t stability_check_start_time = 0; // Tempo que o ciclo de 10 min começou
float min_temp_during_check = 999.0f;    // Mínimo de temperatura no ciclo de 10 min
float max_temp_during_check = -999.0f;   // Máximo de temperatura no ciclo de 10 min

// Flag para escolher o modo de aquecimento
bool use_internal_heater = false; // Defina como 'true' para usar aquecedor interno, 'false' para DUT

// --- Variáveis do Controlador PI (Ventoinha Externa) ---
static float u_k_minus_1 = 0.0f; // Saída do controlador no passo anterior colocando o valor infeior como 50
static float e_k_minus_1 = 0.0f; // Erro no passo anterior
static float setpoint_internal_temp_deg = 0.0f; // setpoint_temp_interna_deg

// --- DADOS DE CALIBRAÇÃO DE CADA SENSOR ---
// Mapeamento ADC (baseado no código anterior): 0=Amb, 1=Agua_E, 2=CE, 3=Agua_S, 4=CI
// Calibração ajustada para {267, 3795} conforme solicitado.
SensorCalibData calib_data[5] = {
    {267, 3795}, // 0: Temp Ambiente (PA0) -> Usando o oversampled_adc_values[0]
	{267, 3795}, // 1: Entrada Água (PA1) -> Usando o oversampled_adc_values[1]
	{267, 3795}, // 2: Câmara Externa (PA2) -> Usando o oversampled_adc_values[2]
	{267, 3795}, // 3: Saída Água (PA4) -> Usando o oversampled_adc_values[3]
	{267, 3795}  // 4: Câmara Interna (PA5) -> Usando o oversampled_adc_values[4]
};

// Variáveis para Controle de Tempo Não-Bloqueante
uint32_t last_log_time_ms = 0;
uint32_t last_control_time_ms = 0;
volatile uint32_t last_led_toggle_time_ms = 0;
static uint32_t last_error_led_toggle_time_ms = 0;
static bool error_message_sent = false;

// Variáveis para Armazenamento de Dados de Aquisição (Médias)
// VARIÁVEIS DE ACUMULAÇÃO DE TEMPERATURA DURANTE O REGIME PERMANENTE
float acquisition_temp_ci_avg = 0.0f;        // Média da Câmara Interna (CI)
float acquisition_temp_ce_avg = 0.0f;        // Média da Câmara Externa (CE)
float acquisition_temp_amb_avg = 0.0f;       // Média da Temperatura Ambiente (Amb)
float acquisition_temp_water_in_avg = 0.0f;  // Média da Água de Entrada (Water In)
float acquisition_temp_water_out_avg = 0.0f; // Média da Água de Saída (Water Out)

float acquisition_power_dut_on_avg = 0.0f;
uint32_t acquisition_sample_count = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);
static void MX_USART3_UART_Init(void);
/* USER CODE BEGIN PFP */

void UART_SendString(char* str);
float convert_adc_to_celsius(uint16_t adc_value, SensorCalibData calib);
float calculate_moving_average(float* buffer, uint8_t* index, float newValue);
void reset_stability_check(void);
void Set_All_Actuators_Off(void);
void run_pi_controller(void);
void adjust_internal_fan_duty(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */


/**
 * @brief Lógica hierárquica para ajustar o duty cycle da ventoinha interna (duty_internal_fan).
 * Atua para dar folga ao controlador PI principal (duty_external_fan) quando ele satura.
 * @retval None
 */
void adjust_internal_fan_duty(void) {
    uint32_t current_time = HAL_GetTick();

    // 1. CHECAGEM DE ALTA SATURAÇÃO (Ventoinha Externa no Máximo, precisando de mais resfriamento)
    if (duty_external_fan >= DC_EXTERNAL_FAN_HIGH_THRESHOLD) {
        // Reseta o timer de baixa saturação, inicia/mantém o timer de alta saturação.
        low_saturation_start_time_ms = 0;
        if (high_saturation_start_time_ms == 0) {
            high_saturation_start_time_ms = current_time;
        }

        // Se permaneceu em alta saturação por tempo suficiente (30 segundos)
        if (current_time - high_saturation_start_time_ms >= SATURATION_TIME_THRESHOLD_MS) {
            // Aumenta o DC da ventoinha interna em 5%
            duty_internal_fan += DC_ADJUST_STEP;

            // Limita no máximo (100%)
            if (duty_internal_fan > DC_INTERNAL_FAN_MAX) {
            	duty_internal_fan= DC_INTERNAL_FAN_MAX;
            }

            // Reinicia o timer para a próxima checagem
            high_saturation_start_time_ms = current_time;
        }

    }
    // 2. CHECAGEM DE BAIXA SATURAÇÃO (Ventoinha Externa no Mínimo, resfriamento fácil)
    else if (duty_external_fan <= DC_EXTERNAL_FAN_LOW_THRESHOLD) {
        // Reseta o timer de alta saturação, inicia/mantém o timer de baixa saturação.
        high_saturation_start_time_ms = 0;
        if (low_saturation_start_time_ms == 0) {
            low_saturation_start_time_ms = current_time;
        }

        // Se permaneceu em baixa saturação por tempo suficiente (30 segundos)
        if (current_time - low_saturation_start_time_ms >= SATURATION_TIME_THRESHOLD_MS) {
            // Diminui o DC da ventoinha interna em 5%
            if (duty_internal_fan > DC_INTERNAL_FAN_MIN) { // Só diminui se estiver acima do mínimo
                duty_internal_fan -= DC_ADJUST_STEP;
            }

            // Garante que não caia abaixo do mínimo (30%)
            if (duty_internal_fan < DC_INTERNAL_FAN_MIN) {
                duty_internal_fan = DC_INTERNAL_FAN_MIN;
            }

            // Reinicia o timer para a próxima checagem
            low_saturation_start_time_ms = current_time;
        }

    }
    // 3. REGIME NORMAL (PI atua livremente)
    else {
        // O PI está atuando bem. Reseta ambos os timers de saturação.
        high_saturation_start_time_ms = 0;
        low_saturation_start_time_ms = 0;
    }
}


/**
 * @brief Reinicializa as variáveis de controle de regime permanente (Tempo/Banda).
 * @retval None
 */
void reset_stability_check() {
    stability_check_start_time = HAL_GetTick();
    // Usa a temperatura suavizada da câmara interna como ponto de partida
    min_temp_during_check = smoothed_temperature_ci;
    max_temp_during_check = smoothed_temperature_ci;
}


/**
 * @brief Adiciona uma nova amostra ao buffer e calcula a nova média móvel.
 * @param buffer: Ponteiro para o buffer de média móvel.
 * @param index: Ponteiro para o índice do buffer.
 * @param newValue: A nova amostra a ser adicionada.
 * @retval A nova média móvel.
 */
float calculate_moving_average(float* buffer, uint8_t* index, float newValue) {
    buffer[*index] = newValue;
    *index = (*index + 1) % MOVING_AVG_SIZE;

    float sum = 0.0f;
    for (int i = 0; i < MOVING_AVG_SIZE; i++) {
        sum += buffer[i];
    }
    return sum / MOVING_AVG_SIZE;
}


/**
 * @brief Executa o controlador PI na forma de velocidade (incremental) para a ventoinha externa.
 * O controlador ajusta o duty cycle da ventoinha externa para manter a temperatura
 * da câmara interna no setpoint definido.
 * @retval None
 */
void run_pi_controller(void) {
    float e_k = setpoint_internal_temp_deg - smoothed_temperature_ci; // Erro atual

    // Saída do controlador discreto (variação)
    // delta_u_k = b0 * e[k] + b1 * e[k-1]
    // Coeficientes PI_B0 e PI_B1 são constantes fixas (calculadas via Matlab ZOH com Ts=1.0s)
    float delta_u_k = PI_B0 * e_k + PI_B1 * e_k_minus_1;

    // Saída do controlador atual
    // u[k] = u[k-1] + delta_u_k
    float u_k = u_k_minus_1 + delta_u_k;


    // Mantendo u_k sem saturação mínima para o cálculo do integrador
	// A saturação do integrador deve ser feita para evitar wind-up, mas
	// a saturação mínima deve ser 0 para permitir que u_k diminua.

	if (u_k > PI_SAT_MAX) {
		u_k = PI_SAT_MAX;
	} else if (u_k < 0.0) { // O integrador pode ir a 0.0 ou ser negativo
		u_k = 0.0;          // para permitir que o DC seja 0%
	}

	// -----------------------------------------------------------------
	// NOVO PASSO: COMPENSAÇÃO DA ZONA MORTA (DEAD ZONE)
	// -----------------------------------------------------------------
	const float DEAD_ZONE_DC = 45; // 6.3% pois se não ele da comfliro com os 50 do controle em cascata
	float duty_final;

	if (u_k > 0.0) {
		// Se o PI demanda alguma atuação (u_k > 0),
		// a atuação final deve ser: DEAD_ZONE_DC + (u_k * (100 - DEAD_ZONE_DC) / 100)

		// Versão simplificada (adiciona o bias e re-escala ligeiramente)
		duty_final = u_k + DEAD_ZONE_DC;

		// Certifique-se de que a compensação não exceda 100%
		if (duty_final > PI_SAT_MAX) {
			duty_final = PI_SAT_MAX;
		}
	} else {
		// Se u_k for 0, o ventilador deve ser desligado.
		duty_final = 0.0;
	}

	// Atualiza o duty cycle da ventoinha externa
	duty_external_fan = (uint32_t)duty_final;

    // Atualiza os valores para o próximo ciclo
    u_k_minus_1 = u_k;
    e_k_minus_1 = e_k;
}


/**
* @brief Função utilitária para enviar uma string via UART.
* @param str: Ponteiro para a string a ser enviada.
* @retval None
*/
void UART_SendString(char* str) {
    HAL_UART_Transmit(&huart3, (uint8_t*)str, strlen(str), HAL_MAX_DELAY);
}

/**
* @brief Converte um valor ADC bruto em temperatura Celsius usando calibração de 2 pontos.
* @param adc_value: Valor ADC bruto a ser convertido.
* @param calib: Estrutura com os dados de calibração para o sensor.
* @retval Temperatura em graus Celsius (float).
*/
float convert_adc_to_celsius(uint16_t adc_value, SensorCalibData calib) {
    // Evita divisão por zero se os pontos de calibração forem os mesmos.
    if (calib.adc_100_deg == calib.adc_0_deg) {
        return 0.0f;
    }
    // Fórmula de interpolação linear: (ADC_lido - ADC_0C) * (100 / (ADC_100C - ADC_0C))
    // Offset de +2.0f adicionado conforme solicitado.
    return ((float)adc_value - (float)calib.adc_0_deg) * (100.0f / ((float)calib.adc_100_deg - (float)calib.adc_0_deg)) + 2.0f;  // esse 2.0f provavelmente é porque esqueci de considerar o coeficiente linear da equação que converte
}

/**
* @brief Desliga todos os atuadores (PWMs em 0%).
* @retval None
*/
void Set_All_Actuators_Off(void) {
    duty_pump = 0;
    duty_internal_heater = 0;
    duty_internal_fan = 0;
    duty_external_heater = 0;
    duty_external_fan = 0;
}

// --- Função de Callback do ADC (DMA Completa) - Oversampling ---
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc) {
    if(hadc->Instance == ADC1) {
        uint32_t sum;

        for (int i = 0; i < NUM_ADC_CHANNELS; i++) {
            sum = 0;
            // Cálculo da média oversampled (Soma das OSR amostras do canal i)
            for (int j = 0; j < OSR; j++) {
                // Índice: j * NUM_ADC_CHANNELS + i
                sum += dma_oversample_buf[j * NUM_ADC_CHANNELS + i];
            }
            // Armazena a média (uso de 16 bits para o valor final)
            oversampled_adc_values[i] = (uint16_t)(sum / OSR);
        }
    }
}

// Redefine a função de output para permitir usar 'printf' com a UART.
#ifdef __GNUC__
int __io_putchar(int ch)
#else
int fputc(int ch, FILE *f)
#endif /* __GNUC__ */
{
    HAL_UART_Transmit(&huart3, (uint8_t *)&ch, 1, HAL_MAX_DELAY);
    return ch;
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
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */

  // --- Inicia a Geração de PWM em Todos os Canais ---
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2); // Bomba (TIM2_CH2 - PB3)
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1); // Aquecedor Interno (TIM3_CH1 - PB4)
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2); // Ventoinha Interna (TIM3_CH2 - PB5)
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1); // Aquecedor Externo (TIM4_CH1 - PB6)
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_2); // Ventoinha Externa (TIM4_CH2 - PB7)

  // --- Define e Aplica os Duty Cycles Iniciais (Todos Desligados) ---
  Set_All_Actuators_Off(); // Usa a nova função para desligar tudo

  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, duty_pump);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, duty_internal_heater);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, duty_internal_fan);
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, duty_external_heater);
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_2, duty_external_fan);

  // Inicializa o tempo de entrada no estado para a máquina de estados
  state_entry_time_ms = HAL_GetTick();

  // INICIAR A CONVERSÃO DO ADC E O DMA AQUI, UMA ÚNICA VEZ
  HAL_ADC_Start_DMA(&hadc1, (uint32_t*)dma_oversample_buf, NUM_ADC_CHANNELS * OSR);

//  duty_external_fan = PWM_PERIOD/2 ;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

	  // =========================================================================
	  // --- Lógica de Controle Periódica (Não-bloqueante) ---
	  // =========================================================================
	  if (HAL_GetTick() - last_control_time_ms >= CONTROL_INTERVAL_MS)
	  {
	      last_control_time_ms = HAL_GetTick();

	      // 1. CONVERSÃO E FILTRO (Média Móvel)
          // Mapeamento ADC (baseado nas calibrações): 0=Amb, 1=Agua_E, 2=CE, 3=Agua_S, 4=CI
	      temperature_ambient = convert_adc_to_celsius(oversampled_adc_values[0], calib_data[0]);
	      temperature_water_in = convert_adc_to_celsius(oversampled_adc_values[1], calib_data[1]);
	      temperature_water_out = convert_adc_to_celsius(oversampled_adc_values[2], calib_data[2]);
	      temperature_external_chamber = convert_adc_to_celsius(oversampled_adc_values[3], calib_data[3]);
	      temperature_internal_chamber = convert_adc_to_celsius(oversampled_adc_values[4], calib_data[4]);

          smoothed_temperature_amb = calculate_moving_average(moving_avg_buffer_amb, &moving_avg_index_amb, temperature_ambient);
          smoothed_temperature_water_in = calculate_moving_average(moving_avg_buffer_water_in, &moving_avg_index_water_in, temperature_water_in);
          smoothed_temperature_ce = calculate_moving_average(moving_avg_buffer_ce, &moving_avg_index_ce, temperature_external_chamber);
          smoothed_temperature_water_out = calculate_moving_average(moving_avg_buffer_water_out, &moving_avg_index_water_out, temperature_water_out);
          smoothed_temperature_ci = calculate_moving_average(moving_avg_buffer_ci, &moving_avg_index_ci, temperature_internal_chamber);


          // 2. CONTROLE ON/OFF DA CÂMARA EXTERNA (CE acompanha CI) - Prioridade Máxima
          // Lógica: Se CE está mais fria que CI, aqueça CE.

          if (smoothed_temperature_ce < (smoothed_temperature_ci - THRESHOLD_EXT_DIFF_DEG)) {
               // CE está muito fria: Ligar aquecedor externo (ON)
               duty_external_heater = PWM_PERIOD;
           } else {
               // CE está muito quente ou dentro da banda: Desligar aquecedor externo (OFF)
               duty_external_heater = 0;
           }


	      // --- Máquina de Estados de Controle (REVISADA E CORRIGIDA) ---
	      switch (current_state) {
	          case STATE_INITIAL:
                  duty_internal_fan = 0; //PWM_PERIOD; // Valor inicial em 60%, zerado para que a calibração lide apenas com a temp agua pura

	        	  duty_pump = PWM_PERIOD * 4/10;
	              // Aguarda o tempo inicial para garantir que o sistema está pronto
	              // Os atuadores são desligados por Set_All_Actuators_Off() no bloco anterior
	              if (HAL_GetTick() - state_entry_time_ms >= INITIAL_WAIT_TIME_MS) {
	                  current_state = STATE_AGUARDANDO_TESTE;
	                  state_entry_time_ms = HAL_GetTick();
	              }
	              break;

	          case STATE_AGUARDANDO_TESTE:
	              Set_All_Actuators_Off(); // Garante tudo desligado
	              // Lógica de detecção do DUT baseada em aumento de temperatura da CI
	              if (smoothed_temperature_ci > (smoothed_temperature_amb + THRESHOLD_HYSTERESIS_DEG * 100)) {// no caso temp ambeinte sempre ta muito baio e viciosamente sempre esse caminho é tomado
	                  // DUT ligou: Seta o setpoint para a temperatura atual do DUT e inicia a estabilização
	                  setpoint_internal_temp_deg = THRESHOLD_HEATING_DUT_TARGET;
	                  // --- NOVO: Inicializa a ventoinha interna e os timers ---
	                  duty_internal_fan = PWM_PERIOD * 3 / 10; // Valor inicial em 60%
	                  low_saturation_start_time_ms = 0;
	                  high_saturation_start_time_ms = 0;
	                  // --------------------------------------------------------
	                  current_state = STATE_ESTABILIZACAO_TESTE;
	                  reset_stability_check(); // Inicia a checagem de 10 min/1°C
	              }
	              // Ou, se a flag de aquecimento interno estiver ativa e o aquecimento ainda não começou
	              else if (use_internal_heater == true) {
	                  current_state = STATE_AQUECIMENTO_PREPARO;
	                  state_entry_time_ms = HAL_GetTick();
	              }
	              break;


	          ////////////////////////////////////////////////////////////////////

	          case STATE_AQUECIMENTO_PREPARO:// pelo vicio temp ambiente sempre menor que a da camara in esse modo nunca é atingido
	              // Aquece a câmara interna com o aquecedor interno
	              duty_pump = 0;
	              duty_internal_fan = PWM_PERIOD / 2; // Ventoinha interna para circulação
	              duty_external_fan = 0; // Ventoinha externa desligada

	              // Lógica de aquecimento da câmara interna
	              if (smoothed_temperature_ci < THRESHOLD_HEATING_DUT_TARGET) {
	                  duty_internal_heater = PWM_PERIOD; // Liga no máximo para aquecer rápido
	              } else {
	                  duty_internal_heater = 0;
	                  // Transição para o novo estado de espera do DUT
	                  current_state = STATE_AGUARDA_DUT_LIGAR;
	                  state_entry_time_ms = HAL_GetTick();
	              }
	              // duty_external_heater já é controlado no Bloco 2 acima.
	              break;

	          case STATE_AGUARDA_DUT_LIGAR:// pelo vicio temp ambiente sempre menor que a da camara in esse modo nunca é atingido
	              duty_pump = 0;
	              duty_internal_fan = PWM_PERIOD / 2; // Ventoinha interna para circulação

	              // Controle de histerese para manter a temperatura com o aquecedor interno
	              if (smoothed_temperature_ci < (THRESHOLD_HEATING_DUT_TARGET - THRESHOLD_HYSTERESIS_DEG)) {
	                  duty_internal_heater = PWM_PERIOD / 2; // Liga o aquecedor
	              } else if (smoothed_temperature_ci > (THRESHOLD_HEATING_DUT_TARGET + THRESHOLD_HYSTERESIS_DEG)) {
	                  duty_internal_heater = 0; // Desliga o aquecedor
	              }
	              // duty_external_heater já é controlado no Bloco 2 acima.

	              // Transição para o próximo estado ao detectar que o DUT ligou (perturbação na temperatura)
	              if (smoothed_temperature_ci > (THRESHOLD_HEATING_DUT_TARGET + THRESHOLD_HYSTERESIS_DEG * 100)) {
	                   setpoint_internal_temp_deg = smoothed_temperature_ci;
	                   current_state = STATE_ESTABILIZACAO_TESTE;
	                   reset_stability_check(); // Inicia a checagem de 10 min/1°C
	              }
	              break;


		      ////////////////////////////////////////////////////////////////////


	          case STATE_ESTABILIZACAO_TESTE:
	              // O DUT é a fonte de calor. O PI controla a ventoinha externa para manter o setpoint.
	              // ATUALIZADO: Aquecedor interno deve estar DESLIGADO.
	              duty_internal_heater = 0;

	              duty_pump = PWM_PERIOD * 4 / 10; // Bomba ligada para circulação da água
	              // duty_external_heater já é controlado no Bloco 2 acima.

	              // Executa o controle PI para a ventoinha externa
	              run_pi_controller();

	              adjust_internal_fan_duty(); // Ventoinha interna ligada para circulação

                  // 3. ATUALIZAÇÃO DA CHECAGEM DE ESTABILIDADE (BANDA)
	              if (smoothed_temperature_ci < min_temp_during_check) {
	                  min_temp_during_check = smoothed_temperature_ci;
	              }
	              if (smoothed_temperature_ci > max_temp_during_check) {
	                  max_temp_during_check = smoothed_temperature_ci;
	              }

	              // 4. Lógica de VERIFICAÇÃO DE ESTABILIDADE (TEMPO)
	              if (HAL_GetTick() - stability_check_start_time >= STABILITY_CHECK_TIME_MS) {
	                  float temp_range = max_temp_during_check - min_temp_during_check;

	                  if (temp_range <= STABILITY_BAND_DEG) {
	                      // REGIME PERMANENTE ALCANÇADO! Transiciona
	                      current_state = STATE_COLETA_DADOS_ESTAVEIS;
	                      state_entry_time_ms = HAL_GetTick();

	                      // INICIALIZAÇÃO DOS ACUMULADORES DE DADOS
	                      acquisition_sample_count = 0;
	                      acquisition_temp_ci_avg = 0.0f;
	                      acquisition_temp_ce_avg = 0.0f;
	                      acquisition_temp_amb_avg = 0.0f;
	                      acquisition_temp_water_in_avg = 0.0f;
	                      acquisition_temp_water_out_avg = 0.0f;
	                      acquisition_power_dut_on_avg = 0.0f;
	                  } else {
	                      // NÃO ESTÁ ESTÁVEL - REINICIA A CONTAGEM
	                      reset_stability_check();
	                  }
	              }
	              break;

	          case STATE_COLETA_DADOS_ESTAVEIS:
	              // O controle PI e atuadores devem permanecer LIGADOS (copia a lógica do estado anterior)
	              // ATUALIZADO: Aquecedor interno deve estar DESLIGADO.
	              duty_internal_heater = 0;

	              duty_pump = PWM_PERIOD  * 4 / 10 ;
	              // duty_external_heater já é controlado no Bloco 2 acima.
	              run_pi_controller(); // Continua o controle PI para estabilidade


	              adjust_internal_fan_duty();
	              // Coleta dados para a média (A cada ciclo de controle de 100ms)
	              // ACUMULAÇÃO DAS 5 TEMPERATURAS
	              acquisition_temp_ci_avg += smoothed_temperature_ci;
	              acquisition_temp_ce_avg += smoothed_temperature_ce;
	              acquisition_temp_amb_avg += smoothed_temperature_amb;
	              acquisition_temp_water_in_avg += smoothed_temperature_water_in;
	              acquisition_temp_water_out_avg += smoothed_temperature_water_out;

	              // Sua leitura de potência deve ser somada aqui:
	              // acquisition_power_dut_on_avg += current_power_reading;
	              acquisition_sample_count++;

	              // Se o tempo de aquisição (30 minutos) terminar, transiciona
	              if (HAL_GetTick() - state_entry_time_ms >= ACQUISITION_TIME_MS) {
	                  if (acquisition_sample_count > 0) {
	                      // CÁLCULO DAS MÉDIAS FINAIS
//	                      acquisition_temp_ci_avg /= acquisition_sample_count;// comentar essa parte se o python der certo
//	                      acquisition_temp_ce_avg /= acquisition_sample_count;
//	                      acquisition_temp_amb_avg /= acquisition_sample_count;
//	                      acquisition_temp_water_in_avg /= acquisition_sample_count;
//	                      acquisition_temp_water_out_avg /= acquisition_sample_count;
	                      // acquisition_power_dut_on_avg /= acquisition_sample_count;
	                  }
	                  current_state = STATE_RESFRIAMENTO_FINAL;
	                  state_entry_time_ms = HAL_GetTick();
	                  Set_All_Actuators_Off(); // Desliga tudo para iniciar resfriamento
	              }
	              break;

	          case STATE_RESFRIAMENTO_FINAL:
	              // Resfriamento
	              duty_internal_heater = 0;
	              duty_external_heater = 0;
	              duty_pump = PWM_PERIOD * 4 / 10 ; // Bomba 100%
	              duty_internal_fan = PWM_PERIOD; // V_Int 100%
	              duty_external_fan = PWM_PERIOD; // V_Ext 100%

	              // A transição ocorre quando a temperatura interna atinge a temperatura ambiente
	              if (smoothed_temperature_ci <= (smoothed_temperature_amb + THRESHOLD_HYSTERESIS_DEG)) {
	                  current_state = STATE_FINISHED;
	                  state_entry_time_ms = HAL_GetTick();
	              } else if (HAL_GetTick() - state_entry_time_ms >= ACQUISITION_COOLING_TIMEOUT_MS) {
	                   current_state = STATE_ERROR; // Timeout no resfriamento
	              }
	              break;

	          case STATE_FINISHED:
	              Set_All_Actuators_Off(); // Desliga tudo ao finalizar
	              break;

	          case STATE_ERROR:
	              Set_All_Actuators_Off(); // Garante que todos os atuadores estão desligados
	              if (HAL_GetTick() - last_error_led_toggle_time_ms >= ERROR_LED_BLINK_INTERVAL_MS) {
	                  last_error_led_toggle_time_ms = HAL_GetTick();
	                  HAL_GPIO_TogglePin(LD_STATUS_LED_GPIO_Port, LD_STATUS_LED_Pin); // Pisca o LED
	              }
	              if (!error_message_sent) {
	                  UART_SendString("ERRO: Ocorreu uma falha na maquina de estados. Desligando atuadores.\r\n");
	                  error_message_sent = true;
	              }
	              break;
	      }


	      // 5. APLICA OS DUTY CYCLES
	      __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, duty_pump);
	      __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, duty_internal_heater);
	      __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, duty_internal_fan);
	      __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, duty_external_heater);
	      __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_2, duty_external_fan);

	  } // Fim da lógica de controle periódica

	  // =========================================================================
	  // --- Transferência de Informações para o Computador (Não-bloqueante) ---
	  // =========================================================================
	  if (HAL_GetTick() - last_log_time_ms >= LOG_INTERVAL_MS)
	   {

	       last_log_time_ms = HAL_GetTick();

	       char log_buffer[850]; // Buffer para armazenar o log unificado

	       // Log detalhado de status, agora incluindo as variáveis de média (que serão 0.00 se o teste não tiver terminado)
	       sprintf(log_buffer,
	               "State:%d; TimeInState:%lu; CheckTime:%lu; Range:%.3f; Setpoint:%.2f\n"
	               "ADC_RAWs: Amb:%u; Agua_E:%u; CE:%u; Agua_S:%u; CI:%u\n"
	               "Temps(C): CI:%.2f; CE:%.2f; Amb:%.2f; Agua_E:%.2f; Agua_S:%.2f\n"
	               "Smoothed(C): CI:%.2f; CE:%.2f; Amb:%.2f; Agua_E:%.2f; Agua_S:%.2f\n"
	               "Peripherals(Duty): Pump:%lu; AQ_Int:%lu; AQ_Ext:%lu; V_Int:%lu; V_Ext:%lu\n"
	               "Averages(C/W): Samples:%lu; AvgCI:%.2f; AvgCE:%.2f; AvgAmb:%.2f; AvgAguaE:%.2f; AvgAguaS:%.2f; AvgPower:%.2f\r\n",
	               current_state,
	               HAL_GetTick() - state_entry_time_ms,

	               // CheckTime: Uso do operador ternário para garantir 0 se não estiver em estabilização
	               (current_state == STATE_ESTABILIZACAO_TESTE) ? HAL_GetTick() - stability_check_start_time : 0,

	               // Range: Uso do operador ternário para garantir 0.0f se não estiver em estabilização
	               (current_state == STATE_ESTABILIZACAO_TESTE) ? max_temp_during_check - min_temp_during_check : 0.0f,
	               setpoint_internal_temp_deg,

	               // ADC RAWs
	               oversampled_adc_values[0], oversampled_adc_values[1], oversampled_adc_values[2],
	               oversampled_adc_values[3], oversampled_adc_values[4],

	               // Temperaturas
	               temperature_internal_chamber, temperature_external_chamber, temperature_ambient,
	               temperature_water_in, temperature_water_out,

	               // Temperaturas Suavizadas
	               smoothed_temperature_ci, smoothed_temperature_ce, smoothed_temperature_amb,
	               smoothed_temperature_water_in, smoothed_temperature_water_out,

	               // Periféricos / Duties
	               duty_pump,
	               duty_internal_heater,
	               duty_external_heater,
	               duty_internal_fan,
	               duty_external_fan,

	               // Informações de MÉDIA (Sempre logadas)
	               acquisition_sample_count,
	               acquisition_temp_ci_avg,
	               acquisition_temp_ce_avg,
	               acquisition_temp_amb_avg,
	               acquisition_temp_water_in_avg,
	               acquisition_temp_water_out_avg,
	               acquisition_power_dut_on_avg
	              );

	       UART_SendString(log_buffer);
	   }


	  // =========================================================================
	  // --- Verificação Visual: Piscar o LED (Não-bloqueante) ---
	  // =========================================================================
	  // O LED de status é controlado aqui, exceto em STATE_ERROR
	  if (current_state != STATE_ERROR) {
	      if (HAL_GetTick() - last_led_toggle_time_ms >= LED_TOGGLE_INTERVAL_MS)
	      {
	          last_led_toggle_time_ms = HAL_GetTick();
	          // Usa o nome gerado pelo CubeMX para o LED em PB0 (LD_STATUS_LED)
	          HAL_GPIO_TogglePin(LD_STATUS_LED_GPIO_Port, LD_STATUS_LED_Pin);
	      }
	  }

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
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  RCC_OscInitStruct.PLL.PREDIV = RCC_PREDIV_DIV1;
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
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USART3|RCC_PERIPHCLK_ADC12
                              |RCC_PERIPHCLK_TIM2|RCC_PERIPHCLK_TIM34;
  PeriphClkInit.Usart3ClockSelection = RCC_USART3CLKSOURCE_PCLK1;
  PeriphClkInit.Adc12ClockSelection = RCC_ADC12PLLCLK_DIV1;
  PeriphClkInit.Tim2ClockSelection = RCC_TIM2CLK_HCLK;
  PeriphClkInit.Tim34ClockSelection = RCC_TIM34CLK_HCLK;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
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

  ADC_MultiModeTypeDef multimode = {0};
  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV1;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE;
  hadc1.Init.ContinuousConvMode = ENABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 5;
  hadc1.Init.DMAContinuousRequests = ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the ADC multi-mode
  */
  multimode.Mode = ADC_MODE_INDEPENDENT;
  if (HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.SamplingTime = ADC_SAMPLETIME_61CYCLES_5;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_2;
  sConfig.Rank = ADC_REGULAR_RANK_2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_4;
  sConfig.Rank = ADC_REGULAR_RANK_3;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_5;
  sConfig.Rank = ADC_REGULAR_RANK_4;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_6;
  sConfig.Rank = ADC_REGULAR_RANK_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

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

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 71;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 999;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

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

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 71;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 999;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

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
  htim4.Init.Prescaler = 71;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 999;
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
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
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
  huart3.Init.BaudRate = 38400;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  huart3.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart3.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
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

  /* DMA interrupt init */
  /* DMA1_Channel1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 15, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);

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
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LD_STATUS_LED_GPIO_Port, LD_STATUS_LED_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : LD_STATUS_LED_Pin */
  GPIO_InitStruct.Pin = LD_STATUS_LED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LD_STATUS_LED_GPIO_Port, &GPIO_InitStruct);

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
