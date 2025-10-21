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

TIM_HandleTypeDef htim2;

UART_HandleTypeDef huart3;

/* USER CODE BEGIN PV */
uint16_t actnum = 0;
//Buffer de lectura de ADC y conversión a voltaje, almacena 100 muestras
volatile uint16_t valor_x[100], valor_y[100], valor_z[100];
//guarda valores del ADC para cada eje del acelerometro
volatile double valornuevo_x[100], valornuevo_y[100], valornuevo_z[100]; //guarda valores convertidos a voltaje
//Variables para calculo promedio de 100 muestras
float promedioX = 0, promedioY = 0, promedioZ = 0;
uint8_t analog_ind = 0;
uint8_t i = 0, s = 0;
float sumaX = 0 , sumaY = 0, sumaZ = 0;

HAL_StatusTypeDef userError; // TIM2

//Variables para cálculo de ángulos
float  rad_ejex, rad_ejey, rad_ejez;
int a_ejex, a_ejey, a_ejez;
int p=1;
volatile float Vreposo_x = 1.65000, Vreposo_y = 1.65000, Vreposo_z = 1.65000; //valores de calibracion
int modo = 1;  // Modo inicial, define el eje
uint32_t boton_int = 0;
int calibracion2=0;
int matriz=9;
int dis_ejex,dis_ejey , dis_ejez;
uint8_t modo_actual2=0;
uint8_t modo_anterior;

// parpadeo LEDS indicando eje de calibracion
uint32_t tick1 = 0;
uint32_t tick2 = 0;
uint32_t tick3 = 0; // Almacena el último tiempo en el que se cambió el LED
uint32_t interval0 = 100;  // Intervalo de 200 ms para parpadear a 5 Hz


/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_TIM2_Init(void);
/* USER CODE BEGIN PFP */

//funcion de interrupcion, se ejecuta cada vez que se cumple un periodo del TIM2
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim){
    if(htim->Instance == TIM2){
        userError = HAL_ADC_Start_IT(&hadc1); //inicia una conversion ADC usando interrupciones
        if(userError != HAL_OK){ //se detiene el sistema si start no funciona
            Error_Handler();
        }
    }
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)  //se leen, convierten y promedian las medidas de cada eje
{
    if (analog_ind == 0) {
        valor_x[i] = HAL_ADC_GetValue(hadc);
        valornuevo_x[i] = (float)(valor_x[i] * 3.3f) / 65535.0f; // 3.3 V y los 65535=2^16 -1 (16 bits)
        analog_ind++;
    }
    else if (analog_ind == 1) {
        valor_y[i] = HAL_ADC_GetValue(hadc);
        valornuevo_y[i] = (float)(valor_y[i] * 3.3f) / 65535.0f;
        analog_ind++;
    }
    else if (analog_ind == 2) {
        valor_z[i] = HAL_ADC_GetValue(hadc);
        valornuevo_z[i] = (float)(valor_z[i] * 3.3f) / 65535.0f;

        i++;
        if (i >= 100) i = 0; //completados las 100 muestras se reincia el buffer

        analog_ind = 0; //reinicia el indice del eje para que el siguiente ciclo vuelva a x

//promedio de 100 muestras
        sumaX = 0.0f;
        sumaY = 0.0f;
        sumaZ = 0.0f;

        for (s = 0; s < 100; s++) {
            sumaX += valornuevo_x[s];
            sumaY += valornuevo_y[s];
            sumaZ += valornuevo_z[s];
        }
//calculo de promedio en cada eje en simultaneo
        promedioX = sumaX / 100.0f;
        promedioY = sumaY / 100.0f;
        promedioZ = sumaZ / 100.0f;
    }
}
//mostrar numeros en display de 7 segmentos
void mostrarValor(int16_t valor)
{
    static uint32_t ultima_actualizacion = 0;
    const uint32_t intervalo = 5; // milisegundos

    if (HAL_GetTick() - ultima_actualizacion < intervalo)
        return;

    ultima_actualizacion = HAL_GetTick();

    const uint8_t segmentos[10] = {
        0b11000000,  // 0
        0b11111001,  // 1
        0b10100100,  // 2
        0b10110000,  // 3
        0b10011001,  // 4
        0b10010010,  // 5
        0b10000010,  // 6
        0b11111000,  // 7
        0b10000000,  // 8
        0b10010000   // 9
    };

    const uint8_t guion = 0b10111111;  //signo negativo
    const uint8_t apagado = 0xFF;  //apaga los segmentos, no tiene valor

    if (valor > 90) valor = 90;   //limitaciones
    if (valor < -90) valor = -90;

    uint8_t esNegativo = (valor < 0) ? 1 : 0;  //detecta numero negativo
    if (esNegativo) valor = -valor;

    uint8_t unidades = valor % 10;
    uint8_t decenas = (valor / 10) % 10;

    HAL_GPIO_WritePin(D1_GPIO_Port, D1_Pin, 1);
    HAL_GPIO_WritePin(D2_GPIO_Port, D2_Pin, 1);
    HAL_GPIO_WritePin(D3_GPIO_Port, D3_Pin, 1);

    static uint8_t actnum = 0;  //multiplexado
    uint8_t seg = apagado;

    switch (actnum)
    {
        case 0:
            seg = esNegativo ? guion : apagado;
            break;
        case 1:
            seg = segmentos[decenas];
            break;
        case 2:
            seg = segmentos[unidades];
            break;
    }

    HAL_GPIO_WritePin(pin_a_GPIO_Port, pin_a_Pin, (seg >> 0) & 0x01);
    HAL_GPIO_WritePin(pin_b_GPIO_Port, pin_b_Pin, (seg >> 1) & 0x01);
    HAL_GPIO_WritePin(pin_c_GPIO_Port, pin_c_Pin, (seg >> 2) & 0x01);
    HAL_GPIO_WritePin(pin_d_GPIO_Port, pin_d_Pin, (seg >> 3) & 0x01);
    HAL_GPIO_WritePin(pin_e_GPIO_Port, pin_e_Pin, (seg >> 4) & 0x01);
    HAL_GPIO_WritePin(pin_f_GPIO_Port, pin_f_Pin, (seg >> 5) & 0x01);
    HAL_GPIO_WritePin(pin_g_GPIO_Port, pin_g_Pin, (seg >> 6) & 0x01);

    switch (actnum)
    {
        case 0: HAL_GPIO_WritePin(D1_GPIO_Port, D1_Pin, 0); break;
        case 1: HAL_GPIO_WritePin(D2_GPIO_Port, D2_Pin, 0); break;
        case 2: HAL_GPIO_WritePin(D3_GPIO_Port, D3_Pin, 0); break;
    }

    actnum = (actnum + 1) % 3;
}


void mostrarguion(int16_t valor)
{
    const uint8_t guion = 0b10111111;  // Guion en el display

    // Enciende todos los displays
    HAL_GPIO_WritePin(D1_GPIO_Port, D1_Pin, 1);
    HAL_GPIO_WritePin(D2_GPIO_Port, D2_Pin, 1);
    HAL_GPIO_WritePin(D3_GPIO_Port, D3_Pin, 1);

    // Establece el guion en todos los displays
    uint8_t seg = guion;

    // Enciende los pines correspondientes para cada segmento
    HAL_GPIO_WritePin(pin_a_GPIO_Port, pin_a_Pin, (seg >> 0) & 0x01);
    HAL_GPIO_WritePin(pin_b_GPIO_Port, pin_b_Pin, (seg >> 1) & 0x01);
    HAL_GPIO_WritePin(pin_c_GPIO_Port, pin_c_Pin, (seg >> 2) & 0x01);
    HAL_GPIO_WritePin(pin_d_GPIO_Port, pin_d_Pin, (seg >> 3) & 0x01);
    HAL_GPIO_WritePin(pin_e_GPIO_Port, pin_e_Pin, (seg >> 4) & 0x01);
    HAL_GPIO_WritePin(pin_f_GPIO_Port, pin_f_Pin, (seg >> 5) & 0x01);
    HAL_GPIO_WritePin(pin_g_GPIO_Port, pin_g_Pin, (seg >> 6) & 0x01);

    // Deja encendido el display correspondiente (mientras se cambia)
    switch (actnum) {
        case 0:
            HAL_GPIO_WritePin(D1_GPIO_Port, D1_Pin, 0);
            break;
        case 1:
            HAL_GPIO_WritePin(D2_GPIO_Port, D2_Pin, 0);
            break;
        case 2:
            HAL_GPIO_WritePin(D3_GPIO_Port, D3_Pin, 0);
            break;
    }

    // Cambia al siguiente display (si corresponde)
    actnum = (actnum + 1) % 3;
}



//cambiamos entre los ejes de visualizacion
void actualizarModoYMostrar(int a_ejex, int a_ejey, int a_ejez) { //boton para cambiar entre los ejes de visualización
    static uint8_t estadoAnterior = 0xFF;
    static uint32_t tiempoUltimoCambio = 0;

    uint32_t tiempoActual = HAL_GetTick();
    uint8_t estadoActual = HAL_GPIO_ReadPin(pin_modo_GPIO_Port, pin_modo_Pin);

    if (estadoAnterior == 0xFF) {
        estadoAnterior = estadoActual;
        return;  // evitar lectura inválida la primera vez
    }

    // Detectar flanco de subida con antirebote
    if (estadoActual == GPIO_PIN_SET &&
        estadoAnterior == GPIO_PIN_RESET &&
        (tiempoActual - tiempoUltimoCambio) >= 200) {

        modo++;
        if (modo > 3) modo = 1; //actualizamos modos

        tiempoUltimoCambio = tiempoActual;  // actualizar tiempo del último cambio válido
    }

    estadoAnterior = estadoActual;

    // Apagar todos los LEDs
    HAL_GPIO_WritePin(LED_GREEN_GPIO_Port, LED_GREEN_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED_YELLOW_GPIO_Port, LED_YELLOW_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED_RED_GPIO_Port, LED_RED_Pin, GPIO_PIN_RESET);

    // Encender LED correspondiente y mostrar valor
    switch (modo) {
        case 1:
            mostrarValor(a_ejex);
            HAL_GPIO_WritePin(LED_GREEN_GPIO_Port, LED_GREEN_Pin, GPIO_PIN_SET);
            break;
        case 2:
            mostrarValor(a_ejey);
            HAL_GPIO_WritePin(LED_YELLOW_GPIO_Port, LED_YELLOW_Pin, GPIO_PIN_SET);
            break;
        case 3:
            mostrarValor(a_ejez);
            HAL_GPIO_WritePin(LED_RED_GPIO_Port, LED_RED_Pin, GPIO_PIN_SET);
            break;
    }
}
// calibracion
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == pin_int_Pin)
    {
        if (HAL_GetTick() - boton_int > 200)  //antirebote, permite avanzar entre las fases de calibracion
        {
        	boton_int = HAL_GetTick();

            HAL_GPIO_WritePin(LED_GREEN_GPIO_Port, LED_GREEN_Pin, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(LED_YELLOW_GPIO_Port, LED_YELLOW_Pin, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(LED_RED_GPIO_Port, LED_RED_Pin, GPIO_PIN_RESET);
            // apagamos los leds para empezar una nueva fase

            switch (calibracion2) //determina que eje esta siendo calibrado
            {
                case 0:

                    modo_actual2 = 1;
                    calibracion2 = 1;
                    break;
                case 1:

                    Vreposo_x = promedioX;
                    modo_actual2 = 1;
                    calibracion2 = 2;
                    break;
                case 2:

                    Vreposo_y = promedioY;
                    modo_actual2 = 1;
                    calibracion2 = 3;
                    break;
                case 3:

                    Vreposo_z = promedioZ;
                    modo_actual2 = 0;
                    calibracion2 = 0;
                    break;
            }
        }
    }
}





float limitar(float valor) {
    if (valor > 1.0f) return 1.0f;  //valor de entrada, es necesraio que este dentro del rango
    if (valor < -1.0f) return -1.0f;
    return valor;
}

void MatrizLeds(int matriz)  //controla que solo se encienda 1 led
{
	switch(matriz){

case 0:           // LED superior izq
		HAL_GPIO_WritePin(matriz_a_GPIO_Port, matriz_a_Pin, 1);
		HAL_GPIO_WritePin(matriz_b_GPIO_Port, matriz_b_Pin, 0);
		HAL_GPIO_WritePin(matriz_c_GPIO_Port, matriz_c_Pin, 0);
		HAL_GPIO_WritePin(matriz_1_GPIO_Port, matriz_1_Pin, 1);
		HAL_GPIO_WritePin(matriz_2_GPIO_Port, matriz_2_Pin, 1);
		HAL_GPIO_WritePin(matriz_3_GPIO_Port, matriz_3_Pin, 0);
		break;
case 1:           // LED superior central
		HAL_GPIO_WritePin(matriz_a_GPIO_Port, matriz_a_Pin, 0);
		HAL_GPIO_WritePin(matriz_b_GPIO_Port, matriz_b_Pin, 1);
		HAL_GPIO_WritePin(matriz_c_GPIO_Port, matriz_c_Pin, 0);
		HAL_GPIO_WritePin(matriz_1_GPIO_Port, matriz_1_Pin, 1);
		HAL_GPIO_WritePin(matriz_2_GPIO_Port, matriz_2_Pin, 1);
		HAL_GPIO_WritePin(matriz_3_GPIO_Port, matriz_3_Pin, 0);
		break;
case 2:           // LED superior der
		HAL_GPIO_WritePin(matriz_a_GPIO_Port, matriz_a_Pin, 0);
		HAL_GPIO_WritePin(matriz_b_GPIO_Port, matriz_b_Pin, 0);
		HAL_GPIO_WritePin(matriz_c_GPIO_Port, matriz_c_Pin, 1);
		HAL_GPIO_WritePin(matriz_1_GPIO_Port, matriz_1_Pin, 1);
		HAL_GPIO_WritePin(matriz_2_GPIO_Port, matriz_2_Pin, 1);
		HAL_GPIO_WritePin(matriz_3_GPIO_Port, matriz_3_Pin, 0);
		break;
case 3:           // LED central izq
		HAL_GPIO_WritePin(matriz_a_GPIO_Port, matriz_a_Pin, 1);
		HAL_GPIO_WritePin(matriz_b_GPIO_Port, matriz_b_Pin, 0);
		HAL_GPIO_WritePin(matriz_c_GPIO_Port, matriz_c_Pin, 0);
		HAL_GPIO_WritePin(matriz_1_GPIO_Port, matriz_1_Pin, 1);
		HAL_GPIO_WritePin(matriz_2_GPIO_Port, matriz_2_Pin, 0);
		HAL_GPIO_WritePin(matriz_3_GPIO_Port, matriz_3_Pin, 1);
		break;
case 4:           // LED central
		HAL_GPIO_WritePin(matriz_a_GPIO_Port, matriz_a_Pin, 0);
		HAL_GPIO_WritePin(matriz_b_GPIO_Port, matriz_b_Pin, 1);
		HAL_GPIO_WritePin(matriz_c_GPIO_Port, matriz_c_Pin, 0);
		HAL_GPIO_WritePin(matriz_1_GPIO_Port, matriz_1_Pin, 1);
		HAL_GPIO_WritePin(matriz_2_GPIO_Port, matriz_2_Pin, 0);
		HAL_GPIO_WritePin(matriz_3_GPIO_Port, matriz_3_Pin, 1);
		break;
case 5:           // LED central der
		HAL_GPIO_WritePin(matriz_a_GPIO_Port, matriz_a_Pin, 0);
		HAL_GPIO_WritePin(matriz_b_GPIO_Port, matriz_b_Pin, 0);
		HAL_GPIO_WritePin(matriz_c_GPIO_Port, matriz_c_Pin, 1);
		HAL_GPIO_WritePin(matriz_1_GPIO_Port, matriz_1_Pin, 1);
		HAL_GPIO_WritePin(matriz_2_GPIO_Port, matriz_2_Pin, 0);
		HAL_GPIO_WritePin(matriz_3_GPIO_Port, matriz_3_Pin, 1);
		break;
case 6:           // LED inferior izq
		HAL_GPIO_WritePin(matriz_a_GPIO_Port, matriz_a_Pin, 1);
		HAL_GPIO_WritePin(matriz_b_GPIO_Port, matriz_b_Pin, 0);
		HAL_GPIO_WritePin(matriz_c_GPIO_Port, matriz_c_Pin, 0);
		HAL_GPIO_WritePin(matriz_1_GPIO_Port, matriz_1_Pin, 0);
		HAL_GPIO_WritePin(matriz_2_GPIO_Port, matriz_2_Pin, 1);
		HAL_GPIO_WritePin(matriz_3_GPIO_Port, matriz_3_Pin, 1);
		break;
case 7:           // LED inferior central
		HAL_GPIO_WritePin(matriz_a_GPIO_Port, matriz_a_Pin, 0);
		HAL_GPIO_WritePin(matriz_b_GPIO_Port, matriz_b_Pin, 1);
		HAL_GPIO_WritePin(matriz_c_GPIO_Port, matriz_c_Pin, 0);
		HAL_GPIO_WritePin(matriz_1_GPIO_Port, matriz_1_Pin, 0);
		HAL_GPIO_WritePin(matriz_2_GPIO_Port, matriz_2_Pin, 1);
		HAL_GPIO_WritePin(matriz_3_GPIO_Port, matriz_3_Pin, 1);
		break;
case 8:           // LED inferior central
		HAL_GPIO_WritePin(matriz_a_GPIO_Port, matriz_a_Pin, 0);
		HAL_GPIO_WritePin(matriz_b_GPIO_Port, matriz_b_Pin, 0);
		HAL_GPIO_WritePin(matriz_c_GPIO_Port, matriz_c_Pin, 1);
		HAL_GPIO_WritePin(matriz_1_GPIO_Port, matriz_1_Pin, 0);
		HAL_GPIO_WritePin(matriz_2_GPIO_Port, matriz_2_Pin, 1);
		HAL_GPIO_WritePin(matriz_3_GPIO_Port, matriz_3_Pin, 1);
		break;
case 9:           // LED inferior central
		HAL_GPIO_WritePin(matriz_a_GPIO_Port, matriz_a_Pin, 1);
		HAL_GPIO_WritePin(matriz_b_GPIO_Port, matriz_b_Pin, 1);
		HAL_GPIO_WritePin(matriz_c_GPIO_Port, matriz_c_Pin, 1);
		HAL_GPIO_WritePin(matriz_1_GPIO_Port, matriz_1_Pin, 1);
		HAL_GPIO_WritePin(matriz_2_GPIO_Port, matriz_2_Pin, 1);
		HAL_GPIO_WritePin(matriz_3_GPIO_Port, matriz_3_Pin, 1);
		break;
	}
}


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

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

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
  MX_ADC1_Init();
  MX_USART3_UART_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */
  HAL_TIM_Base_Start_IT(&htim2);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */


	  switch(modo_actual2) {
	              case 0:
	            	  	  // método con los voltajes obtenidos del debug
	            	  	//  float voltaje_min_x = 1.35f;
	            	  //	  float voltaje_max = 2.00f;   // +90°
	            	  	//  float voltaje_cerox = Vreposo_x;  //  0°
	            	  	//  a_ejex = ((promedioX - voltaje_cerox) * 180.0f) / (voltaje_max - voltaje_min_x);
	            	  //	  a_ejex = (int)(a_ejex);

	            	  	  // Eje y

	            	//	 float voltaje_cero_y = (Vreposo_y+voltaje_max)*0.5;  //  0°
	            	 //	  a_ejey = ((promedioY - voltaje_cero_y) * 90.0f) / (voltaje_max - voltaje_cero_y);
	            	//	  a_ejey = (int)(a_ejey);

	            	  	 // Eje z
	            	  //	  float voltaje_min_z = 1.35f;
	            	 // 	  float voltaje_ceroz = Vreposo_z;  //  0°
	            	 // 	  a_ejez = ((promedioZ - voltaje_ceroz) * 180.0f) / (voltaje_max - voltaje_min_z);
	            	 //	  a_ejez = (int)(a_ejez);

	            	  	  // funciones trigonometricas
	            	  	// rad_ejex = asin((promedioX- Vreposo_x)/0.33);
	            	 	//  rad_ejey = asin((promedioY - Vreposo_y)/0.33);
	            	 	//  rad_ejez = asin((promedioZ- Vreposo_z)/0.33);

	            	 	 // a_ejex = (int) 1.5*((rad_ejex*180)/3.1415);
	            	 	//  a_ejey = (int) 1.5*((rad_ejey*180)/3.1415);
	            	 	  //a_ejez = (int) 1.5*((rad_ejez*180)/3.1415);


	            	  	  // para evitar problemas con arcseno usamos la función limitar
	            	  // esta limita los valores entre -1 a 1 y así no mandar a 0 justo antes del 90° o .90°

	            	 	 float valorX = limitar((promedioX - Vreposo_x) / 0.33);
	            	 	 float valorY = limitar((promedioY - Vreposo_y) / 0.33);
	            	 	 float valorZ = limitar((promedioZ - Vreposo_z) / 0.33);
	            	 	// ya que usamos float se usa asinf y no asin
	            	 	 // usamos arcseno
	            	 	 float rad_ejex = asinf(valorX);
	            	 	 float rad_ejey = asinf(valorY);
	            	 	 float rad_ejez = asinf(valorZ);
	            	 	 // usar un offset???
	            	 	 // pasamos de radianes a grados (°)
	            	 	 a_ejex = (int)(1.2* rad_ejex *180/3.14); // revisar este eje
	            	 	 a_ejey = (int)(1.2* rad_ejey *180/3.14);
	            	 	 a_ejez = (int)(1.2* rad_ejez *180/3.14);

	            	 	actualizarModoYMostrar(a_ejex , a_ejey , a_ejez ); // display



	            	 	// condicionales para la matriz (listo)
	            	  	if (a_ejex > -45 && a_ejex < 45 && a_ejez > -45 && a_ejez < 45){
	            	  		matriz=4;

	            	  		MatrizLeds(matriz);
	            	  	}
	            	  	  if(a_ejex<-45 && a_ejez > -45 && a_ejez <= 46 ){
	            	  		  matriz=1;
	            	  		  MatrizLeds(matriz);
	            	  	  	  }
	            	  	if(a_ejex>45 && a_ejez > -45 && a_ejez <= 46 ){
	            	  			matriz=7;
	            	  			MatrizLeds(matriz);
	            	  		}
	            	  	 if(a_ejez<-45 && a_ejex > -45 && a_ejex <= 46){matriz=3;
	            	  			MatrizLeds(matriz);
	            	  		            	  	  }
	            	  	if(a_ejez>45 && a_ejex > -45 && a_ejex <= 46){matriz=5;

	            	  			MatrizLeds(matriz);
	            	  		            }
	            	  	if(a_ejex < -45 &&  a_ejez < -45 ){ // inclinado adelante izq
	            	  		matriz=0; // superior izq (revisar)
	            	  		MatrizLeds(matriz);
	            	  		            }
	            	 	if(a_ejex < -45 &&  a_ejez > 45  ){ // inclinado adelante der
	            	 		matriz=2; // superior der (revisar)
	            			MatrizLeds(matriz); }

	            	  	if(a_ejex > 45 &&  a_ejez < -45   ){
	            	  		matriz=6; // inferior izq
	            	  		MatrizLeds(matriz); }

	            	  	if( a_ejex > 45 &&  a_ejez > 45  ){
	            	  		matriz=8; // inferior der
	            	  		MatrizLeds(matriz); }


	                  break;

	              case 1:
	            	  HAL_GPIO_WritePin(matriz_a_GPIO_Port, matriz_a_Pin, 0);
	            	  HAL_GPIO_WritePin(matriz_b_GPIO_Port, matriz_b_Pin, 0);
	            	  HAL_GPIO_WritePin(matriz_c_GPIO_Port, matriz_c_Pin, 0);
	            	  HAL_GPIO_WritePin(matriz_1_GPIO_Port, matriz_1_Pin, 0);
	            	  HAL_GPIO_WritePin(matriz_2_GPIO_Port, matriz_2_Pin, 0);
	            	  HAL_GPIO_WritePin(matriz_3_GPIO_Port, matriz_3_Pin, 0);

	                  switch(calibracion2){
	                  case 1: // eje x
	                	  uint32_t ac_tick1 = HAL_GetTick();  // Obtiene el tiempo actual


	                	          if ((ac_tick1 - tick1) >= interval0)
	                	          {
	                	        	 	mostrarguion(0);
	                	        	    HAL_GPIO_WritePin(LED_YELLOW_GPIO_Port, LED_YELLOW_Pin, GPIO_PIN_RESET);
	                	        	    HAL_GPIO_WritePin(LED_RED_GPIO_Port, LED_RED_Pin, GPIO_PIN_RESET);
	                	              HAL_GPIO_TogglePin(LED_GREEN_GPIO_Port, LED_GREEN_Pin);

	                	              tick1 = ac_tick1;
	                	          }
	                	  break;
	                  case 2: // eje y
	                	  uint32_t ac_tick2 = HAL_GetTick();

	                        if ((ac_tick2 - tick2) >= interval0)
	                	  	           {
	                        			mostrarguion(0);
	                        			HAL_GPIO_WritePin(LED_GREEN_GPIO_Port, LED_GREEN_Pin, GPIO_PIN_RESET);
	                        		    HAL_GPIO_WritePin(LED_RED_GPIO_Port, LED_RED_Pin, GPIO_PIN_RESET);
	                	  	            HAL_GPIO_TogglePin(LED_YELLOW_GPIO_Port, LED_YELLOW_Pin);
	                	  	              tick2 = ac_tick2;
	                	  	                 }

	                	 break;

	                  case 3: // eje z
	                	  uint32_t ac_tick3 = HAL_GetTick();

	                	 if ((ac_tick3 - tick3) >= interval0)
	                {		mostrarguion(0);
	                		HAL_GPIO_WritePin(LED_GREEN_GPIO_Port, LED_GREEN_Pin, GPIO_PIN_RESET);
	                		HAL_GPIO_WritePin(LED_YELLOW_GPIO_Port, LED_YELLOW_Pin, GPIO_PIN_RESET);
	                		HAL_GPIO_TogglePin(LED_RED_GPIO_Port, LED_RED_Pin);
	                		tick3 = ac_tick3;
	                		                	  	                 }
	                	  break;

	                  }
	                  break;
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

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = 64;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 12;
  RCC_OscInitStruct.PLL.PLLP = 1;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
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
  hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV10;
  hadc1.Init.Resolution = ADC_RESOLUTION_16B;
  hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 3;
  hadc1.Init.DiscontinuousConvMode = ENABLE;
  hadc1.Init.NbrOfDiscConversion = 3;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ConversionDataManagement = ADC_CONVERSIONDATA_DR;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.LeftBitShift = ADC_LEFTBITSHIFT_NONE;
  hadc1.Init.OversamplingMode = DISABLE;
  hadc1.Init.Oversampling.Ratio = 1;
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
  sConfig.Channel = ADC_CHANNEL_3;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_810CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  sConfig.OffsetSignedSaturation = DISABLE;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_15;
  sConfig.Rank = ADC_REGULAR_RANK_2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_16;
  sConfig.Rank = ADC_REGULAR_RANK_3;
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

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 192-1;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 10000-1;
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
  huart3.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart3.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart3.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart3, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart3, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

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
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOF, pin_d_Pin|pin_f_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, pin_b_Pin|pin_e_Pin|pin_a_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, LED_GREEN_Pin|matriz_b_Pin|matriz_c_Pin|LED_RED_Pin
                          |D2_Pin|D3_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOE, matriz_1_Pin|matriz_2_Pin|matriz_3_Pin|matriz_a_Pin
                          |LED_YELLOW_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(pin_g_GPIO_Port, pin_g_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOG, pin_c_Pin|D1_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : pin_d_Pin pin_f_Pin */
  GPIO_InitStruct.Pin = pin_d_Pin|pin_f_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);

  /*Configure GPIO pin : pin_modo_Pin */
  GPIO_InitStruct.Pin = pin_modo_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(pin_modo_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : pin_int_Pin */
  GPIO_InitStruct.Pin = pin_int_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(pin_int_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : pin_b_Pin pin_e_Pin pin_a_Pin */
  GPIO_InitStruct.Pin = pin_b_Pin|pin_e_Pin|pin_a_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : LED_GREEN_Pin matriz_b_Pin matriz_c_Pin LED_RED_Pin
                           D2_Pin D3_Pin */
  GPIO_InitStruct.Pin = LED_GREEN_Pin|matriz_b_Pin|matriz_c_Pin|LED_RED_Pin
                          |D2_Pin|D3_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : matriz_1_Pin matriz_2_Pin matriz_3_Pin matriz_a_Pin
                           LED_YELLOW_Pin */
  GPIO_InitStruct.Pin = matriz_1_Pin|matriz_2_Pin|matriz_3_Pin|matriz_a_Pin
                          |LED_YELLOW_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pin : pin_g_Pin */
  GPIO_InitStruct.Pin = pin_g_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(pin_g_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : pin_c_Pin D1_Pin */
  GPIO_InitStruct.Pin = pin_c_Pin|D1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOG, &GPIO_InitStruct);

  /*AnalogSwitch Config */
  HAL_SYSCFG_AnalogSwitchConfig(SYSCFG_SWITCH_PC2, SYSCFG_SWITCH_PC2_CLOSE);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(pin_int_EXTI_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(pin_int_EXTI_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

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
