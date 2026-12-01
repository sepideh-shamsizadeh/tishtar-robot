/* USER CODE BEGIN Header */
/**
  * @file           : main.c
  * @brief          : Main program body
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
/* USER CODE END Includes */
/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* USER CODE END PTD */
/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* Ultrasonic wiring: PA10=TRIG, PB10=ECHO.
   Local definitions avoid depending on regenerated main.h labels. */
#ifndef US_TRIG_Pin
#define US_TRIG_Pin GPIO_PIN_10
#define US_TRIG_GPIO_Port GPIOA
#endif
#ifndef US_ECHO_Pin
#define US_ECHO_Pin GPIO_PIN_10
#define US_ECHO_GPIO_Port GPIOB
#endif
/* Wheel diameter measured on TISHTAR: approximately 70 mm. */
#define WHEEL_DIAMETER_MM 70.0f
#define PI_F 3.14159265358979323846f
#define TISHTAR_BENCH_MODE 1 /* DANGER: wheels-raised testing ONLY; set to 0 for normal firmware */
#define PWM_MAX 999
#define PWM_START 520  /* CALIBRATE: PWM needed for wheels to begin moving */
#define PWM_PER_MM_S 2.0f /* CALIBRATE: approximate feed-forward gain */
#define CONTROL_MS 20U
#define ULTRASONIC_MS 100U
#define REPORT_MS 200U
#define COMMAND_TIMEOUT_MS 500U
#define OBSTACLE_STOP_MM 350
#define ULTRASONIC_STALE_MS 500U
#define MAX_LINEAR_MM_S 150.0f
#define MAX_ANGULAR_MRAD_S 1000.0f
#define MAX_ACCEL_MM_S2 250.0f
#define LEFT_INVERT 0
#define RIGHT_INVERT 0
/* Swap a sign here if a forward-moving wheel counts backwards. */
#define ENC_FL_SIGN 1
#define ENC_RL_SIGN 1
#define ENC_FR_SIGN 1
#define ENC_RR_SIGN 1
/* USER CODE END PD */
/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* USER CODE END PM */
/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;
TIM_HandleTypeDef htim8;
UART_HandleTypeDef huart2;
/* USER CODE BEGIN PV */
/* Four encoder counters, extended in software. */
static int32_t enc_FL=0,enc_RL=0,enc_FR=0,enc_RR=0;
static uint32_t prev_FL=0;
static uint16_t prev_RL=0,prev_FR=0,prev_RR=0;
static uint8_t rx_byte;
static char rx_build[80],rx_command[80];
static uint8_t rx_index=0;
static volatile uint8_t line_ready=0;
static int16_t applied_left_pwm=0,applied_right_pwm=0;
static float counts_per_rev=0.0f,track_mm=0.0f; /* zero: uncalibrated */
static float requested_v=0.0f,requested_w=0.0f,accel_limit=150.0f;
static float smoothed_left=0.0f,smoothed_right=0.0f;
static float raw_applied_l=0.0f,raw_applied_r=0.0f;
static float commanded_l=0.0f,commanded_r=0.0f;
static float left_integrator=0.0f,right_integrator=0.0f;
static float yaw_rad=0.0f;
static float heading_target=0.0f;
static uint8_t angle_mode=0,mode_metric=0,stop_latched=0;
static int32_t last_left_count=0,last_right_count=0;
static int32_t ultrasonic_mm=-1;
static uint8_t ultrasonic_safe_streak=0;
static uint32_t last_echo_ms=0,last_command_ms=0,last_control_ms=0;
static uint32_t last_ultrasonic_ms=0,last_report_ms=0;
/* USER CODE END PV */
/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);
static void MX_TIM8_Init(void);
/* USER CODE BEGIN PFP */
static void motors(int16_t left,int16_t right);
static void update_encoders(void);
static void reset_encoders(void);
static void process_command(const char *line);
static void control_tick(float dt);
static int32_t measure_ultrasonic_mm(void);
static void make_safe_stop(const char *why);
/* USER CODE END PFP */
/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* Serial transport uses ST-LINK VCP, USART2 at 115200 baud. */
int _write(int file, char *ptr, int len)
{
    (void)file;
    HAL_UART_Transmit(&huart2,(uint8_t*)ptr,(uint16_t)len,100);
    return len;
}
static float clipf(float v,float lo,float hi) { return v<lo?lo:(v>hi?hi:v); }
static int16_t clip_pwm(int v) { return (int16_t)(v>999?999:(v< -999?-999:v)); }
static float ramp(float now,float target,float limit)
{
    return now<target?fminf(now+limit,target):fmaxf(now-limit,target);
}
static void left_motor(int16_t value)
{
    int16_t pwm=clip_pwm(LEFT_INVERT?-value:value);
    HAL_GPIO_WritePin(LEFT_IN1_GPIO_Port,LEFT_IN1_Pin,
                      pwm>0?GPIO_PIN_SET:GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LEFT_IN2_GPIO_Port,LEFT_IN2_Pin,
                      pwm<0?GPIO_PIN_SET:GPIO_PIN_RESET);
    __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,(uint16_t)abs(pwm));
}
static void right_motor(int16_t value)
{
    int16_t pwm=clip_pwm(RIGHT_INVERT?-value:value);
    HAL_GPIO_WritePin(RIGHT_IN1_GPIO_Port,RIGHT_IN1_Pin,
                      pwm>0?GPIO_PIN_SET:GPIO_PIN_RESET);
    HAL_GPIO_WritePin(RIGHT_IN2_GPIO_Port,RIGHT_IN2_Pin,
                      pwm<0?GPIO_PIN_SET:GPIO_PIN_RESET);
    __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_2,(uint16_t)abs(pwm));
}
static void motors(int16_t left,int16_t right)
{
    applied_left_pwm=left;applied_right_pwm=right;
    left_motor(left);right_motor(right);
}
static void update_encoders(void)
{
    uint32_t a=__HAL_TIM_GET_COUNTER(&htim2);
    uint16_t b=(uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
    uint16_t c=(uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
    uint16_t d=(uint16_t)__HAL_TIM_GET_COUNTER(&htim8);
    enc_FL+=(int32_t)(a-prev_FL);
    enc_RL+=(int16_t)(b-prev_RL);
    enc_FR+=(int16_t)(c-prev_FR);
    enc_RR+=(int16_t)(d-prev_RR);
    prev_FL=a;prev_RL=b;prev_FR=c;prev_RR=d;
}
static int32_t left_count(void)
{
    return (ENC_FL_SIGN*enc_FL+ENC_RL_SIGN*enc_RL)/2;
}
static int32_t right_count(void)
{
    return (ENC_FR_SIGN*enc_FR+ENC_RR_SIGN*enc_RR)/2;
}
static void reset_encoders(void)
{
    __HAL_TIM_SET_COUNTER(&htim2,0);
    __HAL_TIM_SET_COUNTER(&htim3,0);
    __HAL_TIM_SET_COUNTER(&htim4,0);
    __HAL_TIM_SET_COUNTER(&htim8,0);
    enc_FL=enc_RL=enc_FR=enc_RR=0;
    prev_FL=0;prev_RL=prev_FR=prev_RR=0;
    last_left_count=last_right_count=0;
    yaw_rad=0.0f;
}
static void make_safe_stop(const char *why)
{
    requested_v=requested_w=0.0f;
    smoothed_left=smoothed_right=0.0f;
    raw_applied_l=raw_applied_r=0.0f;
    commanded_l=commanded_r=0.0f;
    left_integrator=right_integrator=0.0f;
    angle_mode=mode_metric=0;
    motors(0,0);
    if (why) printf("STOP:%s\r\n",why);
}
/* Cortex-M4 DWT counter: independent of encoder and motor timers. */
static void delay_us(uint32_t us)
{
    uint32_t ticks=HAL_RCC_GetHCLKFreq()/1000000U*us;
    uint32_t t=DWT->CYCCNT;
    while ((uint32_t)(DWT->CYCCNT-t)<ticks) {}
}
static int32_t measure_ultrasonic_mm(void)
{
    /* Keep all invalid/no-echo readings fail-safe (-1). The 45 ms
       deadline is diagnostic only: long no-echo pulses are NOT distances. */
    const uint32_t ticks_us = HAL_RCC_GetHCLKFreq() / 1000000U;
    const uint32_t rise_timeout_ticks = 30000U * ticks_us;
    const uint32_t fall_timeout_ticks = 45000U * ticks_us;
    uint32_t start;
    if (ticks_us == 0U) {
        printf("US_ERROR:CLOCK\r\n");
        return -1;
    }
    /* ECHO must be LOW before a new trigger. */
    if (HAL_GPIO_ReadPin(US_ECHO_GPIO_Port, US_ECHO_Pin) == GPIO_PIN_SET) {
        printf("US_ERROR:ECHO_ALREADY_HIGH\r\n");
        return -1;
    }
    HAL_GPIO_WritePin(US_TRIG_GPIO_Port, US_TRIG_Pin, GPIO_PIN_RESET);
    delay_us(5U);
    HAL_GPIO_WritePin(US_TRIG_GPIO_Port, US_TRIG_Pin, GPIO_PIN_SET);
    delay_us(20U);
    HAL_GPIO_WritePin(US_TRIG_GPIO_Port, US_TRIG_Pin, GPIO_PIN_RESET);
    /* Wait for rising edge. */
    start = DWT->CYCCNT;
    while (HAL_GPIO_ReadPin(US_ECHO_GPIO_Port, US_ECHO_Pin) == GPIO_PIN_RESET) {
        if ((uint32_t)(DWT->CYCCNT - start) >= rise_timeout_ticks) {
            printf("US_ERROR:NO_RISING_EDGE\r\n");
            return -1;
        }
    }
    /* Time the entire HIGH pulse. */
    start = DWT->CYCCNT;
    while (HAL_GPIO_ReadPin(US_ECHO_GPIO_Port, US_ECHO_Pin) == GPIO_PIN_SET) {
        if ((uint32_t)(DWT->CYCCNT - start) >= fall_timeout_ticks) {
            printf("US_ERROR:ECHO_HIGH_TIMEOUT_45MS\r\n");
            return -1;
        }
    }
    const uint32_t pulse_us = (uint32_t)(DWT->CYCCNT - start) / ticks_us;
    const int32_t distance_mm = (int32_t)((pulse_us * 10U) / 58U);
    /* A completed no-echo pulse (e.g. ~38 ms) is NOT a distant obstacle.
       Reject outside the provisional sensor range instead of clearing safety. */
    if (pulse_us == 0U || distance_mm <= 0 || distance_mm > 4500) {
        printf("US_ERROR:OUT_OF_RANGE pulse=%lu us,distance=%ld mm\r\n",
               (unsigned long)pulse_us, (long)distance_mm);
        return -1;
    }
    printf("US_DEBUG:pulse=%lu us,distance=%ld mm\r\n",
           (unsigned long)pulse_us, (long)distance_mm);
    return distance_mm;
}
/* ISR receives lines without printf or lengthy processing. */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if(huart->Instance==USART2) {
        if(rx_byte=='\r'||rx_byte=='\n') {
            if(rx_index>0 && !line_ready) {
                rx_build[rx_index]=0;
                memcpy(rx_command,rx_build,rx_index+1);
                line_ready=1;
            }
            rx_index=0;
        } else if(rx_index<sizeof(rx_build)-1) {
            rx_build[rx_index++]=(char)rx_byte;
        } else rx_index=0;
        HAL_UART_Receive_IT(&huart2,&rx_byte,1);
    }
}
static void process_command(const char *line)
{
    int x=0,y=0,z=0;
    if(strcmp(line,"STOP")==0 || strcmp(line,"x")==0 || strcmp(line,"ESTOP")==0) {
        if (strcmp(line,"ESTOP")==0) stop_latched=1;
        make_safe_stop("user");return;
    }
    if(strcmp(line,"CLEAR")==0) {
#if TISHTAR_BENCH_MODE
        /* BENCH ONLY: operator explicitly clears ESTOP with wheels suspended. */
        stop_latched=0;
        printf("OK:CLEAR\r\n");
#else
        if(ultrasonic_safe_streak>=3U && ultrasonic_mm>=OBSTACLE_STOP_MM &&
           HAL_GetTick()-last_echo_ms<ULTRASONIC_STALE_MS) {
            stop_latched=0;printf("OK:CLEAR\r\n");
        } else printf("ERR:ULTRASONIC\r\n");
#endif
        return;
    }
    if(strcmp(line,"STATUS")==0 || strcmp(line,"e")==0) {
        printf("ENC:%ld,%ld,%ld,%ld US:%ld YAW_MRAD:%ld PWM:%d,%d CAL:%d STOP:%d\r\n",
               (long)enc_FL,(long)enc_RL,(long)enc_FR,(long)enc_RR,
               (long)ultrasonic_mm,(long)(yaw_rad*1000),
               applied_left_pwm,applied_right_pwm,
               counts_per_rev>0&&track_mm>0,stop_latched);
        return;
    }
    if(strcmp(line,"RESET")==0 || strcmp(line,"r")==0) {
        if(applied_left_pwm || applied_right_pwm) {printf("ERR:STOP_FIRST\r\n");return;}
        reset_encoders();printf("OK:RESET\r\n");return;
    }
    /* C counts_per_wheel_revolution effective_track_width_mm
       These are measured calibration values, NOT arbitrary guesses. */
    if(sscanf(line,"C %d %d",&x,&y)==2) {
        if(x>=10 && x<=100000 && y>=80 && y<=1000 &&
           applied_left_pwm==0 && applied_right_pwm==0) {
            counts_per_rev=(float)x;track_mm=(float)y;
            last_left_count=left_count();last_right_count=right_count();
            left_integrator=right_integrator=0;
            printf("OK:CAL CPR=%d TRACK=%d\r\n",x,y);
        } else printf("ERR:CAL\r\n");
        return;
    }
    /* M linear_mm_s angular_mrad_s acceleration_mm_s2 */
    if(sscanf(line,"M %d %d %d",&x,&y,&z)==3) {
        if(counts_per_rev<=0||track_mm<=0){printf("ERR:CAL_REQUIRED\r\n");return;}
        if(stop_latched){printf("ERR:ESTOP\r\n");return;}
        if(!mode_metric) {raw_applied_l=raw_applied_r=0;motors(0,0);}
        requested_v=clipf((float)x,-MAX_LINEAR_MM_S,MAX_LINEAR_MM_S);
        requested_w=clipf((float)y,-MAX_ANGULAR_MRAD_S,MAX_ANGULAR_MRAD_S)*0.001f;
        accel_limit=clipf((float)z,25.0f,MAX_ACCEL_MM_S2);
        angle_mode=0;mode_metric=1;last_command_ms=HAL_GetTick();return;
    }
    /* T signed_angle_degrees -- uses encoder-estimated heading only. */
    if(sscanf(line,"T %d",&x)==1) {
        if(counts_per_rev<=0||track_mm<=0){printf("ERR:CAL_REQUIRED\r\n");return;}
        if(stop_latched){printf("ERR:ESTOP\r\n");return;}
        if(abs(x)>180){printf("ERR:ANGLE\r\n");return;}
        heading_target=yaw_rad+(float)x*PI_F/180.0f;
        requested_v=0;requested_w=0;angle_mode=1;mode_metric=1;
        last_command_ms=HAL_GetTick();printf("OK:TURN\r\n");return;
    }
    /* KEEP must be sent periodically during a long T command. */
    if(strcmp(line,"KEEP")==0) {
        if(mode_metric && !stop_latched)last_command_ms=HAL_GetTick();
        return;
    }
    /* Legacy V raw PWM is retained for testing only, with obstacle gating. */
    if(sscanf(line,"V %d %d",&x,&y)==2) {
        if(stop_latched){printf("ERR:ESTOP\r\n");return;}
        if(mode_metric) {commanded_l=commanded_r=0;motors(0,0);}
        mode_metric=0;angle_mode=0;
        requested_v=0;requested_w=0;
        /* raw PWM target is ramped by control_tick */
        smoothed_left=(float)clip_pwm(x);
        smoothed_right=(float)clip_pwm(y);
        last_command_ms=HAL_GetTick();return;
    }
    printf("ERR:COMMAND\r\n");
}
static void control_tick(float dt)
{
    update_encoders();
    int32_t lc=left_count(),rc=right_count();
    int32_t dl=lc-last_left_count,dr=rc-last_right_count;
    last_left_count=lc;last_right_count=rc;
    float circumference=PI_F*WHEEL_DIAMETER_MM;
    float lmm=0,rmm=0;
    if(counts_per_rev>0) {
        lmm=(float)dl*circumference/counts_per_rev;
        rmm=(float)dr*circumference/counts_per_rev;
        if(track_mm>0)yaw_rad+=(rmm-lmm)/track_mm;
    }
    uint32_t now=HAL_GetTick();
    if((applied_left_pwm || applied_right_pwm ||
        smoothed_left != 0.0f || smoothed_right != 0.0f ||
        mode_metric || angle_mode) &&
       now-last_command_ms>COMMAND_TIMEOUT_MS) {
        make_safe_stop("WATCHDOG");return;
    }
#if !TISHTAR_BENCH_MODE
    /* This forward sensor cannot ensure safety for reversing or side turns. */
    if(ultrasonic_mm<0 || now-last_echo_ms>ULTRASONIC_STALE_MS) {
        if(applied_left_pwm||applied_right_pwm||mode_metric) {
            stop_latched=1;make_safe_stop("NO_ECHO");
        }
        return;
    }
    if(ultrasonic_mm<OBSTACLE_STOP_MM &&
       (requested_v>0 ||
       (!mode_metric && smoothed_left>0 && smoothed_right>0) ||
       (applied_left_pwm>0 && applied_right_pwm>0))) {
        stop_latched=1;make_safe_stop("OBSTACLE");return;
    }
#endif
    if(stop_latched){motors(0,0);return;}
    if(!mode_metric){
        raw_applied_l=ramp(raw_applied_l,smoothed_left,30.0f);
        raw_applied_r=ramp(raw_applied_r,smoothed_right,30.0f);
        motors(clip_pwm((int)raw_applied_l),clip_pwm((int)raw_applied_r));
        return;
    }
    float v=requested_v,w=requested_w;
    if(angle_mode){
        float error=heading_target-yaw_rad;
        if(fabsf(error)<0.04f){make_safe_stop("TURN_DONE");return;}
        w=clipf(1.7f*error,-0.55f,0.55f);
        if(fabsf(w)<0.16f)w=(w>0?0.16f:-0.16f);
        v=0;
    }
    float target_l=v-w*track_mm*0.5f;
    float target_r=v+w*track_mm*0.5f;
    float step=accel_limit*dt;
    commanded_l=ramp(commanded_l,target_l,step);
    commanded_r=ramp(commanded_r,target_r,step);
    /* Basic encoder feedback; gains and motor deadband require bench tuning. */
    float measured_l=lmm/dt,measured_r=rmm/dt;
    float e_l=commanded_l-measured_l,e_r=commanded_r-measured_r;
    left_integrator=clipf(left_integrator+e_l*dt,-30.0f,30.0f);
    right_integrator=clipf(right_integrator+e_r*dt,-30.0f,30.0f);
    float pl=commanded_l==0?0:(commanded_l>0?PWM_START:-PWM_START)
             +PWM_PER_MM_S*commanded_l+1.0f*e_l+0.3f*left_integrator;
    float pr=commanded_r==0?0:(commanded_r>0?PWM_START:-PWM_START)
             +PWM_PER_MM_S*commanded_r+1.0f*e_r+0.3f*right_integrator;
    motors(clip_pwm((int)pl),clip_pwm((int)pr));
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
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM8_Init();
  /* USER CODE BEGIN 2 */
/* Enable DWT microsecond timing for ultrasonic trigger and echo. */
CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
DWT->CYCCNT=0;
DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
/* Start motor PWM and all four wheel encoder timers. */
if(HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_1)!=HAL_OK) Error_Handler();
if(HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_2)!=HAL_OK) Error_Handler();
if(HAL_TIM_Encoder_Start(&htim2,TIM_CHANNEL_ALL)!=HAL_OK) Error_Handler();
if(HAL_TIM_Encoder_Start(&htim3,TIM_CHANNEL_ALL)!=HAL_OK) Error_Handler();
if(HAL_TIM_Encoder_Start(&htim4,TIM_CHANNEL_ALL)!=HAL_OK) Error_Handler();
if(HAL_TIM_Encoder_Start(&htim8,TIM_CHANNEL_ALL)!=HAL_OK) Error_Handler();
motors(0,0);reset_encoders();
HAL_NVIC_SetPriority(USART2_IRQn,0,0);
HAL_NVIC_EnableIRQ(USART2_IRQn);
HAL_UART_Receive_IT(&huart2,&rx_byte,1);
last_command_ms=last_control_ms=last_ultrasonic_ms=last_report_ms=HAL_GetTick();
#if TISHTAR_BENCH_MODE
printf("WARNING: TISHTAR BENCH MODE - ULTRASONIC DISABLED - WHEELS UP ONLY\r\n");
#else
printf("TISHTAR STM32 controller ready; calibration required\r\n");
#endif
/* USER CODE END 2 */
  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */
    /* USER CODE BEGIN 3 */
uint32_t now=HAL_GetTick();
if(line_ready) {
    char line[80];
    __disable_irq();
    strncpy(line,rx_command,sizeof(line));line[sizeof(line)-1]=0;
    line_ready=0;
    __enable_irq();
    process_command(line);
}
#if !TISHTAR_BENCH_MODE
if(now-last_ultrasonic_ms>=ULTRASONIC_MS) {
    last_ultrasonic_ms=now;
    ultrasonic_mm=measure_ultrasonic_mm();
    if (ultrasonic_mm>=0) last_echo_ms=HAL_GetTick();
    if (ultrasonic_mm>=OBSTACLE_STOP_MM) {
        if (ultrasonic_safe_streak<3U) ultrasonic_safe_streak++;
    } else {
        ultrasonic_safe_streak=0U;
    }
}
#endif
if(now-last_control_ms>=CONTROL_MS) {
    float dt=(now-last_control_ms)*0.001f;
    last_control_ms=now;
    control_tick(clipf(dt,0.005f,0.1f));
}
if(now-last_report_ms>=REPORT_MS) {
    last_report_ms=now;
    printf("TEL,%lu,%ld,%ld,%ld,%ld,%ld,%ld,%d,%d,%u\r\n",
           (unsigned long)now,(long)ultrasonic_mm,
           (long)enc_FL,(long)enc_RL,(long)enc_FR,(long)enc_RR,
           (long)(yaw_rad*1000.0f),applied_left_pwm,applied_right_pwm,
           (unsigned)stop_latched);
}
HAL_Delay(1);
/* USER CODE END 3 */
  } /* while (1) */
} /* main */
/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  /* Configure the main internal regulator output voltage */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);
  /* Initialize RCC oscillators. */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
  /* Configure CPU and bus clocks. */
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
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};
  /* USER CODE BEGIN TIM1_Init 1 */
  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 8;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 999;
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
  sConfig.IC1Filter = 4;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 4;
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
  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  /* USER CODE BEGIN TIM3_Init 1 */
  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 4;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 4;
  if (HAL_TIM_Encoder_Init(&htim3, &sConfig) != HAL_OK)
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
  /* USER CODE END TIM3_Init 2 */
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
  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  /* USER CODE BEGIN TIM4_Init 1 */
  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 65535;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 4;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 4;
  if (HAL_TIM_Encoder_Init(&htim4, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */
  /* USER CODE END TIM4_Init 2 */
}
/**
  * @brief TIM8 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM8_Init(void)
{
  /* USER CODE BEGIN TIM8_Init 0 */
  /* USER CODE END TIM8_Init 0 */
  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  /* USER CODE BEGIN TIM8_Init 1 */
  /* USER CODE END TIM8_Init 1 */
  htim8.Instance = TIM8;
  htim8.Init.Prescaler = 0;
  htim8.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim8.Init.Period = 65535;
  htim8.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim8.Init.RepetitionCounter = 0;
  htim8.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 4;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 4;
  if (HAL_TIM_Encoder_Init(&htim8, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim8, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM8_Init 2 */
  /* USER CODE END TIM8_Init 2 */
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
  HAL_GPIO_WritePin(GPIOC, LEFT_IN1_Pin|LEFT_IN2_Pin|RIGHT_IN1_Pin|RIGHT_IN2_Pin, GPIO_PIN_RESET);
  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);
  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);
  /*Configure GPIO pins : LEFT_IN1_Pin LEFT_IN2_Pin RIGHT_IN1_Pin RIGHT_IN2_Pin */
  GPIO_InitStruct.Pin = LEFT_IN1_Pin|LEFT_IN2_Pin|RIGHT_IN1_Pin|RIGHT_IN2_Pin;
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
/* USER CODE BEGIN MX_GPIO_Init_2 */
  /* Configure dedicated JSN-SR04T pins without changing motor GPIOs. */
  HAL_GPIO_WritePin(US_TRIG_GPIO_Port, US_TRIG_Pin, GPIO_PIN_RESET);
  GPIO_InitStruct.Pin = US_TRIG_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(US_TRIG_GPIO_Port, &GPIO_InitStruct);
  GPIO_InitStruct.Pin = US_ECHO_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(US_ECHO_GPIO_Port, &GPIO_InitStruct);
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
