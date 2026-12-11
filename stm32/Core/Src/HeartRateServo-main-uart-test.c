/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under BSD 3-Clause license,
  * the "License"; You may not use this file except in compliance with the
  * License. You may obtain a copy of the License at:
  *                        opensource.org/licenses/BSD-3-Clause
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define IR_TRACE_SAMPLES 2400U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

/* USER CODE BEGIN PV */
volatile uint8_t max_part_id = 0;
volatile HAL_StatusTypeDef max_status = HAL_ERROR;
volatile uint8_t oled_addr7 = 0;
volatile HAL_StatusTypeDef oled_status = HAL_ERROR;
volatile uint32_t ir_raw = 0;
volatile uint32_t ir_sample_count = 0;
volatile uint32_t ir_trace_count = 0U;
volatile uint32_t ir_trace[IR_TRACE_SAMPLES];
volatile HAL_StatusTypeDef ir_init_status = HAL_ERROR;
volatile HAL_StatusTypeDef ir_read_status = HAL_ERROR;

volatile uint16_t heart_rate_bpm = 0;
volatile uint32_t finger_ir_min = 10000U;
volatile uint32_t i2c_recovery_attempts = 0U;
volatile uint32_t i2c_recovery_successes = 0U;
volatile uint8_t i2c_lines_before_recovery = 0U;
volatile HAL_StatusTypeDef i2c_recovery_status = HAL_OK;

static uint32_t ir_last_poll_ms = 0;
static uint32_t ir_last_data_ms = 0;
static uint32_t ir_last_recovery_ms = 0;
static uint32_t heart_rate_last_valid_ms = 0;
static uint8_t ir_invalid_samples = 0;
volatile HAL_StatusTypeDef pca_status = HAL_ERROR;
volatile uint32_t pca_recovery_successes = 0U;
static uint32_t pca_last_attempt_ms;
#define PCA_RETRY_INTERVAL_MS 750U
#define SERVO_RETURN_DELAY_MS 150U
#define SERVO_MIN_BPM 50U
#define SERVO_MAX_BPM 120U
#define SERVO_MIN_INTERVAL_MS 400U
#define SERVO_MS_PER_BPM 15U
#define SERVO_BASE_MIN_MS 300U
#define SERVO_BASE_MAX_MS 1000U
#define SERVO_BASE_STEP_MS 100U
#define SERVO_FASTER_PIN GPIO_PIN_0
#define SERVO_SLOWER_PIN GPIO_PIN_1
#define SERVO_BUTTON_PINS (SERVO_FASTER_PIN | SERVO_SLOWER_PIN)
#define SERVO_BUTTON_DEBOUNCE_MS 30U
#define SERVO_LONG_PRESS_MS 1000U
#define SERVO_BPM_ACQUIRE_MS 3000U
#define SERVO_MANUAL_MAX_MS 2000U
#define SERVO_SESSION_DEFAULT_MINUTES 5U
#define SERVO_SESSION_MAX_MINUTES 15U
#define MS_PER_MINUTE 60000U

typedef enum
{
    SERVO_LEFT,
    SERVO_RIGHT,
    SERVO_CHANNEL_COUNT
} ServoChannel;

typedef enum
{
    BOWL_LEFT,
    BOWL_RIGHT,
    BOWL_ALTERNATE,
    BOWL_PATTERN_COUNT
} BowlPattern;

typedef enum
{
    STRIKE_LIGHT,
    STRIKE_MEDIUM,
    STRIKE_HIGH
} StrikeAmplitude;

typedef struct
{
    uint16_t park_ticks;
    uint16_t strike_ticks;
    uint16_t start_ticks[3];
} ServoTravel;

static const ServoTravel servo_travel[SERVO_CHANNEL_COUNT] = {
    [SERVO_LEFT] = {307U, 130U, {215U, 260U, 307U}},
    [SERVO_RIGHT] = {307U, 130U, {215U, 260U, 307U}}
};
static const char *const bowl_pattern_names[BOWL_PATTERN_COUNT] = {"LEFT", "RIGHT", "ALT"};
static BowlPattern bowl_pattern = BOWL_LEFT;
static StrikeAmplitude strike_amplitude = STRIKE_HIGH;
static ServoChannel servo_next_channel = SERVO_LEFT;
static ServoChannel servo_striking_channel = SERVO_CHANNEL_COUNT;
static uint16_t servo_position_ticks[SERVO_CHANNEL_COUNT];
static uint8_t servo_right_engaged;

static uint16_t servo_base_interval_ms = SERVO_MIN_INTERVAL_MS;
static uint16_t servo_manual_interval_ms = 900U;
static uint16_t servo_held_bpm;
static uint32_t servo_live_bpm_since_ms;
static uint8_t servo_bpm_tracking;
static uint8_t servo_has_live_bpm;
static uint8_t servo_manual_mode;
static uint8_t servo_paused;
static uint8_t servo_timer_setting;
static uint8_t servo_session_started;
static uint8_t servo_session_finished;
static uint32_t servo_completed_sessions;
static uint8_t servo_session_minutes = SERVO_SESSION_DEFAULT_MINUTES;
static uint32_t servo_session_elapsed_ms;
static uint32_t servo_session_last_tick;

typedef struct
{
    uint16_t bpm;
    uint16_t setting_ms;
    uint16_t seconds;
    uint32_t interval_ms;
    uint8_t holding_bpm;
    uint8_t manual;
    uint8_t motion;
    uint8_t timer_setting;
    uint8_t pattern;
} OLED_DisplayState;

static OLED_DisplayState oled_displayed;
static uint32_t servo_last_strike_ms;
static uint8_t servo_timing_active;
volatile uint32_t servo_interval_ms = 0U;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static uint32_t Servo_GetInterval(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
#define CONTROL_UART_BAUD 115200U
#define CONTROL_LINE_SIZE 16U

/* A sender waits for the reply before issuing another command. */
static char control_pending_line[CONTROL_LINE_SIZE];
static volatile uint8_t control_line_ready;

static void ControlSerial_Init(void)
{
    GPIO_InitTypeDef gpio = {
        .Pin = GPIO_PIN_9 | GPIO_PIN_10,
        .Mode = GPIO_MODE_AF_PP,
        .Pull = GPIO_PULLUP,
        .Speed = GPIO_SPEED_FREQ_LOW,
        .Alternate = GPIO_AF7_USART1
    };

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_USART1_CLK_ENABLE();
    HAL_GPIO_Init(GPIOA, &gpio);

    USART1->CR1 = 0U;
    USART1->CR2 = 0U;
    USART1->CR3 = USART_CR3_EIE;
    USART1->BRR = (HAL_RCC_GetPCLK2Freq() + CONTROL_UART_BAUD / 2U) / CONTROL_UART_BAUD;
    HAL_NVIC_SetPriority(USART1_IRQn, 3U, 0U);
    USART1->CR1 = USART_CR1_UE | USART_CR1_RE | USART_CR1_TE | USART_CR1_RXNEIE;
    HAL_NVIC_EnableIRQ(USART1_IRQn);
}

static void ControlSerial_Receive(uint8_t byte, uint8_t line_error)
{
    static char line[CONTROL_LINE_SIZE];
    static uint8_t used;
    static uint8_t discard_line;

    if (line_error || byte == '\0')
    {
        discard_line = 1U;
    }
    else if (byte == '\n')
    {
        if (!control_line_ready && (used != 0U || discard_line))
        {
            if (discard_line)
            {
                used = 0U;
            }
            line[used] = '\0';
            memcpy(control_pending_line, line, used + 1U);
            control_line_ready = 1U;
        }
        used = 0U;
        discard_line = 0U;
    }
    else if (!discard_line && byte != '\r')
    {
        if (used < sizeof(line) - 1U)
        {
            line[used++] = (char)byte;
        }
        else
        {
            discard_line = 1U;
        }
    }
}

static uint16_t ControlSerial_ParseNumber(const char *text)
{
    uint16_t value = 0U;
    const size_t length = strlen(text);
    if (length == 0U || length > 4U)
    {
        return 0U;
    }

    while (*text != '\0')
    {
        const char digit = *text++;
        if (digit < '0' || digit > '9')
        {
            return 0U;
        }
        value = (uint16_t)(value * 10U + (digit - '0'));
    }
    return value;
}

static uint16_t Servo_RemainingSeconds(void)
{
    const uint32_t duration_ms = (uint32_t)servo_session_minutes * MS_PER_MINUTE;
    if (servo_session_finished || servo_session_elapsed_ms >= duration_ms)
    {
        return 0U;
    }
    return (uint16_t)((duration_ms - servo_session_elapsed_ms + 999U) / 1000U);
}

static const char *Servo_SessionState(void)
{
    if (servo_session_finished)
    {
        return "END";
    }
    if (servo_paused || servo_timer_setting)
    {
        return "PAUSE";
    }
    return servo_session_started ? "RUN" : "READY";
}

static void Servo_ResetSession(void)
{
    servo_session_finished = 0U;
    servo_session_started = 0U;
    servo_session_elapsed_ms = 0U;
    servo_session_last_tick = HAL_GetTick();
    servo_held_bpm = 0U;
    servo_bpm_tracking = 0U;
    servo_has_live_bpm = 0U;
    servo_paused = 0U;
    servo_timing_active = 0U;
    servo_next_channel = SERVO_LEFT;
}

static void Servo_SelectBowlPattern(BowlPattern pattern)
{
    if (bowl_pattern != pattern)
    {
        bowl_pattern = pattern;
        servo_timing_active = 0U;
        servo_next_channel = SERVO_LEFT;
    }
}

static void ControlSerial_Update(void)
{
    if (!control_line_ready)
    {
        return;
    }

    char command[CONTROL_LINE_SIZE];
    const uint32_t interrupt_state = __get_PRIMASK();
    __disable_irq();
    memcpy(command, control_pending_line, sizeof(command));
    control_line_ready = 0U;
    __set_PRIMASK(interrupt_state);

    char reply[40];
    const char *text = "ERR CMD\r\n";
    if (strncmp(command, "TIME ", 5U) == 0)
    {
        const uint16_t minutes = ControlSerial_ParseNumber(command + 5U);
        text = "ERR TIME\r\n";
        if (minutes >= 1U && minutes <= SERVO_SESSION_MAX_MINUTES && strlen(command + 5U) <= 2U)
        {
            servo_session_minutes = (uint8_t)minutes;
            servo_session_elapsed_ms = 0U;
            servo_session_last_tick = HAL_GetTick();
            snprintf(reply, sizeof(reply), "OK TIME %02u\r\n", (unsigned)minutes);
            text = reply;
        }
    }
    else if (strcmp(command, "GET LEFT") == 0)
    {
        snprintf(reply, sizeof(reply), "OK LEFT %u %s\r\n",
                 (unsigned)Servo_RemainingSeconds(), Servo_SessionState());
        text = reply;
    }
    else if (strcmp(command, "GET DONE") == 0)
    {
        snprintf(reply, sizeof(reply), "OK DONE %lu\r\n", (unsigned long)servo_completed_sessions);
        text = reply;
    }
    else if (strcmp(command, "GET BOWL") == 0)
    {
        snprintf(reply, sizeof(reply), "OK BOWL %s\r\n", bowl_pattern_names[bowl_pattern]);
        text = reply;
    }
    else if (strncmp(command, "BOWL ", 5U) == 0)
    {
        for (BowlPattern pattern = BOWL_LEFT; pattern < BOWL_PATTERN_COUNT; pattern++)
        {
            if (strcmp(command + 5U, bowl_pattern_names[pattern]) == 0)
            {
                Servo_SelectBowlPattern(pattern);
                snprintf(reply, sizeof(reply), "OK BOWL %s\r\n", bowl_pattern_names[pattern]);
                text = reply;
                break;
            }
        }
    }
    else if (strcmp(command, "PAUSE") == 0 || strcmp(command, "RESUME") == 0)
    {
        if (servo_session_finished)
        {
            text = "ERR END\r\n";
        }
        else if (servo_timer_setting)
        {
            text = "ERR SET\r\n";
        }
        else if (command[0] == 'P')
        {
            servo_paused = 1U;
            text = "OK PAUSE\r\n";
        }
        else
        {
            if (servo_paused)
            {
                servo_session_last_tick = HAL_GetTick();
            }
            servo_paused = 0U;
            text = "OK RESUME\r\n";
        }
    }
    else if (strcmp(command, "STOP") == 0)
    {
        servo_session_finished = 1U;
        servo_timer_setting = 0U;
        servo_paused = 0U;
        text = "OK STOP\r\n";
    }
    else if (strcmp(command, "START") == 0)
    {
        if (servo_timer_setting)
        {
            text = "ERR SET\r\n";
        }
        else if (servo_session_started && !servo_session_finished)
        {
            text = "ERR ACTIVE\r\n";
        }
        else
        {
            Servo_ResetSession();
            text = "OK START\r\n";
        }
    }
    else if (strcmp(command, "AMP LOW") == 0)
    {
        strike_amplitude = STRIKE_LIGHT;
        text = "OK AMP LOW\r\n";
    }
    else if (strcmp(command, "AMP MID") == 0)
    {
        strike_amplitude = STRIKE_MEDIUM;
        text = "OK AMP MID\r\n";
    }
    else if (strcmp(command, "AMP HIGH") == 0)
    {
        strike_amplitude = STRIKE_HIGH;
        text = "OK AMP HIGH\r\n";
    }
    else if (strcmp(command, "GET HR") == 0)
    {
        const uint16_t bpm = heart_rate_bpm;
        if (bpm != 0U && ir_read_status == HAL_OK && ir_invalid_samples < 3U &&
            HAL_GetTick() - ir_last_data_ms < 400U)
        {
            snprintf(reply, sizeof(reply), "OK HR %u LIVE\r\n", (unsigned)bpm);
        }
        else
        {
            snprintf(reply, sizeof(reply), "OK HR %u %s\r\n", (unsigned)servo_held_bpm,
                     servo_held_bpm != 0U ? "HELD" : "NONE");
        }
        text = reply;
    }
    else if (strcmp(command, "GET RATE") == 0)
    {
        const uint32_t interval = pca_status == HAL_OK ? Servo_GetInterval() : 0U;
        snprintf(reply, sizeof(reply), "OK RATE %lu %s %s\r\n", (unsigned long)interval,
                 servo_manual_mode ? "MANUAL" : "AUTO", Servo_SessionState());
        text = reply;
    }
    else if (strcmp(command, "RATE AUTO") == 0)
    {
        servo_manual_mode = 0U;
        text = "OK AUTO\r\n";
    }
    else if (strncmp(command, "RATE ", 5U) == 0)
    {
        const uint16_t interval = ControlSerial_ParseNumber(command + 5U);
        text = "ERR RATE\r\n";
        if (interval >= SERVO_MIN_INTERVAL_MS && interval <= SERVO_MANUAL_MAX_MS)
        {
            servo_manual_interval_ms = interval;
            servo_manual_mode = 1U;
            snprintf(reply, sizeof(reply), "OK SET RATE %u\r\n", (unsigned)interval);
            text = reply;
        }
    }

    const uint32_t started = HAL_GetTick();
    while (*text != '\0')
    {
        if (USART1->SR & USART_SR_TXE)
        {
            USART1->DR = (uint8_t)*text++;
        }
        else if (HAL_GetTick() - started >= 3U)
        {
            return;
        }
    }
}

#define PCA9685_ADDR_HAL (0x40U << 1)

static void ServoButtons_Init(void)
{
    GPIO_InitTypeDef gpio = {
        .Pin = SERVO_BUTTON_PINS,
        .Mode = GPIO_MODE_INPUT,
        .Pull = GPIO_PULLUP
    };
    __HAL_RCC_GPIOB_CLK_ENABLE();
    HAL_GPIO_Init(GPIOB, &gpio);
}

static void Servo_AdjustSetting(uint16_t button)
{
    const uint8_t faster = button == SERVO_FASTER_PIN;
    if (servo_timer_setting)
    {
        if (faster && servo_session_minutes > 1U)
        {
            servo_session_minutes--;
        }
        else if (!faster && servo_session_minutes < SERVO_SESSION_MAX_MINUTES)
        {
            servo_session_minutes++;
        }
        return;
    }

    uint16_t *interval = servo_manual_mode ? &servo_manual_interval_ms : &servo_base_interval_ms;
    const uint16_t minimum = servo_manual_mode ? SERVO_MIN_INTERVAL_MS : SERVO_BASE_MIN_MS;
    const uint16_t maximum = servo_manual_mode ? SERVO_MANUAL_MAX_MS : SERVO_BASE_MAX_MS;
    if (faster && *interval > minimum)
    {
        const uint16_t room = (uint16_t)(*interval - minimum);
        *interval -= room < SERVO_BASE_STEP_MS ? room : SERVO_BASE_STEP_MS;
    }
    else if (!faster && *interval < maximum)
    {
        const uint16_t room = (uint16_t)(maximum - *interval);
        *interval += room < SERVO_BASE_STEP_MS ? room : SERVO_BASE_STEP_MS;
    }
}

static void ServoButtons_Update(uint32_t now)
{
    static uint16_t previous_raw = SERVO_BUTTON_PINS;
    static uint16_t stable_state = SERVO_BUTTON_PINS;
    static uint16_t gesture_buttons;
    static uint32_t last_change_ms;
    static uint32_t first_pressed_ms;
    static uint32_t both_pressed_ms;
    static uint8_t chord_handled;
    const uint16_t raw = (uint16_t)(GPIOB->IDR & SERVO_BUTTON_PINS);

    if (raw != previous_raw)
    {
        previous_raw = raw;
        last_change_ms = now;
    }

    if (raw != stable_state && now - last_change_ms >= SERVO_BUTTON_DEBOUNCE_MS)
    {
        stable_state = raw;
        const uint16_t pressed = (uint16_t)(SERVO_BUTTON_PINS & ~stable_state);
        if (pressed == 0U)
        {
            if (gesture_buttons == SERVO_BUTTON_PINS)
            {
                if (!chord_handled && !servo_timer_setting)
                {
                    servo_manual_mode ^= 1U;
                }
            }
            else if (gesture_buttons == SERVO_SLOWER_PIN &&
                     now - first_pressed_ms >= SERVO_LONG_PRESS_MS)
            {
                servo_timer_setting ^= 1U;
            }
            else if (gesture_buttons == SERVO_FASTER_PIN && !servo_timer_setting &&
                     now - first_pressed_ms >= SERVO_LONG_PRESS_MS)
            {
                Servo_SelectBowlPattern((BowlPattern)((bowl_pattern + 1U) % BOWL_PATTERN_COUNT));
            }
            else if (gesture_buttons != 0U)
            {
                Servo_AdjustSetting(gesture_buttons);
            }
            gesture_buttons = 0U;
            chord_handled = 0U;
        }
        else
        {
            if (gesture_buttons == 0U)
            {
                first_pressed_ms = now;
            }
            gesture_buttons |= pressed;
            if (pressed == SERVO_BUTTON_PINS)
            {
                both_pressed_ms = now;
            }
        }
    }

    if (stable_state == 0U && raw == 0U && !chord_handled &&
        now - both_pressed_ms >= SERVO_LONG_PRESS_MS)
    {
        chord_handled = 1U;
        if (servo_timer_setting)
        {
            return;
        }
        if (servo_session_finished)
        {
            Servo_ResetSession();
        }
        else
        {
            servo_paused ^= 1U;
        }
    }
}

static HAL_StatusTypeDef PCA9685_WriteChannel(ServoChannel channel, uint16_t pulse_ticks)
{
    uint8_t pwm[4] = {
        0x00, 0x00,
        (uint8_t)(pulse_ticks & 0xFFU),
        pulse_ticks == 0U ? 0x10U : (uint8_t)((pulse_ticks >> 8) & 0x0FU)
    };

    if (channel == SERVO_RIGHT && pulse_ticks != 0U)
    {
        servo_right_engaged = 1U;
    }
    pca_last_attempt_ms = HAL_GetTick();
    const uint16_t reg = (uint16_t)(0x06U + 4U * (unsigned)channel);
    const HAL_StatusTypeDef status = HAL_I2C_Mem_Write(
        &hi2c1, PCA9685_ADDR_HAL, reg, I2C_MEMADD_SIZE_8BIT, pwm, sizeof(pwm), 20);
    if (status == HAL_OK)
    {
        servo_position_ticks[channel] = pulse_ticks;
    }
    return status;
}

static HAL_StatusTypeDef PCA9685_StartOutputs(void)
{
    static const uint8_t setup[][2] = {
        {0x00, 0x30}, /* Sleep, enable auto-increment */
        {0xFE, 0x79}, /* Approximately 50 Hz */
        {0x01, 0x04}  /* Push-pull output */
    };

    pca_last_attempt_ms = HAL_GetTick();
    for (uint32_t i = 0; i < sizeof(setup) / sizeof(setup[0]); i++)
    {
        uint8_t value = setup[i][1];
        HAL_StatusTypeDef status = HAL_I2C_Mem_Write(
            &hi2c1, PCA9685_ADDR_HAL, setup[i][0], I2C_MEMADD_SIZE_8BIT, &value, 1, 20);
        if (status != HAL_OK)
        {
            return status;
        }
    }

    HAL_StatusTypeDef status = PCA9685_WriteChannel(SERVO_LEFT, servo_travel[SERVO_LEFT].park_ticks);
    if (status == HAL_OK)
    {
        const uint16_t right_ticks = servo_right_engaged ? servo_travel[SERVO_RIGHT].park_ticks : 0U;
        status = PCA9685_WriteChannel(SERVO_RIGHT, right_ticks);
    }
    if (status != HAL_OK)
    {
        return status;
    }
    uint8_t wake = 0x20U;
    status = HAL_I2C_Mem_Write(&hi2c1, PCA9685_ADDR_HAL, 0x00U, I2C_MEMADD_SIZE_8BIT, &wake, 1U, 20U);
    if (status == HAL_OK)
    {
        HAL_Delay(1);
    }
    return status;
}

#define MAX30102_ADDR_HAL (0x57U << 1)

static HAL_StatusTypeDef MAX30102_StartIR(void)
{
    static const uint8_t config[][2] = {
        {0x09, 0x83}, /* ????,???? + ???? */
        {0x08, 0x00}, /* FIFO ????,?????? */
        {0x0A, 0x27}, /* 100 ?/?,18 ? */
        {0x0C, 0x24}, /* ?? LED ???? */
        {0x0D, 0x24}, /* ?? LED ???? */
        {0x04, 0x00}, /* ? FIFO ??? */
        {0x05, 0x00}, /* ????? */
        {0x06, 0x00}, /* ? FIFO ??? */
        {0x09, 0x03}  /* ???? */
    };

    for (uint32_t i = 0; i < sizeof(config) / sizeof(config[0]); i++)
    {
        uint8_t value = config[i][1];
        HAL_StatusTypeDef status = HAL_I2C_Mem_Write(
            &hi2c1, MAX30102_ADDR_HAL, config[i][0],
            I2C_MEMADD_SIZE_8BIT, &value, 1, 50);

        if (status != HAL_OK)
        {
            return status;
        }
    }

    return HAL_OK;
}

enum
{
    HEART_RATE_WINDOW = 5,
    HEART_RATE_WARMUP_SAMPLES = 150,
    HEART_RATE_MIN_INTERVAL = 33,
    HEART_RATE_MAX_INTERVAL = 150,
    HEART_RATE_EARLY_PERCENT = 70,
    HEART_RATE_LATE_PERCENT = 145,
    HEART_RATE_MISSING_PEAK = 220,
    HEART_RATE_CONTACT_LOST_SAMPLES = 30,
    HEART_RATE_DISPLAY_HOLD_MS = 4500
};

typedef struct
{
    float baseline;
    float residual_baseline;
    float filtered;
    float envelope;
    float older;
    float previous;
    uint32_t last_peak;
    uint16_t interval[HEART_RATE_WINDOW];
    uint8_t interval_count;
    uint8_t interval_slot;
    uint8_t warmup;
    uint8_t contact;
    uint8_t have_peak;
    uint8_t peak_armed;
} HeartRateState;

static HeartRateState heart_rate;

static void HeartRate_Reset(void)
{
    if (heart_rate.contact != 0U)
    {
        HeartRateState empty = {.baseline = 0.0f};
        heart_rate = empty;
    }
    heart_rate_bpm = 0U;
}

static void HeartRate_RequireNewPeak(void)
{
    heart_rate.have_peak = 0U;
    heart_rate.peak_armed = 0U;
}

static void HeartRate_ClearPeaks(void)
{
    HeartRate_RequireNewPeak();
    heart_rate.interval_count = 0U;
    heart_rate.interval_slot = 0U;
}

static uint16_t HeartRate_MedianInterval(void)
{
    uint16_t sorted[HEART_RATE_WINDOW];
    const uint8_t count = heart_rate.interval_count;

    for (uint8_t i = 0U; i < count; i++)
    {
        uint8_t j = i;
        const uint16_t value = heart_rate.interval[i];
        while (j > 0U && sorted[j - 1U] > value)
        {
            sorted[j] = sorted[j - 1U];
            j--;
        }
        sorted[j] = value;
    }

    const uint8_t middle = count / 2U;
    if ((count & 1U) == 0U)
    {
        return (uint16_t)((sorted[middle - 1U] + sorted[middle] + 1U) / 2U);
    }
    return sorted[middle];
}

static void HeartRate_RecordPeak(uint32_t peak_sample)
{
    if (heart_rate.have_peak == 0U)
    {
        heart_rate.last_peak = peak_sample;
        heart_rate.have_peak = 1U;
        heart_rate.peak_armed = 0U;
        return;
    }

    const uint32_t interval = peak_sample - heart_rate.last_peak;
    const uint16_t reference = heart_rate.interval_count >= 3U ?
                               HeartRate_MedianInterval() : 0U;
    if (interval < HEART_RATE_MIN_INTERVAL ||
        (reference != 0U && interval * 100U < reference * HEART_RATE_EARLY_PERCENT))
    {
        /* An early secondary peak must not shift the reference peak. */
        return;
    }

    heart_rate.last_peak = peak_sample;
    heart_rate.peak_armed = 0U;
    if (interval > HEART_RATE_MAX_INTERVAL ||
        (reference != 0U && interval * 100U > reference * HEART_RATE_LATE_PERCENT))
    {
        /* Re-anchor after a missed peak without adding its interval. */
        return;
    }
    heart_rate.interval[heart_rate.interval_slot] = (uint16_t)interval;
    heart_rate.interval_slot = (heart_rate.interval_slot + 1U) % HEART_RATE_WINDOW;
    if (heart_rate.interval_count < HEART_RATE_WINDOW)
    {
        heart_rate.interval_count++;
    }
    if (heart_rate.interval_count < 2U)
    {
        return;
    }

    /* The sensor produces 100 sample groups per second. */
    const uint16_t typical_interval = HeartRate_MedianInterval();
    heart_rate_bpm = (uint16_t)((6000U + typical_interval / 2U) / typical_interval);
    heart_rate_last_valid_ms = HAL_GetTick();
}

static void HeartRate_ProcessIR(uint32_t raw, uint32_t sample_number)
{
    const uint32_t threshold = finger_ir_min;
    const uint32_t contact_limit = heart_rate.contact != 0U ?
                                   threshold - threshold / 5U : threshold;
    if (raw < contact_limit || raw >= 0x3FFF0U)
    {
        if (ir_invalid_samples < HEART_RATE_CONTACT_LOST_SAMPLES)
        {
            ir_invalid_samples++;
            if (ir_invalid_samples == 3U)
            {
                HeartRate_RequireNewPeak();
            }
            if (ir_invalid_samples == HEART_RATE_CONTACT_LOST_SAMPLES)
            {
                HeartRate_Reset();
            }
        }
        return;
    }
    ir_invalid_samples = 0U;

    if (heart_rate.contact == 0U)
    {
        heart_rate.contact = 1U;
        heart_rate.baseline = (float)raw;
    }

    /* Remove the optical baseline and residual drift before finding peaks. */
    heart_rate.baseline += 0.025f * ((float)raw - heart_rate.baseline);
    float ac = (float)raw - heart_rate.baseline;
    heart_rate.residual_baseline += 0.030f * (ac - heart_rate.residual_baseline);
    ac -= heart_rate.residual_baseline;
    heart_rate.filtered += 0.25f * (ac - heart_rate.filtered);
    float magnitude = heart_rate.filtered < 0.0f ?
                      -heart_rate.filtered : heart_rate.filtered;
    heart_rate.envelope += 0.02f * (magnitude - heart_rate.envelope);

    if (heart_rate.warmup < HEART_RATE_WARMUP_SAMPLES)
    {
        heart_rate.warmup++;
    }
    else
    {
        if (heart_rate.have_peak != 0U &&
            sample_number - heart_rate.last_peak > HEART_RATE_MISSING_PEAK)
        {
            HeartRate_RequireNewPeak();
        }
        /* Require a trough before accepting another positive peak. */
        if (heart_rate.filtered < -0.4f * heart_rate.envelope)
        {
            heart_rate.peak_armed = 1U;
        }
        if (heart_rate.peak_armed != 0U &&
            heart_rate.previous > heart_rate.older &&
            heart_rate.previous >= heart_rate.filtered &&
            heart_rate.previous > heart_rate.envelope &&
            heart_rate.previous > 40.0f)
        {
            HeartRate_RecordPeak(sample_number - 1U);
        }
    }

    heart_rate.older = heart_rate.previous;
    heart_rate.previous = heart_rate.filtered;
}

enum
{
    OLED_DASH = 10,
    OLED_BLANK,
    OLED_A,
    OLED_B,
    OLED_E,
    OLED_M,
    OLED_S,
    OLED_I,
    OLED_N,
    OLED_T,
    OLED_P,
    OLED_U,
    OLED_H,
    OLED_O,
    OLED_L,
    OLED_D,
    OLED_COLON,
    OLED_R
};

static const uint8_t oled_glyphs[][5] = {
    {0x3E, 0x51, 0x49, 0x45, 0x3E}, /* 0 */
    {0x00, 0x42, 0x7F, 0x40, 0x00}, /* 1 */
    {0x42, 0x61, 0x51, 0x49, 0x46}, /* 2 */
    {0x21, 0x41, 0x45, 0x4B, 0x31}, /* 3 */
    {0x18, 0x14, 0x12, 0x7F, 0x10}, /* 4 */
    {0x27, 0x45, 0x45, 0x45, 0x39}, /* 5 */
    {0x3C, 0x4A, 0x49, 0x49, 0x30}, /* 6 */
    {0x01, 0x71, 0x09, 0x05, 0x03}, /* 7 */
    {0x36, 0x49, 0x49, 0x49, 0x36}, /* 8 */
    {0x06, 0x49, 0x49, 0x29, 0x1E}, /* 9 */
    {0x08, 0x08, 0x08, 0x08, 0x08}, /* dash */
    {0x00, 0x00, 0x00, 0x00, 0x00}, /* blank */
    {0x7E, 0x11, 0x11, 0x11, 0x7E}, /* A */
    {0x7F, 0x49, 0x49, 0x49, 0x36}, /* B */
    {0x7F, 0x49, 0x49, 0x49, 0x41}, /* E */
    {0x7F, 0x02, 0x0C, 0x02, 0x7F}, /* M */
    {0x46, 0x49, 0x49, 0x49, 0x31}, /* S */
    {0x00, 0x41, 0x7F, 0x41, 0x00}, /* I */
    {0x7F, 0x04, 0x08, 0x10, 0x7F}, /* N */
    {0x01, 0x01, 0x7F, 0x01, 0x01}, /* T */
    {0x7F, 0x09, 0x09, 0x09, 0x06}, /* P */
    {0x3F, 0x40, 0x40, 0x40, 0x3F}, /* U */
    {0x7F, 0x08, 0x08, 0x08, 0x7F}, /* H */
    {0x3E, 0x41, 0x41, 0x41, 0x3E}, /* O */
    {0x7F, 0x40, 0x40, 0x40, 0x40}, /* L */
    {0x7F, 0x41, 0x41, 0x22, 0x1C}, /* D */
    {0x00, 0x36, 0x36, 0x00, 0x00}, /* Colon */
    {0x7F, 0x09, 0x19, 0x29, 0x46}  /* R */
};

static uint8_t OLED_WriteCells(uint8_t column, uint8_t page,
                               const uint8_t *cells, uint8_t count)
{
    uint8_t pixels[1U + 12U * 6U] = {0x40};
    uint8_t window[] = {0x00, 0x21, column, (uint8_t)(column + count * 6U - 1U),
                        0x22, page, page};

    for (uint8_t cell = 0U; cell < count; cell++)
    {
        for (uint8_t col = 0U; col < 5U; col++)
        {
            pixels[1U + cell * 6U + col] = oled_glyphs[cells[cell]][col];
        }
    }

    const uint16_t address = (uint16_t)(oled_addr7 << 1);
    return HAL_I2C_Master_Transmit(&hi2c1, address, window, sizeof(window), 20) == HAL_OK &&
           HAL_I2C_Master_Transmit(&hi2c1, address, pixels, (uint16_t)(1U + count * 6U), 20) == HAL_OK;
}

static void OLED_UpdateBPM(uint32_t now)
{
    static uint32_t last_update_ms;
    const uint8_t held = !servo_manual_mode && servo_held_bpm != 0U && !servo_has_live_bpm;
    const uint16_t bpm = held ? servo_held_bpm : heart_rate_bpm;
    if (oled_addr7 == 0U || oled_status != HAL_OK ||
        (bpm == oled_displayed.bpm && held == oled_displayed.holding_bpm) ||
        now - last_update_ms < 250U)
    {
        return;
    }
    last_update_ms = now;

    uint8_t cells[] = {OLED_DASH, OLED_DASH, OLED_BLANK, OLED_BLANK,
                       OLED_BLANK, OLED_BLANK, OLED_BLANK, OLED_BLANK};
    if (bpm >= 100U)
    {
        cells[0] = (uint8_t)((bpm / 100U) % 10U);
        cells[1] = (uint8_t)((bpm / 10U) % 10U);
        cells[2] = (uint8_t)(bpm % 10U);
    }
    else if (bpm != 0U)
    {
        cells[0] = (uint8_t)(bpm / 10U);
        cells[1] = (uint8_t)(bpm % 10U);
    }
    if (held)
    {
        cells[4] = OLED_H;
        cells[5] = OLED_O;
        cells[6] = OLED_L;
        cells[7] = OLED_D;
    }

    if (OLED_WriteCells(24U, 0U, cells, sizeof(cells)))
    {
        oled_displayed.bpm = bpm;
        oled_displayed.holding_bpm = held;
    }
}

static uint8_t OLED_WriteIntervalRow(uint8_t page, const uint8_t label[4],
                                     uint32_t interval_ms)
{
    uint8_t cells[] = {
        label[0], label[1], label[2], label[3], OLED_BLANK,
        OLED_BLANK, OLED_BLANK, OLED_DASH, OLED_DASH,
        OLED_BLANK, OLED_BLANK, OLED_BLANK
    };
    if (interval_ms != 0U)
    {
        cells[5] = interval_ms >= 1000U ? (uint8_t)((interval_ms / 1000U) % 10U) : OLED_BLANK;
        cells[6] = (uint8_t)((interval_ms / 100U) % 10U);
        cells[7] = (uint8_t)((interval_ms / 10U) % 10U);
        cells[8] = (uint8_t)(interval_ms % 10U);
        cells[10] = OLED_M;
        cells[11] = OLED_S;
    }
    return OLED_WriteCells(0U, page, cells, sizeof(cells));
}

static void OLED_UpdateControls(uint32_t now)
{
    static const uint8_t base_label[] = {OLED_B, OLED_A, OLED_S, OLED_E};
    static const uint8_t manual_label[] = {OLED_M, OLED_A, OLED_N, OLED_BLANK};
    static const uint8_t interval_label[] = {OLED_I, OLED_N, OLED_T, OLED_BLANK};
    static const uint8_t pattern_cells[BOWL_PATTERN_COUNT][3] = {
        {OLED_L, OLED_BLANK, OLED_BLANK},
        {OLED_R, OLED_BLANK, OLED_BLANK},
        {OLED_A, OLED_L, OLED_T}
    };
    static const uint8_t pause_cells[] = {
        OLED_P, OLED_A, OLED_U, OLED_S, OLED_E,
        OLED_BLANK, OLED_BLANK, OLED_BLANK, OLED_BLANK, OLED_BLANK, OLED_BLANK, OLED_BLANK
    };
    static const uint8_t end_cells[] = {
        OLED_E, OLED_N, OLED_D, OLED_BLANK, OLED_BLANK, OLED_BLANK,
        OLED_BLANK, OLED_BLANK, OLED_BLANK, OLED_BLANK, OLED_BLANK, OLED_BLANK
    };
    enum { MOTION_READY, MOTION_PAUSED, MOTION_ENDED };
    static uint32_t last_attempt_ms;
    if (oled_addr7 == 0U || oled_status != HAL_OK || now - last_attempt_ms < 100U)
    {
        return;
    }

    const uint8_t motion = servo_session_finished ? MOTION_ENDED :
                           (servo_paused || servo_timer_setting ? MOTION_PAUSED : MOTION_READY);
    const uint32_t interval = servo_interval_ms;
    if (oled_displayed.interval_ms != interval || oled_displayed.motion != motion)
    {
        last_attempt_ms = now;
        uint8_t written;
        if (motion == MOTION_ENDED)
        {
            written = OLED_WriteCells(0U, 4U, end_cells, sizeof(end_cells));
        }
        else if (motion == MOTION_PAUSED)
        {
            written = OLED_WriteCells(0U, 4U, pause_cells, sizeof(pause_cells));
        }
        else
        {
            written = OLED_WriteIntervalRow(4U, interval_label, interval);
        }
        if (written)
        {
            oled_displayed.interval_ms = interval;
            oled_displayed.motion = motion;
        }
        return;
    }

    const uint16_t setting_ms = servo_manual_mode ? servo_manual_interval_ms : servo_base_interval_ms;
    if (oled_displayed.setting_ms != setting_ms || oled_displayed.manual != servo_manual_mode)
    {
        last_attempt_ms = now;
        const uint8_t *label = servo_manual_mode ? manual_label : base_label;
        if (OLED_WriteIntervalRow(2U, label, setting_ms))
        {
            oled_displayed.setting_ms = setting_ms;
            oled_displayed.manual = servo_manual_mode;
        }
        return;
    }

    const uint16_t seconds = servo_timer_setting ? (uint16_t)(servo_session_minutes * 60U) :
                             Servo_RemainingSeconds();
    if (oled_displayed.seconds != seconds || oled_displayed.timer_setting != servo_timer_setting)
    {
        last_attempt_ms = now;
        const uint8_t cells[] = {
            servo_timer_setting ? OLED_S : OLED_T,
            servo_timer_setting ? OLED_E : OLED_I,
            servo_timer_setting ? OLED_T : OLED_M,
            servo_timer_setting ? OLED_BLANK : OLED_E,
            OLED_BLANK, (uint8_t)(seconds / 600U), (uint8_t)((seconds / 60U) % 10U),
            OLED_COLON, (uint8_t)((seconds % 60U) / 10U), (uint8_t)(seconds % 10U)
        };
        if (OLED_WriteCells(0U, 6U, cells, sizeof(cells)))
        {
            oled_displayed.seconds = seconds;
            oled_displayed.timer_setting = servo_timer_setting;
        }
        return;
    }

    if (oled_displayed.pattern != (uint8_t)bowl_pattern)
    {
        last_attempt_ms = now;
        if (OLED_WriteCells(104U, 4U, pattern_cells[bowl_pattern], sizeof(pattern_cells[0])))
        {
            oled_displayed.pattern = (uint8_t)bowl_pattern;
        }
    }
}

/* This demo is the sole controller on the PB6/PB7 bus. */
static HAL_StatusTypeDef I2C1_RecoverBus(void)
{
    const uint16_t scl = GPIO_PIN_6;
    const uint16_t sda = GPIO_PIN_7;
    const uint16_t pins = scl | sda;
    GPIO_InitTypeDef gpio = {0};

    HAL_StatusTypeDef status = HAL_I2C_DeInit(&hi2c1);
    if (status != HAL_OK)
    {
        return status;
    }

    __HAL_RCC_I2C1_FORCE_RESET();
    __HAL_RCC_I2C1_RELEASE_RESET();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    HAL_GPIO_WritePin(GPIOB, pins, GPIO_PIN_SET);
    gpio.Pin = pins;
    gpio.Mode = GPIO_MODE_OUTPUT_OD;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &gpio);
    HAL_Delay(1);

    /* Release SDA by clocking out a pending byte. Never drive a line high. */
    i2c_lines_before_recovery = (uint8_t)(GPIOB->IDR & pins);
    if (HAL_GPIO_ReadPin(GPIOB, scl) == GPIO_PIN_SET &&
        HAL_GPIO_ReadPin(GPIOB, sda) == GPIO_PIN_RESET)
    {
        for (uint8_t n = 0U; n < 9U; n++)
        {
            HAL_GPIO_WritePin(GPIOB, scl, GPIO_PIN_RESET);
            HAL_Delay(1);
            HAL_GPIO_WritePin(GPIOB, scl, GPIO_PIN_SET);
            HAL_Delay(1);

            if (HAL_GPIO_ReadPin(GPIOB, scl) == GPIO_PIN_RESET ||
                HAL_GPIO_ReadPin(GPIOB, sda) == GPIO_PIN_SET)
            {
                break;
            }
        }

        if ((GPIOB->IDR & pins) == pins)
        {
            /* Generate STOP after the target has released both lines. */
            HAL_GPIO_WritePin(GPIOB, scl, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(GPIOB, sda, GPIO_PIN_RESET);
            HAL_Delay(1);
            HAL_GPIO_WritePin(GPIOB, scl, GPIO_PIN_SET);
            HAL_Delay(1);
            HAL_GPIO_WritePin(GPIOB, sda, GPIO_PIN_SET);
            HAL_Delay(1);
        }
    }

    const uint8_t lines = (uint8_t)(GPIOB->IDR & pins);
    status = HAL_I2C_Init(&hi2c1);
    if (status == HAL_OK && lines != pins)
    {
        return HAL_BUSY;
    }
    return status;
}


static void MAX30102_UpdateIR(void)
{
    uint8_t pointers[3];
    uint8_t samples[31 * 6];
    uint16_t count;
    uint16_t offset;

    ir_read_status = HAL_I2C_Mem_Read(
        &hi2c1, MAX30102_ADDR_HAL, 0x04, I2C_MEMADD_SIZE_8BIT,
        pointers, sizeof(pointers), 50);

    if (ir_read_status != HAL_OK)
    {
        HeartRate_RequireNewPeak();
        return;
    }

    if (pointers[1] != 0U)
    {
        HeartRate_RequireNewPeak();
        /* ??????? FIFO ????,?????? */
        ir_init_status = MAX30102_StartIR();
        ir_read_status = ir_init_status;
        return;
    }

    count = (uint16_t)((pointers[0] + 32U - pointers[2]) & 0x1FU);
    if (count == 0U)
    {
        return;
    }

    ir_read_status = HAL_I2C_Mem_Read(
        &hi2c1, MAX30102_ADDR_HAL, 0x07, I2C_MEMADD_SIZE_8BIT,
        samples, (uint16_t)(count * 6U), 50);

    if (ir_read_status != HAL_OK)
    {
        HeartRate_RequireNewPeak();
        return;
    }

    ir_last_data_ms = HAL_GetTick();
    for (uint16_t i = 0U; i < count; i++)
    {
        offset = (uint16_t)(i * 6U + 3U);
        uint32_t raw = (((uint32_t)samples[offset] << 16) |
                        ((uint32_t)samples[offset + 1U] << 8) |
                        (uint32_t)samples[offset + 2U]) & 0x3FFFFU;
        ir_raw = raw;
        ir_sample_count++;
        HeartRate_ProcessIR(raw, ir_sample_count);

        /* Capture 24 seconds from the first on-finger sample. */
        const uint32_t trace_index = ir_trace_count;
        if (trace_index < IR_TRACE_SAMPLES &&
            (trace_index != 0U || (raw >= finger_ir_min && raw < 0x3FFF0U)))
        {
            ir_trace[trace_index] = raw | ((uint32_t)heart_rate_bpm << 18);
            ir_trace_count = trace_index + 1U;
        }
    }
}
static void OLED_Start(void)
{
    oled_displayed = (OLED_DisplayState){
        .bpm = UINT16_MAX,
        .interval_ms = UINT32_MAX,
        .seconds = UINT16_MAX,
        .pattern = UINT8_MAX
    };
    oled_addr7 = 0U;
    oled_status = HAL_ERROR;
    if (HAL_I2C_IsDeviceReady(&hi2c1, 0x3C << 1, 2, 10) == HAL_OK)
    {
        oled_addr7 = 0x3C;
    }
    else if (HAL_I2C_IsDeviceReady(&hi2c1, 0x3D << 1, 2, 10) == HAL_OK)
    {
        oled_addr7 = 0x3D;
    }

    if (oled_addr7 != 0)
    {
        uint16_t addr = (uint16_t)(oled_addr7 << 1);

        /* 0x00 ??????? SSD1306 ?? */
        uint8_t init[] = {
            0x00, 0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00,
            0x40, 0x8D, 0x14, 0x20, 0x00, 0xA1, 0xC8,
            0xDA, 0x12, 0x81, 0xCF, 0xD9, 0xF1, 0xDB, 0x40,
            0xA4, 0xA6, 0x2E,
            0x21, 0x00, 0x7F,     /* ? 0~127 ? */
            0x22, 0x00, 0x07      /* ? 0~7 ? */
        };

        /* 0x40 ?????????,?????????? */
        static uint8_t frame[1 + 128 * 8] = {
            0x40,
            0x7F, 0x49, 0x49, 0x49, 0x36, 0x00, /* B */
            0x7F, 0x09, 0x09, 0x09, 0x06, 0x00, /* P */
            0x7F, 0x02, 0x0C, 0x02, 0x7F, 0x00, /* M */
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, /* ?? */
            0x08, 0x08, 0x08, 0x08, 0x08, 0x00, /* - */
            0x08, 0x08, 0x08, 0x08, 0x08, 0x00  /* - */
        };

        uint8_t display_on[] = {0x00, 0xAF};

        oled_status = HAL_I2C_Master_Transmit(&hi2c1, addr, init, sizeof(init), 50);
        if (oled_status == HAL_OK)
        {
            oled_status = HAL_I2C_Master_Transmit(&hi2c1, addr, frame, sizeof(frame), 200);
        }
        if (oled_status == HAL_OK)
        {
            oled_status = HAL_I2C_Master_Transmit(&hi2c1, addr, display_on,
                                                 sizeof(display_on), 50);
        }
    }
}

static void MAX30102_RecoverIfStalled(uint32_t now)
{
    if (now - ir_last_data_ms < 400U || now - ir_last_recovery_ms < 750U)
    {
        return;
    }

    ir_last_recovery_ms = now;
    i2c_recovery_attempts++;
    HeartRate_RequireNewPeak();
    i2c_recovery_status = I2C1_RecoverBus();
    ir_init_status = i2c_recovery_status;

    if (i2c_recovery_status == HAL_OK)
    {
        if (oled_status != HAL_OK)
        {
            OLED_Start();
        }
        ir_init_status = MAX30102_StartIR();
        if (ir_init_status == HAL_OK)
        {
            i2c_recovery_successes++;
        }
    }
    i2c_recovery_status = ir_init_status;
    ir_read_status = ir_init_status;
}
static void Servo_UpdateHeldBPM(uint32_t now, uint8_t ir_available)
{
    const uint16_t bpm = heart_rate_bpm;
    if (!ir_available || ir_invalid_samples >= 3U || bpm == 0U)
    {
        servo_bpm_tracking = 0U;
        servo_has_live_bpm = 0U;
        return;
    }
    if (!servo_bpm_tracking)
    {
        servo_live_bpm_since_ms = now;
        servo_bpm_tracking = 1U;
    }
    if (now - servo_live_bpm_since_ms >= SERVO_BPM_ACQUIRE_MS)
    {
        servo_held_bpm = bpm;
        servo_has_live_bpm = 1U;
    }
}

static void Servo_UpdateSession(uint32_t now)
{
    const uint32_t elapsed = now - servo_session_last_tick;
    servo_session_last_tick = now;

    if (servo_session_started && !servo_session_finished && !servo_paused && !servo_timer_setting)
    {
        const uint32_t duration_ms = (uint32_t)servo_session_minutes * MS_PER_MINUTE;
        const uint32_t remaining_ms = servo_session_elapsed_ms >= duration_ms
                                    ? 0U : duration_ms - servo_session_elapsed_ms;
        if (elapsed >= remaining_ms)
        {
            servo_session_elapsed_ms = duration_ms;
            servo_session_finished = 1U;
            servo_completed_sessions++;
        }
        else
        {
            servo_session_elapsed_ms += elapsed;
        }
    }
}

static uint32_t Servo_GetInterval(void)
{
    if (servo_paused || servo_timer_setting || servo_session_finished)
    {
        return 0U;
    }
    if (servo_manual_mode)
    {
        return servo_manual_interval_ms;
    }

    uint16_t bpm = servo_held_bpm;
    if (bpm == 0U)
    {
        return 0U;
    }
    if (bpm < SERVO_MIN_BPM)
    {
        bpm = SERVO_MIN_BPM;
    }
    if (bpm > SERVO_MAX_BPM)
    {
        bpm = SERVO_MAX_BPM;
    }
    const uint32_t interval_ms = servo_base_interval_ms +
                                 (bpm - SERVO_MIN_BPM) * SERVO_MS_PER_BPM;
    return interval_ms >= SERVO_MIN_INTERVAL_MS ? interval_ms : SERVO_MIN_INTERVAL_MS;
}

static void Servo_Update(uint32_t now)
{
    const uint8_t ir_available = ir_read_status == HAL_OK &&
                                 now - ir_last_data_ms < 400U;
    Servo_UpdateHeldBPM(now, ir_available);
    Servo_UpdateSession(now);

    if (pca_status != HAL_OK)
    {
        servo_interval_ms = 0U;
        servo_timing_active = 0U;
        if (now - pca_last_attempt_ms >= PCA_RETRY_INTERVAL_MS)
        {
            pca_status = PCA9685_StartOutputs();
            if (pca_status == HAL_OK)
            {
                servo_striking_channel = SERVO_CHANNEL_COUNT;
                pca_recovery_successes++;
            }
        }
        return;
    }

    const uint32_t interval_ms = Servo_GetInterval();
    servo_interval_ms = interval_ms;
    if (interval_ms == 0U)
    {
        servo_timing_active = 0U;
    }

    uint16_t ready_ticks[SERVO_CHANNEL_COUNT] = {
        servo_travel[SERVO_LEFT].park_ticks,
        servo_right_engaged ? servo_travel[SERVO_RIGHT].park_ticks : 0U
    };
    if (interval_ms != 0U)
    {
        if (bowl_pattern != BOWL_RIGHT)
        {
            ready_ticks[SERVO_LEFT] = servo_travel[SERVO_LEFT].start_ticks[strike_amplitude];
        }
        if (bowl_pattern != BOWL_LEFT)
        {
            ready_ticks[SERVO_RIGHT] = servo_travel[SERVO_RIGHT].start_ticks[strike_amplitude];
        }
    }

    if (servo_striking_channel != SERVO_CHANNEL_COUNT)
    {
        if (!servo_timing_active || now - servo_last_strike_ms >= SERVO_RETURN_DELAY_MS)
        {
            pca_status = PCA9685_WriteChannel(servo_striking_channel, ready_ticks[servo_striking_channel]);
            if (pca_status == HAL_OK)
            {
                servo_striking_channel = SERVO_CHANNEL_COUNT;
            }
        }
        return;
    }

    for (ServoChannel channel = SERVO_LEFT; channel < SERVO_CHANNEL_COUNT; channel++)
    {
        if (servo_position_ticks[channel] != ready_ticks[channel])
        {
            pca_status = PCA9685_WriteChannel(channel, ready_ticks[channel]);
            servo_timing_active = 0U;
            if (pca_status != HAL_OK)
            {
                return;
            }
        }
    }
    if (interval_ms == 0U)
    {
        return;
    }
    if (!servo_timing_active)
    {
        servo_timing_active = 1U;
        servo_last_strike_ms = now;
        return;
    }

    if (now - servo_last_strike_ms >= interval_ms)
    {
        const ServoChannel channel = bowl_pattern == BOWL_ALTERNATE ? servo_next_channel :
                                     (bowl_pattern == BOWL_RIGHT ? SERVO_RIGHT : SERVO_LEFT);
        pca_status = PCA9685_WriteChannel(channel, servo_travel[channel].strike_ticks);
        if (pca_status == HAL_OK)
        {
            servo_last_strike_ms = HAL_GetTick();
            servo_striking_channel = channel;
            if (bowl_pattern == BOWL_ALTERNATE)
            {
                servo_next_channel = channel == SERVO_LEFT ? SERVO_RIGHT : SERVO_LEFT;
            }
            if (!servo_session_started)
            {
                servo_session_started = 1U;
                servo_session_last_tick = servo_last_strike_ms;
            }
        }
    }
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
  MX_I2C1_Init();
  /* USER CODE BEGIN 2 */
  ServoButtons_Init();
  ControlSerial_Init();
	{
    uint8_t part_id = 0;

    max_status = HAL_I2C_Mem_Read(&hi2c1, 0x57 << 1, 0xFF,
                                I2C_MEMADD_SIZE_8BIT, &part_id, 1, 50);
    if (max_status == HAL_OK)
    {
        max_part_id = part_id;
    }
}
HAL_Delay(100);

OLED_Start();
pca_status = PCA9685_StartOutputs();
ir_init_status = MAX30102_StartIR();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uint32_t now = HAL_GetTick();
    if (ir_init_status == HAL_OK && now - ir_last_poll_ms >= 10U)
    {
        ir_last_poll_ms = now;
        MAX30102_UpdateIR();
    }

    now = HAL_GetTick();
    MAX30102_RecoverIfStalled(now);

    now = HAL_GetTick();
    if (heart_rate_bpm != 0U &&
        now - heart_rate_last_valid_ms >= HEART_RATE_DISPLAY_HOLD_MS)
    {
        heart_rate_bpm = 0U;
        HeartRate_ClearPeaks();
    }
    ServoButtons_Update(now);
    ControlSerial_Update();
    Servo_Update(HAL_GetTick());
    OLED_UpdateBPM(HAL_GetTick());
    OLED_UpdateControls(HAL_GetTick());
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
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
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

}

/* USER CODE BEGIN 4 */
void USART1_IRQHandler(void)
{
    const uint32_t status = USART1->SR;
    const uint32_t errors = status & (USART_SR_ORE | USART_SR_NE | USART_SR_FE);
    if ((status & USART_SR_RXNE) || errors)
    {
        const uint8_t byte = (uint8_t)USART1->DR;
        ControlSerial_Receive(byte, errors != 0U);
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

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
