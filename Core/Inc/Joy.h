#ifndef JOY_H
#define JOY_H

#include <stdint.h>
#include <stdbool.h>
#include "stm32f4xx_hal.h"
#include "UART.h"

// --- Настройки джойстиков и АЦП ---

#define NUM_JOYSTICKS              5
#define NUM_AXES                   2
#define DEADZONE                   100

#define ADC_BUFFER_SIZE            9
#define ADC_CHANELS                13
#define ANALOG_CHANELS             5
#define NUMBERS_OF_CHANELS         (ADC_CHANELS + ANALOG_CHANELS)

// Калибровочные данные одного джойстика
typedef struct {
    uint16_t min_x;
    uint16_t max_x;
    uint16_t neutral_x;
    float    step_degrees_x;
    uint16_t min_y;
    uint16_t max_y;
    uint16_t neutral_y;
    float    step_degrees_y;
} JoystickCalibration;

// Глобальные данные модуля джойстиков
extern JoystickCalibration calibration[NUM_JOYSTICKS];
extern uint16_t adc_buffer[ADC_BUFFER_SIZE];
extern uint8_t  joystick_degrees[ADC_CHANELS];

#ifdef __cplusplus
extern "C" {
#endif

// Инициализация калибровочных структур
void InitCalibrationValues(void);

// Обработчики, которые вызываются из стейт-машины UART
CommandTypeState CalibrateJoysticks(void);
CommandTypeState TransmittingDataJoysticks(void);

#ifdef __cplusplus
}
#endif

#endif // JOYSTICK_H
