#include "Joy.h"
#include "UART.h"
#include <stdlib.h>
// Глобальные данные модуля
JoystickCalibration calibration[NUM_JOYSTICKS];
uint16_t adc_buffer[ADC_BUFFER_SIZE];
uint8_t  joystick_degrees[ADC_CHANELS];

// Из UART.c
extern FormatCommandUART TXData;
extern FormatCommandUART RXData;

// Локальные (только внутри этого файла)
static void  ConvertAdcToDegrees(const uint16_t *adc_values, uint8_t *degrees_output);
static float ApplyDeadzone(uint16_t raw_value, uint16_t center);

void InitCalibrationValues(void) {
    for (uint8_t joy = 0; joy < NUM_JOYSTICKS; joy++) {
        calibration[joy].min_x           = 4096;
        calibration[joy].max_x           = 0;
        calibration[joy].neutral_x       = 2048;
        calibration[joy].step_degrees_x  = 90.0f / 4096.0f;

        calibration[joy].min_y           = 4096;
        calibration[joy].max_y           = 0;
        calibration[joy].neutral_y       = 2048;
        calibration[joy].step_degrees_y  = 90.0f / 4096.0f;
    }
}

CommandTypeState CalibrateJoysticks(void) {

    bool calibration_complete = false;

    while (!calibration_complete) {
        for (uint8_t joy = 0; joy < NUM_JOYSTICKS; joy++) {
            uint8_t x_idx = joy * NUM_AXES;
            uint8_t y_idx = x_idx + 1;

            if (adc_buffer[x_idx] < calibration[joy].min_x)
                calibration[joy].min_x = adc_buffer[x_idx];
            if (adc_buffer[x_idx] > calibration[joy].max_x)
                calibration[joy].max_x = adc_buffer[x_idx];
            if (adc_buffer[y_idx] < calibration[joy].min_y)
                calibration[joy].min_y = adc_buffer[y_idx];
            if (adc_buffer[y_idx] > calibration[joy].max_y)
                calibration[joy].max_y = adc_buffer[y_idx];

            HAL_Delay(10);
            ReceiveData(&RXData);
            if (RXData.command == CMD_FINISH_CALIBRATE) {
                calibration_complete = true;
                break;
            } else {
                break;
            }
        }
    }

    for (uint8_t joy = 0; joy < NUM_JOYSTICKS; joy++) {
        uint16_t range_x = calibration[joy].max_x - calibration[joy].min_x;
        uint16_t range_y = calibration[joy].max_y - calibration[joy].min_y;

        calibration[joy].neutral_x = (calibration[joy].min_x
                                    + calibration[joy].max_x) / 2;
        calibration[joy].neutral_y = (calibration[joy].min_y
                                    + calibration[joy].max_y) / 2;

        if (range_x == 0) range_x = 1;
        if (range_y == 0) range_y = 1;

        calibration[joy].step_degrees_x = 90.0f / (float) range_x;
        calibration[joy].step_degrees_y = 90.0f / (float) range_y;
    }

    return STATE_READY_FOR_COMMAND;
}

CommandTypeState TransmittingDataJoysticks(void) {

    ConvertAdcToDegrees(adc_buffer, joystick_degrees);

    TXData.command = CMD_GET_JOYSTICK_DATA;

    // Умножаешь на 2 (целая + дробная часть) — оставляю как было
    for (uint8_t i = 0; i < ADC_CHANELS * 2; i++) {
        int16_t val = (int8_t)(joystick_degrees[i]);
        TXData.payload[i] = (uint8_t)val;
    }

    // Кнопки с порта B (2 байта)
    uint16_t buttons = GPIOB->IDR & 0xFFFF;
    TXData.payload[NUM_JOYSTICKS * NUM_AXES + 1] = (uint8_t)(buttons & 0xFF);
    // при желании можно положить и старший байт:
    // TXData.payload[NUM_JOYSTICKS * NUM_AXES + 2] = (uint8_t)((buttons >> 8) & 0xFF);

    SendData(&TXData);
    return STATE_READY_FOR_COMMAND;
}

static void ConvertAdcToDegrees(const uint16_t *adc_values, uint8_t *degrees_output) {

    for (uint8_t joy = 0; joy < NUM_JOYSTICKS; joy++) {

        uint8_t x_idx = joy * NUM_AXES * 2;  // X_int, X_frac
        uint8_t y_idx = x_idx + 2;           // Y_int, Y_frac

        uint16_t raw_x = adc_values[x_idx / 2];
        uint16_t raw_y = adc_values[y_idx / 2];

        float processed_x = ApplyDeadzone(raw_x, calibration[joy].neutral_x);
        float processed_y = ApplyDeadzone(raw_y, calibration[joy].neutral_y);

        float degr_x = processed_x * calibration[joy].step_degrees_x;
        float degr_y = processed_y * calibration[joy].step_degrees_y;

        degrees_output[x_idx]     = (uint8_t)degr_x;
        degrees_output[x_idx + 1] = (uint8_t)((degr_x - (uint8_t)degr_x) * 100.0f);
        degrees_output[y_idx]     = (uint8_t)degr_y;
        degrees_output[y_idx + 1] = (uint8_t)((degr_y - (uint8_t)degr_y) * 100.0f);
    }
}

static float ApplyDeadzone(uint16_t raw_value, uint16_t center) {

    int16_t diff = (int16_t)raw_value - (int16_t)center;
    float scaled_value;

    if (abs(diff) <= DEADZONE) {
        return (float)center;
    }

    if (diff > 0) {
        scaled_value = center + (4095.0f - center) * (diff - DEADZONE)
                     / (4095.0f - center - DEADZONE);
    } else {
        scaled_value = center + (center) * (diff + DEADZONE)
                     / (center - DEADZONE);
    }

    return scaled_value;
}
