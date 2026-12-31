#ifndef SERVO_H
#define SERVO_H

#include "stm32f1xx_hal.h"
#include <stdint.h>

#define SERVO_MIN_ANGLE_DEG (-90.0f)
#define SERVO_MAX_ANGLE_DEG ( 90.0f)

typedef struct {
    TIM_HandleTypeDef* htim;
    uint32_t           channel;
    float              angle_deg;   // feedback
} Servo_t;

void Servo_Init(Servo_t* servo, TIM_HandleTypeDef* htim, uint32_t channel);
void Servo_SetAngle(Servo_t* servo, float angle_deg);

#endif /* SERVO_H */