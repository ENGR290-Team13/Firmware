#define F_CPU 16000000UL
#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>
#include <util/atomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <math.h>
#include "mpu6050.h"


#define BAUD 115200UL
#define UBRR_VALUE (F_CPU / (8UL * BAUD) - 1UL)
#define SAMPLE_PERIOD_S 0.020f
#define PWM_TOP 5000
#define CM_PER_TICK 0.0686f
#define GYRO_LSB 65.5f

#define COOLDOWN_TICKS 100  
#define OPEN_CONFIRM 3     
#define REARM_CONFIRM 4    
#define LIFT_ON 255
#define CRUISE_THRUST 200
#define ROTATE_THRUST 255
#define PUSH_THRUST 255
#define PUSH_STEPS 25      

#define SERVO_CENTER_OCR 416.0f
#define SERVO_MIN_OCR 270.0f
#define SERVO_MAX_OCR 550.0f

#define KP_YAW 5.0f
#define KD_YAW 0.25f
#define KW_WALL 2.0f
#define WALL_VIEW_CM 60.0f
#define WALL_MIN_CM 15.0f
#define WALL_K 5.0f
#define WALL_STEER_MAX 70.0f

#define TURN_TARGET_DEG 50.0f 
#define TURN_TIMEOUT_TICKS 250 
#define SETTLE_MAX_SAMPLES 75  
#define SETTLE_RATE_DPS 8.0f
#define SETTLE_CONFIRM 5


#define IR_ADC_CHANNEL 6u
#define IR_BAR_THRESHOLD_ADC 180u
#define IR_BAR_CONFIRM 3

typedef enum
{
    SEARCH,
    ROTATE,
    PUSH,
    STOP
} craft_state;

volatile struct
{
    uint8_t T1_ovf0 : 2;
    uint8_t T1_ovf1 : 2;
} flags;

const uint16_t Servo_angle[256] = {
    85, 85, 85, 85, 85, 85, 85, 85, 85, 85, 85, 85, 85, 85, 85, 85,
    108, 108, 108, 108, 108, 108, 108, 108, 108, 108, 108, 108, 108, 108, 108, 108,
    119, 119, 119, 119, 119, 119, 119, 119, 119, 119, 119, 119, 119, 119, 119, 119,
    131, 131, 131, 131, 131, 131, 131, 131, 131, 131, 131, 131, 131, 131, 131, 131,
    142, 142, 142, 142, 142, 142, 142, 142, 142, 142, 142, 142, 142, 142, 142, 142,
    154, 154, 154, 154, 154, 154, 154, 154, 154, 154, 154, 154, 154, 154, 154, 154,
    165, 165, 165, 165, 165, 165, 165, 165, 165, 165, 165, 165, 165, 165, 165, 165,
    177, 177, 177, 177, 177, 177, 177, 177, 177, 177, 177, 177, 188, 188, 188, 188,
    188, 188, 188, 188, 198, 198, 198, 198, 198, 198, 198, 198, 198, 198, 198, 198,
    208, 208, 208, 208, 208, 208, 208, 208, 208, 208, 208, 208, 208, 208, 208, 208,
    218, 218, 218, 218, 218, 218, 218, 218, 218, 218, 218, 218, 218, 218, 218, 218,
    228, 228, 228, 228, 228, 228, 228, 228, 228, 228, 228, 228, 228, 228, 228, 228,
    238, 238, 238, 238, 238, 238, 238, 238, 238, 238, 238, 238, 238, 238, 238, 238,
    248, 248, 248, 248, 248, 248, 248, 248, 248, 248, 248, 248, 248, 248, 248, 248,
    270, 270, 270, 270, 270, 270, 270, 270, 270, 270, 270, 270, 270, 270, 270, 270,
    290, 290, 290, 290, 290, 290, 290, 290, 290, 290, 290, 290, 290, 290, 290, 290
};


static void uart_init(void)
{
    UCSR0A = (1u << U2X0);
    UBRR0H = (uint8_t)(UBRR_VALUE >> 8);
    UBRR0L = (uint8_t)UBRR_VALUE;
    UCSR0B = (1u << TXEN0);
    UCSR0C = (1u << UCSZ01) | (1u << UCSZ00);
}
static void uart_char(char c)
{
    while (!(UCSR0A & (1u << UDRE0))) { }
    UDR0 = (uint8_t)c;
}
static void uart_text(const char *text)
{
    while (*text) uart_char(*text++);
}
static void uart_float(const char *label, float value)
{
    char buf[18];
    uart_text(label);
    dtostrf(value, 7, 2, buf);
    uart_text(buf);
}
static void uart_uint(const char *label, uint16_t number)
{
    char buf[8];
    uart_text(label);
    utoa(number, buf, 10);
    uart_text(buf);
}


static void timer0_init(void)
{
    TCCR0A = (1 << COM0A1) | (1 << COM0B1) | (1 << WGM00);
    OCR0A = 0;
    OCR0B = 0;
    TCCR0B = (1 << CS01) | (1 << CS00);
}
static void timer1_init(void)
{
    TCCR1A = (1 << COM1A1) | (1 << WGM11);
    TCCR1B = (1 << WGM13) | (1 << WGM12) | (1 << CS11) | (1 << CS10);
    ICR1 = PWM_TOP - 1;
    TIMSK1 |= (1 << ICIE1);
    OCR1A = (uint16_t)SERVO_CENTER_OCR;
}
static void int_init(void)
{
    EICRA |= (1 << ISC00);
    EICRA |= (1 << ISC10);
    EIMSK |= (1 << INT0) | (1 << INT1);
}

static volatile uint16_t time;
ISR(TIMER1_CAPT_vect)
{
    time++;
    flags.T1_ovf0++;
    flags.T1_ovf1++;
}

static volatile struct
{
    uint16_t pulse0;
    uint16_t pulse1;
    uint16_t t_start0;
    uint16_t t_start1;
    uint16_t t_end0;
    uint16_t t_end1;
    uint8_t finished;
    uint8_t finished2;
} PULSE_data;


ISR(INT0_vect)
{
    if (PIND & (1 << PD2))
    {
        flags.T1_ovf0 = 0;
        PULSE_data.t_start0 = TCNT1;
    }
    else
    {
        PULSE_data.t_end0 = TCNT1;
        if (flags.T1_ovf0 == 1)
            PULSE_data.pulse0 = PWM_TOP - PULSE_data.t_start0 + PULSE_data.t_end0;
        else if (flags.T1_ovf0 == 2)
            PULSE_data.pulse0 = PWM_TOP - PULSE_data.t_start0 + PULSE_data.t_end0 + PWM_TOP;
        else if (flags.T1_ovf0 == 0)
            PULSE_data.pulse0 = PULSE_data.t_end0 - PULSE_data.t_start0;
        else
            PULSE_data.pulse0 = 0xFFFF;
        PULSE_data.finished = 1;
    }
}
ISR(INT1_vect)
{
    if (PIND & (1 << PD3))
    {
        flags.T1_ovf1 = 0;
        PULSE_data.t_start1 = TCNT1;
    }
    else
    {
        PULSE_data.t_end1 = TCNT1;
        if (flags.T1_ovf1 == 1)
            PULSE_data.pulse1 = PWM_TOP - PULSE_data.t_start1 + PULSE_data.t_end1;
        else if (flags.T1_ovf1 == 2)
            PULSE_data.pulse1 = PWM_TOP - PULSE_data.t_start1 + PULSE_data.t_end1 + PWM_TOP;
        else if (flags.T1_ovf1 == 0)
            PULSE_data.pulse1 = PULSE_data.t_end1 - PULSE_data.t_start1;
        else
            PULSE_data.pulse1 = 0xFFFF;
        PULSE_data.finished2 = 1;
    }
}

static void pins_used_init(void)
{
    DDRB |= (1 << PB1);
    DDRD &= ~((1 << PD2) | (1 << PD3));
    DDRB |= (1 << PB3) | (1 << PB5);
    DDRD |= (1 << PD6) | (1 << PD5);
    PORTB &= ~((1 << PB3) | (1 << PB5));
}


static void ir_adc_init(void)
{
    ADMUX = (1 << REFS0) | IR_ADC_CHANNEL;
    ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0);
}
static uint16_t ir_adc_read(void)
{
    ADCSRA |= (1 << ADSC);
    while (ADCSRA & (1 << ADSC)) { }
    return ADC;
}
static uint8_t bar_detected(void)
{
    static uint8_t hits = 0;
    uint16_t value = ir_adc_read();

    if (value >= IR_BAR_THRESHOLD_ADC)
    {
        if (hits < IR_BAR_CONFIRM) hits++;
    }
    else
    {
        hits = 0;
    }
    return hits >= IR_BAR_CONFIRM;
}

static void stop_motors(void)
{
    OCR0B = 0; // thrust off
    OCR0A = 0; // lift off
    OCR1A = (uint16_t)SERVO_CENTER_OCR;
}


static uint8_t wait_echo(volatile uint8_t *finished)
{
    uint16_t start, now;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { start = time; }
    while (!*finished)
    {
        ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { now = time; }
        if ((uint16_t)(now - start) >= 3u) return 0; // ~60 ms
    }
    return 1;
}


static uint32_t uptime_us(void)
{
    uint16_t t, counter;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
    {
        t = time;
        counter = TCNT1;
        if ((TIFR1 & (1 << ICF1)) && counter < (PWM_TOP / 2u)) t++;
    }
    return (uint32_t)t * 20000UL + (uint32_t)counter * 4UL;
}


static void gyro_update(mpu6050_sample_t *s, float bias_z, float *gz_rate, float *yaw)
{
    static uint32_t last_time_us = 0;
    static uint8_t have_last = 0;
    uint32_t now;
    uint32_t delta;
    if (!mpu6050_read(s)) return;

    now = uptime_us();
    *gz_rate = ((float)s->gz - bias_z) / GYRO_LSB;
    if (have_last)
    {
        delta = now - last_time_us;
        if (delta <= 200000UL)
            *yaw += *gz_rate * ((float)delta / 1000000.0f);
    }
    last_time_us = now;
    have_last = 1;
}

static uint8_t opening_now(float d0, float d1, uint8_t *cd_active, uint16_t cd_start)
{
    uint8_t in_cd;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
    {
        in_cd = *cd_active && (uint16_t)(time - cd_start) < COOLDOWN_TICKS;
    }
    if (!in_cd) *cd_active = 0;

    return !in_cd && d0 > 10.0f && d0 < 400.0f &&
           d1 > 10.0f && d1 < 400.0f && fabsf(d0 - d1) > 30.0f;
}

static void start_turn(void)
{
    stop_motors();
    uart_text("TURN\r\n");
    _delay_ms(1000);
}

static void stabilize(float d0, float d1, float yaw, float gz_rate)
{
    float steer = KP_YAW * yaw + KD_YAW * gz_rate;
    uint8_t wall0 = d0 > 2.0f && d0 < WALL_VIEW_CM;
    uint8_t wall1 = d1 > 2.0f && d1 < WALL_VIEW_CM;
    if (wall0 && wall1)
    {
        float w = KW_WALL * (d0 - d1);
        if (w > 100.0f) w = 100.0f;
        if (w < -100.0f) w = -100.0f;
        steer += w;
        
    }
    if (d0 > 2.0f && d0 < WALL_MIN_CM)
    {
        float p = WALL_K * (WALL_MIN_CM - d0);
        if (p > WALL_STEER_MAX) p = WALL_STEER_MAX;
        steer -= p;
    }
    else if (d1 > 2.0f && d1 < WALL_MIN_CM)
    {
        float p = WALL_K * (WALL_MIN_CM - d1);
        if (p > WALL_STEER_MAX) p = WALL_STEER_MAX;
        steer += p;
    }
    {
        float ocr = SERVO_CENTER_OCR + steer;
        if (ocr < SERVO_MIN_OCR) ocr = SERVO_MIN_OCR;
        if (ocr > SERVO_MAX_OCR) ocr = SERVO_MAX_OCR;
        OCR1A = (uint16_t)ocr;
    }
}

int main(void)
{
    uart_init();
    timer1_init();
    timer0_init();
    int_init();
    pins_used_init();
    ir_adc_init();
    sei();

    _delay_ms(150);
    uart_text("\r\nENGR290 hovercraft - Karl-Slop test revision\r\n");
    if (!mpu6050_init())
    {
        uart_text("ERROR: MPU6050 not detected.\r\n");
        while (1) { _delay_ms(500); }
    }
    uart_text("Calibrating gyro. Keep stationary.\r\n");

    int32_t sz = 0;
    mpu6050_sample_t s;
    for (uint16_t i = 0; i < 200; ++i)
    {
        if (!mpu6050_read(&s))
        {
            uart_text("ERROR: I2C calibration read failed.\r\n");
            while (1) { _delay_ms(500); }
        }
        sz += s.gz;
        _delay_ms(10);
    }
    float bias_z = (float)sz / 200.0f;

    float yaw = 0.0f;
    float gz_rate = 0.0f;
    float distanceSens0 = 0.0f;
    float distanceSens1 = 0.0f;
    uint16_t cooldown_start = 0;
    uint8_t cooldown_active = 0;
    uint8_t opening_armed = 1;
    uint8_t opening_count = 0;
    uint8_t rearm_count = 0;

    craft_state state = SEARCH;
    uart_text("Calibration done. Start bench checks.\r\n");

    while (1)
    {
        switch (state)
        {
        case SEARCH:
        {
            PULSE_data.finished = 0;
            PULSE_data.finished2 = 0;
            OCR0A = LIFT_ON;
            OCR0B = CRUISE_THRUST;

            
            if (bar_detected())
            {
                uart_text("BAR DETECTED: STOP\r\n");
                state = STOP;
                break;
            }

            PORTB |= (1 << PB3);
            _delay_us(10);
            PORTB &= ~(1 << PB3);
            if (wait_echo(&PULSE_data.finished))
                distanceSens0 = PULSE_data.pulse0 * CM_PER_TICK;
            else
                distanceSens0 = 0.0f;

            for (uint8_t i = 0; i < 2; i++)
            {
                gyro_update(&s, bias_z, &gz_rate, &yaw);
                _delay_ms(20);
            }

            PORTB |= (1 << PB5);
            _delay_us(10);
            PORTB &= ~(1 << PB5);
            if (wait_echo(&PULSE_data.finished2))
                distanceSens1 = PULSE_data.pulse1 * CM_PER_TICK;
            else
                distanceSens1 = 0.0f;


            uint8_t opening = opening_now(distanceSens0, distanceSens1,
                                          &cooldown_active, cooldown_start);
            uint8_t walls = distanceSens0 > 10.0f && distanceSens0 < WALL_VIEW_CM &&
                            distanceSens1 > 10.0f && distanceSens1 < WALL_VIEW_CM;
            if (!opening_armed)
            {
                if (!cooldown_active && walls)
                {
                    if (rearm_count < REARM_CONFIRM) rearm_count++;
                    if (rearm_count >= REARM_CONFIRM) opening_armed = 1;
                }
                else rearm_count = 0;
            }
            if (opening_armed && opening)
            {
                if (opening_count < OPEN_CONFIRM) opening_count++;
            }
            else opening_count = 0;

            if (opening_count >= OPEN_CONFIRM)
            {
                opening_count = 0;
                opening_armed = 0;
                rearm_count = 0;
                start_turn();
                yaw = 0.0f;
                gz_rate = 0.0f;
                state = ROTATE;
                break;
            }

            stabilize(distanceSens0, distanceSens1, yaw, gz_rate);
            uart_float("S0:", distanceSens0);
            uart_float(" S1:", distanceSens1);
            uart_float(" yaw:", yaw);
            uart_uint(" IR:", ir_adc_read());
            uart_text(cooldown_active ? " cd\r\n" : "\r\n");

            gyro_update(&s, bias_z, &gz_rate, &yaw);
            _delay_ms(20);
            break;
        }

        case ROTATE:
        {
            OCR1A = (distanceSens0 < distanceSens1) ?
                    (uint16_t)SERVO_MIN_OCR : (uint16_t)SERVO_MAX_OCR;
            OCR0A = LIFT_ON;
            OCR0B = ROTATE_THRUST;

            uint16_t t0, elapsed;
            uint8_t reached_target = 0;
            ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { t0 = time; }
            while (fabsf(yaw) < TURN_TARGET_DEG)
            {
                gyro_update(&s, bias_z, &gz_rate, &yaw);
                _delay_ms(20);
                ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { elapsed = time - t0; }
                if (elapsed > TURN_TIMEOUT_TICKS) break;
            }
            if (fabsf(yaw) >= TURN_TARGET_DEG) reached_target = 1;


            stop_motors();
            if (!reached_target)
            {
                uart_text("ROTATE timeout: STOP\r\n");
                state = STOP;
                break;
            }

            uint8_t calm = 0;
            for (uint8_t i = 0; i < SETTLE_MAX_SAMPLES; i++)
            {
                gyro_update(&s, bias_z, &gz_rate, &yaw);
                if (fabsf(gz_rate) < SETTLE_RATE_DPS)
                {
                    if (calm < SETTLE_CONFIRM) calm++;
                }
                else calm = 0;
                if (calm >= SETTLE_CONFIRM) break;
                _delay_ms(20);
            }
            if (calm < SETTLE_CONFIRM)
            {
                uart_text("ROTATE not settled: STOP\r\n");
                state = STOP;
                break;
            }


            yaw = 0.0f;
            gz_rate = 0.0f;
            state = PUSH;
            break;
        }

        case PUSH:
        {
            OCR0A = LIFT_ON;
            OCR0B = PUSH_THRUST;
            for (uint8_t i = 0; i < PUSH_STEPS; i++)
            {
                gyro_update(&s, bias_z, &gz_rate, &yaw);
                if ((i & 1u) == 0u && bar_detected())
                {
                    uart_text("BAR DETECTED: STOP\r\n");
                    state = STOP;
                    break;
                }
                float ocr = SERVO_CENTER_OCR + KP_YAW * yaw + KD_YAW * gz_rate;
                if (ocr < SERVO_MIN_OCR) ocr = SERVO_MIN_OCR;
                if (ocr > SERVO_MAX_OCR) ocr = SERVO_MAX_OCR;
                OCR1A = (uint16_t)ocr;
                _delay_ms(20);
            }
            if (state == STOP) break;
            OCR0B = CRUISE_THRUST;
            ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { cooldown_start = time; }
            cooldown_active = 1;
            state = SEARCH;
            break;
        }

        case STOP:
            stop_motors();

            while (1) { _delay_ms(100); }
        }
    }
}
