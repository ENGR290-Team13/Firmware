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

// ---------------- settings ----------------
#define BAUD            115200UL
#define UBRR_VALUE      (F_CPU / (8UL * BAUD) - 1UL)   // = 16 with double-speed mode
#define SAMPLE_PERIOD_S 0.020f
#define PWM_TOP         5000
#define CM_PER_TICK     0.0686f    // 4 us * 34300 cm/s / 2
#define GYRO_LSB        65.5f      // 65.5 = +/-500 dps. Use 131.0 if mpu6050_init sets +/-250 dps

#define COOLDOWN_TICKS  115

#define LIFT_ON         255
#define CRUISE_THRUST   200
#define ROTATE_THRUST   200

#define SERVO_CENTER_OCR  416.0f   // = 2 * Servo_angle[150], your "straight"
#define SERVO_MIN_OCR     195.0f   // S= 2 * Servo_angle[0]
#define SERVO_MAX_OCR     580.0f   // = 2 * Servo_angle[255]

// stabilizing (PD heading hold + wall centering)
#define KP_YAW          2.5f   // rudder per degree of heading error (strong)
#define KD_YAW          0.4f  // damping: stops overshoot after a push-off
#define KW_WALL         4.0f   // rudder per cm of left/right imbalance
#define WALL_VIEW_CM    45.0f  // only centre when both walls are closer than this
#define WALL_MIN_CM     10.0f  // start pushing off closer than this
#define WALL_K          6.0f   // push-off rudder per cm inside WALL_MIN_CM

#define PUSH_THRUST     200
#define PUSH_STEPS      55     // x 20 ms = 1 s push after each turn

#define ADC_sample_max 4

static uint16_t cooldown_start = 0;
static uint8_t  cooldown_active = 0;
static uint8_t  turned_left = 0;
static uint8_t  turned_right = 0;


typedef enum
{
    SEARCH,
    ROTATE,
    PUSH
} craft_state;

volatile struct
{
    uint8_t T1_ovf0 : 2;
    uint8_t T1_ovf1 : 2;
} flags;

const uint16_t Servo_angle[256] = {
    //  +/-90 degrees
    85, 85, 85, 85, 85, 85, 85, 85, 85, 85, 85, 85, 85, 85, 85, 85,                 // 0...15
    108, 108, 108, 108, 108, 108, 108, 108, 108, 108, 108, 108, 108, 108, 108, 108, // 16...31 0.9ms pulse(108)
    119, 119, 119, 119, 119, 119, 119, 119, 119, 119, 119, 119, 119, 119, 119, 119, // 32...47
    131, 131, 131, 131, 131, 131, 131, 131, 131, 131, 131, 131, 131, 131, 131, 131, // 48...63
    142, 142, 142, 142, 142, 142, 142, 142, 142, 142, 142, 142, 142, 142, 142, 142, // 64...79
    154, 154, 154, 154, 154, 154, 154, 154, 154, 154, 154, 154, 154, 154, 154, 154, // 80...95
    165, 165, 165, 165, 165, 165, 165, 165, 165, 165, 165, 165, 165, 165, 165, 165, // 96...111
    177, 177, 177, 177, 177, 177, 177, 177, 177, 177, 177, 177, 188, 188, 188, 188, // center - 1.5ms pulse (188) 112...127
    188, 188, 188, 188, 198, 198, 198, 198, 198, 198, 198, 198, 198, 198, 198, 198, // 128...143
    208, 208, 208, 208, 208, 208, 208, 208, 208, 208, 208, 208, 208, 208, 208, 208, // 143...159
    218, 218, 218, 218, 218, 218, 218, 218, 218, 218, 218, 218, 218, 218, 218, 218, // 160...175
    228, 228, 228, 228, 228, 228, 228, 228, 228, 228, 228, 228, 228, 228, 228, 228, // 175...191
    238, 238, 238, 238, 238, 238, 238, 238, 238, 238, 238, 238, 238, 238, 238, 238, // 192...207
    248, 248, 248, 248, 248, 248, 248, 248, 248, 248, 248, 248, 248, 248, 248, 248, // 208...223
    270, 270, 270, 270, 270, 270, 270, 270, 270, 270, 270, 270, 270, 270, 270, 270, // 224...239
    290, 290, 290, 290, 290, 290, 290, 290, 290, 290, 290, 290, 290, 290, 290, 290  // 240...255
};



// ---------------- UART ----------------
static void uart_init(void)
{
    UCSR0A = (1u << U2X0);                        // double speed: 115200 is only ~2 % off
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
    while (*text)
        uart_char(*text++);
}
static void uart_float(const char *label, float value)
{
    char buf[18];
    uart_text(label);
    dtostrf(value, 7, 2, buf);
    uart_text(buf);
}

// ---------------- timers ----------------
static void timer0_init(void)   // fan PWM: PD6 = OC0A = lift, PD5 = OC0B = thrust
{
    TCCR0A = (1 << COM0A1) | (1 << COM0B1) | (1 << WGM00);   // phase-correct PWM, non-inverting
    OCR0A = 0;
    OCR0B = 0;
    TCCR0B = (1 << CS01) | (1 << CS00);                       // prescaler 64
}

static void timer1_init(void)   // fast PWM mode 14, 50 Hz, 4 us per tick
{
    TCCR1A = (1 << COM1A1) | (1 << WGM11);
    TCCR1B = (1 << WGM13) | (1 << WGM12) | (1 << CS11) | (1 << CS10);
    ICR1   = PWM_TOP - 1;
    TIMSK1 |= (1 << ICIE1);
    OCR1A  = (uint16_t)SERVO_CENTER_OCR;
}

static void int_init(void)
{
    EICRA |= (1 << ISC00);   // INT0: any edge
    EICRA |= (1 << ISC10);   // INT1: any edge
    EIMSK |= (1 << INT0) | (1 << INT1);
}

static volatile uint16_t time, ADC_acc, ADC_sample;;

ISR(TIMER1_CAPT_vect)
{   // system tick: 50 Hz, 20 ms
    time++;
    flags.T1_ovf0++;
    flags.T1_ovf1++;
}

static volatile struct
{
    uint8_t ADC0;
    uint8_t ADC1;
    uint8_t ADC2;
    uint8_t ADC3;
    uint8_t ADC6;
    uint8_t ADC7;
} ADC_data;

static volatile struct
{
    uint16_t pulse0;
    uint16_t pulse1;
    uint16_t t_start0;
    uint16_t t_start1;
    uint16_t t_end0;
    uint16_t t_end1;
    uint8_t  finished;
    uint8_t  finished2;
} PULSE_data;

ISR(INT0_vect)
{   // echo timing, sensor 0
    if (PIND & (1 << PD2))
    {   // rising edge - start of pulse
        flags.T1_ovf0 = 0;
        PULSE_data.t_start0 = TCNT1;
    }
    else
    {   // falling edge - end of pulse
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
{   // echo timing, sensor 1
    if (PIND & (1 << PD3))
    {   // rising edge - start of pulse
        flags.T1_ovf1 = 0;
        PULSE_data.t_start1 = TCNT1;
    }
    else
    {   // falling edge - end of pulse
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
void adc_init(uint8_t channel, uint8_t en_IRQ)
{
    // ADC init
    ADMUX = ((1 << ADLAR) | (channel & 0x0F) ); // "left-aligned" result for easy 8-bit reading.
                                                              // AVcc as Aref |(1<<REFS0)
                                                              // Sets ADC to the specified channel. Can be changed later.
    ADCSRA = (1 << ADEN);
    if (en_IRQ)
        ADCSRA |= (1 << ADIE);                            // enable ADC Complete Interrupt. NOTE: the ISR MUST be defined!!!
    ADCSRA |= (1 << ADPS0) | (1 << ADPS1) | (1 << ADPS2); // ADC clock prescaler
    ADCSRA |= (1 << ADATE);                               // Continuosly running mode
    ADCSRA |= (1 << ADSC);                                // Start ADC
}

ISR(ADC_vect)
{ // the ADC runs on interrupt and populates ADC_data structure.
    // You can use the ADC readings in the structure.
    //  PORTB^=(1<<PB3); // to check ISR timing
    if (ADC_sample == 0)
    {                // scraping the first reading after the channel was changed
        ADC_acc = 0; // reset the accumulator
        ADC_sample++;
        return;
    }
    if (ADC_sample <= ADC_sample_max)
    { // averaging filter: accumulating readings
        ADC_acc += ADCH;
        ADC_sample++;
        return;
    }
    if (ADC_sample > ADC_sample_max)
    {
        ADC_sample = 0;
        ADC_acc = (ADC_acc / ADC_sample_max); // averaging filter: dividing accumulated readings by the number of readings
        switch (ADMUX & 7)
        { // checking, which ADC channel was read. NOTE: the ADC multiplexer register is used - no need for a variable to keep track.
        case 0:
        {                                  // channel 0
            ADMUX = (ADMUX & 0xF0) | 0x01; // switching to the next channel
            // If your next sensor uses different Aref, you can change it here.
            //		ADMUX=...?
            ADC_data.ADC0 = (uint8_t)(ADC_acc); // storing the filtered reading in ADC_data.
            return;
        }
        case 1:
        {
            ADMUX = (ADMUX & 0xF0) | 0x02;
            ADC_data.ADC1 = (uint8_t)(ADC_acc);
            return;
        }
        case 2:
        {
            ADMUX = (ADMUX & 0xF0) | 0x03;
            ADC_data.ADC2 = (uint8_t)(ADC_acc);
            return;
        }
        case 3:
        {
            ADMUX = (ADMUX & 0xF0) | 0x06;
            ADC_data.ADC3 = (uint8_t)(ADC_acc);
            return;
        }

        case 6:
        {
            ADMUX = (ADMUX & 0xF0) | 0x07;
            ADC_data.ADC6 = (uint8_t)(ADC_acc);
            return;
        }

        case 7:
        {
            ADMUX = (ADMUX & 0xF0) | 0x00;
            ADC_data.ADC7 = (uint8_t)(ADC_acc);
            return;
        }
        default:
        { // if something goes wrong - switching to Channel 0
            ADMUX = (ADMUX & 0xF0) | 0x00;
        }
        }
    }
}

static void pins_used_init(void)
{
    DDRB |= (1 << PB1);                    // servo signal
    DDRD &= ~((1 << PD2) | (1 << PD3));    // echo inputs
    DDRB |= (1 << PB3) | (1 << PB5);       // trig outputs
    DDRD |= (1 << PD6) | (1 << PD5);       // fan PWM outputs
    PORTB &= ~((1 << PB3) | (1 << PB5));   // trigs low
}

// ---------------- behaviour helpers ----------------
//opening now


static uint8_t opening_now(float d0, float d1)
{
    if (cooldown_active)
    {
        uint16_t now;
        ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { now = time; }
        if ((uint16_t)(now - cooldown_start) < COOLDOWN_TICKS)
            return 0;
        cooldown_active = 0;
    }

    if (d0 < 5.0f || d0 > 400.0f) return 0;
    if (d1 < 5.0f || d1 > 400.0f) return 0;

    if (fabsf(d0 - d1) > 20.0f) return 1;

    return 0;
}

// reads the front IR sensor (A6) and returns cm, kept inside its real 10-80 cm range
static float read_ir_cm(void)
{
    uint8_t raw = ADC_data.ADC6;              // 0..255, filled in by the ADC interrupt
    float v = raw * 3.09 / 256.0f;         // convert to volts
    if (v < 0.35f) return 80.0f;              // very low voltage = nothing within 80 cm
    float d = 29.988f * powf(v, -1.173f);     // your sensor's formula
    if (d > 80.0f) d = 80.0f;
    if (d < 10.0f) d = 10.0f;
    return d;
}

// cut fans immediately, centre rudder, let the craft stop
static void start_turn(void)
{
    OCR0A = 0;                             // lift off FIRST
    OCR0B = 0;                             // thrust off
    OCR1A = (uint16_t)SERVO_CENTER_OCR;
    uart_text(" TURN\r\n");
    _delay_ms(1000);                       // fan spins down, skirt drags, craft stops
}

// one gyro read: updates turn rate (deg/s) and heading (deg)
static void gyro_update(mpu6050_sample_t *s, float bias_z, float *gz_rate, float *yaw)
{
    if (mpu6050_read(s))
    {
        *gz_rate = ((float)s->gz - bias_z) / GYRO_LSB;
        *yaw += *gz_rate * SAMPLE_PERIOD_S;
    }
}

// decides where the rudder points while driving
static void stabilize(float d0, float d1, float *yaw, float gz_rate)
{
    float steer = KP_YAW * (*yaw) + KD_YAW * gz_rate;

    if (d0 < WALL_VIEW_CM && d1 < WALL_VIEW_CM)
        steer = steer + KW_WALL * (d0 - d1);

    if (d0 < WALL_MIN_CM)
        steer = steer - WALL_K * (WALL_MIN_CM - d0);
    else if (d1 < WALL_MIN_CM)
        steer = steer + WALL_K * (WALL_MIN_CM - d1);

    float ocr = SERVO_CENTER_OCR + steer;
    if (ocr < SERVO_MIN_OCR) ocr = SERVO_MIN_OCR;
    if (ocr > SERVO_MAX_OCR) ocr = SERVO_MAX_OCR;
    OCR1A = (uint16_t)ocr;
}

// ---------------- main ----------------
int main(void)
{
    uart_init();
    timer1_init();
    timer0_init();
    adc_init(0, 1);
    int_init();
    pins_used_init();
    sei();

    _delay_ms(150);

    uart_text("\r\nENGR290 hovercraft\r\n");
    if (!mpu6050_init())
    {
        uart_text("ERROR: MPU6050 not detected. Check SDA A4, SCL A5, power and GND.\r\n");
        while (1) { _delay_ms(500); }
    }
    uart_text("MPU6050 detected. Keep stationary during gyro calibration...\r\n");

    int32_t sz = 0;
    mpu6050_sample_t s;
    for (uint16_t i = 0; i < 200; ++i)
    {
        if (!mpu6050_read(&s))
        {
            uart_text("ERROR: I2C read failed during calibration.\r\n");
            while (1) { _delay_ms(500); }
        }
        sz += s.gz;
        _delay_ms(10);
    }
    float bias_z = (float)sz / 200.0f;
    uart_text("Calibration done.\r\n");

    float yaw = 0.0f;
    float gz_rate = 0.0f;
    float distanceSens0 = 0.0f;
    float distanceSens1 = 0.0f;
    


    craft_state state = SEARCH;

    while (1)
    {
        switch (state)
        {
        case SEARCH:

            /*
            if(read_ir_cm() < 40.0f)
            {
                OCR0A = 0;                             // lift off FIRST
                OCR0B = 0;                             // thrust off
                _delay_ms(2000);                       // fan spins down, skirt drags, craft stops
            }
            */

            PULSE_data.finished = 0;
            PULSE_data.finished2 = 0;

            OCR0A = LIFT_ON;
            OCR0B = CRUISE_THRUST;
            //OCR1A = (uint16_t)SERVO_CENTER_OCR;

            // ---- sensor 0 ----
            PORTB |= (1 << PB3);
            _delay_us(10);
            PORTB &= ~(1 << PB3);
            while (!PULSE_data.finished) { }
            distanceSens0 = PULSE_data.pulse0 * CM_PER_TICK;

            
            // 2 gyro reads (~40 ms): heading update + time for echo 0 to die out
            for (uint8_t i = 0; i < 2; i++)
            {
                gyro_update(&s, bias_z, &gz_rate, &yaw);
                _delay_ms(20);
            }

            // ---- sensor 1 ----
            PORTB |= (1 << PB5);
            _delay_us(10);
            PORTB &= ~(1 << PB5);
            while (!PULSE_data.finished2) { }
            distanceSens1 = PULSE_data.pulse1 * CM_PER_TICK;

            if (opening_now(distanceSens0, distanceSens1))
            {
                start_turn();
                yaw = 0.0f;
                gz_rate = 0.0f;
                state = ROTATE;
                //state = PUSH;
                break;
            }

            // ---- stabilizing ----
            stabilize(distanceSens0, distanceSens1, &yaw, gz_rate);

            uart_float("S0:", distanceSens0);
            uart_float(" S1:", distanceSens1);
            uart_float(" yaw:", yaw);
            uart_text(cooldown_active ? " cd\r\n" : "\r\n");

            // 1 gyro read (~20 ms): lets echo 1 die out before the next sensor 0 ping
            gyro_update(&s, bias_z, &gz_rate, &yaw);
            _delay_ms(20);
            break;

        case ROTATE:
            
            if(distanceSens0 < distanceSens1)
            {
                turned_left = 1;
                turned_right = 0;
                OCR1A = (uint16_t)SERVO_MIN_OCR;   // rudder left
            }
            else
            {
                turned_left = 0;
                turned_right = 1;
                OCR1A = (uint16_t)SERVO_MAX_OCR;   // rudder right
            }
            OCR0A = LIFT_ON;
            OCR0B = ROTATE_THRUST;

            {
                uint16_t t0, elapsed;
                ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { t0 = time; }
                while (fabsf(yaw) < 60.0f)
                {
                    gyro_update(&s, bias_z, &gz_rate, &yaw);
                    _delay_ms(20);
                    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { elapsed = time - t0; }
                    if (elapsed > 350) { uart_text("ROTATE timeout\r\n"); break; }   // 5 s max
                }
            }

            OCR1A = (uint16_t)SERVO_CENTER_OCR;   // rudder straight
            yaw = 0.0f;                           // new heading = straight
            gz_rate = 0.0f;  // no stale turn rate into the stabilizer
            _delay_ms(200);
            state = PUSH;
            break;

            
        case PUSH:
            // drive out of the corner into the opening, holding the new heading
            OCR0A = LIFT_ON;
            OCR0B = PUSH_THRUST;
            for (uint8_t i = 0; i < PUSH_STEPS; i++)
            {
                if(turned_left)
                {
                    OCR1A = (uint16_t)SERVO_CENTER_OCR + 40;   // rudder left
                }
                else if(turned_right)
                {
                    OCR1A = (uint16_t)SERVO_CENTER_OCR - 10;   // rudder right
                }
                
                _delay_ms(20);
            }
            OCR0B = CRUISE_THRUST;  

            ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { cooldown_start = time; }
            cooldown_active = 1;                  // ignore openings for a bit after the push
            yaw = 0.0f;                           // new heading = straight
            gz_rate = 0.0f;  // no stale turn rate into the stabilizer
            state = SEARCH;
            break;
            
           
        }
    }
}