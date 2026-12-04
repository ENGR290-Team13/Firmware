#define F_CPU 16000000UL
#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <math.h>
#include "mpu6050.h"

#define BAUD 9600UL
#define UBRR_VALUE (F_CPU / (16UL * BAUD) - 1UL)
#define SAMPLE_PERIOD_S 0.020f
#define RAD_TO_DEG 57.2957795f
#define PWM_TOP 5000

typedef enum
{
    SEARCH,
    ROTATE,
    PUSH
} craft_state;

volatile struct
{
    uint8_t sample : 1;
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

static void uart_init(void)
{
    UBRR0H = (uint8_t)(UBRR_VALUE >> 8);
    UBRR0L = (uint8_t)UBRR_VALUE;
    UCSR0B = (1u << TXEN0);
    UCSR0C = (1u << UCSZ01) | (1u << UCSZ00);
}
static void uart_char(char c)
{
    while (!(UCSR0A & (1u << UDRE0)))
    {
    }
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

void timer0_init () { 
// ======= PWM2 and D4 control (8-bit timer0) ===================
  TCCR0A|=(1<<COM0A1)|(1<<COM0B1); //Clear on Compare Match when up-counting. Set on Compare Match when down-counting.  
  TCCR0A|=(1<<WGM00);  //PWM, Phase Correct            
  OCR0A=0; 
  OCR0B=0; 
  TCCR0B|=((1<<CS01)|(1<<CS00)); 
}

static void timer1_init(void) //fast pwm mode 14 for 50hz 
{
    TCCR1A = (1 << COM1A1) | (1 << WGM11);                              
    TCCR1B = (1 << WGM13) | (1 << WGM12) | (1 << CS11) | (1 << CS10);   
    ICR1   = PWM_TOP - 1;                                               
    TIMSK1 |= (1 << ICIE1);                                             
    OCR1A  = 2 * Servo_angle[150];                                      
}
void int_init()
{
    EICRA |= (1 << ISC00);

    EICRA |= (1 << ISC10);
    EIMSK |= (1 << INT0) | (1 << INT1);
}
static volatile uint16_t time, delay_ms;

ISR(TIMER1_CAPT_vect)
{ // system tick: 50Hz, 20ms
    time++;
    delay_ms += 20;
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
    uint16_t finished; // added flag to be able to track when the ECHO pulse has completed
    uint16_t finished2;
} PULSE_data;

ISR(INT0_vect)
{ // timing capture for US sensor
    if (PIND & (1 << PD2))
    { // raising edge IRQ - start of pulse
        flags.T1_ovf0 = 0;
        PULSE_data.t_start0 = TCNT1; // There is no need to disable global interrupts as they are already disabled while and ISR is being executed.
    }
    if (!(PIND & (1 << PD2)))
    { // falling edge IRQ - end of pulse
        PULSE_data.t_end0 = TCNT1;
        if (flags.T1_ovf0 == 1)
            PULSE_data.pulse0 = PWM_TOP - PULSE_data.t_start0 + PULSE_data.t_end0; // one ovf
        else if (flags.T1_ovf0 == 2)
            PULSE_data.pulse0 = PWM_TOP - PULSE_data.t_start0 + PULSE_data.t_end0 + PWM_TOP; // two ovfs
        else if (flags.T1_ovf0 == 0)
            PULSE_data.pulse0 = PULSE_data.t_end0 - PULSE_data.t_start0; // no ovf
        else
            PULSE_data.pulse0 = 0xFFFF; // something went wrong

        PULSE_data.finished = 1;
    }
}
ISR(INT1_vect)
{ // timing capture for US sensor 1
    if (PIND & (1 << PD3))
    { // rising edge - start of pulse
        flags.T1_ovf1 = 0;
        PULSE_data.t_start1 = TCNT1;
    }
    if (!(PIND & (1 << PD3)))
    { // falling edge - end of pulse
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
    DDRB |= (1 << PB1);                 // Signal Pin used for Servo Motor
    DDRD &= ~((1 << PD2) | (1 << PD3)); // echos
    DDRB |= (1 << PB3) | (1 << PB5);    // trigs

    DDRD |= (1 << PD6) | (1 << PD5);

    PORTB &= ~((1 << PB3) | (1 << PB5)); // trig
    //PORTD &= ~((1 << PD6) | (1 << PD5)); // fans
}

int main(void)
{

    uart_init();
    timer1_init();
    timer0_init();
    int_init();
    pins_used_init();

    sei();

    _delay_ms(150);
    
    uart_text("\r\nENGR290 MPU6050 test\r\n");
    if (!mpu6050_init())
    {
        uart_text("ERROR: MPU6050 not detected. Check SDA A4, SCL A5, power and GND.\r\n");
        while (1)
        {
            _delay_ms(500);
        }
    }
    uart_text("MPU6050 detected. Keep stationary during gyro calibration...\r\n");
    
    int32_t sz = 0;
    mpu6050_sample_t s;
    for (uint16_t i = 0; i < 200; ++i)
    {
        if (!mpu6050_read(&s))
        {
            uart_text("ERROR: I2C read failed during calibration.\r\n");
            while (1)
            {
                _delay_ms(500);
            }
        }
        sz += s.gz;
        _delay_ms(10);
    }
    
    float bias_z = (float)sz / 200.0f;
    
    float yaw = 0.0f;
    uart_text("Calibration done.");

    float distanceSens0 = 0.0f;
    float distanceSens1 = 0.0f;
    uint8_t correct_count = 0;
    uint16_t Servo_Response = 0;
    
    craft_state state = SEARCH;

    while (1)
    {
        switch (state)
        {
        case SEARCH:

            PULSE_data.finished = 0;
            PULSE_data.finished2 = 0;

            //PORTD |= (1 << PD6) | (1<<PD5); // fans on

            OCR0B = 220;
            OCR0A = 255;

            PORTB |= (1 << PB3);
            _delay_us(10);
            PORTB &= ~(1 << PB3);

            while (!PULSE_data.finished)
            {
                _delay_us(10);
            }

            if (PULSE_data.finished)
            {
                distanceSens0 = (((float)PULSE_data.pulse0 * 4.0f) / 1000000.0f) * 34300.0f / 2.0f;
            }

            for(int i = 0; i < 3; i++){
            if (!mpu6050_read(&s))
                {
                    uart_text("ERROR: MPU6050 read failed.\r\n");
                    _delay_ms(100);
                    continue;
                }

                float gz = ((float)s.gz - bias_z) / 65.5f;
                yaw += gz * SAMPLE_PERIOD_S;

                _delay_ms(20);
            }

            PORTB |= (1 << PB5);
            _delay_us(10);
            PORTB &= ~(1 << PB5);

            while (!PULSE_data.finished2)
            {
                _delay_us(10);
            }

            if (PULSE_data.finished2)
            {
                distanceSens1 = (((float)PULSE_data.pulse1 * 4.0f) / 1000000.0f) * 34300.0f / 2.0f;
            }

            float r = 150.0f;                       
            if (fabsf(yaw) > 5.0f)
            r = 150.0f + (127.0f / 90.0f) * yaw;
            if (r < 0.0f)   r = 0.0f;
            if (r > 255.0f) r = 255.0f;
            Servo_Response = (uint16_t)r;
    
            OCR1A = 2 * Servo_angle[Servo_Response];

            uint8_t valid = distanceSens0 > 10.0f && distanceSens0 < 400.0f &&
                distanceSens1 > 10.0f && distanceSens1 < 400.0f;

            

            if (valid && fabsf(distanceSens0 - distanceSens1) > 30.0f)
            {
                OCR0B = 0;                       // thrust off
                OCR0A = 0;                       // lift off -> skirt drags, spin stops
                OCR1A = 2 * Servo_angle[150];
                yaw = 0.0f;
                _delay_ms(300);
                state = ROTATE;
            }

            uart_text("\r\n");

            for(int i = 0; i < 3; i++){
            if (!mpu6050_read(&s))
                {
                    uart_text("ERROR: MPU6050 read failed.\r\n");
                    _delay_ms(100);
                    continue;
                }

                float gz = ((float)s.gz - bias_z) / 65.5f;
                yaw += gz * SAMPLE_PERIOD_S;

                _delay_ms(20);
            }
            
            break;
        case ROTATE:

            if (distanceSens0 < distanceSens1)
            {
                OCR1A = 2 * Servo_angle[0];
            }
            else
            {
                OCR1A = 2 * Servo_angle[255];
            }

            OCR0A = 255;
            OCR0B = 255;

            while (fabsf(yaw) < 95)
            {
                if (!mpu6050_read(&s))
                {
                    uart_text("ERROR: MPU6050 read failed.\r\n");
                    _delay_ms(100);
                    continue;
                }

                float gz = ((float)s.gz - bias_z) / 65.5f;
                yaw += gz * SAMPLE_PERIOD_S;

                _delay_ms(20);
            }

            OCR1A = 2 * Servo_angle[150];   // rudder straight
            OCR0B = 200;                    // cruise thrust (same as SEARCH)
            yaw = 0.0f;                     // new heading = straight
            state = SEARCH;
            break;
        
        }
    }
}
