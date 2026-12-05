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
#define ADC_sample_max 4

#define FRONT_CLEAR_CM  40.0f   // IR farther than this = path ahead is open, go straight
#define SIDE_MARGIN_CM  10.0f   // one side must be this much more open to turn toward it
#define CONFIRM_COUNT   2       // readings in a row needed before changing direction


volatile struct
{
    uint8_t sample : 1;
    uint8_t T1_ovf0 : 2;
    uint8_t T1_ovf1 : 2;
} flags;

static volatile struct
{
    uint8_t ADC0;
    uint8_t ADC1;
    uint8_t ADC2;
    uint8_t ADC3;
    uint8_t ADC6;
    uint8_t ADC7;
} ADC_data;

static volatile uint16_t time, delay_ms, ADC_acc, ADC_sample;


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
    adc_init(0, 1);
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
    uint8_t current = 2;        // 0 = toward sensor 0, 1 = toward sensor 1, 2 = straight
    uint8_t pending = 2;
    uint8_t pending_count = 0;
    

    while (1)
    {
            //OCR1A = 2 * Servo_angle[150];
        
            PULSE_data.finished = 0;
            PULSE_data.finished2 = 0;

            //PORTD |= (1 << PD6) | (1<<PD5); // fans on

            OCR0B = 225;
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

            float Vout = ADC_data.ADC6 * 3.09 / 256.0f;
            float distance_IR;
            if (Vout < 0.35f)
                distance_IR = 80.0f;                          
            else
                distance_IR = 29.988f * powf(Vout, -1.173f);
            if (distance_IR > 80.0f) distance_IR = 80.0f;
            if (distance_IR < 10.0f) distance_IR = 10.0f;

            float d0 = distanceSens0 > 80.0f ? 80.0f : distanceSens0;
            float d1 = distanceSens1 > 80.0f ? 80.0f : distanceSens1;
            uint8_t valid = distanceSens0 > 2.0f && distanceSens1 > 2.0f;   // skip bad echoes

            if (valid)
            {
                uint8_t want;
                if (distance_IR >= FRONT_CLEAR_CM)  want = 2;        // front open: straight
                else if (d0 > d1 + SIDE_MARGIN_CM)  want = 0;        // sensor 0 side clearly more open
                else if (d1 > d0 + SIDE_MARGIN_CM)  want = 1;        // sensor 1 side clearly more open
                else                                want = current;  // too close to call: keep going

                // only change direction after CONFIRM_COUNT readings agree
                if (want == current)
                    pending_count = 0;
                else if (want == pending)
                {
                    if (++pending_count >= CONFIRM_COUNT) { current = want; pending_count = 0; }
                }
                else
                {
                    pending = want;
                    pending_count = 1;
                }

                switch (current)
                {
                    case 0: Servo_Response = 230; break;
                    case 1: Servo_Response = 70;  break;
                    case 2: Servo_Response = 150; break;
                }
                OCR1A = 2 * Servo_angle[Servo_Response];
            }
                
                
            
                    
        }
    }


