// Libraries
#include <avr/io.h>
#include <avr/sleep.h>
#include <avr/interrupt.h>

// Frequency check, must be 9.6MHz
#if F_CPU != 9600000L
#   error ATtiny13A should be configured to run at 9.6MHz, otherwise PWM won't work!
#endif

// Pinout
#define RECV_PIN   1
#define MOTION_PIN 2
#define R_PIN 0
#define G_PIN 3
#define B_PIN 4

// Timing configuration
#define TICKS_PER_SECOND 37500 // Number of max timer overflow interrupts per second
#define TICKS_PER_BAUD   6     // Number of max timer overflow interrupts per ~160 us

typedef enum state
{
    STATE_IDLE,
    STATE_WORK,
    STATE_RECV
} state_t;
volatile state_t State = STATE_IDLE; // Global device state

// Settings
volatile uint8_t Duration = 1;
volatile uint8_t R = 255;
volatile uint8_t G = 255;
volatile uint8_t B = 255;

// Counters
volatile uint8_t  phase = 0;
volatile uint16_t counter = 0;
volatile uint16_t time = 0;

// Timer
/**
 * @brief Clears internal timer
 */
void clear_timer()
{
    TCNT0 = 0;
}
/**
 * @brief Enables internal timer interrupts and sets sleep mode to SLEEP_MODE_IDLE
 */
void enable_timer()
{
    TCNT0 = 0;
    TIMSK0 |= (1 << TOIE0);
    set_sleep_mode(SLEEP_MODE_IDLE);
}
/**
 * @brief Disables internal timer interrupts and sets sleep mode to SLEEP_MODE_PWR_DOWN
 */
void disable_timer()
{
    TIMSK0 &= ~(1 << TOIE0);
    set_sleep_mode(SLEEP_MODE_PWR_DOWN);
}

// LED
/**
 * @brief Clears R_PIN (0), G_PIN (3) an B_PIN (4) bits in PORTB (which turns the led off)
 */
void led_off()
{
    PORTB &= ~((1 << R_PIN) | (1 << G_PIN) | (1 << B_PIN));
}

// Sensor
/**
 * @brief Enables interrupt on MOTION_PIN (PCINT2)
 */
void enable_sensor()
{
    PCMSK |= (1 << PCINT2);
}
/**
 * @brief Disables interrupt on MOTION_PIN (PCINT2)
 */
void disable_sensor()
{
    PCMSK &= ~(1 << PCINT2);
}

// Receiver
/**
 * @brief Enables interrupt on RECV_PIN (PCINT1)
 */
void enable_recv()
{
    PCMSK |= (1 << PCINT1);
}
/**
 * @brief Disables interrupt on RECV_PIN (PCINT1)
 */
void disable_recv()
{
    PCMSK &= ~(1 << PCINT1);
}

// Settings
/**
 * @brief Sets every setting parameter to 0
 */
void clear_settings()
{
    Duration = R = G = B = 0;
}
/**
 * @brief Sets every counter to 0
 */
void clear_counters()
{
    phase = 0;
    counter = time = 0;
}

/**
 * @brief Safely changes current state to the new one
 * @param state State to switch to
 */
void switch_state(state_t state)
{
    cli();

    switch(State)
    {
    case STATE_IDLE:
        switch(state)
        {
        case STATE_WORK:
            enable_timer();
            disable_recv();

            clear_counters();
            break;
        case STATE_RECV:
            enable_timer();
            disable_sensor();
            led_off();

            clear_counters();
            clear_settings();
            break;
        default:
            return;
        }
        break;
    case STATE_WORK:
        switch(state)
        {
        case STATE_IDLE:
            disable_timer();
            enable_recv();
            led_off();
            break;
        case STATE_WORK:
            clear_counters();
            break;
        case STATE_RECV:
            disable_sensor();
            enable_recv();
            led_off();
            clear_timer();

            clear_counters();
            clear_counters();
            break;
        default:
            return;
        }
        break;
    case STATE_RECV:
        switch(state)
        {
        case STATE_IDLE:
            disable_timer();
            enable_sensor();
            led_off();
            break;
        case STATE_WORK:
            enable_sensor();
            
            clear_counters();
            break;
        default:
            return;
        }
        break;
    default:
        return;
    }
    State = state;

    sei();
}

// Interrupt Service Routine for Timer Overflow
ISR(TIM0_OVF_vect)
{
    switch(State)
    {
    case STATE_WORK:
        ++phase;

        if(phase >= R)
            PORTB &= ~(1 << R_PIN);
        else
            PORTB |= (1 << R_PIN);

        if(phase >= G)
            PORTB &= ~(1 << G_PIN);
        else
            PORTB |= (1 << G_PIN);

        if(phase >= B)
            PORTB &= ~(1 << B_PIN);
        else
            PORTB |= (1 << B_PIN);

        if(++counter >= TICKS_PER_SECOND)
        {
            counter = 0;
            if(++time >= Duration)
                switch_state(STATE_IDLE);
        }
        break;
    case STATE_RECV:
        if(++time >= TICKS_PER_BAUD)
        {
            time = 0;

            if(PINB & (1 << RECV_PIN))
            {
                switch(phase)
                {
                case 0:
                    Duration |= (uint8_t)(1 << counter);
                    break;
                case 1:
                    R |= (uint8_t)(1 << counter);
                    break;
                case 2:
                    G |= (uint8_t)(1 << counter);
                    break;
                case 3:
                    B |= (uint8_t)(1 << counter);
                    break;
                }
            }
            
            if(++counter >= 8)
            {
                counter = 0;
                if(++phase >= 4)
                    switch_state(STATE_WORK);
            }                
        }
        break;
    default:
        break;
    }
}

// Interrupt Service Routine for Pin Change Interrupt
ISR(PCINT0_vect)
{
    if(State != STATE_RECV)
    {
        if(!(PINB & (1 << RECV_PIN)))
        {
            switch_state(STATE_RECV);
            return;
        }

        if((PINB & (1 << MOTION_PIN)))
        {
            switch_state(STATE_WORK);
            return;
        }
    }
}

/**
 * @brief Initializes hardware components
 */
void setup()
{
    // Pins
    DDRB = (1 << R_PIN) | (1 << G_PIN) | (1 << B_PIN);
    PORTB = 0;

    // Timer
    TCNT0 = 0;
    TCCR0A = 0;
    TCCR0B = (1 << CS00);
    TIMSK0 = 0;
    
    // Interrupts
    PCMSK = (1 << PCINT2) | (1 << PCINT1);
    GIMSK |= (1 << PCIE);
    sei();

    // Sleep
    set_sleep_mode(SLEEP_MODE_PWR_DOWN);
}

int main()
{
    setup();
    while(1) { sleep_mode(); }
    return 0;
}