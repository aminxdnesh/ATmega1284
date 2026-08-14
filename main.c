#define F_CPU 16000000UL

#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/wdt.h>
#include <avr/eeprom.h>
#include <stdint.h>

void hardware_init(void);
void sensors_init(void);
void control_init(void);
void protocol_init(void);

void sensors_task(void);
void control_task(void);
void protocol_task(void);

volatile uint32_t system_ms = 0;

uint8_t relay_state = 0;
uint8_t mosfet_state = 0;

uint8_t system_mode = 0;
uint32_t fault_flags = 0;

uint16_t adc_values[5];

int16_t temperature1 = 0;
int16_t temperature2 = 0;
int16_t temperature3 = 0;

uint16_t light_value = 0;
uint16_t setpoint = 250;

uint16_t humidity = 0;
int32_t pressure = 0;

uint8_t rtc_second = 0;
uint8_t rtc_minute = 0;
uint8_t rtc_hour = 0;
uint8_t rtc_day = 1;
uint8_t rtc_month = 1;
uint8_t rtc_year = 26;

uint8_t EEMEM ee_mode = 0;
uint16_t EEMEM ee_setpoint = 250;

ISR(TIMER1_COMPA_vect)
{
    system_ms++;
}

uint32_t millis(void)
{
    uint32_t value;

    cli();
    value = system_ms;
    sei();

    return value;
}

int main(void)
{
    uint32_t last_sensor = 0;
    uint32_t last_control = 0;
    uint32_t last_protocol = 0;

    MCUSR = 0;
    wdt_disable();

    hardware_init();
    sensors_init();
    control_init();
    protocol_init();

    sei();

    while (1)
    {
        uint32_t now = millis();

        if ((now - last_sensor) >= 100)
        {
            last_sensor = now;
            sensors_task();
        }

        if ((now - last_control) >= 50)
        {
            last_control = now;
            control_task();
        }

        if ((now - last_protocol) >= 10)
        {
            last_protocol = now;
            protocol_task();
        }

        wdt_reset();
    }

    return 0;
}