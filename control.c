#include <avr/io.h>
#include <avr/eeprom.h>
#include <stdint.h>

extern volatile uint32_t system_ms;

extern uint8_t relay_state;
extern uint8_t mosfet_state;

extern uint8_t system_mode;
extern uint32_t fault_flags;

extern int16_t temperature1;
extern int16_t temperature2;
extern int16_t temperature3;

extern uint16_t humidity;
extern int32_t pressure;

extern uint16_t setpoint;

extern uint8_t EEMEM ee_mode;
extern uint16_t EEMEM ee_setpoint;

#define MODE_OFF       0
#define MODE_NORMAL    1
#define MODE_HEATING   2
#define MODE_COOLING   3
#define MODE_FAULT     4

#define FAULT_OVER_TEMP       0x00000001UL
#define FAULT_LOW_TEMP        0x00000002UL
#define FAULT_HIGH_HUMIDITY   0x00000004UL
#define FAULT_EXTERNAL        0x00000008UL
#define FAULT_SENSOR          0x00000010UL

#define RELAY_HEATER          0
#define RELAY_COOLER          1
#define RELAY_FAN             2
#define RELAY_LIGHT           3

#define MOSFET_1              0
#define MOSFET_2              1
#define MOSFET_3              2
#define MOSFET_4              3

void control_init(void)
{
    uint8_t stored_mode;
    uint16_t stored_setpoint;

    stored_mode = eeprom_read_byte(&ee_mode);
    stored_setpoint = eeprom_read_word(&ee_setpoint);

    if (stored_mode <= MODE_FAULT)
        system_mode = stored_mode;
    else
        system_mode = MODE_NORMAL;

    if (stored_setpoint >= 50 &&
        stored_setpoint <= 400)
    {
        setpoint = stored_setpoint;
    }
    else
    {
        setpoint = 250;
    }

    PORTA = 0;

    relay_state = 0;
    mosfet_state = 0;
}

static void relay_set(uint8_t channel, uint8_t state)
{
    if (channel > 3)
        return;

    if (state)
    {
        PORTA |= (1 << channel);
        relay_state |= (1 << channel);
    }
    else
    {
        PORTA &= ~(1 << channel);
        relay_state &= ~(1 << channel);
    }
}

static void mosfet_set(uint8_t channel, uint8_t state)
{
    uint8_t pin;

    if (channel > 3)
        return;

    pin = channel + 4;

    if (state)
    {
        PORTA |= (1 << pin);
        mosfet_state |= (1 << channel);
    }
    else
    {
        PORTA &= ~(1 << pin);
        mosfet_state &= ~(1 << channel);
    }
}

void control_all_off(void)
{
    PORTA = 0;

    relay_state = 0;
    mosfet_state = 0;
}

static void check_faults(void)
{
    fault_flags &= ~(
        FAULT_OVER_TEMP |
        FAULT_LOW_TEMP |
        FAULT_HIGH_HUMIDITY |
        FAULT_EXTERNAL |
        FAULT_SENSOR
    );

    if (temperature1 > 600)
        fault_flags |= FAULT_OVER_TEMP;

    if (temperature1 < -100)
        fault_flags |= FAULT_LOW_TEMP;

    if (humidity > 900)
        fault_flags |= FAULT_HIGH_HUMIDITY;

    if (!(PIND & (1 << PD2)))
        fault_flags |= FAULT_EXTERNAL;

    if (temperature1 == 0 &&
        temperature2 == 0 &&
        temperature3 == 0)
    {
        fault_flags |= FAULT_SENSOR;
    }

    if (fault_flags)
        system_mode = MODE_FAULT;
}

static void normal_control(void)
{
    int16_t average;

    average =
        (temperature1 +
         temperature2 +
         temperature3) / 3;

    if (average < ((int16_t)setpoint - 5))
    {
        system_mode = MODE_HEATING;

        relay_set(RELAY_HEATER, 1);
        relay_set(RELAY_COOLER, 0);
        relay_set(RELAY_FAN, 1);
    }
    else if (average > ((int16_t)setpoint + 5))
    {
        system_mode = MODE_COOLING;

        relay_set(RELAY_HEATER, 0);
        relay_set(RELAY_COOLER, 1);
        relay_set(RELAY_FAN, 1);
    }
    else
    {
        system_mode = MODE_NORMAL;

        relay_set(RELAY_HEATER, 0);
        relay_set(RELAY_COOLER, 0);
        relay_set(RELAY_FAN, 1);
    }

    if (humidity > 700)
        mosfet_set(MOSFET_1, 1);
    else
        mosfet_set(MOSFET_1, 0);

    if (system_mode != MODE_FAULT)
        mosfet_set(MOSFET_2, 0);
}

void control_task(void)
{
    check_faults();

    if (fault_flags)
    {
        control_all_off();
        system_mode = MODE_FAULT;
        return;
    }

    if (system_mode == MODE_OFF)
    {
        control_all_off();
        return;
    }

    if (system_mode == MODE_FAULT)
    {
        control_all_off();
        return;
    }

    normal_control();
}

void control_set_mode(uint8_t mode)
{
    if (mode > MODE_FAULT)
        return;

    if (mode == MODE_FAULT)
    {
        system_mode = MODE_FAULT;
        control_all_off();
        return;
    }

    system_mode = mode;
}

void control_set_setpoint(uint16_t value)
{
    if (value < 50)
        value = 50;

    if (value > 400)
        value = 400;

    setpoint = value;
}

void control_save_config(void)
{
    eeprom_update_byte(
        &ee_mode,
        system_mode
    );

    eeprom_update_word(
        &ee_setpoint,
        setpoint
    );
}

void control_clear_faults(void)
{
    fault_flags = 0;

    if (system_mode == MODE_FAULT)
        system_mode = MODE_NORMAL;
}