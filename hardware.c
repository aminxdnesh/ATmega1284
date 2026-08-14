#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/wdt.h>
#include <util/delay.h>
#include <stdint.h>

extern volatile uint32_t system_ms;

void uart_init(uint32_t baud);
void uart_putc(char c);
void uart_puts(const char *s);
uint8_t uart_available(void);
char uart_getc(void);

uint8_t i2c_start(uint8_t address);
void i2c_stop(void);
uint8_t i2c_write(uint8_t data);
uint8_t i2c_read_ack(void);
uint8_t i2c_read_nack(void);

void spi_init(void);
uint8_t spi_transfer(uint8_t data);

void adc_init(void);
uint16_t adc_read(uint8_t channel);

void hardware_init(void)
{
    DDRD |= (1 << PD0) | (1 << PD1);

    PORTD |= (1 << PD2);

    DDRA = 0xFF;
    PORTA = 0x00;

    DDRC &= ~(
        (1 << PC2) |
        (1 << PC3) |
        (1 << PC4) |
        (1 << PC5)
    );

    PORTC |=
        (1 << PC2) |
        (1 << PC3) |
        (1 << PC4) |
        (1 << PC5);

    DDRC |= (1 << PC0) | (1 << PC1);

    PORTC |= (1 << PC0) | (1 << PC1);

    DDRB |=
        (1 << PB4) |
        (1 << PB5) |
        (1 << PB7);

    DDRB &= ~(1 << PB6);

    PORTB |= (1 << PB4);

    adc_init();

    uart_init(115200);

    spi_init();

    TCCR1A = 0;
    TCCR1B = 0;

    TCCR1B |= (1 << WGM12);
    TCCR1B |= (1 << CS11) | (1 << CS10);

    OCR1A = 249;

    TIMSK1 |= (1 << OCIE1A);

    sei();

    wdt_enable(WDTO_2S);
}

void adc_init(void)
{
    ADMUX =
        (1 << REFS0);

    ADCSRA =
        (1 << ADEN) |
        (1 << ADPS2) |
        (1 << ADPS1) |
        (1 << ADPS0);
}

uint16_t adc_read(uint8_t channel)
{
    channel &= 0x07;

    ADMUX =
        (ADMUX & 0xE0) |
        channel;

    ADCSRA |= (1 << ADSC);

    while (ADCSRA & (1 << ADSC))
    {
    }

    return ADC;
}

void uart_init(uint32_t baud)
{
    uint16_t ubrr;

    ubrr = (uint16_t)((F_CPU / (16UL * baud)) - 1);

    UBRR0H = (uint8_t)(ubrr >> 8);
    UBRR0L = (uint8_t)ubrr;

    UCSR0A = 0;

    UCSR0B =
        (1 << RXEN0) |
        (1 << TXEN0);

    UCSR0C =
        (1 << UCSZ01) |
        (1 << UCSZ00);
}

void uart_putc(char c)
{
    while (!(UCSR0A & (1 << UDRE0)))
    {
    }

    UDR0 = c;
}

void uart_puts(const char *s)
{
    while (*s)
    {
        uart_putc(*s++);
    }
}

uint8_t uart_available(void)
{
    return (UCSR0A & (1 << RXC0)) != 0;
}

char uart_getc(void)
{
    while (!uart_available())
    {
    }

    return UDR0;
}

void spi_init(void)
{
    DDRB |=
        (1 << PB4) |
        (1 << PB5) |
        (1 << PB7);

    DDRB &= ~(1 << PB6);

    SPCR =
        (1 << SPE) |
        (1 << MSTR) |
        (1 << SPR0);

    SPSR = 0;
}

uint8_t spi_transfer(uint8_t data)
{
    SPDR = data;

    while (!(SPSR & (1 << SPIF)))
    {
    }

    return SPDR;
}

static uint8_t twi_wait(void)
{
    uint16_t timeout = 0;

    while (!(TWCR & (1 << TWINT)))
    {
        timeout++;

        if (timeout > 60000)
            return 0;
    }

    return 1;
}

void i2c_init(void)
{
    TWSR = 0;
    TWBR = 72;
    TWCR = (1 << TWEN);
}

uint8_t i2c_start(uint8_t address)
{
    TWCR =
        (1 << TWINT) |
        (1 << TWSTA) |
        (1 << TWEN);

    if (!twi_wait())
        return 0;

    TWDR = address;

    TWCR =
        (1 << TWINT) |
        (1 << TWEN);

    if (!twi_wait())
        return 0;

    if ((TWSR & 0xF8) != 0x18 &&
        (TWSR & 0xF8) != 0x40)
    {
        return 0;
    }

    return 1;
}

void i2c_stop(void)
{
    TWCR =
        (1 << TWINT) |
        (1 << TWEN) |
        (1 << TWSTO);

    _delay_us(10);
}

uint8_t i2c_write(uint8_t data)
{
    TWDR = data;

    TWCR =
        (1 << TWINT) |
        (1 << TWEN);

    if (!twi_wait())
        return 0;

    if ((TWSR & 0xF8) != 0x28)
        return 0;

    return 1;
}

uint8_t i2c_read_ack(void)
{
    TWCR =
        (1 << TWINT) |
        (1 << TWEN) |
        (1 << TWEA);

    if (!twi_wait())
        return 0;

    return TWDR;
}

uint8_t i2c_read_nack(void)
{
    TWCR =
        (1 << TWINT) |
        (1 << TWEN);

    if (!twi_wait())
        return 0;

    return TWDR;
}