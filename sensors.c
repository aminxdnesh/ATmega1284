#include <avr/io.h>
#include <avr/eeprom.h>
#include <stdint.h>

void i2c_init(void);
uint8_t i2c_start(uint8_t address);
void i2c_stop(void);
uint8_t i2c_write(uint8_t data);
uint8_t i2c_read_ack(void);
uint8_t i2c_read_nack(void);

uint16_t adc_read(uint8_t channel);

extern uint16_t adc_values[5];

extern int16_t temperature1;
extern int16_t temperature2;
extern int16_t temperature3;

extern uint16_t light_value;
extern uint16_t setpoint;

extern uint16_t humidity;
extern int32_t pressure;

extern uint8_t rtc_second;
extern uint8_t rtc_minute;
extern uint8_t rtc_hour;
extern uint8_t rtc_day;
extern uint8_t rtc_month;
extern uint8_t rtc_year;

static int32_t bme_temp = 0;
static uint32_t bme_pressure = 0;
static uint32_t bme_humidity = 0;

static uint16_t dig_T1;
static int16_t dig_T2;
static int16_t dig_T3;

static uint16_t dig_P1;
static int16_t dig_P2;
static int16_t dig_P3;
static int16_t dig_P4;
static int16_t dig_P5;
static int16_t dig_P6;
static int16_t dig_P7;
static int16_t dig_P8;
static int16_t dig_P9;

static uint8_t dig_H1;
static int16_t dig_H2;
static uint8_t dig_H3;
static int16_t dig_H4;
static int16_t dig_H5;
static int8_t dig_H6;

static int32_t t_fine;

static uint8_t bcd_to_dec(uint8_t value)
{
    return ((value >> 4) * 10) + (value & 0x0F);
}

static uint8_t dec_to_bcd(uint8_t value)
{
    return ((value / 10) << 4) | (value % 10);
}

static uint8_t bme_write(uint8_t reg, uint8_t value)
{
    if (!i2c_start(0xEC))
        return 0;

    if (!i2c_write(reg))
    {
        i2c_stop();
        return 0;
    }

    if (!i2c_write(value))
    {
        i2c_stop();
        return 0;
    }

    i2c_stop();

    return 1;
}

static uint8_t bme_read(uint8_t reg)
{
    uint8_t value;

    if (!i2c_start(0xEC))
        return 0;

    i2c_write(reg);

    if (!i2c_start(0xED))
    {
        i2c_stop();
        return 0;
    }

    value = i2c_read_nack();

    i2c_stop();

    return value;
}

static uint16_t bme_read16(uint8_t reg)
{
    uint8_t a;
    uint8_t b;

    if (!i2c_start(0xEC))
        return 0;

    i2c_write(reg);

    if (!i2c_start(0xED))
    {
        i2c_stop();
        return 0;
    }

    a = i2c_read_ack();
    b = i2c_read_nack();

    i2c_stop();

    return ((uint16_t)b << 8) | a;
}

static int16_t bme_read_s16(uint8_t reg)
{
    return (int16_t)bme_read16(reg);
}

static void bme_read_calibration(void)
{
    dig_T1 = bme_read16(0x88);
    dig_T2 = bme_read_s16(0x8A);
    dig_T3 = bme_read_s16(0x8C);

    dig_P1 = bme_read16(0x8E);
    dig_P2 = bme_read_s16(0x90);
    dig_P3 = bme_read_s16(0x92);
    dig_P4 = bme_read_s16(0x94);
    dig_P5 = bme_read_s16(0x96);
    dig_P6 = bme_read_s16(0x98);
    dig_P7 = bme_read_s16(0x9A);
    dig_P8 = bme_read_s16(0x9C);
    dig_P9 = bme_read_s16(0x9E);

    dig_H1 = bme_read(0xA1);

    dig_H2 = bme_read_s16(0xE1);
    dig_H3 = bme_read(0xE3);

    dig_H4 =
        ((int16_t)((int8_t)bme_read(0xE4)) << 4) |
        (bme_read(0xE5) & 0x0F);

    dig_H5 =
        ((int16_t)((int8_t)bme_read(0xE6)) << 4) |
        (bme_read(0xE5) >> 4);

    dig_H6 = (int8_t)bme_read(0xE7);
}

static void bme_init(void)
{
    uint8_t id;

    id = bme_read(0xD0);

    if (id != 0x60)
        return;

    bme_read_calibration();

    bme_write(0xF2, 0x01);
    bme_write(0xF4, 0x27);
    bme_write(0xF5, 0xA0);
}

static void bme_read_data(void)
{
    uint8_t data[8];
    uint8_t i;
    int32_t adc_t;
    int32_t adc_p;
    int32_t adc_h;
    int32_t var1;
    int32_t var2;
    int32_t T;
    int64_t p;
    int32_t v_x1_u32r;

    if (!i2c_start(0xEC))
        return;

    i2c_write(0xF7);

    if (!i2c_start(0xED))
    {
        i2c_stop();
        return;
    }

    for (i = 0; i < 7; i++)
    {
        if (i == 6)
            data[i] = i2c_read_nack();
        else
            data[i] = i2c_read_ack();
    }

    i2c_stop();

    adc_p =
        ((int32_t)data[0] << 12) |
        ((int32_t)data[1] << 4) |
        (data[2] >> 4);

    adc_t =
        ((int32_t)data[3] << 12) |
        ((int32_t)data[4] << 4) |
        (data[5] >> 4);

    adc_h =
        ((int32_t)data[6] << 8);

    if (adc_t == 0)
        return;

    var1 =
        ((((adc_t >> 3) - ((int32_t)dig_T1 << 1))) *
         ((int32_t)dig_T2)) >> 11;

    var2 =
        (((((adc_t >> 4) - ((int32_t)dig_T1)) *
           ((adc_t >> 4) - ((int32_t)dig_T1))) >> 12) *
         ((int32_t)dig_T3)) >> 14;

    t_fine = var1 + var2;

    T = (t_fine * 5 + 128) >> 8;

    bme_temp = T;

    if (adc_p != 0)
    {
        p = t_fine - 128000;

        p =
            ((int64_t)dig_P9 *
             ((p * p) >> 13)) >> 12;

        p +=
            ((int64_t)dig_P8 * p) >> 13;

        p +=
            ((int64_t)dig_P7 << 7);

        p =
            (((int64_t)adc_p << 14) - p);

        var1 =
            ((int64_t)dig_P1 * p) >> 33;

        if (var1 != 0)
        {
            p =
                (((int64_t)1048576 - adc_p) *
                 3125);

            if (p < 0x80000000)
                p = (p << 1) / var1;
            else
                p = (p / var1) * 2;

            var1 =
                ((int64_t)dig_P2 *
                 ((p >> 3) * (p >> 3) >> 13)) >> 12;

            var2 =
                ((int64_t)dig_P3 * p) >> 13;

            p =
                p +
                ((var1 + var2 + dig_P4) >> 4);

            p +=
                (((int64_t)dig_P5) << 17);

            p =
                (p * ((int64_t)dig_P6)) >> 13;

            p =
                p +
                (((int64_t)dig_P7) << 15);

            p =
                (p * 1) >> 8;

            bme_pressure = (uint32_t)p;
        }
    }

    if (adc_h != 0)
    {
        v_x1_u32r = t_fine - 76800;

        v_x1_u32r =
            (((((adc_h << 14) -
               ((int32_t)dig_H4 << 20) -
               ((int32_t)dig_H5 * v_x1_u32r)) +
               16384) >> 15) *
             (((((((v_x1_u32r *
                ((int32_t)dig_H6)) >> 10) *
                (((v_x1_u32r *
                ((int32_t)dig_H3)) >> 11) +
                32768)) >> 10) +
                2097152) *
                ((int32_t)dig_H2) +
                8192) >> 14)));

        v_x1_u32r =
            v_x1_u32r -
            (((((v_x1_u32r >> 15) *
                (v_x1_u32r >> 15)) >> 7) *
                ((int32_t)dig_H1)) >> 4);

        if (v_x1_u32r < 0)
            v_x1_u32r = 0;

        if (v_x1_u32r > 419430400)
            v_x1_u32r = 419430400;

        bme_humidity = (uint32_t)(v_x1_u32r >> 12);
    }

    humidity = (uint16_t)(bme_humidity / 1024);
    pressure = (int32_t)(bme_pressure / 256);
}

static void rtc_write(uint8_t reg, uint8_t value)
{
    if (!i2c_start(0xD0))
        return;

    i2c_write(reg);
    i2c_write(value);

    i2c_stop();
}

static uint8_t rtc_read(uint8_t reg)
{
    uint8_t value;

    if (!i2c_start(0xD0))
        return 0;

    i2c_write(reg);

    if (!i2c_start(0xD1))
    {
        i2c_stop();
        return 0;
    }

    value = i2c_read_nack();

    i2c_stop();

    return value;
}

static void rtc_init(void)
{
    uint8_t control;

    control = rtc_read(0x0E);

    if (control & 0x80)
        rtc_write(0x0E, 0x00);
}

static void rtc_read_time(void)
{
    rtc_second = bcd_to_dec(rtc_read(0x00) & 0x7F);
    rtc_minute = bcd_to_dec(rtc_read(0x01) & 0x7F);
    rtc_hour = bcd_to_dec(rtc_read(0x02) & 0x3F);
    rtc_day = bcd_to_dec(rtc_read(0x04) & 0x3F);
    rtc_month = bcd_to_dec(rtc_read(0x05) & 0x1F);
    rtc_year = bcd_to_dec(rtc_read(0x06));
}

static uint8_t bcd_to_dec(uint8_t value)
{
    return ((value >> 4) * 10) + (value & 0x0F);
}

static uint8_t dec_to_bcd(uint8_t value)
{
    return ((value / 10) << 4) | (value % 10);
}

void rtc_set_time(
    uint8_t hour,
    uint8_t minute,
    uint8_t second)
{
    rtc_write(0x00, dec_to_bcd(second));
    rtc_write(0x01, dec_to_bcd(minute));
    rtc_write(0x02, dec_to_bcd(hour));
}

void sensors_init(void)
{
    i2c_init();

    bme_init();

    rtc_init();

    temperature1 = 250;
    temperature2 = 250;
    temperature3 = 250;
}

void sensors_task(void)
{
    uint32_t total;

    adc_values[0] = adc_read(0);
    adc_values[1] = adc_read(1);
    adc_values[2] = adc_read(2);
    adc_values[3] = adc_read(3);
    adc_values[4] = adc_read(4);

    total =
        (uint32_t)adc_values[0] +
        adc_values[1] +
        adc_values[2];

    temperature1 =
        (int16_t)((adc_values[0] * 500L) / 1023L);

    temperature2 =
        (int16_t)((adc_values[1] * 500L) / 1023L);

    temperature3 =
        (int16_t)((adc_values[2] * 500L) / 1023L);

    light_value = adc_values[3];

    setpoint =
        (uint16_t)((adc_values[4] * 400L) / 1023L);

    bme_read_data();

    rtc_read_time();

    if (temperature1 == 0)
        temperature1 = (int16_t)(total / 3);
}