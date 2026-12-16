#include <avr/io.h>
#include <avr/interrupt.h>
#include "electronics_test.h"
#include "watchdog.h"

#define I2C_SDA_PIN   20
#define I2C_SCL_PIN   21

#define I2C_FREQ 400000

#define I2C_WRITE   0x00
#define I2C_READ    0x01

static void send(const char c)
{
    while(!(UCSR0A & _BV(UDRE0))) {}
        UDR0 = c;
}

static void sendHex(uint8_t c)
{
    if (((c & 0xF0) >> 4) < 10)
        send('0' + ((c & 0xF0) >> 4));
    else
        send('A' - 10 + ((c & 0xF0) >> 4));
    
    if ((c & 0x0F) < 10)
        send('0' + (c & 0x0F));
    else
        send('A' - 10 + (c & 0x0F));
}

static void send(const char* str)
{
    while(*str)
        send(*str++);
}

static void send_P(const char* str)
{
    while(pgm_read_byte(str))
        send(pgm_read_byte(str++));
}

static void sendADC(uint8_t nr)
{
    ADMUX = ((1 << REFS0) | (nr & 0x07));
    ADCSRA = _BV(ADEN) | _BV(ADIF) | 0x07;
    ADCSRB = (nr & 0x08) ? _BV(MUX5) : 0;

    ADCSRA |= _BV(ADSC);//Start conversion

    while(ADCSRA & _BV(ADSC)) {}

    send(ADCL);
    send(ADCH);
}

static void i2c_check_and_enable()
{
    if (!(TWCR & _BV(TWEN)))
    {
        //I2C is not enabled yet, enable it so we can use it.
        SET_OUTPUT(I2C_SDA_PIN);
        SET_OUTPUT(I2C_SCL_PIN);

        WRITE(I2C_SDA_PIN, 1);
        WRITE(I2C_SCL_PIN, 1);

        TWBR = ((F_CPU / I2C_FREQ) - 16)/2*1;
        TWSR = 0x00;
    }
}

static inline void i2c_start()
{
    TWCR = (1<<TWINT)|(1<<TWSTA)|(1<<TWEN);
    while (!(TWCR & (1<<TWINT))) {}
}

static inline void i2c_send_raw(uint8_t data)
{
    TWDR = data;
    TWCR = (1<<TWINT) | (1<<TWEN);
    while (!(TWCR & (1<<TWINT))) {}
}

static inline uint8_t i2c_recv_raw_no_ack()
{
    TWCR = (1<<TWINT) | (1<<TWEN);
    while (!(TWCR & (1<<TWINT))) {}
    return TWDR;
}

static inline void i2c_end()
{
    TWCR = (1<<TWINT)|(1<<TWEN)|(1<<TWSTO);
    while ((TWCR & (1<<TWSTO))) {}
}

static uint8_t addressWriteReg(uint8_t addr, uint8_t reg, uint8_t data)
{
    i2c_check_and_enable();
    i2c_start();
    i2c_send_raw((addr << 1) | I2C_WRITE);
    if ((TWSR & 0xF8) == 0x18)
    {
        i2c_send_raw(reg);
        i2c_send_raw(data);
        i2c_end();
        return 1;
    }
    i2c_end();
    return 0;
}

static uint8_t addressI2C(uint8_t addr)
{
    i2c_check_and_enable();
    i2c_start();
    i2c_send_raw((addr << 1) | I2C_WRITE);
    if ((TWSR & 0xF8) == 0x18)
    {
        i2c_end();
        return 1;
    }
    i2c_end();
    return 0;
}

void handleCommand(char* command)
{
    if (command[0] == 'A')
    {
        int nr = atoi(&command[1]);
        char* param_ptr = strchr(command, ' ');
        int param = -1;
        if (param_ptr)
            param = param_ptr[1];
        // Use an if/else dispatch instead of switch().
        // The legacy AVR-GCC toolchain emits a PROGMEM jump table for this
        // sparse/large switch; avr-ld then reports repeated
        // ".progmem.gcc_sw_table: internal error: out of range" warnings.
        // Keep the command numbers and their behavior unchanged.
        if (nr == 0)
        {
            send_P(PSTR(STRING_CONFIG_H_AUTHOR));
        }
        else if (nr == 1) { if (param > -1) DDRA = param; }
        else if (nr == 2) { if (param > -1) DDRB = param; }
        else if (nr == 3) { if (param > -1) DDRC = param; }
        else if (nr == 4) { if (param > -1) DDRD = param; }
        else if (nr == 5) { if (param > -1) DDRE = param; }
        else if (nr == 7) { if (param > -1) DDRG = param; }
        else if (nr == 8) { if (param > -1) DDRH = param; }
        else if (nr == 9) { if (param > -1) DDRJ = param; }
        else if (nr == 11) { if (param > -1) DDRL = param | 0x38; } //Keep motor PWMs as outputs.
        else if (nr == 12) { if (param > -1) PORTA = param; send(PINA); }
        else if (nr == 13) { if (param > -1) PORTB = param; send(PINB); }
        else if (nr == 14) { if (param > -1) PORTC = param; send(PINC); }
        else if (nr == 15) { if (param > -1) PORTD = param; send(PIND); }
        else if (nr == 16) { if (param > -1) PORTE = param; send(PINE); }
        else if (nr == 18) { if (param > -1) PORTG = param; send(PING); }
        else if (nr == 19) { if (param > -1) PORTH = param; send(PINH); }
        else if (nr == 20) { if (param > -1) PORTJ = param; send(PINJ); }
        else if (nr == 22) { if (param > -1) PORTL = param; send(PINL); }
        else if (nr == 23) sendADC(0);
        else if (nr == 24) sendADC(1);
        else if (nr == 25) sendADC(2);
        else if (nr == 26) sendADC(3);
        else if (nr == 27) sendADC(4);
        else if (nr == 28) sendADC(5);
        else if (nr == 29) sendADC(6);
        else if (nr == 30) sendADC(7);
        else if (nr == 31) sendADC(8);
        else if (nr == 32) sendADC(9);
        else if (nr == 33) sendADC(10);
        else if (nr == 34) sendADC(11);
        else if (nr == 35) sendADC(12);
        else if (nr == 36) sendADC(13);
        else if (nr == 37) sendADC(14);
        else if (nr == 38) sendADC(15);
        else if (nr == 100)
        {
            if (addressI2C(param)) { send('1'); } else { send('0'); }
        }
        else if (nr == 101)
        {
            addressWriteReg(0b1100001, 0, 0x80);//MODE1
            addressWriteReg(0b1100001, 1, 0x1C);//MODE2
            addressWriteReg(0b1100001, 2, param == 1 ? 255 : 0);//PWM0=Red
            addressWriteReg(0b1100001, 3, param == 2 ? 255 : 0);//PWM1=Green
            addressWriteReg(0b1100001, 4, param == 3 ? 255 : 0);//PWM2=Blue
            addressWriteReg(0b1100001, 5, param == 4 ? 255 : 0);//PWM3=White
            addressWriteReg(0b1100001, 6, 0xFF);//GRPPWM
            addressWriteReg(0b1100001, 7, 0x00);//GRPFREQ
            addressWriteReg(0b1100001, 8, 0xAA);//LEDOUT
        }
        else
        {
            send_P(PSTR("?"));
        }
        send_P(PSTR("\r\n"));
    }else if (strlen(command) > 0)
    {
        send_P(PSTR("Unknown command: "));
        send(command);
        send_P(PSTR("\r\n"));
    }
}

void run_electronics_test()
{
    cli();

    //Disable times and PWM, except for timer5, which controls the motor current PWM levels.
    TCCR1A = 0;
    TCCR2A = 0;
    TCCR3A = 0;
    TCCR4A = 0;
    //Disable I2C and SPI
    SPCR = 0;
    TWCR = 0;

    uint8_t idx = 0;
    char command_buffer[32];
    send_P(PSTR("TEST\r\n"));
    while(true)
    {
        watchdog_reset();
        if (UCSR0A & _BV(RXC0))
        {
            uint8_t recv = UDR0;
            if (recv == '\n' || recv == '\r')
            {
                command_buffer[idx] = 0;
                idx = 0;

                handleCommand(command_buffer);
            }
            else
            {
                command_buffer[idx++] = recv;
            }
        }
    }
}

