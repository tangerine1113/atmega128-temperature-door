#define F_CPU 16000000UL  // 16 MHz
#define SCL_CLOCK  50000L // 50 kHz
#define BYTE    unsigned char
#define WORD    unsigned int


#define CENTER_POSITION 1500 // 중앙 위치 (1.5ms = 1500us)
#include <avr/io.h>      // Atmega에서 사용하는 각종 환경 변수 설정하는 header 파일
#include <util/delay.h> 
#include <compat/twi.h>
#include <stdio.h>
#include <avr/interrupt.h>
#include <string.h>
#include <avr/signal.h>
#include <stdlib.h>
#include <math.h>
#include <avr/pgmspace.h>   //   <=   Graphic LCD 관계로 추가됨
#include "kt_m128.h"        // KT-128 Training kit를 사용할 때 설정하는 header 파일. 동일한 폴더에 있어야 함3

#define MLX_SA      0x5A // Slave Address
#define MLX_Temp    0x07 // Tobj
#define I2C_WRITE   0x00 
#define I2C_READ    0x01

volatile char data[100], LCD, lcd_addr;

void rotate_servo(int pulse_width) {
    int HIGH = pulse_width;  // 펄스 폭 (us)
    int LOW = 10000;   // 8.5 ms (10000us)

    for (int i = 0; i < 100; i++) { // 펄스 반복
        PORTE |= (1 << PE0);  // Servo 모터에 5V 인가 (1.5ms 동안)
        _delay_us(HIGH);
        PORTE &= ~(1 <<PE0);  // Servo 모터에 0V 인가 (8.5ms 동안)
        _delay_us(LOW);
    }
}

// I2C Define and basic functions      
void twi_start(void)
{ 
   TWCR = (1<<TWINT)|(1<<TWSTA)|(1<<TWEN);   //START
   while(!(TWCR & (1<<TWINT))); //TWINT flag 기다림. START 전송 확인
   while((TWSR&0xF8) != 0x08);  //START 상태(08) 기다림  
}

void twi_stop(void) 
{
   TWCR = (1<<TWINT)|(1<<TWSTO)|(1<<TWEN); //STOP
}

void twi_write_s_addr(unsigned char address)  // 7 bit slave address + W
{
   TWDR = (address << 1) & 0xfe;          // 7 bit address + 0(write)
   TWCR = (1<<TWINT)|(1<<TWEN); //전송 시작

   while(!(TWCR & (1<<TWINT)));  // 전송 확인
   while((TWSR&0xF8) != 0x18);  //SLA+W ACK 상태(18) 기다림
}

void twi_write_addr_data(unsigned char data)
{
   TWDR = data;              //data 
   TWCR = (1<<TWINT)|(1<<TWEN); //전송  시작

   while(!(TWCR & (1<<TWINT)));
   while((TWSR&0xF8) != 0x28);   //Data ACK 상태(28) 기다림 
}

void twi_read_s_addr(unsigned char address)  // 7 bit slave address + R
{
   TWDR = (address << 1) | 0x01;          // 7 bit address + 1(read)
   TWCR = (1<<TWINT)|(1<<TWEN); //전송 

   while(!(TWCR & (1<<TWINT)));
   while((TWSR&0xF8) != 0x40);  //SLA+R ACK 상태(40) 기다림 
}



// I2C Define and basic functions      
unsigned char i2c_start(unsigned char address)
{
   uint8_t   twst;

   // send START condition
   TWCR = (1 << TWINT) | (1 << TWSTA) | (1 << TWEN);

   // wait until transmission completed
   while (!(TWCR & (1 << TWINT)));

   // check value of TWI Status Register. Mask prescaler bits.
   twst = TW_STATUS & 0xF8;
   if ((twst != TW_START) && (twst != TW_REP_START)) return 1;

   // send device address
   TWDR = address;
   TWCR = (1 << TWINT) | (1 << TWEN);

   // wail until transmission completed and ACK/NACK has been received
   while (!(TWCR & (1 << TWINT)));

   // check value of TWI Status Register. Mask prescaler bits.
   twst = TW_STATUS & 0xF8;
   if ((twst != TW_MT_SLA_ACK) && (twst != TW_MR_SLA_ACK)) return 1;

   return 0;

}/* i2c_start */

void i2c_start_wait(unsigned char address)
{
   uint8_t   twst;


   while (1)
   {
      // send START condition
      TWCR = (1 << TWINT) | (1 << TWSTA) | (1 << TWEN);

      // wait until transmission completed
      while (!(TWCR & (1 << TWINT)));

      // check value of TWI Status Register. Mask prescaler bits.
      twst = TW_STATUS & 0xF8;
      if ((twst != TW_START) && (twst != TW_REP_START)) continue;

      // send device address
      TWDR = address;
      TWCR = (1 << TWINT) | (1 << TWEN);

      // wail until transmission completed
      while (!(TWCR & (1 << TWINT)));

      // check value of TWI Status Register. Mask prescaler bits.
      twst = TW_STATUS & 0xF8;
      if ((twst == TW_MT_SLA_NACK) || (twst == TW_MR_DATA_NACK))
      {
         /* device busy, send stop condition to terminate write operation */
         TWCR = (1 << TWINT) | (1 << TWEN) | (1 << TWSTO);

         // wait until stop condition is executed and bus released
         while (TWCR & (1 << TWSTO));

         continue;
      }
      //if( twst != TW_MT_SLA_ACK) return 1;
      break;
   }

}/* i2c_start_wait */

unsigned char i2c_rep_start(unsigned char address)
{
   return i2c_start(address);

}/* i2c_rep_start */

void i2c_stop(void)
{
   /* send stop condition */
   TWCR = (1 << TWINT) | (1 << TWEN) | (1 << TWSTO);

   // wait until stop condition is executed and bus released
   while (TWCR & (1 << TWSTO));

}/* i2c_stop */

unsigned char i2c_write(unsigned char data)
{
   uint8_t   twst;

   // send data to the previously addressed device
   TWDR = data;
   TWCR = (1 << TWINT) | (1 << TWEN);

   // wait until transmission completed
   while (!(TWCR & (1 << TWINT)));

   // check value of TWI Status Register. Mask prescaler bits
   twst = TW_STATUS & 0xF8;
   if (twst != TW_MT_DATA_ACK) return 1;
   return 0;

}/* i2c_write */

unsigned char i2c_readAck(void)
{
   TWCR = (1 << TWINT) | (1 << TWEN) | (1 << TWEA);
   while (!(TWCR & (1 << TWINT)));

   return TWDR;

}/* i2c_readAck */

unsigned char i2c_readNak(void)
{
   TWCR = (1 << TWINT) | (1 << TWEN);
   while (!(TWCR & (1 << TWINT)));

   return TWDR;

}/* i2c_readNak */

float readObjectTempC(void)
{
   int dev = 0x5A << 1;
   int data_low = 0;
   int data_high = 0;
   int pec = 0;

   i2c_start_wait(dev + I2C_WRITE);

   i2c_write(0x07);

// read
   i2c_rep_start(dev + I2C_READ);

   data_low = i2c_readAck(); //Read 1 byte and then send ack
   data_high = i2c_readAck(); //Read 1 byte and then send ack
   pec = i2c_readNak();
   i2c_stop();

   //This converts high and low bytes together and processes temperature, MSB is a error bit and is ignored for temps
   double tempFactor = 0.02; // 0.02 degrees per LSB (measurement resolution of the MLX90614)
   double tempData = 0x0000; // zero out the data
   int frac; // data past the decimal point

   // This masks off the error bit of the high byte, then moves it left 8 bits and adds the low byte.
   tempData = (double)(((data_high & 0x007F) << 8) + data_low);
   tempData = (tempData * tempFactor) - 0.01;

   float celcius = tempData - 273.15;
   float fahrenheit = (celcius * 1.8) + 32;

   return celcius;
}

// Text LCD Define                    
volatile unsigned char      lcd_con = 0;
#define LCD_ENABLE_ON      (PORTD |= 0x04)
#define LCD_ENABLE_OFF      (PORTD &= 0x0b)
#define LCD_R_W_ON         (PORTD |= 0x02)
#define LCD_R_W_OFF         (PORTD &= 0x0d)
#define LCD_RS_ON         (PORTD |= 0x01)
#define LCD_RS_OFF         (PORTD &= 0x0e)
char getch(void)
{
    BYTE data;
    
   loop_until_bit_is_set(UCSR1A,7);
    data = UDR1;
    UCSR1A |= 0x80;   //Clear RXC0
    return(data);
}

void putch(BYTE data)
{
   loop_until_bit_is_set(UCSR1A,5);
    UDR1 = data;
    UCSR1A |= 0x20;   //Clear UDRE0
}

void twi_write(unsigned char address,unsigned char data)
{ 
   TWCR = (1<<TWINT)|(1<<TWSTA)|(1<<TWEN);   //START

   while(!(TWCR & (1<<TWINT))); //TWINT flag 기다림 
   while((TWSR&0xF8) != 0x08);  //START 상태(08) 기다림  

   TWDR = (address << 1) & 0xfe;          // 7 bit address + 0(write)
   TWCR = (1<<TWINT)|(1<<TWEN); //전송 

   while(!(TWCR & (1<<TWINT))); 
   while((TWSR&0xF8) != 0x18);  //SLA+W ACK 상태(18) 기다림

   TWDR = data;              //data 
   TWCR = (1<<TWINT)|(1<<TWEN); //전송  

   while(!(TWCR & (1<<TWINT)));
   while((TWSR&0xF8) != 0x28);   //Data ACK 상태(28) 기다림 

   TWCR = (1<<TWINT)|(1<<TWSTO)|(1<<TWEN); //STOP
} 

 
unsigned char twi_read(char address)
{ 
   unsigned char data;

   TWCR = (1<<TWINT)|(1<<TWSTA)|(1<<TWEN);   //START

   while(!(TWCR & (1<<TWINT))); //TWINT flag 기다림 
   while((TWSR&0xF8) != 0x08);  //START 상태(08) 기다림  

   TWDR = (address << 1) & 0xfe;          // 7 bit address + 0(write)
   TWCR = (1<<TWINT)|(1<<TWEN); //전송 

   while(!(TWCR & (1<<TWINT))); 
   while((TWSR&0xF8) != 0x18);  //SLA+W ACK 상태(18) 기다림

   TWCR = (1<<TWINT)|(1<<TWSTA)|(1<<TWEN);   //Repeat START

   while(!(TWCR & (1<<TWINT)));
   while((TWSR&0xF8) != 0x10);  //Repeat START 상태(08) 기다림

   TWDR = (address << 1) | 0x01;          // 7 bit address + 1(read)
   TWCR = (1<<TWINT)|(1<<TWEN); //전송 

   while(!(TWCR & (1<<TWINT)));
   while((TWSR&0xF8) != 0x40);  //SLA+R ACK 상태(40) 기다림 

   TWCR = (1<<TWINT)|(1<<TWEN); //전송

   while(!(TWCR & (1<<TWINT)));
   while((TWSR&0xF8) != 0x58);  //ACK 상태(58) 기다림 

   data = TWDR; 

   TWCR = (1<<TWINT)|(1<<TWSTO)|(1<<TWEN); //STOP

   return data; 
}

void LCD_command(BYTE command)                  /* write a command(instruction) to text LCD */
{

   LCD = (command & 0b11110000) | 0b00001100;    // MSB 4 bit, command mode, write mode, enable high
   twi_write(lcd_addr, LCD); 
   _delay_us(50);
   LCD &= ~(_BV(2));   // enable toggle
   twi_write(lcd_addr, LCD); 
   _delay_us(50);

   LCD = (command & 0b00001111) ;    
   LCD = LCD << 4;
   LCD = LCD | 0b00001100;     // LSB 4 bit, command mode, write mode, enable high
   twi_write(lcd_addr, LCD); 
   _delay_us(50);
   LCD &= ~(_BV(2));   // enable toggle
   twi_write(lcd_addr, LCD); 
   _delay_us(50);

   _delay_ms(1);         // LCD 제어를 위해 시간 지연 필요함
}

void LCD_data(BYTE data)                  /* display a character on text LCD */
{
   LCD = (data & 0b11110000) | 0b00001101;    // MSB 4 bit, data mode, write mode, enable high
   twi_write(lcd_addr, LCD); 
   _delay_us(50);
   LCD &= ~(_BV(2));   // enable toggle
   twi_write(lcd_addr, LCD); 
   _delay_us(50);

   LCD = (data & 0b00001111) ;    
   LCD = LCD << 4;
   LCD = LCD | 0b00001101;     // LSB 4 bit, data mode, write mode, enable high
   twi_write(lcd_addr, LCD); 
   _delay_us(50);
   LCD &= ~(_BV(2));   // enable toggle
   twi_write(lcd_addr, LCD); 
   _delay_us(50);

   _delay_ms(1);         // LCD 제어를 위해 시간 지연 필요함
}

void LCD_string(BYTE command, BYTE *string)         /* display a string on LCD */
{
    LCD_command(command);             // start position of string
    
    while(*string != '\0')             // display string
    { 
        LCD_data(*string);
        string++;
    }
}

void LCD_nibble(lcd_addr)
{
// LCD 1602 initialize for nibble operation

   _delay_ms(20);
   twi_write(lcd_addr, 0b00111100);  //command mode, write mode, enable high   
   _delay_us(50);
   twi_write(lcd_addr, 0b00111000); // toggle e
   _delay_us(50);

   _delay_ms(4);
   twi_write(lcd_addr, 0b00111100);  //command mode, write mode, enable high    
   _delay_us(50);
   twi_write(lcd_addr, 0b00111000); // toggle e
   _delay_us(50);

   _delay_ms(1);
   twi_write(lcd_addr, 0b00111100);  //command mode, write mode, enable high   
   _delay_us(50);
   twi_write(lcd_addr, 0b00111000); // toggle e
   _delay_us(50);

   _delay_ms(4);
   twi_write(lcd_addr, 0b00101100); //   command mode, write mode, enable high   
   _delay_us(50);
   twi_write(lcd_addr, 0b00101000); // toggle e
   _delay_us(50);
   twi_write(lcd_addr, 0b00101100); 
   _delay_us(50);

}




static FILE mystdout = FDEV_SETUP_STREAM(putch, NULL,_FDEV_SETUP_WRITE);


// define functions
void lcd_reg_write(unsigned char reg)
{
   LCD_R_W_OFF;
   LCD_RS_OFF;
   _delay_ms(1);
   LCD_ENABLE_ON;
   PORTD = reg; // 
   _delay_ms(1);
   LCD_ENABLE_OFF;
   _delay_ms(1);
}

void lcd_putch(unsigned char reg)
{
   LCD_R_W_OFF;
   LCD_RS_ON;
   _delay_ms(1);
   LCD_ENABLE_ON;
   PORTD = reg;
   _delay_ms(1);
   LCD_ENABLE_OFF;
   _delay_ms(1);
}

void lcd_puts(char* s)
{
   while (*s)
   {
      lcd_putch(*s);
      s++;
   }
}

void LCD_initialize(void) {
    _delay_ms(50); // 전원 안정화 시간
    LCD_command(0x33);  // 4비트 모드 초기화
    LCD_command(0x32);  // 4비트 모드 설정
    LCD_command(0x28);  // Function Set: 4비트 모드, 2라인, 5x8 폰트
    LCD_command(0x0C);  // Display ON, Cursor OFF, Blink OFF
    LCD_command(0x06);  // Entry Mode Set: 오른쪽 이동
    LCD_command(0x01);  // 화면 클리어
    _delay_ms(5);
   TWSR = 0x01; // 프리스케일러 설정
   TWBR = ((F_CPU / 50000) - 16) / 2; // 50kHz 설정
}



//1200일때 +최대각, 800일때 -최대각 
int co[16] = { 1000,1050, 1100,1150, 1200,1150, 1100,1050,1000, 950, 900,850,800,850,900,950 };
   
unsigned char a, b,c;
int i = 0;
int TIME; int HIGH; int LOW;


// 메인함수*******************************************?/
int main() {    
   char t_obj[7];
   init_kt_m128();        
   MCUCR = 0x00;
   XMCRA = 0x00;     // 0x1100-0xFFFF=1 wait
    XMCRB = 0x0;
   // 외부메모리값 안받아요 만약 너가 외부 메모리를 안쓴다면 무조건 선언필수 
   DDRB = 0xff;  // port B, port E output
   DDRE = 0xff;
   DDRG = 0x0f;    // 0번bit 서보
   DDRD = 0xff; // PORTD 전체를 출력으로 설정
   DDRB = 0xff; // PORTB 전체를 출력으로 설정

   TIME = 10000;   // 10ms
   int j = 0;
   a = 0; b = 0; c = 0;
   LCD_ENABLE_OFF;
   LCD_R_W_ON; // 읽기
   LCD_RS_ON; // 데이터

   _delay_ms(1);

   lcd_reg_write(0x3C); //LCD function set(8 bit, 16x2 line, 5x10 dot)
   lcd_reg_write(0x0C); //LCD display control(display ON, cursor OFF, blink OFF)
   lcd_reg_write(0x06); //LCD entry mode set(increment, not shift)
   lcd_reg_write(0x02); //Return Home
   _delay_ms(2);
   lcd_reg_write(0x01); //Clear display
   _delay_ms(2);

   // TWI 설정
   DDRD = DDRD | 0b00000011; // Set SCL. SDA output
   PORTD = PORTD & 0xfc; // Set SCL. SDA Low
   TWSR = 0x0;
   TWBR = ((F_CPU / SCL_CLOCK) - 16) / 2;  /* 안정적인 동작을 위해 10 이상이어야 함 */

   lcd_reg_write(0x01); //Clear display

   while (1) {
      float celcius = readObjectTempC();  // 온도 측정

   
    printf("LED 온도 제어 시작.\n\r");

    // PF0 핀을 LED 출력으로 설정
    DDRF |= (_BV(PD6));

    while (1) {
        // 온도 읽기
        celcius = readObjectTempC();

        // 온도가 40도 이상이면 LED ON
        if (celcius >= 40.0) {
            PORTD |= (_BV(PD6)); // PF0 핀 HIGH
            printf("온도: %.2d, LED ON\n\r",(int)celcius );
        } else {
            PORTD &= ~(_BV(PD6)); // PF0 핀 LOW
            printf("온도: %.2d, LED OFF\n\r",(int)celcius); 
         _delay_ms(3000); // 3초 대기
        }   


   lcd_addr = 0x27;  // I2C LCD 주소 (확인 필요)
    DDRD |= _BV(0) | _BV(1);  // SCL, SDA 출력 설정
    PORTD &= ~(_BV(0) | _BV(1));  // SCL, SDA LOW
    TWSR = 0x01;  // Prescaler 설정 (4)
    TWBR = 18;    // SCL 주파수 100kHz 설정

   

      // LCD에 temperature output
   char buffer[16]; // 출력용 버퍼
   sprintf(buffer, "temp: %d", (int)celcius);
   LCD_string(0x80, buffer);  // 이제 2개 인자만 전달됨

      // 서보모터 제어
      if ((int)celcius < 40) {
         _delay_ms(1000);
         rotate_servo(2000);
         _delay_ms(1000);
         rotate_servo(1000);
         _delay_ms(1000);
      } else if ((int)celcius > 40) {
         _delay_ms(1000);
      }
 //lcd explanation
char t_obj[10]; // 버퍼 크기를 충분히 늘림

// 소수점 이하 2자리까지 출력
sprintf(t_obj, "%.2d C", celcius); 

lcd_reg_write(0x80); // LCD 첫 번째 줄 시작 위치
lcd_puts(t_obj);     // 온도와 단위를 LCD에 출력



       
    }

    return 0;
}
}
