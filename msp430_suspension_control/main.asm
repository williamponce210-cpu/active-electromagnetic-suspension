#include <msp430.h>

// =========================================================
// PINES
// =========================================================

// LCD I2C (P1.6 = SCL, P1.7 = SDA)
#define LCD_ADDR 0x27

// Ultrasónico
#define TRIG        BIT4    // P1.4
#define ECHO        BIT5    // P1.5

// Encoder
#define ENC_A       BIT3    // P1.3

// PWM motor (Movido a P2.4)
#define PWM_OUT     BIT4    // P2.4 -> ENA puente H

// Puente H
#define DIR_SW      BIT0    // P2.0
#define IN1         BIT1    // P2.1
#define IN2         BIT2    // P2.2

// MOSFETS para Bobinas
#define MOSFET1     BIT3    // P2.3 -> Gate MOSFET 1
#define MOSFET2     BIT5    // P2.5 -> Gate MOSFET 2

// =========================================================
// VARIABLES
// =========================================================

volatile long contador = 0;
volatile unsigned long millis_count = 0;

unsigned long previousMillis = 0;
const unsigned long interval = 100;  // 100 ms

// Variables para el retardo de los MOSFETs
unsigned char motor_activo = 0;
unsigned char mosfets_encendidos = 0;
unsigned long tiempo_arranque_motor = 0;

// PID
float sp = 350.0;       // Setpoint RPM
float pv = 0.0;
float cv = 0.0, cv1 = 0.0;
float error = 0.0, error1 = 0.0, error2 = 0.0;

float Kp = 0.1;
float Ki = 0.1;
float Kd = 0.00;
float Tm = 0.1;

float PULSOS_POR_VUELTA = 300.0;
float distancia_filtrada_mm = 0.0;

// =========================================================
// PROTOTIPOS
// =========================================================

void configurarReloj(void);
void configurarGPIO(void);
void configurarUART(void);
void configurarPWM_Timer1(void);
void configurarEncoder(void);

unsigned long millis(void);
unsigned long micros(void);
void setPWM(float pwm);
float leerUltrasonicoCM(void);

// UART
void uart_putc(char c);
void uart_print(const char *s);
void uart_print_long(long n);
void uart_print_float1(float x);

// LCD I2C
void i2c_init(void);
void i2c_write(unsigned char data);
void lcd_send_cmd(unsigned char cmd);
void lcd_send_data(unsigned char data);
void lcd_init(void);
void lcd_print(char *str);
void lcd_set_cursor(unsigned char row, unsigned char col);
void lcd_print_float(float x);

// =========================================================
// MAIN
// =========================================================

int main(void)
{
    WDTCTL = WDTPW | WDTHOLD;

    configurarReloj();
    configurarGPIO();
    configurarUART();
    configurarEncoder();

    // El Timer0 ahora maneja millis() y micros()
    TA0CCR0 = 999;
    TA0CCTL0 = CCIE;
    TA0CTL = TASSEL_2 | MC_1 | TACLR;

    // El Timer1 maneja el PWM en P2.4
    configurarPWM_Timer1();

    i2c_init();
    lcd_init();

    __bis_SR_register(GIE);

    // Pantalla de Presentación Oficial
    lcd_set_cursor(0, 1);
    lcd_print(" EQUIPO 5");
    lcd_set_cursor(1, 3);
    lcd_print("SUSPENSION");

    __delay_cycles(1000000);
    __delay_cycles(1000000);

    lcd_send_cmd(0x01); // Limpiar pantalla
    __delay_cycles(2000);

    // Plantilla de datos en LCD
    lcd_set_cursor(0, 0);
    lcd_print("RPM:");
    lcd_set_cursor(1, 0);
    lcd_print("Dist:");

    while (1)
    {
        unsigned long currentMillis = millis();

        // -------------------------------------------------
        // DIRECCIÓN DEL MOTOR
        // -------------------------------------------------
        if (P2IN & DIR_SW) {
            P2OUT |= IN1;
            P2OUT &= ~IN2;
        } else {
            P2OUT &= ~IN1;
            P2OUT |= IN2;
        }

        // -------------------------------------------------
        // CICLO PID CADA 100 ms
        // -------------------------------------------------
        if (currentMillis - previousMillis >= interval)
        {
            previousMillis = currentMillis;

            // 1. Leer distancia
            float dist_cm = leerUltrasonicoCM();
            float distancia_mm = dist_cm * 10.0;
            distancia_filtrada_mm = (distancia_filtrada_mm * 0.7) + (distancia_mm * 0.3);

            // 2. Leer encoder
            __disable_interrupt();
            long pulsosMedidos = contador;
            contador = 0;
            __enable_interrupt();

            if (pulsosMedidos < 0) pulsosMedidos = -pulsosMedidos;

            float pv_instante = (pulsosMedidos * 10.0) * (60.0 / PULSOS_POR_VUELTA);
            pv = (pv * 0.7) + (pv_instante * 0.3);

            // 3. PID
            error = sp - pv;
            cv = cv1 + (Kp + (Kd / Tm)) * error
                     + (-Kp + (Ki * Tm) - (2.0 * Kd / Tm)) * error1
                     + (Kd / Tm) * error2;

            if (cv > 255.0) cv = 255.0;
            if (cv < 0.0)   cv = 0.0;

            setPWM(cv);

            // -------------------------------------------------
            // CONTROL DE LOS MOSFETS (2 SEGUNDOS DE RETARDO)
            // -------------------------------------------------
            if (cv > 0.0) {
                // Si el motor está enviando potencia y no estaba activo
                if (motor_activo == 0) {
                    motor_activo = 1;
                    tiempo_arranque_motor = currentMillis; // Guardamos el momento exacto
                }
                // Si ya pasaron 2000 ms (2 segundos) desde el arranque
                else if (mosfets_encendidos == 0 && (currentMillis - tiempo_arranque_motor >= 2000)) {
                    P2OUT |= (MOSFET1 | MOSFET2); // Mandamos señal a los Gates
                    mosfets_encendidos = 1;
                }
            } else {
                // Si el motor se detiene (cv == 0), reiniciamos la lógica y apagamos bobinas
                motor_activo = 0;
                mosfets_encendidos = 0;
                P2OUT &= ~(MOSFET1 | MOSFET2);
            }
            // -------------------------------------------------

            cv1 = cv;
            error2 = error1;
            error1 = error;

            // 4. Imprimir en LCD
            lcd_set_cursor(0, 5);
            lcd_print_float(pv);
            lcd_print("  "); // Sobrescribir remanentes

            lcd_set_cursor(1, 6);
            lcd_print_float(distancia_filtrada_mm);
            lcd_print(" mm ");

            // 5. Serial Plotter
            uart_print("CV:"); uart_print_float1(cv);
            uart_print(",PV:"); uart_print_float1(pv);
            uart_print(",Error:"); uart_print_float1(error);
            uart_print(",Dist_mm:"); uart_print_float1(distancia_filtrada_mm);
            uart_print("\r\n");
        }
    }
}

// =========================================================
// CONFIGURACIONES
// =========================================================

void configurarReloj(void) {
    if (CALBC1_1MHZ != 0xFF) {
        DCOCTL = 0;
        BCSCTL1 = CALBC1_1MHZ;
        DCOCTL = CALDCO_1MHZ;
    }
}

void configurarGPIO(void) {
    P1DIR |= TRIG;
    P1OUT &= ~TRIG;
    P1DIR &= ~ECHO;

    P1DIR &= ~ENC_A;
    P1REN |= ENC_A;
    P1OUT |= ENC_A;

    // Configurar pines del puente H y MOSFETs como salidas
    P2DIR |= IN1 | IN2 | MOSFET1 | MOSFET2;
    // Iniciar con todo apagado
    P2OUT &= ~(IN1 | IN2 | MOSFET1 | MOSFET2);

    P2DIR &= ~DIR_SW;
    P2REN |= DIR_SW;
    P2OUT |= DIR_SW;
}

void configurarUART(void) {
    P1SEL |= BIT1 | BIT2;
    P1SEL2 |= BIT1 | BIT2;
    UCA0CTL1 |= UCSWRST;
    UCA0CTL1 |= UCSSEL_2;
    UCA0BR0 = 104;
    UCA0BR1 = 0;
    UCA0MCTL = UCBRS0;
    UCA0CTL1 &= ~UCSWRST;
}

void configurarPWM_Timer1(void) {
    // Configura P2.4 para salida TA1.2
    P2DIR |= PWM_OUT;
    P2SEL |= PWM_OUT;
    P2SEL2 &= ~PWM_OUT;

    TA1CCR0 = 999;
    TA1CCTL2 = OUTMOD_7;
    TA1CCR2 = 0;
    TA1CTL = TASSEL_2 | MC_1 | TACLR;
}

void configurarEncoder(void) {
    P1IES &= ~ENC_A;
    P1IFG &= ~ENC_A;
    P1IE  |= ENC_A;
}

// =========================================================
// TIEMPOS Y SENSORES
// =========================================================

unsigned long millis(void) {
    unsigned long temp;
    __disable_interrupt();
    temp = millis_count;
    __enable_interrupt();
    return temp;
}

// NUEVA FUNCIÓN: Permite leer el ultrasónico con precisión
// sin afectar el PWM usando los registros del Timer0.
unsigned long micros(void) {
    unsigned long m;
    unsigned int t;
    __disable_interrupt();
    m = millis_count;
    t = TA0R;
    // Si la interrupción de desbordamiento ocurrió pero no se ha procesado
    if ((TA0CCTL0 & CCIFG) && (t < 500)) {
        m++;
    }
    __enable_interrupt();
    return (m * 1000) + t;
}

void setPWM(float pwm) {
    if (pwm < 0.0) pwm = 0.0;
    if (pwm > 255.0) pwm = 255.0;
    TA1CCR2 = (unsigned int)((pwm * 999.0) / 255.0);
}

float leerUltrasonicoCM(void) {
    P1OUT &= ~TRIG;
    __delay_cycles(2);
    P1OUT |= TRIG;
    __delay_cycles(10);
    P1OUT &= ~TRIG;

    unsigned long t0 = micros();
    while (!(P1IN & ECHO)) {
        if (micros() - t0 > 30000) return distancia_filtrada_mm / 10.0;
    }

    unsigned long start = micros();
    while (P1IN & ECHO) {
        if (micros() - start > 30000) break;
    }

    unsigned long duracion_us = micros() - start;
    return (duracion_us * 0.0343) / 2.0;
}

// =========================================================
// DRIVER LCD I2C
// =========================================================

void i2c_init(void) {
    P1SEL |= BIT6 | BIT7;
    P1SEL2 |= BIT6 | BIT7;
    UCB0CTL1 |= UCSWRST;
    UCB0CTL0 = UCMST | UCMODE_3 | UCSYNC;
    UCB0CTL1 = UCSSEL_2 | UCSWRST;
    UCB0BR0 = 10;
    UCB0BR1 = 0;
    UCB0I2CSA = LCD_ADDR;
    UCB0CTL1 &= ~UCSWRST;
}

void i2c_write(unsigned char data) {
    while (UCB0CTL1 & UCTXSTP);
    UCB0CTL1 |= UCTR | UCTXSTT;
    while (!(IFG2 & UCB0TXIFG));
    UCB0TXBUF = data;
    while (!(IFG2 & UCB0TXIFG));
    UCB0CTL1 |= UCTXSTP;
    IFG2 &= ~UCB0TXIFG;
}

void lcd_write_nibble(unsigned char nibble, unsigned char mode) {
    nibble |= mode | 0x08;
    i2c_write(nibble | 0x04);
    __delay_cycles(500);
    i2c_write(nibble & ~0x04);
    __delay_cycles(500);
}

void lcd_send_cmd(unsigned char cmd) {
    lcd_write_nibble(cmd & 0xF0, 0);
    lcd_write_nibble((cmd << 4) & 0xF0, 0);
}

void lcd_send_data(unsigned char data) {
    lcd_write_nibble(data & 0xF0, 0x01);
    lcd_write_nibble((data << 4) & 0xF0, 0x01);
}

void lcd_init(void) {
    __delay_cycles(50000);
    lcd_send_cmd(0x33);
    lcd_send_cmd(0x32);
    lcd_send_cmd(0x28);
    lcd_send_cmd(0x0C);
    lcd_send_cmd(0x01);
    __delay_cycles(2000);
}

void lcd_print(char *str) {
    while (*str) lcd_send_data(*str++);
}

void lcd_set_cursor(unsigned char row, unsigned char col) {
    lcd_send_cmd((row == 0 ? 0x80 : 0xC0) + col);
}

void lcd_print_float(float x) {
    long valor = (long)(x * 10.0 + 0.5);
    if (x < 0) { lcd_send_data('-'); valor = -valor; }

    long entero = valor / 10;
    int decimal = valor % 10;

    if (entero == 0) lcd_send_data('0');
    else {
        char s[6]; int i=0;
        while(entero > 0) { s[i++] = (entero % 10) + '0'; entero /= 10; }
        while(i > 0) lcd_send_data(s[--i]);
    }
    lcd_send_data('.');
    lcd_send_data(decimal + '0');
}

// =========================================================
// INTERRUPCIONES
// =========================================================

#pragma vector = TIMER0_A0_VECTOR
__interrupt void Timer0_A0_ISR(void) {
    millis_count++;
}

#pragma vector = PORT1_VECTOR
__interrupt void Port_1_ISR(void) {
    if (P1IFG & ENC_A) {
        contador++;
        P1IFG &= ~ENC_A;
    }
}

// =========================================================
// UART (FUNCIONES AÑADIDAS PARA QUE ENVIE LOS NUMEROS)
// =========================================================
void uart_putc(char c) {
    while (!(IFG2 & UCA0TXIFG));
    UCA0TXBUF = c;
}

void uart_print(const char *s) {
    while (*s) uart_putc(*s++);
}

void uart_print_long(long n) {
    char buffer[12];
    int i = 0;
    int j;

    if (n == 0) {
        uart_putc('0');
        return;
    }

    if (n < 0) {
        uart_putc('-');
        n = -n;
    }

    while (n > 0 && i < 11) {
        buffer[i++] = (n % 10) + '0';
        n /= 10;
    }

    for (j = i - 1; j >= 0; j--) {
        uart_putc(buffer[j]);
    }
}

void uart_print_float1(float x) {
    long valor;

    if (x < 0) {
        uart_putc('-');
        x = -x;
    }

    valor = (long)(x * 10.0 + 0.5);

    uart_print_long(valor / 10);
    uart_putc('.');
    uart_print_long(valor % 10);
}
