//#############################################################################
// FILE:   lab5_main.c
//
// TITLE:  ME 461 Lab 5, SPI Serial Port and the MPU-9250 IMU
//
// LLA + SK: Which code goes with which exercise
//   Ex 1) SPIB setup, SPIB_isr() and the SPIB_RX interrupt setup in main(). Timer 0 sent
//         0x4A3B and 0xB517 every 10 ms so we could scope SS, SCLK, MOSI and MISO.
//         The SPIB setup now lives in setupSpib() (Step 1). The original Ex 1 lines are
//         kept as comments in main() and cpu_timer0_isr().
//   Ex 2) Every 20 ms, send 0x00DA plus two PWM commands (ramping 0 to 3000 and back by 10)
//         to the DAN28027 and get back its two ADC readings (joystick X and Y). This code is
//         commented out in cpu_timer0_isr(), SPIB_isr() and the print in main(). To run it
//         again, uncomment it, comment out the Ex 3 code, set Timer 0 back to 20000 us and
//         set TXDLY back to 16.
//   Ex 3) The active code. setupSpib() initializes the MPU-9250, cpu_timer0_isr() starts a
//         read every 1 ms, SPIB_isr() reads and scales accel and gyro, main() prints every 200 ms.
//
// LLA + SK: What we learned
//   - SPI is full duplex. Every 16-bit word written to SPITXBUF also clocks a word into the
//     RX FIFO, so we always read back as many words as we sent, even the ones we throw away.
//   - RXFFIL has to equal the number of words sent, so SPIB_isr() only runs once the whole
//     transfer is done. That is also the point where slave select goes back high.
//   - Slave select picks which chip is listening: GPIO9 for the DAN28027, GPIO66 for the MPU-9250.
//   - Each chip has its own protocol. The DAN28027 needs the 0x00DA start word and 16 SPI clocks
//     between words (TXDLY = 16). The MPU-9250 needs no delay (TXDLY = 0).
//   - MPU-9250 registers are 8 bits but we send 16 bits at a time. The first word holds the
//     address and one data byte, and the address auto-increments, so every word after that
//     holds two registers. Setting bit 15 (0x8000) turns a write into a read.
//   - Starting a read at 0x3A gets accel X/Y/Z, temperature and gyro X/Y/Z in one slave select
//     cycle. Temperature sits between accel and gyro, so it has to be read too.
//   - Raw readings are 16-bit signed. With +-4 g and +-250 deg/s ranges, we scale by 4/32768
//     and 250/32768.
//   - The accel offset registers (XA_OFFS, YA_OFFS, ZA_OFFS) are 15-bit with 0.98 mg steps.
//     We zeroed them, then tuned them until each axis read close to 0 g at rest.
//#############################################################################

// Included Files
#include <stdio.h>
#include <stdlib.h>
#include <stdarg.h>
#include <string.h>
#include <math.h>
#include <limits.h>
#include "F28x_Project.h"
#include "driverlib.h"
#include "device.h"
#include "F28379dSerial.h"
#include "LEDPatterns.h"
#include "song.h"
#include "dsp.h"
#include "fpu32/fpu_rfft.h"

#define PI          3.1415926535897932384626433832795
#define TWOPI       6.283185307179586476925286766559
#define HALFPI      1.5707963267948966192313216916398
// The Launchpad's CPU Frequency set to 200 you should not change this value
#define LAUNCHPAD_CPU_FREQUENCY 200


// Interrupt Service Routines predefinition
__interrupt void cpu_timer0_isr(void);
__interrupt void cpu_timer1_isr(void);
__interrupt void cpu_timer2_isr(void);
__interrupt void SWI_isr(void);
__interrupt void SPIB_isr(void); //LLA + SK: Ex 1) SPIB RX interrupt predefinition

// Count variables
uint32_t numTimer0calls = 0;
uint32_t numTimer1calls = 0;
uint32_t numTimer2calls = 0;
uint32_t numSWIcalls = 0;
extern uint32_t numRXA;
uint16_t UARTPrint = 0;
uint16_t LEDdisplaynum = 0;
uint16_t updown_LED = 1; //LLA + SK: Ex 2) 1 = ramp PWM up, 0 = ramp PWM down
uint16_t ex2level = 0; //LLA + SK: Ex 2) PWM command sent to DAN28027 (0 to 3000)

float dan_adc1_volts = 0; //LLA + SK: Ex 2) DAN28027 ADC1 (joystick X) in volts
float dan_adc2_volts = 0; //LLA + SK: Ex 2) DAN28027 ADC2 (joystick Y) in volts

//LLA + SK: Ex 3) MPU-9250 readings after scaling, accel in g and gyro in deg/s. Temperature stays raw
float scaled_accelx = 0; float scaled_accely = 0; float scaled_accelz = 0;
float scaled_gyrox = 0; float scaled_gyroy = 0; float scaled_gyroz = 0; int16_t temperature = 0;



void setupSpib(void);
void main(void)
{
    // PLL, WatchDog, enable Peripheral Clocks
    // This example function is found in the F2837xD_SysCtrl.c file.
    InitSysCtrl();

    InitGpio();
	
	// Blue LED on LaunchPad
    GPIO_SetupPinMux(31, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(31, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPASET.bit.GPIO31 = 1;

	// Red LED on LaunchPad
    GPIO_SetupPinMux(34, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(34, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPBSET.bit.GPIO34 = 1;

	// LED1 and PWM Pin
    GPIO_SetupPinMux(22, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(22, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPACLEAR.bit.GPIO22 = 1;
	
	// LED2
    GPIO_SetupPinMux(94, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(94, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPCCLEAR.bit.GPIO94 = 1;

	// LED3
    GPIO_SetupPinMux(95, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(95, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPCCLEAR.bit.GPIO95 = 1;

	// LED4
    GPIO_SetupPinMux(97, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(97, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPDCLEAR.bit.GPIO97 = 1;

	// LED5
    GPIO_SetupPinMux(111, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(111, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPDCLEAR.bit.GPIO111 = 1;

	// LED6
    GPIO_SetupPinMux(130, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(130, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPECLEAR.bit.GPIO130 = 1;

	// LED7	
    GPIO_SetupPinMux(131, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(131, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPECLEAR.bit.GPIO131 = 1;

	// LED8
    GPIO_SetupPinMux(25, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(25, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPACLEAR.bit.GPIO25 = 1;

	// LED9
    GPIO_SetupPinMux(26, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(26, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPACLEAR.bit.GPIO26 = 1;

	// LED10
    GPIO_SetupPinMux(27, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(27, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPACLEAR.bit.GPIO27 = 1;

	// LED11	
    GPIO_SetupPinMux(60, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(60, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPBCLEAR.bit.GPIO60 = 1;

	// LED12	
    GPIO_SetupPinMux(61, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(61, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPBCLEAR.bit.GPIO61 = 1;

	// LED13
    GPIO_SetupPinMux(157, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(157, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPECLEAR.bit.GPIO157 = 1;

	// LED14
    GPIO_SetupPinMux(158, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(158, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPECLEAR.bit.GPIO158 = 1;
	
	// LED15
    GPIO_SetupPinMux(159, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(159, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPECLEAR.bit.GPIO159 = 1;

	// LED16
    GPIO_SetupPinMux(160, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(160, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPFCLEAR.bit.GPIO160 = 1;

    //WIZNET Reset
    GPIO_SetupPinMux(0, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(0, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPASET.bit.GPIO0 = 1;

    //ESP8266 Reset
    GPIO_SetupPinMux(1, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(1, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPASET.bit.GPIO1 = 1;

	//SPIRAM  CS  Chip Select
    GPIO_SetupPinMux(19, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(19, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPASET.bit.GPIO19 = 1;

    //DRV8874 #1 DIR  Direction
    GPIO_SetupPinMux(29, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(29, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPASET.bit.GPIO29 = 1;

    //DRV8874 #2 DIR  Direction
    GPIO_SetupPinMux(32, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(32, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPBSET.bit.GPIO32 = 1;

    //DAN28027  CS  Chip Select
    GPIO_SetupPinMux(9, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(9, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPASET.bit.GPIO9 = 1;
	
    //MPU9250  CS  Chip Select
    GPIO_SetupPinMux(66, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(66, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
	
	//WIZNET  CS  Chip Select
    GPIO_SetupPinMux(125, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(125, GPIO_OUTPUT, GPIO_PUSHPULL);
    GpioDataRegs.GPDSET.bit.GPIO125 = 1;
	
    //PushButton 1
    GPIO_SetupPinMux(4, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(4, GPIO_INPUT, GPIO_PULLUP);

    //PushButton 2
    GPIO_SetupPinMux(5, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(5, GPIO_INPUT, GPIO_PULLUP);

    //PushButton 3
    GPIO_SetupPinMux(6, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(6, GPIO_INPUT, GPIO_PULLUP);

    //PushButton 4
    GPIO_SetupPinMux(7, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(7, GPIO_INPUT, GPIO_PULLUP);
	
	//Joy Stick Pushbutton
    GPIO_SetupPinMux(8, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(8, GPIO_INPUT, GPIO_PULLUP);


    // Clear all interrupts and initialize PIE vector table:
    // Disable CPU interrupts
    DINT;

    // Initialize the PIE control registers to their default state.
    // The default state is all PIE interrupts disabled and flags
    // are cleared.
    // This function is found in the F2837xD_PieCtrl.c file.
    InitPieCtrl();

    // Disable CPU interrupts and clear all CPU interrupt flags:
    IER = 0x0000;
    IFR = 0x0000;

    // Initialize the PIE vector table with pointers to the shell Interrupt
    // Service Routines (ISR).
    // This will populate the entire table, even if the interrupt
    // is not used in this example.  This is useful for debug purposes.
    // The shell ISR routines are found in F2837xD_DefaultIsr.c.
    // This function is found in F2837xD_PieVect.c.
    InitPieVectTable();

    // Interrupts that are used in this example are re-mapped to
    // ISR functions found within this project
    EALLOW;  // This is needed to write to EALLOW protected registers
    PieVectTable.TIMER0_INT = &cpu_timer0_isr;
    PieVectTable.TIMER1_INT = &cpu_timer1_isr;
    PieVectTable.TIMER2_INT = &cpu_timer2_isr;
    PieVectTable.SCIA_RX_INT = &RXAINT_recv_ready;
    PieVectTable.SCIB_RX_INT = &RXBINT_recv_ready;
    PieVectTable.SCIC_RX_INT = &RXCINT_recv_ready;
    PieVectTable.SCID_RX_INT = &RXDINT_recv_ready;
    PieVectTable.SCIA_TX_INT = &TXAINT_data_sent;
    PieVectTable.SCIB_TX_INT = &TXBINT_data_sent;
    PieVectTable.SCIC_TX_INT = &TXCINT_data_sent;
    PieVectTable.SCID_TX_INT = &TXDINT_data_sent;
    PieVectTable.SPIB_RX_INT = &SPIB_isr; //LLA + SK: Ex 1) map SPIB RX interrupt to SPIB_isr
    PieVectTable.EMIF_ERROR_INT = &SWI_isr;
    EDIS;    // This is needed to disable write to EALLOW protected registers


    // Initialize the CpuTimers Device Peripheral. This function can be
    // found in F2837xD_CpuTimers.c
    InitCpuTimers();

    // Configure CPU-Timer 0, 1, and 2 to interrupt every given period:
    // 200MHz CPU Freq,                       Period (in uSeconds)
    ConfigCpuTimer(&CpuTimer0, LAUNCHPAD_CPU_FREQUENCY, 1000); //LLA + SK: Ex 3) 1 ms. Was 20 ms in Ex 2 and 10 ms in Ex 1
    ConfigCpuTimer(&CpuTimer1, LAUNCHPAD_CPU_FREQUENCY, 20000);
    ConfigCpuTimer(&CpuTimer2, LAUNCHPAD_CPU_FREQUENCY, 40000);

    // Enable CpuTimer Interrupt bit TIE
    CpuTimer0Regs.TCR.all = 0x4000;
    CpuTimer1Regs.TCR.all = 0x4000;
    CpuTimer2Regs.TCR.all = 0x4000;

	init_serialSCIA(&SerialA,115200);
    setupSpib(); //LLA + SK: Ex 3) SPIB and MPU-9250 setup, has to run before interrupts are enabled
    //LLA + SK: Ex 1) SPIB pin and register setup with the ??? filled in. Cut into setupSpib() for Ex 3
    // GPIO_SetupPinMux(9, GPIO_MUX_CPU1, 0); // Set as GPIO9 and used as DAN28027 SS
    // GPIO_SetupPinOptions(9, GPIO_OUTPUT, GPIO_PUSHPULL); // Make GPIO9 an Output Pin
    // GpioDataRegs.GPASET.bit.GPIO9 = 1; //Initially Set GPIO9/SS High so DAN28027 is not selected
    // GPIO_SetupPinMux(66, GPIO_MUX_CPU1, 0); // Set as GPIO66 and used as MPU-9250 SS
    // GPIO_SetupPinOptions(66, GPIO_OUTPUT, GPIO_PUSHPULL); // Make GPIO66 an Output Pin
    // GpioDataRegs.GPCSET.bit.GPIO66 = 1; //Initially Set GPIO66/SS High so MPU-9250 is not selected
    // GPIO_SetupPinMux(63, GPIO_MUX_CPU1, 15); //Set GPIO63 pin to SPISIMOB
    // GPIO_SetupPinMux(64, GPIO_MUX_CPU1, 15); //Set GPIO64 pin to SPISOMIB
    // GPIO_SetupPinMux(65, GPIO_MUX_CPU1, 15); //Set GPIO65 pin to SPICLKB
    // EALLOW;
    // GpioCtrlRegs.GPBPUD.bit.GPIO63 = 0; // Enable Pull-ups on SPI PINs Recommended by TI for SPI Pins
    // GpioCtrlRegs.GPCPUD.bit.GPIO64 = 0;
    // GpioCtrlRegs.GPCPUD.bit.GPIO65 = 0;
    // GpioCtrlRegs.GPBQSEL2.bit.GPIO63 = 3; // Set I/O pin to asynchronous mode recommended for SPI
    // GpioCtrlRegs.GPCQSEL1.bit.GPIO64 = 3; // Set I/O pin to asynchronous mode recommended for SPI
    // GpioCtrlRegs.GPCQSEL1.bit.GPIO65 = 3; // Set I/O pin to asynchronous mode recommended for SPI
    // EDIS;
    // // ---------------------------------------------------------------------------
    // SpibRegs.SPICCR.bit.SPISWRESET = 0; // Put SPI in Reset
    // SpibRegs.SPICTL.bit.CLK_PHASE = 1; //This happens to be the mode for both the DAN28027 and
    // SpibRegs.SPICCR.bit.CLKPOLARITY = 0; //The MPU-9250, Mode 01.
    // SpibRegs.SPICTL.bit.MASTER_SLAVE = 1; // Set to SPI Master
    // SpibRegs.SPICCR.bit.SPICHAR = 0xF; // Set to transmit and receive 16-bits each write to SPITXBUF
    // SpibRegs.SPICTL.bit.TALK = 1; // Enable transmission
    // SpibRegs.SPIPRI.bit.FREE = 1; // Free run, continue SPI operation
    // SpibRegs.SPICTL.bit.SPIINTENA = 0; // Disables the SPI interrupt
    // SpibRegs.SPIBRR.bit.SPI_BIT_RATE = 49; // Set SCLK bit rate to 1 MHz so 1us period. SPI base clock is
    // // 50MHZ. And this setting divides that base clock to create SCLK’s period
    // SpibRegs.SPISTS.all = 0x0000; // Clear status flags just in case they are set for some reason
    // SpibRegs.SPIFFTX.bit.SPIRST = 1;// Pull SPI FIFO out of reset, SPI FIFO can resume transmit or receive.
    // SpibRegs.SPIFFTX.bit.SPIFFENA = 1; // Enable SPI FIFO enhancements
    // SpibRegs.SPIFFTX.bit.TXFIFO = 0; // Write 0 to reset the FIFO pointer to zero, and hold in reset
    // SpibRegs.SPIFFTX.bit.TXFFINTCLR = 1; // Write 1 to clear SPIFFTX[TXFFINT] flag just in case it is set
    // SpibRegs.SPIFFRX.bit.RXFIFORESET = 0; // Write 0 to reset the FIFO pointer to zero, and hold in reset
    // SpibRegs.SPIFFRX.bit.RXFFOVFCLR = 1; // Write 1 to clear SPIFFRX[RXFFOVF] just in case it is set
    // SpibRegs.SPIFFRX.bit.RXFFINTCLR = 1; // Write 1 to clear SPIFFRX[RXFFINT] flag just in case it is set
    // SpibRegs.SPIFFRX.bit.RXFFIENA = 1; // Enable the RX FIFO Interrupt. RXFFST >= RXFFIL
    // SpibRegs.SPIFFCT.bit.TXDLY = 16; //Set delay between transmits to 16 spi clocks. Needed by DAN28027 chip
    // SpibRegs.SPICCR.bit.SPISWRESET = 1; // Pull the SPI out of reset
    // SpibRegs.SPIFFTX.bit.TXFIFO = 1; // Release transmit FIFO from reset.
    // SpibRegs.SPIFFRX.bit.RXFIFORESET = 1; // Re-enable receive FIFO operation
    // SpibRegs.SPICTL.bit.SPIINTENA = 1; // Enables SPI interrupt. !! I don’t think this is needed. Need to Test
    // SpibRegs.SPIFFRX.bit.RXFFIL = 16; //Interrupt Level to 16 words received into FIFO causes interrupt.

    // Enable CPU int1 which is connected to CPU-Timer 0, CPU int13
    // which is connected to CPU-Timer 1, and CPU int 14, which is connected
    // to CPU-Timer 2:  int 12 is for the SWI.  
    IER |= M_INT1;
    IER |= M_INT8;  // SCIC SCID
    IER |= M_INT9;  // SCIA
    IER |= M_INT12;
    IER |= M_INT13;
    IER |= M_INT14;
    IER |= M_INT6; //LLA + SK: Ex 1) INT6 for SPIB RX

    // Enable TINT0 in the PIE: Group 1 interrupt 7
    PieCtrlRegs.PIEIER1.bit.INTx7 = 1;
	// Enable SWI in the PIE: Group 12 interrupt 9
    PieCtrlRegs.PIEIER12.bit.INTx9 = 1;
    //LLA + SK: Ex 1) Enable SPIB_RX in the PIE: Group 6 interrupt 3
    PieCtrlRegs.PIEIER6.bit.INTx3 = 1;
	
	init_serialSCIC(&SerialC,115200);
	init_serialSCID(&SerialD,115200);
    // Enable global Interrupts and higher priority real-time debug events
    EINT;  // Enable Global interrupt INTM
    ERTM;  // Enable Global realtime interrupt DBGM

    
    // IDLE loop. Just sit and loop forever (optional):
    while(1)
    {
        if (UARTPrint == 1 ) {
			//serial_printf(&SerialA,"ADC1: %.3f V  ADC2: %.3f V\r\n",dan_adc1_volts,dan_adc2_volts); //LLA + SK: Ex 2) print joystick volts
            serial_printf(&SerialA,"Ax: %.3fg  Ay: %.3fg  Az: %.3fg  Temp: %.3d  Gx: %.3f deg/s  Gy: %.3f deg/s  Gz: %.3f deg/s\r\n",scaled_accelx, scaled_accely, scaled_accelz, temperature, scaled_gyrox, scaled_gyroy, scaled_gyroz); //LLA + SK: Ex 3) print accel (g), raw temperature and gyro (deg/s)
            UARTPrint = 0;
        }
    }
}
//LLA + SK: Ex 1) SPIB RX FIFO interrupt, runs once RXFFIL words are received
int16_t spi = 0; //LLA + SK: first reply word, not used (Ex 2: reply to 0x00DA, Ex 3: reply to 0xBA00)
int16_t spivalue1 = 0;
int16_t spivalue2 = 0;

//LLA + SK: Ex 3) raw 16-bit readings straight from the MPU-9250
int16_t accelx = 0; int16_t accely = 0; int16_t accelz = 0;
int16_t gyrox = 0; int16_t gyroy = 0; int16_t gyroz = 0; 

__interrupt void SPIB_isr(void) {

//LLA + SK: Ex 2) DAN28027 version of this ISR, commented out for Ex 3
/*
    spi = SpibRegs.SPIRXBUF; //LLA + SK: Ex 2) first word is garbage from the 0x00DA start command
    spivalue1 = SpibRegs.SPIRXBUF; //LLA + SK: Ex 2) ADC1 reading (Ex 1: first word received)
    spivalue2 = SpibRegs.SPIRXBUF; //LLA + SK: Ex 2) ADC2 reading (Ex 1: second word received)

    //LLA + SK: Ex 2) 12-bit ADC counts to volts, 0 -> 0 V and 4095 -> 3.3 V
    dan_adc1_volts = spivalue1*(3.3/4095.0);
    dan_adc2_volts = spivalue2*(3.3/4095.0);

    SpibRegs.SPIFFRX.bit.RXFFOVFCLR = 1; // Clear Overflow flag just in case of an overflow
    SpibRegs.SPIFFRX.bit.RXFFINTCLR = 1; // Clear RX FIFO Interrupt flag so next interrupt will happen
    GpioDataRegs.GPASET.bit.GPIO9 = 1; //LLA + SK: Ex 1) SS high to end the transfer and deselect the DAN28027
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP6; // Acknowledge INT6 PIE interrupt
*/
    //LLA + SK: Ex 3) 8 words came back, one for each word sent in cpu_timer0_isr()
    spi = SpibRegs.SPIRXBUF; //LLA + SK: Ex 3) reply to the 0xBA00 read command, low byte is INT_STATUS (0x3A), not used
    accelx = SpibRegs.SPIRXBUF; //LLA + SK: Ex 3) ACCEL_XOUT_H:L (0x3B, 0x3C)
    accely = SpibRegs.SPIRXBUF; //LLA + SK: Ex 3) ACCEL_YOUT_H:L (0x3D, 0x3E)
    accelz = SpibRegs.SPIRXBUF; //LLA + SK: Ex 3) ACCEL_ZOUT_H:L (0x3F, 0x40)
    temperature = SpibRegs.SPIRXBUF; //LLA + SK: Ex 3) TEMP_OUT_H:L (0x41, 0x42), left as raw counts
    gyrox = SpibRegs.SPIRXBUF; //LLA + SK: Ex 3) GYRO_XOUT_H:L (0x43, 0x44)
    gyroy = SpibRegs.SPIRXBUF; //LLA + SK: Ex 3) GYRO_YOUT_H:L (0x45, 0x46)
    gyroz = SpibRegs.SPIRXBUF; //LLA + SK: Ex 3) GYRO_ZOUT_H:L (0x47, 0x48)

    //LLA + SK: Ex 3) scale accel readings to units of g , -32768 -> -4g and 32768 -> 4g
    scaled_accelx = accelx*(4.0/32768.0); 
    scaled_accely = accely*(4.0/32768.0); 
    scaled_accelz = accelz*(4.0/32768.0); 

    //LLA + SK: Ex 3) scale gyro readings to units of deg/second  , -32768 -> -250deg/s and 32768 -> 250deg/s
    scaled_gyrox = gyrox*(250.0/32768.0); 
    scaled_gyroy = gyroy*(250.0/32768.0); 
    scaled_gyroz = gyroz*(250.0/32768.0); 
    

    SpibRegs.SPIFFRX.bit.RXFFOVFCLR = 1; // Clear Overflow flag just in case of an overflow
    SpibRegs.SPIFFRX.bit.RXFFINTCLR = 1; // Clear RX FIFO Interrupt flag so next interrupt will happen
    GpioDataRegs.GPCSET.bit.GPIO66 = 1; //LLA + SK: Ex 3) SS high to end the transfer and deselect the MPU-9250
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP6; // Acknowledge INT6 PIE interrupt
}

// SWI_isr,  Using this interrupt as a Software started interrupt
__interrupt void SWI_isr(void) {

    // These three lines of code allow SWI_isr, to be interrupted by other interrupt functions
	// making it lower priority than all other Hardware interrupts.  
	PieCtrlRegs.PIEACK.all = PIEACK_GROUP12;
    asm("       NOP");                    // Wait one cycle
    EINT;                                 // Clear INTM to enable interrupts
	
	
	
    // Insert SWI ISR Code here.......
	
	
    numSWIcalls++;
    
    DINT;

}

// cpu_timer0_isr - CPU Timer0 ISR
__interrupt void cpu_timer0_isr(void)
{
    numTimer0calls++;

//LLA + SK: Ex 1 and Ex 2) DAN28027 version of this ISR, commented out for Ex 3
/*
//    if ((numTimer0calls%50) == 0) {
//        PieCtrlRegs.PIEIFR12.bit.INTx9 = 1;  // Manually cause the interrupt for the SWI
//    }
    GpioDataRegs.GPACLEAR.bit.GPIO9 = 1; //LLA + SK: Ex 1) SS low to select the DAN28027
    SpibRegs.SPIFFRX.bit.RXFFIL = 3; //LLA + SK: Ex 2) interrupt after 3 words received (was 2 in Ex 1)
    SpibRegs.SPITXBUF = 0x00DA; //LLA + SK: Ex 2) DAN28027 start command, always the first word
    //LLA + SK: Ex 1) two test words to scope SPI
    //SpibRegs.SPITXBUF = 0x4A3B; // 0x4A3B and 0xB517 have no special meaning. Wanted to send
    //SpibRegs.SPITXBUF = 0xB517; // something so you can see the ones and zeros on the Logic Analyser.
    // if ((numTimer0calls%25) == 0) {
    //     displayLEDletter(LEDdisplaynum);
    //     LEDdisplaynum++;
    //     if (LEDdisplaynum == 0xFFFF) {  // prevent roll over exception
    //         LEDdisplaynum = 0;
    //     }
    // }

    if ((numTimer0calls%50) == 0) {
		// Blink LaunchPad Red LED
		GpioDataRegs.GPBTOGGLE.bit.GPIO34 = 1;
    }
    //LLA + SK: Ex 2) ramp PWM by 10 every 20 ms, 0 up to 3000 then back down to 0
    if(updown_LED == 1){
        ex2level+=10; //Increase by 10 from 0 to 3k
        if(ex2level >= 3000){
            updown_LED = 0;
        }
    }
    else{
        ex2level-=10;//decrease by 10 from 3k to 0
        if(ex2level == 0){
            updown_LED = 1;
        }
    }
    SpibRegs.SPITXBUF = ex2level; //LLA + SK: Ex 2) PWM1 command, ADC1 comes back
    SpibRegs.SPITXBUF = ex2level; //LLA + SK: Ex 2) PWM2 command, ADC2 comes back
    //LLA + SK: Ex 2) print every 100 ms (5 x 20 ms)
    if ((numTimer0calls%5) == 0) {
        UARTPrint = 1;
    }
*/

    //LLA + SK: starter code, fires the SWI once a second (1000 x 1 ms). Not needed for this lab
    if ((numTimer0calls%1000) == 0) {
        PieCtrlRegs.PIEIFR12.bit.INTx9 = 1;  // Manually cause the interrupt for the SWI
    }

    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1; //LLA + SK: Ex 3) pull SS low to select the MPU-9250
    SpibRegs.SPIFFRX.bit.RXFFIL = 8; //LLA + SK: Ex 3) interrupt after 8 words, one for each word sent below

    SpibRegs.SPITXBUF = ((0x8000) | (0x3A00)); //LLA + SK: Ex 3) read (bit 15 set) starting at 0x3A, the register before ACCEL_XOUT_H
    SpibRegs.SPITXBUF = 0x0; //LLA + SK: Ex 3) dummy word, clocks out accel X
    SpibRegs.SPITXBUF = 0x0; //LLA + SK: Ex 3) dummy word, clocks out accel Y
    SpibRegs.SPITXBUF = 0x0; //LLA + SK: Ex 3) dummy word, clocks out accel Z
    SpibRegs.SPITXBUF = 0x0; //LLA + SK: Ex 3) dummy word, clocks out temperature (it sits between accel and gyro)
    //SpibRegs.SPITXBUF = ((0x8000) | (0x4200)); //LLA + SK: not needed, the address keeps auto-incrementing into the gyro registers
    SpibRegs.SPITXBUF = 0x0; //LLA + SK: Ex 3) dummy word, clocks out gyro X
    SpibRegs.SPITXBUF = 0x0; //LLA + SK: Ex 3) dummy word, clocks out gyro Y
    SpibRegs.SPITXBUF = 0x0; //LLA + SK: Ex 3) dummy word, clocks out gyro Z
    

    
    //LLA + SK: Ex 3) print every 200 ms (200 x 1 ms)
    if ((numTimer0calls%200) == 0) {
        UARTPrint = 1;
    }
    // Acknowledge this interrupt to receive more interrupts from group 1
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP1;
}

// cpu_timer1_isr - CPU Timer1 ISR
__interrupt void cpu_timer1_isr(void)
{
		
    numTimer1calls++;
}

// cpu_timer2_isr CPU Timer2 ISR
__interrupt void cpu_timer2_isr(void)
{
	// Blink LaunchPad Blue LED
    GpioDataRegs.GPATOGGLE.bit.GPIO31 = 1;

    numTimer2calls++;
	
	//LLA + SK: Ex 2) print moved to Timer 0, this was every 400 ms
	// if ((numTimer2calls % 10) == 0) {
	// 	UARTPrint = 1;
	// }
}


void setupSpib(void){
    int16_t temp = 0;
    //LLA + SK: Ex 3) Step 1, the Ex 1 SPIB setup moved here from main()
    // // CUT!! and paste here all the SpibRegs initializations you found for part 3. For the MPU-9250 you
    // need to change the TXdelay, time in between each transfer, to 0. Also don’t forget to CUT!! and paste
    // the GPIO settings for GPIO9, 63, 64, 65, 66 which are also a part of the SPIB setup.
    GPIO_SetupPinMux(9, GPIO_MUX_CPU1, 0); // Set as GPIO9 and used as DAN28027 SS
    GPIO_SetupPinOptions(9, GPIO_OUTPUT, GPIO_PUSHPULL); // Make GPIO9 an Output Pin
    GpioDataRegs.GPASET.bit.GPIO9 = 1; //Initially Set GPIO9/SS High so DAN28027 is not selected
    GPIO_SetupPinMux(66, GPIO_MUX_CPU1, 0); // Set as GPIO66 and used as MPU-9250 SS
    GPIO_SetupPinOptions(66, GPIO_OUTPUT, GPIO_PUSHPULL); // Make GPIO66 an Output Pin
    GpioDataRegs.GPCSET.bit.GPIO66 = 1; //Initially Set GPIO66/SS High so MPU-9250 is not selected
    GPIO_SetupPinMux(63, GPIO_MUX_CPU1, 15); //Set GPIO63 pin to SPISIMOB
    GPIO_SetupPinMux(64, GPIO_MUX_CPU1, 15); //Set GPIO64 pin to SPISOMIB
    GPIO_SetupPinMux(65, GPIO_MUX_CPU1, 15); //Set GPIO65 pin to SPICLKB
    EALLOW;
    GpioCtrlRegs.GPBPUD.bit.GPIO63 = 0; // Enable Pull-ups on SPI PINs Recommended by TI for SPI Pins
    GpioCtrlRegs.GPCPUD.bit.GPIO64 = 0;
    GpioCtrlRegs.GPCPUD.bit.GPIO65 = 0;
    GpioCtrlRegs.GPBQSEL2.bit.GPIO63 = 3; // Set I/O pin to asynchronous mode recommended for SPI
    GpioCtrlRegs.GPCQSEL1.bit.GPIO64 = 3; // Set I/O pin to asynchronous mode recommended for SPI
    GpioCtrlRegs.GPCQSEL1.bit.GPIO65 = 3; // Set I/O pin to asynchronous mode recommended for SPI
    EDIS;
    // ---------------------------------------------------------------------------
    SpibRegs.SPICCR.bit.SPISWRESET = 0; // Put SPI in Reset
    SpibRegs.SPICTL.bit.CLK_PHASE = 1; //This happens to be the mode for both the DAN28027 and
    SpibRegs.SPICCR.bit.CLKPOLARITY = 0; //The MPU-9250, Mode 01.
    SpibRegs.SPICTL.bit.MASTER_SLAVE = 1; // Set to SPI Master
    SpibRegs.SPICCR.bit.SPICHAR = 0xF; // Set to transmit and receive 16-bits each write to SPITXBUF
    SpibRegs.SPICTL.bit.TALK = 1; // Enable transmission
    SpibRegs.SPIPRI.bit.FREE = 1; // Free run, continue SPI operation
    SpibRegs.SPICTL.bit.SPIINTENA = 0; // Disables the SPI interrupt
    SpibRegs.SPIBRR.bit.SPI_BIT_RATE = 49; // Set SCLK bit rate to 1 MHz so 1us period. SPI base clock is
    // 50MHZ. And this setting divides that base clock to create SCLK’s period
    SpibRegs.SPISTS.all = 0x0000; // Clear status flags just in case they are set for some reason
    SpibRegs.SPIFFTX.bit.SPIRST = 1;// Pull SPI FIFO out of reset, SPI FIFO can resume transmit or receive.
    SpibRegs.SPIFFTX.bit.SPIFFENA = 1; // Enable SPI FIFO enhancements
    SpibRegs.SPIFFTX.bit.TXFIFO = 0; // Write 0 to reset the FIFO pointer to zero, and hold in reset
    SpibRegs.SPIFFTX.bit.TXFFINTCLR = 1; // Write 1 to clear SPIFFTX[TXFFINT] flag just in case it is set
    SpibRegs.SPIFFRX.bit.RXFIFORESET = 0; // Write 0 to reset the FIFO pointer to zero, and hold in reset
    SpibRegs.SPIFFRX.bit.RXFFOVFCLR = 1; // Write 1 to clear SPIFFRX[RXFFOVF] just in case it is set
    SpibRegs.SPIFFRX.bit.RXFFINTCLR = 1; // Write 1 to clear SPIFFRX[RXFFINT] flag just in case it is set
    SpibRegs.SPIFFRX.bit.RXFFIENA = 1; // Enable the RX FIFO Interrupt. RXFFST >= RXFFIL
    SpibRegs.SPICCR.bit.SPISWRESET = 1; // Pull the SPI out of reset
    SpibRegs.SPIFFTX.bit.TXFIFO = 1; // Release transmit FIFO from reset.
    SpibRegs.SPIFFRX.bit.RXFIFORESET = 1; // Re-enable receive FIFO operation
    SpibRegs.SPICTL.bit.SPIINTENA = 1; // Enables SPI interrupt. !! I don’t think this is needed. Need to Test
    SpibRegs.SPIFFRX.bit.RXFFIL = 16; //Interrupt Level to 16 words received into FIFO causes interrupt.


    SpibRegs.SPICCR.bit.SPICHAR = 0xF;
    SpibRegs.SPIFFCT.bit.TXDLY = 0x00; //LLA + SK: Ex 3) no delay between words for the MPU-9250 (the DAN28027 needed 16)
    //---------------------------------------------------------------------------------------------------

    //LLA + SK: Ex 3) Step 2
    // perform a multiple 16-bit transfer to initialize MPU-9250 registers 0x13,0x14,0x15,0x16
    // 0x17, 0x18, 0x19, 0x1A, 0x1B, 0x1C 0x1D, 0x1E, 0x1F. Use only one SS low to high for all these writes
    // some code is given, most you have to fill you yourself.
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1; // Slave Select Low
    // // Perform the number of needed writes to SPITXBUF to write to all 13 registers. Remember we are sending
    // 16-bit transfers, and each of the MPU-9250 registers are 8 bits. The first 16 bits contains 8 bits to
    // indicate that the SPI should write to a given start address and another 8 bits which is the value to
    // write to that register. The additional 16bit transfers will not contain an address but just the two
    // 8bit bytes of the next two registers. Think this through and look at the example source code given to
    // you in the MPU-9250 SPI Programming Tips document.
    //LLA + SK: Ex 3) 13 registers fit in 7 words. The first word is address 0x13 plus its data, and
    // since the address auto-increments, every word after that is the data for the next 2 registers.
    // To address 00x13 write 0x00
    SpibRegs.SPITXBUF = 0x1300;
    // To address 00x14 write 0x00
    // To address 00x15 write 0x00
    SpibRegs.SPITXBUF = 0x0000;
    // To address 00x16 write 0x00
    // To address 00x17 write 0x00
    SpibRegs.SPITXBUF = 0x0000;
    // To address 00x18 write 0x00
    // To address 00x19 write 0x13
    SpibRegs.SPITXBUF = 0x0013;
    // To address 00x1A write 0x02
    // To address 00x1B write 0x00
    SpibRegs.SPITXBUF = 0x0200;
    // To address 00x1C write 0x08
    // To address 00x1D write 0x06
    SpibRegs.SPITXBUF = 0x0806;
    // To address 00x1E write 0x00
    // To address 00x1F write 0x00
    SpibRegs.SPITXBUF = 0x0000;

    // wait for the correct number of 16-bit values to be received into the RX FIFO
    while(SpibRegs.SPIFFRX.bit.RXFFST != 7);
    GpioDataRegs.GPCSET.bit.GPIO66 = 1; // Slave Select High
    //LLA + SK: Ex 3) read all 7 received words to empty the RX FIFO, they are not used
    temp = SpibRegs.SPIRXBUF;
    temp = SpibRegs.SPIRXBUF;
    temp = SpibRegs.SPIRXBUF;
    temp = SpibRegs.SPIRXBUF;
    temp = SpibRegs.SPIRXBUF;
    temp = SpibRegs.SPIRXBUF;
    temp = SpibRegs.SPIRXBUF;

    DELAY_US(10); // Delay 10us to allow time for the MPU-2950 to get ready for next transfer.

    //LLA + SK: Ex 3) Step 3. Same idea, 7 registers fit in 4 words
    // perform a multiple 16-bit transfer to initialize MPU-9250 registers 0x23,0x24,0x25,0x26
    // 0x27, 0x28, 0x29.
    // some code is given, most you have to fill you yourself.
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1; // Slave Select Low
    // Perform the number of needed writes to SPITXBUF to write to all 7 registers
    // To address 00x23 write 0x00
    SpibRegs.SPITXBUF = 0x2300;
    // To address 00x24 write 0x40
    // To address 00x25 write 0x8C
    SpibRegs.SPITXBUF = 0x408C; // autoincrementing the register, this sends to 24 and 25
    // To address 00x26 write 0x02
    // To address 00x27 write 0x88
    SpibRegs.SPITXBUF = 0x0288;
    // To address 00x28 write 0x0C
    // To address 00x29 write 0x0A
    SpibRegs.SPITXBUF = 0x0C0A;
    // wait for the correct number of 16-bit values to be received into the RX FIFO
    while(SpibRegs.SPIFFRX.bit.RXFFST != 4);
    GpioDataRegs.GPCSET.bit.GPIO66 = 1; // Slave Select High
    //LLA + SK: Ex 3) read all 4 received words to empty the RX FIFO, they are not used
    temp = SpibRegs.SPIRXBUF;
    temp = SpibRegs.SPIRXBUF;
    temp = SpibRegs.SPIRXBUF;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10); // Delay 10us to allow time for the MPU-2950 to get ready for next transfer.

    //LLA + SK: Ex 3) Step 4
    // perform a single 16-bit transfer to initialize MPU-9250 register 0x2A
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    // Write to address 0x2A the value 0x81
    SpibRegs.SPITXBUF = 0x2A81;
    // wait for one byte to be received
    while(SpibRegs.SPIFFRX.bit.RXFFST !=1);
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);


    // The Remainder of this code is given to you and you do not need to make any changes.
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x3800 | 0x0001); // 0x3800
    while(SpibRegs.SPIFFRX.bit.RXFFST !=1);
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x3A00 | 0x0001); // 0x3A00
    while(SpibRegs.SPIFFRX.bit.RXFFST !=1);
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x6400 | 0x0001); // 0x6400
    while(SpibRegs.SPIFFRX.bit.RXFFST !=1);
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x6700 | 0x0003); // 0x6700
    while(SpibRegs.SPIFFRX.bit.RXFFST !=1);
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x6A00 | 0x0020); // 0x6A00
    while(SpibRegs.SPIFFRX.bit.RXFFST !=1);
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x6B00 | 0x0001); // 0x6B00
    while(SpibRegs.SPIFFRX.bit.RXFFST !=1);
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x7500 | 0x0071); // 0x7500
    while(SpibRegs.SPIFFRX.bit.RXFFST !=1);
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    //LLA + SK: Ex 3) Accelerometer offsets: 0x77/0x78 (XA), 0x7A/0x7B (YA), 0x7D/0x7E (ZA), high byte first.
    // Each offset is a 15-bit signed number stored in bits 15:1 of its high:low pair, 0.98 mg per step.
    // Defaults were XA = -2679, YA = 2173, ZA = 4264. We set all of them to 0 first, then tuned them
    // so each axis reads close to 0 g at rest. Final values:
    //   XA = 0xE928 -> -2924, YA = 0x10FA -> 2173 (same as the default), ZA = 0x246E -> 4663
    // These were tuned on our robot's IMU. A different board would need new values.
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x7700 | 0x00E9); // 0x7700
    while(SpibRegs.SPIFFRX.bit.RXFFST !=1);
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x7800 | 0x0028); // 0x7800
    while(SpibRegs.SPIFFRX.bit.RXFFST !=1);
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x7A00 | 0x0010); // 0x7A00
    while(SpibRegs.SPIFFRX.bit.RXFFST !=1);
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x7B00 | 0x00FA); // 0x7B00
    while(SpibRegs.SPIFFRX.bit.RXFFST !=1);
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x7D00 | 0x0024); // 0x7D00
    while(SpibRegs.SPIFFRX.bit.RXFFST !=1);
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x7E00 | 0x006E); // 0x7E00
    while(SpibRegs.SPIFFRX.bit.RXFFST !=1);
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(50);
    // Enable SPIB interrupt
    // Clear SPIB interrupt source just in case it was issued due to any of the above initializations.
    SpibRegs.SPIFFRX.bit.RXFFOVFCLR=1; // Clear Overflow flag
    SpibRegs.SPIFFRX.bit.RXFFINTCLR=1; // Clear Interrupt flag
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP6;
}
