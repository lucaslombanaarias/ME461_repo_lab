//#############################################################################
// FILE:   Lab3_main.c
//
// TITLE:  ME461 Lab 3: Pulse-Width Modulation  SK + LLA
//   Exercise 1: EPWM12A dims and brightens LED1 (ramp code commented out in CPU Timer 2)
//   Exercise 2: EPWM2A/B drive the robot's DC motors with setEPWM2A/setEPWM2B (CPU Timer 2)
//   Exercise 3: EPWM8A/B drive the RC servos with setEPWM8A_RCServo/setEPWM8B_RCServo (CPU Timer 2)
//   Exercise 4: EPWM9A plays the Bad Piggies theme on the buzzer (CPU Timer 1)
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
//#include "song.h" // Exercise 4: replaced by our own song SK + LLA
#include "BadPiggies.h" // Exercise 4: Bad Piggies theme SK + LLA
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

// Count variables
uint32_t numTimer0calls = 0;
uint32_t numTimer1calls = 0;
uint32_t numTimer2calls = 0;
uint32_t numSWIcalls = 0;
extern uint32_t numRXA;
uint16_t UARTPrint = 0;
uint16_t LEDdisplaynum = 0;

//SK + LLA global variables
//int16_t updown = 1; // Exercise 1: 1 = count CMPA up, 0 = count CMPA down
int16_t updown_controleffort = 1; // Exercise 2: 1 = ramp motor command up, 0 = ramp down
int16_t updown_angle = 1; // Exercise 3: 1 = ramp servo angle up, 0 = ramp down
float controleffort = -10.0;
float angle = -90.0;
int song_index = 0; // Exercise 4: current position in songarray

void setEPWM2A(float controleffort);
void setEPWM2B(float controleffort);
void setEPWM8A_RCServo(float angle);
void setEPWM8B_RCServo(float angle);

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

    PieVectTable.EMIF_ERROR_INT = &SWI_isr;
    EDIS;    // This is needed to disable write to EALLOW protected registers


    // Initialize the CpuTimers Device Peripheral. This function can be
    // found in F2837xD_CpuTimers.c
    InitCpuTimers();

    // Configure CPU-Timer 0, 1, and 2 to interrupt every given period:
    // 200MHz CPU Freq,                       Period (in uSeconds)
    ConfigCpuTimer(&CpuTimer0, LAUNCHPAD_CPU_FREQUENCY, 10000);
    // Exercise 4 SK + LLA: changed CPU Timer 1 from the starter code's 20ms. Each song array entry is one sixteenth note.
    // The sheet music tempo is 156 quarter notes per minute, so one sixteenth = 60s / 156 / 4 = 96.154 ms.
    // 125 ms (the lab default) would play the song slower at 120 bpm.
    ConfigCpuTimer(&CpuTimer1, LAUNCHPAD_CPU_FREQUENCY, 96154); //96.154 milliseconds per sixteenth note for Bad Piggies at 156 bpm
    ConfigCpuTimer(&CpuTimer2, LAUNCHPAD_CPU_FREQUENCY, 1000); // SK + LLA: 1 millisecond, used for the Exercise 1-3 ramps

    // Enable CpuTimer Interrupt bit TIE
    CpuTimer0Regs.TCR.all = 0x4000;
    CpuTimer1Regs.TCR.all = 0x4000;
    CpuTimer2Regs.TCR.all = 0x4000;

	init_serialSCIA(&SerialA,115200);


    // Exercise 1 SK + LLA: EPWM12A setup to drive LED1 with a 20kHz PWM signal
    //TBCTL
    EPwm12Regs.TBCTL.bit.CTRMODE = 0; //count up mode
    EPwm12Regs.TBCTL.bit.FREE_SOFT = 3; //free run (2 or 3), so the PWM keeps running when a breakpoint stops the code
    EPwm12Regs.TBCTL.bit.PHSEN = 0; //disable phase loading
    EPwm12Regs.TBCTL.bit.CLKDIV = 0; //clock divide by 1, so TBCTR counts at 50MHz

    //TBCTR
    EPwm12Regs.TBCTR = 0; //start the time base counter at 0

    //TBPRD
    EPwm12Regs.TBPRD = 2500; //set period to 50 microseconds (50MHz / 2500 = 20kHz)
    //CMPA
    EPwm12Regs.CMPA.bit.CMPA = 0; //initially start the duty cycle at 0% (LED1 off)

    //AQCTLA
    EPwm12Regs.AQCTLA.bit.CAU = 1; //clear the pin (low) when TBCTR counts up to CMPA
    EPwm12Regs.AQCTLA.bit.ZRO = 2; //set the pin (high) when TBCTR is zero

    //TBPHS
    EPwm12Regs.TBPHS.bit.TBPHS = 0; //set the phase to zero (not used since PHSEN = 0, seen in TI examples)

    // Exercise 1 TA questions:
    // CLKDIV is 3 bits, so the smallest value is 0 and the largest is 7 (binary 111), which divides the clock by 2^7 = 128.
    // CAU is 2 bits so it can be 0-3. When TBCTR counts up to CMPA: 0 = do nothing, 1 = clear the pin low,
    //   2 = set the pin high, 3 = toggle the pin.
    // LED1: CMPA = TBPRD/2 is 50% duty so LED1 is about half as bright, CMPA = TBPRD is 100% duty so LED1 is fully on.
    // CLKDIV = 5 and TBPRD = 39062: 50MHz / 2^5 = 1.5625MHz, 39062 / 1.5625MHz = 25ms period (40Hz).
    //   That is slow enough to see LED1 flicker, which is why the carrier frequency matters.
 
    // Exercise 2 SK + LLA: EPWM2A/B setup to drive the DC motors with a 20kHz PWM signal (copied from the EPWM12A setup)
    // EPWM2A (GPIO2) drives the right motor, EPWM2B (GPIO3) drives the left motor. The PWM drives the H-bridge
    // direction pin: 50% duty = zero average = stopped, 100% = full torque forward, 0% = full torque backward,
    // 75% = forward at 50% torque. 20kHz is too fast for the motor to follow, so it only responds to the average.
    EPwm2Regs.TBPHS.bit.TBPHS = 0; //set the phase to zero
    EPwm2Regs.TBCTL.bit.CTRMODE = 0; //count up mode
    EPwm2Regs.TBCTL.bit.FREE_SOFT = 3; //free run, so the PWM keeps running when a breakpoint stops the code
    EPwm2Regs.TBCTL.bit.PHSEN = 0; //disable phase loading
    EPwm2Regs.TBCTL.bit.CLKDIV = 0; //clock divide by 1
    EPwm2Regs.TBCTR = 0; //start the time base counter at 0
    EPwm2Regs.TBPRD = 2500; //set period to 50 microseconds (50MHz / 2500 = 20kHz)
    EPwm2Regs.CMPA.bit.CMPA = 0; // A: Initially start the duty cycle at 0%. 
    EPwm2Regs.CMPB.bit.CMPB = 0; // B: Initially start the duty cycle at 0%. 
    EPwm2Regs.AQCTLA.bit.CAU = 1; // A: signal pin be cleared when the TBCTR register reaches the value in CMPA
    EPwm2Regs.AQCTLB.bit.CBU = 1; // B: signal pin be cleared when the TBCTR register reaches the value in CMPB
    EPwm2Regs.AQCTLA.bit.ZRO = 2; // A: pin be set when the TBCTR register is zero
    EPwm2Regs.AQCTLB.bit.ZRO = 2; // B: pin be set when the TBCTR register is zero


    // Exercise 3 SK + LLA: EPWM8A/B setup to drive the RC servos with a 50Hz PWM signal
    // Exercise 3 changed this block from the Exercise 1 copy: CLKDIV 0 -> 4, TBPRD 2500 -> 62500, CMPA/CMPB 0 -> 8% duty.
    // TBPRD is 16 bits (max 65535). At 50MHz a 50Hz period needs 1,000,000 counts, which doesn't fit, so we slow the clock
    // down with CLKDIV. Divide by 8 would need 125000 counts (still too big), divide by 16 needs 62500 (fits).
    EPwm8Regs.TBPHS.bit.TBPHS = 0; //set the phase to zero
    EPwm8Regs.TBCTL.bit.CTRMODE = 0; //count up mode
    EPwm8Regs.TBCTL.bit.FREE_SOFT = 3; //free run, so the PWM keeps running when a breakpoint stops the code
    EPwm8Regs.TBCTL.bit.PHSEN = 0; //disable phase loading
    EPwm8Regs.TBCTL.bit.CLKDIV = 4; //CLKDIV = 4 (binary 100) divides the clock by 2^4 = 16, so TBCTR counts at 3.125MHz
    EPwm8Regs.TBCTR = 0; //start the time base counter at 0
    EPwm8Regs.TBPRD = 62500; //set period to 20 milliseconds = 50Hz (3.125MHz / 50Hz = 62500)
    EPwm8Regs.CMPA.bit.CMPA = 0.08*EPwm8Regs.TBPRD; //start at 8% duty cycle = 0 degrees
    EPwm8Regs.CMPB.bit.CMPB = 0.08*EPwm8Regs.TBPRD; //start at 8% duty cycle = 0 degrees
    EPwm8Regs.AQCTLA.bit.CAU = 1; // A: signal pin be cleared when the TBCTR register reaches the value in CMPA
    EPwm8Regs.AQCTLB.bit.CBU = 1; // B: signal pin be cleared when the TBCTR register reaches the value in CMPB
    EPwm8Regs.AQCTLA.bit.ZRO = 2; // A: pin be set when the TBCTR register is zero
    EPwm8Regs.AQCTLB.bit.ZRO = 2; // B: pin be set when the TBCTR register is zero


    // Exercise 4 SK + LLA: EPWM9A setup to drive the buzzer with a 50% duty square wave, TBPRD sets the note
    // Exercise 4 changed this block from the Exercise 1 copy: CLKDIV 0 -> 1, CMPA commented out, CAU 1 -> 0, ZRO 2 -> 3.
    // Exercise 4 TA question, why TBPRD = ((50MHz/2)/2)/freq:
    //   CLKDIV = 1 so TBCTR counts at 50MHz/2 = 25MHz. ZRO = toggle flips the pin every time TBCTR resets to 0,
    //   so the pin is high for one TBPRD period and low for the next. One full square wave = 2 TBPRD periods,
    //   freq = 25MHz / (2*TBPRD)  ->  TBPRD = ((50MHz/2)/2)/freq.
    //   Example A4 = 440Hz: TBPRD = 12,500,000 / 440 = 28409 counts = 1.136ms high, then 1.136ms low,
    //   so one period is 2.273ms = 440Hz.
    //    ___________             ___________
    //   |           |           |           |
    //   |  TBPRD    |  TBPRD    |           |
    //___|           |___________|           |___
    //   |<------ 1 period ----->|
    EPwm9Regs.TBPHS.bit.TBPHS = 0; //set the phase to zero (not used since PHSEN = 0, kept to match the other channels)
    EPwm9Regs.TBCTL.bit.CTRMODE = 0; //count up mode
    EPwm9Regs.TBCTL.bit.FREE_SOFT = 3; //free run, so the PWM keeps running when a breakpoint stops the code
    EPwm9Regs.TBCTL.bit.PHSEN = 0; //disable phase loading
    EPwm9Regs.TBCTL.bit.CLKDIV = 1; //Exercise 4: divide by 2 (was 0), needed for the note #defines
    EPwm9Regs.TBCTR = 0; //start the time base counter at 0
    EPwm9Regs.TBPRD = 2500; //starting period, CPU Timer 1 changes TBPRD to each note of the song
    //EPwm9Regs.CMPA.bit.CMPA = 0; //Exercise 4: commented out, CMPA is not used since only TBPRD sets the frequency
    EPwm9Regs.AQCTLA.bit.CAU = 0; //Exercise 4: do nothing when TBCTR reaches CMPA (was 1 = clear)
    EPwm9Regs.AQCTLA.bit.ZRO = 3; //Exercise 4: toggle the pin when TBCTR = 0 (was 2 = set), this makes the 50% square wave
    

    // SK + LLA: set the PinMux so the PWM pins are driven by the EPWM peripheral instead of being GPIOs.
    // The mux index for each pin comes from the F28379D LaunchPad PinMux table.

    // Exercise 1: set the PinMux so EPWM12A is used instead of GPIO22 (mux index 5)
    GPIO_SetupPinMux(22, GPIO_MUX_CPU1, 5); //GPIO PinName, CPU, Mux Index

    // Exercise 2: set the PinMux so EPWM2A is used instead of GPIO2 (mux index 1)
    GPIO_SetupPinMux(2, GPIO_MUX_CPU1, 1); //GPIO PinName, CPU, Mux Index

    // Exercise 2: set the PinMux so EPWM2B is used instead of GPIO3 (mux index 1)
    GPIO_SetupPinMux(3, GPIO_MUX_CPU1, 1); //GPIO PinName, CPU, Mux Index

    // Exercise 3: set the PinMux so EPWM8A is used instead of GPIO14 (mux index 1)
    GPIO_SetupPinMux(14, GPIO_MUX_CPU1, 1); //GPIO PinName, CPU, Mux Index

    // Exercise 3: set the PinMux so EPWM8B is used instead of GPIO15 (mux index 1)
    GPIO_SetupPinMux(15, GPIO_MUX_CPU1, 1); //GPIO PinName, CPU, Mux Index

    // Exercise 4: set the PinMux so EPWM9A is used instead of GPIO16 (mux index 5)
    GPIO_SetupPinMux(16, GPIO_MUX_CPU1, 5); //GPIO PinName, CPU, Mux Index

    // Exercise 1 (code given in the lab): disable the pull-up resistors on the PWM output pins to save power
    EALLOW; // Below are protected registers
    GpioCtrlRegs.GPAPUD.bit.GPIO2 = 1; // For EPWM2A
    GpioCtrlRegs.GPAPUD.bit.GPIO3 = 1; // For EPWM2B
    GpioCtrlRegs.GPAPUD.bit.GPIO14 = 1; // For EPWM8A
    GpioCtrlRegs.GPAPUD.bit.GPIO15 = 1; // For EPWM8B
    GpioCtrlRegs.GPAPUD.bit.GPIO16 = 1; // For EPWM9A
    GpioCtrlRegs.GPAPUD.bit.GPIO22 = 1; // For EPWM12A
    EDIS;

    // Enable CPU int1 which is connected to CPU-Timer 0, CPU int13
    // which is connected to CPU-Timer 1, and CPU int 14, which is connected
    // to CPU-Timer 2:  int 12 is for the SWI.  
    IER |= M_INT1;
    IER |= M_INT8;  // SCIC SCID
    IER |= M_INT9;  // SCIA
    IER |= M_INT12;
    IER |= M_INT13;
    IER |= M_INT14;

    // Enable TINT0 in the PIE: Group 1 interrupt 7
    PieCtrlRegs.PIEIER1.bit.INTx7 = 1;
	// Enable SWI in the PIE: Group 12 interrupt 9
    PieCtrlRegs.PIEIER12.bit.INTx9 = 1;
	
	init_serialSCIC(&SerialC,115200);
	init_serialSCID(&SerialD,115200); // UART oscilloscope demo SK + LLA: UARTD transmits on GPIO104 (see RXAINT_recv_ready in F28379dSerial.c)
    // Enable global Interrupts and higher priority real-time debug events
    EINT;  // Enable Global interrupt INTM
    ERTM;  // Enable Global realtime interrupt DBGM

    
    // IDLE loop. Just sit and loop forever (optional):
    while(1)
    {
        if (UARTPrint == 1 ) {
			serial_printf(&SerialA,"Num Timer2:%ld Num SerialRX: %ld\r\n",numTimer2calls,numRXA);
            UARTPrint = 0;
        }
    }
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

//    if ((numTimer0calls%50) == 0) {
//        PieCtrlRegs.PIEIFR12.bit.INTx9 = 1;  // Manually cause the interrupt for the SWI
//    }

    if ((numTimer0calls%25) == 0) {
        //displayLEDletter(LEDdisplaynum); // Exercise 1 SK + LLA: commented out so we can see LED1 dim and brighten
        LEDdisplaynum++;
        if (LEDdisplaynum == 0xFFFF) {  // prevent roll over exception
            LEDdisplaynum = 0;
        }
    }

    if ((numTimer0calls%50) == 0) {
		// Blink LaunchPad Red LED
		GpioDataRegs.GPBTOGGLE.bit.GPIO34 = 1;
    }


    // Acknowledge this interrupt to receive more interrupts from group 1
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP1;
}

// cpu_timer1_isr - CPU Timer1 ISR
__interrupt void cpu_timer1_isr(void)
{
    // Exercise 4 SK + LLA: play the next note of the song each sixteenth note
    if(song_index<SONG_LENGTH){
        EPwm9Regs.TBPRD = songarray[song_index];
        song_index++;
    }
    //end of song: song_index stops at SONG_LENGTH so we never read past the end of songarray
    else{
    //switch GPIO16 from EPWM9A back to a GPIO and set it low so the buzzer does not make random noise
    GPIO_SetupPinMux(16, GPIO_MUX_CPU1, 0); //GPIO PinName, CPU, Mux Index
    GPIO_SetupPinOptions(16, GPIO_OUTPUT, GPIO_PUSHPULL); //GPIO16 as an output
    GpioDataRegs.GPACLEAR.bit.GPIO16 = 1; //set GPIO16 low so the buzzer is quiet
    }
    
    numTimer1calls++;
}

// cpu_timer2_isr CPU Timer2 ISR
__interrupt void cpu_timer2_isr(void)
{
	// Blink LaunchPad Blue LED
    GpioDataRegs.GPATOGGLE.bit.GPIO31 = 1;

    numTimer2calls++;

	if ((numTimer2calls % 400)== 0) {
		UARTPrint = 1;
    }
    // Exercise 1 SK + LLA: ramp LED1 brightness 0% -> 100% -> 0% by changing CMPA by one every 1ms
    // (commented out so the Exercise 2 and 3 ramps below could be tested)
    //if(updown == 1){
    //    EPwm12Regs.CMPA.bit.CMPA++;
    //    if(EPwm12Regs.CMPA.bit.CMPA >= EPwm12Regs.TBPRD){
    //        updown = 0;
    //    }
    //}
    //else{
    //    EPwm12Regs.CMPA.bit.CMPA--;
    //    if(EPwm12Regs.CMPA.bit.CMPA == 0){
    //        updown = 1;
    //    }
    //}

    // Exercise 2 SK + LLA: ramp the motor command -10 -> 10 -> -10 by 0.01 every 1ms (replaced the Exercise 1 ramp above)
    if(updown_controleffort == 1){
        controleffort+=0.01;
        if(controleffort>=10.0){
            controleffort = 10.0;
            updown_controleffort = 0;
        }
    }
    else{
        controleffort-=0.01;
        if(controleffort<=-10.0){
            controleffort = -10.0;
            updown_controleffort = 1;
        }
    }
    // Exercise 3 SK + LLA: ramp the servo angle -90 -> 90 -> -90 degrees by 0.01 every 1ms (same up/down idea as Exercise 1)
    if(updown_angle == 1){
        angle+=0.01;
        if(angle>=90.0){
            angle = 90.0;
            updown_angle = 0;
        }
    }
    else{
        angle-=0.01;
        if(angle<=-90.0){
            angle = -90.0;
            updown_angle = 1;
        }
    }
    setEPWM2A(controleffort);
    setEPWM2B(controleffort);
    setEPWM8B_RCServo(angle);
    setEPWM8A_RCServo(angle);
}


// Exercise 2 SK + LLA: control effort -10..10 -> 0%..100% duty cycle (0 = 50% = motor stopped)
// setEPWM2B flips the sign because the left motor is mounted opposite the right motor, so a positive
// control effort drives both wheels forward (robot moves forward with the caster in the back)
void setEPWM2A(float controleffort) {
    //saturate control effort to -10..10
    if (controleffort < -10.0) controleffort = -10.0;
    else if (controleffort > 10.0) controleffort = 10.0;

    //linearly scale -10..10 to 0..1 duty cycle
    float duty = (controleffort / 10.0) * 0.50 + 0.50;

    EPwm2Regs.CMPA.bit.CMPA = duty*EPwm2Regs.TBPRD; //set duty cycle (float to int truncates)
}
void setEPWM2B(float controleffort) {
    controleffort = -controleffort; //flip sign so the left motor spins the same way as the right
    //saturate control effort to -10..10
    if (controleffort < -10.0) controleffort = -10.0;
    else if (controleffort > 10.0) controleffort = 10.0;

    //linearly scale -10..10 to 0..1 duty cycle
    float duty = (controleffort / 10.0) * 0.50 + 0.50;

    EPwm2Regs.CMPB.bit.CMPB = duty*EPwm2Regs.TBPRD; //set duty cycle (float to int truncates)
}

// Exercise 3 SK + LLA: angle -90..90 degrees -> 4%..12% duty cycle (0 degrees = 8%)
void setEPWM8A_RCServo(float angle){
    //saturate angle to -90..90 degrees
    if (angle < -90.0) angle = -90.0;
    else if (angle > 90.0) angle = 90.0;

    //linearly scale -90..90 degrees to 4%..12% duty cycle
    float duty = (angle / 90.0) * 0.04 + 0.08; //-90 -> 4%, 0 -> 8%, 90 -> 12%
    EPwm8Regs.CMPA.bit.CMPA = duty*EPwm8Regs.TBPRD; //set duty cycle
}

void setEPWM8B_RCServo(float angle){
    //saturate angle to -90..90 degrees
    if (angle < -90.0) angle = -90.0;
    else if (angle > 90.0) angle = 90.0;

    //linearly scale -90..90 degrees to 4%..12% duty cycle
    float duty = (angle / 90.0) * 0.04 + 0.08; //-90 -> 4%, 0 -> 8%, 90 -> 12%
    EPwm8Regs.CMPB.bit.CMPB = duty*EPwm8Regs.TBPRD; //set duty cycle
}