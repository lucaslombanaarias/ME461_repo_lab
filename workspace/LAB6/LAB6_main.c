//#############################################################################
// FILE:   LAB6_main.c
//
// TITLE:  ME 461 Lab 6, DC Motor Speed Control and Steering a Robot Car
//
// LLA + SK: Which code goes with which exercise
//   Ex 1) EPWM5 triggers ADCA every 1 ms. ADCA_ISR filters the joystick and starts
//         the IMU read. SPIB_isr posts SWI_isr every 4 ms.
//   Ex 2) init_eQEPs(), readEncLeft(), readEncRight(). Wheel angle (rad) and distance (m).
//   Ex 3) setEPWM2A/B drive the motors. SWI_isr finds each wheel's speed (m/s).
//   Ex 4) PI speed control for each wheel in SWI_isr, with anti-windup.
//   Ex 5) Steering: turn error couples the two wheels. Keys a/s/d/f/w/x in F28379dSerial.c.
//   Ex 6) SWI_isr gets Vref and turn from Python and sends the pose back every 52 ms.
//   Ex 7) SWI_isr finds the pose (x, y, bearing) from the wheel angles.
//   Ex 8) Right wall following with the CAN distance sensors. Turn it on with the 'r' key
//         or SendValue3 = 1 in Python, off with 'x' or SendValue3 = 0. While it runs it
//         sets Vref and turn every 4 ms, so the keys and Python can't steer. turn is
//         limited to +-turn_saturation. RecvValue4-8 in Python show the sensor distances.
//         SendValue4-8 set KPright, KPfront, threshold1, threshold2, turn_saturation and
//         SendValue1 sets the speed while wall following, so we can tune without rebuilding.
//
// LLA + SK: What we learned
//   - Chaining interrupts (EPWM5 -> ADCA -> SPIB -> SWI) means sensors are fresh before control runs.
//   - SWI_isr is low priority, so hardware interrupts can cut in while it runs.
//   - Encoder: 100 slits x 4 (quadrature) x 30 (gears) = 12000 counts per wheel turn.
//   - Speed = (position now - position 4 ms ago) / 0.004.
//   - Check motor and encoder signs before building a controller.
//   - A bigger Ki gets to Vref faster but overshoots more.
//   - The integral keeps growing when the motor can't move (windup). Shrinking it while
//     the command is saturated fixes the overspeed after.
//   - The turn error sets how much faster one wheel goes than the other. The average speed stays at Vref.
//   - Dead reckoning assumes no wheel slip, so the pose error grows the longer we drive.
//   - Wall following is just two P controllers. A front wall switches to the left turn one.
//   - Limiting turn (turn_saturation) keeps a big distance error, like the right wall ending,
//     from spinning the robot. Turning earlier (threshold1) and harder (KPfront) fixed the corners.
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

#include "F28379dCAN.h"

// Interrupt Service Routines predefinition
__interrupt void cpu_timer0_isr(void);
__interrupt void cpu_timer1_isr(void);
__interrupt void cpu_timer2_isr(void);
__interrupt void SWI_isr(void);
__interrupt void SPIB_isr(void);
void setupSpib(void);

extern uint32_t dis_1;
extern uint32_t dis_3;

extern uint32_t measure_status_1;
extern uint32_t measure_status_3;


// Count variables
uint32_t numTimer0calls = 0;
uint32_t numTimer1calls = 0;
uint32_t numTimer2calls = 0;
uint32_t numSWIcalls = 0;
extern uint32_t numRXA;
uint16_t UARTPrint = 0;
uint16_t LEDdisplaynum = 0;
int16_t accelx_raw = 0;
int16_t accely_raw = 0;
int16_t accelz_raw = 0;
int16_t gyrox_raw = 0;
int16_t gyroy_raw = 0;
int16_t gyroz_raw = 0;

float accelx = 0;
float accely = 0;
float accelz = 0;

float gyrox = 0;
float gyroy = 0;
float gyroz = 0;

// LLA + SK: Ex 1) raw joystick ADC values
int16_t adca0result;
int16_t adca1result;
int32_t adcacount;

int32_t SpibNumCalls = 0;
// LLA + SK: Ex 1) joystick volts (xk) and filtered volts (yk)
float xk0 = 0;
float xk1 = 0;
float xk0_array[22] = {0};
float xk1_array[22] = {0};

float yk0 = 0;
float yk1 = 0;
// LLA + SK: Ex 1) 21st order low pass filter from Lab 4
float b[22] = {-4.3821884069440866e-04,
	6.0807670026235064e-04,
	3.1406253912868204e-03,
	8.7768009786225315e-03,
	1.8745713870486094e-02,
	3.3384353372803752e-02,
	5.1837442737665093e-02,
	7.2071154861486783e-02,
	9.1222809663499521e-02,
	1.0620981157506326e-01,
	1.1444142968951818e-01,
	1.1444142968951818e-01,
	1.0620981157506326e-01,
	9.1222809663499521e-02,
	7.2071154861486783e-02,
	5.1837442737665093e-02,
	3.3384353372803752e-02,
	1.8745713870486094e-02,
	8.7768009786225315e-03,
	3.1406253912868204e-03,
	6.0807670026235064e-04,
	-4.3821884069440866e-04};

// LLA + SK: Ex 2) wheel angles (rad)
float LeftWheel = 0;
float RightWheel = 0;

// LLA + SK: Ex 2) rad per meter. Pushed the robot 0.5 m and read 8.43 rad, so 8.43*2 = 16.86.
// This matches the wheel radius: 1/16.86 = 0.0593 m = Rwh
float LW_RadperMeter = 16.86;
float RW_RadperMeter = 16.86;
// LLA + SK: Ex 2) wheel distance (m)
float LW_dist = 0;
float RW_dist = 0;

// LLA + SK: motor commands, -10 to 10. Ex 3 set these to 5, Ex 4 PI sets them now
float uLeft = 0.0;
float uRight = 0.0;

// LLA + SK: Ex 3) position now (K), 4 ms ago (K_1), and speed (m/s)
float PosLeft_K = 0;
float PosLeft_K_1 = 0;
float VLeftK = 0;

float PosRight_K = 0;
float PosRight_K_1 = 0;
float VRightK = 0;

// LLA + SK: Ex 4) PI speed control
float Vref = 0.0;  //target speed (m/s). Starts at 0 so the robot sits still at power-up. Ex 8 sets its own speed (vel_right, vfront)
float Kp = 3.0;
float Ki = 25.0; //also tried 5 and 15. 25 reaches Vref fastest
float eLeftK = 0.0; //left error now
float eLeftK_1 = 0.0; //left error 4 ms ago
float ILeftK = 0.0; //left integral now
float ILeftK_1 = 0.0; //left integral 4 ms ago
float eRightK = 0.0; //same for the right wheel
float eRightK_1 = 0.0;
float IRightK = 0.0;
float IRightK_1 = 0.0;

// LLA + SK: Ex 5) steering
float turn = 0.0; //turn setpoint, + turns left
float KPturn = 3.0; //turn gain
float eTurn = 0.0; //turn error

// LLA + SK: Ex 6) values from Python and the pose sent back. printPY3 = wall following on/off,
// printPY4-8 = wall following gains (Ex 8)
float printPY3 = 0;
float printPY4 = 0;
float printPY5 = 0;
float printPY6 = 0;
float printPY7 = 0;
float printPY8 = 0;
float x = 0;
float y = 0;
float bearing = 0;
extern uint16_t NewPYData;
extern float fromPYvalues[PYNUM_TOFROM_FLOATS];
extern PYSendFloats_t DataToPython;
extern char PYsenddata[PYNUM_TOFROM_FLOATS*4+2];
extern uint16_t newLinuxCommands;
extern float LinuxCommands[CMDNUM_FROM_FLOATS];

// LLA + SK: Ex 7) pose. Wr and Rwh are the starting values from the manual
float Wr = 0.173; //robot width (m)
float Rwh = 0.0593; //wheel radius (m)
float LeftWheel_1 = 0.0; //wheel angles 4 ms ago (rad)
float RightWheel_1 = 0.0;
float omegaR = 0.0; //wheel speeds (rad/s)
float omegaL = 0.0;
float omegaAvg = 0.0;
float xdot = 0.0; //robot speed in x and y (m/s)
float ydot = 0.0;
float xdot_1 = 0.0; //same, 4 ms ago
float ydot_1 = 0.0;

// LLA + SK: Ex 8) wall following. Distances are in mm. Started with the manual's values,
// then tuned KPfront, threshold1 and turn_saturation so it turns the corners cleanly
float KPright = 0.001; //right wall gain
float KPfront = 0.0003; //front wall (left turn) gain. Manual: 0.0002, raised so it turns harder
float ref_right = 200.0; //distance to keep from the right wall
float ref_front = 1400.0; //front distance the left turn aims for
float threshold1 = 350.0; //front wall closer than this, start turning left. Manual: 300, raised so it turns earlier
float threshold2 = 700.0; //front wall farther than this, go back to right wall following
float turn_saturation = 0.35; //largest turn allowed while wall following. Started at 0.5, lowered for smoother turns

float vel_right = 0.25; //speed while right wall following (m/s)
float vfront = 0.25; //speed while turning left (m/s)
float distright = 0.0; //right sensor reading
float distfront = 0.0; //front sensor reading

int16_t right_wall_follow = 1; //1 = follow right wall, 0 = turning left away from a front wall. Starts at 1 so it begins on the right wall
int16_t wallFollowOn = 0; //1 = wall following steers, 0 = keys/Python steer. 'r' or SendValue3 = 1 turns it on

// LLA + SK: our function predefinitions
__interrupt void ADCA_ISR (void);
void init_eQEPs(void);
float readEncLeft(void);
float readEncRight(void);
void setEPWM2A(float controleffort);
void setEPWM2B(float controleffort);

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

    // Initialize the CAN controller
    InitCANB();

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
    PieVectTable.SPIB_RX_INT = &SPIB_isr;
    PieVectTable.ADCA1_INT = &ADCA_ISR; // LLA + SK: Ex 1) ADCA1 runs ADCA_ISR


    PieVectTable.EMIF_ERROR_INT = &SWI_isr;

    PieVectTable.CANB0_INT = &can_isr;

    EDIS;    // This is needed to disable write to EALLOW protected registers


    // Initialize the CpuTimers Device Peripheral. This function can be
    // found in F2837xD_CpuTimers.c
    InitCpuTimers();

    // Configure CPU-Timer 0, 1, and 2 to interrupt every given period:
    // 200MHz CPU Freq,                       Period (in uSeconds)
    ConfigCpuTimer(&CpuTimer0, LAUNCHPAD_CPU_FREQUENCY, 1000);
    ConfigCpuTimer(&CpuTimer1, LAUNCHPAD_CPU_FREQUENCY, 20000);
    ConfigCpuTimer(&CpuTimer2, LAUNCHPAD_CPU_FREQUENCY, 40000);

    // Enable CpuTimer Interrupt bit TIE
    CpuTimer0Regs.TCR.all = 0x4000;
    CpuTimer1Regs.TCR.all = 0x4000;
    CpuTimer2Regs.TCR.all = 0x4000;

	init_serialSCIA(&SerialA,115200);
    init_eQEPs(); // LLA + SK: Ex 2) encoder setup
    setupSpib();

    // LLA + SK: Ex 3) EPWM2 from Lab 3, 20 kHz PWM for the motors
    // EPWM2A = right motor, EPWM2B = left motor. 50% duty = stopped
    EPwm2Regs.TBPHS.bit.TBPHS = 0; //set the phase to zero
    EPwm2Regs.TBCTL.bit.CTRMODE = 0; //count up mode
    EPwm2Regs.TBCTL.bit.FREE_SOFT = 3; //free run, keeps going at breakpoints
    EPwm2Regs.TBCTL.bit.PHSEN = 0; //disable phase loading
    EPwm2Regs.TBCTL.bit.CLKDIV = 0; //clock divide by 1
    EPwm2Regs.TBCTR = 0; //start the counter at 0
    EPwm2Regs.TBPRD = 2500; //50MHz / 2500 = 20kHz
    EPwm2Regs.CMPA.bit.CMPA = 0; // A: start at 0% duty
    EPwm2Regs.CMPB.bit.CMPB = 0; // B: start at 0% duty
    EPwm2Regs.AQCTLA.bit.CAU = 1; // A: clear pin at CMPA
    EPwm2Regs.AQCTLB.bit.CBU = 1; // B: clear pin at CMPB
    EPwm2Regs.AQCTLA.bit.ZRO = 2; // A: set pin at zero
    EPwm2Regs.AQCTLB.bit.ZRO = 2; // B: set pin at zero

    // LLA + SK: Ex 1) EPWM5 from Lab 4, triggers ADCA every 1 ms
    EALLOW;
    EPwm5Regs.ETSEL.bit.SOCAEN = 0; // Disable SOC on A group
    EPwm5Regs.TBCTL.bit.CTRMODE = 3; // freeze counter
    EPwm5Regs.ETSEL.bit.SOCASEL = 2; // Select Event when counter equal to PRD
    EPwm5Regs.ETPS.bit.SOCAPRD = 1; // Generate pulse on 1st event (“pulse” is the same as “trigger”)
    EPwm5Regs.TBCTR = 0x0; // Clear counter
    EPwm5Regs.TBPHS.bit.TBPHS = 0x0000; // Phase is 0
    EPwm5Regs.TBCTL.bit.PHSEN = 0; // Disable phase loading
    EPwm5Regs.TBCTL.bit.CLKDIV = 0; // divide by 1 50Mhz Clock
    EPwm5Regs.TBPRD = 50000; // 1 ms period (50MHz / 50000 = 1kHz)
    // Notice here that we are not setting CMPA or CMPB because we are not using the PWM signal
    EPwm5Regs.ETSEL.bit.SOCAEN = 1; //enable SOCA
    EPwm5Regs.TBCTL.bit.CTRMODE = 0; //unfreeze, and enter up count mode
    EDIS;
    //end of EPWM5 setup


    // LLA + SK: Ex 1) ADC setup from Lab 4
    EALLOW;
    //write configurations for all ADCs ADCA, ADCB, ADCC, ADCD
    AdcaRegs.ADCCTL2.bit.PRESCALE = 6; //set ADCCLK divider to /4
    AdcbRegs.ADCCTL2.bit.PRESCALE = 6; //set ADCCLK divider to /4
    AdccRegs.ADCCTL2.bit.PRESCALE = 6; //set ADCCLK divider to /4
    AdcdRegs.ADCCTL2.bit.PRESCALE = 6; //set ADCCLK divider to /4
    AdcSetMode(ADC_ADCA, ADC_RESOLUTION_12BIT, ADC_SIGNALMODE_SINGLE); //read calibration settings
    AdcSetMode(ADC_ADCB, ADC_RESOLUTION_12BIT, ADC_SIGNALMODE_SINGLE); //read calibration settings
    AdcSetMode(ADC_ADCC, ADC_RESOLUTION_12BIT, ADC_SIGNALMODE_SINGLE); //read calibration settings
    AdcSetMode(ADC_ADCD, ADC_RESOLUTION_12BIT, ADC_SIGNALMODE_SINGLE); //read calibration settings
    //Set pulse positions to late
    AdcaRegs.ADCCTL1.bit.INTPULSEPOS = 1;
    AdcbRegs.ADCCTL1.bit.INTPULSEPOS = 1;
    AdccRegs.ADCCTL1.bit.INTPULSEPOS = 1;
    AdcdRegs.ADCCTL1.bit.INTPULSEPOS = 1;
    //power up the ADCs
    AdcaRegs.ADCCTL1.bit.ADCPWDNZ = 1;
    AdcbRegs.ADCCTL1.bit.ADCPWDNZ = 1;
    AdccRegs.ADCCTL1.bit.ADCPWDNZ = 1;
    AdcdRegs.ADCCTL1.bit.ADCPWDNZ = 1;
    //delay for 1ms to allow ADC time to power up
    DELAY_US(1000);
    //Select the channels to convert and end of conversion flag
    // LLA + SK: Ex 1) ADCA reads the joystick. SOC0 = A2 (X), SOC1 = A3 (Y), both triggered by EPWM5
    AdcaRegs.ADCSOC0CTL.bit.CHSEL = 2; //SOC0 converts ADCINA2 (joystick X)
    AdcaRegs.ADCSOC0CTL.bit.ACQPS = 99; //sample window is acqps + 1 SYSCLK cycles = 500ns
    AdcaRegs.ADCSOC0CTL.bit.TRIGSEL = 0x0D;// EPWM5 ADCSOCA (13 = 0x0D) triggers SOC0
    AdcaRegs.ADCSOC1CTL.bit.CHSEL = 3; //SOC1 converts ADCINA3 (joystick Y)
    AdcaRegs.ADCSOC1CTL.bit.ACQPS = 99; //sample window is acqps + 1 SYSCLK cycles = 500ns
    AdcaRegs.ADCSOC1CTL.bit.TRIGSEL =  0x0D;// EPWM5 ADCSOCA triggers SOC1
    AdcaRegs.ADCINTSEL1N2.bit.INT1SEL = 1; //SOC1 is last, so ADCA1 fires after both are done
    AdcaRegs.ADCINTSEL1N2.bit.INT1E = 1; //enable INT1 flag
    AdcaRegs.ADCINTFLGCLR.bit.ADCINT1 = 1; //make sure INT1 flag is cleared

    // LLA + SK: ADCB microphone from Lab 4. Not used in Lab 6 (EPWM7 is not set up)
    AdcbRegs.ADCSOC0CTL.bit.CHSEL = 4; //SOC0 converts ADCINB4 (microphone)
    AdcbRegs.ADCSOC0CTL.bit.ACQPS = 99; //sample window is acqps + 1 SYSCLK cycles = 500ns
    AdcbRegs.ADCSOC0CTL.bit.TRIGSEL = 0x11; // EPWM7 ADCSOCA (17 = 0x11) triggers SOC0
    AdcbRegs.ADCINTSEL1N2.bit.INT1SEL = 0; //SOC0 sets the ADCB1 flag
    AdcbRegs.ADCINTSEL1N2.bit.INT1E = 1; //enable INT1 flag
    AdcbRegs.ADCINTFLGCLR.bit.ADCINT1 = 1; //make sure INT1 flag is cleared
    EDIS;

    //end of ADC setup

    // LLA + SK: Ex 3) GPIO2 = EPWM2A, GPIO3 = EPWM2B (mux index 1)
    GPIO_SetupPinMux(2, GPIO_MUX_CPU1, 1);
    GPIO_SetupPinMux(3, GPIO_MUX_CPU1, 1);
	
    // Enable CPU int1 which is connected to CPU-Timer 0, CPU int13
    // which is connected to CPU-Timer 1, and CPU int 14, which is connected
    // to CPU-Timer 2:  int 12 is for the SWI.  
    IER |= M_INT1;
	IER |= M_INT6;
    IER |= M_INT8;  // SCIC SCID
    IER |= M_INT9;  // SCIA  CANB
    IER |= M_INT12;
    IER |= M_INT13;
    IER |= M_INT14;

    // Enable TINT0 in the PIE: Group 1 interrupt 7
    PieCtrlRegs.PIEIER1.bit.INTx7 = 1;
	// Enable SWI in the PIE: Group 12 interrupt 9
    PieCtrlRegs.PIEIER12.bit.INTx9 = 1;
	PieCtrlRegs.PIEIER6.bit.INTx3 = 1;  //SPiB
    // Enable CANB in the PIE: Group 9 interrupt 7
    PieCtrlRegs.PIEIER9.bit.INTx7 = 1;
    // Enable the CAN interrupt signal
    CanbRegs.CAN_GLB_INT_EN.bit.GLBINT0_EN = 1;

    // LLA + SK: Ex 1) enable ADCA1 in the PIE (group 1, interrupt 1)
    PieCtrlRegs.PIEIER1.bit.INTx1 = 1;

	
	init_serialSCIC(&SerialC,115200);
	init_serialSCID(&SerialD,115200);
    // Enable global Interrupts and higher priority real-time debug events
    EINT;  // Enable Global interrupt INTM
    ERTM;  // Enable Global realtime interrupt DBGM
    
	SetCANMessagesForIRSensor();
	
    // IDLE loop. Just sit and loop forever (optional):
    while(1)
    {
        if (UARTPrint == 1 ) {
			//serial_printf(&SerialA,"Num Timer2:%ld Num SerialRX: %ld\r\n",numTimer2calls,numRXA);
			//serial_printf(&SerialA,"a:%.3f,%.3f,%.3f  g:%.3f,%.3f,%.3f\r\n",accelx,accely,accelz,gyrox,gyroy,gyroz);
			//serial_printf(&SerialA,"D1 %ld D2 %ld",dis_1,dis_3);
            //serial_printf(&SerialA,"St1 %ld St2 %ld\n\r",measure_status_1,measure_status_3); // LLA + SK: Ex 1) CAN sensor status, 0 = good
			//serial_printf(&SerialA,"JoyX %.2f JoyY %.2f\r\n",yk0,yk1); // LLA + SK: Ex 1) filtered joystick (V)

            //serial_printf(&SerialA,"LW Rad %.2f RW Rad %.2f\r\n",LeftWheel,RightWheel); // LLA + SK: Ex 2) one wheel turn should read 2pi
            //serial_printf(&SerialA,"LW Dist %.2f RW Dist %.2f\r\n",LW_dist,RW_dist); // LLA + SK: Ex 2) wheel distance (m)
            serial_printf(&SerialA,"vRef %.2f uL %.2f uR %.2f vL %.2f vR %.2f\r\n",Vref, uLeft, uRight, VLeftK, VRightK); // LLA + SK: Ex 4) target speed, motor commands and wheel speeds (m/s)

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
	
    // LLA + SK: Ex 2) wheel angles (rad) and distances (m)
    LeftWheel = readEncLeft();
    RightWheel = readEncRight();

    LW_dist = LeftWheel/LW_RadperMeter;
    RW_dist = RightWheel/RW_RadperMeter;

    // LLA + SK: Ex 3) speed (m/s) = change in position / 4 ms
    PosLeft_K = LW_dist;
    PosRight_K = RW_dist;
    VLeftK = (PosLeft_K - PosLeft_K_1)/0.004;
    VRightK = (PosRight_K - PosRight_K_1)/0.004;


    // LLA + SK: Ex 8) bad sensor reading = max distance
    if (measure_status_1 == 0) {
        distright = dis_1;
    } else {
        distright = 1400; // set to max reading if error
    }
    if (measure_status_3 == 0) {
        distfront = dis_3;
    } else {
        distfront = 1400; // set to max reading if error
    }

    // LLA + SK: Ex 8) wall following, sets turn and Vref before the PI runs.
    // Only runs when wallFollowOn = 1, so the keys and Python can steer otherwise
    if (wallFollowOn == 1) {
        if (right_wall_follow == 1) {
            turn = KPright*(ref_right - distright); //P control on the right wall distance
            Vref = vel_right;
            if (distfront < threshold1) right_wall_follow = 0; //front wall near, turn left
        } else {
            turn = KPfront*(ref_front - distfront); //P control on the front distance, turns left
            Vref = vfront;
            if (distfront > threshold2) right_wall_follow = 1; //front clear, back to right wall
        }
        // limit turn so a big distance error can't spin the robot
        if (turn > turn_saturation) turn = turn_saturation;
        if (turn < -turn_saturation) turn = -turn_saturation;
    }

    // LLA + SK: Ex 5) turn error
    eTurn = turn + (VLeftK - VRightK);

    // LLA + SK: Ex 4) PI left wheel. Integral uses the trapezoid rule
    //eLeftK = Vref - VLeftK; //Ex 4 only, before steering
    eLeftK = Vref - VLeftK - KPturn*eTurn; //Ex 5) add steering
    ILeftK = ILeftK_1 + 0.004*(eLeftK+eLeftK_1)/2;
    uLeft = Kp*eLeftK + Ki*ILeftK;
    // LLA + SK: Ex 4) PI right wheel
    //eRightK = Vref - VRightK; //Ex 4 only, before steering
    eRightK = Vref - VRightK + KPturn*eTurn; //Ex 5) add steering
    IRightK = IRightK_1 + 0.004*(eRightK+eRightK_1)/2;
    uRight = Kp*eRightK + Ki*IRightK;

    // LLA + SK: Ex 4) anti-windup. If saturated, shrink the integral instead of growing it
    if (uLeft > 10 || uLeft < -10) ILeftK = ILeftK_1*0.95;
    if (uRight > 10 || uRight < -10) IRightK = IRightK_1*0.95;

    // LLA + SK: Ex 3) send the motor commands
    setEPWM2A(uRight);
    setEPWM2B(uLeft);

    // LLA + SK: Ex 3) save positions for next time. They start at 0 like the encoders
    PosLeft_K_1 = PosLeft_K;
    PosRight_K_1 = PosRight_K;

    // LLA + SK: Ex 4) save previous values
    eLeftK_1 = eLeftK;
    eRightK_1 = eRightK;
    ILeftK_1 = ILeftK;
    IRightK_1 = IRightK;

    // LLA + SK: Ex 6) get Vref and turn from Python. Ex 8 overwrites them while wall following is on
    if (NewPYData == 1) {
        NewPYData = 0;
        Vref = fromPYvalues[0];
        turn = fromPYvalues[1];
        printPY3 = fromPYvalues[2];
        // LLA + SK: Ex 8) SendValue3 = 1 turns wall following on, 0 turns it off
        if (printPY3 > 0.5) {
            wallFollowOn = 1;
        } else {
            wallFollowOn = 0;
        }
        printPY4 = fromPYvalues[3];
        printPY5 = fromPYvalues[4];
        printPY6 = fromPYvalues[5];
        printPY7 = fromPYvalues[6];
        printPY8 = fromPYvalues[7];
        // LLA + SK: Ex 8) tune wall following from Python without rebuilding.
        // A value of 0 means "keep what the code has", so empty boxes don't zero a gain
        if (printPY4 > 0) KPright = printPY4;
        if (printPY5 > 0) KPfront = printPY5;
        if (printPY6 > 0) threshold1 = printPY6;
        if (printPY7 > 0) threshold2 = printPY7;
        if (printPY8 > 0) turn_saturation = printPY8;
        // SendValue1 is the wall following speed while SendValue3 = 1
        if (wallFollowOn == 1 && Vref > 0) {
            vel_right = Vref;
            vfront = Vref;
        }
    }
    // LLA + SK: Ex 6) send the pose to Python every 52 ms. Ex 8) RecvValue4-8 show the wall
    // following values so we can tune it: right distance, front distance (mm), mode, turn, Vref
    if((numSWIcalls%13) == 0) { // 4*13 = 52ms
        DataToPython.floatData[0] = x;
        DataToPython.floatData[1] = y;
        DataToPython.floatData[2] = bearing;
        DataToPython.floatData[3] = distright; //mm
        DataToPython.floatData[4] = distfront; //mm
        DataToPython.floatData[5] = (float)right_wall_follow; //1 = right wall, 0 = turning left
        DataToPython.floatData[6] = turn;
        DataToPython.floatData[7] = Vref;
        PYsenddata[0] = '*'; // header for PYdata
        PYsenddata[1] = '$';
        for (int i=0;i<PYNUM_TOFROM_FLOATS*4;i++) {
            if (i%2==0) {
                PYsenddata[i+2] = DataToPython.rawData[i/2] & 0xFF;
            } else {
                PYsenddata[i+2] = (DataToPython.rawData[i/2]>>8) & 0xFF;
            }
        }
        serial_sendSCID(&SerialD, PYsenddata, 4*PYNUM_TOFROM_FLOATS + 2);
    }
    
    // LLA + SK: Ex 7) pose (x, y, bearing)
    omegaL = (LeftWheel - LeftWheel_1)/0.004; //wheel speeds (rad/s)
    omegaR = (RightWheel - RightWheel_1)/0.004;
    omegaAvg = 0.5*(omegaR + omegaL);

    bearing = (Rwh/Wr)*(RightWheel - LeftWheel); //rad
    xdot = Rwh*omegaAvg*cos(bearing); //m/s
    ydot = Rwh*omegaAvg*sin(bearing);
    x = x + 0.004*(xdot + xdot_1)/2.0; //trapezoid rule, m
    y = y + 0.004*(ydot + ydot_1)/2.0;

    // LLA + SK: Ex 7) save values for next time
    LeftWheel_1 = LeftWheel;
    RightWheel_1 = RightWheel;
    xdot_1 = xdot;
    ydot_1 = ydot;

    numSWIcalls++;

    DINT;

}

// cpu_timer0_isr - CPU Timer0 ISR
__interrupt void cpu_timer0_isr(void)
{
    numTimer0calls++;
    // LLA + SK: Ex 1) the IMU read moved from here to ADCA_ISR

//    if ((numTimer0calls%50) == 0) {
//        PieCtrlRegs.PIEIFR12.bit.INTx9 = 1;  // Manually cause the interrupt for the SWI
//    }

    if ((numTimer0calls%250) == 0) {
        displayLEDletter(LEDdisplaynum);
        LEDdisplaynum++;
        if (LEDdisplaynum == 0xFFFF) {  // prevent roll over exception
            LEDdisplaynum = 0;
        }
    }
	
    //if ((numTimer0calls%50) == 0) {
	//	// Blink LaunchPad Red LED
	//	GpioDataRegs.GPBTOGGLE.bit.GPIO34 = 1;
    //}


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
    //GpioDataRegs.GPATOGGLE.bit.GPIO31 = 1;

    numTimer2calls++;
	
	if ((numTimer2calls % 10) == 0) {
//		UARTPrint = 1;
	}
}

void setupSpib(void) //Call this function in main() somewhere after the DINT; line of code.
{
    int16_t temp = 0;
    //Step 1.
    // cut and paste here all the SpibRegs initializations you found for part 3. Make sure the TXdelay in between each transfer to 0. Also donâ€™t forget to cut and paste the GPIO settings for GPIO9, 63, 64, 65, 66 which are also a part of the SPIB setup.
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
    // 50MHZ. And this setting divides that base clock to create SCLKâ€™s period
    SpibRegs.SPISTS.all = 0x0000; // Clear status flags just in case they are set for some reason

    SpibRegs.SPIFFTX.bit.SPIRST = 1;// Pull SPI FIFO out of reset, SPI FIFO can resume transmit or receive.
    SpibRegs.SPIFFTX.bit.SPIFFENA = 1; // Enable SPI FIFO enhancements
    SpibRegs.SPIFFTX.bit.TXFIFO = 0; // Write 0 to reset the FIFO pointer to zero, and hold in reset
    SpibRegs.SPIFFTX.bit.TXFFINTCLR = 1; // Write 1 to clear SPIFFTX[TXFFINT] flag just in case it is set

    SpibRegs.SPIFFRX.bit.RXFIFORESET = 0; // Write 0 to reset the FIFO pointer to zero, and hold in reset
    SpibRegs.SPIFFRX.bit.RXFFOVFCLR = 1; // Write 1 to clear SPIFFRX[RXFFOVF] just in case it is set
    SpibRegs.SPIFFRX.bit.RXFFINTCLR = 1; // Write 1 to clear SPIFFRX[RXFFINT] flag just in case it is set
    SpibRegs.SPIFFRX.bit.RXFFIENA = 1; // Enable the RX FIFO Interrupt. RXFFST >= RXFFIL

    //SpibRegs.SPIFFCT.bit.TXDLY = 16; //Set delay between transmits to 16 spi clocks. Needed by DAN28027 chip
    SpibRegs.SPIFFCT.bit.TXDLY = 0;

    SpibRegs.SPICCR.bit.SPISWRESET = 1; // Pull the SPI out of reset

    SpibRegs.SPIFFTX.bit.TXFIFO = 1; // Release transmit FIFO from reset.
    SpibRegs.SPIFFRX.bit.RXFIFORESET = 1; // Re-enable receive FIFO operation
    SpibRegs.SPICTL.bit.SPIINTENA = 1; // Enables SPI interrupt. !! I dont think this is needed. Need to Test

    SpibRegs.SPIFFRX.bit.RXFFIL =16; //Interrupt Level to 16 words or more received into FIFO causes interrupt. This is just the initial setting for the register. Will be changed below

    //-----------------------------------------------------------------------------------------------------------------

    //Step 2.
    // perform a multiple 16-bit transfer to initialize MPU-9250 registers 0x13,0x14,0x15,0x16
    // 0x17, 0x18, 0x19, 0x1A, 0x1B, 0x1C 0x1D, 0x1E, 0x1F. Use only one SS low to high for all these writes
    // some code is given, most you have to fill you yourself.
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1; // Slave Select Low


    // Perform the number of needed writes to SPITXBUF to write to all 13 registers. Remember we are sending 16-bit transfers, so two registers at a time after the first 16-bit transfer.
    // To address 00x13 write 0x00
    SpibRegs.SPITXBUF = (0x1300 | 0x0000);
    // To address 00x14 write 0x00
    // To address 00x15 write 0x00
    SpibRegs.SPITXBUF = (0x0000 | 0x0000);
    // To address 00x16 write 0x00
    // To address 00x17 write 0x00
    SpibRegs.SPITXBUF = (0x0000 | 0x0000);
    // To address 00x18 write 0x00
    // To address 00x19 write 0x13
    SpibRegs.SPITXBUF = (0x0000 | 0x0013);
    // To address 00x1A write 0x02
    // To address 00x1B write 0x00
    SpibRegs.SPITXBUF = (0x0200 | 0x0000);
    // To address 00x1C write 0x08
    // To address 00x1D write 0x06
    SpibRegs.SPITXBUF = (0x0800 | 0x0006);
    // To address 00x1E write 0x00
    // To address 00x1F write 0x00
    SpibRegs.SPITXBUF = (0x0000 | 0x0000);

    // wait for the correct number of 16-bit values to be received into the RX FIFO
    while(SpibRegs.SPIFFRX.bit.RXFFST !=7);
    GpioDataRegs.GPCSET.bit.GPIO66 = 1; // Slave Select High
    temp = SpibRegs.SPIRXBUF;
    temp = SpibRegs.SPIRXBUF;
    temp = SpibRegs.SPIRXBUF;
    temp = SpibRegs.SPIRXBUF;
    temp = SpibRegs.SPIRXBUF;
    temp = SpibRegs.SPIRXBUF;
    temp = SpibRegs.SPIRXBUF;
    // ???? read the additional number of garbage receive values off the RX FIFO to clear out the RX FIFO
    DELAY_US(10); // Delay 10us to allow time for the MPU-2950 to get ready for next transfer.

    //Step 3.
    // perform a multiple 16-bit transfer to initialize MPU-9250 registers 0x23,0x24,0x25,0x26
    // 0x27, 0x28, 0x29. Use only one SS low to high for all these writes
    // some code is given, most you have to fill you yourself.
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1; // Slave Select Low

    // Perform the number of needed writes to SPITXBUF to write to all 7 registers
    // To address 00x23 write 0x00
    SpibRegs.SPITXBUF = (0x2300 | 0x0000);
    // To address 00x24 write 0x40
    // To address 00x25 write 0x8C
    SpibRegs.SPITXBUF = (0x4000 | 0x008C);
    // To address 00x26 write 0x02
    // To address 00x27 write 0x88
    SpibRegs.SPITXBUF = (0x0200 | 0x0088);
    // To address 00x28 write 0x0C
    // To address 00x29 write 0x0A
    SpibRegs.SPITXBUF = (0x0C00 | 0x000A);

    // wait for the correct number of 16-bit values to be received into the RX FIFO
    while(SpibRegs.SPIFFRX.bit.RXFFST !=4);
    GpioDataRegs.GPCSET.bit.GPIO66 = 1; // Slave Select High
    temp = SpibRegs.SPIRXBUF;
    temp = SpibRegs.SPIRXBUF;
    temp = SpibRegs.SPIRXBUF;
    temp = SpibRegs.SPIRXBUF;
    // ???? read the additional number of garbage receive values off the RX FIFO to clear out the RX FIFO
    DELAY_US(10); // Delay 10us to allow time for the MPU-2950 to get ready for next transfer.

    //Step 4.
    // perform a single 16-bit transfer to initialize MPU-9250 register 0x2A
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    // Write to address 0x2A the value 0x81
    SpibRegs.SPITXBUF = (0x2A00 | 0x0081);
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
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x7700 | 0x00EB); // 0x7700
    while(SpibRegs.SPIFFRX.bit.RXFFST !=1);
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x7800 | 0x0012); // 0x7800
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
    SpibRegs.SPITXBUF = (0x7D00 | 0x0021); // 0x7D00
    while(SpibRegs.SPIFFRX.bit.RXFFST !=1);
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x7E00 | 0x0050); // 0x7E00
    while(SpibRegs.SPIFFRX.bit.RXFFST !=1);
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(50);

    // Clear SPIB interrupt source just in case it was issued due to any of the above initializations.
    SpibRegs.SPIFFRX.bit.RXFFOVFCLR=1; // Clear Overflow flag
    SpibRegs.SPIFFRX.bit.RXFFINTCLR=1; // Clear Interrupt flag
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP6;
}

int16_t spivalue1 = 0;
int16_t spivalue2 = 0;
int16_t spivalue3 = 0;
__interrupt void SPIB_isr(void) {
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    spivalue1 = SpibRegs.SPIRXBUF;
    accelx_raw = SpibRegs.SPIRXBUF;
    accely_raw = SpibRegs.SPIRXBUF;
    accelz_raw = SpibRegs.SPIRXBUF;
    spivalue2 = SpibRegs.SPIRXBUF;
    gyrox_raw = SpibRegs.SPIRXBUF;
    gyroy_raw = SpibRegs.SPIRXBUF;
    gyroz_raw = SpibRegs.SPIRXBUF;

    accelx = accelx_raw*(4.0/32767.0); // units: g
    accely = accely_raw*(4.0/32767.0);
    accelz = accelz_raw*(4.0/32767.0);

    gyrox = gyrox_raw*(250.0/32767.0); //units: degress/second
    gyroy = gyroy_raw*(250.0/32767.0);
    gyroz = gyroz_raw*(250.0/32767.0);

// This post of the SWI interrupt is only needed in Lab 6
// Comment out these next eight lines for Lab 7, the given code in Lab 7 performs the SWI Post and blinks the LEDs
	if ((SpibNumCalls % 4) == 0) {
		PieCtrlRegs.PIEIFR12.bit.INTx9 = 1;  // Software Trigger, Post, SWI interrupt.  
	}
	if ((numTimer0calls%50) == 0) {
		// Blink LaunchPad LEDs
		GpioDataRegs.GPBTOGGLE.bit.GPIO34 = 1;
	    GpioDataRegs.GPATOGGLE.bit.GPIO31 = 1;
    }


// In Lab7, Cut and Paste the Lab 7 code right here


    if ((SpibNumCalls % 200) == 0) {
        UARTPrint = 1;
    }
    SpibNumCalls++;

    SpibRegs.SPIFFRX.bit.RXFFOVFCLR=1;  // Clear Overflow flag
    SpibRegs.SPIFFRX.bit.RXFFINTCLR=1;  // Clear Interrupt flag
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP6;

}


// LLA + SK: Ex 1) runs every 1 ms after both joystick conversions finish
__interrupt void ADCA_ISR (void) {
    adca0result = AdcaResultRegs.ADCRESULT0;
    adca1result = AdcaResultRegs.ADCRESULT1;
    // LLA + SK: joystick X (A2) and Y (A3) to volts, 0 to 3 V
    xk0 = adca0result* (3.0/4096.0);
    xk1 = adca1result* (3.0/4096.0);

    // LLA + SK: newest sample goes in index 0
    xk0_array[0] = xk0;
    xk1_array[0] = xk1;

    // LLA + SK: filter both axes
    yk0 = 0;
    yk1 = 0;
    for (int i =0; i<=21;i++){
        yk0 += b[i]*xk0_array[i];
        yk1 += b[i]*xk1_array[i];
    }

    // LLA + SK: shift old samples back one spot
    for (int i =21; i>0;i--){
        xk0_array[i] = xk0_array[i-1];
        xk1_array[i] = xk1_array[i-1];
    }

    // LLA + SK: Ex 1) start the IMU read (moved here from Timer0)
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1; // MPU-9250 slave select low
    SpibRegs.SPIFFRX.bit.RXFFIL = 8; // SPIB_isr runs after 8 words come back
    SpibRegs.SPITXBUF = 0xBA00; // read starting at 0x3A (accel, temp, gyro)
    SpibRegs.SPITXBUF = 0x0000;
    SpibRegs.SPITXBUF = 0x0000;
    SpibRegs.SPITXBUF = 0x0000;
    SpibRegs.SPITXBUF = 0x0000;
    SpibRegs.SPITXBUF = 0x0000;
    SpibRegs.SPITXBUF = 0x0000;
    SpibRegs.SPITXBUF = 0x0000;

    AdcaRegs.ADCINTFLGCLR.bit.ADCINT1 = 1; //clear interrupt flag
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP1;
}

void init_eQEPs(void) {
    // setup eQEP1 pins for input
    EALLOW;
    //Disable internal pull-up for the selected output pins for reduced power consumption
    GpioCtrlRegs.GPAPUD.bit.GPIO20 = 1; // Disable pull-up on GPIO20 (EQEP1A)
    GpioCtrlRegs.GPAPUD.bit.GPIO21 = 1; // Disable pull-up on GPIO21 (EQEP1B)
    GpioCtrlRegs.GPAQSEL2.bit.GPIO20 = 2; // Qual every 6 samples
    GpioCtrlRegs.GPAQSEL2.bit.GPIO21 = 2; // Qual every 6 samples
    EDIS;
    // This specifies which of the possible GPIO pins will be EQEP1 functional pins.
    // Comment out other unwanted lines.
    GPIO_SetupPinMux(20, GPIO_MUX_CPU1, 1);
    GPIO_SetupPinMux(21, GPIO_MUX_CPU1, 1);
    EQep1Regs.QEPCTL.bit.QPEN = 0; // make sure eqep in reset
    EQep1Regs.QDECCTL.bit.QSRC = 0; // Quadrature count mode
    EQep1Regs.QPOSCTL.all = 0x0; // Disable eQep Position Compare
    EQep1Regs.QCAPCTL.all = 0x0; // Disable eQep Capture
    EQep1Regs.QEINT.all = 0x0; // Disable all eQep interrupts
    EQep1Regs.QPOSMAX = 0xFFFFFFFF; // use full range of the 32 bit count
    EQep1Regs.QEPCTL.bit.FREE_SOFT = 2; // EQep uneffected by emulation suspend in Code Composer
    EQep1Regs.QPOSCNT = 0;
    EQep1Regs.QEPCTL.bit.QPEN = 1; // Enable EQep
    // setup QEP2 pins for input
    EALLOW;
    //Disable internal pull-up for the selected output pinsfor reduced power consumption
    GpioCtrlRegs.GPBPUD.bit.GPIO54 = 1; // Disable pull-up on GPIO54 (EQEP2A)
    GpioCtrlRegs.GPBPUD.bit.GPIO55 = 1; // Disable pull-up on GPIO55 (EQEP2B)
    GpioCtrlRegs.GPBQSEL2.bit.GPIO54 = 2; // Qual every 6 samples
    GpioCtrlRegs.GPBQSEL2.bit.GPIO55 = 2; // Qual every 6 samples
    EDIS;
    GPIO_SetupPinMux(54, GPIO_MUX_CPU1, 5); // set GPIO54 and eQep2A
    GPIO_SetupPinMux(55, GPIO_MUX_CPU1, 5); // set GPIO54 and eQep2B
    EQep2Regs.QEPCTL.bit.QPEN = 0; // make sure qep reset
    EQep2Regs.QDECCTL.bit.QSRC = 0; // Quadrature count mode
    EQep2Regs.QPOSCTL.all = 0x0; // Disable eQep Position Compare
    EQep2Regs.QCAPCTL.all = 0x0; // Disable eQep Capture
    EQep2Regs.QEINT.all = 0x0; // Disable all eQep interrupts
    EQep2Regs.QPOSMAX = 0xFFFFFFFF; // use full range of the 32 bit count.
    EQep2Regs.QEPCTL.bit.FREE_SOFT = 2; // EQep uneffected by emulation suspend
    EQep2Regs.QPOSCNT = 0;
    EQep2Regs.QEPCTL.bit.QPEN = 1; // Enable EQep
    }
float readEncLeft(void) {
    int32_t raw = 0;
    uint32_t QEP_maxvalue = 0xFFFFFFFFU; //4294967295U
    raw = EQep1Regs.QPOSCNT;
    if (raw >= QEP_maxvalue/2) raw -= QEP_maxvalue; // I don't think this is needed and never true
    // LLA + SK: Ex 2) 100 slits x 4 x 30:1 gears = 12000 counts per wheel turn.
    // Negative so forward reads positive
    return (raw*(-TWOPI/12000));
}
float readEncRight(void) {
    int32_t raw = 0;
    uint32_t QEP_maxvalue = 0xFFFFFFFFU; //4294967295U -1 32bit signed int
    raw = EQep2Regs.QPOSCNT;
    if (raw >= QEP_maxvalue/2) raw -= QEP_maxvalue; // I don't think this is needed and never true
    // LLA + SK: Ex 2) 12000 counts per wheel turn, so 2pi/12000 rad per count
    return (raw*(TWOPI/12000));
}


// LLA + SK: Ex 3) from Lab 3. Command -10 to 10 -> 0 to 100% duty. EPWM2A = right motor
void setEPWM2A(float controleffort) {
    //saturate control effort to -10..10
    if (controleffort < -10.0) controleffort = -10.0;
    else if (controleffort > 10.0) controleffort = 10.0;

    //linearly scale -10..10 to 0..1 duty cycle
    float duty = (controleffort / 10.0) * 0.50 + 0.50;

    EPwm2Regs.CMPA.bit.CMPA = duty*EPwm2Regs.TBPRD; //set duty cycle (float to int truncates)
}
// LLA + SK: Ex 3) same for the left motor (EPWM2B)
void setEPWM2B(float controleffort) {
    controleffort = -controleffort; //flip sign so positive is forward on both motors
    //saturate control effort to -10..10
    if (controleffort < -10.0) controleffort = -10.0;
    else if (controleffort > 10.0) controleffort = 10.0;

    //linearly scale -10..10 to 0..1 duty cycle
    float duty = (controleffort / 10.0) * 0.50 + 0.50;

    EPwm2Regs.CMPB.bit.CMPB = duty*EPwm2Regs.TBPRD; //set duty cycle (float to int truncates)
}