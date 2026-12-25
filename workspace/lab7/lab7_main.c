//#############################################################################
// FILE:   lab7_main.c
//
// TITLE:  Lab 7 initials: gcllanksk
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

#define PI 3.1415926535897932384626433832795
#define TWOPI 6.283185307179586476925286766559
#define HALFPI 1.5707963267948966192313216916398
// The Launchpad's CPU Frequency set to 200 you should not change this value
#define LAUNCHPAD_CPU_FREQUENCY 200

#include "F28379dCAN.h"

// Interrupt Service Routines predefinition
__interrupt void cpu_timer0_isr(void);
__interrupt void cpu_timer1_isr(void);
__interrupt void cpu_timer2_isr(void);
__interrupt void SWI_isr(void);
__interrupt void SPIB_isr(void);
__interrupt void ADCA_ISR(void); // GCNK: Declaring ADCA

void setupSpib(void);

extern uint32_t dis_1;
extern uint32_t dis_3;

extern uint32_t measure_status_1;
extern uint32_t measure_status_3;

// gcnk: 21st
// GCNK: 21st order filter. This was generated using MATLAB to create all of the function coefficients for the 21st
// order filter, outputted as a C code array Now, states stored in array x[], so filter only depends on the array's size
float b[22] = {-2.3890045153263607e-03, -3.3150057635348219e-03, -4.6136191242627002e-03, -4.1659855521681277e-03,
               1.4477422497795275e-03,  1.5489414225159667e-02,  3.9247886844071357e-02,  7.0723964095458614e-02,
               1.0453473887246174e-01,  1.3325672639406203e-01,  1.4978314227429904e-01,  1.4978314227429904e-01,
               1.3325672639406203e-01,  1.0453473887246174e-01,  7.0723964095458614e-02,  3.9247886844071357e-02,
               1.5489414225159667e-02,  1.4477422497795275e-03,  -4.1659855521681277e-03, -4.6136191242627002e-03,
               -3.3150057635348219e-03, -2.3890045153263607e-03};

float x2[22] = {0.0};
float x3[22] = {0.0};
float yk2 = 0;
float yk3 = 0;

int16_t ADCINA2result = 0;
int16_t ADCINA3result = 0;
float ADCINA2result_volts = 0.0;
float ADCINA3result_volts = 0.0;
// ------------------------------

// Count variables
uint32_t numTimer0calls = 0;
uint32_t numTimer1calls = 0;
uint32_t numTimer2calls = 0;
uint32_t numSWIcalls = 0;
uint32_t numADCA_ISRcalls = 0;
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

int32_t SpibNumCalls = 0;


//gcnk predefs
float readEncLeft(void);
float readEncRight(void);
void init_eQEPs(void);

// float LeftWheel = 0.0;
// float RightWheel = 0.0;

float LeftWheel_meters = 0.0;
float RightWheel_meters = 0.0;
float LeftWheel_meters_prev = 0.0; //gcllanksk: previous meters, for x/y kinematics only
float RightWheel_meters_prev = 0.0;

// gcnk: ex 3
void setEPWM2A(float controleffort);
void setEPWM2B(float controleffort);
float uLeft = 5.0;
float uRight = 5.0;
float LeftWheel_prev = 0.0;
float RightWheel_prev = 0.0;
float LeftWheel_velocity = 0.0;
float RightWheel_velocity = 0.0;

// gcnk: ex 4
float vRef = 0.25;
float integralLeftPrev = 0.0;
float integralRightPrev = 0.0;
float errorLeft_prev = 0.0;
float errorRight_prev = 0.0;
float integralLeft = 0.0;
float integralRight = 0.0;

// gcnk ex 5
float turnRef = 0.0;
float errorTurn = 0.0;
float KpTurn = 3;

//gcnk ex 6
float printPY3 = 0; 
float printPY4 = 0; 
float printPY5 = 0; 
float printPY6 = 0; 
float printPY7 = 0; 
float printPY8 = 0;  
float x = 0; //meters
float y = 0;  //meters
float bearing = 0; //radians

float rWheel = 0.0593;        // m
float width = 0.173;          // m
float LeftWheel_angle = 0.0;  // rad
float RightWheel_angle = 0.0; // rad
float LeftWheel_omega = 0.0;  // rad/s
float RightWheel_omega = 0.0; // rad/s
float xVel = 0.0;             // m/s
float yVel = 0.0;             // m/s
float yVel_prev = 0.0;        // m/s
float xVel_prev = 0.0;        // m/s
float angle_avg = 0.0;
float omega_avg = 0.0;

//GCNK: ex8
float Kpright = 0.001;//0.001; // straight gain
float Kpfront = .0005; // turning gain
float ref_right = 200.0; 
float ref_front = 1400.0;
float threshold1 = 300.0;
float threshold2 = 700.0;
uint16_t rightwallfollow = 0;
float turn_saturation = 0.4; //0.5;//1.5;
float distright = 0.0;
float distfront = 0.0;

// ex2 Lab 7
// Needed global Variables
float accelx_offset = 0;
float accely_offset = 0;
float accelz_offset = 0;
float gyrox_offset = 0;
float gyroy_offset = 0;
float gyroz_offset = 0;
float accelzBalancePoint = -.7;  ///ex 3 tuned value
int16 IMU_data[9];
uint16_t temp=0;
int16_t doneCal = 0;
float tilt_value = 0;
float tilt_array[4] = {0, 0, 0, 0};
float gyro_value = 0;
float gyro_array[4] = {0, 0, 0, 0};
float LeftWheel = 0;
float RightWheel = 0;
float LeftWheelArray[4] = {0,0,0,0};
float RightWheelArray[4] = {0,0,0,0};
// Kalman Filter vars
float T = 0.001; //sample rate, 1ms
float Q = 0.01; // made global to enable changing in runtime
float R = 25000;//50000;
float kalman_tilt = 0;
float kalman_P = 22.365;
int16_t AverageIndex = -1;
float pred_P = 0;
float kalman_K = 0;
int16_t calibration_state = 0;
int32_t calibration_count = 0;

//ex3 variables
float gyrorate_dot = 0.0;
float gyro_value_prev = 0.0;
float gyrorate_dot_prev = 0.0;
float LeftWheel_velocity_prev = 0.0;
float RightWheel_velocity_prev = 0.0;
float ubal = 0.0;
float k1 = -60.0;
float k2 = -4.5;
float k3 = -1.1;
float k4 = -0.1;

//ex4 variables
float WhlDiff = 0.0; // gcllanksk: this is the difference of how far the wheels have turned, to indicated when the entire robot has turned and to know by how much, which is caused by one wheel turning faster than another. 
float WhlDiff_prev = 0.0;
float WhlDiff_vel = 0.0;
float WhlDiff_vel_prev = 0.0;
float integralDiff = 0.0;
float integralDiff_prev = 0.0;
float errorDiff = 0.0;
float errorDiff_prev = 0.0;
float turnref = 0.0;
float turnref_1 = 0.0;
float turnrate = 0.0;
float turnrate_1 = 0.0;
float turn_standing = 0.0;
float Kp = 3.0;
float Ki = 20.0;
float Kd = 0.08;

//ex 5 variables
float ForwardBackwardCommand = 0.0;
float eSpeed = 0.0;
float eSpeed_prev = 0.0;
float Segbot_refSpeed = 0.0;
float KpSpeed = 0.35;
float KiSpeed = 1.5;
float IK_eSpeed = 0.0;
float IK_eSpeed_prev = 0.0;

extern uint16_t NewPYData; 
extern float fromPYvalues[PYNUM_TOFROM_FLOATS]; 
extern PYSendFloats_t DataToPython; 
extern char PYsenddata[PYNUM_TOFROM_FLOATS*4+2]; 
extern uint16_t newLinuxCommands; 
extern float LinuxCommands[CMDNUM_FROM_FLOATS];

void main(void) {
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
    PieVectTable.ADCA1_INT = &ADCA_ISR; //GCNK Adding ACDA1 initialization
    PieVectTable.EMIF_ERROR_INT = &SWI_isr;

    PieVectTable.CANB0_INT = &can_isr;

    EDIS;    // This is needed to disable write to EALLOW protected registers


    // Initialize the CpuTimers Device Peripheral. This function can be
    // found in F2837xD_CpuTimers.c
    InitCpuTimers();

    // Configure CPU-Timer 0, 1, and 2 to interrupt every given period:
    // 200MHz CPU Freq,                       Period (in uSeconds)
    ConfigCpuTimer(&CpuTimer0, LAUNCHPAD_CPU_FREQUENCY, 1000); //GCNK: timer 0 generates an interrupt every 1ms (confirmed)
    ConfigCpuTimer(&CpuTimer1, LAUNCHPAD_CPU_FREQUENCY, 20000);
    ConfigCpuTimer(&CpuTimer2, LAUNCHPAD_CPU_FREQUENCY, 40000);

    // Enable CpuTimer Interrupt bit TIE
    CpuTimer0Regs.TCR.all = 0x4000;
    CpuTimer1Regs.TCR.all = 0x4000;
    CpuTimer2Regs.TCR.all = 0x4000;

	init_serialSCIA(&SerialA,115200);

    //GCNK: EPWM2A -- Right motor 
    EPwm2Regs.TBCTL.bit.CLKDIV = 0;
    EPwm2Regs.TBCTL.bit.FREE_SOFT = 2; 
    EPwm2Regs.TBCTL.bit.CTRMODE = 0; //GCNK: up count mode
    EPwm2Regs.TBCTL.bit.PHSEN = 0; //GCNK: do not load TBCTR from TBPHS. Disable phase loading
    EPwm2Regs.TBCTR = 0;
    EPwm2Regs.TBPRD = 2500; //GCNK: using a 50 us period
    EPwm2Regs.CMPA.bit.CMPA = 1250; //GCNK: 50% duty cycle 
    EPwm2Regs.AQCTLA.bit.CAU = 1; 
    EPwm2Regs.AQCTLA.bit.ZRO = 2; 
    EPwm2Regs.TBPHS.bit.TBPHS = 0;
    GPIO_SetupPinMux(2, GPIO_MUX_CPU1, 1);

    //GCNK: EPWM2B -- Left motor (note that the orientation is flipped from the right motor) 
    EPwm2Regs.CMPB.bit.CMPB = 1250; //GCNK: 50% duty cycle
    EPwm2Regs.AQCTLB.bit.CBU = 1; 
    EPwm2Regs.AQCTLB.bit.ZRO = 2; 
    GPIO_SetupPinMux(3, GPIO_MUX_CPU1, 1);


    //GCNK: EPWM5 setup, triggers the ADCA conversions every 1ms
    EALLOW;
    EPwm5Regs.ETSEL.bit.SOCAEN = 0;       // Disable SOC on A group
    EPwm5Regs.TBCTL.bit.CTRMODE = 3;      // freeze counter
    EPwm5Regs.ETSEL.bit.SOCASEL = 2; // Select Event when counter equal to PRD
    EPwm5Regs.ETPS.bit.SOCAPRD = 1;  // Generate pulse on 1st event (“pulse” is the same as “trigger”)
    EPwm5Regs.TBCTR = 0x0;                // Clear counter
    EPwm5Regs.TBPHS.bit.TBPHS = 0x0000;   // Phase is 0
    EPwm5Regs.TBCTL.bit.PHSEN = 0;        // Disable phase loading
    EPwm5Regs.TBCTL.bit.CLKDIV = 0;       // divide by 1 50Mhz Clock
    EPwm5Regs.TBPRD = 50000;             // Set Period to 1ms sample. Input clock is 50MHz.
    // Notice here that we are not setting CMPA or CMPB because we are not using the PWM signal
    EPwm5Regs.ETSEL.bit.SOCAEN = 1;       // enable SOCA
    EPwm5Regs.TBCTL.bit.CTRMODE = 0; // unfreeze, and enter up count mode
    EDIS;
    setupSpib();
    init_eQEPs();
	
    //GCNK: Adding ADCA initializations
    EALLOW;
    // write configurations for all ADCs ADCA, ADCB, ADCC, ADCD
    AdcaRegs.ADCCTL2.bit.PRESCALE = 6;                                 // set ADCCLK divider to /4 
    AdcSetMode(ADC_ADCA, ADC_RESOLUTION_12BIT, ADC_SIGNALMODE_SINGLE); // read calibration settings
    // Set pulse positions to late
    AdcaRegs.ADCCTL1.bit.INTPULSEPOS = 1;
    // power up the ADCs
    AdcaRegs.ADCCTL1.bit.ADCPWDNZ = 1;
    // delay for 1ms to allow ADC time to power up
    DELAY_US(1000);
    // Select the channels to convert and end of conversion flag
    // Many statements commented out, To be used when using ADCA or ADCB.
    // ADCA
    AdcaRegs.ADCSOC0CTL.bit.CHSEL = 2; //SOC0 will convert Channel you choose Does not have to be A0
    AdcaRegs.ADCSOC0CTL.bit.ACQPS = 99; //sample window is acqps + 1 SYSCLK cycles = 500ns
    AdcaRegs.ADCSOC0CTL.bit.TRIGSEL = 13;// EPWM5 ADCSOCA or another trigger you choose will trigger SOC0
    AdcaRegs.ADCSOC1CTL.bit.CHSEL = 3; //SOC1 will convert Channel you choose Does not have to be A1
    AdcaRegs.ADCSOC1CTL.bit.ACQPS = 99; //sample window is acqps + 1 SYSCLK cycles = 500ns
    AdcaRegs.ADCSOC1CTL.bit.TRIGSEL = 13;// EPWM5 ADCSOCA or another trigger you choose will trigger SOC1
    AdcaRegs.ADCINTSEL1N2.bit.INT1SEL = 1; //set to last SOC that is converted and it will set INT1 flag ADCA1
    AdcaRegs.ADCINTSEL1N2.bit.INT1E = 1; //enable INT1 flag
    AdcaRegs.ADCINTFLGCLR.bit.ADCINT1 = 1; //make sure INT1 flag is cleared
    EDIS;

    //GCNK ex3 grabbed from lab 3
    EALLOW;                             // Below are protected registers
    GpioCtrlRegs.GPAPUD.bit.GPIO2 = 1;  // For EPWM2A
    GpioCtrlRegs.GPAPUD.bit.GPIO3 = 1;  // For EPWM2B
    EDIS;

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
    PieCtrlRegs.PIEIER1.bit.INTx1 = 1; // GCNK: Enabling ADCA interrupt Group 1 interrupt 1
    PieCtrlRegs.PIEIER2.bit.INTx5= 1; // GCNK: Enabling EPWM5 interrupt Group 2 interrupt 5

    // Enable the CAN interrupt signal
    CanbRegs.CAN_GLB_INT_EN.bit.GLBINT0_EN = 1;
	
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
			// serial_printf(&SerialA,"D1 %ld D2 %ld",dis_1,dis_3);
            // serial_printf(&SerialA," St1 %ld St2 %ld\n\r",measure_status_1,measure_status_3);
            // serial_printf(&SerialA," Joystick X %f Joystick Y %f\n\r", yk2, yk3);
            // serial_printf(&SerialA,"Left %f Right %f\n\r", LeftWheel, RightWheel);
            // serial_printf(&SerialA,"Left (meters) %f Right (meters) %f\n\r", LeftWheel_meters, RightWheel_meters);
            // LeftWheel_velocity
            //serial_printf(&SerialA, "Left (m/s) %f Right (m/s) %f\n\r", LeftWheel_velocity, RightWheel_velocity);

			//gcllanksk: print averaged tilt (rad) and gyro (rad/s), raw wheel angles (rad)
            serial_printf(&SerialA,"tilt %.3f gyro %.3f LW %.3f RW %.3f\r\n",tilt_value,gyro_value,LeftWheel,RightWheel);
            UARTPrint = 0;
        }
    }
}

/*
// SWI_isr,  Using this interrupt as a Software started interrupt
// GCNK: this is 4ms function
__interrupt void SWI_isr(void) {
    // These three lines of code allow SWI_isr, to be interrupted by other interrupt functions
    // making it lower priority than all other Hardware interrupts.
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP12;
    asm("       NOP"); // Wait one cycle
    EINT;              // Clear INTM to enable interrupts
    // Insert SWI ISR Code here.......
    // GCNK: read left and right encoders

    if (NewPYData == 1) {
        NewPYData = 0;
        vRef = fromPYvalues[0];
        turnRef = fromPYvalues[1];
        printPY3 = fromPYvalues[2];
        printPY4 = fromPYvalues[3];
        printPY5 = fromPYvalues[4];
        printPY6 = fromPYvalues[5];
        printPY7 = fromPYvalues[6];
        printPY8 = fromPYvalues[7];
    }
    if ((numSWIcalls % 13) == 0) { // 4*13 = 52ms
        DataToPython.floatData[0] = x;
        DataToPython.floatData[1] = y;
        DataToPython.floatData[2] = bearing;
        DataToPython.floatData[3] = 2.0 * ((float)numTimer0calls) * .001; // Next 5 are up to you.
        DataToPython.floatData[4] = 3.0 * ((float)numTimer0calls) * .001; // Here I am just sending
        DataToPython.floatData[5] = (float)numTimer0calls;
        // something to check
        DataToPython.floatData[6] = (float)numTimer0calls * 4.0;
        DataToPython.floatData[7] = (float)numTimer0calls * 5.0;
        PYsenddata[0] = '*'; // header for PYdata
        PYsenddata[1] = '$';
        for (int i = 0; i < PYNUM_TOFROM_FLOATS * 4; i++) {
            if (i % 2 == 0) {
                PYsenddata[i + 2] = DataToPython.rawData[i / 2] & 0xFF;
            } else {
                PYsenddata[i + 2] = (DataToPython.rawData[i / 2] >> 8) & 0xFF;
            }
        }
        serial_sendSCID(&SerialD, PYsenddata, 4 * PYNUM_TOFROM_FLOATS + 2);
    }

    LeftWheel = readEncLeft();
    RightWheel = readEncRight();
    
    LeftWheel_meters = readEncLeft()/17.6;
    RightWheel_meters = readEncRight()/17.6; 
    
    float delta_left = LeftWheel_meters - LeftWheel_prev; 
    float delta_right = RightWheel_meters - RightWheel_prev; 

    LeftWheel_velocity = delta_left / (.004); //gcnk: delta_x / 4ms
    RightWheel_velocity = delta_right / (.004); //gcnk: delta_x / 4ms


    //gcnk angular turnrate calc



    //ANGULAR DISP
    LeftWheel_angle = LeftWheel_meters / rWheel; //s = r*theta
    RightWheel_angle = RightWheel_meters/ rWheel; 
    //ANGULAR SPEED
    LeftWheel_omega = LeftWheel_velocity / rWheel; //v = r*w 
    RightWheel_omega = RightWheel_velocity / rWheel; 

    //ANGULAR orientation
    bearing = (rWheel/width)*(LeftWheel_angle - RightWheel_angle); //radians

    //averages
    angle_avg = 0.5 * (LeftWheel_angle + RightWheel_angle);
    omega_avg = 0.5 * (LeftWheel_omega + RightWheel_omega);

    //LINEAR VELs
    xVel = rWheel*omega_avg*cos(bearing);
    yVel = rWheel*omega_avg*sin(bearing);

    //integrated XY pos
    x += .5*.004*(xVel+xVel_prev);
    y += .5*.004*(yVel+yVel_prev); 

    yVel_prev = yVel;
    xVel_prev = xVel;


    //gcnk: velocity controller------------------

    errorTurn = turnRef + (LeftWheel_velocity - RightWheel_velocity);

    float errorLeft = vRef - LeftWheel_velocity - KpTurn*errorTurn;
    float errorRight = vRef - RightWheel_velocity + KpTurn*errorTurn;
    

    integralLeft = integralLeftPrev + 0.004*(errorLeft+errorLeft_prev)/2; 
    integralRight = integralRightPrev + 0.004*(errorRight+errorRight_prev)/2;
    //gcnk: integral windup check
    if (fabs(uLeft) > 10) {
        integralLeft = 0.95*integralLeftPrev;
    }
     if (fabs(uRight) > 10) {
        integralRight = 0.95*integralRightPrev;
    }

    uLeft = Kp*errorLeft + Ki*integralLeft;
    uRight = Kp*errorRight + Ki*integralRight;

    integralRightPrev = integralRight;
    integralLeftPrev = integralLeft;
    //integral windup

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

    //GCNK: Wall following
    if (rightwallfollow == 1) { //wall following aka straight 
        turnRef = Kpright*(ref_right-distright);
        vRef = 0.3; //.25;
        if (distfront < threshold1) {
            rightwallfollow = 0;
        }
    } else { //turning 
        turnRef = Kpfront*(ref_front-distfront);
        vRef = .3; //.08;
        if (distfront > threshold2) {
            rightwallfollow = 1;
        }
    }
if (turnRef > turn_saturation) {
    turnRef = turn_saturation;
}
if (turnRef < -turn_saturation) {
    turnRef = -turn_saturation;
}
    //--------------------------------------------

    setEPWM2A(uRight); //a == Right motor
    setEPWM2B(uLeft); //b = left motor 
    LeftWheel_prev = LeftWheel_meters;
    RightWheel_prev = RightWheel_meters;
    numSWIcalls++;
    
    DINT;
}
*/
// SWI_isr, Using this interrupt as a Software started interrupt
__interrupt void SWI_isr(void) {
    // These three lines of code allow SWI_isr, to be interrupted by other interrupt functions
    // making it lower priority than all other Hardware interrupts.
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP12;
    asm(" NOP"); // Wait one cycle
    EINT; // Clear INTM to enable interrupts


    //gcllanksk: Ex 5) get Segbot_refSpeed and turnrate from Python (fromPYvalues)
    if (NewPYData == 1) {
        NewPYData = 0;
        Segbot_refSpeed = fromPYvalues[0];
        turnrate = fromPYvalues[1];
        printPY3 = fromPYvalues[2];
        printPY4 = fromPYvalues[3];
        printPY5 = fromPYvalues[4];
        printPY6 = fromPYvalues[5];
        printPY7 = fromPYvalues[6];
        printPY8 = fromPYvalues[7];
    }
    if ((numSWIcalls % 13) == 0) { // 4*13 = 52ms
        DataToPython.floatData[0] = x;
        DataToPython.floatData[1] = y;
        DataToPython.floatData[2] = bearing;
        DataToPython.floatData[3] = 2.0 * ((float)numSWIcalls) * .001; // Next 5 are up to you.
        DataToPython.floatData[4] = 3.0 * ((float)numSWIcalls) * .001; // Here I am just sending
        DataToPython.floatData[5] = (float)numSWIcalls;
        // something to check
        DataToPython.floatData[6] = (float)numSWIcalls * 4.0;
        DataToPython.floatData[7] = (float)numSWIcalls * 5.0;
        PYsenddata[0] = '*'; // header for PYdata
        PYsenddata[1] = '$';
        for (int i = 0; i < PYNUM_TOFROM_FLOATS * 4; i++) {
            if (i % 2 == 0) {
                PYsenddata[i + 2] = DataToPython.rawData[i / 2] & 0xFF;
            } else {
                PYsenddata[i + 2] = (DataToPython.rawData[i / 2] >> 8) & 0xFF;
            }
        }
        serial_sendSCID(&SerialD, PYsenddata, 4 * PYNUM_TOFROM_FLOATS + 2);
    }

    LeftWheel = readEncLeft();
    RightWheel = readEncRight();
    
    LeftWheel_meters = readEncLeft()/17.6;
    RightWheel_meters = readEncRight()/17.6; 
    
    float delta_left = LeftWheel_meters - LeftWheel_meters_prev; 
    float delta_right = RightWheel_meters - RightWheel_meters_prev; 

    LeftWheel_velocity = delta_left / (.004); //gcnk: delta_x / 4ms
    RightWheel_velocity = delta_right / (.004); //gcnk: delta_x / 4ms


    //gcnk angular turnrate calc



    //ANGULAR DISP
    LeftWheel_angle = LeftWheel_meters / rWheel; //s = r*theta
    RightWheel_angle = RightWheel_meters/ rWheel; 
    //ANGULAR SPEED
    LeftWheel_omega = LeftWheel_velocity / rWheel; //v = r*w 
    RightWheel_omega = RightWheel_velocity / rWheel; 

    //ANGULAR orientation
    bearing = (rWheel/width)*(LeftWheel_angle - RightWheel_angle); //radians

    //averages
    angle_avg = 0.5 * (LeftWheel_angle + RightWheel_angle);
    omega_avg = 0.5 * (LeftWheel_omega + RightWheel_omega);

    //LINEAR VELs
    xVel = rWheel*omega_avg*cos(bearing);
    yVel = rWheel*omega_avg*sin(bearing);

    //integrated XY pos
    x += .5*.004*(xVel+xVel_prev);
    y += .5*.004*(yVel+yVel_prev); 

    yVel_prev = yVel;
    xVel_prev = xVel;


    //ex4
    //gcllanksk: Ex 4) Step 1: wheel angle difference, right minus left
    WhlDiff = RightWheel - LeftWheel;

    //gcllanksk: Ex 4) Step 2: filtered WhlDiff velocity, 250s/(s+250) at 4ms
    WhlDiff_vel = 0.333*WhlDiff_vel_prev + 166.667*(WhlDiff-WhlDiff_prev);

    //gcllanksk: Ex 4) Step 14: integrate turnrate to get turnref
    turnref = turnref_1 + 0.004*(turnrate + turnrate_1)/2.0;

    //gcllanksk: Ex 4) Step 4: turn error
    errorDiff = turnref - WhlDiff;

    //gcllanksk: Ex 4) Step 5: integrate turn error, trapezoidal rule
    integralDiff = integralDiff_prev + 0.004*(errorDiff + errorDiff_prev)/2.0;

    //gcllanksk: Ex 4) Step 6: PID turn command
    turn_standing = Kp*errorDiff + Ki*integralDiff - Kd*WhlDiff_vel;

    //gcllanksk: Ex 4) Step 7: anti-windup, hold integral when turn is over 4
    if (fabs(turn_standing) > 4) integralDiff = integralDiff_prev;
    
    //gcllanksk: Ex 4) Step 8: saturate at +/-4 so turn doesn't overpower balance
    if (turn_standing > 4) turn_standing = 4;
    if (turn_standing < -4) turn_standing = -4;

    //gcllanksk: Ex 4) Step 9: save previous values
    errorDiff_prev = errorDiff;
    WhlDiff_prev = WhlDiff;
    WhlDiff_vel_prev = WhlDiff_vel;
    integralDiff_prev = integralDiff;
    turnref_1 = turnref;
    turnrate_1 = turnrate;

    // Insert SWI ISR Code here.......
    //ex3
    //gcllanksk: Ex 3) Step 1: filtered wheel velocities (rad/s), 125s/(s+125) at 4ms
    LeftWheel_velocity = 0.6*LeftWheel_velocity_prev + 100.0*(LeftWheel-LeftWheel_prev);
    RightWheel_velocity = 0.6*RightWheel_velocity_prev + 100.0*(RightWheel-RightWheel_prev);
    
    //gcllanksk: Ex 3) Step 2: filtered gyro rate derivative, 125s/(s+125) at 4ms
    gyrorate_dot = 0.6*gyrorate_dot_prev + 100.0*(gyro_value-gyro_value_prev);
	//gcllanksk: here, we worked on created values to balance the segbot in a standing pose. this was not super steady and we had to adjust our gains to achieve a relatively still robot. 
	

    //gcllanksk: Ex 3) Step 3: ubal, 4-state full-state feedback for balance
    ubal = -k1*tilt_value - k2*gyro_value - k3*(LeftWheel_velocity+RightWheel_velocity)/2.0 - k4*gyrorate_dot;

    //gcllanksk: Ex 3) Step 4: split ubal evenly between both wheels
    //gcllanksk: Ex 4) Step 10: add turn_standing to right, subtract from left
    // uRight = ubal/2.0 + turn_standing;
    // uLeft = ubal/2.0 - turn_standing;



    //gcllanksk: Ex 5) Step 1: speed error, reference minus average wheel velocity
    eSpeed = (Segbot_refSpeed - (LeftWheel_velocity + RightWheel_velocity)/2.0);

    //gcllanksk: Ex 5) integrate speed error, trapezoidal rule at 4ms
    IK_eSpeed = IK_eSpeed_prev + 0.004*(eSpeed + eSpeed_prev)/2.0;

    //gcllanksk: Ex 5) Step 2: PI speed control
    ForwardBackwardCommand = KpSpeed*eSpeed + KiSpeed*IK_eSpeed;

    //gcllanksk: Ex 5) Step 3: anti-windup, hold integral when command is over 3
    if (fabs(ForwardBackwardCommand) > 3) IK_eSpeed = IK_eSpeed_prev;

    //gcllanksk: Ex 5) Step 4: saturate command at +/-4
    if (ForwardBackwardCommand > 4) ForwardBackwardCommand = 4;
    if (ForwardBackwardCommand < -4) ForwardBackwardCommand = -4;


    //gcllanksk: Ex 5) save previous values
    IK_eSpeed_prev = IK_eSpeed;
    eSpeed_prev = eSpeed;

    //gcllanksk: Ex 5) subtract ForwardBackwardCommand from both wheels to drive forward/backward
    uRight = ubal/2.0 + turn_standing - ForwardBackwardCommand;
    uLeft = ubal/2.0 - turn_standing - ForwardBackwardCommand;

    //gcllanksk: Ex 3) Step 5: send commands to the motors
    setEPWM2A(uRight);
    setEPWM2B(uLeft);

    //gcllanksk: Ex 3) Step 6: save previous values
    
    LeftWheel_prev = LeftWheel;
    RightWheel_prev = RightWheel;
    LeftWheel_meters_prev = LeftWheel_meters;
    RightWheel_meters_prev = RightWheel_meters;
    LeftWheel_velocity_prev = LeftWheel_velocity;
    RightWheel_velocity_prev = RightWheel_velocity;
    gyro_value_prev = gyro_value;
    gyrorate_dot_prev = gyrorate_dot;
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

    if ((numTimer0calls%250) == 0) {
        displayLEDletter(LEDdisplaynum);
        LEDdisplaynum++;
        if (LEDdisplaynum == 0xFFFF) {  // prevent roll over exception
            LEDdisplaynum = 0;
        }
    }
	
	
    //Clear GPIO9 Low to act as a Slave Select. Right now, just to scope. Later to select DAN28027 chip
    //GpioDataRegs.GPACLEAR.bit.GPIO9 = 1;
    //    SpibRegs.SPIFFRX.bit.RXFFIL = 2; // Issue the SPIB_RX_INT when two values are in the RX FIFO
    //    SpibRegs.SPITXBUF = 0x4A3B; // 0x4A3B and 0xB517 have no special meaning. Wanted to send
    //    SpibRegs.SPITXBUF = 0xB517; // something so you can see the pattern on the Oscilloscope
    //    SpibRegs.SPIFFRX.bit.RXFFIL = 3; // Issue the SPIB_RX_INT when two values are in the RX FIFO
    //    SpibRegs.SPITXBUF = 0xDA;
    //    SpibRegs.SPITXBUF = 500; // PWM value
    //    SpibRegs.SPITXBUF = 2200; // PWM Value
    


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
    SpibRegs.SPITXBUF = (0x7700 | 0x0019); // 0x7700 GCNK: Added offset for accelx from lab 5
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
    SpibRegs.SPITXBUF = (0x7A00 | 0x0010); // 0x7A00 GCNK: Added offset for accely from lab 5
    while(SpibRegs.SPIFFRX.bit.RXFFST !=1);
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x7B00 | 0x00FA); // 0x7B00
    while (SpibRegs.SPIFFRX.bit.RXFFST != 1)
        ;
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x7D00 | 0x0028); // 0x7D00 GCNK: Added offset for accelz from lab 5
    while (SpibRegs.SPIFFRX.bit.RXFFST != 1)
        ;
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(10);
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPITXBUF = (0x7E00 | 0x0050); // 0x7E00
    while (SpibRegs.SPIFFRX.bit.RXFFST != 1)
        ;
    GpioDataRegs.GPCSET.bit.GPIO66 = 1;
    temp = SpibRegs.SPIRXBUF;
    DELAY_US(50);

    // Clear SPIB interrupt source just in case it was issued due to any of the above initializations.
    SpibRegs.SPIFFRX.bit.RXFFOVFCLR = 1; // Clear Overflow flag
    SpibRegs.SPIFFRX.bit.RXFFINTCLR = 1; // Clear Interrupt flag
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP6;
}

//gcllanksk ex 2: kalman filter, which works by combining two sensors to get increased accuracy. this is because the gyro is fast but drifts, while accelerometer doesn't drift but it is slow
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

    accelx = accelx_raw * (4.0 / 32767.0);
    accely = accely_raw * (4.0 / 32767.0);
    accelz = accelz_raw * (4.0 / 32767.0);

    gyrox = gyrox_raw * (250.0 / 32767.0);
    gyroy = gyroy_raw * (250.0 / 32767.0);
    gyroz = gyroz_raw * (250.0 / 32767.0);

    // This post of the SWI interrupt is only needed in Lab 6
    // Comment out these next eight lines for Lab 7, the given code in Lab 7 performs the SWI Post and blinks the LEDs
    // if ((SpibNumCalls % 4) == 0) {
    //     PieCtrlRegs.PIEIFR12.bit.INTx9 = 1; // Software Trigger, Post, SWI interrupt.
    // }
    // if ((numTimer0calls % 50) == 0) {
    //     // Blink LaunchPad LEDs
    //     GpioDataRegs.GPBTOGGLE.bit.GPIO34 = 1;
    //     GpioDataRegs.GPATOGGLE.bit.GPIO31 = 1;
    // }

    // In Lab7, Cut and Paste the Lab 7 code right here

    //EX 2 Lab 7
    // Code to be copied into SPIB_isr interrupt function after the IMU measurements have been collected.
    if (calibration_state == 0) {
        calibration_count++;
        if (calibration_count == 2000) {
            calibration_state = 1;
            calibration_count = 0;
        }
    } else if (calibration_state == 1) {
        accelx_offset += accelx;
        accely_offset += accely;
        accelz_offset += accelz;
        gyrox_offset += gyrox;
        gyroy_offset += gyroy;
        gyroz_offset += gyroz;
        calibration_count++;
        if (calibration_count == 2000) {
            calibration_state = 2;
            accelx_offset /= 2000.0;
            accely_offset /= 2000.0;
            accelz_offset /= 2000.0;
            gyrox_offset /= 2000.0;
            gyroy_offset /= 2000.0;
            gyroz_offset /= 2000.0;
            calibration_count = 0;
            doneCal = 1;
        }
    } else if (calibration_state == 2) {
        accelx -= (accelx_offset);
        accely -= (accely_offset);
        accelz -= (accelz_offset - accelzBalancePoint); //gcllanksk: accelzBalancePoint tuned so tilt reads zero at the balance point
        gyrox -= gyrox_offset;
        gyroy -= gyroy_offset;
        gyroz -= gyroz_offset;
        /*--------------Kalman Filtering code start---------------------------------------------------
        ------------------*/ //gcllanksk: kalman filter code itself , first predict with gyro but this has drift 
        float tiltrate = (gyrox * PI) / 180.0; // rad/s
        float pred_tilt, z, y, S;
        // Prediction Step
        pred_tilt = kalman_tilt + T * tiltrate;
        pred_P = kalman_P + Q;
        // Update Step
        z = -accelz; // Note the negative here due to the polarity of AccelZ
        y = z - pred_tilt;
        S = pred_P + R;
        kalman_K = pred_P / S;
        kalman_tilt = pred_tilt + kalman_K * y;
        kalman_P = (1 - kalman_K) * pred_P;
        AverageIndex++;
        // Kalman Filter used
        tilt_array[AverageIndex] = kalman_tilt;
        gyro_array[AverageIndex] = tiltrate;
        LeftWheelArray[AverageIndex] = readEncLeft();
        RightWheelArray[AverageIndex] = readEncRight();
        if (AverageIndex >= 3) { // should never be greater than 3
            tilt_value = (tilt_array[0] + tilt_array[1] + tilt_array[2] + tilt_array[3]) / 4.0;
            gyro_value = (gyro_array[0] + gyro_array[1] + gyro_array[2] + gyro_array[3]) / 4.0;
            LeftWheel = (LeftWheelArray[0] + LeftWheelArray[1] + LeftWheelArray[2] + LeftWheelArray[3]) / 4.0;
            RightWheel = (RightWheelArray[0] + RightWheelArray[1] + RightWheelArray[2] + RightWheelArray[3]) / 4.0;
            AverageIndex = -1;
            PieCtrlRegs.PIEIFR12.bit.INTx9 = 1; // Manually cause the interrupt for the SWI
        }
    }
    if ((SpibNumCalls % 200) == 0) {
        if (doneCal == 0) {
            GpioDataRegs.GPATOGGLE.bit.GPIO31 = 1; // Blink Blue LED while calibrating
        }
        GpioDataRegs.GPBTOGGLE.bit.GPIO34 = 1; // Always Block Red LED
    }
    if ((SpibNumCalls % 200) == 0) {
        UARTPrint = 1;
    }
    SpibNumCalls++;

    SpibRegs.SPIFFRX.bit.RXFFOVFCLR = 1; // Clear Overflow flag
    SpibRegs.SPIFFRX.bit.RXFFINTCLR = 1; // Clear Interrupt flag
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP6;
}

__interrupt void ADCA_ISR(void) {
    ADCINA2result = AdcaResultRegs.ADCRESULT0;
    ADCINA3result = AdcaResultRegs.ADCRESULT1;

    ADCINA2result_volts = (ADCINA2result / 4095.0) * 3.0;
    ADCINA3result_volts = (ADCINA3result / 4095.0) * 3.0;

    // GCNK: for loops implemented same as before.
    yk2 = 0;
    yk3 = 0;
    x2[0] = ADCINA2result_volts;
    x3[0] = ADCINA3result_volts;
    for (int i = 0; i <= 21; i++) {
        yk2 += b[i] * x2[i];
        yk3 += b[i] * x3[i];
    }
    for (int j = 21; j > 0; j--) {
        x2[j] = x2[j - 1];
        x3[j] = x3[j - 1];
    }

    // if ((numADCA_ISRcalls % 100) == 0) {// Print ADCIND0 and ADCIND1’s voltage value to Tera Term every 100ms
    // 	UARTPrint = 1;
    // }
    GpioDataRegs.GPCCLEAR.bit.GPIO66 = 1;
    SpibRegs.SPIFFRX.bit.RXFFIL = 8;
    SpibRegs.SPITXBUF = 0xBA00;
    SpibRegs.SPITXBUF = 0x0000;
    SpibRegs.SPITXBUF = 0x0000;
    SpibRegs.SPITXBUF = 0x0000;
    SpibRegs.SPITXBUF = 0x0000;
    SpibRegs.SPITXBUF = 0x0000;
    SpibRegs.SPITXBUF = 0x0000;
    SpibRegs.SPITXBUF = 0x0000;
    numADCA_ISRcalls++;

    AdcaRegs.ADCINTFLGCLR.bit.ADCINT1 = 1; // clear interrupt flag
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP1;
}

void init_eQEPs(void) {
    // setup eQEP1 pins for input
    EALLOW;
    // Disable internal pull-up for the selected output pins for reduced power consumption
    GpioCtrlRegs.GPAPUD.bit.GPIO20 = 1;   // Disable pull-up on GPIO20 (EQEP1A)
    GpioCtrlRegs.GPAPUD.bit.GPIO21 = 1;   // Disable pull-up on GPIO21 (EQEP1B)
    GpioCtrlRegs.GPAQSEL2.bit.GPIO20 = 2; // Qual every 6 samples
    GpioCtrlRegs.GPAQSEL2.bit.GPIO21 = 2; // Qual every 6 samples
    EDIS;
    // This specifies which of the possible GPIO pins will be EQEP1 functional pins.
    // Comment out other unwanted lines.
    GPIO_SetupPinMux(20, GPIO_MUX_CPU1, 1);
    GPIO_SetupPinMux(21, GPIO_MUX_CPU1, 1);
    EQep1Regs.QEPCTL.bit.QPEN = 0;      // make sure eqep in reset
    EQep1Regs.QDECCTL.bit.QSRC = 0;     // Quadrature count mode
    EQep1Regs.QPOSCTL.all = 0x0;        // Disable eQep Position Compare
    EQep1Regs.QCAPCTL.all = 0x0;        // Disable eQep Capture
    EQep1Regs.QEINT.all = 0x0;          // Disable all eQep interrupts
    EQep1Regs.QPOSMAX = 0xFFFFFFFF;     // use full range of the 32 bit count
    EQep1Regs.QEPCTL.bit.FREE_SOFT = 2; // EQep uneffected by emulation suspend in Code Composer
    EQep1Regs.QPOSCNT = 0;
    EQep1Regs.QEPCTL.bit.QPEN = 1; // Enable EQep
    // setup QEP2 pins for input
    EALLOW;
    // Disable internal pull-up for the selected output pinsfor reduced power consumption
    GpioCtrlRegs.GPBPUD.bit.GPIO54 = 1;   // Disable pull-up on GPIO54 (EQEP2A)
    GpioCtrlRegs.GPBPUD.bit.GPIO55 = 1;   // Disable pull-up on GPIO55 (EQEP2B)
    GpioCtrlRegs.GPBQSEL2.bit.GPIO54 = 2; // Qual every 6 samples
    GpioCtrlRegs.GPBQSEL2.bit.GPIO55 = 2; // Qual every 6 samples
    EDIS;
    GPIO_SetupPinMux(54, GPIO_MUX_CPU1, 5); // set GPIO54 and eQep2A
    GPIO_SetupPinMux(55, GPIO_MUX_CPU1, 5); // set GPIO54 and eQep2B
    EQep2Regs.QEPCTL.bit.QPEN = 0;          // make sure qep reset
    EQep2Regs.QDECCTL.bit.QSRC = 0;         // Quadrature count mode
    EQep2Regs.QPOSCTL.all = 0x0;            // Disable eQep Position Compare
    EQep2Regs.QCAPCTL.all = 0x0;            // Disable eQep Capture
    EQep2Regs.QEINT.all = 0x0;              // Disable all eQep interrupts
    EQep2Regs.QPOSMAX = 0xFFFFFFFF;         // use full range of the 32 bit count.
    EQep2Regs.QEPCTL.bit.FREE_SOFT = 2;     // EQep uneffected by emulation suspend
    EQep2Regs.QPOSCNT = 0;
    EQep2Regs.QEPCTL.bit.QPEN = 1; // Enable EQep
}
float readEncLeft(void) {
    int32_t raw = 0;
    uint32_t QEP_maxvalue = 0xFFFFFFFFU; // 4294967295U
    raw = EQep1Regs.QPOSCNT;
    if (raw >= QEP_maxvalue / 2)
        raw -= QEP_maxvalue; // I don't think this is needed and never true
    // 100 slits in the encoder disk so 100 square waves per one revolution of the
    // DC motor's back shaft. Then Quadrature Decoder mode multiplies this by 4 so 400 counts/one rev
    // of the DC motor's back shaft. Then the gear motor's gear ratio is 30:1.
return (raw*(-2.0*PI/12000.0)); // GCNK: Count per revolution to count per radian to count per meter when dividing by 17.6. Negated for forward
}
float readEncRight(void) {
    int32_t raw = 0;
    uint32_t QEP_maxvalue = 0xFFFFFFFFU; // 4294967295U -1 32bit signed int
    raw = EQep2Regs.QPOSCNT;
    if (raw >= QEP_maxvalue / 2)
        raw -= QEP_maxvalue; // I don't think this is needed and never true
    // 100 slits in the encoder disk so 100 square waves per one revolution of the
    // DC motor's back shaft. Then Quadrature Decoder mode multiplies this by 4 so 400 counts/one rev
    // of the DC motor's back shaft. Then the gear motor's gear ratio is 30:1.
return (raw*(2.0*PI/12000.0)); // GCNK: Count per revolution to count per radian to count per meter when dividing by 17.6
}

//gcnk: grabbed from lab 3
void setEPWM2A(float controleffort) { // right
	//GCNK: Saturation checks
    if (controleffort > 10.0) {
        controleffort = 10.0;
    }
    if (controleffort < -10.0) {
        controleffort = -10.0;
    }
    EPwm2Regs.CMPA.bit.CMPA = EPwm2Regs.TBPRD/2.0 + (EPwm2Regs.TBPRD/2.0)*controleffort/10.0;
}
void setEPWM2B(float controleffort){ //left
	//GCNK: Saturation checks
    if (controleffort > 10.0) {
        controleffort = 10.0;
    }
    if (controleffort < -10.0) {
        controleffort = -10.0;
    }
    EPwm2Regs.CMPB.bit.CMPB  = EPwm2Regs.TBPRD/2.0 + ( EPwm2Regs.TBPRD/2.0)*controleffort/-10.0;
}
