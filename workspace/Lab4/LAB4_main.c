//#############################################################################
// FILE:   LABstarter_main.c
//
// TITLE:  Lab Starter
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

// Count variables
uint32_t numTimer0calls = 0;
uint32_t numTimer1calls = 0;
uint32_t numTimer2calls = 0;
uint32_t numSWIcalls = 0;
extern uint32_t numRXA;
uint16_t UARTPrint = 0;
uint16_t LEDdisplaynum = 0;

float input_D0voltage;
int16_t adcd0result;
int16_t adcd1result;
int32_t adcd1count;

int16_t adca0result;
int16_t adca1result;
int32_t adcacount;

int16_t adcbresult;
int32_t adcbcount;

int16_t adcbpresult;
int32_t adcbpcount;

//old code for ex2
//xk is the current ADC reading, xk_1 is the ADC reading one millisecond ago, xk_2 two milliseconds ago,etc
float xk = 0;
float xk_1 = 0;
float xk_2 = 0;
float xk_3 = 0;
float xk_4 = 0;

float xk_array[5] = {0,0,0,0,0};

//yk is the filtered value
float yk = 0;
float yk0 = 0;
float yk1 = 0;
//b is the filter coefficients
//float b[5] = {0.2,0.2,0.2,0.2,0.2}; // 0.2 is 1/5th therefore a 5 point average
/*float b[5]={	3.3833240118424500e-02,
	2.4012702387971546e-01,
	4.5207947200372001e-01,
	2.4012702387971546e-01,
	3.3833240118424500e-02};
*/
/*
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
	-4.3821884069440866e-04};  //from matlab
*/

float b1[32]={	-6.3046914864397781e-04,
	-1.8185681242784432e-03,
	-2.5619416124584835e-03,
	-1.5874939943956356e-03,
	2.3695126689747283e-03,
	8.3324969783531745e-03,
	1.1803612855040628e-02,
	6.7592967793297116e-03,
	-9.1745119977290276e-03,
	-2.9730906886035854e-02,
	-3.9816452266421658e-02,
	-2.2301647638687885e-02,
	3.1027965907247091e-02,
	1.1114350049251466e-01,
	1.9245540210070616e-01,
	2.4373020388648489e-01,
	2.4373020388648489e-01,
	1.9245540210070616e-01,
	1.1114350049251466e-01,
	3.1027965907247091e-02,
	-2.2301647638687885e-02,
	-3.9816452266421658e-02,
	-2.9730906886035854e-02,
	-9.1745119977290276e-03,
	6.7592967793297116e-03,
	1.1803612855040628e-02,
	8.3324969783531745e-03,
	2.3695126689747283e-03,
	-1.5874939943956356e-03,
	-2.5619416124584835e-03,
	-1.8185681242784432e-03,
	-6.3046914864397781e-04};

//band pass filter coefficients
float b[101]={	2.0089131384901189e-03,
	6.4032873499578257e-04,
	-1.7662310132503232e-03,
	-1.8966231855838305e-03,
	7.9038298787437351e-04,
	2.8250866960543805e-03,
	9.7274726769560401e-04,
	-2.8535932093218877e-03,
	-3.2069079180517862e-03,
	1.3777460739363854e-03,
	5.0108857805228751e-03,
	1.7369488778204024e-03,
	-5.0869489066624621e-03,
	-5.6717260737981379e-03,
	2.4066077632725344e-03,
	8.6179538038498836e-03,
	2.9352017836365091e-03,
	-8.4357135384937314e-03,
	-9.2235281203422257e-03,
	3.8369713729420694e-03,
	1.3470983718227265e-02,
	4.4992711557421830e-03,
	-1.2684979985041105e-02,
	-1.3611937750688198e-02,
	5.5600514925786852e-03,
	1.9176967391055025e-02,
	6.2956283333651299e-03,
	-1.7455271677881138e-02,
	-1.8429536833842460e-02,
	7.4103785848253292e-03,
	2.5171457314971449e-02,
	8.1418571044648627e-03,
	-2.2250769713411951e-02,
	-2.3165078063428900e-02,
	9.1879041586406633e-03,
	3.0795414085640446e-02,
	9.8318928762857975e-03,
	-2.6528873794684955e-02,
	-2.7276081156801468e-02,
	1.0686709091186502e-02,
	3.5390668308456476e-02,
	1.1166118673320269e-02,
	-2.9780034614308674e-02,
	-3.0269173855075885e-02,
	1.1725680290077495e-02,
	3.8398491060813118e-02,
	1.1981403290429392e-02,
	-3.1604759414221806e-02,
	-3.1774940699058347e-02,
	1.2176082500102332e-02,
	3.9444917234878495e-02,
	1.2176082500102332e-02,
	-3.1774940699058347e-02,
	-3.1604759414221806e-02,
	1.1981403290429392e-02,
	3.8398491060813118e-02,
	1.1725680290077495e-02,
	-3.0269173855075885e-02,
	-2.9780034614308674e-02,
	1.1166118673320269e-02,
	3.5390668308456476e-02,
	1.0686709091186502e-02,
	-2.7276081156801468e-02,
	-2.6528873794684955e-02,
	9.8318928762857975e-03,
	3.0795414085640446e-02,
	9.1879041586406633e-03,
	-2.3165078063428900e-02,
	-2.2250769713411951e-02,
	8.1418571044648627e-03,
	2.5171457314971449e-02,
	7.4103785848253292e-03,
	-1.8429536833842460e-02,
	-1.7455271677881138e-02,
	6.2956283333651299e-03,
	1.9176967391055025e-02,
	5.5600514925786852e-03,
	-1.3611937750688198e-02,
	-1.2684979985041105e-02,
	4.4992711557421830e-03,
	1.3470983718227265e-02,
	3.8369713729420694e-03,
	-9.2235281203422257e-03,
	-8.4357135384937314e-03,
	2.9352017836365091e-03,
	8.6179538038498836e-03,
	2.4066077632725344e-03,
	-5.6717260737981379e-03,
	-5.0869489066624621e-03,
	1.7369488778204024e-03,
	5.0108857805228751e-03,
	1.3777460739363854e-03,
	-3.2069079180517862e-03,
	-2.8535932093218877e-03,
	9.7274726769560401e-04,
	2.8250866960543805e-03,
	7.9038298787437351e-04,
	-1.8966231855838305e-03,
	-1.7662310132503232e-03,
	6.4032873499578257e-04,
	2.0089131384901189e-03};
//ex3 
float xk0 = 0;
float xk1 = 0;
float xk0_array[22] = {0};
float xk1_array[22] = {0};

//ex4
float xkb = 0;
float xkb_array[32] = {0};
float ykb = 0;
//ex4 bp
float xkbp = 0;
float xkbp_array[101] = {0};
float ykbp = 0;

//This function sets DACA to the voltage between 0.0V and 3.0V passed to this function.
//If outside 0.0V to 3.0V the output is saturated at 0.0V to 3.0V
//Example code
//float myu = 2.25;
//setDACA(myu); // DACA will now output 2.25 Volts
void setDACA(float dacouta0) {
    int16_t DACOutInt = 0;
    DACOutInt = dacouta0*(4096.0/3.0); // perform scaling of 0.0 – almost 3.0V to 0 - 4095
    if (DACOutInt > 4095) DACOutInt = 4095;
    if (DACOutInt < 0) DACOutInt = 0;
    DacaRegs.DACVALS.bit.DACVALS = DACOutInt;
}

void setDACB(float dacouta1) {
    int16_t DACOutInt = 0;
    DACOutInt = dacouta1*(4096.0/3.0); // perform scaling of 0.0 – almost 3.0V to 0 - 4095
    if (DACOutInt > 4095) DACOutInt = 4095;
    if (DACOutInt < 0) DACOutInt = 0;
    DacbRegs.DACVALS.bit.DACVALS = DACOutInt;
}
//EX 1 code
/* 
//adcd1 pie interrupt
__interrupt void ADCD_ISR (void) {
    adcd0result = AdcdResultRegs.ADCRESULT0;
    adcd1result = AdcdResultRegs.ADCRESULT1;
    // Here convert adcd0result to volts, saving in a global float variable
    input_D0voltage = adcd0result * (3.0/4096.0);

    // Here write voltage value to DACA
    setDACA(input_D0voltage);

    adcd1count++;
    // Print ADCIND0’s voltage value to Tera Term every 100ms
    if (adcd1count % 100 == 0) {
			serial_printf(&SerialA,"ADCIND0 voltage :", input_D0voltage);
            UARTPrint = 1;
    }

    //Acknowledge that interrupt function is finished
    //You should not add any code after these two lines.
    AdcdRegs.ADCINTFLGCLR.bit.ADCINT1 = 1; // clear interrupt flag
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP1;
}
*/

//EX 2 interrrupt code
//adcd1 pie interrupt
__interrupt void ADCD_ISR (void) {
    adcd0result = AdcdResultRegs.ADCRESULT0;
    adcd1result = AdcdResultRegs.ADCRESULT1;
    // Here covert ADCIND0, ADCIND1 to volts
    xk = adcd0result* (3.0/4096.0);
    //yk = b[0]*xk + b[1]*xk_1 + b[2]*xk_2 + b[3]*xk_3 + b[4]*xk_4;
    //Save past states before exiting from the function so that next sample they are the older state


    xk_array[0] = xk;
    yk = 0;
    for (int i =0; i<=21;i++){
        yk += b[i]*xk_array[i];
    }

    for (int i =21; i>0;i--){
        xk_array[i] = xk_array[i-1];
    }
    // Here write yk to DACA channel
    // setDACA(yk);
    // Print ADCIND0 and ADCIND1’s voltage value to Tera Term every 100ms
    adcd1count++;
    // Print ADCIND0’s voltage value to Tera Term every 100ms
    if (adcd1count % 100 == 0) {
			//UARTPrint = 1; //ex2
    }    
    AdcdRegs.ADCINTFLGCLR.bit.ADCINT1 = 1; //clear interrupt flag
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP1;
}

//EX 3 code for interrupt
//adca1 pie interrupt
__interrupt void ADCA_ISR (void) {
    adca0result = AdcaResultRegs.ADCRESULT0;
    adca1result = AdcaResultRegs.ADCRESULT1;
    // Here covert ADCIND0, ADCIND1 to volts
    xk0 = adca0result* (3.0/4096.0);
    xk1 = adca1result* (3.0/4096.0);

    xk0_array[0] = xk0;
    xk1_array[0] = xk1;

    yk0 = 0;
    yk1 = 0;
    for (int i =0; i<=21;i++){
        yk0 += b[i]*xk0_array[i];
        yk1 += b[i]*xk1_array[i];
    }

    for (int i =21; i>0;i--){
        xk0_array[i] = xk0_array[i-1];
        xk1_array[i] = xk1_array[i-1];
    }

    // Here write yk to DACA channel
    // setDACA(yk0);
    // setDACA(yk1);
    // Print ADCIND0 and ADCIND1’s voltage value to Tera Term every 100ms
    adcacount++;
    // Print ADCIND0’s voltage value to Tera Term every 100ms
    if (adcacount % 100 == 0) {
			UARTPrint = 1;
    }     
    AdcaRegs.ADCINTFLGCLR.bit.ADCINT1 = 1; //clear interrupt flag
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP1;
}


//EX 4 code for interrupt
//adcb pie interrupt
// __interrupt void ADCB_ISR (void) {
//     GpioDataRegs.GPBSET.bit.GPIO52 = 1;
//     adcbresult = AdcbResultRegs.ADCRESULT0;
//     // Here covert ADCIND0, ADCIND1 to volts
//     xkb = adcbresult* (3.0/4096.0);

//     xkb_array[0] = xkb;

//     ykb = 0;
//     for (int i =0; i<=31;i++){
//         ykb += b1[i]*xkb_array[i];
//     }

//     for (int i = 31; i>0;i--){
//         xkb_array[i] = xkb_array[i-1];
//     }

//     // Here write yk to DACA channel
//     //setDACA(ykb);
//     // Print ADCIND0 and ADCIND1’s voltage value to Tera Term every 100ms
//     adcbcount++;
//     // Print ADCIND0’s voltage value to Tera Term every 100ms
//     if (adcbcount % 100 == 0) {
// 			//UARTPrint = 1;
//     }     
//     AdcbRegs.ADCINTFLGCLR.bit.ADCINT1 = 1; //clear interrupt flag
//     PieCtrlRegs.PIEACK.all = PIEACK_GROUP1;
//     GpioDataRegs.GPBCLEAR.bit.GPIO52 = 1;
// }

//EX 4 code for interrupt
//adcb pie interrupt
//band pass filter
__interrupt void ADCB_ISR (void) {
    GpioDataRegs.GPBSET.bit.GPIO52 = 1;
    adcbpresult = AdcbResultRegs.ADCRESULT0;
    // Here covert ADCIND0, ADCIND1 to volts
    xkbp = adcbpresult* (3.0/4096.0);

    xkbp_array[0] = xkbp;

    ykbp = 0;
    for (int i =0; i<=100;i++){
        ykbp += b[i]*xkbp_array[i];
    }

    for (int i = 100; i>0;i--){
        xkbp_array[i] = xkbp_array[i-1];
    }

    // Here write yk to DACA channel
    setDACA(ykbp+1.5);
    // Print ADCIND0 and ADCIND1’s voltage value to Tera Term every 100ms
    adcbpcount++;
    // Print ADCIND0’s voltage value to Tera Term every 100ms
    if (adcbpcount % 100 == 0) {
			UARTPrint = 1;
    }     
    AdcbRegs.ADCINTFLGCLR.bit.ADCINT1 = 1; //clear interrupt flag
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP1;
    GpioDataRegs.GPBCLEAR.bit.GPIO52 = 1;
}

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


	//Logic Computation Time Measuring Jawn
    GPIO_SetupPinMux(52, GPIO_MUX_CPU1, 0);
    GPIO_SetupPinOptions(52, GPIO_OUTPUT, GPIO_PUSHPULL);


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
    PieVectTable.ADCD1_INT = &ADCD_ISR;
    PieVectTable.ADCA1_INT = &ADCA_ISR;
    PieVectTable.ADCB1_INT = &ADCB_ISR;
    PieVectTable.EMIF_ERROR_INT = &SWI_isr;
    EDIS;    // This is needed to disable write to EALLOW protected registers


    // Initialize the CpuTimers Device Peripheral. This function can be
    // found in F2837xD_CpuTimers.c
    InitCpuTimers();

    // Configure CPU-Timer 0, 1, and 2 to interrupt every given period:
    // 200MHz CPU Freq,                       Period (in uSeconds)
    ConfigCpuTimer(&CpuTimer0, LAUNCHPAD_CPU_FREQUENCY, 10000);
    ConfigCpuTimer(&CpuTimer1, LAUNCHPAD_CPU_FREQUENCY, 20000);
    ConfigCpuTimer(&CpuTimer2, LAUNCHPAD_CPU_FREQUENCY, 40000);

    // Enable CpuTimer Interrupt bit TIE
    CpuTimer0Regs.TCR.all = 0x4000;
    CpuTimer1Regs.TCR.all = 0x4000;
    CpuTimer2Regs.TCR.all = 0x4000;

	init_serialSCIA(&SerialA,115200);

    EALLOW;
    EPwm5Regs.ETSEL.bit.SOCAEN = 0; // Disable SOC on A group
    EPwm5Regs.TBCTL.bit.CTRMODE = 3; // freeze counter
    EPwm5Regs.ETSEL.bit.SOCASEL = 2; // Select Event when counter equal to PRD
    EPwm5Regs.ETPS.bit.SOCAPRD = 1; // Generate pulse on 1st event (“pulse” is the same as “trigger”)
    EPwm5Regs.TBCTR = 0x0; // Clear counter
    EPwm5Regs.TBPHS.bit.TBPHS = 0x0000; // Phase is 0
    EPwm5Regs.TBCTL.bit.PHSEN = 0; // Disable phase loading
    EPwm5Regs.TBCTL.bit.CLKDIV = 0; // divide by 1 50Mhz Clock
    EPwm5Regs.TBPRD = 50000; // Set Period to 1ms sample. Input clock is 50MHz.
    // Notice here that we are not setting CMPA or CMPB because we are not using the PWM signal
    EPwm5Regs.ETSEL.bit.SOCAEN = 1; //enable SOCA
    EPwm5Regs.TBCTL.bit.CTRMODE = 0; //unfreeze, and enter up count mode
    EDIS;

    //EX 4 EPWM 7 Setup
       EALLOW;
    EPwm7Regs.ETSEL.bit.SOCAEN = 0; // Disable SOC on A group
    EPwm7Regs.TBCTL.bit.CTRMODE = 3; // freeze counter
    EPwm7Regs.ETSEL.bit.SOCASEL = 2; // Select Event when counter equal to PRD
    EPwm7Regs.ETPS.bit.SOCAPRD = 1; // Generate pulse on 1st event (“pulse” is the same as “trigger”)
    EPwm7Regs.TBCTR = 0x0; // Clear counter
    EPwm7Regs.TBPHS.bit.TBPHS = 0x0000; // Phase is 0
    EPwm7Regs.TBCTL.bit.PHSEN = 0; // Disable phase loading
    EPwm7Regs.TBCTL.bit.CLKDIV = 0; // divide by 1 50Mhz Clock
    EPwm7Regs.TBPRD = 5000; // Set Period to 10000 Hz / (used to be 0.25 ms) sample. Input clock is 50MHz. 
    // Notice here that we are not setting CMPA or CMPB because we are not using the PWM signal
    EPwm7Regs.ETSEL.bit.SOCAEN = 1; //enable SOCA
    EPwm7Regs.TBCTL.bit.CTRMODE = 0; //unfreeze, and enter up count mode
    EDIS;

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
    //Many statements commented out, To be used when using ADCA or ADCB.    ME 461 4
    //ADCA (EX 3)
    AdcaRegs.ADCSOC0CTL.bit.CHSEL = 2; //SOC0 will convert Channel you choose Does not have to    be A2
    AdcaRegs.ADCSOC0CTL.bit.ACQPS = 99; //sample window is acqps + 1 SYSCLK cycles = 500ns
    AdcaRegs.ADCSOC0CTL.bit.TRIGSEL = 0x0D;// EPWM5 ADCSOCA or another trigger you choose will    trigger SOC0
    AdcaRegs.ADCSOC1CTL.bit.CHSEL = 3; //SOC1 will convert Channel you choose Does not have to    be A3
    AdcaRegs.ADCSOC1CTL.bit.ACQPS = 99; //sample window is acqps + 1 SYSCLK cycles = 500ns
    AdcaRegs.ADCSOC1CTL.bit.TRIGSEL =  0x0D;// EPWM5 ADCSOCA or another trigger you choose will    trigger SOC1
    AdcaRegs.ADCINTSEL1N2.bit.INT1SEL = 1; //set to last SOC that is converted and it will set    INT1 flag ADCA1
    AdcaRegs.ADCINTSEL1N2.bit.INT1E = 1; //enable INT1 flag
    AdcaRegs.ADCINTFLGCLR.bit.ADCINT1 = 1; //make sure INT1 flag is cleared

    //ADCB (EX 4)
    AdcbRegs.ADCSOC0CTL.bit.CHSEL = 4; //SOC0 will convert Channel you choose Does not have to    be B4
    AdcbRegs.ADCSOC0CTL.bit.ACQPS = 99; //sample window is acqps + 1 SYSCLK cycles = 500ns
    AdcbRegs.ADCSOC0CTL.bit.TRIGSEL = 0x11; // EPWM7 ADCSOCA or another trigger you choose will    trigger SOC0
    // AdcbRegs.ADCSOC1CTL.bit.CHSEL = ???; //SOC1 will convert Channel you choose Does not have to    be B1
    // AdcbRegs.ADCSOC1CTL.bit.ACQPS = 99; //sample window is acqps + 1 SYSCLK cycles = 500ns
    // AdcbRegs.ADCSOC1CTL.bit.TRIGSEL = ???; // EPWM5 ADCSOCA or another trigger you choose will    trigger SOC1
    // AdcbRegs.ADCSOC2CTL.bit.CHSEL = ???; //SOC2 will convert Channel you choose Does not have to    be B2
    // AdcbRegs.ADCSOC2CTL.bit.ACQPS = 99; //sample window is acqps + 1 SYSCLK cycles = 500ns
    // AdcbRegs.ADCSOC2CTL.bit.TRIGSEL = ???; // EPWM5 ADCSOCA or another trigger you choose will    trigger SOC2
    // AdcbRegs.ADCSOC3CTL.bit.CHSEL = ???; //SOC3 will convert Channel you choose Does not have to    be B3
    // AdcbRegs.ADCSOC3CTL.bit.ACQPS = 99; //sample window is acqps + 1 SYSCLK cycles = 500ns
    // AdcbRegs.ADCSOC3CTL.bit.TRIGSEL = ???; // EPWM5 ADCSOCA or another trigger you choose will    trigger SOC3
    AdcbRegs.ADCINTSEL1N2.bit.INT1SEL = 0; //set to last SOC that is converted and it will set    INT1 flag ADCB1
    AdcbRegs.ADCINTSEL1N2.bit.INT1E = 1; //enable INT1 flag
    AdcbRegs.ADCINTFLGCLR.bit.ADCINT1 = 1; //make sure INT1 flag is cleared

    //ADCD (from ex1)
    // AdcdRegs.ADCSOC0CTL.bit.CHSEL = 0; // set SOC0 to convert pin D0
    // AdcdRegs.ADCSOC0CTL.bit.ACQPS = 99; //sample window is acqps + 1 SYSCLK cycles = 500ns
    // AdcdRegs.ADCSOC0CTL.bit.TRIGSEL = 0x0D; // EPWM5 ADCSOCA will trigger SOC0  //0D is 13 in hex to dec
    // AdcdRegs.ADCSOC1CTL.bit.CHSEL = 1; //set SOC1 to convert pin D1
    // AdcdRegs.ADCSOC1CTL.bit.ACQPS = 99; //sample window is acqps + 1 SYSCLK cycles = 500ns
    // AdcdRegs.ADCSOC1CTL.bit.TRIGSEL = 0x0D; // EPWM5 ADCSOCA will trigger SOC1

    //this gap we left commented for ex 1
    //AdcdRegs.ADCSOC2CTL.bit.CHSEL = ???; //set SOC2 to convert pin D2
    //AdcdRegs.ADCSOC2CTL.bit.ACQPS = 99; //sample window is acqps + 1 SYSCLK cycles = 500ns
    //AdcdRegs.ADCSOC2CTL.bit.TRIGSEL = ???; // EPWM5 ADCSOCA will trigger SOC2
    //AdcdRegs.ADCSOC3CTL.bit.CHSEL = ???; //set SOC3 to convert pin D3
    //AdcdRegs.ADCSOC3CTL.bit.ACQPS = 99; //sample window is acqps + 1 SYSCLK cycles = 500ns
    //AdcdRegs.ADCSOC3CTL.bit.TRIGSEL = ???; // EPWM5 ADCSOCA will trigger SOC3

    // AdcdRegs.ADCINTSEL1N2.bit.INT1SEL = 1; //set to SOC1, the last converted, and it will set INT1 flag ADCD1
    // AdcdRegs.ADCINTSEL1N2.bit.INT1E = 1; //enable INT1 flag
    // AdcdRegs.ADCINTFLGCLR.bit.ADCINT1 = 1; //make sure INT1 flag is cleared
    EDIS;

    // Enable DACA and DACB outputs
    EALLOW;
    DacaRegs.DACOUTEN.bit.DACOUTEN = 1; //enable dacA output-->uses ADCINA0
    DacaRegs.DACCTL.bit.LOADMODE = 0; //load on next sysclk
    DacaRegs.DACCTL.bit.DACREFSEL = 1; //use ADC VREF as reference voltage
    DacbRegs.DACOUTEN.bit.DACOUTEN = 1; //enable dacB output-->uses ADCINA1
    DacbRegs.DACCTL.bit.LOADMODE = 0; //load on next sysclk
    DacbRegs.DACCTL.bit.DACREFSEL = 1; //use ADC VREF as reference voltage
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
	
    PieCtrlRegs.PIEIER1.bit.INTx6 = 1;

    //ADCA interrupt numher from table 3-2 PIE channel mapping
    PieCtrlRegs.PIEIER1.bit.INTx1 = 1;

    //ADCB interrupt numher from table 3-2 PIE channel mapping
    PieCtrlRegs.PIEIER1.bit.INTx2 = 1;

	init_serialSCIC(&SerialC,115200);
	init_serialSCID(&SerialD,115200);
    // Enable global Interrupts and higher priority real-time debug events
    EINT;  // Enable Global interrupt INTM
    ERTM;  // Enable Global realtime interrupt DBGM

    
    // IDLE loop. Just sit and loop forever (optional):
    while(1)
    {
        if (UARTPrint == 1 ) {
			//serial_printf(&SerialA,"Num Timer2:%ld Num SerialRX: %ld\r\n",numTimer2calls,numRXA);
            //serial_printf(&SerialA,"ADCIND0 voltage :", input_D0voltage); //ex 1 code
            serial_printf(&SerialA,"ADCIND0 voltage : %.3f ADCIND1 voltage : %.3f\r\n", xk0 , xk1);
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
        displayLEDletter(LEDdisplaynum);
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
		
    numTimer1calls++;
}

// cpu_timer2_isr CPU Timer2 ISR
__interrupt void cpu_timer2_isr(void)
{
	// Blink LaunchPad Blue LED
    GpioDataRegs.GPATOGGLE.bit.GPIO31 = 1;

    numTimer2calls++;
	
	if ((numTimer2calls % 10) == 0) {
		UARTPrint = 1;
	}
}

