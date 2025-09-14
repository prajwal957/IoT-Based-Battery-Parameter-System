#pragma config FOSC = INTIO67
#pragma config FCMEN = OFF        // Fail-Safe Clock Monitor disabled
#pragma config IESO = OFF         // Oscillator Switchover mode disabled
#pragma config PWRTEN = ON         // power up timer enabled
#pragma config BOREN= OFF    // Brown-out Reset enabled in hardware only (SBOREN is disabled)
// #pragma config BORV=285
#pragma config WDTEN  = OFF       // WDT disabled
#pragma config MCLRE= INTMCLR
#pragma config LVP  = OFF
#pragma config CCP3MX = PORTE0

#pragma config PBADEN  = OFF
#pragma config EBTR0    = OFF
#pragma config EBTR1    = OFF
#pragma config EBTR2    = OFF
#pragma config EBTR3    = OFF
#pragma config EBTRB    = OFF
#pragma config WRTD     = OFF
#pragma config CPD = ON
#pragma config DEBUG = OFF
#pragma config CP0 = ON
#pragma config CP1 = ON
#pragma config CP2 = ON
#pragma config CP3 = ON
#pragma config CPB = ON


#include <xc.h>

#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#define _XTAL_FREQ 8000000

#define vref 5.00

#define rs PORTCbits.RC4
#define en PORTBbits.RB6

#define RLY PORTBbits.RB7


#define swt4 PORTBbits.RB0 // Down/Previous
#define swt3 PORTBbits.RB1 // Up/Next
#define swt2 PORTBbits.RB2 // Enter/Confirm
#define swt1 PORTBbits.RB3 // Back/Exit/Save


#define buzzer PORTAbits.RA4

// --- CHANGES FOR 10 BATTERIES START ---

#define NUM_BATTERIES 10 // Define the number of batteries to monitor

unsigned char temp[16]; // Increased temp buffer size for longer strings
unsigned int Rvoltdata[NUM_BATTERIES]; // Array for raw ADC data for each battery
unsigned int battery_voltage[NUM_BATTERIES]; // Array for calculated voltage for each battery
unsigned int divider_values[NUM_BATTERIES]; // Array for calibration dividers for each battery
unsigned char current_battery_idx = 0; // To keep track of which battery is currently displayed/calibrated

// --- CHANGES FOR 10 BATTERIES END ---

unsigned char m1,m2,m3,m4,trip_flag;
unsigned int out_voltage, Rvoltdata_single=0; // Kept for consistency if needed, but array is primary
unsigned int ROvoltdata=0; // This might be repurposed or removed if only battery voltage is needed
float voltage=0.0,current,Rcurrent;
unsigned char overload_bypass,undervolt_counter,overvolt_counter,overcurrent_counter,fault_counterHigh,fault_counterLow;
unsigned int undervolt_limit, overvolt_limit,adcdata,Rcurrentdata;
unsigned char unlock_flag,ct;
unsigned int Rcurdivider;

// Removed volatile for Rinvoltdivider and Routvoltdivider as they are now part of an array
// and will be loaded from EEPROM into divider_values[]
// volatile unsigned int Rinvoltdivider;
// volatile unsigned int Routvoltdivider;

void lcd_string(unsigned char *S);
void lcdcmd(unsigned char);
void lcddata(unsigned char);
void lcdinit(void);
void ADC_Init();
unsigned int ADC_Read(int channel);
void voltage_calibration(unsigned int n,unsigned int vdata, float *result_voltage); // Added float pointer for result
void set_battery_voltage_divider(void); // New function for battery calibration
unsigned int char_combine(unsigned char, unsigned char); //first byte LSB second byte MSB
void data_separate(unsigned int temp); // Changed from long to unsigned int for divider values
void short_beep(void);
void all_voltcur_capture(void); // Will be modified to capture all 10
void all_voltcur_display(void); // Will be modified to display all 10

void Password_unlock(void);
void memory_display(void);
void setting_options(void);
void setting_options1(void);
void divider_load(void); // Will be modified to load all 10 dividers
void INT0service(void);
void INT1service(void);
unsigned char mem_rd(unsigned char addr);
void mem_wrt(unsigned char addr,unsigned char data);


unsigned char current_limit;

////////////////////////////////////////////////////////////////////////////////////
// EEPROM Allocation Update
// Original locations are shifted to accommodate 10 battery dividers

// --- EEPROM LAYOUT REVISION START ---
// 0x00 - 0x13: 10 Battery Voltage Dividers (2 bytes each = 20 bytes)
//              0x00,0x01 for Battery 1
//              0x02,0x03 for Battery 2
//              ...
//              0x12,0x13 for Battery 10

// 0x14 - 0x15: Output Voltage Value (Original 0x06, 0x07)
// 0x16 - 0x17: Under Voltage Value (Original 0x08, 0x09)
// 0x18 - 0x19: Over Voltage Value (Original 0x0A, 0x0B)
// 0x1A: Phase Reversal Detection Bypass (Original 0x0C)
// 0x1B: Overload Detection Bypass (Original 0x0D)
// 0x1C - 0x1D: Current Limit Storage (Original 0x0E, 0x0F)
// 0x1E - 0x23: Six Digit Password Storage (Original 0x10 to 0x15)

// The following original EEPROM locations (0x30 to 0x3B) are repurposed or merged if they were for a separate "output" voltage divider.
// For individual battery monitoring, the concept of "output voltage" might not be needed for each battery.
// We'll assume the original 'Routvoltdivider' is now part of the general 'divider_values' for batteries.
// If you still need distinct 'input' and 'output' dividers for some main bus or output, you'd need to re-allocate accordingly.

// Initial EEPROM data with placeholder values for 10 dividers (e.g., all 285 initially)
// 285 is a common calibration point for voltage dividers (e.g., 10k/2.2k). Adjust as needed.
__EEPROM_DATA(0x1D,0x01, 0x1D,0x01, 0x1D,0x01, 0x1D,0x01); // Bat 1,2,3,4 (285 = 0x011D)
__EEPROM_DATA(0x1D,0x01, 0x1D,0x01, 0x1D,0x01, 0x1D,0x01); // Bat 5,6,7,8
__EEPROM_DATA(0x1D,0x01, 0x1D,0x01, 0xC9,0x00, 0x18,0x01); // Bat 9,10, then original 0x08,0x09 (under, over)
__EEPROM_DATA(0x1D,0x01, 0xFF,0xFF, 0x35,0xFF, '1','1'); // original 0x0A,0x0B,0x0C,0x0D, then current limit, password start

// Note: The EEPROM layout is critical. Ensure these addresses are consistent with your `mem_rd` and `mem_wrt` calls.
// The password and other settings are shifted.

// --- EEPROM LAYOUT REVISION END ---

// EEPROM location 0x00 to 0x13 are used to save dividers of 10 batteries (2 bytes each)
// EEPROM location 0x14 and 0x15 are used to save set output voltage value
// EEPROM location 0x16 and 0x17 are used to save under voltage value
// EEPROM location 0x18 and 0x19 are used to save over voltage value
// EEPROM location 0x1A - Phase Reversal Detection bypass - 0xFF bypass OFF and 0x00 bypass ON
// EEPROM location 0x1B - Over load Detection bypass - 0xFF bypass OFF and 0x00 by pass ON
// EEPROM location 0x1C and 0x1D - Current Limit Storage
// EEPROM location 0x1E to 0x23 - Six Digit Password Storage

// RB0 Input for Key (swt4 - Down/Previous)
// RB1 Input for Key (swt3 - Up/Next)
// RB2 Input for Key (swt2 - Enter/Confirm)
// RB3 Input for Key (swt1 - Back/Exit/Save)


// PORTD LCD Data
// RC4 RS pin of LCD (changed from RC6 in original)
// RB6 EN pin of LCD (changed from RC7 in original) - Please verify these pins!

// --- ADC PIN ASSIGNMENT FOR 10 BATTERIES ---
// Assuming AN0-AN9 for 10 batteries. Adjust based on your PIC's pinout.
// RA0/AN0 - Battery 1 voltage sensing
// RA1/AN1 - Battery 2 voltage sensing
// RA2/AN2 - Battery 3 voltage sensing
// RA3/AN3 - Battery 4 voltage sensing
// RA5/AN4 - Battery 5 voltage sensing
// RE0/AN5 - Battery 6 voltage sensing
// RE1/AN6 - Battery 7 voltage sensing
// RE2/AN7 - Battery 8 voltage sensing
// RB4/AN11 - Battery 9 voltage sensing (or other available AN pin)
// RB5/AN13 - Battery 10 voltage sensing (or other available AN pin)

// If current sensing is still needed for a main load:
// RC5/AN12 - Main Current Sensing (if available)

// RA4 Relay control
// RA7 R phase motor forward (unused for battery monitoring directly)
// RA6 R phase motor reverse (unused for battery monitoring directly)
// RC0 Y phase motor forward (unused for battery monitoring directly)
// RC1 Y phase motor reverse (unused for battery monitoring directly)
// RC2 B phase motor forward (unused for battery monitoring directly)
// RC3 B phase motor reverse (unused for battery monitoring directly)


void __interrupt(high_priority) my_routine(void)
{

if(INTCONbits.INT0IF==1 && INTCONbits.INT0IE==1)
  {
     INT0service();

   }
   if(INTCON3bits.INT1IF==1 && INTCON3bits.INT1IE==1)
  {
    INT1service();
    }
}
//////////////////////////////////////////////
unsigned char mem_rd(unsigned char addr)
{
    EEADR=addr;
    EECON1bits.EEPGD=0;
    EECON1bits.CFGS=0;
    EECON1bits.RD=1;
    return(EEDATA);
}

void mem_wrt(unsigned char addr,unsigned char data)
{
INTCONbits.GIE=0;
EEADR=addr;
EEDATA=data;
EECON1bits.EEPGD=0;
EECON1bits.CFGS=0;
EECON1bits.WREN=1;
INTCONbits.GIE=0;
EECON2=0X55;
EECON2=0XAA;
EECON1bits.WR=1;
while (!PIR2bits.EEIF);
PIR2bits.EEIF=0;
INTCONbits.GIE=1;
}
//////////////////////////////////////////////////////////////////////////////////////////////
void main(void)
{

unsigned int j,n,k=0;
unsigned char tmp1,tmp2;
OSCCON=0xEF;

// --- PORT CONFIGURATION FOR 10 BATTERIES ---
// Assuming:
// RA0-RA3, RA5: Battery 1-5
// RE0-RE2: Battery 6-8
// RB4-RB5: Battery 9-10
// RC4 (RS), RB6 (EN), PORTD (Data) for LCD
// RA4 (Buzzer), RB7 (RLY), RB0-RB3 (Switches)

TRISA=0x3F; // RA0-RA3, RA5 as input (AN0-AN3, AN4) - 0011 1111 binary
TRISB=0x3F; // RB0-RB5 as input (Switches, AN11, AN13) - 0011 1111 binary
TRISC=0x00; // All of PORTC as output for LCD RS and other controls (RC4, others for motors if used)
TRISD=0x00; // All of PORTD as output for LCD data
TRISE=0x07; // RE0, RE1, RE2 as input (AN5, AN6, AN7) - 0000 0111 binary

// TRISAbits.TRISA7=0; // If these pins are used for motors, keep them output.
// TRISAbits.TRISA6=0; // If these pins are used for motors, keep them output.

// ANSELx configuration for analog inputs
ANSELA=0x3F; // RA0-RA3, RA5 analog (0011 1111 binary)
ANSELB=0x30; // RB4, RB5 analog (0011 0000 binary for AN11, AN13)
ANSELC=0x00; // All of PORTC digital (0000 0000 binary)
ANSELD=0x00; // All of PORTD digital (0000 0000 binary)
ANSELE=0x07; // RE0, RE1, RE2 analog (0000 0111 binary for AN5, AN6, AN7)


ADCON2 = 0xD9;

INTCON=0xD0;
INTCON2=0x80;
INTCON3=0xE8;
INTCONbits.INT0IE=1;
INTCON3bits.INT1IE=1;
INTCONbits.INT0IF=0;
INTCON3bits.INT1IF=0;

PORTA=0x00;
PORTB=0x00;
PORTC=0x00;
PORTD=0x00;
PORTE=0x00; // Initialize PORTE

ADC_Init();
buzzer=1;
__delay_ms(200);
buzzer=0;
__delay_ms(40);

    lcdinit();
    __delay_ms(40);

    lcdcmd(0x80);
    lcd_string("FUTUREWATT INNOV");
      lcdcmd(0xC0);
    lcd_string("PVT LTD");


__delay_ms(2500);

divider_load(); // Load all battery dividers from EEPROM
T0CON=0X08;
INTCONbits.TMR0IF=0;

// Initial display of all battery voltages
current_battery_idx = 0; // Start with Battery 1
all_voltcur_capture(); // Capture all battery voltages
all_voltcur_display(); // Display Battery 1 initially
__delay_ms(2500);

// Loop through all batteries for initial display
for (j=0; j < NUM_BATTERIES; j++) {
    current_battery_idx = j;
    all_voltcur_display();
    __delay_ms(1500); // Display each battery for a short period
}

// Re-enable interrupts after initial display
INTCONbits.INT0IE=1;
INTCON3bits.INT1IE=1;
INTCONbits.GIE=1;

//////////////////////////////////////////////////////
while(1)
{
    // Continuously capture and display battery voltages in a loop
    all_voltcur_capture(); // Capture all battery voltages
    for (j=0; j < NUM_BATTERIES; j++) {
        current_battery_idx = j;
        all_voltcur_display(); // Display each battery
        __delay_ms(1000); // Display for 1 second
    }
}
}

////////////////////////////////////////////////////////////////////////////
//////////////////////////////////////////////////////////////////
void ADC_Init(void)
{
ADCON1 = 0x00; // All AN pins are analog, Vref+ = AVDD, Vref- = AVSS
ADCON2 = 0xD9;
ADRESH = 0;
ADRESL = 0;
}

unsigned int ADC_Read(int channel)
{
unsigned int digital;
// Select ADC channel
ADCON0 = (channel << 2) | 0x01; // Set CHS bits and turn on ADC (ADON=1)

ADCON0bits.GO=1;
while(ADCON0bits.GO_nDONE==1);
digital = (ADRESH*256) | (ADRESL);
return(digital);
}
//////////////////////////////////////////////////
//////////////////////////////////////////////////////////////////////////
// Modified voltage_calibration to pass result by pointer
void voltage_calibration(unsigned int n,unsigned int vdata, float *result_voltage)
{
    float tdata;

    // The calibration formula might need adjustment based on your specific voltage divider circuit
    // and battery voltage range.
    // Example: A 1:10 divider on a 15V battery would give 1.5V at ADC.
    // ADC max value (1023 for 5V) = 5V. So 1 ADC unit = 5/1023 = 0.00488V
    // Raw_ADC_Value * (Vref / 1024) * Divider_Ratio
    // Here 'n' is the 'Divider_Ratio' or a calibration factor.
    // The original formula was: tdata=2.4+0.01*n; voltage=vdata/tdata;
    // Let's assume 'n' is the actual divider ratio (e.g., if n=100, then 100/1).
    // Or if 'n' represents something else, adjust this.
    // A common approach is: V_real = (ADC_reading * Vref / 1024) * Calibration_Factor.
    // Your 'n' is a divider value, so it might be like:
    // real_voltage = (vdata * (vref / 1023.0)) * ((float)n / 100.0); // Assuming n is like 100x ratio

    // Sticking to the original formula structure but passing result by pointer
    tdata = 74.48 + 0.01 * n; // This formula might need to be re-evaluated for battery voltage scaling
    *result_voltage = (float)vdata / tdata; // Cast vdata to float for floating point division
}
///////////////////////////////////////////////////////////////////

///////////////////////////////////////////////////
unsigned int char_combine(unsigned char c1, unsigned char c2)
{
unsigned int tmp;
tmp=c2;
tmp=(tmp << 8) | c1;
return(tmp);
}
///////////////////////////////////////////////////
// Modified data_separate to work with unsigned int (for divider values)
void data_separate(unsigned int temp)
{
    m1=temp & 0x00FF; // LSB
    m2=(temp>>8) & 0x00FF; // MSB
}
////////////////////////////////////////////////////////////////////////
////////////////////////////////////////
void lcdcmd(unsigned char data)
{
    rs=0;
    PORTD=data;
    en=1;
    __delay_ms(2);
    en=0;
}
////////////////////////////////////////////////////
void lcddata(unsigned char data)
{

    rs=1;
    PORTD=data;
    en=1;
    __delay_ms(2);
    en=0;

}
/////////////////////////////////////////////////
/////////////////////////////////////////////////
void lcd_string(unsigned char *S)
{
    while(*S)
    {
        lcddata(*S);
        S++;
    }
}
//////////////////////////////////////////////////////////////////////////////////
void lcdinit(void)
{
    lcdcmd(0x01);
    __delay_ms(70);
    lcdcmd(0x38); // 8-bit mode, 2 lines, 5x8 dots
    __delay_ms(2);
    lcdcmd(0x06); // Increment cursor, no shift
      __delay_ms(2);
    lcdcmd(0x0C); // Display ON, Cursor OFF, Blink OFF
     __delay_ms(2);
}
//////////////////////////////////////////////////////////////////////////////////
// Modified all_voltcur_capture to read 10 battery voltages
void all_voltcur_capture(void)
{
    unsigned char i, j;
    unsigned int temp_adc_sum;
    int adc_channel_map[NUM_BATTERIES] = {
        0,  // AN0 for Battery 1
        1,  // AN1 for Battery 2
        2,  // AN2 for Battery 3
        3,  // AN3 for Battery 4
        4,  // AN4 for Battery 5 (RA5)
        5,  // AN5 for Battery 6 (RE0)
        6,  // AN6 for Battery 7 (RE1)
        7,  // AN7 for Battery 8 (RE2)
        11, // AN11 for Battery 9 (RB4)
        13  // AN13 for Battery 10 (RB5)
    };

    for(i = 0; i < NUM_BATTERIES; i++)
    {
        temp_adc_sum = 0;
        for(j = 0; j < 60; j++) // Average 60 readings for stability
        {
            adcdata = ADC_Read(adc_channel_map[i]);
            temp_adc_sum += adcdata;
        }
        Rvoltdata[i] = temp_adc_sum / 60;

        // Calculate voltage for each battery using its specific divider
        voltage_calibration(divider_values[i], Rvoltdata[i], &voltage);
        battery_voltage[i] = (unsigned int)voltage; // Store as integer voltage
    }
}

////////////////////////////////////////////////////////////////////////
// Modified all_voltcur_display to show current_battery_idx's voltage
void all_voltcur_display(void)
{
    lcdcmd(0x01);
    lcdcmd(0x80); // Line 1
    sprintf(temp, "BAT %d: %d V", current_battery_idx + 1, battery_voltage[current_battery_idx]);
    lcd_string(temp);

    // If you still want to display other general parameters, you can add them here
    // or cycle through them on the second line. For now, focusing on battery voltages.
    // lcdcmd(0xC0); // Line 2
    // sprintf(temp,"CUR=%.1fA",Rcurrent); // Assuming Rcurrent is for a general system current
    // lcd_string(temp);
}

///////////////////////////////////////////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////
void Password_unlock(void)
{
    unsigned char j,k,m,ch,pointer,p,sslength;
    unsigned int counter;
counter=0;

unlock_flag=0;

    temp[0]=' ' ;
    temp[1]=' ' ;
    temp[2]=' ' ;
    temp[3]=' ' ;
    temp[4]=' ' ;
    temp[5]=' ' ;

lcdcmd(0x01);
lcd_string("ENTER 6 DIGIT");
lcdcmd(0xC0);
lcd_string("PASSWORD");

 __delay_ms(2000); // Reduced delay

lcdcmd(0x01);
lcd_string("CODE DIGIT: "); // Clear LCD and prompt for code
lcdcmd(0xC0); // Move to second line for input

k=0; // Start with 0
pointer=0;
while(1)
{
    // Display current input position
    lcdcmd(0xC0 + pointer);
    lcddata('_'); // Blinking cursor or placeholder for current digit

    __delay_ms(200); // Shorter delay for responsiveness
    lcdcmd(0xC0 + pointer);
    lcddata(temp[pointer] == ' ' ? ' ' : '*'); // Mask password input

    counter++;
    if(counter > 100) { // Timeout if no input for a while (e.g., 20 seconds)
        break;
    }

    if(swt3==0) // Up/Next
    {
        short_beep();
        __delay_ms(150); // Debounce
        counter=0;
        k++;
        if(k>9) k=0;
        temp[pointer] = (0x30+k); // Store ASCII digit temporarily for display
        lcdcmd(0xC0 + pointer);
        lcddata('*'); // Show masked digit
    }

    if(swt4==0) // Down/Previous
    {
        short_beep();
        __delay_ms(150); // Debounce
        counter=0;
        k--;
        if(k>9) k=9; // Unsigned char underflow protection
        temp[pointer] = (0x30+k); // Store ASCII digit temporarily for display
        lcdcmd(0xC0 + pointer);
        lcddata('*'); // Show masked digit
    }

    if(swt2==0) // Enter/Confirm digit
    {
        short_beep();
        __delay_ms(150); // Debounce
        temp[pointer] = (0x30+k); // Confirm the digit
        pointer++;
        counter=0;
        if(pointer >= 6) { // If all 6 digits entered
            break;
        }
        k=0; // Reset digit for next input
    }

    if(swt1==0) // Back/Clear last digit
    {
        short_beep();
        __delay_ms(150); // Debounce
        if(pointer > 0) {
            pointer--;
        }
        temp[pointer]=' '; // Clear digit
        lcdcmd(0xC0 + pointer);
        lcd_string(" "); // Clear display
        counter=0;
    }
}


if( (temp[0]==mem_rd(0x1E) )&& (temp[1]==mem_rd(0x1F)) && (temp[2]==mem_rd(0x20))&& (temp[3]==mem_rd(0x21)) && (temp[4]==mem_rd(0x22)) && (temp[5]==mem_rd(0x23)) )
{
    unlock_flag=1;
    lcdcmd(0x01);
    lcd_string("UNLOCK");
    lcdcmd(0xC0);
    lcd_string("SUCCESSFUL");
    __delay_ms(2000);
}
else
{
    lcdcmd(0x01);
    lcd_string("INCORRECT");
    lcdcmd(0xC0);
    lcd_string("PASSWORD");
    __delay_ms(2000);
}

}
//////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////
void setting_options(void)
{
    unsigned char k,choice;
    unsigned int counter;

    // Password authentication before entering settings
    Password_unlock();
    if(unlock_flag == 0) return; // Exit if password is incorrect

    lcdcmd(0x01);
    lcd_string("1. BAT CALIB");
    lcdcmd(0xC0);
    lcd_string("2. SET LIMITS");
    __delay_ms(2000);

    k = 1; // Default choice
    counter = 0;
    while(1) {
        lcdcmd(0x01);
        lcd_string("1. BAT CALIB");
        lcdcmd(0xC0);
        lcd_string("2. SET LIMITS");
        lcdcmd(0x80); // Move cursor to choice display
        lcddata((k == 1) ? '>' : ' '); // Indicate selection
        lcdcmd(0xC0); // Move cursor to choice display
        lcddata((k == 2) ? '>' : ' '); // Indicate selection

        __delay_ms(200);
        counter++;
        if(counter > 150) break; // Timeout after 30 seconds

        if(swt3==0) { // Up/Next
            short_beep();
            __delay_ms(150);
            counter=0;
            k++;
            if(k > 2) k = 1;
        }
        if(swt4==0) { // Down/Previous
            short_beep();
            __delay_ms(150);
            counter=0;
            k--;
            if(k < 1) k = 2;
        }
        if(swt2==0) { // Enter/Confirm
            short_beep();
            __delay_ms(150);
            choice = k;
            break;
        }
    }

    if(choice == 1) {
        set_battery_voltage_divider(); // New battery calibration function
    } else if (choice == 2) {
        // setting_options1(); // This is for setting limits, uncomment if needed
        lcdcmd(0x01);
        lcd_string("SET LIMITS");
        lcdcmd(0xC0);
        lcd_string("NOT IMPLEMENTED");
        __delay_ms(2000);
    }
}
//////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////////////////
void setting_options1(void)
{
    // This function can be expanded to set overall system limits like:
    // Undervoltage limit, Overvoltage limit, Overcurrent limit, etc.
    // Similar to Password_unlock or set_battery_voltage_divider in structure.
    lcdcmd(0x01);
    lcd_string("SET SYSTEM LIMITS");
    lcdcmd(0xC0);
    lcd_string("UNDER CONSTRUCTION");
    __delay_ms(2000);
}
////////////////////////////////////////
void short_beep(void)
{
    buzzer=1;
    __delay_ms(20);
    buzzer=0;
}
//////////////////////////////////////////////////////////////
// New function to calibrate individual battery voltage dividers
void set_battery_voltage_divider(void)
{
    unsigned int vdata_display;
    unsigned int current_divider_val;
    unsigned char selected_bat = 0; // Start with Battery 1 (index 0)
    unsigned int counter;

    while(1)
    {
        all_voltcur_capture(); // Recapture all voltages frequently
        vdata_display = battery_voltage[selected_bat];
        current_divider_val = divider_values[selected_bat];

        lcdcmd(0x01);
        sprintf(temp, "BAT %d CALIB", selected_bat + 1);
        lcd_string(temp);

        lcdcmd(0xC0);
        sprintf(temp, "V=%dV DIV=%d", vdata_display, current_divider_val);
        lcd_string(temp);

        __delay_ms(200);

        counter++;
        if (counter > 250) { // Timeout after 50 seconds (250 * 200ms)
            break;
        }

        if(swt3==0) // Up/Next Battery or Increment Divider
        {
            short_beep();
            __delay_ms(150); // Debounce
            counter=0;
            if(swt2==0) { // If swt2 (Enter) is held, adjust divider
                current_divider_val++;
                if (current_divider_val > 800) current_divider_val = 1; // Wrap around
                divider_values[selected_bat] = current_divider_val;
            } else { // Otherwise, select next battery
                selected_bat++;
                if(selected_bat >= NUM_BATTERIES) selected_bat = 0; // Wrap around
            }
        }
        if(swt4==0) // Down/Previous Battery or Decrement Divider
        {
            short_beep();
            __delay_ms(150); // Debounce
            counter=0;
            if(swt2==0) { // If swt2 (Enter) is held, adjust divider
                current_divider_val--;
                if (current_divider_val > 800) current_divider_val = 800; // Unsigned underflow protection
                if (current_divider_val == 0) current_divider_val = 1; // Prevent zero divider
                divider_values[selected_bat] = current_divider_val;
            } else { // Otherwise, select previous battery
                selected_bat--;
                if(selected_bat >= NUM_BATTERIES) selected_bat = NUM_BATTERIES - 1; // Wrap around
            }
        }

        if(swt1==0) // Save and Exit
        {
            short_beep();
            __delay_ms(150); // Debounce
            // Save all dividers back to EEPROM
            for(unsigned char i = 0; i < NUM_BATTERIES; i++) {
                data_separate(divider_values[i]);
                mem_wrt(i * 2, m1);     // LSB at (index * 2)
                mem_wrt(i * 2 + 1, m2); // MSB at (index * 2 + 1)
            }

            lcdcmd(0x01);
            lcd_string("CALIB COMPLETE!");
            lcdcmd(0xC0);
            lcd_string("SAVING DATA...");
            __delay_ms(2000);
            break; // Exit calibration mode
        }
    }
    divider_load(); // Reload to ensure data integrity
}
///////////////////////////////////////////////////////////////////

//////////////////////////////////////////////////////////////////////////
// Modified divider_load to load all 10 battery dividers
void divider_load(void)
{
    unsigned char c1,c2;
    unsigned char i;

    // Load 10 battery voltage dividers
    for(i = 0; i < NUM_BATTERIES; i++) {
        c1 = mem_rd(i * 2);       // LSB
        c2 = mem_rd(i * 2 + 1);   // MSB
        divider_values[i] = char_combine(c1, c2);
        if (divider_values[i] == 0) divider_values[i] = 285; // Default if EEPROM is erased/zero
    }

    // Load other general settings (shifted addresses)
    out_voltage=char_combine(mem_rd(0x14),mem_rd(0x15)); // Adjusted EEPROM address
    undervolt_limit=char_combine(mem_rd(0x16),mem_rd(0x17)); // Adjusted EEPROM address
    overvolt_limit=char_combine(mem_rd(0x18),mem_rd(0x19)); // Adjusted EEPROM address
    overload_bypass=mem_rd(0x1B); // Adjusted EEPROM address
    current_limit=mem_rd(0x1C); // Adjusted EEPROM address (assuming 1 byte for current limit)
    // Rcurdivider = char_combine(mem_rd(0x36),mem_rd(0x37)); // If you still have a separate current divider
}
//////////////////////////////////////////////////////////////
void INT0service(void)
{
    INTCONbits.GIE=0;
    INTCONbits.INT0IE=0;
    INTCON3bits.INT1IE=0;
    unsigned char j,m;
    m=0;

    // Detect long press on swt4 (RB0)
    for(j=0;j<180;j++) // 180 * 500us = 90ms (too short for long press, increase)
    {
        if(swt4==0) // If button is held
        {
            m++;
        } else { // If button is released during loop, it's not a long press
            m=0;
            break;
        }
        __delay_us(500);
    }

    // A longer delay for long press detection, e.g., 500ms (1000 * 500us)
    // Adjust 'j' loop count or delay_us as needed. Let's make it more robust.
    // A better long press:
    if (swt4 == 0) { // Check initial press
        unsigned int long_press_timer = 0;
        while (swt4 == 0 && long_press_timer < 2000) { // Hold for ~1 second (2000 * 500us)
            __delay_us(500);
            long_press_timer++;
        }
        if (long_press_timer >= 2000) { // If held for long press duration
            short_beep();
            setting_options(); // Enter setting options
        } else {
            // Short press action (if any)
        }
    }


    INTCONbits.INT0IF=0;
    INTCONbits.INT0IE=1;
    INTCON3bits.INT1IE=1;
    INTCONbits.GIE=1;

}
////////////////////////////////////////////////////
void INT1service(void)
{
    INTCONbits.GIE=0;
    INTCONbits.INT0IE=0;
    INTCON3bits.INT1IE=0;
    unsigned char j,m;

    m=0;

    // Detect long press on swt3 (RB1)
    if (swt3 == 0) { // Check initial press
        unsigned int long_press_timer = 0;
        while (swt3 == 0 && long_press_timer < 2000) { // Hold for ~1 second (2000 * 500us)
            __delay_us(500);
            long_press_timer++;
        }
        if (long_press_timer >= 2000) { // If held for long press duration
            short_beep();
            // Add specific action for long press on swt3, e.g., reset counters, debug info
            lcdcmd(0x01);
            lcd_string("DEBUG MODE...");
            __delay_ms(1000);

        } else {
            // Short press action on swt3: Cycle through battery display forward
            short_beep();
            current_battery_idx++;
            if (current_battery_idx >= NUM_BATTERIES) {
                current_battery_idx = 0; // Wrap around
            }
            all_voltcur_display(); // Update display immediately
        }
    }

    __delay_ms(100); // Small debounce delay after release
    INTCON3bits.INT1IF=0;
    INTCONbits.INT0IE=1;
    INTCON3bits.INT1IE=1;
    INTCONbits.GIE=1;
}
//////////////////////////
//////////////////////////////////