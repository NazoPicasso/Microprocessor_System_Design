// Lab 5 - Additional Candidate / Practice Tasks (Fixed & Tested)
// Comprehensive implementations of Low, Medium, and High difficulty tasks for RSLK MSP432

#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include "msp.h"
#include "../CE2007 2/inc/Clock.h"
#include "../CE2007 2/inc/LaunchPad.h"
#include "../CE2007 2/inc/Motor.h"
#include "../CE2007 2/inc/Bump.h"
#include "../CE2007 2/inc/Reflectance.h"
#include "../CE2007 2/inc/ADC14.h"
#include "../CE2007 2/inc/IRDistance.h"
#include "../CE2007 2/inc/UART0.h"
#include "../CE2007 2/inc/TA3InputCapture.h"
#include "../CE2007 2/inc/CortexM.h"

// -----------------------------------------------------------------------------
// Constants and Helper Macros for UART and Sensors
// -----------------------------------------------------------------------------
#define SEND    0   // Appends CRLF
#define REPLACE 1   // Returns carriage to overwrite line

/**
 * Custom UART string sender matching original function signatures
 */
void UARTSend(const char* str, int mode) {
    if (mode == REPLACE) {
        UART0_OutChar('\r');
    }
    UART0_OutString((char*)str);
    if (mode == SEND) {
        UART0_OutString("\r\n");
    }
}

/**
 * Convert 8-bit value to an 8-character binary string
 */
char* toByte(uint8_t val) {
    static char binStr[9];
    for (int i = 7; i >= 0; i--) {
        binStr[7 - i] = (val & (1 << i)) ? '1' : '0';
    }
    binStr[8] = '\0';
    return binStr;
}

/**
 * Sample the Center IR distance sensor (P4.1, ADC Channel 12)
 * Returns: raw 14-bit ADC sample
 */
uint32_t IR_ReadCenter(void) {
    uint32_t raw17, raw12, raw16;
    ADC_In17_12_16(&raw17, &raw12, &raw16);
    return raw12;
}

// -----------------------------------------------------------------------------
// Tachometer Support (Timer A3 Input Capture on P10.4 and P8.2)
// -----------------------------------------------------------------------------
#define SMCLK_FREQ       12000000UL // 12 MHz SMCLK
#define PULSES_PER_REV   360UL      // Romi optical encoder: 360 pulses/rev
#define RPM_NUMERATOR    (SMCLK_FREQ * 60UL / PULSES_PER_REV) // = 2,000,000

volatile uint16_t Period0 = 0; // right wheel (P10.4)
volatile uint16_t First0  = 0;
volatile uint32_t Done0   = 0;

volatile uint16_t Period2 = 0; // left wheel (P8.2)
volatile uint16_t First2  = 0;
volatile uint32_t Done2   = 0;

void PeriodMeasure0(uint16_t time) {
    Period0 = (time - First0) & 0xFFFF;
    First0 = time;
    Done0++;
}

void PeriodMeasure2(uint16_t time) {
    Period2 = (time - First2) & 0xFFFF;
    First2 = time;
    Done2++;
}

uint32_t ConvertToRPM(uint16_t period) {
    if (period == 0) return 0;
    return (RPM_NUMERATOR / period);
}

// -----------------------------------------------------------------------------
// Unified Hardware Initialization
// -----------------------------------------------------------------------------
void AllPeripherals_Init(void) {
    DisableInterrupts();
    Clock_Init48MHz();
    LaunchPad_Init();
    Bump_Init();
    Reflectance_Init();
    ADC0_InitSWTriggerCh17_12_16();
    Motor_Init();
    Motor_Stop();
    UART0_Init();
    EnableInterrupts();
}

// =============================================================================
// LOW-LEVEL (L) TASKS
// =============================================================================

/**
 * L-Task 1: Blink LED with Pattern (Morse code / Heartbeat effect)
 */
void LTask_BlinkPattern(void) {
    for (int i = 0; i < 3; i++) {            // Quick 3 blinks
        LaunchPad_LED(1);
        Clock_Delay1ms(200);
        LaunchPad_LED(0);
        Clock_Delay1ms(200);
    }
    Clock_Delay1ms(500);                     // Pause before heartbeat effect
    for (int i = 0; i < 2; i++) {            // Heartbeat effect: two short blinks
        LaunchPad_LED(1);
        Clock_Delay1ms(100);
        LaunchPad_LED(0);
        Clock_Delay1ms(100);
    }
    Clock_Delay1ms(800);                     // Longer pause to complete cycle
}

/**
 * L-Task 2: Move Forward and Stop on Obstacle (Using Center IR Sensor)
 * Robot moves forward and stops if obstacle detected closer than 10 cm (100 mm).
 */
void LTask_MoveForwardAndStop(void) {
    int32_t distance;
    Motor_Forward(2000, 2000);               // Move forward with medium speed
    while (1) {
        // Read distance from center IR sensor (converted to mm)
        distance = CenterConvert(IR_ReadCenter());
        if (distance > 0 && distance < 100) { // If obstacle is closer than 10 cm
            Motor_Stop();
            UARTSend("Obstacle Detected! Stopping...", SEND);
            break;
        }
        Clock_Delay1ms(100);                 // Check every 100 ms
    }
}

/**
 * L-Task 3: Display Binary Representation of Bump Sensors
 * Positive logic: switch pressed = LED ON & bit 1.
 */
void LTask_DisplayBumpBinary(void) {
    uint8_t rawBump, hit;
    while (1) {
        rawBump = Bump_Read();               // Raw is negative logic (0x3F = none pressed)
        hit = (~rawBump) & 0x3F;             // Invert: 1 = switch pressed

        LaunchPad_Output(hit & 0x07);        // Display lower 3 bits on RGB LEDs
        UARTSend("Bump sensor state: ", SEND);
        UARTSend(toByte(hit), SEND);         // Show binary representation

        // Break if SW1 pressed
        if (LaunchPad_Input() != 0) break;
        Clock_Delay1ms(500);                 // Refresh every 500 ms
    }
    LaunchPad_Output(0);
}

// =============================================================================
// MEDIUM-LEVEL (M) TASKS
// =============================================================================

/**
 * M-Task 1: Move Forward, Detect Black Line, and Turn 90 Degrees
 * Moves forward until reflectance center sensors detect a black line, then turns 90 deg.
 */
void MTask_MoveTurnOnLine(void) {
    Motor_Forward(2500, 2500);               // Move forward
    while (1) {
        uint8_t reflectanceData = Reflectance_Read(1000);
        if (reflectanceData & 0x18) {        // If center two sensors (P7.3, P7.4) detect black
            Motor_Stop();
            UARTSend("Line Detected! Turning 90 Degrees.", SEND);
            Motor_Right(2000, 2000);         // Perform 90-degree turn
            Clock_Delay1ms(800);             // Adjust delay for a precise turn
            Motor_Stop();
            break;
        }
        Clock_Delay1ms(50);
    }
}

/**
 * M-Task 2: Bumper Triggered Reverse and Turn
 * If obstacle is bumped (Bump_Read() != 0x3F), reverse and turn left to avoid.
 */
void MTask_BumperAvoidance(void) {
    Motor_Forward(2000, 2000);               // Move forward initially
    while (1) {
        uint8_t bumpData = Bump_Read();
        // Correct negative-logic check: 0x3F means NO switches are pressed
        if (bumpData != 0x3F) {              // If ANY bumper is pressed
            Motor_Stop();
            UARTSend("Collision detected! Reversing and turning...", SEND);
            Motor_Backward(2000, 2000);      // Reverse for a short time
            Clock_Delay1ms(500);
            Motor_Stop();
            Motor_Left(2000, 2000);          // Turn left to avoid obstacle
            Clock_Delay1ms(500);
            Motor_Stop();
            Motor_Forward(2000, 2000);       // Continue forward
        }

        // Break on SW1 press
        if (LaunchPad_Input() != 0) break;
        Clock_Delay1ms(50);                  // Check bumpers every 50 ms
    }
    Motor_Stop();
}

/**
 * M-Task 3: Line Following with Reflectance Sensors
 * Uses weighted average position to adjust motor speeds and stay centered on line.
 */
void MTask_LineFollowing(void) {
    uint8_t reflectanceData;
    int32_t position;
    while (1) {
        reflectanceData = Reflectance_Read(1000);
        position = Reflectance_Position(reflectanceData);

        if (position > 200) {                // Line is to the right
            Motor_Left(3000, 1500);
        } else if (position < -200) {        // Line is to the left
            Motor_Right(1500, 3000);
        } else {                             // Line is centered
            Motor_Forward(2500, 2500);
        }

        // Break on SW1 press or bumper hit
        if (LaunchPad_Input() != 0 || Bump_Read() != 0x3F) break;
        Clock_Delay1ms(50);                  // Control rate ~20 Hz
    }
    Motor_Stop();
}

// =============================================================================
// HIGH-LEVEL (H) TASKS
// =============================================================================

/**
 * H-Task 1: Maze Navigation Using Reflectance and Bump Sensors
 * Follows line in maze; stops safely when a bump sensor detects an obstacle.
 */
void HTask_MazeNavigation(void) {
    uint8_t reflectanceData;
    int32_t position;
    bool obstacleDetected = false;

    while (!obstacleDetected) {
        reflectanceData = Reflectance_Read(1000);
        position = Reflectance_Position(reflectanceData);

        if (position > 200) {                // Turn slightly left if line is to the right
            Motor_Left(3000, 2000);
        } else if (position < -200) {        // Turn slightly right if line is to the left
            Motor_Right(2000, 3000);
        } else {                             // Move forward when on line
            Motor_Forward(2500, 2500);
        }

        // Correct negative-logic check: 0x3F means no bump
        if (Bump_Read() != 0x3F) {
            obstacleDetected = true;
            Motor_Stop();
            UARTSend("Obstacle detected. Stopping.", SEND);
        }

        Clock_Delay1ms(50);
    }
}

/**
 * H-Task 2: Binary to Decimal Converter with UART Output (No conversion library)
 * Reads 6 bump switches: Bump0=bit0 ... Bump5=bit5.
 * Displays Binary, Decimal, and Hexadecimal over UART.
 */
void HTask_BinaryToDecimal_Converter(void) {
    uint8_t rawBump, hit;
    uint32_t decimalValue;

    UARTSend("Press bump switches to input binary value (SW1 to exit)", SEND);

    while (1) {
        rawBump = Bump_Read();
        hit = (~rawBump) & 0x3F;             // Positive logic: Bump0=bit0 ... Bump5=bit5
        decimalValue = hit;

        // Display without sprintf/snprintf using dedicated UART functions
        UART0_OutString("Binary: ");
        for (int i = 5; i >= 0; i--) {
            UART0_OutChar((hit & (1 << i)) ? '1' : '0');
        }
        UART0_OutString(" | Decimal: ");
        UART0_OutUDec(decimalValue);
        UART0_OutString(" | Hex: 0x");
        UART0_OutUHex(decimalValue);
        UART0_OutString("\r\n");

        if (LaunchPad_Input() != 0) break;
        Clock_Delay1ms(500);                 // Slow down updates for readability
    }
}

/**
 * H-Task 3: Search Pattern and Obstacle Avoidance
 * Moves forward, scans with Center IR sensor; on obstacle (<10cm) turns right.
 */
void HTask_SearchPattern(void) {
    int32_t distance;
    bool obstacleDetected = false;

    while (!obstacleDetected) {
        Motor_Forward(2500, 2500);
        distance = CenterConvert(IR_ReadCenter());
        if (distance > 0 && distance < 100) { // If obstacle detected within 10 cm
            Motor_Stop();
            UARTSend("Obstacle detected. Turning right.", SEND);
            Motor_Right(2500, 2500);         // Turn right to avoid obstacle
            Clock_Delay1ms(800);             // Adjust delay for precise 90-deg turn
            Motor_Stop();
            obstacleDetected = true;
        }

        if (Bump_Read() != 0x3F || LaunchPad_Input() != 0) break;
        Clock_Delay1ms(100);
    }
    Motor_Stop();
}

/**
 * H-Task 4: Detect End of Line (All sensors detect white / off-road)
 */
void LineFollowWithEndDetection(void) {
    uint8_t reflectanceData;
    int32_t position;
    bool endOfLineDetected = false;

    while (!endOfLineDetected) {
        reflectanceData = Reflectance_Read(2000);  // Read reflectance sensor data
        position = Reflectance_Position(reflectanceData);

        if (reflectanceData == 0x00) {            // All sensors see white (end of line)
            Motor_Stop();
            UARTSend("End of line detected (all white). Stopping.", SEND);
            endOfLineDetected = true;
            break;
        }

        if (position > 200) {
            Motor_Left(3000, 1500);
        } else if (position < -200) {
            Motor_Right(1500, 3000);
        } else {
            Motor_Forward(2500, 2500);
        }

        if (Bump_Read() != 0x3F || LaunchPad_Input() != 0) break;
        Clock_Delay1ms(50);
    }
    Motor_Stop();
}

/**
 * H-Task 5: Line Following with Bump End Detection
 */
void LineFollowWithBumpEndDetection(void) {
    uint8_t reflectanceData;
    int32_t position;

    Motor_Forward(2000, 2000);

    while (1) {
        reflectanceData = Reflectance_Read(2000);
        position = Reflectance_Position(reflectanceData);

        if (Bump_Read() != 0x3F) {                // Collision at end of line
            Motor_Stop();
            UARTSend("Obstacle detected by bump sensor at end of line. Stopping.", SEND);
            break;
        }

        if (position > 200) {
            Motor_Left(3000, 1500);
        } else if (position < -200) {
            Motor_Right(1500, 3000);
        } else {
            Motor_Forward(2500, 2500);
        }

        if (LaunchPad_Input() != 0) break;
        Clock_Delay1ms(50);
    }
    Motor_Stop();
}

/**
 * H-Task 6: Display Tachometer Wheel RPM While Moving
 */
void DisplayTachometerWhileMoving(void) {
    uint32_t leftRPM = 0, rightRPM = 0;
    uint32_t count = 0;

    TimerA3Capture_Init(&PeriodMeasure0, &PeriodMeasure2);  // Initialize tachometer capture
    Motor_Forward(2200, 2200);                             // Start moving forward

    while (1) {
        Clock_Delay1ms(100);
        count++;

        if (count % 10 == 0) { // Every 1 second
            leftRPM  = ConvertToRPM(Period2);
            rightRPM = ConvertToRPM(Period0);

            UART0_OutString("Left RPM = ");
            UART0_OutUDec(leftRPM);
            UART0_OutString(" | Right RPM = ");
            UART0_OutUDec(rightRPM);
            UART0_OutString("\r\n");
        }

        // Stop on bumper collision or SW1
        if (Bump_Read() != 0x3F || LaunchPad_Input() != 0) {
            Motor_Stop();
            UARTSend("Bumper/Stop detected. Stopping...", SEND);
            break;
        }
    }
    Motor_Stop();
}

// =============================================================================
// MAIN ENTRY POINT / TEST MENU
// =============================================================================
#ifndef LAB5_MENU_ACTIVE
int main(void) {
    AllPeripherals_Init();
    UARTSend("=== Lab 5 Additional Possible Tasks Ready ===", SEND);
    UARTSend("Press SW1 to run first task, or call specific task functions directly.", SEND);

    // Default demonstration: run LTask_BlinkPattern
    LTask_BlinkPattern();

    while (1) {
        WaitForInterrupt();
    }
}
#endif
