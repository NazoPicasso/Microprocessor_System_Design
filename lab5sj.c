//code 1:Blink RED LED when a black line is detected by Reflectance Sensor #1:

void LTask_BlinkLED_ReflectanceSensor(void) {
    uint8_t sensorData;
    while (1) {
        sensorData = Reflectance_Read(2000);  // Read reflectance sensor data

        if (sensorData & 0x01) { // Check if the first sensor detects a black line
            LaunchPad_LED(1);  // Turn on RED LED
            Clock_Delay1ms(200);  // LED on duration
            LaunchPad_LED(0);  // Turn off RED LED
            Clock_Delay1ms(200);  // LED off duration
        } else {
            LaunchPad_LED(0);  // Ensure LED stays off when no line is detected
        }
    }
}

//code 2: Display Bumper Sensor State on Serial Output:
//This function reads bumper sensor data and sends it over UART, displaying which bumpers are pressed.

void LTask_DisplayBumpers(void) {
    uint8_t bumpData;
    char buffer[50];

    while (1) {
        bumpData = Bump_Read();
        snprintf(buffer, sizeof(buffer), "Bumper Data: %02X\n", bumpData);
        UARTSend(buffer, REPLACE);
        Clock_Delay1ms(500); // Update every 500ms
    }
}


////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


//M-Task (Medium Level Task)

//code 3: Move forward, turn 90 degrees when Reflectance Sensor #1 detects black line:

void MTask_MoveTurn_Reflectance(void) {
    uint8_t sensorData;
    int32_t position;

    UARTSend("[M-TASK] Line Following with 90-degree Turn", SEND);

    Motor_Init();  // Initialize motors

    while (1) {
        sensorData = Reflectance_Read(1000);  // Read reflectance sensor data every 1ms
        position = Reflectance_Position(sensorData);  // Get line position

        // If sensor #1 detects a black line, perform a 90-degree right turn
        if (sensorData & 0x01) {
            Motor_Stop();
            UARTSend("Black Line Detected. Executing 90-Degree Turn.", REPLACE);

            // Perform the 90-degree right turn
            Motor_Right(3000, 3000);  // Turn right at given speed
            TimedPause(800);  // Adjust this value for an accurate 90-degree turn

            // Stop the motors after turning
            Motor_Stop();
            UARTSend("Turn Complete. Stopping Robot.", REPLACE);
            break;  // Exit the loop after the turn
        }
        // Adjust left or right if off-center from the line
        else if (position > 180) {
            Motor_Left(2000, 3000);  // Adjust towards left
            UARTSend("Adjusting Left", REPLACE);
        }
        else if (position < -180) {
            Motor_Right(3000, 2000);  // Adjust towards right
            UARTSend("Adjusting Right", REPLACE);
        }
        // If centered, move forward
        else {
            Motor_Forward(3000, 3000);  // Continue moving forward
            UARTSend("Moving Forward", REPLACE);
        }

        Clock_Delay1ms(100);  // Add delay to reduce sensor polling frequency
    }

    // Ensure the robot is stopped completely before exiting
    Motor_Stop();
    UARTSend("[M-TASK] Task Complete. Robot Stopped.", SEND);
}


////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

//H-Task (High Level Task)

// code 4: Binary to Decimal Converter Using Bump Switches:
//This function takes input from six bump switches and converts it to a decimal value displayed over UART.

void HTask_BinaryToDecimal_Converter(void) {
    uint8_t bumpData;
    uint32_t decimalValue;
    char buffer[50];

    UARTSend("Press bump switches to input binary value", SEND);

    while (1) {
        bumpData = Bump_Read() & 0x3F;  // Read 6-bit binary data from bump switches
        decimalValue = bumpData;  // Convert directly to decimal

        // Display the decimal and hexadecimal value over UART
        snprintf(buffer, sizeof(buffer), "Decimal: %d, Hex: 0x%02X\n", decimalValue, decimalValue);
        UARTSend(buffer, REPLACE);

        Clock_Delay1ms(500);  // Slow down the updates to make them readable
    }
}

//code 5: Maze Navigation Task:

void HTask_MazeNavigation(void) {
    uint8_t sensorData;
    int32_t position;
    bool reachedEnd = false;

    UARTSend("[H-TASK] Maze Navigation Started", SEND);

    Motor_Init();  // Initialize motors
    BumpInt_Init(&BumpDetected);  // Initialize bump sensors

    while (!reachedEnd) {
        sensorData = Reflectance_Read(1000);  // Sample reflectance sensor
        position = Reflectance_Position(sensorData);  // Get line position

        // Stop if end of line or collision is detected
        if (sensorData == 0x00) {  // All sensors see white (end of maze)
            Motor_Stop();
            UARTSend("End of Maze Detected! Stopping.", REPLACE);
            reachedEnd = true;
            break;
        }

        if (IsCollidedFlag) {  // Collision detected by bump sensors
            Motor_Stop();
            UARTSend("Collision Detected! Stopping.", REPLACE);
            reachedEnd = true;
            break;
        }

        // Line following logic
        if (position > 180) {  // Line is far to the right, pivot left
            Motor_Left(3000, 1000);  // Pivot left gently
            UARTSend("Pivoting Left", REPLACE);
        }
        else if (position < -180) {  // Line is far to the left, pivot right
            Motor_Right(1000, 3000);  // Pivot right gently
            UARTSend("Pivoting Right", REPLACE);
        }
        else {  // Aligned with the line, move forward
            Motor_Forward(3000, 3000);
            UARTSend("Moving Forward", REPLACE);
        }

        Clock_Delay1ms(100);  // Small delay to avoid sensor overload
    }

    Motor_Stop();
    UARTSend("[H-TASK] Maze Navigation Complete. Robot Stopped.", SEND);
}

////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

//1. Binary to Decimal Conversion Using Bump Switches

void HTask_BinaryToDecimal_Converter(void) {
    uint8_t bumpData;    // Data from bump switches (assume 6-bit input)
    uint32_t decimalValue;  // Decimal representation of bumpData
    char buffer[30];

    UARTSend("Press bump switches to input binary value", SEND);

    while (1) {
        bumpData = Bump_Read() & 0x3F;  // Read 6-bit binary data from bump switches
        decimalValue = bumpData;  // Convert binary to decimal (direct assignment)

        // Display the decimal and hexadecimal value over UART
        snprintf(buffer, sizeof(buffer), "Binary: %s, Decimal: %d, Hex: 0x%02X", toByte(bumpData), decimalValue, decimalValue);
        UARTSend(buffer, REPLACE);

        Clock_Delay1ms(500);  // Slow down the updates to make them readable
    }
}

//2. Decimal to Binary Conversion

const char *decimalToBinary(uint32_t decimal) {
    static char binary[33];
    binary[32] = '\0';  // Null-terminate the string

    for (int i = 31; i >= 0; i--) {
        binary[i] = (decimal & 1) ? '1' : '0';
        decimal >>= 1;  // Shift right to get the next bit
    }

    return binary;
}

// Usage example
void printDecimalToBinary(uint32_t decimal) {
    char buffer[50];
    snprintf(buffer, sizeof(buffer), "Decimal: %u, Binary: %s", decimal, decimalToBinary(decimal));
    UARTSend(buffer, SEND);
}

//3. Binary to Hexadecimal Conversion

void binaryToHex(uint8_t binary) {
    char buffer[30];
    snprintf(buffer, sizeof(buffer), "Binary: %s, Hex: 0x%02X", toByte(binary), binary);
    UARTSend(buffer, SEND);
}

//4. Hexadecimal to Decimal Conversion

uint32_t hexToDecimal(const char *hex) {
    uint32_t decimalValue = 0;
    sscanf(hex, "%x", &decimalValue);  // Convert hex string to decimal
    return decimalValue;
}

// Example usage
void printHexToDecimal(const char *hex) {
    uint32_t decimal = hexToDecimal(hex);
    char buffer[30];
    snprintf(buffer, sizeof(buffer), "Hex: %s, Decimal: %u", hex, decimal);
    UARTSend(buffer, SEND);
}

// 5. Decimal to Hexadecimal Conversion

void decimalToHex(uint32_t decimal) {
    char buffer[30];
    snprintf(buffer, sizeof(buffer), "Decimal: %u, Hex: 0x%X", decimal, decimal);
    UARTSend(buffer, SEND);
}

// 6. Decimal to Floating Point Representation

void decimalToFloat(uint32_t decimal) {
    float floatValue = decimal * 0.1f;  // Scale down by 0.1 to create a floating-point value
    char buffer[30];
    snprintf(buffer, sizeof(buffer), "Decimal: %u, Float: %.2f", decimal, floatValue);
    UARTSend(buffer, SEND);
}

//7. Floating Point to Decimal Conversion

void floatToDecimal(float value) {
    uint32_t decimal = (uint32_t)(value * 10);  // Scale up for fixed-point representation
    char buffer[30];
    snprintf(buffer, sizeof(buffer), "Float: %.2f, Decimal: %u", value, decimal);
    UARTSend(buffer, SEND);
}

//8. Binary to ASCII Representation

void binaryToASCII(uint8_t binary) {
    const char *asciiRepresentation = toByte(binary);
    char buffer[30];
    snprintf(buffer, sizeof(buffer), "Binary: %s (ASCII)", asciiRepresentation);
    UARTSend(buffer, SEND);
}

//9. Example Combined Task Function for Assessment

void HTask_Conversions(void) {
    uint32_t decimalValue = 42;  // Sample decimal value
    float floatValue = 42.0f;    // Sample float value
    uint8_t binaryData = 0b101010; // Sample binary data
    
    UARTSend("Conversion Task Starting", SEND);
    char buffer[100];

    // Decimal to Binary
    snprintf(buffer, sizeof(buffer), "Decimal to Binary: %s", decimalToBinary(decimalValue));
    UARTSend(buffer, SEND);

    // Binary to Decimal
    binaryToHex(binaryData); // Displays binary and its hex representation

    // Decimal to Float
    decimalToFloat(decimalValue);

    // Hexadecimal to Decimal
    const char *hexString = "2A";
    snprintf(buffer, sizeof(buffer), "Hexadecimal %s to Decimal: %u", hexString, hexToDecimal(hexString));
    UARTSend(buffer, SEND);

    // Floating point to scaled integer representation
    floatToDecimal(floatValue);
}