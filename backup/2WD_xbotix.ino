// Robot Car program for ESP32 - ( 2WD with IBT-2 )
// PID Line Follower with 5 IR Sensors

#include <Arduino.h>

// ESP32 PWM Configuration
const int PWM_FREQ = 5000;    // PWM frequency in Hz
const int PWM_RESOLUTION = 8; // 8-bit resolution (0-255)

// PWM Channels for ESP32 (each pin needs its own channel)
const int LEFT_RPWM_CHANNEL = 0;
const int LEFT_LPWM_CHANNEL = 1;
const int RIGHT_RPWM_CHANNEL = 2;
const int RIGHT_LPWM_CHANNEL = 3;

// Motor Driver Pins - Update these for your ESP32 board
const int left_RPWM_Output = 23;  // ESP32 GPIO pin; connect to IBT-2 pin 1 for left (RPWM)
const int left_LPWM_Output = 22;  // ESP32 GPIO pin; connect to IBT-2 pin 2 for left (LPWM)
const int right_RPWM_Output = 12; // ESP32 GPIO pin; connect to IBT-2 pin 1 for right (RPWM)
const int right_LPWM_Output = 13; // ESP32 GPIO pin; connect to IBT-2 pin 2 for right (LPWM)

// Base speed and constraints
const int baseSpeed = 80;  // Base speed for line following (0-255)
const int maxSpeed = 200;  // Maximum motor speed
const int minSpeed = -200; // Minimum motor speed (reverse)

// IR Sensor Pins - 5 Sensors using ESP32 ADC1 pins
#define IR_LEFT_2 18   // GPIO36 (VP) - Leftmost sensor
#define IR_LEFT_1 21   // GPIO39 (VN) - Left sensor
#define IR_MIDDLE_0 19 // GPIO34 - Center sensor
#define IR_RIGHT_1 5  // GPIO35 - Right sensor
#define IR_RIGHT_2 2  // GPIO32 - Rightmost sensor

// Sensor weights for position calculation
// Weights: -2, -1, 0, +1, +2 (left to right)
const int sensorWeights[5] = {-2, -1, 0, 1, 2};
const int sensorPins[5] = {IR_LEFT_2, IR_LEFT_1, IR_MIDDLE_0, IR_RIGHT_1, IR_RIGHT_2};

// PID Constants - Tune these for your robot!
float Kp = 25.0; // Proportional constant
float Ki = 0.0;  // Integral constant
float Kd = 15.0; // Derivative constant

// PID Variables
float P = 0;
float I = 0;
float D = 0;
int previousError = 0;
int error = 0;
float PIDvalue = 0;
int leftMotorSpeed = 0;
int rightMotorSpeed = 0;

// Debug settings
bool VERBOSE_MODE = true; // Set to false to reduce serial output
unsigned long lastPrintTime = 0;
const int printInterval = 100; // Print every 100ms

// Flags
bool Running = false;
bool lineLost = false;
int lastDirection = 0; // -1 = left, 0 = center, 1 = right

/*
 IR Logic :
    1 = on black line       ( LED OFF )
    0 = on white surface    ( LED ON )

 Sensor arrangement (top view):
    Left_2  Left_1  Middle_0  Right_1  Right_2
      |       |        |         |        |
    [L2]    [L1]     [M0]      [R1]     [R2]

 Error calculation:
    Weighted average gives position from -2 to +2
    Error = 0 means centered on line
    Error < 0 means line is to the left
    Error > 0 means line is to the right
*/

// ESP32 PWM write helper function
void pwmWrite(int channel, int value)
{
    ledcWrite(channel, value);
}

void setup()
{
    // Configure ESP32 PWM channels
    ledcSetup(LEFT_RPWM_CHANNEL, PWM_FREQ, PWM_RESOLUTION);
    ledcSetup(LEFT_LPWM_CHANNEL, PWM_FREQ, PWM_RESOLUTION);
    ledcSetup(RIGHT_RPWM_CHANNEL, PWM_FREQ, PWM_RESOLUTION);
    ledcSetup(RIGHT_LPWM_CHANNEL, PWM_FREQ, PWM_RESOLUTION);

    // Attach PWM channels to GPIO pins
    ledcAttachPin(left_RPWM_Output, LEFT_RPWM_CHANNEL);
    ledcAttachPin(left_LPWM_Output, LEFT_LPWM_CHANNEL);
    ledcAttachPin(right_RPWM_Output, RIGHT_RPWM_CHANNEL);
    ledcAttachPin(right_LPWM_Output, RIGHT_LPWM_CHANNEL);

    // Configure IR sensor pins as input
    for (int i = 0; i < 5; i++)
    {
        pinMode(sensorPins[i], INPUT);
    }

    Serial.begin(115200);
    Serial.println("==========================================");
    Serial.println("  2WD PID Line Follower - ESP32 + IBT-2");
    Serial.println("  5 IR Sensors Configuration");
    Serial.println("==========================================");
    Serial.println("\nPID Configuration:");
    Serial.println("  Kp: " + String(Kp));
    Serial.println("  Ki: " + String(Ki));
    Serial.println("  Kd: " + String(Kd));
    Serial.println("  Base Speed: " + String(baseSpeed));
    Serial.println("\nGPIO Pins configured:");
    Serial.println("  Motors:");
    Serial.println("    Left RPWM:  GPIO " + String(left_RPWM_Output));
    Serial.println("    Left LPWM:  GPIO " + String(left_LPWM_Output));
    Serial.println("    Right RPWM: GPIO " + String(right_RPWM_Output));
    Serial.println("    Right LPWM: GPIO " + String(right_LPWM_Output));
    Serial.println("  IR Sensors:");
    Serial.println("    Left_2:   GPIO " + String(IR_LEFT_2));
    Serial.println("    Left_1:   GPIO " + String(IR_LEFT_1));
    Serial.println("    Middle_0: GPIO " + String(IR_MIDDLE_0));
    Serial.println("    Right_1:  GPIO " + String(IR_RIGHT_1));
    Serial.println("    Right_2:  GPIO " + String(IR_RIGHT_2));
    Serial.println("\nSensor Layout: [L2]-[L1]-[M0]-[R1]-[R2]");
    Serial.println("==========================================");
    Serial.println("\nStarting line following...\n");
    delay(1000);
}

// Read all sensors and return array of values
void readSensors(int *sensorValues)
{
    for (int i = 0; i < 5; i++)
    {
        sensorValues[i] = digitalRead(sensorPins[i]);
    }
}

// Calculate error based on sensor readings
// Returns weighted position: negative = left, positive = right, 0 = centered
int calculateError(int *sensorValues)
{
    int weightedSum = 0;
    int activeCount = 0;

    for (int i = 0; i < 5; i++)
    {
        if (sensorValues[i] == 1) // Sensor on black line
        {
            weightedSum += sensorWeights[i];
            activeCount++;
        }
    }

    // Check for line lost condition
    if (activeCount == 0)
    {
        lineLost = true;
        // Return large error based on last known direction to help recover
        return lastDirection * 3; // Amplified error to turn back
    }

    lineLost = false;

    // Calculate average position
    float position = (float)weightedSum / activeCount;

    // Update last known direction
    if (position < -0.5)
        lastDirection = -1;
    else if (position > 0.5)
        lastDirection = 1;
    else
        lastDirection = 0;

    // Scale position to error value (multiply by 100 for better PID resolution)
    return (int)(position * 100);
}

// PID calculation
void calculatePID(int error)
{
    P = error;
    I = I + error;
    D = error - previousError;

    // Anti-windup: limit integral
    if (I > 1000)
        I = 1000;
    if (I < -1000)
        I = -1000;

    PIDvalue = (Kp * P) + (Ki * I) + (Kd * D);
    previousError = error;
}

// Motor drive function
void motor_drive(int left, int right)
{
    // Constrain speeds
    left = constrain(left, minSpeed, maxSpeed);
    right = constrain(right, minSpeed, maxSpeed);

    // Left motor control
    if (left > 0)
    {
        pwmWrite(LEFT_LPWM_CHANNEL, left);
        pwmWrite(LEFT_RPWM_CHANNEL, 0);
    }
    else if (left < 0)
    {
        pwmWrite(LEFT_RPWM_CHANNEL, -left);
        pwmWrite(LEFT_LPWM_CHANNEL, 0);
    }
    else
    {
        pwmWrite(LEFT_LPWM_CHANNEL, 0);
        pwmWrite(LEFT_RPWM_CHANNEL, 0);
    }

    // Right motor control
    if (right > 0)
    {
        pwmWrite(RIGHT_LPWM_CHANNEL, right);
        pwmWrite(RIGHT_RPWM_CHANNEL, 0);
    }
    else if (right < 0)
    {
        pwmWrite(RIGHT_RPWM_CHANNEL, -right);
        pwmWrite(RIGHT_LPWM_CHANNEL, 0);
    }
    else
    {
        pwmWrite(RIGHT_LPWM_CHANNEL, 0);
        pwmWrite(RIGHT_RPWM_CHANNEL, 0);
    }
}

void moveForward()
{
    motor_drive(baseSpeed, baseSpeed);
}

void moveBackward()
{
    motor_drive(-baseSpeed, -baseSpeed);
}

void turnRight()
{
    motor_drive(baseSpeed, -baseSpeed);
}

void turnLeft()
{
    motor_drive(-baseSpeed, baseSpeed);
}

void stopMotors()
{
    motor_drive(0, 0);
}

void Coast()
{
    pwmWrite(RIGHT_RPWM_CHANNEL, 0);
    pwmWrite(LEFT_RPWM_CHANNEL, 0);
    pwmWrite(RIGHT_LPWM_CHANNEL, 0);
    pwmWrite(LEFT_LPWM_CHANNEL, 0);
}

// Main PID line following loop
void loop()
{
    // Read all sensors
    int sensorValues[5];
    readSensors(sensorValues);

    // Calculate error
    error = calculateError(sensorValues);

    // Calculate PID
    calculatePID(error);

    // Calculate motor speeds
    leftMotorSpeed = baseSpeed + PIDvalue;
    rightMotorSpeed = baseSpeed - PIDvalue;

    // Constrain motor speeds
    leftMotorSpeed = constrain(leftMotorSpeed, minSpeed, maxSpeed);
    rightMotorSpeed = constrain(rightMotorSpeed, minSpeed, maxSpeed);

    // Drive motors
    motor_drive(leftMotorSpeed, rightMotorSpeed);

    Running = true;

    // Debug output (throttled to avoid flooding serial)
    if (VERBOSE_MODE && (millis() - lastPrintTime >= printInterval))
    {
        lastPrintTime = millis();

        Serial.println("\n--- Sensor Reading ---");
        Serial.print("Sensors [L2 L1 M0 R1 R2]: [");
        for (int i = 0; i < 5; i++)
        {
            Serial.print(sensorValues[i]);
            if (i < 4)
                Serial.print(" ");
        }
        Serial.println("]");

        Serial.print("Binary: ");
        for (int i = 0; i < 5; i++)
        {
            Serial.print(sensorValues[i]);
        }
        Serial.println();

        if (lineLost)
        {
            Serial.println(">>> LINE LOST! Searching " + String(lastDirection < 0 ? "LEFT" : "RIGHT"));
        }

        Serial.println("--- PID Values ---");
        Serial.print("Error: " + String(error));
        Serial.print(" | P: " + String(P));
        Serial.print(" | I: " + String(I));
        Serial.print(" | D: " + String(D));
        Serial.println(" | PID: " + String(PIDvalue));

        Serial.println("--- Motor Output ---");
        Serial.print("Left Motor: " + String(leftMotorSpeed));
        Serial.print(" | Right Motor: " + String(rightMotorSpeed));
        Serial.println();

        // Visual representation of error
        Serial.print("Position: ");
        int pos = map(error, -300, 300, 0, 20);
        pos = constrain(pos, 0, 20);
        for (int i = 0; i < 21; i++)
        {
            if (i == 10)
                Serial.print("|");
            else if (i == pos)
                Serial.print("*");
            else
                Serial.print("-");
        }
        Serial.println();

        Serial.println("----------------------");
        delay(1000); // Throttle output to avoid flooding
    }
}

// Test loop to simulate robot movements
// Uncomment to test individual movements, motor functionality and wirings

/*
void loop()
{
    // simulation
    moveForward();
    delay(1000);
    turnRight();
    delay(500);
    moveBackward();
    delay(1000);
    turnLeft();
    delay(500);
    stopMotors();
    delay(1000);
    Coast();
    delay(1000);
}
*/