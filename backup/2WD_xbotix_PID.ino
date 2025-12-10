// Robot Car program for Arduino - ( 2WD with IBT-2 ) - PID Line Follower
#include <Arduino.h>
#include <QTRSensors.h>

// Motor Driver Pins
const int left_RPWM_Output = 4;  // Arduino PWM output pin 4; connect to IBT-2 pin 1 for left (RPWM)
const int left_LPWM_Output = 5;  // Arduino PWM output pin 5; connect to IBT-2 pin 2 for left (LPWM)
const int right_RPWM_Output = 2; // Arduino PWM output pin 2; connect to IBT-2 pin 1 for right (RPWM)
const int right_LPWM_Output = 3; // Arduino PWM output pin 3; connect to IBT-2 pin 2 for right (LPWM)

// QTR Sensor Setup
QTRSensors qtr;
const uint8_t SensorCount = 5;
uint16_t sensorValues[SensorCount];
int threshold[SensorCount];

// PID Constants
float Kp = 0.1; // Proportional constant - adjust these values for your robot
float Ki = 0.0; // Integral constant
float Kd = 0.5; // Derivative constant

// PID Variables
uint16_t position;
int P, D, I, previousError, PIDvalue, error;
int lsp, rsp;
int baseSpeed = 15; // Base speed for line following (0-255)

// Debug settings
bool VERBOSE_MODE = true; // Set to false to reduce serial output

// Control flag
bool running = true; // Set to false to stop the robot

/*
 IR Logic for QTR sensors:
    High value = on white surface
    Low value = on black line
*/

void setup()
{
    // Configure motor pins
    pinMode(right_RPWM_Output, OUTPUT);
    pinMode(right_LPWM_Output, OUTPUT);
    pinMode(left_LPWM_Output, OUTPUT);
    pinMode(left_RPWM_Output, OUTPUT);

    Serial.begin(9600);

    Serial.println("===========================================");
    Serial.println("  2WD Robot PID Line Follower - IBT-2");
    Serial.println("===========================================");
    Serial.println("Initializing QTR Sensors...");

    // Configure QTR sensors - adjust pins according to your setup
    qtr.setTypeAnalog();
    qtr.setSensorPins((const uint8_t[]){A0, A1, A2, A3, A4}, SensorCount);

    delay(500);
    pinMode(LED_BUILTIN, OUTPUT);
    digitalWrite(LED_BUILTIN, HIGH); // LED on during calibration

    Serial.println("\n*** CALIBRATION MODE ***");
    Serial.println("Calibrating sensors...");
    Serial.println("Move the robot over the line during calibration");
    Serial.println("Calibration will take ~10 seconds...");

    // Calibrate sensors for about 10 seconds
    for (uint16_t i = 0; i < 400; i++)
    {
        qtr.calibrate();
        if (i % 40 == 0)
        {
            Serial.print(".");
        }
    }

    digitalWrite(LED_BUILTIN, LOW); // LED off after calibration

    // Print calibration values
    Serial.println("\n\n*** CALIBRATION COMPLETE! ***");
    Serial.println("\nCalibration Results:");
    Serial.println("Sensor | Min  | Max  | Threshold");
    Serial.println("-------|------|------|----------");
    for (uint8_t i = 0; i < SensorCount; i++)
    {
        threshold[i] = (qtr.calibrationOn.minimum[i] + qtr.calibrationOn.maximum[i]) / 2;
        Serial.print("  ");
        Serial.print(i);
        Serial.print("    | ");
        Serial.print(qtr.calibrationOn.minimum[i]);
        Serial.print(" | ");
        Serial.print(qtr.calibrationOn.maximum[i]);
        Serial.print(" | ");
        Serial.println(threshold[i]);
    }

    Serial.println("\n*** PID CONFIGURATION ***");
    Serial.print("Kp: ");
    Serial.println(Kp);
    Serial.print("Ki: ");
    Serial.println(Ki);
    Serial.print("Kd: ");
    Serial.println(Kd);
    Serial.print("Base Speed: ");
    Serial.println(baseSpeed);

    Serial.println("\nStarting line following in 2 seconds...");
    Serial.println("===========================================\n");
    delay(2000);
}

void loop()
{
    if (running)
    {
        robot_control();
    }
    else
    {
        motor_drive(0, 0); // Stop motors
    }
}

void robot_control()
{
    // Read calibrated sensor values and obtain line position
    // Position ranges from 0 to 4000 for 5 sensors (0-1000-2000-3000-4000)
    // Center position is 2000
    position = qtr.readLineBlack(sensorValues);

    // Calculate error (how far from center)
    error = 2000 - position;

    // Print sensor values in verbose mode
    if (VERBOSE_MODE && millis() % 200 < 10)
    {
        Serial.print("Sensors: [");
        for (uint8_t i = 0; i < SensorCount; i++)
        {
            Serial.print(sensorValues[i]);
            if (i < SensorCount - 1)
                Serial.print(", ");
        }
        Serial.println("]");
    }

    // Handle case when robot completely loses the line
    // All sensors reading high values means we're off the line
    if (sensorValues[0] >= 800 && sensorValues[1] >= 800 &&
        sensorValues[2] >= 800 && sensorValues[3] >= 800 &&
        sensorValues[4] >= 800)
    {
        Serial.println(">>> LINE LOST! Searching...");

        // Turn based on which direction the line was last seen
        if (previousError > 0)
        {
            // Line was on the right, turn right
            Serial.println("    Recovery: Turning RIGHT (line was right)");
            motor_drive(-baseSpeed, baseSpeed);
        }
        else
        {
            // Line was on the left, turn left
            Serial.println("    Recovery: Turning LEFT (line was left)");
            motor_drive(baseSpeed, -baseSpeed);
        }

        // Re-read sensors
        position = qtr.readLineBlack(sensorValues);
    }
    else
    {
        // Normal line following with PID
        PID_Linefollow(error);
    }

    // Debug output (comment out for better performance)
    if (millis() % 100 < 10) // Print every ~100ms
    {
        Serial.print("Pos: ");
        Serial.print(position);
        Serial.print(" | Error: ");
        Serial.print(error);
        Serial.print(" | L_Speed: ");
        Serial.print(lsp);
        Serial.print(" | R_Speed: ");
        Serial.print(rsp);

        if (VERBOSE_MODE)
        {
            Serial.print(" | P: ");
            Serial.print(P);
            Serial.print(" | I: ");
            Serial.print(I);
            Serial.print(" | D: ");
            Serial.print(D);
        }

        Serial.println();
    }
}

void PID_Linefollow(int error)
{
    // Calculate PID components
    P = error;
    I = I + error;
    D = error - previousError;

    // Calculate PID value
    float Pvalue = Kp * P;
    float Ivalue = Ki * I;
    float Dvalue = Kd * D;

    float PIDvalue = Pvalue + Ivalue + Dvalue;
    previousError = error;

    // Calculate motor speeds
    lsp = baseSpeed - PIDvalue;
    rsp = baseSpeed + PIDvalue;

    // Constrain motor speeds to valid range
    lsp = constrain(lsp, -255, 255);
    rsp = constrain(rsp, -255, 255);

    // Print PID calculation details in verbose mode
    if (VERBOSE_MODE && millis() % 500 < 10)
    {
        Serial.println("--- PID Calculation ---");
        Serial.print("  P_val: ");
        Serial.print(Pvalue);
        Serial.print(" | I_val: ");
        Serial.print(Ivalue);
        Serial.print(" | D_val: ");
        Serial.println(Dvalue);
        Serial.print("  PID_total: ");
        Serial.print(PIDvalue);
        Serial.print(" | Base: ");
        Serial.println(baseSpeed);
    }

    // Drive motors
    motor_drive(lsp, rsp);
}

void motor_drive(int left, int right)
{
    // Print motor commands in verbose mode
    static unsigned long lastMotorPrint = 0;
    if (VERBOSE_MODE && (millis() - lastMotorPrint > 1000))
    {
        Serial.print(">>> MOTORS: L=");
        Serial.print(left);
        Serial.print(" (");
        Serial.print(left > 0 ? "FWD" : (left < 0 ? "REV" : "STOP"));
        Serial.print("), R=");
        Serial.print(right);
        Serial.print(" (");
        Serial.print(right > 0 ? "FWD" : (right < 0 ? "REV" : "STOP"));
        Serial.println(")");
        lastMotorPrint = millis();
    }

    // Left motor control
    if (left > 0)
    {
        // Forward
        analogWrite(left_LPWM_Output, left);
        analogWrite(left_RPWM_Output, 0);
    }
    else if (left < 0)
    {
        // Backward
        analogWrite(left_RPWM_Output, -left);
        analogWrite(left_LPWM_Output, 0);
    }
    else
    {
        // Stop
        analogWrite(left_LPWM_Output, 0);
        analogWrite(left_RPWM_Output, 0);
    }

    // Right motor control
    if (right > 0)
    {
        // Forward
        analogWrite(right_LPWM_Output, right);
        analogWrite(right_RPWM_Output, 0);
    }
    else if (right < 0)
    {
        // Backward
        analogWrite(right_RPWM_Output, -right);
        analogWrite(right_LPWM_Output, 0);
    }
    else
    {
        // Stop
        analogWrite(right_LPWM_Output, 0);
        analogWrite(right_RPWM_Output, 0);
    }
}

void moveForward()
{
    Serial.println(">>> Command: Move Forward");
    motor_drive(baseSpeed, baseSpeed);
}

void moveBackward()
{
    Serial.println(">>> Command: Move Backward");
    motor_drive(-baseSpeed, -baseSpeed);
}

void turnRight()
{
    Serial.println(">>> Command: Turn Right");
    motor_drive(-baseSpeed, baseSpeed);
}

void turnLeft()
{
    Serial.println(">>> Command: Turn Left");
    motor_drive(baseSpeed, -baseSpeed);
}

void stopMotors()
{
    Serial.println(">>> Command: Stop Motors");
    motor_drive(0, 0);
}
