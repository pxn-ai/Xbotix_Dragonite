// Robot Car program for Arduino - ( 4WD with IBT-2 )
#include <Arduino.h>

// Motor Driver Pins - Left Side
const int left_front_RPWM_Output = 4; // Arduino PWM output pin 4; connect to IBT-2 pin 1 for left front (RPWM)
const int left_front_LPWM_Output = 5; // Arduino PWM output pin 5; connect to IBT-2 pin 2 for left front (LPWM)
const int left_rear_RPWM_Output = 6;  // Arduino PWM output pin 6; connect to IBT-2 pin 1 for left rear (RPWM)
const int left_rear_LPWM_Output = 7;  // Arduino PWM output pin 7; connect to IBT-2 pin 2 for left rear (LPWM)

// Motor Driver Pins - Right Side
const int right_front_RPWM_Output = 2; // Arduino PWM output pin 2; connect to IBT-2 pin 1 for right front (RPWM)
const int right_front_LPWM_Output = 3; // Arduino PWM output pin 3; connect to IBT-2 pin 2 for right front (LPWM)
const int right_rear_RPWM_Output = 8;  // Arduino PWM output pin 8; connect to IBT-2 pin 1 for right rear (RPWM)
const int right_rear_LPWM_Output = 9;  // Arduino PWM output pin 9; connect to IBT-2 pin 2 for right rear (LPWM)

// Base speed for motors (0-255)
const int baseSpeed = 150; // Adjust this for overall robot speed

// IR Sensor Pins
#define IR_LEFT A0 // using 'analog pins' for IR sensors as 'digital pins'
#define IR_CENTER A1
#define IR_RIGHT A2

// PID Constants - Tune these values for your robot
float Kp = 30.0; // Proportional constant
float Ki = 0.0;  // Integral constant
float Kd = 20.0; // Derivative constant

// PID Variables
int error = 0;
int previousError = 0;
int P = 0;
int I = 0;
int D = 0;
int PIDvalue = 0;

// Motor speeds
int leftSpeed = 0;
int rightSpeed = 0;

// Logic customizations
bool End_of_line_Turn = false;   // Set to 'true' if turning back on white surface ( End of line is white ) - 180 degree turn
bool Turn_Right_on_White = true; // Set to 'true' if turning right for 180 degree turn

bool Turn_on_Junction = false;  // Set to 'true' if turning on junctions
bool Turn_Left_on_Black = true; // Set to 'true' if turning left on Junction - 90 degree turn

// Flags
bool Turning = false; // Flag to indicate if the robot is currently turning
bool Running = false; // Flag to indicate if the robot is running

/*
 IR Logic :
    1 = on black line       ( LED OFF )
    0 = on white surface    ( LED ON )
*/

void setup()
{
    // Right side motors
    pinMode(right_front_RPWM_Output, OUTPUT);
    pinMode(right_front_LPWM_Output, OUTPUT);
    pinMode(right_rear_RPWM_Output, OUTPUT);
    pinMode(right_rear_LPWM_Output, OUTPUT);

    // Left side motors
    pinMode(left_front_LPWM_Output, OUTPUT);
    pinMode(left_front_RPWM_Output, OUTPUT);
    pinMode(left_rear_LPWM_Output, OUTPUT);
    pinMode(left_rear_RPWM_Output, OUTPUT);

    // IR Sensors
    pinMode(IR_LEFT, INPUT);
    pinMode(IR_CENTER, INPUT);
    pinMode(IR_RIGHT, INPUT);

    Serial.begin(9600);
}

// Motor control function with independent speed control for left and right sides
void motorDrive(int leftMotorSpeed, int rightMotorSpeed)
{
    // Constrain speeds to valid PWM range
    leftMotorSpeed = constrain(leftMotorSpeed, -255, 255);
    rightMotorSpeed = constrain(rightMotorSpeed, -255, 255);

    // Left side motors
    if (leftMotorSpeed > 0)
    {
        // Forward
        analogWrite(left_front_LPWM_Output, leftMotorSpeed);
        analogWrite(left_rear_LPWM_Output, leftMotorSpeed);
        analogWrite(left_front_RPWM_Output, 0);
        analogWrite(left_rear_RPWM_Output, 0);
    }
    else if (leftMotorSpeed < 0)
    {
        // Backward
        analogWrite(left_front_RPWM_Output, abs(leftMotorSpeed));
        analogWrite(left_rear_RPWM_Output, abs(leftMotorSpeed));
        analogWrite(left_front_LPWM_Output, 0);
        analogWrite(left_rear_LPWM_Output, 0);
    }
    else
    {
        // Stop
        analogWrite(left_front_LPWM_Output, 0);
        analogWrite(left_rear_LPWM_Output, 0);
        analogWrite(left_front_RPWM_Output, 0);
        analogWrite(left_rear_RPWM_Output, 0);
    }

    // Right side motors
    if (rightMotorSpeed > 0)
    {
        // Forward
        analogWrite(right_front_LPWM_Output, rightMotorSpeed);
        analogWrite(right_rear_LPWM_Output, rightMotorSpeed);
        analogWrite(right_front_RPWM_Output, 0);
        analogWrite(right_rear_RPWM_Output, 0);
    }
    else if (rightMotorSpeed < 0)
    {
        // Backward
        analogWrite(right_front_RPWM_Output, abs(rightMotorSpeed));
        analogWrite(right_rear_RPWM_Output, abs(rightMotorSpeed));
        analogWrite(right_front_LPWM_Output, 0);
        analogWrite(right_rear_LPWM_Output, 0);
    }
    else
    {
        // Stop
        analogWrite(right_front_LPWM_Output, 0);
        analogWrite(right_rear_LPWM_Output, 0);
        analogWrite(right_front_RPWM_Output, 0);
        analogWrite(right_rear_RPWM_Output, 0);
    }
}

// Sharp turn right (for junctions/end of line)
void sharpTurnRight()
{
    Serial.println("Sharp Turn Right");
    motorDrive(baseSpeed, -baseSpeed);
}

// Sharp turn left (for junctions/end of line)
void sharpTurnLeft()
{
    Serial.println("Sharp Turn Left");
    motorDrive(-baseSpeed, baseSpeed);
}

void Put_Break()
{
    Serial.println("Stopping, Put Break");

    // All motors brake
    analogWrite(left_front_RPWM_Output, 255);
    analogWrite(left_rear_RPWM_Output, 255);
    analogWrite(left_front_LPWM_Output, 255);
    analogWrite(left_rear_LPWM_Output, 255);

    analogWrite(right_front_RPWM_Output, 255);
    analogWrite(right_rear_RPWM_Output, 255);
    analogWrite(right_front_LPWM_Output, 255);
    analogWrite(right_rear_LPWM_Output, 255);
}

void Coast()
{
    Serial.println("Coasting");

    // All motors coast
    analogWrite(left_front_RPWM_Output, 0);
    analogWrite(left_rear_RPWM_Output, 0);
    analogWrite(left_front_LPWM_Output, 0);
    analogWrite(left_rear_LPWM_Output, 0);

    analogWrite(right_front_RPWM_Output, 0);
    analogWrite(right_rear_RPWM_Output, 0);
    analogWrite(right_front_LPWM_Output, 0);
    analogWrite(right_rear_LPWM_Output, 0);
}

// Calculate line position error based on 3 IR sensors
// Returns error value: negative = line is left, positive = line is right, 0 = centered
int calculateError(int leftSensor, int centerSensor, int rightSensor)
{
    // Sensor weights: Left = -1000, Center = 0, Right = +1000
    // This creates a position value similar to the QTR sensor approach

    if (leftSensor == 1 && centerSensor == 0 && rightSensor == 0)
    {
        // Only left sensor on line - line is to the left
        return -1000;
    }
    else if (leftSensor == 0 && centerSensor == 0 && rightSensor == 1)
    {
        // Only right sensor on line - line is to the right
        return 1000;
    }
    else if (leftSensor == 0 && centerSensor == 1 && rightSensor == 0)
    {
        // Center sensor on line - perfectly aligned
        return 0;
    }
    else if (leftSensor == 1 && centerSensor == 1 && rightSensor == 0)
    {
        // Left and center on line - line is slightly to the left
        return -500;
    }
    else if (leftSensor == 0 && centerSensor == 1 && rightSensor == 1)
    {
        // Right and center on line - line is slightly to the right
        return 500;
    }
    else if (leftSensor == 1 && centerSensor == 1 && rightSensor == 1)
    {
        // All sensors on line (junction) - return 0, will be handled separately
        return 0;
    }
    else if (leftSensor == 0 && centerSensor == 0 && rightSensor == 0)
    {
        // All sensors off line - use previous error to continue in same direction
        return previousError;
    }
    else
    {
        // Undefined state - maintain previous error
        return previousError;
    }
}

// PID Line Following Algorithm
void PID_LineFollow()
{
    // Calculate PID components
    P = error;
    I = I + error;
    D = error - previousError;

    // Prevent integral windup
    I = constrain(I, -1000, 1000);

    // Calculate PID value
    PIDvalue = (Kp * P) + (Ki * I) + (Kd * D);

    // Update previous error
    previousError = error;

    // Calculate motor speeds
    leftSpeed = baseSpeed - PIDvalue;
    rightSpeed = baseSpeed + PIDvalue;

    // Constrain speeds to valid range
    leftSpeed = constrain(leftSpeed, -255, 255);
    rightSpeed = constrain(rightSpeed, -255, 255);

    // Drive motors
    motorDrive(leftSpeed, rightSpeed);

    // Debug output
    Serial.print("Error: ");
    Serial.print(error);
    Serial.print(" | PID: ");
    Serial.print(PIDvalue);
    Serial.print(" | L: ");
    Serial.print(leftSpeed);
    Serial.print(" | R: ");
    Serial.println(rightSpeed);
}

/*
// Main loop for PID-based line following
*/
void loop()
{
    // Read IR sensors
    int leftSensor = digitalRead(IR_LEFT);
    int centerSensor = digitalRead(IR_CENTER);
    int rightSensor = digitalRead(IR_RIGHT);

    Serial.print("Sensors - L: ");
    Serial.print(leftSensor);
    Serial.print(" C: ");
    Serial.print(centerSensor);
    Serial.print(" R: ");
    Serial.print(rightSensor);
    Serial.print(" | ");

    // Check for special cases first
    if (leftSensor == 0 && centerSensor == 0 && rightSensor == 0)
    {
        // All sensors on white surface (lost the line)
        Serial.println("All sensors on white - Lost line");

        if (End_of_line_Turn)
        {
            if (!Turning)
            {
                Put_Break();
                delay(500);
                Turning = true;
            }

            if (Turn_Right_on_White)
            {
                sharpTurnRight();
            }
            else
            {
                sharpTurnLeft();
            }
        }
        else
        {
            // Continue in the direction based on previous error
            if (previousError > 0)
            {
                sharpTurnRight(); // Line was to the right
            }
            else
            {
                sharpTurnLeft(); // Line was to the left
            }
        }
    }
    else if (leftSensor == 1 && centerSensor == 1 && rightSensor == 1)
    {
        // All sensors on black line (junction detected)
        Serial.println("Junction detected");

        if (Turn_on_Junction)
        {
            if (!Turning)
            {
                Put_Break();
                delay(500);
                Turning = true;
            }

            if (Turn_Left_on_Black)
            {
                sharpTurnLeft();
            }
            else
            {
                sharpTurnRight();
            }
        }
        else
        {
            // Continue forward through junction using PID
            error = calculateError(leftSensor, centerSensor, rightSensor);
            PID_LineFollow();
            Turning = false;
            Running = true;
        }
    }
    else
    {
        // Normal line following with PID
        error = calculateError(leftSensor, centerSensor, rightSensor);
        PID_LineFollow();
        Turning = false;
        Running = true;
    }
}

/*
    // Test loop to test PID tuning
    // Uncomment to test PID parameters and motor responses

void loop()
{
    // Read sensors
    int leftSensor = digitalRead(IR_LEFT);
    int centerSensor = digitalRead(IR_CENTER);
    int rightSensor = digitalRead(IR_RIGHT);

    Serial.print("L: ");
    Serial.print(leftSensor);
    Serial.print(" C: ");
    Serial.print(centerSensor);
    Serial.print(" R: ");
    Serial.println(rightSensor);

    // Simple forward test
    motorDrive(baseSpeed, baseSpeed);
    delay(100);
}
*/
