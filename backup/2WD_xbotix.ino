// Robot Car program for ESP32 - ( 2WD with IBT-2 )
// without PID - Basic Line Follower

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
const int left_RPWM_Output = 12;  // ESP32 GPIO pin; connect to IBT-2 pin 1 for left (RPWM)
const int left_LPWM_Output = 26;  // ESP32 GPIO pin; connect to IBT-2 pin 2 for left (LPWM)
const int right_RPWM_Output = 14; // ESP32 GPIO pin; connect to IBT-2 pin 1 for right (RPWM)
const int right_LPWM_Output = 27; // ESP32 GPIO pin; connect to IBT-2 pin 2 for right (LPWM)

const int speed = 15; // Speed value (0-255)

// IR Sensor Pins - Using ESP32 ADC1 pins (ADC2 conflicts with WiFi)
#define IR_LEFT 36   // GPIO36 (VP) - ADC1_CH0
#define IR_CENTER 39 // GPIO39 (VN) - ADC1_CH3
#define IR_RIGHT 34  // GPIO34 - ADC1_CH6

// Debug settings
bool VERBOSE_MODE = true; // Set to false to reduce serial output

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
    pinMode(IR_LEFT, INPUT);
    pinMode(IR_CENTER, INPUT);
    pinMode(IR_RIGHT, INPUT);

    Serial.begin(115200); // ESP32 typically uses 115200 baud
    Serial.println("=================================");
    Serial.println("  2WD Robot Line Follower - ESP32");
    Serial.println("  Motor Driver: IBT-2");
    Serial.println("=================================");
    Serial.println("System initialized successfully!");
    Serial.println("GPIO Pins configured:");
    Serial.println("  Left RPWM:  GPIO " + String(left_RPWM_Output));
    Serial.println("  Left LPWM:  GPIO " + String(left_LPWM_Output));
    Serial.println("  Right RPWM: GPIO " + String(right_RPWM_Output));
    Serial.println("  Right LPWM: GPIO " + String(right_LPWM_Output));
    Serial.println("  IR Left:    GPIO " + String(IR_LEFT));
    Serial.println("  IR Center:  GPIO " + String(IR_CENTER));
    Serial.println("  IR Right:   GPIO " + String(IR_RIGHT));
    Serial.println("\nWaiting for line detection...\n");
}

// All motors will rotate in the same forward direction
void moveForward()
{
    Serial.println(">>> ACTION: Moving Forward");
    if (VERBOSE_MODE)
    {
        Serial.println("    Motors: Left=FWD, Right=FWD");
        Serial.println("    Speed: " + String(speed));
    }

    pwmWrite(RIGHT_LPWM_CHANNEL, speed);
    pwmWrite(LEFT_LPWM_CHANNEL, speed);
    pwmWrite(RIGHT_RPWM_CHANNEL, 0);
    pwmWrite(LEFT_RPWM_CHANNEL, 0);
}

void moveBackward()
{
    Serial.println(">>> ACTION: Moving Backward");
    if (VERBOSE_MODE)
    {
        Serial.println("    Motors: Left=REV, Right=REV");
        Serial.println("    Speed: " + String(speed));
    }

    pwmWrite(RIGHT_RPWM_CHANNEL, speed);
    pwmWrite(LEFT_RPWM_CHANNEL, speed);
    pwmWrite(RIGHT_LPWM_CHANNEL, 0);
    pwmWrite(LEFT_LPWM_CHANNEL, 0);
}

void turnRight()
{
    Serial.println(">>> ACTION: Turning Right");
    if (VERBOSE_MODE)
    {
        Serial.println("    Motors: Left=FWD, Right=REV");
        Serial.println("    Speed: " + String(speed));
    }

    pwmWrite(RIGHT_RPWM_CHANNEL, speed);
    pwmWrite(LEFT_LPWM_CHANNEL, speed);
    pwmWrite(RIGHT_LPWM_CHANNEL, 0);
    pwmWrite(LEFT_RPWM_CHANNEL, 0);
}

void turnLeft()
{
    Serial.println(">>> ACTION: Turning Left");
    if (VERBOSE_MODE)
    {
        Serial.println("    Motors: Left=REV, Right=FWD");
        Serial.println("    Speed: " + String(speed));
    }

    pwmWrite(RIGHT_LPWM_CHANNEL, speed);
    pwmWrite(LEFT_RPWM_CHANNEL, speed);
    pwmWrite(RIGHT_RPWM_CHANNEL, 0);
    pwmWrite(LEFT_LPWM_CHANNEL, 0);
}

void Put_Break()
{
    Serial.println(">>> ACTION: Applying Brake (Full Stop)");
    if (VERBOSE_MODE)
    {
        Serial.println("    Motors: All outputs HIGH");
        Serial.println("    Speed: " + String(speed));
    }

    pwmWrite(RIGHT_RPWM_CHANNEL, speed);
    pwmWrite(LEFT_RPWM_CHANNEL, speed);
    pwmWrite(RIGHT_LPWM_CHANNEL, speed);
    pwmWrite(LEFT_LPWM_CHANNEL, speed);
}

void Coast()
{
    Serial.println(">>> ACTION: Coasting (Motors Off)");
    if (VERBOSE_MODE)
    {
        Serial.println("    Motors: All outputs LOW");
    }

    pwmWrite(RIGHT_RPWM_CHANNEL, 0);
    pwmWrite(LEFT_RPWM_CHANNEL, 0);
    pwmWrite(RIGHT_LPWM_CHANNEL, 0);
    pwmWrite(LEFT_LPWM_CHANNEL, 0);
}

/*
// Main loop for line following
// Comment this section and uncomment the test loop at the bottom to test individual movements and simulate
*/

void loop()
{
    // line following logic
    int leftSensor = digitalRead(IR_LEFT);
    int centerSensor = digitalRead(IR_CENTER);
    int rightSensor = digitalRead(IR_RIGHT);

    // Display sensor readings
    Serial.println("\n--- Sensor Reading ---");
    Serial.print("L: " + String(leftSensor) + " | ");
    Serial.print("C: " + String(centerSensor) + " | ");
    Serial.println("R: " + String(rightSensor));

    if (VERBOSE_MODE)
    {
        Serial.print("Binary: ");
        Serial.print(leftSensor);
        Serial.print(centerSensor);
        Serial.println(rightSensor);
    }

    if (leftSensor == 0 && centerSensor == 0 && rightSensor == 0)
    {
        // All sensors on white surface
        Serial.println("CONDITION: All sensors on WHITE surface (000)");

        if (End_of_line_Turn)
        {
            Serial.println("DECISION: End of line detected - Initiating 180° turn");
            if (!Turning)
            {
                Serial.println("  -> Stopping first...");
                Put_Break(); // All sensors out of line, stop
                delay(2000);
            }
            if (Turn_Right_on_White)
            { // 180 degree turn logic
                Serial.println("  -> Turning RIGHT for recovery");
                turnRight(); // Turn right on white surface
                delay(500);
                Turning = true;
            }
            else
            {
                Serial.println("  -> Turning LEFT for recovery");
                turnLeft(); // Turn left on white surface
                delay(500);
                Turning = true;
            }
        }
        else
        {
            if (Running)
            {
                Serial.println("DECISION: Lost line while running - Coasting");
                // Put_Break(); // All sensors out of line, stop
                // delay(2000);
                // Running = false;
            }
            else
            {
                Serial.println("DECISION: No line detected - Coasting");
                Coast(); // If not running, just coast
                delay(100);
            }
        }
    }
    else if (leftSensor == 1 && centerSensor == 0 && rightSensor == 0)
    {
        // Left sensor on line
        Serial.println("CONDITION: LEFT sensor on line (100)");
        Serial.println("DECISION: Correcting left - Turning Left");
        turnLeft();
        delay(200);
        Turning = false;
    }
    else if (leftSensor == 0 && centerSensor == 0 && rightSensor == 1)
    {
        // Right sensor on line
        Serial.println("CONDITION: RIGHT sensor on line (001)");
        Serial.println("DECISION: Correcting right - Turning Right");
        turnRight();
        delay(200);
        Turning = false;
    }
    else if (leftSensor == 0 && centerSensor == 1 && rightSensor == 0)
    {
        // Center sensor on line
        Serial.println("CONDITION: CENTER sensor on line (010)");
        Serial.println("DECISION: Perfectly aligned - Moving Forward");
        moveForward();
        delay(100);
        Turning = false;
        Running = true;
    }
    else if (leftSensor == 1 && centerSensor == 1 && rightSensor == 0)
    {
        // Left and center sensors on line
        Serial.println("CONDITION: LEFT + CENTER on line (110)");
        Serial.println("DECISION: Sharp left curve - Turning Left");
        turnLeft();
        delay(300);
        Turning = false;
    }
    else if (leftSensor == 0 && centerSensor == 1 && rightSensor == 1)
    {
        // Right and center sensors on line
        Serial.println("CONDITION: CENTER + RIGHT on line (011)");
        Serial.println("DECISION: Sharp right curve - Turning Right");
        turnRight();
        delay(300);
        Turning = false;
    }
    else if (leftSensor == 1 && centerSensor == 1 && rightSensor == 1)
    {
        // All sensors on line ( Junction detected ) - 90 degree turn logic
        Serial.println("CONDITION: All sensors on BLACK line (111)");
        Serial.println("DETECTION: Junction/Intersection detected!");

        if (Turn_on_Junction)
        {
            Serial.println("DECISION: Junction handling ENABLED - Turning at junction");
            if (!Turning)
            {
                Serial.println("  -> Stopping at junction...");
                Put_Break(); // All sensors on line, stop
                delay(2000);
            }
            if (Turn_Left_on_Black)
            {
                Serial.println("  -> Taking LEFT turn (90°)");
                turnLeft(); // Turn left on junction
                delay(500);
                Turning = true;
            }
            else
            {
                Serial.println("  -> Taking RIGHT turn (90°)");
                turnRight(); // Turn right on junction
                delay(500);
                Turning = true;
            }
        }
        else
        {
            Serial.println("DECISION: Junction handling DISABLED - Coasting through");
            Coast(); // Junction detected but not configured to turn
            delay(100);
        }
    }
    else
    {
        // Undefined sensor state
        Serial.println("CONDITION: Undefined sensor state!");
        Serial.println("DECISION: Safety coast");
        Coast();
        delay(100);
    }

    // Status flags
    if (VERBOSE_MODE)
    {
        Serial.print("Status - Running: ");
        Serial.print(Running ? "YES" : "NO");
        Serial.print(" | Turning: ");
        Serial.println(Turning ? "YES" : "NO");
    }

    Serial.println("----------------------");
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
    Put_Break();
    delay(1000);
    Coast();
    delay(1000);
}

*/