/*
 * ===================================================================
 *                    Arduino UNO Motor Controller
 *                  IMU-PID Straight Line + Auto Follow
 * ===================================================================
 * 
 * * Function: Actuation Layer (The Muscle)
 * 
 * * Dual-Loop Control Architecture:
 * - Inner Loop (~100Hz): Reads IMU Yaw to maintain the current target Heading.
 * - Outer Loop: Receives commands from ESP32 Master.
 * - Manual Mode: Direct directional control (f/b/l/r/s).
 * - Auto-Follow Mode: Receives [distance, heading_error] to adjust motion.
 * 
 * ===================================================================
 *                         HARDWARE CONNECTIONS
 * ===================================================================
 * 
* * [Connection with ESP32-A Master]
 * +------------------+----------------+
 * | Arduino UNO      | ESP32-A Master |
 * +------------------+----------------+
 * | Pin 12 (RX)      | GPIO 17 (TX2)  |
 * | Pin 13 (TX)      | GPIO 16 (RX2)  |
 * | GND              | GND            |
 * +------------------+----------------+
 * 
 * * [Motor Driver (L298N)]
 * +-------------------+----------------+
 * | Arduino UNO       | L298N          |
 * +-------------------+----------------+
 * | Pin 9  (LEFT1)    | IN1            |
 * | Pin 8  (LEFT2)    | IN2            |
 * | Pin 10 (LEFT_PWM) | ENA            |
 * | Pin 6  (RIGHT1)   | IN4            |
 * | Pin 7  (RIGHT2)   | IN3            |
 * | Pin 5  (RIGHT_PWM)| ENB            |
 * +-------------------+----------------+
 * 
 * * [GY-85 IMU (I2C)]
 * +------------------+----------------+
 * | Arduino UNO      | GY-85          |
 * +------------------+----------------+
 * | A4 (SDA)         | SDA            |
 * | A5 (SCL)         | SCL            |
 * | 5V               | VCC            |
 * | GND              | GND            |
 * +------------------+----------------+
 * 
 * ===================================================================
 *                      COMMUNICATION PROTOCOL
 * ===================================================================
 * 
 * * ESP32 -> Arduino Commands:
 * 1. Mode Switch:   "M:MANUAL\n" or "M:AUTO\n"
 * 2. Manual Cmd:    Single char 'f', 'b', 'l', 'r', 's'
 * 3. Auto Cmd:      "A:distance,heading_error\n"
 * e.g., "A:1.50,15.30\n"
 * 
 * * Arduino -> ESP32 Response:
 * - Status Info (Optional)
 * 
 * ===================================================================
 */

#include <SoftwareSerial.h>
#include <Wire.h>
#include <math.h>

// =================================================================================
//                           CONTROL MODE CONFIGURATION
// =================================================================================
#define NAIVE 0         // (No correction, just base speed)
#define ENCODER_RPM 1   // (Uses encoders to match wheel RPMs)
#define IMU_PID 2       // (Uses IMU to drive straight)
// TODO: Select your active control mode here
#define CONTROL_MODE IMU_PID

// =================================================================================
//                                OPERATION MODES
// =================================================================================
enum OperationMode {
    MODE_MANUAL,
    MODE_AUTO_FOLLOW
};
OperationMode opMode = MODE_MANUAL;

// =================================================================================
//                                ROBOT STATE MACHINE
// =================================================================================
enum RobotState {
    STOPPED,
    FORWARD,
    BACKWARD,
    TURNLEFT,
    TURNRIGHT,
    AUTO_MOVING
};
RobotState currentState = STOPPED;

// =================================================================================
//                           COMMUNICATION INTERFACE
// =================================================================================
SoftwareSerial ESP32_Master(12, 13); // RX, TX

// =================================================================================
//                               MOTOR PINS
// =================================================================================
// TODO: Verify these match your wiring
const byte LEFT1 = 10;    // IN1
const byte LEFT2 = 9;     // IN2
const byte LEFT_PWM = 11; // Left Wheel PWM (Speed)
const byte RIGHT2 = 8;    // IN3
const byte RIGHT1 = 7;    // IN4
const byte RIGHT_PWM = 6; // Right Wheel PWM (Speed)

// =================================================================================
//                             ENCODER PINS
// =================================================================================
const byte LEFT_ENCODER_PIN = 3;
const byte RIGHT_ENCODER_PIN = 2;

// =================================================================================
//                           MOTOR CONTROL VARIABLES
// =================================================================================
byte baseSpeed = 160;   // range: 0-255
byte leftMotorSpeed = baseSpeed;
byte rightMotorSpeed = baseSpeed + 10;

// ===================================================================
//                     Version 1: Encoder Variables
// ===================================================================
#if CONTROL_MODE == ENCODER_RPM
    const int TARGET_RPM = 300;
    const int ENCODER_HOLES = 20;
    volatile unsigned long leftPulseCount = 0;
    volatile unsigned long rightPulseCount = 0;
#endif

// ===================================================================
//                     Version 2: IMU & PID Variables
// ===================================================================
#if CONTROL_MODE == IMU_PID
    #define ADXL345   0x53
    #define ITG3205   0x68
    #define HMC5883L  0x1E
    
    // Sensor Data
    int16_t ax, ay, az, gx, gy, gz, mx, my, mz;
    float gxOff, gyOff, gzOff;
    // Pose Variables
    float roll, pitch, yaw;
    float q0 = 1, q1 = 0, q2 = 0, q3 = 0; // Quaternion
    
    float target_heading = 0;
    float previous_error = 0;
    float integral = 0;
    
    // TODO: Tune these PID gains for your specific robot chassis
    float Kp = 2.0, Ki = 0.05, Kd = 1.0;
    
    // Auto-Follow PID (Heading Error Correction)
    // float Kp_auto = 1.5, Ki_auto = 0.02, Kd_auto = 0.5;
    float Kp_auto = 2.0, Ki_auto = 0.05, Kd_auto = 1.0;
    float integral_auto = 0;
    float previous_error_auto = 0;

    #define PID_SCALING_FACTOR 0.2
    #define GYRO_SCALE 14.375f
    #define ACC_SCALE 256.0f
    #define BETA 0.1f
    #define DT 0.05f
#endif

// =================================================================================
//                     AUTO-FOLLOW PARAMETERS
// =================================================================================
// Command inputs from Laptop/ESP32
float target_distance = 0;
float heading_error_from_laptop = 0;

// Safety Constraints
#define SAFE_DISTANCE 0.5
#define APPROACH_DISTANCE 1.5
#define MAX_FOLLOW_SPEED 200
#define MIN_FOLLOW_SPEED 140

// Steering Thresholds
#define HEADING_DEADZONE 5.0            // Ignore errors smaller than this (deg)
#define HEADING_TURN_THRESHOLD 30.0     // Pivot turn if error exceeds this (deg)

// =================================================================================
//                                TIMING
// =================================================================================
unsigned long lastUpdateTime = 0;
const unsigned long sampleInterval = 100; // Update interval for motors

// =================================================================================
//                           FUNCTION DECLARATIONS
// =================================================================================
void processSerialCommand();
void processAutoCommand(String cmd);
void autoFollowControl();

// =================================================================================
//                                   SETUP
// =================================================================================
void setup() {
    Serial.begin(9600);
    ESP32_Master.begin(9600);
    
    // --- Motor Pin Setup ---
    pinMode(LEFT1, OUTPUT);
    pinMode(LEFT2, OUTPUT);
    pinMode(LEFT_PWM, OUTPUT);
    pinMode(RIGHT1, OUTPUT);
    pinMode(RIGHT2, OUTPUT);
    pinMode(RIGHT_PWM, OUTPUT);
    
    #if CONTROL_MODE == ENCODER_RPM
        Serial.println("Mode: ENCODER_RPM");
        // --- Encoder Pin Setup ---
        pinMode(LEFT_ENCODER_PIN, INPUT_PULLUP);
        pinMode(RIGHT_ENCODER_PIN, INPUT_PULLUP);
        // --- Attach Interrupts ---
        attachInterrupt(digitalPinToInterrupt(LEFT_ENCODER_PIN), countLeftPulse, RISING);
        attachInterrupt(digitalPinToInterrupt(RIGHT_ENCODER_PIN), countRightPulse, RISING);
    #elif CONTROL_MODE == IMU_PID
        Serial.println("Mode: IMU_PID");
        Wire.begin();
        Wire.setClock(400000L);
        // --- Initialize Sensors ---
        writeReg(ADXL345, 0x2D, 0x08);   // Measurement mode
        writeReg(ADXL345, 0x31, 0x08);   // ±2g full resolution
        writeReg(ITG3205, 0x3E, 0x00);   // Normal mode
        writeReg(ITG3205, 0x16, 0x1E);   // ±2000°/s, DLPF
        writeReg(HMC5883L, 0x00, 0x70);  // 8 avg, 15Hz
        writeReg(HMC5883L, 0x02, 0x00);  // Continuous measurement
        calibrateGyro();
        for (int i = 0; i < 100; i++) {
            updateSensorAndPose();
            delay(10); // Allow filter to settle
        }
    #else
        Serial.println("Mode: NAIVE");
    #endif
      
    Serial.println("Robot ready. Waiting for commands...");
    Serial.println("Operation Mode: MANUAL");
}

// =================================================================================
//                                    LOOP
// =================================================================================
void loop() {
    // Process incoming commands from ESP32
    processSerialCommand();
    
    #if CONTROL_MODE == IMU_PID
        updateSensorAndPose();
    #endif

    unsigned long currentTime = millis();
    if (currentTime - lastUpdateTime >= sampleInterval) {
        lastUpdateTime = currentTime;
        
        if (opMode == MODE_AUTO_FOLLOW && currentState == AUTO_MOVING) {
            // Execute Auto-Follow Logic
            autoFollowControl();
            Serial.print(leftMotorSpeed);
            Serial.print(" | ");
            Serial.println(rightMotorSpeed);
        } else {
            // Execute Manual State Machine
            switch (currentState) {
                case STOPPED:
                    stopMotors();
                    break;
                case FORWARD:
                    forward();
                    break;
                case BACKWARD:
                    backward();
                    break;
                case TURNLEFT:
                    turnLeft();
                    break;
                case TURNRIGHT:
                    turnRight();
                    break;
                default:
                    stopMotors();
                    break;
            }
        }
    }
}

// =================================================================================
//                         SERIAL COMMAND PROCESSING
// =================================================================================
void processSerialCommand() {
    if (ESP32_Master.available() > 0) {
        // Read one line
        String cmdLine = ESP32_Master.readStringUntil('\n');
        cmdLine.trim();
        
        if (cmdLine.length() > 0) {
            Serial.print("Received: ");
            Serial.println(cmdLine);

            // Parse Command
            if (cmdLine.startsWith("M:")) {
                // Mode Switch Command
                String modeStr = cmdLine.substring(2);
                modeStr.trim();

                if (modeStr == "AUTO") {
                    opMode = MODE_AUTO_FOLLOW;
                    currentState = STOPPED;
                    #if CONTROL_MODE == IMU_PID
                        integral_auto = 0;
                        previous_error_auto = 0;
                    #endif
                    Serial.println("Switched to AUTO_FOLLOW mode");
                } else if (modeStr == "MANUAL") {
                    opMode = MODE_MANUAL;
                    currentState = STOPPED;
                    Serial.println("Switched to MANUAL mode");
                }
            }
            else if (cmdLine.startsWith("A:")) {
                // Auto-Follow Control Command
                if (opMode == MODE_AUTO_FOLLOW) {
                    processAutoCommand(cmdLine.substring(2));
                }
            }
            else if (cmdLine.length() == 1) {
                // Single Character Manual Command
                if (opMode == MODE_MANUAL) {
                    char command = cmdLine.charAt(0);

                    switch(command) {
                        case 's': // Stop
                            currentState = STOPPED;
                            break;
                        case 'f': // Forward
                            #if CONTROL_MODE == IMU_PID
                                target_heading = yaw;
                            #endif
                            currentState = FORWARD;
                            break;
                        case 'b': // Backward
                            #if CONTROL_MODE == IMU_PID
                                target_heading = yaw;
                            #endif
                            currentState = BACKWARD;
                            break;
                        case 'l': // Left
                            currentState = TURNLEFT;
                            break;
                        case 'r': // Right
                            currentState = TURNRIGHT;
                            break;
                    }
                }
            }
        }
    }
}

// ===================================================================
//                     Auto-Follow COMMAND PROCESSING
// ===================================================================
void processAutoCommand(String cmd) {
    // Format: "distance,heading_error"
    // Example: "1.50,15.30"
    
    int commaIdx = cmd.indexOf(',');
    if (commaIdx > 0) {
        target_distance = cmd.substring(0, commaIdx).toFloat();
        heading_error_from_laptop = cmd.substring(commaIdx + 1).toFloat();
        
        // Switch to AUTO_MOVING state
        currentState = AUTO_MOVING;
        
        Serial.print("Auto: dist=");
        Serial.print(target_distance, 2);
        Serial.print(", heading=");
        Serial.println(heading_error_from_laptop, 2);
    }
}

// ===================================================================
//                     Auto-Follow CONTROL LOGIC
// ===================================================================
void autoFollowControl() {
    #if CONTROL_MODE == IMU_PID
    
    float absHeading = abs(heading_error_from_laptop);
    
    // Strategy 1: Heading error is too large -> Pivot Turn
    if (absHeading > HEADING_TURN_THRESHOLD) {
        if (heading_error_from_laptop > 0) {
            digitalWrite(LEFT1, LOW);
            digitalWrite(LEFT2, HIGH);
            analogWrite(LEFT_PWM, baseSpeed - 30);
            digitalWrite(RIGHT1, HIGH);
            digitalWrite(RIGHT2, LOW);
            analogWrite(RIGHT_PWM, baseSpeed + 10 - 30);
        } else {
            digitalWrite(LEFT1, HIGH);
            digitalWrite(LEFT2, LOW);
            analogWrite(LEFT_PWM, baseSpeed - 30);
            digitalWrite(RIGHT1, LOW);
            digitalWrite(RIGHT2, HIGH);
            analogWrite(RIGHT_PWM, baseSpeed + 10 - 30);
        }
        return;
    }
    
    // Strategy 2: Target is too close -> Stop
    if (target_distance < SAFE_DISTANCE) {
        stopMotors();
        return;
    }
    
    // Strategy 3: Normal Tracking -> Forward motion + Heading Correction
    
    // Calculate Base Speed based on Distance (Linear Scale)
    float speedFactor = 1.0;
    if (target_distance < APPROACH_DISTANCE) {
        speedFactor = (target_distance - SAFE_DISTANCE) / (APPROACH_DISTANCE - SAFE_DISTANCE);
        speedFactor = constrain(speedFactor, 0.3, 1.0);
    }
    
    // int targetSpeed = (int)(MIN_FOLLOW_SPEED + speedFactor * (MAX_FOLLOW_SPEED - MIN_FOLLOW_SPEED));
    
    // PID Heading Correction
    // Note: We use 'heading_error_from_laptop' directly as the Error term

    static unsigned long lastAutoTime = 0;
    unsigned long now = micros();
    float dt = (now - lastAutoTime) / 1000000.0f;
    lastAutoTime = now;
    if (dt <= 0 || dt > 0.5) dt = DT;
    
    float error = heading_error_from_laptop;
    
    // Deadzone Check
    if (abs(error) < HEADING_DEADZONE) {
        error = 0;
    }
    
    // PID Calculation
    integral_auto += error * dt;
    integral_auto = constrain(integral_auto, -100, 100);
    
    float derivative = (error - previous_error_auto) / dt;
    previous_error_auto = error;
    
    int correction = (int)(Kp_auto * error + Ki_auto * integral_auto + Kd_auto * derivative) * PID_SCALING_FACTOR;
    correction = constrain(correction, -100, 100);
    
    // Apply Correction to Left/Right Motors
    leftMotorSpeed = constrain(130 + correction, 0, 255);
    rightMotorSpeed = constrain(130 - correction + 30, 0, 255);
    
    // Drive Forward
    digitalWrite(LEFT1, HIGH);
    digitalWrite(LEFT2, LOW);
    analogWrite(LEFT_PWM, leftMotorSpeed);
    digitalWrite(RIGHT1, HIGH);
    digitalWrite(RIGHT2, LOW);
    analogWrite(RIGHT_PWM, rightMotorSpeed);
    
    #else
    // Fallback for NAIVE mode
    if (target_distance < SAFE_DISTANCE) {
        stopMotors();
    } else if (abs(heading_error_from_laptop) > HEADING_TURN_THRESHOLD) {
        if (heading_error_from_laptop > 0) turnLeft();
        else turnRight();
    } else {
        digitalWrite(LEFT1, HIGH);
        digitalWrite(LEFT2, LOW);
        analogWrite(LEFT_PWM, baseSpeed);
        digitalWrite(RIGHT1, HIGH);
        digitalWrite(RIGHT2, LOW);
        analogWrite(RIGHT_PWM, baseSpeed);
    }
    #endif
}

// =======================================================
//                   MOTOR CONTROL LOGIC
// =======================================================

void forward() {
    #if CONTROL_MODE == NAIVE
        updateSpeed_Naive();
    #elif CONTROL_MODE == ENCODER_RPM
        updateSpeed_byEncoder(1);
    #elif CONTROL_MODE == IMU_PID
        updateSpeed_byIMU(1);
    #endif
  
    digitalWrite(LEFT1, HIGH);
    digitalWrite(LEFT2, LOW);
    analogWrite(LEFT_PWM, leftMotorSpeed);
    digitalWrite(RIGHT1, HIGH);
    digitalWrite(RIGHT2, LOW);
    analogWrite(RIGHT_PWM, rightMotorSpeed);
}

void backward() {
    #if CONTROL_MODE == NAIVE
        updateSpeed_Naive();
    #elif CONTROL_MODE == ENCODER_RPM
        updateSpeed_byEncoder(-1);
    #elif CONTROL_MODE == IMU_PID
        updateSpeed_byIMU(-1);
    #endif

    digitalWrite(LEFT1, LOW);
    digitalWrite(LEFT2, HIGH);
    analogWrite(LEFT_PWM, leftMotorSpeed);
    digitalWrite(RIGHT1, LOW);
    digitalWrite(RIGHT2, HIGH);
    analogWrite(RIGHT_PWM, rightMotorSpeed);
}

void turnLeft(){
    digitalWrite(LEFT1, LOW);
    digitalWrite(LEFT2, HIGH);
    analogWrite(LEFT_PWM, baseSpeed - 30);
    digitalWrite(RIGHT1, HIGH);
    digitalWrite(RIGHT2, LOW);
    analogWrite(RIGHT_PWM, baseSpeed + 10 - 30);
}

void turnRight(){
    digitalWrite(LEFT1, HIGH);
    digitalWrite(LEFT2, LOW);
    analogWrite(LEFT_PWM, baseSpeed - 30);
    digitalWrite(RIGHT1, LOW);
    digitalWrite(RIGHT2, HIGH);
    analogWrite(RIGHT_PWM, baseSpeed + 10 - 30);
}

void stopMotors() {
    analogWrite(LEFT_PWM, 0);
    analogWrite(RIGHT_PWM, 0);
    #if CONTROL_MODE == IMU_PID
        integral = 0;
        previous_error = 0;
    #endif
}

// =======================================================
//                SPEED ADJUSTMENT VERSIONS
// =======================================================

/**
 * @brief Version 0: Naive control. No adjustments, just uses base speed.
 */
void updateSpeed_Naive() {
    leftMotorSpeed = baseSpeed;
    rightMotorSpeed = baseSpeed;
}

/**
 * @brief Version 1: Encoder PID. Adjusts speed to match a target RPM.
 */
#if CONTROL_MODE == ENCODER_RPM
void countLeftPulse() {
    leftPulseCount++;
}

void countRightPulse() {
    rightPulseCount++;
}

void updateSpeed_byEncoder(int direction) {
    // Temporarily disable interrupts to safely read and reset pulse counts
    noInterrupts();
    unsigned long currentLeftPulseCount = leftPulseCount;
    leftPulseCount = 0;
    unsigned long currentRightPulseCount = rightPulseCount;
    rightPulseCount = 0;
    interrupts();

    // --- Calculate Wheel RPM ---
    float leftRPS = (float)currentLeftPulseCount / (ENCODER_HOLES * (sampleInterval / 1000.0));
    float leftRPM = leftRPS * 60.0;
    float rightRPS = (float)currentRightPulseCount / (ENCODER_HOLES * (sampleInterval / 1000.0));
    float rightRPM = rightRPS * 60.0;

    // --- Adjust Motor Speed (Corrective Algorithm) ---
    int correction = 3;
    if (leftRPM < TARGET_RPM) {
        leftMotorSpeed = min(255, leftMotorSpeed + (correction * direction)); // Speed is a byte (0-255)
    } else if (leftRPM > TARGET_RPM) {
        leftMotorSpeed = max(0, leftMotorSpeed - (correction * direction));
    }

    if (rightRPM < TARGET_RPM) {
        rightMotorSpeed = min(255, rightMotorSpeed + (correction * direction)); // Speed is a byte (0-255)
    } else if (rightRPM > TARGET_RPM) {
        rightMotorSpeed = max(0, rightMotorSpeed - (correction * direction));
    }
}
#endif

/**
 * @brief Version 2: IMU PID. Adjusts speed to maintain a target heading.
 */
#if CONTROL_MODE == IMU_PID
void updateSpeed_byIMU(int direction) {
    static unsigned long lastPIDTime = 0;
    unsigned long now = micros();
    float dt = (now - lastPIDTime) / 1000000.0f;
    lastPIDTime = now;
    if (dt <= 0 || dt > 0.5) return; // Ignore abnormal dt

    float error = yaw - target_heading;
    if (error > 180.0f) error -= 360.0f;
    if (error < -180.0f) error += 360.0f;
    
    integral += error * dt;
    integral = constrain(integral, -100, 100);
    
    float derivative = (error - previous_error) / dt;
    previous_error = error;
    
    int correction = (int)(Kp * error + Ki * integral + Kd * derivative) * PID_SCALING_FACTOR;
    if (error > 2.0 || error < -2.0) {
        leftMotorSpeed = constrain(baseSpeed + (correction * direction), 0, 255);
        rightMotorSpeed = constrain(baseSpeed - (correction * direction), 0, 255);
    }
}

float invSqrt(float x) {
    float halfx = 0.5f * x;
    float y = x;
    long i = *(long*)&y;
    i = 0x5f3759df - (i >> 1);
    y = *(float*)&i;
    y = y * (1.5f - (halfx * y * y));
    return y;
}

void updateSensorAndPose() {
    static uint32_t lastSensorUpdateTime = 0;

    // Enforce a 100Hz update rate
    if (micros() - lastSensorUpdateTime < 10000) return;
    lastSensorUpdateTime = micros();

    // Read sensors
    readSensors();
    
    // Unit conversion
    float axg = ax / ACC_SCALE;
    float ayg = ay / ACC_SCALE;
    float azg = az / ACC_SCALE;
    float gxrs = (gx - gxOff) / GYRO_SCALE * 0.0174533f;  // rad/s
    float gyrs = (gy - gyOff) / GYRO_SCALE * 0.0174533f;
    float gzrs = (gz - gzOff) / GYRO_SCALE * 0.0174533f;
    
    // Madgwick algorithm core (simplified)
    updateIMU(gxrs, gyrs, gzrs, axg, ayg, azg);
    
    // Quaternion to Euler angles
    roll = atan2(2*(q0*q1 + q2*q3), 1 - 2*(q1*q1 + q2*q2)) * 57.29578f;
    pitch = asin(2*(q0*q2 - q3*q1)) * 57.29578f;
    
    // Magnetometer heading fusion
    float mx_norm = mx - 50;  // Simple hard-iron compensation (adjust as needed)
    float my_norm = my + 30;
    
    // Tilt-compensated heading
    float cosRoll = cos(roll * 0.0174533f);
    float sinRoll = sin(roll * 0.0174533f);
    float cosPitch = cos(pitch * 0.0174533f);
    float sinPitch = sin(pitch * 0.0174533f);
    
    float Xh = mx_norm * cosPitch + mz * sinPitch;
    float Yh = mx_norm * sinRoll * sinPitch + my_norm * cosRoll - mz * sinRoll * cosPitch;
    
    float mag_heading = atan2(Yh, Xh) * 57.29578f;
    if (mag_heading < 0) mag_heading += 360;
    
    // Gyroscope integrated heading
    static float gyro_yaw = 0;
    gyro_yaw += gzrs * 57.29578f * DT;
    if (gyro_yaw > 360) gyro_yaw -= 360;
    else if (gyro_yaw < 0) gyro_yaw += 360;
    
    // Dynamic weight fusion
    float gz_abs = fabs(gzrs);
    float fusion_weight = (gz_abs > 0.5f) ? 0.95f : 0.98f;
    yaw = fusion_weight * gyro_yaw + (1 - fusion_weight) * mag_heading;
}

// Simplified Madgwick IMU update (no magnetometer)
void updateIMU(float gx, float gy, float gz, float ax, float ay, float az) {
    float recipNorm;
    float s0, s1, s2, s3;
    float qDot1, qDot2, qDot3, qDot4;
    float _2q0, _2q1, _2q2, _2q3, _4q0, _4q1, _4q2, _8q1, _8q2, q0q0, q1q1, q2q2, q3q3;
    
    // Rate of change of quaternion from gyroscope
    qDot1 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
    qDot2 = 0.5f * (q0 * gx + q2 * gz - q3 * gy);
    qDot3 = 0.5f * (q0 * gy - q1 * gz + q3 * gx);
    qDot4 = 0.5f * (q0 * gz + q1 * gy - q2 * gx);
    
    // Normalise accelerometer measurement
    if (!((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f))) {
        recipNorm = invSqrt(ax * ax + ay * ay + az * az);
        ax *= recipNorm;
        ay *= recipNorm;
        az *= recipNorm;
        
        // Auxiliary variables
        _2q0 = 2.0f * q0; _2q1 = 2.0f * q1; _2q2 = 2.0f * q2; _2q3 = 2.0f * q3;
        _4q0 = 4.0f * q0; _4q1 = 4.0f * q1; _4q2 = 4.0f * q2;
        _8q1 = 8.0f * q1; _8q2 = 8.0f * q2;
        q0q0 = q0 * q0; q1q1 = q1 * q1; q2q2 = q2 * q2; q3q3 = q3 * q3;
        
        // Gradient decent algorithm correction step
        s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay;
        s1 = _4q1 * q3q3 - _2q3 * ax + 4.0f * q0q0 * q1 - _2q0 * ay - _4q1 + _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az;
        s2 = 4.0f * q0q0 * q2 + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2 + _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az;
        s3 = 4.0f * q1q1 * q3 - _2q1 * ax + 4.0f * q2q2 * q3 - _2q2 * ay;
        
        // Normalise step
        recipNorm = invSqrt(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
        s0 *= recipNorm; s1 *= recipNorm; s2 *= recipNorm; s3 *= recipNorm;
        
        // Apply feedback step
        qDot1 -= BETA * s0; qDot2 -= BETA * s1; qDot3 -= BETA * s2; qDot4 -= BETA * s3;
    }
    
    // Integrate to yield quaternion
    q0 += qDot1 * DT; q1 += qDot2 * DT; q2 += qDot3 * DT; q3 += qDot4 * DT;
    
    // Normalise quaternion
    recipNorm = invSqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    q0 *= recipNorm; q1 *= recipNorm; q2 *= recipNorm; q3 *= recipNorm;
}

void readSensors() {
    Wire.beginTransmission(ADXL345);
    Wire.write(0x32);
    Wire.endTransmission(false);
    Wire.requestFrom(ADXL345, 6);
    ax = Wire.read() | (Wire.read() << 8);
    ay = Wire.read() | (Wire.read() << 8);
    az = Wire.read() | (Wire.read() << 8);
    
    Wire.beginTransmission(ITG3205);
    Wire.write(0x1D);
    Wire.endTransmission(false);
    Wire.requestFrom(ITG3205, 6);
    gx = (Wire.read() << 8) | Wire.read();
    gy = (Wire.read() << 8) | Wire.read();
    gz = (Wire.read() << 8) | Wire.read();
    
    Wire.beginTransmission(HMC5883L);
    Wire.write(0x03);
    Wire.endTransmission(false);
    Wire.requestFrom(HMC5883L, 6);
    mx = (Wire.read() << 8) | Wire.read();
    mz = (Wire.read() << 8) | Wire.read();
    my = (Wire.read() << 8) | Wire.read();
}

void writeReg(uint8_t addr, uint8_t reg, uint8_t val) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    Wire.write(val);
    Wire.endTransmission();
}

void calibrateGyro() {
    long sx = 0, sy = 0, sz = 0;
    for (uint8_t i = 0; i < 100; i++) {
        readSensors();
        sx += gx; sy += gy; sz += gz;
        delay(5);
    }
    gxOff = sx * 0.01f;
    gyOff = sy * 0.01f;
    gzOff = sz * 0.01f;
}
#endif
