#include <Arduino.h>
#include <WiFi.h>
#include <ESP32Servo.h> // install via Arduino Library Manager: "ESP32Servo" by Kevin Harrington
#include "config.h"
#include "motor_control.h"

// ── Salt spreader servo ───────────────────────────────────────────────────────

static Servo saltServo;

// Attaches the servo to SERVO_PIN and closes it.
// Must be called from setup() before spreadSalt() or stopSalt() are used.
void initSaltServo() {
    saltServo.attach(SERVO_PIN);
    saltServo.write(SERVO_CLOSED_ANGLE);
}

// Opens the spreader gate to let salt flow.
void spreadSalt() {
    saltServo.write(SERVO_OPEN_ANGLE);
}

// Closes the spreader gate to stop salt flow.
void stopSalt() {
    saltServo.write(SERVO_CLOSED_ANGLE);
}

void setMotorA(int speed) {
    if (speed > 0) {
        digitalWrite(hBridgeA1, HIGH);
        digitalWrite(hBridgeA2, LOW);

    }else if (speed < 0) {
        digitalWrite(hBridgeA1, LOW);
        digitalWrite(hBridgeA2, HIGH);
        speed = -speed; // Make speed positive for ledcWrite

    } else{
        digitalWrite(hBridgeA1, LOW);
        digitalWrite(hBridgeA2, LOW);
    }
    ledcWrite(LEDC_CHANNEL_A, speed);
}

void setMotorB(int speed) {
    if (speed > 0) {
        digitalWrite(hBridgeB1, HIGH);
        digitalWrite(hBridgeB2, LOW);

    } else if (speed < 0) {
        digitalWrite(hBridgeB1, LOW);
        digitalWrite(hBridgeB2, HIGH);
        speed = -speed; // Make speed positive for ledcWrite

    } else {
        digitalWrite(hBridgeB1, LOW);
        digitalWrite(hBridgeB2, LOW);
    }
    ledcWrite(LEDC_CHANNEL_B, speed);
}


const int DriveSpeed = 200; // Speed for driving forward/backward, will need to tune this value based on testing

void moveForward() {
    setMotorA(DriveSpeed);  
    setMotorB(DriveSpeed);  
  
}

void moveBackward() {
    setMotorA(-DriveSpeed);  
    setMotorB(-DriveSpeed);  
}

void turnLeft() {
    setMotorA(-DriveSpeed);
    setMotorB(DriveSpeed);
}

void turnRight(){
    setMotorA(DriveSpeed);
    setMotorB(-DriveSpeed); 
}

void turnAround() {
    setMotorA(DriveSpeed);
    setMotorB(-DriveSpeed);
    delay(1000); // Adjust this delay based on how long it takes to turn around, may need to tune this value based on testing
    stopMotors();
}

void stopMotors() {
    setMotorA(0);
    setMotorB(0);
}
