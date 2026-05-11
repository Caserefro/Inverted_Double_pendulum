#ifndef DOUBLE_PENDULUM_H
#define DOUBLE_PENDULUM_H

#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include "ICM45686.h"
#include "MT6816.h"
#include "MT6701_I2C.h"

// ---------------------------------------------------------
// I2C PINS (MT6701)
// ---------------------------------------------------------
#define I2C_SDA_PIN 9 
#define I2C_SCL_PIN 8

// ---------------------------------------------------------
// SPI PINS (MT6816 & ICM45686)
// ---------------------------------------------------------
#define SPI_MOSI_PIN 12  // Master Out Slave In
#define SPI_MISO_PIN 11  // Master In Slave Out
#define SPI_SCK_PIN 10   // Serial Clock

#define MT6816_CS_PIN 13    
#define ICM45686_CS_PIN 7   

// ---------------------------------------------------------
// PERFORMANCE SETTINGS
// ---------------------------------------------------------
#define SAMPLE_RATE_HZ 1000  // 800 Hz
#define SPI_CLOCK_HZ 10000000
#define ACCEL_RANGE_G 16     // ±16G range
#define GYRO_RANGE_DPS 2000  // ±2000 dps range

// ---------------------------------------------------------
// SENSOR OBJECTS
// ---------------------------------------------------------
MT6701_I2C pendulumArm2(Wire);
MT6816 angleSensor(MT6816_CS_PIN, SPI);
ICM456xx IMU(SPI, ICM45686_CS_PIN);
  
DRV8251 motor(2, 3, -1, 0);  // Channel 0
EncoderPCNT encM(PCNT_UNIT_0, (gpio_num_t)5, (gpio_num_t)6);

// pos_pid: Kp, Ki, Kd, Int_Limit, Out_Limit (Max Target Velocity m/s)
// vel_pid: Kp, Ki, Kd, Int_Limit, Out_Limit (Max PWM 255)
MotorUnit unitM(&motor, &encM, 
                PID(10.0f, 0.0f, 0.0f, 1.0f, 2.0f), 
                PID(50.0f, 5.0f, 1.0f, 255.0f, 255.0f));

#define PROBE_PIN_ALL_TICKS 4  // Goes HIGH during every 250µs tick
#define PROBE_PIN_HEAVY_TICK 5 // Goes HIGH only during the 1000µs Heavy Tick

// --- Task Handles ---
TaskHandle_t PhysicsTaskHandle = NULL;

// --- Homing & Kinematics Constants ---
#define HOME_SWITCH_PIN 15 // Change to your actual endstop pin
volatile bool flagA = false; 

const float TICKS_PER_REV = 600.0f; // Update to your motor's actual CPR
const float PULLEY_RADIUS_M = 0.02f; // 2cm pulley radius in meters
const float DT = 0.001f; // 1000 Hz loop = 0.001 seconds

// --- Shared Global Control Variables ---
volatile bool system_running = false; 
volatile float target_cart_position_m = 0.0f;

// Command Parsing Buffer
char cmd[16];
float arg1 = 0, arg2 = 0, arg3 = 0, arg4 = 0;

// --- System States ---
enum SystemMode { MODE_IDLE, MODE_ACTIVE, MODE_HOMING };
volatile SystemMode current_mode = MODE_IDLE;

// --- Homing & Control Variables ---
volatile int homing_stage = 0; 
volatile float target_cart_position_m = 0.0f;

// Set this to exactly half your physical track length (e.g., 0.25 meters)
const float CENTER_OFFSET_M = 0.25f; 
const float HOMING_SPEED_MS = 0.1f; // Slow, safe seeking speed (m/s)

#endif