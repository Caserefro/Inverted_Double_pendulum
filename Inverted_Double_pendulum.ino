#include "DOUBLE_PENDULUM.h"

void IRAM_ATTR isrA() {
  flagA = true;
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n=== Double Pendulum Sensor Merge ===");

  // 1. Initialize I2C (MT6701)
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(1000000);  // 1 MHz fast polling
  pendulumArm2.begin();
  Serial.println("✓ MT6701 I2C Initialized");

  // 2. Initialize SPI Bus (Shared by MT6816 and IMU)
  // We pass -1 for CS because the libraries handle their own CS pins
  SPI.begin(SPI_SCK_PIN, SPI_MISO_PIN, SPI_MOSI_PIN, -1);
  Serial.println("✓ Shared SPI Bus Initialized");

  // 3. Initialize MT6816 SPI Encoder
  angleSensor.begin();
  Serial.println("✓ MT6816 SPI Initialized");

  // 4. Initialize ICM45686 IMU
  // Set IMU specific SPI settings before begin()
  SPI.setFrequency(SPI_CLOCK_HZ);
  SPI.setDataMode(SPI_MODE0);
  SPI.setBitOrder(MSBFIRST);

  int ret = IMU.begin();
  if (ret != 0) {
    Serial.print("ERROR: IMU initialization failed, code: ");
    Serial.println(ret);
    while (1) delay(1000);
  }

  IMU.startAccel(SAMPLE_RATE_HZ, ACCEL_RANGE_G);
  IMU.startGyro(SAMPLE_RATE_HZ, GYRO_RANGE_DPS);
  Serial.println("✓ ICM45686 IMU Initialized");


  gpio_set_direction((gpio_num_t)PROBE_PIN_ALL_TICKS, GPIO_MODE_OUTPUT);
  gpio_set_direction((gpio_num_t)PROBE_PIN_HEAVY_TICK, GPIO_MODE_OUTPUT);
  gpio_set_level((gpio_num_t)PROBE_PIN_ALL_TICKS, 0);
  gpio_set_level((gpio_num_t)PROBE_PIN_HEAVY_TICK, 0);

  xTaskCreatePinnedToCore(
    PhysicsTask,         // Task function
    "PhysicsTask",       // Name
    8192,                // Stack size (adjust if using complex LQR libraries)
    NULL,                // Parameters
    24,                  // Priority
    &PhysicsTaskHandle,  // Handle
    1                    // Core 1
  );
  xTaskCreatePinnedToCore(SerialTask, "SerialTask", 4096, NULL, 1, NULL, 0);
  motor.begin();
  encM.begin();

  pinMode(HOME_SWITCH_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(HOME_SWITCH_PIN), isrA, FALLING);

}

void loop() {
  // Core 0 stays free for Telemetry, Serial, and background tasks
  vTaskDelay(pdMS_TO_TICKS(1000));
}

// ---------------------------------------------------------
// CORE 1: HARD REAL-TIME PHYSICS TASK (4000 Hz)
// ---------------------------------------------------------
void PhysicsTask(void *pvParameters) {
  const int64_t interval_us = 250;  // 4000 Hz
  int64_t next_tick = esp_timer_get_time() + interval_us;

  uint8_t oversample_tick = 0;
  float sum_arm1 = 0;
  float sum_arm2 = 0;

  // State tracking variables
  static int32_t prev_ticks = 0;
  float target_cart_position_m = 0.0f;  // Derived from LQR

  for (;;) {
    while (esp_timer_get_time() < next_tick) { /* Busy wait for precision */
    }
    next_tick += interval_us;

    gpio_set_level((gpio_num_t)PROBE_PIN_ALL_TICKS, 1);

    // 1. FAST READ ANGLES (~75 µs)
    sum_arm1 += angleSensor.readAngleDegrees();
    sum_arm2 += pendulumArm2.readAngleDegrees();

    // 2. THE HEAVY TICK (1000 Hz)
    if (oversample_tick == 0) {
      if (current_mode == MODE_IDLE) {
          // ---------------------------------------------------------
          // IDLE STATE: Coast / Stop
          // ---------------------------------------------------------
          unitM.setSpeed(0);
          unitM.pos_pid.reset();
          unitM.vel_pid.reset();
      } 
      else if (current_mode == MODE_HOMING) {
          // ---------------------------------------------------------
          // HOMING STATE: Seek Switch -> Go to Center -> Set as 0
          // ---------------------------------------------------------
          if (homing_stage == 0) {
              // STAGE 0: Seek right using only the Velocity PID
              // (Assuming positive velocity moves towards the limit switch)
              float pwm_output = unitM.vel_pid.compute(HOMING_SPEED_MS, unitM.linear_velocity_ms, DT);
              unitM.setSpeed((int)pwm_output);

              if (flagA) { // Switch triggered by interrupt!
                  unitM.accumulated_ticks = 0;   // This right edge is temporarily 0
                  prev_ticks = 0;
                  unitM.linear_position_m = 0.0f;
                  
                  // Set the target to move left to the center of the track
                  target_cart_position_m = -CENTER_OFFSET_M; 
                  
                  flagA = false;
                  homing_stage = 1;
                  Serial.println(">> SWITCH HIT! Moving to center...");
              }
          } 
          else if (homing_stage == 1) {
              // STAGE 1: Use Cascaded PID to drive to the center offset
              float target_vel = unitM.pos_pid.compute(target_cart_position_m, unitM.linear_position_m, DT);
              float pwm_out = unitM.vel_pid.compute(target_vel, unitM.linear_velocity_ms, DT);
              unitM.setSpeed((int)pwm_out);

              // Check if we have arrived at the center (within 2mm) AND have stopped moving
              if (abs(unitM.linear_position_m - target_cart_position_m) < 0.002f && 
                  abs(unitM.linear_velocity_ms) < 0.01f) {
                  
                  // We are perfectly in the middle. Redefine this spot as the absolute 0.0m!
                  unitM.accumulated_ticks = 0;
                  prev_ticks = 0;
                  unitM.linear_position_m = 0.0f;
                  target_cart_position_m = 0.0f;
                  
                  unitM.pos_pid.reset();
                  unitM.vel_pid.reset();
                  unitM.setSpeed(0);

                  current_mode = MODE_IDLE; // or MODE_ACTIVE if you want it to instantly balance
                  Serial.println(">> HOMING COMPLETE! System zeroed at center.");
              }
          }
      }
      gpio_set_level((gpio_num_t)PROBE_PIN_HEAVY_TICK, 1);

      // --- A. HOMING INTERRUPT CHECK ---
      if (flagA) {
        unitM.accumulated_ticks = 0;
        prev_ticks = 0;
        unitM.pos_pid.reset();
        unitM.vel_pid.reset();
        target_cart_position_m = 0.0f;  // Reset setpoint to 0
        flagA = false;
      }

      // --- B. COMPUTE SENSOR STATES ---
      float clean_arm1 = sum_arm1 / 4.0;
      float clean_arm2 = sum_arm2 / 4.0;

      inv_imu_sensor_data_t imu_data;
      IMU.getDataFromRegisters(imu_data);

      // --- C. PULLEY KINEMATICS & FILTERING ---
      unitM.supervisorTick();
      int32_t current_ticks = unitM.accumulated_ticks;
      int32_t delta_ticks = current_ticks - prev_ticks;
      prev_ticks = current_ticks;

      // Convert ticks to meters and meters/second
      unitM.linear_position_m = (current_ticks / TICKS_PER_REV) * (2.0f * PI * PULLEY_RADIUS_M);
      float raw_vel_ms = (delta_ticks / TICKS_PER_REV) * (2.0f * PI * PULLEY_RADIUS_M) / DT;

      // Low-pass filter the velocity to remove tick-jitter
      unitM.filtered_velocity = (unitM.alpha * raw_vel_ms) + ((1.0f - unitM.alpha) * unitM.filtered_velocity);
      unitM.linear_velocity_ms = unitM.filtered_velocity;

      // --- D. LQR MATH ---
      // Your state vector: x = [linear_pos, linear_vel, arm1_angle, arm1_vel, arm2_angle, arm2_vel]^T
      // Calculate u = -Kx here.
      // For cascaded control, 'u' typically manipulates the target position of the cart.

      // Example placeholder: Keep the cart at 0 meters for now while we build the LQR
      // target_cart_position_m = compute_lqr(clean_arm1, clean_arm2, ...);

      // --- E. CASCADED DOUBLE PID ---
      // 1. Position PID (Input: Meters, Output: Target Velocity in m/s)
      float target_velocity_ms = unitM.pos_pid.compute(target_cart_position_m, unitM.linear_position_m, DT);

      // 2. Velocity PID (Input: m/s, Output: PWM Duty Cycle -255 to 255)
      float pwm_output = unitM.vel_pid.compute(target_velocity_ms, unitM.linear_velocity_ms, DT);

      if (system_running) {
        unitM.setSpeed((int)pwm_output);
      } else {
        unitM.setSpeed(0);
        unitM.pos_pid.reset();
        unitM.vel_pid.reset();
      }

      // Reset oversampling accumulators
      sum_arm1 = 0;
      sum_arm2 = 0;
      gpio_set_level((gpio_num_t)PROBE_PIN_HEAVY_TICK, 0);
    }

    oversample_tick = (oversample_tick + 1) % 4;
    gpio_set_level((gpio_num_t)PROBE_PIN_ALL_TICKS, 0);
  }
}

// ---------------------------------------------------------
// CORE 0: SERIAL COMMAND INTERFACE
// ---------------------------------------------------------
void SerialTask(void *pvParameters) {
  for (;;) {
    if (Serial.available() > 0) {
      String input = Serial.readStringUntil('\n');
      input.trim();

      if (input.length() > 0) {
        // Reset args to 0 before parsing
        arg1 = arg2 = arg3 = arg4 = 0.0f;

        int parsed = sscanf(input.c_str(), "%15s %f %f %f %f", cmd, &arg1, &arg2, &arg3, &arg4);
        String command = String(cmd);
        command.toUpperCase();

        // --- 1. SYSTEM CONTROL ---

        if (command == "STOP") {
          current_mode = MODE_IDLE;
          unitM.setSpeed(0);
          Serial.println(">> MODE: IDLE (Motors Stopped)");
        } else if (command == "START") {
          current_mode = MODE_ACTIVE;
          Serial.println(">> MODE: ACTIVE (Control Loop Running)");
        } else if (command == "HOME") {
          current_mode = MODE_HOMING;
          homing_stage = 0;  // Reset to the first stage of homing
          Serial.println(">> MODE: HOMING (Seeking Limit Switch...)");
        }

        // --- 2. SETPOINTS ---
        else if (command == "SET" && parsed >= 2) {
          target_cart_position_m = arg1;
          Serial.print(">> TARGET POSITION UPDATED: ");
          Serial.print(target_cart_position_m, 4);
          Serial.println(" meters");
        }

        // --- 3. PID TUNING ---
        else if (command == "PID_P" && parsed >= 4) {
          unitM.pos_pid.kp = arg1;
          unitM.pos_pid.ki = arg2;
          unitM.pos_pid.kd = arg3;
          Serial.printf(">> POS PID UPDATED: Kp=%.2f, Ki=%.2f, Kd=%.2f\n", arg1, arg2, arg3);
        } else if (command == "PID_V" && parsed >= 4) {
          unitM.vel_pid.kp = arg1;
          unitM.vel_pid.ki = arg2;
          unitM.vel_pid.kd = arg3;
          Serial.printf(">> VEL PID UPDATED: Kp=%.2f, Ki=%.2f, Kd=%.2f\n", arg1, arg2, arg3);
        }

        // --- 4. LQR TUNING (Future Proofing) ---
        else if (command == "LQR" && parsed >= 5) {
          // LQR_K[0] = arg1; LQR_K[1] = arg2; etc...
          Serial.printf(">> LQR GAINS UPDATED: K1=%.2f, K2=%.2f, K3=%.2f, K4=%.2f\n", arg1, arg2, arg3, arg4);
        }

        else {
          Serial.println(">> ERROR: Unknown command or invalid arguments.");
        }
      }
    }
    // Yield to FreeRTOS watchdog and WiFi stack on Core 0
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}
