#include <Servo.h>

Servo valveServo;
const int PIN_SERVO = 9;
const int PIN_FLOW  = 2; // External interrupt INT0 on Arduino Uno/Nano (D2 or D3)

// Control parameters
float Q_sp = 0.80; // Target flow rate setpoint (L/min)
float Kc   = 2.0;  // Proportional controller gain (s / (L/min))
float K    = 0.5;  // Identified static process gain ((L/min) / s)

volatile unsigned long pulseCount = 0;

// Safety and dead-band thresholds
const float SP_MIN     = 0.05;
const float SP_MAX     = 1.10;
const float DEAD_BAND  = 0.02; // +/- 0.02 L/min tolerance to prevent actuator hunting

// Anti-saturation protection state
bool  controlActive       = true;
float Q_prev              = 0.0;
int   noResponseCycles    = 0;
const int MAX_SAT_CYCLES  = 3;

void countPulse() {
  pulseCount++;
}

// Measures volumetric flow rate (L/min) over a 1000 ms sampling window
float readFlowLmin() {
  noInterrupts();
  pulseCount = 0;
  interrupts();

  delay(1000);

  noInterrupts();
  unsigned long pulses = pulseCount;
  interrupts();

  if (pulses == 0) return 0.0;

  // Sensor datasheet calibration curve: Q = (f + 4) / 360
  return (pulses + 4.0) / 360.0;
}

void setup() {
  valveServo.attach(PIN_SERVO);
  valveServo.write(90); // Neutral command (stop continuous-rotation servo)

  Serial.begin(9600);
  pinMode(PIN_FLOW, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_FLOW), countPulse, FALLING);

  Serial.println("=== NEEDLE VALVE FLOW CONTROLLER ===");
  Serial.println("Active setpoint limits: 0.05 to 1.10 L/min");
  Serial.println(" [C] - Auto-calibrate Kc (step-response test)");
  Serial.println(" [R] - Resume control (after saturation lockout)");
  Serial.println(" Send a numeric value to update the flow setpoint");
  Serial.println("======================================");
}

void loop() {
  // 1. Process Serial CLI commands
  if (Serial.available() > 0) {
    String input = Serial.readStringUntil('\n');
    input.trim();

    if (input.equalsIgnoreCase("C")) {
      Serial.println("\nStarting Step-Response Identification...");

      float Q_initial = readFlowLmin();
      Serial.print("Initial Flow: "); Serial.print(Q_initial, 3); Serial.println(" L/min");

      Serial.println("Applying 1.0 s step input to valve...");
      valveServo.write(180);
      delay(1000);
      valveServo.write(90);

      Serial.println("Waiting for hydraulic stabilization (2.0 s)...");
      delay(2000);

      float Q_final = readFlowLmin();
      Serial.print("Final Flow: "); Serial.print(Q_final, 3); Serial.println(" L/min");

      float deltaQ = Q_final - Q_initial;

      if (abs(deltaQ) > 0.02) {
        K = abs(deltaQ) / 1.0;
        Kc = 1.0 / K;
        noResponseCycles = 0;
        controlActive = true;
        Serial.print("Calibration succeeded! Process Gain K: "); Serial.print(K, 3);
        Serial.print(" | Updated Kc: "); Serial.println(Kc, 3);
      } else {
        Serial.println("Error: insufficient flow variation. Check valve or supply line.");
      }
      Serial.println("Returning to closed-loop control...\n");
    }
    else if (input.equalsIgnoreCase("R")) {
      noResponseCycles = 0;
      controlActive = true;
      Serial.println("\nControl loop resumed!\n");
    }
    else if (input.length() > 0) {
      float new_sp = input.toFloat();

      if (new_sp < SP_MIN) {
        new_sp = SP_MIN;
        Serial.println("\nValue below minimum limit. Clamped to 0.05 L/min.");
      } else if (new_sp > SP_MAX) {
        new_sp = SP_MAX;
        Serial.println("\nValue above maximum limit. Clamped to 1.10 L/min.");
      }

      Q_sp = new_sp;
      noResponseCycles = 0;
      controlActive = true;
      Serial.print("\nNew Setpoint: "); Serial.print(Q_sp, 2); Serial.println(" L/min");
    }
  }

  // 2. Closed-Loop Feedback Execution
  float Q_current = readFlowLmin();

  if (!controlActive) {
    Serial.print("SYSTEM PAUSED (SATURATION) | Flow: "); Serial.print(Q_current, 3);
    Serial.println(" L/min | Send a new setpoint or 'R' to resume.");
    delay(1000);
    return;
  }

  float error = Q_sp - Q_current;
  float delta_u = Kc * error;
  long motorTimeMs = abs(delta_u * 1000);

  // Saturate maximum single-step actuation pulse to 1500 ms
  if (motorTimeMs > 1500) motorTimeMs = 1500;

  Serial.print("SP: "); Serial.print(Q_sp, 2);
  Serial.print(" | Flow: "); Serial.print(Q_current, 3);
  Serial.print(" L/min | Error: "); Serial.print(error, 3);
  Serial.print(" | Kc: "); Serial.print(Kc, 2);
  Serial.print(" | Actuator Pulse (ms): ");

  if (abs(error) > DEAD_BAND) {
    // Detect mechanical end-stop or flow starvation
    if (abs(Q_current - Q_prev) < 0.01) {
      noResponseCycles++;
    } else {
      noResponseCycles = 0;
    }

    if (noResponseCycles >= MAX_SAT_CYCLES) {
      controlActive = false;
      Serial.println("ALERT! Valve saturated — actuator halted for safety.");
      return;
    }

    if (error > DEAD_BAND) {
      Serial.print("+"); Serial.println(motorTimeMs);
      valveServo.write(0);   // Open valve
      delay(motorTimeMs);
      valveServo.write(90);  // Stop
    } else {
      Serial.print("-"); Serial.println(motorTimeMs);
      valveServo.write(180); // Close valve
      delay(motorTimeMs);
      valveServo.write(90);  // Stop
    }
  } else {
    noResponseCycles = 0;
    Serial.println("Steady");
  }

  Q_prev = Q_current;
  delay(1000);
}
