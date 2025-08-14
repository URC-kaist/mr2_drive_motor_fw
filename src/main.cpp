// SimpleFOC: Velocity control with Hall sensor + DRV8302 (3-PWM)
// MCU: STM32 (STM32Duino) – e.g., G431KB; works on other Arduino cores too

#include <Arduino.h>
#include <SimpleFOC.h>

// ---------------- Pins (yours) ----------------
#define PIN_PWM_A   PA8    // TIM1_CH1 -> INH_A
#define PIN_PWM_B   PA9    // TIM1_CH2 -> INH_B
#define PIN_PWM_C   PA10   // TIM1_CH3 -> INH_C

#define PIN_EN_GATE PB7    // DRV8302 EN_GATE (active HIGH)
#define PIN_NFAULT  PB6    // nFAULT (active LOW, open-drain)
#define PIN_OCTW    PB5    // nOCTW (active LOW), optional

#define PIN_HALL_A  PA0
#define PIN_HALL_B  PA1
#define PIN_HALL_C  PA4

// ---------------- Motor specifics (EDIT THESE) ----------------
static const int   POLE_PAIRS         = 7;     // <-- set correctly for your motor
static const float SUPPLY_VOLTAGE     = 24.0f; // <-- your DC bus voltage
static const float VOLTAGE_LIMIT      = 6.0f;  // Raise this if you need more speed, but start low
static const float VELOCITY_LIMIT     = 40.0f; // rad/s

// Optional: direction if your Hall wiring makes angle/velocity inverted
// Direction::CW or Direction::CCW  (try the other if it spins away during alignment)
static const Direction SENSOR_DIRECTION = Direction::CW;
static const float ZERO_ELEC_ANGLE = 4.19;

// ---------------- PID & LPF controllers ----------------
// Velocity PID
PIDController pid_velocity(0.5, 0.2, 0.0, 1000.0, VOLTAGE_LIMIT);
// Velocity LPF (optional)
LowPassFilter lpf_velocity(0.05);


// ---------------- Objects ----------------
HallSensor sensor(PIN_HALL_A, PIN_HALL_B, PIN_HALL_C, POLE_PAIRS);
BLDCMotor  motor(POLE_PAIRS);
BLDCDriver3PWM driver(PIN_PWM_A, PIN_PWM_B, PIN_PWM_C, PIN_EN_GATE);

// Serial commander to tune target velocity
Commander command(Serial);
float target_velocity = 0.0f;
void doTarget(char* cmd){ command.scalar(&target_velocity, cmd); }
void doPid(char* cmd) { command.pid(&pid_velocity, cmd); }

// --- Required Hall ISRs ---
void doA(){ sensor.handleA(); }
void doB(){ sensor.handleB(); }
void doC(){ sensor.handleC(); }

void print_status_header() {
  Serial.println(F("---- SimpleFOC velocity + Hall + DRV8302 3-PWM ----"));
  Serial.println(F("Commands:"));
  Serial.println(F("  V <val>   -> set target velocity (rad/s), e.g. 'V 5.0'"));
  Serial.println(F("  V?        -> query current target"));
  Serial.println(F("PID tuning (P,I,D,Ramp):"));
  Serial.println(F("  P <val>   -> e.g. 'P 5.0'"));
  Serial.println(F("  I <val>   -> e.g. 'I 10.0'"));
  Serial.println(F("  D <val>   -> e.g. 'D 0.0'"));
  Serial.println(F("  R <val>   -> e.g. 'R 1000.0' (voltage ramp)"));
  Serial.println();
}

void setup() {
  // -------- Serial & pins --------
  Serial.begin(115200);
  delay(300);

  pinMode(PIN_EN_GATE, OUTPUT);
  digitalWrite(PIN_EN_GATE, LOW); // keep driver off until FOC is ready

  pinMode(PIN_NFAULT, INPUT_PULLUP);
  pinMode(PIN_OCTW,   INPUT_PULLUP);

  // -------- Hall sensor --------
  sensor.pullup = Pullup::USE_INTERN;
  sensor.direction = SENSOR_DIRECTION;
  sensor.init();
  sensor.enableInterrupts(doA, doB, doC);

  // -------- Driver (DRV8302 3-PWM) --------
  driver.voltage_power_supply = SUPPLY_VOLTAGE;
  driver.pwm_frequency = 10000;
  driver.init();

  // -------- Motor --------
  motor.linkDriver(&driver);
  motor.linkSensor(&sensor);

  motor.foc_modulation = FOCModulationType::SpaceVectorPWM;
  motor.zero_electric_angle = ZERO_ELEC_ANGLE;

  // Velocity control
  motor.controller = MotionControlType::velocity;
  motor.torque_controller = TorqueControlType::voltage; // still using voltage for torque

  // Link controllers
  motor.PID_velocity = pid_velocity;
  motor.LPF_velocity = lpf_velocity;

  motor.voltage_limit = VOLTAGE_LIMIT;
  motor.velocity_limit = VELOCITY_LIMIT;

  // Monitor
  motor.useMonitoring(Serial);
  motor.monitor_downsample = 100;
  motor.monitor_variables = _MON_TARGET | _MON_VEL | _MON_VOLT_Q;

  // Initialize & align
  motor.init();
  motor.initFOC();

  // Enable driver
  driver.enable();

  // Commander
  command.add('V', doTarget, "target velocity");
  command.add('P', doPid, "P gain");
  command.add('I', doPid, "I gain");
  command.add('D', doPid, "D gain");
  command.add('R', doPid, "Ramp");


  print_status_header();
}

uint32_t lastPrint = 0;

void loop() {
  motor.loopFOC();
  motor.move(target_velocity);
  command.run();

  uint32_t now = millis();
  if (now - lastPrint > 200) {
    lastPrint = now;
    bool fault = (digitalRead(PIN_NFAULT) == LOW);
    bool otw   = (digitalRead(PIN_OCTW)   == LOW);
    Serial.print(F("fault:")); Serial.print(fault ? 1 : 0);
    Serial.print(F("  otw:")); Serial.print(otw ? 1 : 0);
    Serial.print(F("  target:")); Serial.print(target_velocity, 2);
    Serial.print(F("  vel:"));    Serial.print(motor.shaft_velocity, 2);
    Serial.println();
  }
}

/*
===============================
Usage & Tuning Notes
===============================

1) Fill in POLE_PAIRS, SUPPLY_VOLTAGE, and initial PID gains.
2) Open Serial Monitor @115200.
3) Set a target velocity:
     V 5.0
   Reverse:
     V -5.0
4) Tune PID gains for your setup. Start with P and I.
   - P: Proportional gain. Higher = faster response, but can oscillate.
   - I: Integral gain. Eliminates steady-state error.
   - D: Derivative gain. Dampens overshoot (often 0 is fine).
   - Ramp: Voltage ramp limit. Higher = more aggressive acceleration.
5) If motor behaves erratically, check:
   - SENSOR_DIRECTION
   - Phase wire connections
   - Hall sensor wiring
*/
