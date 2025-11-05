/*
  Arduino Load Emulation - FINAL PRODUCTION VERSION
  
  Hardware Configuration:
    - DM AO (0-10V speed) → 10k/10k divider → Arduino A0 (0-5V)
    - Arduino D9 PWM (~31 kHz) → RC filter (1kΩ + 10µF) → Op-amp (gain=2) → LM AI (0-10V)
  
  LM Drive (CU250S-2-DP) Parameters:
    - p1300 = 22 (Torque control WITHOUT encoder)
    - p1500 = 1 (Enable torque control)
    - p2200 = 755 or 755[0] (Torque setpoint from AI0)
    - p0756[0] = 0 (Voltage input 0-10V)
    - p0757[0] = 0.0 (0V = 0 Nm)
    - p0758[0] = 3.0 (10V = 3.0 Nm)
    - p1520 = 3.5 (Upper torque limit)
    - p1521 = -0.5 (Lower torque limit)
    - p0307 = 14.79 Nm (Correct rated motor torque)
  
  DM Drive (G120 CU240E-2-PN) Parameters:
    - p0771 = 0 (Voltage output, NOT mA mode)
    - p0773 = 0.0 (0V at 0 rpm)
    - p0774 = 1420 (10V at 1420 rpm)
    - p0772 = 21 (Output source: r21 actual speed)
  
  Test Matrix:
    - Constant: CT1-CT6 (0.5, 1.0, 1.5, 2.0, 2.5, 3.0 Nm)
    - Linear: L1-L6 (same targets @ 1000 rpm)
    - Quadratic: Q1-Q6 (same targets @ 1000 rpm)
  
  Author: [Your Name]
  Date: October 2025
  Version: 3.0 - Final
*/

// ============================================================================
// PIN DEFINITIONS
// ============================================================================

const int speedPin = A0;    // DM speed input (0-5V after divider)
const int pwmPin   = 9;     // PWM output to RC filter (Timer1)

// ============================================================================
// HARDWARE SCALING CONSTANTS
// ============================================================================

const float maxRPM_DM      = 1420.0;    // DM analog output: 10V = 1420 rpm
const float TmaxNm_LM      = 3.0;       // LM analog input: 10V = 3.0 Nm
const float T_safe_max     = 3.2;       // Soft saturation starts here
const float dividerRatio   = 0.5;       // Voltage divider: 10V → 5V
const float rad_per_rpm    = 0.10472;   // Conversion: 2π/60

// ============================================================================
// LOAD EMULATION MODE SELECTION
// ============================================================================
// Set loadMode for each test series:
// 0 = Constant torque
// 1 = Linear torque (T = T_c + k_v * ω)
// 2 = Quadratic torque (T = k_q * ω²)

int loadMode = 0;  // ← CHANGE THIS: 0, 1, or 2

// ============================================================================
// TEST PARAMETERS - SET ACCORDING TO TEST MATRIX
// ============================================================================

// ────────────────────────────────────────────────────────────────────────────
// MODE 0: CONSTANT TORQUE (CT1-CT6)
// ────────────────────────────────────────────────────────────────────────────
// Torque remains constant regardless of speed
// Test levels: 0.5, 1.0, 1.5, 2.0, 2.5, 3.0 Nm

//float T_constant = 1.2;  // ← SET THIS for each test

// Uncomment ONE line for each test:
// float T_constant = 0.5;  // CT1
// float T_constant = 1.0;  // CT2
// float T_constant = 1.5;  // CT3
 float T_constant = 2.0;  // CT4
// float T_constant = 2.5;  // CT5
// float T_constant = 3.0;  // CT6


// New intermediate values (divide target by 1.7):
//float T_constant = 0.29;  // → 0.5 Nm actual
 //float T_constant = 0.59;  // → 1.0 Nm actual
//float T_constant = 0.88;  // → 1.5 Nm actual
//float T_constant = 1.18;  // → 2.0 Nm actual
// float T_constant = 1.47;  // → 2.5 Nm actual
// float T_constant = 1.76;  // → 3.0 Nm actual

// Already completed (keep for reference):
// float T_constant = 0.5;   // → 0.9 Nm actual ✅
// float T_constant = 1.0;   // → 1.7 Nm actual ✅
// float T_constant = 1.5;   // → 2.55 Nm actual ✅

// ────────────────────────────────────────────────────────────────────────────
// MODE 1: LINEAR TORQUE (L1-L6)
// ────────────────────────────────────────────────────────────────────────────
// T = T_coulomb + k_viscous * ω
// Target torque at 1000 rpm (ω* = 104.72 rad/s)

//float T_coulomb = 0.2;      // Coulomb friction component (keep constant)

// Uncomment ONE line for each test (calculated for 1000 rpm target):
//float k_viscous = 0.002864;  // L1: 0.5 Nm @ 1000 rpm
//float k_viscous = 0.007639;  // L2: 1.0 Nm @ 1000 rpm
//float k_viscous = 0.012414;  // L3: 1.5 Nm @ 1000 rpm
//float k_viscous = 0.017189;  // L4: 2.0 Nm @ 1000 rpm
// float k_viscous = 0.021964;  // L5: 2.5 Nm @ 1000 rpm
//float k_viscous = 0.026738;  // L6: 3.0 Nm @ 1000 rpm


float T_coulomb = 0.118;  // Scaled from 0.2 Nm

// New k_v values (divide by 1.7):
// For 0.5 Nm @ 1000 rpm:
//float k_viscous = 0.001685;  // (0.5/1.7 - 0.118) / 104.72
// For 1.0 Nm @ 1000 rpm:
 //float k_viscous = 0.004494;  // (1.0/1.7 - 0.118) / 104.72
// For 1.5 Nm @ 1000 rpm:
 float k_viscous = 0.007302;  // (1.5/1.7 - 0.118) / 104.72
// For 2.0 Nm @ 1000 rpm:
//float k_viscous = 0.010111;  // (2.0/1.7 - 0.118) / 104.72

// For 2.5 Nm @ 1000 rpm:
// float k_viscous = 0.012920;  // (2.5/1.7 - 0.118) / 104.72

// For 3.0 Nm @ 1000 rpm:
// float k_viscous = 0.015729;  // (3.0/1.7 - 0.118) / 104.72

// Alternative with T_c = 0.3 Nm:
// float T_coulomb = 0.3;
// float k_viscous = 0.001910;  // L1: 0.5 Nm @ 1000 rpm
// float k_viscous = 0.006685;  // L2: 1.0 Nm @ 1000 rpm
// float k_viscous = 0.011459;  // L3: 1.5 Nm @ 1000 rpm
// float k_viscous = 0.016234;  // L4: 2.0 Nm @ 1000 rpm
// float k_viscous = 0.021009;  // L5: 2.5 Nm @ 1000 rpm
// float k_viscous = 0.025784;  // L6: 3.0 Nm @ 1000 rpm

// ────────────────────────────────────────────────────────────────────────────
// MODE 2: QUADRATIC TORQUE (Q1-Q6)
// ────────────────────────────────────────────────────────────────────────────
// T = k_quadratic * ω²
// Target torque at 1000 rpm (ω* = 104.72 rad/s)

//float k_quadratic = 9.119e-05; // ← SET THIS for each test

// Uncomment ONE line for each test (calculated for 1000 rpm target):
//float k_quadratic = 2.559e-05;  // Q1: 0.5 Nm @ 1000 rpm
//float k_quadratic = 9.119e-05;  // Q2: 1.0 Nm @ 1000 rpm
// float k_quadratic = 1.368e-04;  // Q3: 1.5 Nm @ 1000 rpm
// float k_quadratic = 1.824e-04;  // Q4: 2.0 Nm @ 1000 rpm
// float k_quadratic = 2.280e-04;  // Q5: 2.5 Nm @ 1000 rpm
// float k_quadratic = 2.736e-04;  // Q6: 3.0 Nm @ 1000 rpm


// New k_q values (divide by 1.7):
// For 0.5 Nm @ 1000 rpm:
//float k_quadratic = 1.073e-04;  // (0.5 / 1.7) / 104.72²

// For 1.0 Nm @ 1000 rpm:
float k_quadratic = 5.364e-05;  // (1.0 / 1.7) / 104.72²

// For 1.5 Nm @ 1000 rpm:
//float k_quadratic = 8.047e-05;  // (1.5 / 1.7) / 104.72²

// For 2.0 Nm @ 1000 rpm:
//float k_quadratic = 1.073e-04;  // (2.0 / 1.7) / 104.72²

// For 2.5 Nm @ 1000 rpm:
// float k_quadratic = 1.341e-04;  // (2.5 / 1.7) / 104.72²

// For 3.0 Nm @ 1000 rpm:
// float k_quadratic = 1.609e-04;  // (3.0 / 1.7) / 104.72²

// ============================================================================
// CONTROL PARAMETERS
// ============================================================================

// Soft saturation (smooth approach to torque limits)
const float soft_knee = 0.85;        // Start soft limiting at 85% of T_safe_max
const float soft_sharpness = 0.9;    // Sharpness of transition (0.8-0.95)

// Adaptive slew rate (fast settling, smooth approach)
const float slew_rate_fast = 15.0;   // Nm/s when far from target (quick response)
const float slew_rate_slow = 5.0;    // Nm/s when near target (smooth approach)
const float slew_threshold = 0.5;    // Transition threshold (Nm)

// Safety limits
const float deadband_rpm   = 50.0;   // No torque below this speed (startup stability)
const float max_safe_rpm   = 1100.0; // Start derating torque above this speed
const float max_limit_rpm  = 1200.0; // Hard cutoff - zero torque above this

// ============================================================================
// GLOBAL VARIABLES
// ============================================================================

float torque_commanded = 0.0;   // Commanded torque after all calculations
float torque_slewed = 0.0;      // Slew-rate limited torque
uint8_t pwm_duty_prev = 0;      // Previous PWM duty cycle
unsigned long time_prev = 0;    // Previous loop time (ms)

// ============================================================================
// SOFT SATURATION FUNCTION
// ============================================================================

float soft_saturate_exp(float torque_raw, float T_max, float knee_fraction) {
  /*
    Exponential soft saturation - smooth approach to torque limit
    
    Args:
      torque_raw: Raw calculated torque (Nm)
      T_max: Maximum allowed torque (Nm)
      knee_fraction: Where to start soft limiting (0.0-1.0)
    
    Returns:
      Soft-limited torque (Nm)
    
    Behavior:
      - torque < knee: linear (no limiting)
      - torque > knee: exponential approach to T_max
      - Never exceeds T_max
  */
  
  float knee = knee_fraction * T_max;
  
  // No negative torque (unipolar, resistive load only)
  if (torque_raw < 0.0) return 0.0;
  
  // Linear region (below knee)
  if (torque_raw <= knee) return torque_raw;
  
  // Soft limiting region (above knee)
  // Exponential approach: T = knee + (T_max - knee) * (1 - e^(-x))
  float excess = torque_raw - knee;
  float remaining = T_max - knee;
  return knee + remaining * (1.0 - exp(-2.0 * excess / remaining));
}

// Alternative saturation functions (comment/uncomment to try):

/*
float soft_saturate_tanh(float torque_raw, float T_max, float softness) {
  // Hyperbolic tangent - very smooth
  if (torque_raw < 0.0) return 0.0;
  float normalized = torque_raw / (T_max * softness);
  return T_max * tanh(normalized);
}

float soft_saturate_cubic(float torque_raw, float T_max) {
  // Cubic polynomial - fastest computation
  if (torque_raw < 0.0) return 0.0;
  if (torque_raw >= T_max) return T_max;
  float x = torque_raw / T_max;
  return T_max * x * x * (3.0 - 2.0 * x);
}
*/

// ============================================================================
// ADAPTIVE SLEW RATE FUNCTION
// ============================================================================

float get_adaptive_slew_rate(float current, float target) {
  /*
    Calculate adaptive slew rate based on error magnitude
    
    Args:
      current: Current torque value (Nm)
      target: Target torque value (Nm)
    
    Returns:
      Slew rate (Nm/s)
    
    Behavior:
      - Large error: fast slew rate (quick response)
      - Small error: slow slew rate (smooth approach, no overshoot)
      - Smooth transition between fast and slow
  */
  
  float error = fabs(target - current);
  
  if (error > slew_threshold) {
    // Far from target: use fast rate
    return slew_rate_fast;
  } else {
    // Near target: blend between slow and fast based on error
    float blend = error / slew_threshold;  // 0.0 to 1.0
    return slew_rate_slow + (slew_rate_fast - slew_rate_slow) * blend;
  }
}

// ============================================================================
// ARDUINO SETUP
// ============================================================================

void setup() {
  // Configure PWM output pin
  pinMode(pwmPin, OUTPUT);
  
  // Configure Timer1 for high-frequency PWM on D9 (OC1A)
  // Fast PWM, 8-bit mode, no prescaler = ~31.25 kHz
  TCCR1A = 0; 
  TCCR1B = 0;
  TCCR1A |= (1 << WGM10);   // Fast PWM 8-bit mode
  TCCR1B |= (1 << WGM12);   // Fast PWM mode
  TCCR1A |= (1 << COM1A1);  // Non-inverting mode on OC1A (D9)
  TCCR1B |= (1 << CS10);    // No prescaler: 16MHz / 256 = 62.5 kHz / 2 = 31.25 kHz
  
  OCR1A = 0;  // Start with 0% duty = 0V = 0 Nm
  
  time_prev = millis();
  
  // Initialize serial for debugging (optional - comment out for production)
  Serial.begin(115200);
  Serial.println(F("========================================"));
  Serial.println(F("Load Emulation System - FINAL VERSION"));
  Serial.println(F("========================================"));
  Serial.print(F("Load Mode: "));
  switch(loadMode) {
    case 0: Serial.println(F("0 - CONSTANT TORQUE")); break;
    case 1: Serial.println(F("1 - LINEAR TORQUE")); break;
    case 2: Serial.println(F("2 - QUADRATIC TORQUE")); break;
    default: Serial.println(F("INVALID!")); break;
  }
  Serial.print(F("Max Torque: ")); Serial.print(TmaxNm_LM); Serial.println(F(" Nm @ 10V"));
  Serial.print(F("Safe Max: ")); Serial.print(T_safe_max); Serial.println(F(" Nm"));
  Serial.print(F("Soft Knee: ")); Serial.print(soft_knee * 100); Serial.println(F("%"));
  Serial.print(F("Slew Fast: ")); Serial.print(slew_rate_fast); Serial.println(F(" Nm/s"));
  Serial.println(F("========================================"));
  delay(1000);  // Give time to read startup info
}

// ============================================================================
// MAIN CONTROL LOOP
// ============================================================================

void loop() {
  // ──────────────────────────────────────────────────────────────────────────
  // TIMING
  // ──────────────────────────────────────────────────────────────────────────
  
  unsigned long time_now = millis();
  float dt = (time_now - time_prev) / 1000.0;  // Convert to seconds
  if (dt <= 0.001) dt = 0.02;  // Fallback: 50 Hz if timing fails
  time_prev = time_now;
  
  // ──────────────────────────────────────────────────────────────────────────
  // STEP 1: READ SPEED FROM DRIVING MOTOR
  // ──────────────────────────────────────────────────────────────────────────
  
  int adc_raw = analogRead(speedPin);  // 0-1023 (10-bit ADC)
  float voltage_A0 = adc_raw * (5.0 / 1023.0);  // Convert to voltage (0-5V)
  float voltage_DM = voltage_A0 / dividerRatio;  // Scale back to DM output (0-10V)
  
  // Safety clamp
  if (voltage_DM < 0.0) voltage_DM = 0.0;
  if (voltage_DM > 10.0) voltage_DM = 10.0;
  
  // Convert to RPM and rad/s
  float rpm = (voltage_DM / 10.0) * maxRPM_DM;    // 0-1420 rpm
  float omega = rpm * rad_per_rpm;                 // rad/s
  
  // ──────────────────────────────────────────────────────────────────────────
  // STEP 2: CALCULATE LOAD TORQUE (RAW)
  // ──────────────────────────────────────────────────────────────────────────
  
  float torque_raw = 0.0;
  
  switch(loadMode) {
    
    case 0:  // CONSTANT TORQUE
      // T = T_constant (independent of speed)
      torque_raw = T_constant;
      break;
    
    case 1:  // LINEAR TORQUE
      // T = T_coulomb + k_viscous * ω
      torque_raw = T_coulomb + k_viscous * omega;
      if (torque_raw < 0.0) torque_raw = 0.0;  // No negative torque
      break;
    
    case 2:  // QUADRATIC TORQUE
      // T = k_quadratic * ω²
      torque_raw = k_quadratic * omega * omega;
      break;
    
    default:
      // Invalid mode - output zero torque
      torque_raw = 0.0;
      break;
  }
  
  // ──────────────────────────────────────────────────────────────────────────
  // STEP 3: APPLY SOFT SATURATION
  // ──────────────────────────────────────────────────────────────────────────
  
  float torque_saturated = soft_saturate_exp(torque_raw, T_safe_max, soft_knee);
  
  // ──────────────────────────────────────────────────────────────────────────
  // STEP 4: APPLY SAFETY LIMITS
  // ──────────────────────────────────────────────────────────────────────────
  
  // Deadband: No torque at very low speeds (prevents startup instability)
  if (rpm < deadband_rpm) {
    torque_saturated = 0.0;
  }
  
  // Speed derating: Gradually reduce torque as speed approaches synchronous
  if (rpm > max_safe_rpm && rpm <= max_limit_rpm) {
    float derating_factor = (max_limit_rpm - rpm) / (max_limit_rpm - max_safe_rpm);
    if (derating_factor < 0.0) derating_factor = 0.0;
    if (derating_factor > 1.0) derating_factor = 1.0;
    torque_saturated *= derating_factor;
  }
  
  // Hard cutoff: Zero torque above absolute limit
  if (rpm > max_limit_rpm) {
    torque_saturated = 0.0;
  }
  
  // Final clamp to drive capability
  if (torque_saturated > TmaxNm_LM) torque_saturated = TmaxNm_LM;
  if (torque_saturated < 0.0) torque_saturated = 0.0;
  
  torque_commanded = torque_saturated;
  
  // ──────────────────────────────────────────────────────────────────────────
  // STEP 5: ADAPTIVE SLEW RATE LIMITING
  // ──────────────────────────────────────────────────────────────────────────
  
  float slew_rate_current = get_adaptive_slew_rate(torque_slewed, torque_commanded);
  float max_step = slew_rate_current * dt;  // Maximum allowed change this loop
  
  float delta = torque_commanded - torque_slewed;
  
  // Limit change rate
  if (delta > max_step) delta = max_step;
  if (delta < -max_step) delta = -max_step;
  
  torque_slewed += delta;
  
  // ──────────────────────────────────────────────────────────────────────────
  // STEP 6: CONVERT TORQUE TO PWM DUTY CYCLE
  // ──────────────────────────────────────────────────────────────────────────
  
  // Map 0-TmaxNm to 0-255 PWM duty
  // After RC filter and op-amp: 0-255 duty → 0-5V → 0-10V at LM input
  float duty_normalized = torque_slewed / TmaxNm_LM;  // 0.0 to 1.0
  if (duty_normalized < 0.0) duty_normalized = 0.0;
  if (duty_normalized > 1.0) duty_normalized = 1.0;
  
  uint8_t pwm_duty = (uint8_t)(duty_normalized * 255.0 + 0.5);  // Round to nearest
  
  // Optional: Additional PWM smoothing (helps with very slow RC filters)
  int duty_delta = (int)pwm_duty - (int)pwm_duty_prev;
  int max_duty_step = (int)(30 * dt + 1);  // ~30 duty steps per second max
  
  if (duty_delta > max_duty_step) duty_delta = max_duty_step;
  if (duty_delta < -max_duty_step) duty_delta = -max_duty_step;
  
  pwm_duty = pwm_duty_prev + duty_delta;
  pwm_duty_prev = pwm_duty;
  
  // ──────────────────────────────────────────────────────────────────────────
  // STEP 7: OUTPUT PWM
  // ──────────────────────────────────────────────────────────────────────────
  
  OCR1A = pwm_duty;  // Set Timer1 compare value (PWM duty cycle)
  
  // ──────────────────────────────────────────────────────────────────────────
  // STEP 8: DEBUG OUTPUT (OPTIONAL)
  // ──────────────────────────────────────────────────────────────────────────
  
  // Uncomment for serial debug output (prints every 250ms)
  // WARNING: Serial print slows down loop! Comment out for production testing.
  
  static unsigned long print_timer = 0;
  if (millis() - print_timer > 250) {
    // Calculate output voltage for display
    float output_voltage = (pwm_duty / 255.0) * 5.0 * 2.0;  // PWM → RC → Op-amp(×2)
    
    Serial.print(F("RPM: "));
    Serial.print(rpm, 1);
    Serial.print(F(" | ω: "));
    Serial.print(omega, 2);
    Serial.print(F(" rad/s | T_raw: "));
    Serial.print(torque_raw, 3);
    Serial.print(F(" | T_cmd: "));
    Serial.print(torque_commanded, 3);
    Serial.print(F(" | T_out: "));
    Serial.print(torque_slewed, 3);
    Serial.print(F(" Nm | V_out: "));
    Serial.print(output_voltage, 2);
    Serial.print(F("V | PWM: "));
    Serial.print(pwm_duty);
    Serial.print(F(" | Slew: "));
    Serial.print(slew_rate_current, 1);
    Serial.println(F(" Nm/s"));
    
    print_timer = millis();
  }
  
}

// ============================================================================
// END OF CODE
// ============================================================================

/*
  USAGE INSTRUCTIONS:
  
  1. Set loadMode (0, 1, or 2) for load type
  2. Set appropriate parameters:
     - Mode 0: T_constant
     - Mode 1: T_coulomb, k_viscous
     - Mode 2: k_quadratic
  3. Upload to Arduino
  4. Set DM to desired speed (210, 405, 600, 810, or 1005 rpm)
  5. Start STARTER trace recording on both drives
  6. Record for 30-40 seconds
  7. Save trace files with naming: <behaviour><torque>nm<speed>rpm.xlsx
  8. Repeat for all speed points
  9. Change parameters and repeat for next test configuration
  
  FILE NAMING EXAMPLES:
    - const1.0nm210rpm.xlsx
    - linear1.5nm600rpm.xlsx
    - quad2.0nm1005rpm.xlsx
  
  TROUBLESHOOTING:
    - If torque too low: Check LM p0758[0] = 3.0, verify op-amp output
    - If torque noisy: Increase RC filter capacitor, add p0755[0] smoothing
    - If slow response: Increase slew_rate_fast
    - If overshoot: Decrease slew_rate_fast, increase slew_rate_slow
    - If overspeed: Check max_safe_rpm and max_limit_rpm settings
  
  Version History:
    v1.0 - Initial implementation with bipolar torque
    v2.0 - Fixed to unipolar, corrected sign convention
    v3.0 - Final version with soft saturation, adaptive slew, full test matrix
*/