// SPDX-FileCopyrightText: 2026 MattEdm
// SPDX-License-Identifier: GPL-3.0-or-later
// Debugging tool: spins the motor open loop, with no encoder. Enable with OPEN_LOOP_TEST in main.cpp.
//
// For checking the DRV8311 and the motor wiring without the magnetic encoder fitted. The rotary
// knob changes the speed (1 rad/s a detent, negative turns the other way, 0 stops). The speed,
// VM, the driver's nFAULT and SLEEP lines, the PWM duty read back from the pins and SimpleFOC's own
// phase voltages and duties go to the serial console once a second.
//
// Open loop pushes a fixed voltage round the windings whatever the rotor does, so the motor
// warms up even when it isn't turning. OPEN_LOOP_VOLTS keeps that to about 0.3 A.
//
// First, and again each time the knob is pressed, it checks each phase with the motor held still:
// 1.5 V on one phase with the other two low, measuring the current coming back through phases A
// and B (SOA, SOB; the DRV8311 has no SOC here). A good motor and driver split it evenly, about
// 0.11 A in each return phase; an open phase or a bad joint shows as a missing or lopsided current.
//
// It updates the windings as fast as it can (tens of kHz, like the normal firmware), so the motor
// turns quietly; at 1 kHz it buzzes. The log reports the loop rate.
#include "open_loop_test.h"

#include <math.h>
#include "board_pins.h"
#include "inputs.h"
#include "power.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_simplefoc.h"

static const char *TAG = "open_loop";

#define OPEN_LOOP_VOLTS     3.0f   // phase voltage limit, as the normal firmware (about 0.3 A in 9.6 ohm)
#define OPEN_LOOP_START     5.0f   // rad/s at start, about 0.8 turns a second
#define OPEN_LOOP_MAX       30.0f  // rad/s, either way

static BLDCMotor olMotor = BLDCMotor(7);
static BLDCDriver3PWM olDriver = BLDCDriver3PWM(MOTOR_PWM_A_PIN, MOTOR_PWM_B_PIN, MOTOR_PWM_C_PIN, MOTOR_SLEEP_PIN);

#define CHECK_VOLTS     1.5f   // on the driven phase: about 0.2 A through a good motor
#define CSA_VOLTS_PER_AMP 2.0f
#define PHASE_R_OHMS    4.65f  // one winding (half the 9.3 ohms between two motor wires)

// Mean SOA and SOB over n readings, in volts
static void senseMean(int n, float *a, float *b)
{
  float sa = 0, sb = 0;
  int got = 0;
  for (int i = 0; i < n; i++) {
    float va, vb;
    if (power_read_current_sense(&va, &vb)) {
      sa += va;
      sb += vb;
      got++;
    }
  }
  *a = got ? sa / got : 0;
  *b = got ? sb / got : 0;
}

// Holds CHECK_VOLTS on each phase in turn, the others low, and logs the return currents. A phase
// held low has its low side on all the time, so its sense output is valid throughout.
static void phaseCheck()
{
  float zeroA, zeroB;
  olDriver.setPwm(0, 0, 0);
  vTaskDelay(pdMS_TO_TICKS(100));
  senseMean(400, &zeroA, &zeroB);
  float vm = power_motor_supply_volts();
  float expectHalf = CHECK_VOLTS / (1.5f * PHASE_R_OHMS) / 2;
  ESP_LOGW(TAG, "PHASE CHECK: %.1f V on each phase in turn (VM %.2f V). Zero SOA %.3f SOB %.3f V. "
                "Good: about %.2f A in each return phase", CHECK_VOLTS, vm, zeroA, zeroB, expectHalf);
  float iA[3], iB[3];
  for (int k = 0; k < 3; k++) {
    olDriver.setPwm(k == 0 ? CHECK_VOLTS : 0, k == 1 ? CHECK_VOLTS : 0, k == 2 ? CHECK_VOLTS : 0);
    vTaskDelay(pdMS_TO_TICKS(150));   // let the rotor settle and the current build
    float a, b;
    senseMean(400, &a, &b);
    olDriver.setPwm(0, 0, 0);
    iA[k] = fabsf(a - zeroA) / CSA_VOLTS_PER_AMP;
    iB[k] = fabsf(b - zeroB) / CSA_VOLTS_PER_AMP;
    vTaskDelay(pdMS_TO_TICKS(150));
  }
  ESP_LOGW(TAG, "  drive A: return B %.3f A", iB[0]);
  ESP_LOGW(TAG, "  drive B: return A %.3f A", iA[1]);
  ESP_LOGW(TAG, "  drive C: return A %.3f A, B %.3f A", iA[2], iB[2]);
  // Which phase looks open: its current is missing wherever it is involved
  float low = 0.3f * expectHalf;
  const char *verdict = "all three phases carry current";
  if (iB[0] < low && iA[1] < low && iA[2] < low && iB[2] > low) verdict = "phase A looks OPEN (no current through A)";
  else if (iB[0] < low && iA[1] < low && iB[2] < low && iA[2] > low) verdict = "phase B looks OPEN (no current through B)";
  else if (iA[2] < low && iB[2] < low && iB[0] > low && iA[1] > low) verdict = "phase C looks OPEN (no current through C)";
  else if (iB[0] < low && iA[1] < low && iA[2] < low && iB[2] < low) verdict = "NO current anywhere: driver, VM or the motor connector";
  ESP_LOGW(TAG, "  => %s", verdict);
}

void openLoopTest(void *)
{
  ESP_LOGW(TAG, "OPEN LOOP TEST BUILD: no encoder, link or normal display");

  olDriver.pwm_frequency = 20000;
  olDriver.voltage_power_supply = power_motor_supply_volts();
  olDriver.voltage_limit = 3;
  olDriver.init();
  olMotor.linkDriver(&olDriver);
  olMotor.voltage_limit = OPEN_LOOP_VOLTS;
  olMotor.velocity_limit = OPEN_LOOP_MAX;
  olMotor.controller = MotionControlType::velocity_openloop;
  olMotor.foc_modulation = FOCModulationType::SinePWM;
  olMotor.init();
  olMotor.enable();
  // Let SLEEP be read back (output only after the driver's setup)
  gpio_input_enable(MOTOR_SLEEP_PIN);

  phaseCheck();

  float target = OPEN_LOOP_START;
  uint8_t lastPresses = rotaryButton.presses;
  uint8_t lastCount = rotaryCount;
  int64_t lastLog = esp_timer_get_time();
  uint32_t loops = 0, loopsSinceLog = 0;
  setButtonLight(BUTTON_LIGHT_BLUE);

  for (;;) {
    // Knob: one detent is 1 rad/s
    uint8_t count = rotaryCount;
    int8_t steps = (int8_t)(count - lastCount);
    lastCount = count;
    if (steps != 0) {
      target += steps;
      if (target > OPEN_LOOP_MAX) target = OPEN_LOOP_MAX;
      if (target < -OPEN_LOOP_MAX) target = -OPEN_LOOP_MAX;
    }

    if (rotaryButton.presses != lastPresses) {
      lastPresses = rotaryButton.presses;
      phaseCheck();
    }

    olDriver.voltage_power_supply = power_motor_supply_volts();
    olMotor.move(target);   // works out the open-loop angle and voltage
    olMotor.loopFOC();      // applies them to the windings (move alone sets nothing in SimpleFOC 2.4)

    int64_t t = esp_timer_get_time();
    if (t - lastLog > 1000000) {
      lastLog = t;
      ESP_LOGI(TAG, "speed %.0f rad/s  VM %.2f V  nFAULT %s  SLEEP %d  loop %lu Hz",
               target, power_motor_supply_volts(), gpio_get_level(MOTOR_FAULT_PIN) ? "high" : "LOW (fault)",
               gpio_get_level(MOTOR_SLEEP_PIN), (unsigned long)loopsSinceLog);
      loopsSinceLog = 0;
      ESP_LOGI(TAG, "  foc: status %d enabled %d drvinit %d  Ua %.2f Ub %.2f Uc %.2f  dc %.2f %.2f %.2f",
               (int)olMotor.motor_status, (int)olMotor.enabled, (int)olDriver.initialized,
               olMotor.Ua, olMotor.Ub, olMotor.Uc, olDriver.dc_a, olDriver.dc_b, olDriver.dc_c);
    }
    loopsSinceLog++;
    // sleep one tick every 200 loops so core 1's idle task still gets to run
    if (++loops >= 200) {
      loops = 0;
      vTaskDelay(1);
    }
  }
}
