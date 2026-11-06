/**
 * Marlin 3D Printer Firmware
 * Copyright (c) 2020 MarlinFirmware [https://github.com/MarlinFirmware/Marlin]
 *
 * Based on Sprinter and grbl.
 * Copyright (c) 2011 Camiel Gubbels / Erik van der Zalm
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 *
 */

#include "../gcode.h"
#include "../../module/planner.h"
#include "../../module/motion.h"
#include "../../module/stepper.h"
#include "../../module/settings.h"
#include "../../MarlinCore.h"
#include "../../core/serial.h"
#include "../../HAL/HAL.h"
#include "../../HAL/shared/Delay.h"

/**
 * M400: Finish all moves
 */
void GcodeSuite::M400() {

  planner.synchronize();

}

/**
 * M4000-M4002: needle top-dead-centre (TDC) helpers for the QIDI X-Pro CNC
 *
 *   M4000 [S<ms>] [K<0|1>]  Wait for the TDC switch. With K1 (default) a
 *                           timeout halts the machine instead of letting the
 *                           next XY move run with the needle down.
 *   M4001                   Report TDC state: "TDC:<0|1> PIN:<0|1>".
 *   M4002 [E<max>] [F<feed>] [P<step>] [D<dir>] [S<ms>] [K<0|1>]
 *                           Advance E until TDC triggers, at most E units.
 *                           E defaults to 400, F to TDC_SEEK_FEED (mm/min),
 *                           P to TDC_SEEK_STEP, D to +1, S to 60000 ms.
 *                           A timeout reports TDC:0 by default (K0) so the
 *                           host can pause; K1 halts the firmware.
 *
 * Typical stitch sequence:
 *   M4002 E400 F1200      ; rotate the handwheel until the needle is at TDC
 *   M4000 S10000          ; safety wait (normally returns immediately)
 *   G1 X... Y... F...     ; move the hoop only while the needle is up
 *   G1 E360 F600          ; one stitch
 */

#if PIN_EXISTS(TDC)
  volatile bool tdc_seek_active = false;
  volatile bool tdc_seek_hit = false;
  volatile int32_t tdc_seek_start_steps = 0;
  volatile int32_t tdc_seek_min_steps = 0;
  // Latched when a seek fails. While set, all G0/G1 motion and further seeks
  // are ignored so a jam or slipping clutch cannot grind through the rest of
  // the queued stitches. Clear with M4003.
  volatile bool tdc_fault_latched = false;

  // Continuous needle gate: M4004 queues an E-only wait block and marks the
  // next move as TDC-gated. The ISR lets that move run only if the switch was
  // seen during the wait.
  volatile bool tdc_gate_active = false;
  volatile bool tdc_gate_hit = false;
  volatile bool tdc_gate_failed = false;
  bool tdc_gate_pending = false;
  bool tdc_gate_reported = false;

  // Independent E overlay for the continuous stitch mode. This timer owns the
  // E step pin; the main stepper only handles the gated XY blocks.
  volatile bool stitch_e_active = false;
  volatile bool stitch_e_done = false;
  volatile int32_t stitch_e_remaining = 0;
  volatile uint32_t stitch_e_rate = 0, stitch_e_target_rate = 0, stitch_e_accel = 0,
                    stitch_e_decel_steps = 0, stitch_e_steps_done = 0;
  volatile float stitch_e_total_units = 0;
  bool stitch_e_reported = false;

  // XY gate for continuous stitching. Each TDC edge releases exactly one queued
  // XY block; if no edge arrives, no XY block is released.
  volatile bool stitch_gate_active = false;
  volatile uint16_t stitch_allow_xy = 0, stitch_stitches = 0, stitch_xy_done = 0;
  volatile bool stitch_last_tdc = false;
  volatile uint32_t stitch_rev_ms = 1000, stitch_last_edge_ms = 0;

  void E_Handler() {
    if (!stitch_e_active || !timer_instance[MF_TIMER_E]) return;

    // The main stepper rewrites every DIR pin when an XY block starts. Keep the
    // overlay's E direction asserted here so an XY move cannot reverse it.
    E0_DIR_WRITE(true);
    WRITE(E0_STEP_PIN, HIGH);
    DELAY_NS(3000);
    WRITE(E0_STEP_PIN, LOW);
    ++stitch_e_steps_done;

    if (stitch_e_remaining <= 0) {
      stitch_e_active = false;
      stitch_e_done = true;
      timer_instance[MF_TIMER_E]->pause();
      return;
    }
    --stitch_e_remaining;

    uint32_t interval = 1000000UL / stitch_e_rate;
    const uint32_t delta = stitch_e_accel * interval / 1000000UL;
    if (stitch_e_remaining <= stitch_e_decel_steps) {
      stitch_e_rate = stitch_e_rate > delta + 500 ? stitch_e_rate - delta : 500;
    }
    else if (stitch_e_rate < stitch_e_target_rate) {
      stitch_e_rate = _MIN(stitch_e_target_rate, stitch_e_rate + delta);
    }
    interval = 1000000UL / stitch_e_rate;

    // Do NOT call refresh() here: the update event it generates retriggers the
    // interrupt immediately and turns the E output into a machine-gun burst.
    timer_instance[MF_TIMER_E]->setOverflow(interval, TICK_FORMAT);
  }

  static inline bool tdc_triggered() {
    return READ(TDC_PIN) == (TDC_ENDSTOP_INVERTING ? LOW : HIGH);
  }
#endif

/**
 * M4000: Wait for the TDC switch
 */
void GcodeSuite::M4000() {
  #if PIN_EXISTS(TDC)
    const millis_t timeout = parser.ulongval('S', 10000);
    const bool kill_on_timeout = parser.boolval('K', true);
    const millis_t start = millis();

    while (!tdc_triggered()) {
      if (ELAPSED(millis(), start, timeout)) {
        SERIAL_ECHOLNPGM("TDC:0");
        if (kill_on_timeout) marlin.kill(F("TDC wait timeout"));
        return;
      }
      marlin.idle();
    }

    SERIAL_ECHOLNPGM("TDC:1");
  #else
    SERIAL_ERROR_MSG("TDC_PIN not configured");
  #endif
}

/**
 * M4001: Report the TDC switch state
 */
void GcodeSuite::M4001() {
  #if PIN_EXISTS(TDC)
    SERIAL_ECHOPGM("TDC:");
    SERIAL_ECHO(tdc_triggered() ? 1 : 0);
    SERIAL_ECHOPGM(" PIN:");
    SERIAL_ECHOLN(READ(TDC_PIN));
  #else
    SERIAL_ERROR_MSG("TDC_PIN not configured");
  #endif
}

/**
 * M4002: Seek TDC with one continuous E move, stopped by the stepper ISR
 */
void GcodeSuite::M4002() {
  #if PIN_EXISTS(TDC)
    // A latched fault blocks all seek motion until M4003 clears it. Report the
    // latch (not TDC:0) so queued blocked seeks don't look like new faults.
    if (tdc_fault_latched) {
      SERIAL_ECHOLNPGM("TDC_FAULT:1");
      return;
    }

    const float max_e = _MAX(0.1f, parser.floatval('E', 400.0f));
    // M<min>: always advance at least this far before accepting a TDC hit.
    // The stitch seek uses this to do the half-turn and the seek in one block,
    // so the half-turn can never be aborted by the TDC window it starts in.
    const float min_e = _MAX(0.0f, parser.floatval('M', 0.0f));
    const float total_e = _MAX(max_e, min_e);
    const float feed_mm_min = parser.floatval('F', TDC_SEEK_FEED);
    const float dir = (parser.seenval('D') && parser.value_float() < 0) ? -1.0f : 1.0f;
    const millis_t timeout = parser.ulongval('S', 60000);
    // Do not halt the machine by default: report TDC:0 so the host can pause
    // the job, clear the clutch/thread, and resume. Use K1 for a hard halt.
    const bool kill_on_timeout = parser.boolval('K', false);

    if (min_e <= 0.0f && tdc_triggered()) {
      SERIAL_ECHOLNPGM("TDC:1");
      return;
    }

    const float start_e = motion.position.e;

    // G91 sets the per-axis E mode, which overrides motion.relative_mode.
    // Force E absolute for the seek move, then restore the host mode.
    const bool saved_e_relative = axis_is_relative(E_AXIS);
    set_e_absolute();

    const long target_milli = lroundf((start_e + dir * total_e) * 1000.0f);
    const long abs_milli = labs(target_milli);
    MString<48> cmd;
    cmd.setf_P(PSTR("G1 E%s%ld.%03ld F%u"),
      target_milli < 0 ? "-" : "", abs_milli / 1000, abs_milli % 1000,
      (unsigned int)feed_mm_min
    );

    tdc_seek_hit = false;
    tdc_seek_start_steps = stepper.position(E_AXIS);
    tdc_seek_min_steps = lroundf(min_e / planner.mm_per_step[E_AXIS]);
    tdc_seek_active = true;
    const millis_t start = millis();
    process_subcommands_now(cmd);

    // The stepper ISR samples the switch on every step pulse and aborts the
    // block as soon as TDC triggers. This is one continuous move, not a
    // move-wait-move loop, so it runs at the requested feed rate.
    while (planner.busy()) {
      if (tdc_seek_hit) break;
      if (min_e <= 0.0f && tdc_triggered()) break;
      if (ELAPSED(millis(), start, timeout)) {
        // Drop the whole planner queue: a failed seek means the stitch cannot
        // complete, so nothing queued behind it should run.
        planner.quick_stop();
        break;
      }
      marlin.idle();
    }

    if (!tdc_seek_hit && min_e <= 0.0f && tdc_triggered()) stepper.quick_stop();
    while (planner.busy()) marlin.idle();
    tdc_seek_active = false;

    const bool found = tdc_seek_hit || (min_e <= 0.0f && tdc_triggered());
    tdc_seek_hit = false;

    // Aborting a block leaves the logical E position at the block target.
    // Resync it to the actual stepper position so a short seek does not create
    // a growing logical offset.
    const float actual_e = stepper.position(E_AXIS) * planner.mm_per_step[E_AXIS];
    motion.set_and_sync_e(actual_e);

    if (saved_e_relative) set_e_relative(); else set_e_absolute();

    if (found) {
      SERIAL_ECHOLNPGM("TDC:1");
      return;
    }

    SERIAL_ECHOLNPGM("TDC:0");
    if (kill_on_timeout) {
      marlin.kill(F("TDC seek timeout"));
    }
    else {
      // Stop here and block the queued stitches. The host pauses the job and
      // can clear this with M4003 after the jam/clutch is fixed.
      tdc_fault_latched = true;
      SERIAL_ECHOLNPGM("TDC_FAULT:1");
    }
  #else
    SERIAL_ERROR_MSG("TDC_PIN not configured");
  #endif
}

/**
 * M4004: Continuous needle gate
 *
 * Queues a short E-only wait move and marks the next move as TDC-gated. The
 * stepper ISR ends the wait when the switch closes, then lets the gated move
 * run. If the switch is not seen, the gated move is refused and the fault
 * latch stops the job. E is never stopped at TDC.
 *
 *   M4004 [E<wait units>] [F<feed>]
 */
void GcodeSuite::M4004() {
  #if PIN_EXISTS(TDC)
    if (tdc_fault_latched) {
      SERIAL_ECHOLNPGM("TDC_FAULT:1");
      return;
    }

    const float wait_e = _MAX(0.1f, parser.floatval('E', 60.0f));
    const float feed_mm_min = parser.floatval('F', TDC_SEEK_FEED);
    const bool saved_e_relative = axis_is_relative(E_AXIS);
    set_e_relative();

    const long wait_milli = lroundf(wait_e * 1000.0f);
    MString<48> cmd;
    cmd.setf_P(PSTR("G1 E%s%ld.%03ld F%u"),
      wait_milli < 0 ? "-" : "", labs(wait_milli) / 1000, labs(wait_milli) % 1000,
      (unsigned int)feed_mm_min
    );
    process_subcommands_now(cmd);

    if (saved_e_relative) set_e_relative(); else set_e_absolute();

    tdc_gate_hit = false;
    tdc_gate_failed = false;
    tdc_gate_active = true;
    tdc_gate_pending = true;      // the next move block is the gated XY+E move
  #else
    SERIAL_ERROR_MSG("TDC_PIN not configured");
  #endif
}

/**
 * M4005: Start the independent E overlay (continuous needle test)
 *
 *   M4005 [E<units per stitch>] [S<stitches>] [F<feed>]
 *
 * This is the foundation for continuous stitching: E is stepped by its own
 * timer at a constant/ramped rate, independent of the planner. M4006 stops it.
 */
void GcodeSuite::M4005() {
  #if PIN_EXISTS(TDC)
    if (stitch_e_active) {
      SERIAL_ECHOLNPGM("STITCH:BUSY");
      return;
    }

    const float units = _MAX(0.1f, parser.floatval('E', 250.0f));
    const int16_t count = _MAX(1, parser.intval('S', 1));
    const float feed = _MAX(1.0f, parser.floatval('F', TDC_SEEK_FEED));
    const float steps_per_mm = 1.0f / planner.mm_per_step[E_AXIS];
    const uint32_t total_steps = (uint32_t)(units * count * steps_per_mm + 0.5f);
    const uint32_t target = (uint32_t)((feed / 60.0f) * steps_per_mm + 0.5f);
    const uint32_t accel = (uint32_t)(planner.settings.max_acceleration_mm_per_s2[E_AXIS] * steps_per_mm);

    if (!total_steps || !target || !accel) {
      SERIAL_ERROR_MSG("STITCH: bad parameters");
      return;
    }

    stepper.enable_axis(E_AXIS);
    E0_ENABLE_WRITE(E_ENABLE_ON);           // make sure the E driver is actually on
    E0_DIR_WRITE(true);                     // forward stitch direction
    safe_delay(10);

    HAL_timer_start(MF_TIMER_E, 1000);

    stitch_e_total_units = units * count;
    stitch_e_remaining = total_steps;
    stitch_e_target_rate = target;
    stitch_e_accel = accel;
    stitch_e_rate = _MIN(target, (uint32_t)sqrtf(2.0f * accel));
    stitch_e_decel_steps = (target * target) / (2 * accel);
    if (stitch_e_decel_steps > total_steps / 2) stitch_e_decel_steps = total_steps / 2;
    stitch_e_done = false;
    stitch_e_reported = false;
    stitch_e_steps_done = 0;
    stitch_e_active = true;

    stitch_stitches = count;
    stitch_xy_done = 0;
    stitch_allow_xy = 0;
    stitch_last_tdc = tdc_triggered();
    if (stitch_last_tdc) {
      stitch_allow_xy = 1;
      stitch_xy_done = 1;
    }
    stitch_rev_ms = (uint32_t)(units * steps_per_mm * 1000.0f / target);
    stitch_last_edge_ms = millis();
    stitch_gate_active = true;

    const uint32_t interval = 1000000UL / stitch_e_rate;
    timer_instance[MF_TIMER_E]->setOverflow(interval, TICK_FORMAT);
    timer_instance[MF_TIMER_E]->resume();
    timer_instance[MF_TIMER_E]->refresh();

    SERIAL_ECHOPGM("STITCH:START ");
    SERIAL_ECHO(total_steps);
    SERIAL_ECHOPGM(" steps @ ");
    SERIAL_ECHOLN(target);
  #else
    SERIAL_ERROR_MSG("TDC_PIN not configured");
  #endif
}

/**
 * M4006: Stop the independent E overlay
 */
void GcodeSuite::M4006() {
  #if PIN_EXISTS(TDC)
    stitch_e_active = false;
    stitch_gate_active = false;
    stitch_allow_xy = 0;
    if (timer_instance[MF_TIMER_E]) timer_instance[MF_TIMER_E]->pause();
    SERIAL_ECHOLNPGM("STITCH:STOPPED");
  #else
    SERIAL_ERROR_MSG("TDC_PIN not configured");
  #endif
}

/**
 * M4007: Report the E overlay state
 */
void GcodeSuite::M4007() {
  #if PIN_EXISTS(TDC)
    SERIAL_ECHOPGM("STITCH: active=");
    SERIAL_ECHO(stitch_e_active ? 1 : 0);
    SERIAL_ECHOPGM(" done=");
    SERIAL_ECHO(stitch_e_steps_done);
    SERIAL_ECHOPGM(" remaining=");
    SERIAL_ECHO(stitch_e_remaining);
    SERIAL_ECHOPGM(" rate=");
    SERIAL_ECHO(stitch_e_rate);
    SERIAL_ECHOPGM(" target=");
    SERIAL_ECHO(stitch_e_target_rate);
    SERIAL_ECHOPGM(" gate=");
    SERIAL_ECHO(stitch_gate_active ? 1 : 0);
    SERIAL_ECHOPGM(" xy=");
    SERIAL_ECHO(stitch_xy_done);
    SERIAL_ECHOPGM("/");
    SERIAL_ECHOLN(stitch_stitches);
  #else
    SERIAL_ERROR_MSG("TDC_PIN not configured");
  #endif
}

/**
 * M4003: Clear (or report) the TDC fault latch
 *
 *   M4003      Clear the latch and report TDC_FAULT:0.
 *   M4003 S0   Report the latch state without clearing it.
 */
void GcodeSuite::M4003() {
  #if PIN_EXISTS(TDC)
    if (!parser.seen('S') || parser.value_bool()) {
      tdc_fault_latched = false;
      tdc_gate_active = false;
      tdc_gate_hit = false;
      tdc_gate_failed = false;
      tdc_gate_pending = false;
      tdc_gate_reported = false;
      stitch_e_active = false;
      stitch_gate_active = false;
      stitch_allow_xy = 0;
      if (timer_instance[MF_TIMER_E]) timer_instance[MF_TIMER_E]->pause();
    }
    SERIAL_ECHOPGM("TDC_FAULT:");
    SERIAL_ECHOLN(tdc_fault_latched ? 1 : 0);
  #else
    SERIAL_ERROR_MSG("TDC_PIN not configured");
  #endif
}
