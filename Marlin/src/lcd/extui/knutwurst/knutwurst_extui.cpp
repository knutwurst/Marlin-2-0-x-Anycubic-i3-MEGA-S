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

/**
 * lcd/extui/knutwurst/knutwurst_extui.cpp
 */

#include "../../../inc/MarlinConfigPre.h"

#if ENABLED(ANYCUBIC_TOUCHSCREEN)

#include "anycubic_touchscreen.h"
#include "../ui_api.h"

#include <Arduino.h>    // for the ::tone() call

namespace ExtUI {
  void onStartup()        { AnycubicTouchscreen.onSetup(); }
  void onIdle()           { AnycubicTouchscreen.onCommandScan(); }
  void onPrinterKilled(FSTR_P const error, FSTR_P const component) { AnycubicTouchscreen.onKillTFT(); }

  void onMediaMounted()   { AnycubicTouchscreen.onSDCardStateChange(true); }
  void onMediaError()     { AnycubicTouchscreen.onSDCardError(); }
  void onMediaRemoved()   { AnycubicTouchscreen.onSDCardStateChange(false); }

  void onPlayTone(const uint16_t frequency, const uint16_t duration) {
    TERN_(SPEAKER, ::tone(BEEPER_PIN, frequency, duration));
  }
  void onPrintTimerStarted()  { AnycubicTouchscreen.onPrintTimerStarted(); }
  void onPrintTimerPaused()   { AnycubicTouchscreen.onPrintTimerPaused(); }
  void onPrintTimerStopped()  { AnycubicTouchscreen.onPrintTimerStopped(); }

  void onFilamentRunout(const extruder_t extruder)   { AnycubicTouchscreen.onFilamentRunout(); }
  void onUserConfirmRequired(const char * const msg) { AnycubicTouchscreen.onUserConfirmRequired(msg); }

  // For fancy LCDs include an icon ID, message, and translated button title
  void onUserConfirmRequired(const int, const char * const cstr, FSTR_P const) {
    onUserConfirmRequired(cstr);
  }
  void onUserConfirmRequired(const int, FSTR_P const fstr, FSTR_P const) {
    onUserConfirmRequired(fstr);
  }

  #if HAS_MESH
    void onLevelingStart() {}

    void onLevelingDone() {
      #if ENABLED(KNUTWURST_CHIRON)
        AnycubicTouchscreen.LevelingDone();
      #endif
    }

    void onMeshUpdate(const int8_t xpos, const int8_t ypos, const float zval) {
      // Called when any mesh points are updated
    }

    void onMeshUpdate(const int8_t xpos, const int8_t ypos, probe_state_t state) {
      // Called when any mesh points are updated
    }
  #endif
}

#endif // ANYCUBIC_TOUCHSCREEN
