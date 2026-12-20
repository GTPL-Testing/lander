#include <Arduino.h>
#include "HX711.h"

// ---------------------------------------------------------------------------------------------
// Build role. One source, two boards:
//   USE_LOADCELL 0  relay (actuation) board: valves, igniter, DAQ sync
//   USE_LOADCELL 1  HX711 load-cell board
// Arduino IDE: edit the default below before uploading to each board.
// arduino-cli:  --build-property "build.extra_flags=-DUSE_LOADCELL=1"   (and -DSTAND_DEBUG=1)
// STAND_DEBUG 1 echoes "command received", "Opening OMV", ... on every command. Off by default:
// gs-stand ignores those lines but they cost serial time during a sequence.
// ---------------------------------------------------------------------------------------------
#ifndef USE_LOADCELL
#define USE_LOADCELL 0
#endif
#ifndef STAND_DEBUG
#define STAND_DEBUG 0
#endif

// Relay board pins. Polarity (what the pin level means for the valve):
//   OVENT, PUVENT:  HIGH == closed, LOW == open (normally-open vents)
//   PUISO:          HIGH == closed, LOW == open, since 2026-11-05 (commit a5268da)
//   everything else HIGH == open,  LOW == closed
// So with the pin LOW (Arduino unpowered or in reset) OVENT, PUVENT and PUISO are OPEN.
const int OMV = 2;
const int OVENT = 3;
const int PUISO = 9;
const int IGV = 7;
const int OFILL = 10;
const int LFVENT = 11;
const int PUFILL = 8;
const int OISO_OPEN = 4;
const int OISO_CLOSE = 5;
const int PUMV = 12;  
const int PUVENT = 6;
// Igniter. Was pin 13, which the bootloader blinks on every reset (opening the serial port
// resets the board), so the igniter relay could pulse during a reconnect. A1 is unused.
// !! The stand wiring must move from D13 to A1 before this sketch is flashed.
const int KABOOM = A1;
const int SYNC = A0;

// Loadcell Arduino
const int ENGINE_LDCL_DOUT = 2;
const int ENGINE_LDCL_SCK = 3;
const int NITROUS_LDCL_DOUT = 4;
const int NITROUS_LDCL_SCK = 5;
const int RCS_LDCL_DOUT = 6;
const int RCS_LDCL_SCK = 7;
 
bool engine_loadcell_send = false;
bool nitrous_loadcell_send = false;
bool rcs_loadcell_send = false;
const bool debug = STAND_DEBUG;

HX711 engine_loadcell;
HX711 nitrous_loadcell;
HX711 rcs_loadcell;

enum Devices {
  NONE,
  SHUTDOWN,
  RESET,
  OMV_DEVICE,
  OVENT_DEVICE,
  ENGINE_LDCL_DEVICE,
  NITROUS_LDCL_DEVICE,
  RCS_LDCL_DEVICE,
  PUISO_DEVICE,
  IGV_DEVICE,
  OFILL_DEVICE,
  LFVENT_DEVICE,
  PUFILL_DEVICE,
  OISO_DEVICE,
  PUMV_DEVICE,
  PUVENT_DEVICE,
  KABOOM_DEVICE,
  SYNC_DEVICE,
};

struct Command {
  Devices device;
  String action;
};

enum ProcedureType {
  COLDFLOW,
  HOTFIRE,
};

struct Procedure {
  ProcedureType procedure;
};

Procedure proc;

void setup() {
  if (!USE_LOADCELL) {
    // Latch the boot levels before the pins become outputs, so no output glitches to the
    // wrong level between pinMode() and the first digitalWrite() (PUISO would open).
    proc.procedure = COLDFLOW;
    setup_starting_states(proc);
    pinMode(OMV, OUTPUT);
    pinMode(OVENT, OUTPUT);
    pinMode(PUISO, OUTPUT);
    pinMode(IGV, OUTPUT);
    pinMode(OFILL, OUTPUT);
    pinMode(LFVENT, OUTPUT);
    pinMode(PUFILL, OUTPUT);
    pinMode(OISO_OPEN, OUTPUT);
    pinMode(OISO_CLOSE, OUTPUT);
    pinMode(PUMV, OUTPUT);
    pinMode(PUVENT, OUTPUT);
    pinMode(KABOOM, OUTPUT);
    pinMode(SYNC, OUTPUT);
  } else {
    pinMode(ENGINE_LDCL_DOUT, OUTPUT);
    pinMode(ENGINE_LDCL_SCK, OUTPUT);
    pinMode(NITROUS_LDCL_DOUT, OUTPUT);
    pinMode(NITROUS_LDCL_SCK, OUTPUT);
    pinMode(RCS_LDCL_DOUT, OUTPUT);
    pinMode(RCS_LDCL_SCK, OUTPUT);
  }
  
  
  
  Serial.begin(115200);
  Serial.setTimeout(10);
  while (!Serial) { ; }
  
  Serial.println("connected");
}

void setup_starting_states(Procedure &proc) {
  switch (proc.procedure) { 
    case HOTFIRE:
      digitalWrite(OMV, LOW);
      digitalWrite(PUISO, HIGH);
      digitalWrite(IGV, LOW);
      digitalWrite(OFILL, LOW);
      digitalWrite(LFVENT, LOW);
      digitalWrite(PUFILL, LOW);
      digitalWrite(OISO_CLOSE, HIGH);
      digitalWrite(OISO_OPEN, LOW);
      digitalWrite(PUMV, LOW);
      digitalWrite(KABOOM, LOW);
      digitalWrite(OVENT, HIGH);
      digitalWrite(PUVENT, HIGH);
      digitalWrite(SYNC, LOW);
    break;

    case COLDFLOW:
      digitalWrite(OMV, LOW);
      digitalWrite(PUISO, HIGH);
      digitalWrite(IGV, LOW);
      digitalWrite(OFILL, LOW);
      digitalWrite(LFVENT, LOW);
      digitalWrite(PUFILL, LOW);
      digitalWrite(OISO_CLOSE, HIGH);
      digitalWrite(OISO_OPEN, LOW);
      digitalWrite(PUMV, LOW);
      digitalWrite(KABOOM, LOW);
      digitalWrite(OVENT, HIGH);
      digitalWrite(PUVENT, HIGH);
      digitalWrite(SYNC, LOW);
    break;
  }
}

// Commands are "<device> <action>\n". gs-stand terminates every command with '\n'; an
// unterminated command (older scripts) still ends after Serial.setTimeout(10) ms of silence.
// One command per call: anything queued behind it is read on the next loop, not discarded.
void parse_command(Command &command) {
  command.device = NONE;
  command.action = "none";
  if (Serial.available() != 0) {
    String input = Serial.readStringUntil('\n');
    input.trim();
    if (input.length() == 0) {
      return;
    }
    int space_index = input.indexOf(' ');

    if (debug) {
      Serial.println("command received");
    }
    
    String temp_device = input.substring(0, space_index);

    if (!USE_LOADCELL) {
      // if else for string to enum
      if (temp_device.equals("omv")) {
        command.device = OMV_DEVICE;
      } else if (temp_device.equals("ovent")) {
        command.device = OVENT_DEVICE;
      } else if (temp_device.equals("puiso")) {
        command.device = PUISO_DEVICE;
      } else if (temp_device.equals("igv")) {
        command.device = IGV_DEVICE;
      } else if (temp_device.equals("ofill")) {
        command.device = OFILL_DEVICE;
      } else if (temp_device.equals("lfvent")) {
        command.device = LFVENT_DEVICE;
      } else if (temp_device.equals("pufill")) {
        command.device = PUFILL_DEVICE;
      } else if (temp_device.equals("oiso")) {
        command.device = OISO_DEVICE;
      } else if (temp_device.equals("pumv")) {
        command.device = PUMV_DEVICE;
      } else if (temp_device.equals("puvent")) {
        command.device = PUVENT_DEVICE;
      } else if (temp_device.equals("shutdown")) {
        command.device = SHUTDOWN;
      } else if (temp_device.equals("kaboom")) {
        command.device = KABOOM_DEVICE;
      } else if (temp_device.equals("sync")) {
        command.device = SYNC_DEVICE;
      } else if (temp_device.equals("reset")) {
        command.device = RESET;
      } else {
        command.device = NONE;
      }
    } else {
      if (temp_device.equals("engine")) {
        command.device = ENGINE_LDCL_DEVICE;
      } else if (temp_device.equals("nitrous")) {
        command.device = NITROUS_LDCL_DEVICE;
      } else if (temp_device.equals("rcs")) {
        command.device = RCS_LDCL_DEVICE;
      } else {
        command.device = NONE;
      }
    }

    
    command.action = space_index < 0 ? String("") : input.substring(space_index + 1);
    command.action.trim();
  }
}

void setup_loadcell(HX711 &loadcell, String name, const int dout_pin, const int sck_pin, float scale) {
  loadcell.begin(dout_pin, sck_pin);
  loadcell.set_scale(scale);
  loadcell.tare();
  while (!loadcell.is_ready()) { ; }
  String base = "";
  const char* message = " loadcell ready";
  String full_message = base + name + message;
  Serial.println(full_message);
}

String get_loadcell_units(HX711 &loadcell, String name) {
  String message = name;
  message += ":";
  message += loadcell.get_units();

  return message;
}

// Logical output state for the RCS CLI. This reports the Arduino pin level
// after applying this sketch's valve polarity; it is not position feedback.
// Keep the older "<NAME> is <0|1>" status replies for gs-stand and legacy code.
void report_valve_state(const char* name, int pin, int open_level) {
  Serial.print("VALVE ");
  Serial.print(name);
  Serial.print(" ");
  Serial.println(digitalRead(pin) == open_level ? "open" : "closed");
}

void loop() {
  Command command;
  parse_command(command);

  // Polarity: see the pin list at the top (OVENT, PUVENT, PUISO are LOW == open).
  switch (command.device) {
    case NONE:
      break;
    
    case SHUTDOWN:
      if (command.action.equals("begin")) {
        if (debug) {
          Serial.println("Beginning shutdown procedure");
        }
        digitalWrite(OFILL, LOW);
        digitalWrite(IGV, LOW);
      }
      break;

    case RESET:
      if (command.action.equals("all")) {
        // The full safe state, the same as gs-stand's safing list: igniter and DAQ sync off,
        // feed and pressurant valves closed, OISO driven closed, all three vents OPEN.
        if (debug) {
          Serial.println("Resetting all to the safe state");
        }
        digitalWrite(KABOOM, LOW);
        digitalWrite(OMV, LOW);
        digitalWrite(PUISO, HIGH);   // closed (inverted since 2026-11-05)
        digitalWrite(IGV, LOW);
        digitalWrite(OFILL, LOW);
        digitalWrite(PUFILL, LOW);
        digitalWrite(OISO_CLOSE, HIGH);
        digitalWrite(OISO_OPEN, LOW);
        digitalWrite(PUMV, LOW);
        digitalWrite(SYNC, LOW);
        digitalWrite(OVENT, LOW);    // open
        digitalWrite(PUVENT, LOW);   // open
        digitalWrite(LFVENT, HIGH);  // open
      } else if (command.action.equals("default")) {
        setup_starting_states(proc);
      }
      break;

    case OMV_DEVICE:
      if (command.action.equals("open")) {
        if (debug) {
          Serial.println("Opening OMV");
        }
        digitalWrite(OMV, HIGH);
      } else if (command.action.equals("close")) {
        if (debug) {
          Serial.println("Closing OMV");
        }
        digitalWrite(OMV, LOW);
      } else if (command.action.equals("status")) {
        int omv_state = digitalRead(OMV);
        String omv_message = "OMV is " + String(omv_state);
        Serial.println(omv_message);
      } else if (command.action.equals("state")) {
        report_valve_state("omv", OMV, HIGH);
      }
      break;
      
    case OVENT_DEVICE:
      if (command.action.equals("open")) {
        if (debug) {
          Serial.println("Opening OVENT");
        }
        digitalWrite(OVENT, LOW);
      } else if (command.action.equals("close")) {
        if (debug) {
          Serial.println("Closing OVENT");
        }
        digitalWrite(OVENT, HIGH);
      } else if (command.action.equals("status")) {
        int ovent_state = digitalRead(OVENT);
        String ovent_message = "OVENT is " + String(ovent_state);
        Serial.println(ovent_message);
      } else if (command.action.equals("state")) {
        report_valve_state("ovent", OVENT, LOW);
      }
      break;
     
    case ENGINE_LDCL_DEVICE:
      if (command.action.equals("setup")) { 
        if (debug) {
          Serial.println("Setting up engine loadcell");
        }
        setup_loadcell(engine_loadcell, "engine", ENGINE_LDCL_DOUT, ENGINE_LDCL_SCK, 1300);
      } else if (command.action.equals("begin")) {
        if (debug) {
          Serial.println("Beginning engine loadcell data");
        }
        engine_loadcell_send = true;
      } else if (command.action.equals("end")) {
        if (debug) {
          Serial.println("Ending engine loadcell data");
        }
        engine_loadcell_send = false;      
      } else if (command.action.equals("read")) {
//        Serial.println("Loadcell read placeholder");
        Serial.println(engine_loadcell.get_units(10));
      }
      break;
     
    case NITROUS_LDCL_DEVICE:
      if (command.action.equals("setup")) { 
        if (debug) {
          Serial.println("Setting up nitrous loadcell");
        }
        setup_loadcell(nitrous_loadcell, "nitrous", NITROUS_LDCL_DOUT, NITROUS_LDCL_SCK, 2120);
      } else if (command.action.equals("begin")) {
        if (debug) {
          Serial.println("Beginning nitrous loadcell data");
        }
        nitrous_loadcell_send = true;
      } else if (command.action.equals("end")) {
        if (debug) {
          Serial.println("Ending nitrous loadcell data");
        }
        nitrous_loadcell_send = false;
      } else if (command.action.equals("read")) {
//        Serial.println("Loadcell read placeholder");
        Serial.println(nitrous_loadcell.get_units(10));
      }
      break;
     
    case RCS_LDCL_DEVICE:
      if (command.action.equals("setup")) { 
        if (debug) {
          Serial.println("Setting up rcs loadcell");
        }
        setup_loadcell(rcs_loadcell, "rcs", RCS_LDCL_DOUT, RCS_LDCL_SCK, 7550);
      } else if (command.action.equals("begin")) {
        if (debug) {
          Serial.println("Beginning rcs loadcell data");
        }
        rcs_loadcell_send = true;
      } else if (command.action.equals("end")) {
        if (debug) {
          Serial.println("Ending rcs loadcell data");
        }
        rcs_loadcell_send = false;
      } else if (command.action.equals("read")) {
//        Serial.println("Loadcell read placeholder");
        Serial.println(rcs_loadcell.get_units(10));
      }
      break;

     case PUISO_DEVICE:
      if (command.action.equals("open")) {
        if (debug) {
          Serial.println("Opening PUISO");
        }
        digitalWrite(PUISO, LOW);
      } else if (command.action.equals("close")) {
        if (debug) {
          Serial.println("Closing PUISO");
        }
        digitalWrite(PUISO, HIGH);
      } else if (command.action.equals("status")) {
        // Raw pin level, like every "<NAME> is N" reply. For PUISO 1 means CLOSED.
        int puiso_state = digitalRead(PUISO);
        String puiso_message = "PUISO is " + String(puiso_state);
        Serial.println(puiso_message);
      } else if (command.action.equals("state")) {
        report_valve_state("puiso", PUISO, LOW);  // LOW == open since 2026-11-05
      }
      break;

     case IGV_DEVICE:
      if (command.action.equals("open")) {
        if (debug) {
          Serial.println("Opening IGV");
        }
        digitalWrite(IGV, HIGH);
      } else if (command.action.equals("close")) {
        if (debug) {
          Serial.println("Closing IGV");
        }
        digitalWrite(IGV, LOW);
      } else if (command.action.equals("status")) {
        int igv_state = digitalRead(IGV);
        String igv_message = "IGV is " + String(igv_state);
        Serial.println(igv_message);
      } else if (command.action.equals("state")) {
        report_valve_state("igv", IGV, HIGH);
      }
      break;

     case OFILL_DEVICE:
      if (command.action.equals("open")) {
        if (debug) {
          Serial.println("Opening OFILL");
        }
        digitalWrite(OFILL, HIGH);
      } else if (command.action.equals("close")) {
        if (debug) {
          Serial.println("Closing OFILL");
        }
        digitalWrite(OFILL, LOW);
      } else if (command.action.equals("status")) {
        int ofill_state = digitalRead(OFILL);
        String ofill_message = "OFILL is " + String(ofill_state);
        Serial.println(ofill_message);
      } else if (command.action.equals("state")) {
        report_valve_state("ofill", OFILL, HIGH);
      }
      break;

     case LFVENT_DEVICE:
      if (command.action.equals("open")) {
        if (debug) {
          Serial.println("Opening LFVENT");
        }
        digitalWrite(LFVENT, HIGH);
      } else if (command.action.equals("close")) {
        if (debug) {
          Serial.println("Closing LFVENT");
        }
        digitalWrite(LFVENT, LOW);
      } else if (command.action.equals("status")) {
        int lfvent_state = digitalRead(LFVENT);
        String lfvent_message = "LFVENT is " + String(lfvent_state);
        Serial.println(lfvent_message);
      } else if (command.action.equals("state")) {
        report_valve_state("lfvent", LFVENT, HIGH);
      }
      break;

     case PUFILL_DEVICE:
      if (command.action.equals("open")) {
        if (debug) {
          Serial.println("Opening PUFILL");
        }
        digitalWrite(PUFILL, HIGH);
      } else if (command.action.equals("close")) {
        if (debug) {
          Serial.println("Closing PUFILL");
        }
        digitalWrite(PUFILL, LOW);
      } else if (command.action.equals("status")) {
        int pufill_state = digitalRead(PUFILL);
        String pufill_message = "PUFILL is " + String(pufill_state);
        Serial.println(pufill_message);
      } else if (command.action.equals("state")) {
        report_valve_state("pufill", PUFILL, HIGH);
      }
      break;

     case OISO_DEVICE:
      if (command.action.equals("open")) {
        if (debug) {
          Serial.println("Opening OISO");
        }
        digitalWrite(OISO_OPEN, HIGH);
        digitalWrite(OISO_CLOSE, LOW);
      } else if (command.action.equals("close")) {
        if (debug) {
          Serial.println("Closing OISO");
        }
        digitalWrite(OISO_OPEN, LOW);
        digitalWrite(OISO_CLOSE, HIGH);
      } else if (command.action.equals("status")) {
        int oiso_open_state = digitalRead(OISO_OPEN);
        int oiso_close_state = digitalRead(OISO_CLOSE);
        String oiso_message = "OISO_OPEN is " + String(oiso_open_state) + "\nOISO_CLOSE is " + String(oiso_close_state);
        Serial.println(oiso_message);
      }
      break;

     case PUMV_DEVICE:
      if (command.action.equals("open")) {
        if (debug) {
          Serial.println("Opening PUMV");
        }
        digitalWrite(PUMV, HIGH);
      } else if (command.action.equals("close")) {
        if (debug) {
          Serial.println("Closing PUMV");
        }
        digitalWrite(PUMV, LOW);
      } else if (command.action.equals("status")) {
        int pumv_state = digitalRead(PUMV);
        String pumv_message = "PUMV is " + String(pumv_state);
        Serial.println(pumv_message);
      } else if (command.action.equals("state")) {
        report_valve_state("pumv", PUMV, HIGH);
      }
      break;

     case PUVENT_DEVICE:
      if (command.action.equals("open")) {
        if (debug) {
          Serial.println("Opening PUVENT");
        }
        digitalWrite(PUVENT, LOW);
      } else if (command.action.equals("close")) {
        if (debug) {
          Serial.println("Closing PUVENT");
        }
        digitalWrite(PUVENT, HIGH);
      } else if (command.action.equals("status")) {
        int puvent_state = digitalRead(PUVENT);
        String puvent_message = "PUVENT is " + String(puvent_state);
        Serial.println(puvent_message);
      } else if (command.action.equals("state")) {
        report_valve_state("puvent", PUVENT, LOW);
      }
      break;

     case KABOOM_DEVICE:
      if (command.action.equals("start")) {
        if (debug) {
          Serial.println("Starting KABOOM");
        }
        digitalWrite(KABOOM, HIGH);
      } else if (command.action.equals("end")) {
        if (debug) {
          Serial.println("Ending KABOOM");
        }
        digitalWrite(KABOOM, LOW);
      } else if (command.action.equals("status")) {
        int kaboom_state = digitalRead(KABOOM);
        String kaboom_message = "KABOOM is " + String(kaboom_state);
        Serial.println(kaboom_message);
      }
      break;

     case SYNC_DEVICE:
      if (command.action.equals("high")) {
        if (debug) {
          Serial.println("Setting SYNC to HIGH");
        }
        digitalWrite(SYNC, HIGH);
      } else if (command.action.equals("low")) {
        if (debug) {
          Serial.println("Setting SYNC to LOW");
        }
        digitalWrite(SYNC, LOW);
      } else if (command.action.equals("status")) {
        int sync_state = digitalRead(SYNC);
        String sync_message = "SYNC is " + String(sync_state);
        Serial.println(sync_message);
      }
      break;

     default:
      break;
  }

  if (engine_loadcell_send || nitrous_loadcell_send || rcs_loadcell_send) {
    String loadcell_message = "";
    if (engine_loadcell_send) {
      loadcell_message += get_loadcell_units(engine_loadcell, "engine");
      loadcell_message += " ";
    }
    if (nitrous_loadcell_send) {
      loadcell_message += get_loadcell_units(nitrous_loadcell, "nitrous");
      loadcell_message += " ";
    }
    if (rcs_loadcell_send) {
      loadcell_message += get_loadcell_units(rcs_loadcell, "rcs");
      loadcell_message += " ";
    }
    loadcell_message.trim();
    Serial.println(loadcell_message);
  }

//  if (engine_loadcell_send && nitrous_loadcell_send) {
//    String loadcell_message = get_loadcell_units(engine_loadcell, "engine");
//    loadcell_message += " ";
//    loadcell_message += get_loadcell_units(nitrous_loadcell, "nitrous");
//    Serial.println(loadcell_message);
//  } else if (engine_loadcell_send) {
//    String loadcell_message = get_loadcell_units(engine_loadcell, "engine");
//    Serial.println(loadcell_message);
////      Serial.println(1234);
//  } else if (nitrous_loadcell_send) {
//    String loadcell_message = get_loadcell_units(nitrous_loadcell, "nitrous");
//    Serial.println(loadcell_message);
////      Serial.println(1234);
//  }
}
