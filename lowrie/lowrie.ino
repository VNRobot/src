/*
Walking Robot Lowrie
Licensed GNU GPLv3 by VN ROBOT INC 2023
Arduino nano
Main file
*/

#include <EEPROM.h>
#include <Servo.h>

// low hight in mm. upper arm is horizontal
#define SERVO_HIGHT_LOW               60
// normal hight
#define SERVO_HIGHT_DEFAULT           70
// maximal hight
#define SERVO_HIGHT_MAX               80
// robot size devider
#define MAIN_ROBOT_SIZE_DEVIDER       1
// step size mm
#define WALK_SHIFT_MAX                66
// lift value mm
#define LIFT_DEFAULT                  20
// maximal speed
#define PATH_MAX_SPEED                2

// pin numbers for servo motors
enum dPinsServo {
  FL1_MOTOR = 6,
  FL2_MOTOR = 7,
  FR1_MOTOR = 8,
  FR2_MOTOR = 9,
  RL1_MOTOR = 10,
  RL2_MOTOR = 11,
  RR1_MOTOR = 12,
  RR2_MOTOR = 13
};
// input state
enum inState {
  IN_OBSTACLE_FRONT,
  IN_OBSTACLE_FRONTLEFT,
  IN_OBSTACLE_FRONTRIGHT,
  IN_OBSTACLE_LEFT,
  IN_OBSTACLE_RIGHT,
  IN_FAR_OBSTACLE_FRONT,
  IN_FAR_OBSTACLE_LEFT,
  IN_FAR_OBSTACLE_RIGHT,
  IN_NORMAL             
};
// input extra state
enum exState {
  EX_STEP_UP_SMALL,
  EX_STEP_UP_BIG,
  EX_STEP_DOWN_SMALL,
  EX_STEP_DOWN_BIG,
  EX_NORMAL
};
// current state
enum cState {
  C_LOW_BATTERY,
  C_DEAD_BATTERY,
  C_HIGH_CURRENT,
  C_NORMAL             
};
// patterns
enum rPatterns {
  P_STANDGO,
  Q_DOLOW,
  Q_DODOWN,
  Q_DOSTAND,
  Q_DORESET,
  Q_DORECOVER,
  Q_DOFLIP,
  Q_DONE,
  Q_RESETGIRO,
  Q_REPEAT,
  Q_SETPRIORITY_HIGH,
  Q_SETPRIORITY_NORM,
  Q_SETPRIORITY_LOW,
  Q_PROCESSED,
  Q_END
};
// gyro state
enum gState {
  GYRO_NORM,
  GYRO_UPSIDEDOWN,
  GYRO_RESET,
  GYRO_FELL_LEFT,
  GYRO_FELL_RIGHT,
  GYRO_FELL_FRONT,
  GYRO_FELL_BACK
};
// robot state
enum rState {
  ROBOT_NORM,
  ROBOT_INO,
  ROBOT_CRAWL
};
// leg state
enum lState {
  LEG_LINEAR,
  LEG_BEFORE_LIFTING,
  LEG_LIFTING,
  LEG_LIFTED,
  LEG_LOWERING,
  LEG_AFTER_LOWERING
};
// structure for one leg data
typedef struct leg {
  short hight;
  short hightTarget;
  short hightBuffer;
  short shift;
  short shifTarget;
  short shifBuffer;
  short state;
  bool liftable;
  short angle1;
  short angle2;
  short calibration1;
  short calibration2;
  short center1;
  short center2;
  bool swapped;
} leg;
// legs motors structure
typedef struct allLegs {
  leg fl;
  leg fr;
  leg rl;
  leg rr;
} allLegs;
// main data structure
typedef struct masterData {
  char robotVersion;            // software version
  bool masterDevice;            // master device flag
  short theCounter;             // main counter
  short counterLeft;            // left side counter
  short counterRight;           // right side counter
  char patternNow;              // current pattern
  short speedLeft;              // left side speed
  short speedRight;             // right side speed
  short directionLeft;          // left side direction
  short directionRight;         // right side direction
  short currentState;           // current received from other device
  short shiftForward;           // shift forward ballance
  short directionCorrection;    // direction correction
  bool skipLeft;                // skip left
  bool skipRight;               // skip right
} masterData;

//---------------servo motors-------------------------------

// init servo library
Servo servo_el_1;
Servo servo_el_2;
Servo servo_er_1;
Servo servo_er_2;
Servo servo_fl_1;
Servo servo_fl_2;
Servo servo_fr_1;
Servo servo_fr_2;
Servo servo_rl_1;
Servo servo_rl_2;
Servo servo_rr_1;
Servo servo_rr_2;

//---------------global variables---------------------------
// leg values for 4 legs
allLegs m_legsValue = {SERVO_HIGHT_LOW, 0, 0, 0, 0, 0, LEG_LINEAR, true, 0, 0, 0, 0, 90, 270, false,
                       SERVO_HIGHT_LOW, 0, 0, 0, 0, 0, LEG_LINEAR, true, 0, 0, 0, 0, 270, 90, false,
                       SERVO_HIGHT_LOW, 0, 0, 0, 0, 0, LEG_LINEAR, true, 0, 0, 0, 0, 90, 270, false,
                       SERVO_HIGHT_LOW, 0, 0, 0, 0, 0, LEG_LINEAR, true, 0, 0, 0, 0, 270, 90,  false};
// master data
masterData m_mainData {
  27,                 //char robotVersion;            // software version
  true,               //bool masterDevice;            // master device flag
  0,                  //short theCounter;             // main counter
  0,                  //short counterLeft;            // left side counter
  12,                 //short counterRight;           // right side counter
  P_STANDGO,          //char patternNow;              // current pattern
  PATH_MAX_SPEED,     //short speedLeft;              // left side speed
  PATH_MAX_SPEED,     //short speedRight;             // right side speed
  1,                  //short directionLeft;          // left side direction
  1,                  //short directionRight;         // right side direction
  C_NORMAL,           //short currentState;           // current received from other device
  0,                  //short shiftForward;           // shift forward ballance
  0,                  //short directionCorrection;    // direction correction
  false,              //bool skipLeft;                // skip left
  false               //bool skipRight;               // skip right
};
//----------------------------------------------------------
// variable for temporary use
int i;

// check button pressed on input 2
bool m_getButtonPressed(void) {
  pinMode(2, INPUT_PULLUP);
    bool modeButtonPressed = false;
    if (digitalRead(2) == 0) {
    modeButtonPressed = true;
    // block until button released
    while (digitalRead(2) == 0) {
      delay(100);
    }
  }
  return modeButtonPressed;
}

// quick and other patterns
void _doQuickAndOther(char patternNow) {
  switch (patternNow) {
    case Q_RESETGIRO:
    {
    }
    break;
    case Q_DOLOW:
    {
      setServo(SERVO_HIGHT_LOW, SERVO_HIGHT_LOW, 20);
    }
    break;
    case Q_DOSTAND:
    {
      setServo(SERVO_HIGHT_DEFAULT, SERVO_HIGHT_DEFAULT, 20);
    }
    break;
    case Q_DORECOVER:
    {
      setServo(SERVO_HIGHT_DEFAULT, SERVO_HIGHT_DEFAULT, 20);
    }
    break;
    case Q_DOFLIP:
      // do nothing for now
    case Q_DORESET:
    {
    }
    break;
    case Q_REPEAT:
    case Q_DONE:
    case Q_PROCESSED:
    case Q_END:
    // do nothing
    // immediatelly run loop again
    break;
    case Q_DODOWN:
    {
      // disable motors
      setServo(SERVO_HIGHT_LOW, SERVO_HIGHT_LOW, 20);
      detachServo();
    }
    break;
    default:
    break;
  }
}

// set motors and read sensors
void _doCycle(void) {
  // forward ballance
  m_mainData.shiftForward = setBallanceShiftCount(m_mainData.masterDevice, m_mainData.shiftForward);
  // set legs shift
  setWalkShiftCount(getWalkingModeInTask());
  // === sets m_legsValue.xx.shift
  // set legs lift
  setWalkLiftsCount(getWalkingModeInTask());
  // === sets m_legsValue.xx.hight
  updateLegsServoCount();
  // === motors set ===
  doSleepHalfTime();
  doSleepHalfTime();
  // runs only after delay
  // update motor pattern point
  updateCounter(getWalkingModeInTask());
  // === sets m_legsValue.xx.state
}

// attach components
void _attachComponents(void) {
  attachTasks();
  // bool frontE, bool rearE
  attachServo(true, true);
}

// init components
void _initComponents(bool calibrationMode) {
  // init legs servo motors
  initServo(calibrationMode);
  if (calibrationMode) {
    // write software version
#ifdef ESP32
    EEPROM.write(0, m_mainData.robotVersion);
    EEPROM.commit();
#else
    EEPROM.update(0, m_mainData.robotVersion);
#endif
    // disable motors
    detachServo();
    delay(20000);
  } else {
    // explore mode
    // init tasks
    initTasks();
    // === sets m_legsValue.xx.speed
  }
}

// runs once on boot or reset
void setup() {
  // Start serial for debugging
  delay(200);
  Serial.begin(9600);
  delay(500);
  // attach software components
  _attachComponents();
  // check button press
  bool calibrationMode = m_getButtonPressed();
  char version = EEPROM.read(0);
  if (version != m_mainData.robotVersion) {
    calibrationMode = true;
  }
  _initComponents(calibrationMode);
  delay(20);
  setServo(SERVO_HIGHT_DEFAULT, SERVO_HIGHT_DEFAULT, 20);
  // bool walkingModeNow
  updateCounter(true);
  // === sets m_legsValue.xx.state
}

// the loop function runs over and over again forever
void loop() {
  if (m_mainData.theCounter == 0) {
    // set new pattern and task
    setPatternAndTask(C_NORMAL, GYRO_NORM);
    // get pattern
    m_mainData.patternNow = getPatternOfTask();
    if (m_mainData.patternNow == P_STANDGO) {
      // normal walking to avoid obstacles
      // get and set new direction
      m_mainData.directionCorrection = 0;
      _doCycle();
    } else {
      // quick and non walking patterns
      _doQuickAndOther(m_mainData.patternNow);
    }
  } else {
    // cycle in the middle of pattern
    _doCycle();
  }
}
