/*
Walking Robot Lowrie
Licensed GNU GPLv3 by VN ROBOT INC 2023
Arduino nano
Main file
*/

#include <EEPROM.h>
#include <Servo.h>
#include <Wire.h>

// low hight in mm. upper arm is horizontal
#define SERVO_HIGHT_LOW               80
// normal hight
#define SERVO_HIGHT_DEFAULT           120
// maximal hight
#define SERVO_HIGHT_MAX               160
// robot size devider
#define MAIN_ROBOT_SIZE_DEVIDER       2

// pin numbers for servo motors
enum dPinsServo {
  EL1_MOTOR = 2,
  EL2_MOTOR = 3,
  ER1_MOTOR = 4,
  ER2_MOTOR = 5,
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
  short shift;
  short shifTarget;
  short shifBuffer;
  char state;
  char count;
  char angle1;
  char angle2;
  char calibration1;
  char calibration2;
  char center1;
  char center2;
} leg;
// legs motors structure
typedef struct allLegs {
  leg fl;
  leg fr;
  leg rl;
  leg rr;
  leg el;
  leg er;
} allLegs;
// acc and gyro data structure
typedef struct accRoll {
  short aRollNow;              // relative roll  now    
  short aPitchNow;             // relative pitch now
  short aRollAverage;          // roll       right - positive   -90 0 90 upsidedown also 0
  short aPitchAverage;         // pitch      up - positive   -90 0 90 upsidedown also 0
  short aUpsideAverage;        // z          upside down - negative
  short aLiftFL;               // dynamic ballance when leg is lifted
  short aLiftFR;               // dynamic ballance when leg is lifted
  short aLiftRL;               // dynamic ballance when leg is lifted
  short aLiftRR;               // dynamic ballance when leg is lifted
} accRoll;
// main data structure
typedef struct masterData {
  char robotVersion;           // software version
  bool masterDevice;           // master device flag
  char theCounter;             // main counter
  char counterLeft;            // counter left
  char counterRight;           // counter right
  char patternNow;             // current pattern
  char speedLeft;              // left side speed
  char speedRight;             // right side speed
  char directionLeft;          // left side direction 1 or -1
  char directionRight;         // right side direction 1 or -1
  char currentState;           // current received from other device
  char shiftForward;           // shift forward ballance
  char directionCorrection;    // direction correction
  bool syncMode;               // legs sync mode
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
// gyro state
accRoll m_gyroState = {0, 0, 0, 0, 0, 0, 0, 0, 0};
// leg values for 4 legs
allLegs m_legsValue = {SERVO_HIGHT_LOW, 0, 0, 0, LEG_LINEAR, 0, 0, 0, 0, 0, 60, 120,
                       SERVO_HIGHT_LOW, 0, 0, 0, LEG_LINEAR, 0, 0, 0, 0, 0, 120, 60,
                       SERVO_HIGHT_LOW, 0, 0, 0, LEG_LINEAR, 0, 0, 0, 0, 0, 60, 120,
                       SERVO_HIGHT_LOW, 0, 0, 0, LEG_LINEAR, 0, 0, 0, 0, 0, 120, 60,
                       SERVO_HIGHT_LOW, 0, 0, 0, LEG_LINEAR, 0, 0, 0, 0, 0, 60, 120,
                       SERVO_HIGHT_LOW, 0, 0, 0, LEG_LINEAR, 0, 0, 0, 0, 0, 120, 60};
// master data
masterData m_mainData {
  25,                 //char robotVersion;           // software version
  true,               //bool masterDevice;           // master device flag
  0,                  //char theCounter;             // main counter
  0,                  //char counterLeft;            // counter left
  0,                  //char counterRight;           // counter right
  P_STANDGO,          //char patternNow;             // current pattern
  0,                  //char speedLeft;              // left side speed
  0,                  //char speedRight;             // right side speed
  1,                  //char directionLeft;          // left side direction 1 or -1
  1,                  //char directionRight;         // right side direction 1 or -1
  C_NORMAL,           //char currentState;           // current received from other device
  0,                  //char shiftForward;           // shift forward ballance
  0,                  //char directionCorrection;    // direction correction
  true                //bool syncMode;               // legs sync mode 
};
//----------------------------------------------------------
// variable for temporary use
int i;

// check button pressed
bool m_getButtonPressed(void) {
    bool modeButtonPressed = false;
    if (analogRead(A6) < 400) {
    modeButtonPressed = true;
    // block until button released
    while (analogRead(A6) < 400) {
      delay(100);
    }
  }
  return modeButtonPressed;
}

// check master device flag
bool _getMasterFlag(void) {
  // use pin 2
  pinMode(2, INPUT_PULLUP);
  delay(100);
  if (digitalRead(2) == 0) {
    return false;
  }
  return true;
}

// quick and other patterns
void _doQuickAndOther(char patternNow) {
  switch (patternNow) {
    case Q_RESETGIRO:
    {
      resetGyro();
    }
    break;
    case Q_DOLOW:
    {
      setServo(0, 0, 20);
    }
    break;
    case Q_DOSTAND:
    {
      setServo(45, 45, 20);
    }
    break;
    case Q_DORECOVER:
    {
      //setServoQuick(0, 0, 500);
      if (m_gyroState.aRollAverage < 0) {
        //setServoQuick(0, 80, 500);
      } else {
        //setServoQuick(80, 0, 500);
      }
      //setServoQuick(0, 0, 500);
      setFlippedGyro(false);
      //setFlippedGeometry(1, 1);
      setServo(45, 45, 20);
    }
    break;
    case Q_DOFLIP:
      // do nothing for now
    case Q_DORESET:
    {
      if (m_gyroState.aUpsideAverage < 0) {
        setFlippedGyro(true);
        //setFlippedGeometry(-1, -1);
      } else {
        setFlippedGyro(false);
        //setFlippedGeometry(1, 1);
      }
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
      setServo(-10, -10, 20);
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
  // calculate motor angle
  updateLegsGeometry();
  // === sets m_legsValue.xx.anglex
  // update center motors
  updateCenterCount();
  // === sets m_legsValue.er.anglex
  updateLegsServoCount();
  // === motors set ===
  // do communication
  if (m_mainData.theCounter == 0) {
    // send once at the beginning of the pattern
    sendSerial();
  }
  doSleepHalfTime();
  // try to receive in every count
  if (receiveSerial()) {
    setPatternOfTask(m_mainData.patternNow);
    setHalfCounter(getWalkingModeInTask());
  }
  doSleepHalfTime();
  // runs only after delay
  // update motor pattern point
  updateCounter(getWalkingModeInTask());
  // === sets m_legsValue.xx.count
  // === sets m_legsValue.xx.state
  // update current readings
  updateCurrentCount(m_mainData.theCounter);
  // update gyro readings
  updateGyroCount(m_mainData.theCounter);
  // === sets m_gyroState
  // update sensor readings
  updateInputsCount(m_mainData.theCounter);
}

// attach components
void _attachComponents(bool master) {
  attachCounter();
  if (master) {
    attachTasks();
    // short sizeDevider, bool turning, bool counting
    attachPath(MAIN_ROBOT_SIZE_DEVIDER, true, false);
  }
  if (master) {
    // bool cEnabled
    attachCenter(false);
  }
  // bool extraEnabled
  attachCurrent(true);
  if (master) {
    attachGyro();
  }
  if (master) {
    // short legHight, short sizeDevider, bool sensorsEnabled, bool extraInputsEnabled
    attachInputs(SERVO_HIGHT_DEFAULT, MAIN_ROBOT_SIZE_DEVIDER, false, false);
  }
  attachSerial();
  // short legHight, bool sideBallance
  attachLifts(SERVO_HIGHT_DEFAULT, false);
  // short quickShiftMultiplier, bool walk, bool ballance
  attachShift(getQuickShiftMuliplierCounter(), true, false);
  // bool frontE, bool rearE, bool extraE, bool extraF, bool extraR, bool extraEx
  attachGeometry(true, true, false, false, true, false);
  if (master) {
    // bool frontE, bool rearE, bool extraE, bool centerE
    attachServo(true, true, false, true);
  } else {
    // bool frontE, bool rearE, bool extraE, bool centerE
    attachServo(true, true, false, false);
  }
}

// init components
void _initComponents(bool calibrationMode) {
  // init counter
  initCounter();
  // init shift 
  initShift();
  // init lifts
  initLifts();
  // init geometry
  initGeometry();
  // init sensors inputs
  initInputs(calibrationMode);
  // bool calibrationMode, bool extraEnabled
  initCurrent(calibrationMode);
  // init center servo motors
  initCenter();
  // init legs servo motors
  initServo(calibrationMode);
  if (calibrationMode) {
    delay(1000);
    // lift legs for gyro calibration
    setCenter(0);
    setServo(-10, -10, 20);
    delay(1000);
  }
  // init gyro
  initGyro(calibrationMode);
  // === sets m_gyroState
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
    // init path
    initPath();
    setDistancePath(100); // cm
    updatePath(0);
    // === sets m_legsValue.xx.speed
    initSerial();
  }
}

// set robot state
void _setState(char newState) {
  switch (newState) {
    case ROBOT_NORM:
    {
      m_mainData.syncMode = true;
      enableObstacleInputs(true);
      enableEdgeInputs(false);
      setSyncModeCounter(m_mainData.syncMode);
      setSyncModePath(m_mainData.syncMode);
      setQuickShift(getQuickShiftMuliplierCounter());
    }
    break;
    case ROBOT_INO:
    {
      m_mainData.syncMode = false;
      enableObstacleInputs(true);
      enableEdgeInputs(false);
      setSyncModeCounter(m_mainData.syncMode);
      setSyncModePath(m_mainData.syncMode);
      setQuickShift(getQuickShiftMuliplierCounter());
    }
    break;
    case ROBOT_CRAWL:
    {
      m_mainData.syncMode = false;
      enableObstacleInputs(true);
      enableEdgeInputs(false);
      setSyncModeCounter(m_mainData.syncMode);
      setSyncModePath(m_mainData.syncMode);
      setQuickShift(getQuickShiftMuliplierCounter());
    }
    break;
    default:
    break;
  }
}

// runs once on boot or reset
void setup() {
  // Start serial for debugging
  delay(200);
  Serial.begin(9600);
  delay(500);
  // Start wire
  Wire.begin(); 
  delay(100);
  // check master flag
  m_mainData.masterDevice = _getMasterFlag();
  // attach software components
  _attachComponents(m_mainData.masterDevice);
  // check button press
  bool calibrationMode = m_getButtonPressed();
  char version = EEPROM.read(0);
  if (version != m_mainData.robotVersion) {
    calibrationMode = true;
  }
  _initComponents(calibrationMode);
  delay(200);
  updateGyroCount(0);
  // === sets m_gyroState
  delay(20);
  resetGyro();
  delay(20);
  updateGyroCount(0);
  delay(200);
  setCenter(0);
  setServo(45, 45, 20);
  // update current readings
  updateCurrentCount(0);
  // read proximity sensors
  updateInputsCount(0);
  // bool walkingModeNow
  updateCounter(true);
  // === sets m_legsValue.xx.count
  // === sets m_legsValue.xx.state
}

// the loop function runs over and over again forever
void loop() {
  if (m_mainData.theCounter == 0) {
    if (m_mainData.masterDevice) {
      // set new pattern and task
      setPatternAndTask(getCurrentState(), getGyroState());
      // get pattern
      m_mainData.patternNow = getPatternOfTask();
    }
    if (m_mainData.patternNow == P_STANDGO) {
      if (m_mainData.masterDevice) {
        // normal walking to avoid obstacles
        // get and set new direction
        setDirectionGyro(calculateNewDirectionPath(getInputState(), getWallAngleInputs(), getDirectionGyro()));
        m_mainData.directionCorrection = getDirectionCharGyro();
        // update path
        updatePath(getDirectionGyro());
        setDirectionCenter(m_mainData.directionCorrection);
      } else {
        // set speed
        setSideSpeed(m_mainData.speedLeft, m_mainData.speedRight);
        setDirectionCenter(-m_mainData.directionCorrection);
      }
      // check for robot state
      _setState(stateUpdate(getSurfaceBumpyGyro(), getSurfaceFlatGyro(), getExtraInputState()));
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
