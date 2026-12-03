/*
Walking Robot Lowrie
Licensed GNU GPLv3 by VN ROBOT INC 2023
Arduino nano
Robot legs phase counters
*/

// main half time delay in ms. bigger the number slower the robot
#define MAIN_TIME_DELAY               12
// main counter
#define MAIN_NORM_COUNTER_END         44
#define MAIN_INO_COUNTER_END          78
#define MAIN_CRAWL_COUNTER_END        128
// leg lift time point
#define LIFT_TIME_POINT               14

// structure for timing
typedef struct timing {
  short fullCycle;
  short halfCycle;
  short liftPoint;
  short rearShift;
} timing;

// main timing 44 22
timing mainTiming = {
  MAIN_CRAWL_COUNTER_END,              // short fullCycle;
  MAIN_CRAWL_COUNTER_END / 4,          // short halfCycle;
  LIFT_TIME_POINT,                     // short liftPoint;
  MAIN_CRAWL_COUNTER_END / 2           // short rearShift;
};

/*
uses
m_legsValue
*/

// get leg state
char _getLegState(leg legData) {
  if (legData.count == mainTiming.fullCycle - mainTiming.liftPoint - 1) {
    return LEG_BEFORE_LIFTING;
  }
  if (legData.count == mainTiming.liftPoint) {
    return LEG_LOWERING;
  }
  if (legData.state == LEG_BEFORE_LIFTING) {
    return LEG_LIFTING;
  }
  if (legData.state == LEG_LIFTING) {
    return LEG_LIFTED;
  }
  if (legData.state == LEG_LOWERING) {
    return LEG_AFTER_LOWERING;
  }
  if (legData.state == LEG_AFTER_LOWERING) {
    return LEG_LINEAR;
  }
  return legData.state;
}

// set legs state
void _setlegsState(bool walkingModeNow) {
  if (walkingModeNow) {
    // set legs in walking state
    m_legsValue.fl.state = _getLegState(m_legsValue.fl);
    m_legsValue.fr.state = _getLegState(m_legsValue.fr);
    m_legsValue.rl.state = _getLegState(m_legsValue.rl);
    m_legsValue.rr.state = _getLegState(m_legsValue.rr);
  } else {
    // not walking always linear
    m_legsValue.fl.state = LEG_LINEAR;
    m_legsValue.fr.state = LEG_LINEAR;
    m_legsValue.rl.state = LEG_LINEAR;
    m_legsValue.rr.state = LEG_LINEAR;
  }
}

// attach main time cycle
void attachCounter(void) {
}

// init main time cycle
void initCounter(void) {
}

// update servo motors values
void updateCounter(bool walkingModeNow) {
  // set left and right counter
  // update main counter
  m_legsValue.fl.count ++;
  if ( m_legsValue.fl.count >= mainTiming.fullCycle) {
    m_legsValue.fl.count = 0;
  }
  // set legs counters
  m_legsValue.fr.count = m_legsValue.fl.count + mainTiming.halfCycle;
  if (m_legsValue.fr.count >= mainTiming.fullCycle) {
    m_legsValue.fr.count -= mainTiming.fullCycle;
  }
  m_legsValue.rr.count = m_legsValue.fr.count + mainTiming.rearShift;
  if (m_legsValue.rr.count >= mainTiming.fullCycle) {
    m_legsValue.rr.count -= mainTiming.fullCycle;
  }
  m_legsValue.rl.count = m_legsValue.fl.count + mainTiming.rearShift;
  if (m_legsValue.rl.count >= mainTiming.fullCycle) {
    m_legsValue.rl.count -= mainTiming.fullCycle;
  }
  // set legs state using count value
  _setlegsState(walkingModeNow);
  // update the counter
  if ((m_legsValue.fl.count == 0) || (m_legsValue.fr.count == 0) || (m_legsValue.rl.count == 0) || (m_legsValue.rr.count == 0)) {
    m_mainData.theCounter = 0;
  } else {
    m_mainData.theCounter ++;
  }
}

// sync from master
void setHalfCounter (bool walkingModeNow) {
  m_legsValue.fl.count = mainTiming.fullCycle / 2 - 1;
}

// delay
void doSleepHalfTime(void) {
  delay(MAIN_TIME_DELAY);
}

// set mode sync or async
void setSyncModeCounter(char syncMode) {
  switch (syncMode) {
    case ROBOT_NORM:
    {
      mainTiming.fullCycle = MAIN_NORM_COUNTER_END;
      mainTiming.halfCycle = MAIN_NORM_COUNTER_END / 2;
      mainTiming.rearShift = MAIN_NORM_COUNTER_END / 2;
      mainTiming.liftPoint = 5;
    }
    break;
    case ROBOT_INO:
    {
      mainTiming.fullCycle = MAIN_INO_COUNTER_END;
      mainTiming.halfCycle = MAIN_INO_COUNTER_END / 2;
      mainTiming.rearShift = MAIN_INO_COUNTER_END / 4;
      mainTiming.liftPoint = 5;
    }
    break;
    case ROBOT_CRAWL:
    {
      mainTiming.fullCycle = MAIN_CRAWL_COUNTER_END;
      mainTiming.halfCycle = MAIN_CRAWL_COUNTER_END / 4;
      mainTiming.rearShift = MAIN_CRAWL_COUNTER_END / 2;
      mainTiming.liftPoint = 8;
    }
    break;
    default:
    break;
  }
}
