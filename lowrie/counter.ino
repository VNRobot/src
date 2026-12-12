/*
Walking Robot Lowrie
Licensed GNU GPLv3 by VN ROBOT INC 2023
Arduino nano
Robot legs phase counters
*/

// main half time delay in ms. bigger the number slower the robot
#define MAIN_TIME_DELAY               18
// main counter
#define MAIN_NORM_COUNTER_END         24
// leg lift time point
#define LIFT_TIME_POINT               7

// structure for timing
typedef struct timing {
  short fullCycle;
  short thirdCycle;
  short halfCycle;
  short liftPoint;
} timing;

// main timing 44 22
timing mainTiming = {
  MAIN_NORM_COUNTER_END * 3,          // short fullCycle;
  MAIN_NORM_COUNTER_END,              // short thirdCycle;
  (MAIN_NORM_COUNTER_END * 3) / 2,    // short halfCycle;
  LIFT_TIME_POINT                     // short liftPoint;
};

/*
uses
m_mainData
m_legsValue
*/

// get next leg count
short _getNextLegCount(short legCount) {
  short newCount = legCount + mainTiming.thirdCycle;
  if (newCount >= mainTiming.fullCycle) {
    newCount -= mainTiming.fullCycle;
  }
  return newCount;
}

// get opposite leg count
short _getOppositeLegCount(short legCount) {
  short newCount = legCount + mainTiming.halfCycle;
  if (newCount >= mainTiming.fullCycle) {
    newCount -= mainTiming.fullCycle;
  }
  return newCount;
}

// get leg state
short _getLegState(leg legData) {
  if (legData.count == mainTiming.fullCycle - mainTiming.liftPoint - 1) {
    // check if leg is liftable
    return LEG_BEFORE_LIFTING;
  }
  if (legData.state == LEG_BEFORE_LIFTING) {
    return LEG_LIFTING;
  }
  if (legData.state == LEG_LIFTING) {
    return LEG_LIFTED;
  }
  if ((legData.state == LEG_LIFTED) && (legData.shifBuffer == legData.shifTarget)) {
    return LEG_LOWERING;
  }
  if ((legData.state == LEG_LOWERING) && (legData.hightBuffer == legData.hightTarget)) {
    return LEG_AFTER_LOWERING;
  }
  if (legData.state == LEG_AFTER_LOWERING) {
    return LEG_LINEAR;
  }
  return legData.state;
}

// get leg shift target
short _getLegShiftTarget(leg legData) {
  if (legData.state == LEG_BEFORE_LIFTING) {
    legData.shifTarget = - legData.direction * WALK_SHIFT_MAX;
  }
  return legData.shifTarget;
}

// get leg lift target
short _getLegLiftTarget(leg legData) {
  if (legData.state == LEG_BEFORE_LIFTING) {
    legData.hightTarget = - LIFT_DEFAULT;
  } else if (legData.state == LEG_LOWERING) {
    legData.hightTarget = 0;
  }
  return legData.hightTarget;
}

// update servo motors values
void updateCounter(bool walkingModeNow) {
  // update the counter
  m_mainData.theCounter ++;
  if (m_mainData.theCounter >= MAIN_NORM_COUNTER_END) {
    m_mainData.theCounter = 0;
  }
  // set left and right counter
  m_legsValue.fl.count ++;
  if ( m_legsValue.fl.count >= mainTiming.fullCycle) {
    m_legsValue.fl.count = 0;
  }
  m_legsValue.rl.count = _getNextLegCount(m_legsValue.fl.count);
  m_legsValue.el.count = _getNextLegCount(m_legsValue.rl.count);
  m_legsValue.fr.count = _getOppositeLegCount(m_legsValue.fl.count);
  m_legsValue.rr.count = _getNextLegCount(m_legsValue.fr.count);
  m_legsValue.er.count = _getNextLegCount(m_legsValue.rr.count);
  // set legs state using count value
  if (walkingModeNow) {
    // set legs in walking state
    m_legsValue.fl.state = _getLegState(m_legsValue.fl);
    m_legsValue.fr.state = _getLegState(m_legsValue.fr);
    m_legsValue.rl.state = _getLegState(m_legsValue.rl);
    m_legsValue.rr.state = _getLegState(m_legsValue.rr);
    m_legsValue.el.state = _getLegState(m_legsValue.el);
    m_legsValue.er.state = _getLegState(m_legsValue.er);
  } else {
    // not walking always linear
    m_legsValue.fl.state = LEG_LINEAR;
    m_legsValue.fr.state = LEG_LINEAR;
    m_legsValue.rl.state = LEG_LINEAR;
    m_legsValue.rr.state = LEG_LINEAR;
    m_legsValue.el.state = LEG_LINEAR;
    m_legsValue.er.state = LEG_LINEAR;
  }
  // set legs shift target
  m_legsValue.fl.shifTarget = _getLegShiftTarget(m_legsValue.fl);
  m_legsValue.fr.shifTarget = _getLegShiftTarget(m_legsValue.fr);
  m_legsValue.rl.shifTarget = _getLegShiftTarget(m_legsValue.rl);
  m_legsValue.rr.shifTarget = _getLegShiftTarget(m_legsValue.rr);
  m_legsValue.el.shifTarget = _getLegShiftTarget(m_legsValue.el);
  m_legsValue.er.shifTarget = _getLegShiftTarget(m_legsValue.er);
  // set legs lift target
  m_legsValue.fl.hightTarget = _getLegLiftTarget(m_legsValue.fl);
  m_legsValue.fr.hightTarget = _getLegLiftTarget(m_legsValue.fr);
  m_legsValue.rl.hightTarget = _getLegLiftTarget(m_legsValue.rl);
  m_legsValue.rr.hightTarget = _getLegLiftTarget(m_legsValue.rr);
  m_legsValue.el.hightTarget = _getLegLiftTarget(m_legsValue.el);
  m_legsValue.er.hightTarget = _getLegLiftTarget(m_legsValue.er);
}

// delay
void doSleepHalfTime(void) {
  delay(MAIN_TIME_DELAY);
}
