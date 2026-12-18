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
// leg lifting delay
#define MAIN_LIFT_DELAY               24

/*
uses
m_mainData
m_legsValue
*/

// check if lftable is needed
bool _needLiftable(void) {
  if (m_legsValue.fl.liftable) {
    return false;
  }
  if (m_legsValue.fr.liftable) {
    return false;
  }
  if (m_legsValue.rl.liftable) {
    return false;
  }
  if (m_legsValue.rr.liftable) {
    return false;
  }
  if (m_legsValue.el.liftable) {
    return false;
  }
  if (m_legsValue.er.liftable) {
    return false;
  }
  return true;
}

// get leg done shifting
bool _getLegDoneShifting(leg legData, leg leg2Data, leg leg3Data) {
  if ((legData.state == LEG_LINEAR) && (legData.shifBuffer == legData.shifTarget)) {
    if (((leg2Data.shifBuffer > 0) && (leg3Data.shifBuffer < 0)) || ((leg2Data.shifBuffer < 0) && (leg3Data.shifBuffer > 0))) {
      return true;
    }
  }
  return false;
}

// get leg state
short _getLegState(leg legData) {
  if (legData.liftable) {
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
short _getLegShiftTarget(leg legData, short direction) {
  if (legData.state == LEG_BEFORE_LIFTING) {
    legData.shifTarget = - direction * WALK_SHIFT_MAX;
  } else if ((legData.state == LEG_LOWERING) || (legData.state == LEG_AFTER_LOWERING) || (legData.state == LEG_LINEAR)) {
    legData.shifTarget = direction * WALK_SHIFT_MAX;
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
  m_mainData.counterLeft += m_mainData.speedLeft;
  m_mainData.counterRight += m_mainData.speedRight;
  // find liftable leg
  m_legsValue.fl.liftable = false;
  m_legsValue.fr.liftable = false;
  m_legsValue.rl.liftable = false;
  m_legsValue.rr.liftable = false;
  m_legsValue.el.liftable = false;
  m_legsValue.er.liftable = false;
  if ((_needLiftable()) && (m_mainData.counterLeft > MAIN_LIFT_DELAY * PATH_MAX_SPEED)) {
    m_legsValue.fl.liftable = _getLegDoneShifting(m_legsValue.fl, m_legsValue.rl, m_legsValue.el);
  }
  if ((_needLiftable()) && (m_mainData.counterRight > MAIN_LIFT_DELAY * PATH_MAX_SPEED)) {
    m_legsValue.fr.liftable = _getLegDoneShifting(m_legsValue.fr, m_legsValue.rr, m_legsValue.er);
  }
  if ((_needLiftable()) && (m_mainData.counterLeft > MAIN_LIFT_DELAY * PATH_MAX_SPEED)) {
    m_legsValue.rl.liftable = _getLegDoneShifting(m_legsValue.rl, m_legsValue.el, m_legsValue.fl);
  }
  if ((_needLiftable()) && (m_mainData.counterRight > MAIN_LIFT_DELAY * PATH_MAX_SPEED)) {
    m_legsValue.rr.liftable = _getLegDoneShifting(m_legsValue.rr, m_legsValue.er, m_legsValue.fr);
  }
  if ((_needLiftable()) && (m_mainData.counterLeft > MAIN_LIFT_DELAY * PATH_MAX_SPEED)) {
    m_legsValue.el.liftable = _getLegDoneShifting(m_legsValue.el, m_legsValue.fl, m_legsValue.rl);
  }
  if ((_needLiftable()) && (m_mainData.counterRight > MAIN_LIFT_DELAY * PATH_MAX_SPEED)) {
    m_legsValue.er.liftable = _getLegDoneShifting(m_legsValue.er, m_legsValue.fr, m_legsValue.rr);
  }
  // found liftable left
  if (m_legsValue.fl.liftable || m_legsValue.rl.liftable || m_legsValue.el.liftable) {
    m_mainData.counterLeft = 0;
    m_mainData.counterRight = (MAIN_LIFT_DELAY * PATH_MAX_SPEED) / 2;
  }
  // found liftable right
  if (m_legsValue.fr.liftable || m_legsValue.rr.liftable || m_legsValue.er.liftable) {
    m_mainData.counterRight = 0;
    m_mainData.counterLeft = (MAIN_LIFT_DELAY * PATH_MAX_SPEED) / 2;
  }
  // set legs state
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
  m_legsValue.fl.shifTarget = _getLegShiftTarget(m_legsValue.fl, m_mainData.directionLeft);
  m_legsValue.fr.shifTarget = _getLegShiftTarget(m_legsValue.fr, m_mainData.directionRight);
  m_legsValue.rl.shifTarget = _getLegShiftTarget(m_legsValue.rl, m_mainData.directionLeft);
  m_legsValue.rr.shifTarget = _getLegShiftTarget(m_legsValue.rr, m_mainData.directionRight);
  m_legsValue.el.shifTarget = _getLegShiftTarget(m_legsValue.el, m_mainData.directionLeft);
  m_legsValue.er.shifTarget = _getLegShiftTarget(m_legsValue.er, m_mainData.directionRight);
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
