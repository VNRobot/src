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
#define WALK_COUNTER_END              28

// fix sync betwwen legs
short syncFix = 0;

/*
uses
m_mainData
m_legsValue
*/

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
  //
  if (m_mainData.speedLeft > 0) {
    if (m_mainData.speedLeft == PATH_MAX_SPEED) {
      m_mainData.skipLeft = false;
    } else {
      m_mainData.skipLeft = !m_mainData.skipLeft;
    }
    if (!m_mainData.skipLeft) {
      if (m_mainData.directionLeft == 1) {
        m_mainData.counterLeft ++;
      } else {
        m_mainData.counterLeft --;
      }
    }
  }
  //
  if (m_mainData.speedRight > 0) {
    if (m_mainData.speedRight == PATH_MAX_SPEED) {
      m_mainData.skipRight = false;
    } else {
      m_mainData.skipRight = !m_mainData.skipRight;
    }
    if (!m_mainData.skipRight) {
      if (m_mainData.directionRight == 1) {
        m_mainData.counterRight ++;
      } else {
        m_mainData.counterRight --;
      }
    }
  }
  // find liftable leg
  m_legsValue.fl.liftable = false;
  m_legsValue.rl.liftable = false;
  m_legsValue.el.liftable = false;
  //
  m_legsValue.fr.liftable = false;
  m_legsValue.rr.liftable = false;
  m_legsValue.er.liftable = false;
  //
  if (m_mainData.counterLeft == WALK_COUNTER_END * 3) {
    if (m_mainData.counterRight < (WALK_COUNTER_END / 2)) {
      syncFix = 1;
    } else {
      syncFix = 0;
    }
  }
  if (m_mainData.counterLeft >= WALK_COUNTER_END * 3 + syncFix) {
    m_mainData.counterLeft = 0;
  }
  if (m_mainData.counterLeft < 0) {
    m_mainData.counterLeft = WALK_COUNTER_END * 3 - 1;
  }
  if (m_mainData.counterLeft == 0) {
    m_legsValue.fl.liftable = true;
  }
  if (m_mainData.counterLeft == WALK_COUNTER_END) {
    m_legsValue.rl.liftable = true;
  }
  if (m_mainData.counterLeft == WALK_COUNTER_END * 2) {
    m_legsValue.el.liftable = true;
  }
  //
  if (m_mainData.counterRight == WALK_COUNTER_END * 3) {
    if ((m_mainData.counterRight - m_mainData.counterLeft) > (WALK_COUNTER_END / 2)) {
      syncFix = 1;
    } else {
      syncFix = 0;
    }
  }
  if (m_mainData.counterRight >= WALK_COUNTER_END * 3 + syncFix) {
    m_mainData.counterRight = 0;
  }
  if (m_mainData.counterRight < 0) {
    m_mainData.counterRight = WALK_COUNTER_END * 3 - 1;
  }
  if (m_mainData.counterRight == 0) {
    m_legsValue.fr.liftable = true;
  }
  if (m_mainData.counterRight == WALK_COUNTER_END) {
    m_legsValue.rr.liftable = true;
  }
  if (m_mainData.counterRight == WALK_COUNTER_END * 2) {
    m_legsValue.er.liftable = true;
  }

  // set legs state
  if (walkingModeNow) {
    // set legs in walking state
    m_legsValue.fl.state = _getLegState(m_legsValue.fl);
    m_legsValue.rl.state = _getLegState(m_legsValue.rl);
    m_legsValue.el.state = _getLegState(m_legsValue.el);
  } else {
    // not walking always linear
    m_legsValue.fl.state = LEG_LINEAR;
    m_legsValue.rl.state = LEG_LINEAR;
    m_legsValue.el.state = LEG_LINEAR;
  }
  // set legs shift target
  m_legsValue.fl.shifTarget = _getLegShiftTarget(m_legsValue.fl, m_mainData.directionLeft);
  m_legsValue.rl.shifTarget = _getLegShiftTarget(m_legsValue.rl, m_mainData.directionLeft);
  m_legsValue.el.shifTarget = _getLegShiftTarget(m_legsValue.el, m_mainData.directionLeft);
  // set legs lift target
  m_legsValue.fl.hightTarget = _getLegLiftTarget(m_legsValue.fl);
  m_legsValue.rl.hightTarget = _getLegLiftTarget(m_legsValue.rl);
  m_legsValue.el.hightTarget = _getLegLiftTarget(m_legsValue.el);
  // set legs state
  if (walkingModeNow) {
    // set legs in walking state
    m_legsValue.fr.state = _getLegState(m_legsValue.fr);
    m_legsValue.rr.state = _getLegState(m_legsValue.rr);
    m_legsValue.er.state = _getLegState(m_legsValue.er);
  } else {
    // not walking always linear
    m_legsValue.fr.state = LEG_LINEAR;
    m_legsValue.rr.state = LEG_LINEAR;
    m_legsValue.er.state = LEG_LINEAR;
  }
  // set legs shift target
  m_legsValue.fr.shifTarget = _getLegShiftTarget(m_legsValue.fr, m_mainData.directionRight);
  m_legsValue.rr.shifTarget = _getLegShiftTarget(m_legsValue.rr, m_mainData.directionRight);
  m_legsValue.er.shifTarget = _getLegShiftTarget(m_legsValue.er, m_mainData.directionRight);
  // set legs lift target
  m_legsValue.fr.hightTarget = _getLegLiftTarget(m_legsValue.fr);
  m_legsValue.rr.hightTarget = _getLegLiftTarget(m_legsValue.rr);
  m_legsValue.er.hightTarget = _getLegLiftTarget(m_legsValue.er);
}

// delay
void doSleepHalfTime(void) {
  delay(MAIN_TIME_DELAY);
}
