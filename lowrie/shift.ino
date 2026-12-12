/*
Walking Robot Lowrie
Licensed GNU GPLv3 by VN ROBOT INC 2023
Arduino nano
Robot legs shift forward motion patterns
*/

// shift forward mm
#define SHIFT_FORWARD                 0
// walking compensation parameters
#define STATIC_BALLANCE_MAX           10
// static ballance multiplier
#define STATIC_BALLANCE_MULIPLIER     4
// lifted leg speed
#define LIFTED_SPEED_MAX              10

// pattern state structure
typedef struct shiftParam {
  short shiftForward;
  short staticForward;
  bool walkEnabled;
  bool ballanceEnabled;
} shiftParam;

// robot parameters
shiftParam shParam = {
  SHIFT_FORWARD,            // short shiftForward;
  0,                        // short staticForward;
  true,                     // bool walkEnabled;
  false                     // bool ballanceEnabled;
};

/*
uses
m_legsValue
m_gyroState
*/

// shift the leg
short _shiftLeg(short legS, short target, short step) {
  if (legS < target) {
    if (legS < (target - step)) {
      legS += step;
    } else {
      legS = target;
    }
  } else {
    if (legS > (target + step)) {
      legS -= step;
    } else {
      legS = target;
    }
  }
  return legS;
}

// get leg shift forward
short _getLegShiftForward(leg legData, short sideSpeed) {
  switch (legData.state) {
    case LEG_LINEAR:
    case LEG_BEFORE_LIFTING:
    case LEG_LIFTING:
    case LEG_AFTER_LOWERING:
    {
      // linear  walking shift
      legData.shifBuffer += sideSpeed;
      if (legData.shifBuffer > WALK_SHIFT_MAX) {
        legData.shifBuffer = WALK_SHIFT_MAX;
      } else if (legData.shifBuffer < - WALK_SHIFT_MAX) {
        legData.shifBuffer = - WALK_SHIFT_MAX;
      }
    }
    break;
    case LEG_LIFTED:
    {
      // quick forward
      legData.shifBuffer = _shiftLeg(legData.shifBuffer, legData.shifTarget, LIFTED_SPEED_MAX);
    }
    break;
    case LEG_LOWERING:
    {
      // start point
      legData.shifBuffer = _shiftLeg(legData.shifBuffer, legData.shifTarget, LIFTED_SPEED_MAX);
    }
    break;
    default:
    break;
  }
  return legData.shifBuffer;
}

// set forward ballance
short setBallanceShiftCount(bool master, short staticBallance) {
  // ballance
  if (master) {
    if (shParam.ballanceEnabled) {
      short staticForwardTemp = (short)(m_gyroState.aPitchNow * STATIC_BALLANCE_MULIPLIER);
      if ((shParam.staticForward > staticForwardTemp) && (shParam.staticForward > -STATIC_BALLANCE_MAX)) {
        shParam.staticForward --;
      } else if ((shParam.staticForward < staticForwardTemp) && (shParam.staticForward < STATIC_BALLANCE_MAX)) {
        shParam.staticForward ++;
      }
    }
  } else {
    shParam.staticForward = staticBallance;
  }
  return shParam.staticForward;
}

// get servo motor steps for speed 2 to - 2
void setWalkShiftCount(bool walkingModeNow) {
  // disable walking
  if (! shParam.walkEnabled) {
    m_mainData.speedLeft = 0;
    m_mainData.speedRight = 0;
  }
  if (walkingModeNow) {
    // set forward shift
    m_legsValue.fl.shifBuffer = _getLegShiftForward(m_legsValue.fl, m_mainData.speedLeft);
    m_legsValue.fr.shifBuffer = _getLegShiftForward(m_legsValue.fr, m_mainData.speedRight);
    m_legsValue.rl.shifBuffer = _getLegShiftForward(m_legsValue.rl, m_mainData.speedLeft);
    m_legsValue.rr.shifBuffer = _getLegShiftForward(m_legsValue.rr, m_mainData.speedRight);
    m_legsValue.el.shifBuffer = _getLegShiftForward(m_legsValue.el, m_mainData.speedLeft);
    m_legsValue.er.shifBuffer = _getLegShiftForward(m_legsValue.er, m_mainData.speedRight);
    // final shift
    m_legsValue.fl.shift = shParam.staticForward + m_legsValue.fl.shifBuffer + shParam.shiftForward;
    m_legsValue.fr.shift = shParam.staticForward + m_legsValue.fr.shifBuffer + shParam.shiftForward;
    m_legsValue.rl.shift = shParam.staticForward + m_legsValue.rl.shifBuffer + shParam.shiftForward;
    m_legsValue.rr.shift = shParam.staticForward + m_legsValue.rr.shifBuffer + shParam.shiftForward;
    m_legsValue.el.shift = shParam.staticForward + m_legsValue.el.shifBuffer + shParam.shiftForward;
    m_legsValue.er.shift = shParam.staticForward + m_legsValue.er.shifBuffer + shParam.shiftForward;
  } else {
    m_legsValue.fl.shift = 0;
    m_legsValue.fr.shift = 0;
    m_legsValue.rl.shift = 0;
    m_legsValue.rr.shift = 0;
    m_legsValue.el.shift = 0;
    m_legsValue.er.shift = 0;
  }
}

// set shift forward
void setShiftForward(short shiftForwrd) {
  shParam.shiftForward = SHIFT_FORWARD + shiftForwrd;
}
