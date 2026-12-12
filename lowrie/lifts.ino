/*
Walking Robot Lowrie
Licensed GNU GPLv3 by VN ROBOT INC 2023
Arduino nano
Robot legs hight motion patterns
*/

// lift value mm
#define LIFT_DEFAULT                20
// walking compensation parameters
#define LEG_LIFTING_SPEED           10
#define LEG_LOWERING_SPEED          10
#define SIDE_BALLANCE_MAX           10

// pattern state structure
typedef struct patternParam {
  short legHightNow;
  short legLiftNow;
  bool sideBallanceEnabled;
  short sideBallance;
} patternParam;

// robot parameters
patternParam patParam = {
  SERVO_HIGHT_DEFAULT,      // short legHightNow;
  LIFT_DEFAULT,             // short legLiftNow;
  false,                    // bool sideBallanceEnabled;
  0                         // short sideBallance;
};

/*
uses
m_legsValue
m_gyroState
*/

// lowering the leg
short _lowerLeg(short leH, short targetHight, short step) {
  if (leH < targetHight) {
    if (leH < (targetHight - step)) {
      leH += step;
    } else {
      leH = targetHight;
    }
  } else {
    if (leH > (targetHight + step)) {
      leH -= step;
    } else {
      leH = targetHight;
    }
  }
  return leH;
}

// leg lifting
short _setlegLifting(leg legData) {
  switch (legData.state) {
    case LEG_LIFTED:
    case LEG_LIFTING:
    {
      legData.hightBuffer = _lowerLeg(legData.hightBuffer, -patParam.legLiftNow, LEG_LIFTING_SPEED);
    }
    break;
    case LEG_LINEAR:
    case LEG_LOWERING:
    case LEG_AFTER_LOWERING:
    {
      legData.hightBuffer = _lowerLeg(legData.hightBuffer, 0, LEG_LOWERING_SPEED);
    }
    break;
    default:
    break;
  }
  return legData.hightBuffer;
}

// get servo motor steps for speed 3 to - 3
void setWalkLiftsCount(bool walkingModeNow) {
  if (patParam.sideBallanceEnabled) {
    if (m_gyroState.aRollNow > 1) {
      if (patParam.sideBallance < SIDE_BALLANCE_MAX) {
        patParam.sideBallance ++;
      }
    } else if (m_gyroState.aRollNow < -1) {
      if (patParam.sideBallance > -SIDE_BALLANCE_MAX) {
        patParam.sideBallance --;
      }
    }
    //}
  }
  if (walkingModeNow) {
    // side ballance compensation
    short sideHightL = 0;
    short sideHightR = 0;
    // side ballance
    if (patParam.sideBallance > 0) {
      sideHightL = -patParam.sideBallance;
    } else if (patParam.sideBallance < 0) {
      sideHightR = patParam.sideBallance;
    }
    // leg lifting
//short hightTarget;
//short hightBuffer;
    m_legsValue.fl.hightBuffer = _setlegLifting(m_legsValue.fl);
    m_legsValue.fr.hightBuffer = _setlegLifting(m_legsValue.fr);
    m_legsValue.rl.hightBuffer = _setlegLifting(m_legsValue.rl);
    m_legsValue.rr.hightBuffer = _setlegLifting(m_legsValue.rr);
    m_legsValue.el.hightBuffer = _setlegLifting(m_legsValue.el);
    m_legsValue.er.hightBuffer = _setlegLifting(m_legsValue.er);
    // final
    m_legsValue.fl.hight = patParam.legHightNow + m_legsValue.fl.hightBuffer + sideHightL;
    m_legsValue.fr.hight = patParam.legHightNow + m_legsValue.fr.hightBuffer + sideHightR;
    m_legsValue.rl.hight = patParam.legHightNow + m_legsValue.rl.hightBuffer + sideHightL;
    m_legsValue.rr.hight = patParam.legHightNow + m_legsValue.rr.hightBuffer + sideHightR;
    m_legsValue.el.hight = patParam.legHightNow + m_legsValue.el.hightBuffer + sideHightL;
    m_legsValue.er.hight = patParam.legHightNow + m_legsValue.er.hightBuffer + sideHightR;
  } else {
    m_legsValue.fl.hight = patParam.legHightNow;
    m_legsValue.fr.hight = patParam.legHightNow;
    m_legsValue.rl.hight = patParam.legHightNow;
    m_legsValue.rr.hight = patParam.legHightNow;
    m_legsValue.el.hight = patParam.legHightNow;
    m_legsValue.er.hight = patParam.legHightNow;
  }
}
