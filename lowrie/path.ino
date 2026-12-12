/*
Walking Robot Lowrie
Licensed GNU GPLv3 by VN ROBOT INC 2023
Arduino nano
Robot walking path
*/

// maximal speed
#define PATH_MAX_SPEED                2

// direction state
enum diState {
  DI_FORWARD_OK = 10,
  DI_FORWARD_FAR_TURN = 20,
  DI_FORWARD_TURN = 40,
  DI_FORWARD_STAND = 90,
  DI_BACKWARD_STAND = 100,
  DI_BACKWARD_TURN = 120
};

// path parameters structure
typedef struct pathParameters {
  short maximalSpeed;
  short maximalStep;
  short sizeDevider;
  bool stepTurningEnabled;
  bool stepsDistanceCountEnabled;
  short speedNow;
  short distanceToTarget;
  bool onThePath;
} pathParameters;

// robot state
pathParameters pathParams = {
  PATH_MAX_SPEED,           // short maximalSpeed;
  WALK_SHIFT_MAX,           // short maximalStep;
  MAIN_ROBOT_SIZE_DEVIDER,  // short sizeDevider;
  true,                     // bool stepTurningEnabled;
  false,                    // bool stepsDistanceCountEnabled;
  0,                        // short speedNow;
  100,                      // short distanceToTarget;
  false                     // bool onThePath;
};

/*
uses
m_mainData
m_legsValue
*/

// calculate absolute speed
void _setAbsoluteSpeed(short direction) {
  // walking mode
  if (pathParams.distanceToTarget > 0) {
    // check max speed
    if (pathParams.speedNow > pathParams.maximalSpeed) {
      pathParams.speedNow = pathParams.maximalSpeed;
    } else if (pathParams.speedNow < - pathParams.maximalSpeed) {
      pathParams.speedNow = - pathParams.maximalSpeed;
    }
    // plan to go
    if ((direction < DI_FORWARD_FAR_TURN) && (direction > - DI_FORWARD_FAR_TURN)) {
      // go forward
      if (pathParams.speedNow < pathParams.maximalSpeed) {
        pathParams.speedNow ++;
      }
    } else if ((direction < DI_FORWARD_TURN) && (direction > - DI_FORWARD_TURN)) {
      // go forward slow
      if (pathParams.speedNow < pathParams.maximalSpeed / 2) {
        pathParams.speedNow ++;
      }
      if (pathParams.speedNow > pathParams.maximalSpeed / 2) {
        pathParams.speedNow --;
      }
    } else if ((direction < DI_FORWARD_STAND) && (direction > - DI_FORWARD_STAND)) {
      // stand and turn
      if (pathParams.speedNow > 0) {
        pathParams.speedNow --;
      }
      if (pathParams.speedNow < 0) {
        pathParams.speedNow ++;
      }
    } else if ((direction < DI_BACKWARD_STAND) && (direction > - DI_BACKWARD_STAND)) {
      // go back slow
      if (pathParams.speedNow > -pathParams.maximalSpeed / 2) {
        pathParams.speedNow --;
      }
      if (pathParams.speedNow < -pathParams.maximalSpeed / 2) {
        pathParams.speedNow ++;
      }
    } else {
      // go back
      if (pathParams.speedNow > -pathParams.maximalSpeed) {
        pathParams.speedNow --;
      }
    }
  } else {
    // arrived to the destnation
    if (pathParams.speedNow > 0) {
      pathParams.speedNow --;
    }
    if (pathParams.speedNow < 0) {
      pathParams.speedNow ++;
    }
  }
}

// calculate side speed
short _sideSpeed(short direction, short speed) {
  // forward
  if (direction >= DI_FORWARD_OK) {
    if (speed < pathParams.maximalSpeed) {
      speed ++;
    }
  }
  if (direction >= DI_FORWARD_FAR_TURN) {
    if (speed < pathParams.maximalSpeed) {
      speed ++;
    }
  }
  if (direction <= - DI_FORWARD_OK) {
    if (speed > -pathParams.maximalSpeed) {
      speed --;
    }
  }
  if (direction <= - DI_FORWARD_FAR_TURN) {
    if (speed > -pathParams.maximalSpeed) {
      speed --;
    }
  }
  return speed;
}

// get speed
void updatePath(short direction) {
  // calculate speed
  _setAbsoluteSpeed(direction);
  if (pathParams.stepTurningEnabled) {
    // step turning
    m_mainData.speedLeft = _sideSpeed(-direction, pathParams.speedNow);
    m_mainData.speedRight = _sideSpeed(direction, pathParams.speedNow);
  } else {
    m_mainData.speedLeft = pathParams.speedNow;
    m_mainData.speedRight = pathParams.speedNow;
  }
  // set direction
  if (m_mainData.speedLeft < 0) {
    m_legsValue.fl.direction = -1;
    m_legsValue.rl.direction = -1;
    m_legsValue.el.direction = -1;
  } else if (m_mainData.speedLeft > 0) {
    m_legsValue.fl.direction = 1;
    m_legsValue.rl.direction = 1;
    m_legsValue.el.direction = 1;
  } else {
    m_legsValue.fl.direction = 1;
    m_legsValue.rl.direction = -1;
    m_legsValue.el.direction = 0;
  }
  if (m_mainData.speedRight < 0) {
    m_legsValue.fr.direction = -1;
    m_legsValue.rr.direction = -1;
    m_legsValue.er.direction = -1;
  } else if (m_mainData.speedRight > 0) {
    m_legsValue.fr.direction = 1;
    m_legsValue.rr.direction = 1;
    m_legsValue.er.direction = 1;
  } else {
    m_legsValue.fr.direction = 1;
    m_legsValue.rr.direction = -1;
    m_legsValue.er.direction = 0;
  }
  // target shift
  m_legsValue.fl.shifTarget =  - m_legsValue.fl.direction * pathParams.maximalStep;
  m_legsValue.fr.shifTarget =  - m_legsValue.fr.direction * pathParams.maximalStep;
  m_legsValue.rl.shifTarget =  - m_legsValue.rl.direction * pathParams.maximalStep;
  m_legsValue.rr.shifTarget =  - m_legsValue.rr.direction * pathParams.maximalStep;
  m_legsValue.el.shifTarget =  - m_legsValue.el.direction * pathParams.maximalStep;
  m_legsValue.er.shifTarget =  - m_legsValue.er.direction * pathParams.maximalStep;
  // calculated distance to target
  if (pathParams.stepsDistanceCountEnabled) {
    // step size
    short stepSize = pathParams.maximalStep / pathParams.sizeDevider;
    // update distance to target
    if (pathParams.distanceToTarget > stepSize) {
      pathParams.distanceToTarget -= stepSize;
    } else {
      pathParams.distanceToTarget = 0;
    }
  }
}

// calculate new direction
short calculateNewDirectionPath(short inputState, short wallAngle, short direction) {
  if ((direction < DI_FORWARD_FAR_TURN) && (direction > - DI_FORWARD_FAR_TURN)) {
    // direction is close to the target
    pathParams.onThePath = true;
  }
  if (inputState == IN_NORMAL) {
    // no obstacle
    if (!pathParams.onThePath) {
      // stop turning
      if (direction > DI_FORWARD_OK) {
        direction = DI_FORWARD_OK;
      } else if (direction < - DI_FORWARD_OK) {
        direction = - DI_FORWARD_OK;
      }
      return direction;
    }
    return 0;
  }
  // surface is flat
  // obstacle present
  if (pathParams.onThePath) {
    pathParams.onThePath = false;
    switch (inputState) {
      case IN_OBSTACLE_FRONT:
        {
          if (wallAngle > 0) {
            direction = DI_BACKWARD_TURN;
          } else {
            direction = - DI_BACKWARD_TURN;
          }
        }
      break;
      case IN_OBSTACLE_FRONTLEFT:
        {
          direction = DI_BACKWARD_STAND;
        }
      break;
      case IN_OBSTACLE_FRONTRIGHT:
        {
          direction = - DI_BACKWARD_STAND;
        }
      break;
      case IN_OBSTACLE_LEFT:
        {
          direction = DI_FORWARD_STAND;
        }
      break;
      case IN_OBSTACLE_RIGHT:
        {
          direction = - DI_FORWARD_STAND;
        }
      break;
      case IN_FAR_OBSTACLE_FRONT:
        {
          if (wallAngle > 0) {
            direction = DI_FORWARD_TURN;
          } else {
            direction = - DI_FORWARD_TURN;
          }
        }
      break;
      case IN_FAR_OBSTACLE_LEFT:
        {
          direction = DI_FORWARD_FAR_TURN;
        }
      break;
      case IN_FAR_OBSTACLE_RIGHT:
        {
          direction = - DI_FORWARD_FAR_TURN;
        }
      break;
      default:
      break;
    }
  } else {
    // keep turning
    switch (inputState) {
      case IN_OBSTACLE_FRONT:
        {
          if (direction > 0) {
            direction = DI_BACKWARD_TURN;
          } else {
            direction = - DI_BACKWARD_TURN;
          }
        }
      break;
      case IN_OBSTACLE_FRONTLEFT:
      case IN_OBSTACLE_FRONTRIGHT:
        {
          if (direction > 0) {
            direction = DI_BACKWARD_STAND;
          } else {
            direction = - DI_BACKWARD_STAND;
          }
        }
      break;
      case IN_OBSTACLE_LEFT:
      case IN_OBSTACLE_RIGHT:
        {
          if (direction > 0) {
            direction = DI_FORWARD_STAND;
          } else {
            direction = - DI_FORWARD_STAND;
          }
        }
      break;
      case IN_FAR_OBSTACLE_FRONT:
        {
          if (direction > 0) {
            direction = DI_FORWARD_TURN;
          } else {
            direction = - DI_FORWARD_TURN;
          }
        }
      break;
      case IN_FAR_OBSTACLE_LEFT:
        {
          direction = DI_FORWARD_FAR_TURN;
        }
      break;
      case IN_FAR_OBSTACLE_RIGHT:
        {
          direction = - DI_FORWARD_FAR_TURN;
        }
      break;
      default:
      break;
    }
  }
  return direction;
}

// set distance to target in cm
void setDistancePath(short distance) {
  // convert to mm
  pathParams.distanceToTarget = distance * 10;
}
