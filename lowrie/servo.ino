/*
Walking Robot Lowrie
Licensed GNU GPLv3 by VN ROBOT INC 2023
Arduino nano
Operates servo motors
*/

// calibration angle
#define SERVO_CALIBRATION_ANGLE_MIN          -15
#define SERVO_CALIBRATION_ANGLE_MAX          15
// lower leg length
#define LOWER_LEG_NORM                       60
// upper leg length
#define UPPER_LEG_NORM                       50

// structure for servo
typedef struct servos {
  bool frontLegsEnable;
  bool rearLegsEnable;
  short flippedL;
  short flippedR;
} servos;

// servo flags
servos servoFlag = {
  true,    // bool frontLegsEnable;
  true,    // bool rearLegsEnable;
  1,       // short flippedL;
  1        // short flippedR;
};

/*
uses
m_legsValue
m_getButtonPressed()
*/

// calculate motor 1 and motor 2 angles
short _calculateMotorAngle(int Hval, int Sval, short motorNum) {
  // for first motor mirror shift
  if (motorNum == 1) {
    Sval = -Sval;
  }
  float Lval = (float)sqrt(Hval * Hval + Sval * Sval);
  float AngleC = (float)((acos(Hval / Lval) * 180) / 3.14);
  if (Sval < 0) {
    AngleC = -AngleC;
  }
  float AngleB = (float)((acos((Lval * Lval + UPPER_LEG_NORM * UPPER_LEG_NORM - LOWER_LEG_NORM * LOWER_LEG_NORM) / (2 * Lval * UPPER_LEG_NORM)) * 180) / 3.14);
  //AngleB = (acos((Lval * Lval - 6125) / (Lval * 140)) * 180) / 3.14;
  return (int)(90 - AngleB - AngleC);
}

// move leg motors.
void _updateLegsGeometry(bool wakingMode) {
  if (wakingMode) {
    if (servoFlag.frontLegsEnable) {
      if ((m_legsValue.fl.state != LEG_LIFTED) && (m_legsValue.fl.state != LEG_LIFTING)) {
        m_legsValue.fl.angle1 = servoFlag.flippedL * (_calculateMotorAngle(m_legsValue.fl.hight, m_legsValue.fl.shift, 1));
        m_legsValue.fl.angle2 = - servoFlag.flippedL * (_calculateMotorAngle(m_legsValue.fl.hight, m_legsValue.fl.shift, 2));
      } else {
        m_legsValue.fl.angle2 = -90;
        m_legsValue.fl.angle1 += 40;
      }
      m_legsValue.fr.angle1 = - servoFlag.flippedR * (_calculateMotorAngle(m_legsValue.fr.hight, m_legsValue.fr.shift, 1));
      m_legsValue.fr.angle2 = servoFlag.flippedR * (_calculateMotorAngle(m_legsValue.fr.hight, m_legsValue.fr.shift, 2));
    }
    if (servoFlag.rearLegsEnable) {
      m_legsValue.rl.angle1 = servoFlag.flippedL * (_calculateMotorAngle(m_legsValue.rl.hight, m_legsValue.rl.shift, 1));
      m_legsValue.rl.angle2 = - servoFlag.flippedL * (_calculateMotorAngle(m_legsValue.rl.hight, m_legsValue.rl.shift, 2));
      m_legsValue.rr.angle1 = - servoFlag.flippedR * (_calculateMotorAngle(m_legsValue.rr.hight, m_legsValue.rr.shift, 1));
      m_legsValue.rr.angle2 = servoFlag.flippedR * (_calculateMotorAngle(m_legsValue.rr.hight, m_legsValue.rr.shift, 2));
    }
  } else {
    m_legsValue.fl.angle1 += 10;
    m_legsValue.fl.angle2 = m_legsValue.fl.angle1 + 90;
  }
}

// limit angle value
short _limitMotorValue(short mAngle, int analogAngle) {
  bool skipZero = false;
  float aAngle = (float)mAngle * 2.84;
  short target = (short)aAngle;
  if (target > 1019) {
    target = 5;
    skipZero = true;
  } else if (target < 5) {
    target = 1019;
    skipZero = true;
  }
  short speed = target - analogAngle;
  if (speed < 0) {
    // turn left
    if (speed < -640) {
      skipZero = true;
    }
    speed /= 16;
    if (speed < -10) {
      speed = -10;
    }
  }
  if (speed > 0) {
    // turn right
    if (speed > 640) {
      skipZero = true;
    }
    speed /= 16;
    if (speed > 10) {
      speed = 10;
    }
  }
  if (skipZero) {
    speed = -speed;
  }
  return 90 + speed;
}

// do servo pwm cycle 500, 2500
void _doPWMServo(void) {
  if (servoFlag.frontLegsEnable) {
    if (m_legsValue.fl.swapped) {
      servo_fl_1.write(_limitMotorValue((m_legsValue.fl.calibration1 + m_legsValue.fl.angle2 + m_legsValue.fl.center2), analogRead(A0)));
      servo_fl_2.write(_limitMotorValue((m_legsValue.fl.calibration2 + m_legsValue.fl.angle1 + m_legsValue.fl.center1), analogRead(A1)));
    } else {
      servo_fl_1.write(_limitMotorValue((m_legsValue.fl.calibration1 + m_legsValue.fl.angle1 + m_legsValue.fl.center1), analogRead(A0)));
      servo_fl_2.write(_limitMotorValue((m_legsValue.fl.calibration2 + m_legsValue.fl.angle2 + m_legsValue.fl.center2), analogRead(A1)));
    }
    if (m_legsValue.fr.swapped) {
      servo_fr_1.write(_limitMotorValue((m_legsValue.fr.calibration1 + m_legsValue.fr.angle2 + m_legsValue.fr.center2), analogRead(A2)));
      servo_fr_2.write(_limitMotorValue((m_legsValue.fr.calibration2 + m_legsValue.fr.angle1 + m_legsValue.fr.center1), analogRead(A3)));
    } else {
      servo_fr_1.write(_limitMotorValue((m_legsValue.fr.calibration1 + m_legsValue.fr.angle1 + m_legsValue.fr.center1), analogRead(A2)));
      servo_fr_2.write(_limitMotorValue((m_legsValue.fr.calibration2 + m_legsValue.fr.angle2 + m_legsValue.fr.center2), analogRead(A3)));
    }
  }
  if (servoFlag.rearLegsEnable) {
    if (m_legsValue.rl.swapped) {
      servo_rl_1.write(_limitMotorValue((m_legsValue.rl.calibration1 + m_legsValue.rl.angle2 + m_legsValue.rl.center2), analogRead(A4)));
      servo_rl_2.write(_limitMotorValue((m_legsValue.rl.calibration2 + m_legsValue.rl.angle1 + m_legsValue.rl.center1), analogRead(A5)));
    } else {
      servo_rl_1.write(_limitMotorValue((m_legsValue.rl.calibration1 + m_legsValue.rl.angle1 + m_legsValue.rl.center1), analogRead(A4)));
      servo_rl_2.write(_limitMotorValue((m_legsValue.rl.calibration2 + m_legsValue.rl.angle2 + m_legsValue.rl.center2), analogRead(A5)));
    }
    if (m_legsValue.rr.swapped) {
      servo_rr_1.write(_limitMotorValue((m_legsValue.rr.calibration1 + m_legsValue.rr.angle2 + m_legsValue.rr.center2), analogRead(A6)));
      servo_rr_2.write(_limitMotorValue((m_legsValue.rr.calibration2 + m_legsValue.rr.angle1 + m_legsValue.rr.center1), analogRead(A7)));
    } else {
      servo_rr_1.write(_limitMotorValue((m_legsValue.rr.calibration1 + m_legsValue.rr.angle1 + m_legsValue.rr.center1), analogRead(A6)));
      servo_rr_2.write(_limitMotorValue((m_legsValue.rr.calibration2 + m_legsValue.rr.angle2 + m_legsValue.rr.center2), analogRead(A7)));
    }
  }
}

// fast motor move
void _moveServosQuick(short mValue1, short mValue2) {
  if (servoFlag.frontLegsEnable) {
    m_legsValue.fl.angle1 = mValue1;
    m_legsValue.fl.angle2 = - mValue1;
    m_legsValue.fr.angle1 = - mValue2;
    m_legsValue.fr.angle2 = mValue2;
  }
  if (servoFlag.rearLegsEnable) {
    m_legsValue.rl.angle1 = mValue1;
    m_legsValue.rl.angle2 = - mValue1;
    m_legsValue.rr.angle1 = - mValue2;
    m_legsValue.rr.angle2 = mValue2;
  }
  _doPWMServo();
}

// attach servo motors
void attachServo(bool frontE, bool rearE) {
  servoFlag.frontLegsEnable = frontE;
  servoFlag.rearLegsEnable = rearE;
  // init motors one by one
  if (servoFlag.frontLegsEnable) {
    servo_fl_1.attach(FL1_MOTOR, 500, 2500);
    servo_fl_1.write(90);
    delay(100);
    servo_fr_1.attach(FR1_MOTOR, 500, 2500);
    servo_fr_1.write(90);
    delay(100);
    servo_fl_2.attach(FL2_MOTOR, 500, 2500);
    servo_fl_2.write(90);
    delay(100);
    servo_fr_2.attach(FR2_MOTOR, 500, 2500);
    servo_fr_2.write(90);
    delay(100);
  }
  if (servoFlag.rearLegsEnable) {
    servo_rl_1.attach(RL1_MOTOR, 500, 2500);
    servo_rl_1.write(90);
    delay(100);
    servo_rr_1.attach(RR1_MOTOR, 500, 2500);
    servo_rr_1.write(90);
    delay(100);
    servo_rl_2.attach(RL2_MOTOR, 500, 2500);
    servo_rl_2.write(90);
    delay(100);
    servo_rr_2.attach(RR2_MOTOR, 500, 2500);
    servo_rr_2.write(90);
    delay(100);
  }
}

// init servo motors
void initServo(bool calibrationMode) {
  // check for calibration mode
  if (calibrationMode) {
    // do calibration
    short calibrationStage = 0;
    m_legsValue.fl.calibration1 = 0;
    m_legsValue.fl.calibration2 = 0;
    m_legsValue.fr.calibration1 = 0;
    m_legsValue.fr.calibration2 = 0;
    m_legsValue.rl.calibration1 = 0;
    m_legsValue.rl.calibration2 = 0;
    m_legsValue.rr.calibration1 = 0;
    m_legsValue.rr.calibration2 = 0;
    m_legsValue.fl.angle1 = 0;
    m_legsValue.fl.angle2 = 0;
    m_legsValue.fr.angle1 = 0;
    m_legsValue.fr.angle2 = 0;
    m_legsValue.rl.angle1 = 0;
    m_legsValue.rl.angle2 = 0;
    m_legsValue.rr.angle1 = 0;
    m_legsValue.rr.angle2 = 0;
    // motors one by one
    while (calibrationMode) {
      _doPWMServo();
      delay(200);
      // check button press
      if (m_getButtonPressed()) {
        calibrationStage ++;
      }
      switch (calibrationStage) {
        case 0:
          // assembly stage. do nothing
        break;
        case 1:
        {
          if (servoFlag.frontLegsEnable) {
            m_legsValue.fl.calibration1 ++;
            if (m_legsValue.fl.calibration1 > SERVO_CALIBRATION_ANGLE_MAX) {
              m_legsValue.fl.calibration1 = SERVO_CALIBRATION_ANGLE_MIN;
            }
          } else {
            calibrationStage ++;
          }
        }
        break;
        case 2:
        {
          if (servoFlag.frontLegsEnable) {
            m_legsValue.fl.calibration2 ++;
            if (m_legsValue.fl.calibration2 > SERVO_CALIBRATION_ANGLE_MAX) {
              m_legsValue.fl.calibration2 = SERVO_CALIBRATION_ANGLE_MIN;
            }
          } else {
            calibrationStage ++;
          }
        }
        break;
        case 3:
        {
          if (servoFlag.rearLegsEnable) {
            m_legsValue.rl.calibration1 ++;
            if (m_legsValue.rl.calibration1 > SERVO_CALIBRATION_ANGLE_MAX) {
              m_legsValue.rl.calibration1 = SERVO_CALIBRATION_ANGLE_MIN;
            }
          } else {
            calibrationStage ++;
          }
        }
        break;
        case 4:
        {
          if (servoFlag.rearLegsEnable) {
            m_legsValue.rl.calibration2 ++;
            if (m_legsValue.rl.calibration2 > SERVO_CALIBRATION_ANGLE_MAX) {
              m_legsValue.rl.calibration2 = SERVO_CALIBRATION_ANGLE_MIN;
            }
          } else {
            calibrationStage ++;
          }
        }
        break;
        case 5:
        {
          if (servoFlag.frontLegsEnable) {
            m_legsValue.fr.calibration1 ++;
            if (m_legsValue.fr.calibration1 > SERVO_CALIBRATION_ANGLE_MAX) {
              m_legsValue.fr.calibration1 = SERVO_CALIBRATION_ANGLE_MIN;
            }
          } else {
            calibrationStage ++;
          }
        }
        break;
        case 6:
        {
          if (servoFlag.frontLegsEnable) {
            m_legsValue.fr.calibration2 ++;
            if (m_legsValue.fr.calibration2 > SERVO_CALIBRATION_ANGLE_MAX) {
              m_legsValue.fr.calibration2 = SERVO_CALIBRATION_ANGLE_MIN;
            }
          } else {
            calibrationStage ++;
          }
        }
        break;
        case 7:
        {
          if (servoFlag.rearLegsEnable) {
            m_legsValue.rr.calibration1 ++;
            if (m_legsValue.rr.calibration1 > SERVO_CALIBRATION_ANGLE_MAX) {
              m_legsValue.rr.calibration1 = SERVO_CALIBRATION_ANGLE_MIN;
            }
          } else {
            calibrationStage ++;
          }
        }
        break;
        case 8:
        {
          if (servoFlag.rearLegsEnable) {
            m_legsValue.rr.calibration2 ++;
            if (m_legsValue.rr.calibration2 > SERVO_CALIBRATION_ANGLE_MAX) {
              m_legsValue.rr.calibration2 = SERVO_CALIBRATION_ANGLE_MIN;
            }
          } else {
            calibrationStage ++;
          }
        }
        break;
        case 9:
        {
          EEPROM.update(1, (unsigned char)(m_legsValue.fl.calibration1 + 128));
          EEPROM.update(2, (unsigned char)(m_legsValue.fl.calibration2 + 128));
          EEPROM.update(3, (unsigned char)(m_legsValue.fr.calibration1 + 128));
          EEPROM.update(4, (unsigned char)(m_legsValue.fr.calibration2 + 128));
          EEPROM.update(5, (unsigned char)(m_legsValue.rl.calibration1 + 128));
          EEPROM.update(6, (unsigned char)(m_legsValue.rl.calibration2 + 128));
          EEPROM.update(7, (unsigned char)(m_legsValue.rr.calibration1 + 128));
          EEPROM.update(8, (unsigned char)(m_legsValue.rr.calibration2 + 128));
          calibrationStage ++;
          calibrationMode = false;
        }
        break;
        default:
        break;
      }
    }
  }
  // read calibration
  m_legsValue.fl.calibration1 = (short)(EEPROM.read(1) - 128);
  m_legsValue.fl.calibration2 = (short)(EEPROM.read(2) - 128);
  m_legsValue.fr.calibration1 = (short)(EEPROM.read(3) - 128);
  m_legsValue.fr.calibration2 = (short)(EEPROM.read(4) - 128);
  m_legsValue.rl.calibration1 = (short)(EEPROM.read(5) - 128);
  m_legsValue.rl.calibration2 = (short)(EEPROM.read(6) - 128);
  m_legsValue.rr.calibration1 = (short)(EEPROM.read(7) - 128);
  m_legsValue.rr.calibration2 = (short)(EEPROM.read(8) - 128);
  _doPWMServo();
  delay(100);
}

// detach hardware
void detachServo(void) {
  if (servoFlag.frontLegsEnable) {
    servo_fl_1.detach();
    servo_fr_1.detach();
    servo_fl_2.detach();
    servo_fr_2.detach();
  }
  if (servoFlag.rearLegsEnable) {
    servo_rl_1.detach();
    servo_rr_1.detach();
    servo_rl_2.detach();
    servo_rr_2.detach();
  }
  delay(1000);
}

// linear motor move
void setServo(short hi1, short hi2, short timeDelay) {
  m_legsValue.fl.shift = 0;
  m_legsValue.fr.shift = 0;
  m_legsValue.rl.shift = 0;
  m_legsValue.rr.shift = 0;
  m_legsValue.fl.hight = hi1;
  m_legsValue.fr.hight = hi2;
  m_legsValue.rl.hight = hi1;
  m_legsValue.rr.hight = hi2;
  _updateLegsGeometry(true);
  _doPWMServo();
  delay(timeDelay);
}

// set servo motors
void setServoQuick(short angleL, short angleR, short timeDelay) {
  _moveServosQuick(angleL, angleR);
  delay(timeDelay);
}

// move leg motors.
void updateLegsServoCount(bool wakingMode) {
  _updateLegsGeometry(wakingMode);
  _doPWMServo();
}
