/*
Walking Robot Lowrie
Licensed GNU GPLv3 by VN ROBOT INC 2023
Arduino nano
Operates servo motors
*/

// calibration angle
#define SERVO_CALIBRATION_ANGLE_MIN          -15
#define SERVO_CALIBRATION_ANGLE_MAX          15
// nalf distance between motors in mm
#define GEOMETRY_SPACE_L                     9
// extra hight for rear motors
#define GEOMETRY_SPACE_H                     13
// lower leg length
#define LOWER_LEG_NORM                       60
#define LOWER_LEG_LONG                       74
#define LOWER_LEG_LONGEST                    84
// upper leg length
#define UPPER_LEG_NORM                       50

// structure for servo
typedef struct servos {
  bool frontLegsEnable;
  bool rearLegsEnable;
  bool extraLegsEnable;
} servos;

// servo flags
servos servoFlag = {
  false,    // bool frontLegsEnable;
  false,    // bool rearLegsEnable;
  false     // bool extraLegsEnable;
};
// motors attached flag
bool servoAttached = false;
// side flipped flags
short flippedL = 1;
short flippedR = 1;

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
  // calculate Lvalue and angles
  Sval -= GEOMETRY_SPACE_L; // nalf distance between motors in mm
  float Lval = (float)sqrt(Hval * Hval + Sval * Sval);
  float AngleC = (float)((acos(Hval / Lval) * 180) / 3.14);
  if (Sval < 0) {
    AngleC = -AngleC;
  }
  float AngleB = (float)((acos((Lval * Lval + UPPER_LEG_NORM * UPPER_LEG_NORM - LOWER_LEG_NORM * LOWER_LEG_NORM) / (2 * Lval * UPPER_LEG_NORM)) * 180) / 3.14);
  //AngleB = (acos((Lval * Lval - 6125) / (Lval * 140)) * 180) / 3.14;
  return (int)(90 - AngleB - AngleC);
}

// calculate motor 1 and motor 2 angles
short _calculateMotorAngleExtra(int Hval, int Sval, short motorNum) {
  // extra hight for rear motors
  Hval += GEOMETRY_SPACE_H;
  // for first motor mirror shift
  if (motorNum == 1) {
    Sval = -Sval;
  }
  // calculate Lvalue and angles
  Sval -= GEOMETRY_SPACE_L; // nalf distance between motors in mm
  float Lval = (float)sqrt(Hval * Hval + Sval * Sval);
  float AngleC = (float)((acos(Hval / Lval) * 180) / 3.14);
  if (Sval < 0) {
    AngleC = -AngleC;
  }
  float AngleB = (float)((acos((Lval * Lval + UPPER_LEG_NORM * UPPER_LEG_NORM - LOWER_LEG_LONG * LOWER_LEG_LONG) / (2 * Lval * UPPER_LEG_NORM)) * 180) / 3.14);
  //AngleB = (acos((Lval * Lval - 6125) / (Lval * 140)) * 180) / 3.14;
  return (int)(90 - AngleB - AngleC);
}

short _calculateMotorAngleExtra2(int Hval, int Sval, short motorNum) {
  // extra hight for rear motors
  Hval += GEOMETRY_SPACE_H * 2;
  // for first motor mirror shift
  if (motorNum == 1) {
    Sval = -Sval;
  }
  // calculate Lvalue and angles
  Sval -= GEOMETRY_SPACE_L; // nalf distance between motors in mm
  float Lval = (float)sqrt(Hval * Hval + Sval * Sval);
  float AngleC = (float)((acos(Hval / Lval) * 180) / 3.14);
  if (Sval < 0) {
    AngleC = -AngleC;
  }
  float AngleB = (float)((acos((Lval * Lval + UPPER_LEG_NORM * UPPER_LEG_NORM - LOWER_LEG_LONGEST * LOWER_LEG_LONGEST) / (2 * Lval * UPPER_LEG_NORM)) * 180) / 3.14);
  //AngleB = (acos((Lval * Lval - 6125) / (Lval * 140)) * 180) / 3.14;
  return (int)(90 - AngleB - AngleC);
}

// move leg motors.
void _updateLegsGeometry(void) {
  if (servoFlag.frontLegsEnable) {
    m_legsValue.fl.angle1 = flippedL * (_calculateMotorAngle(m_legsValue.fl.hight, m_legsValue.fl.shift, 1));
    m_legsValue.fl.angle2 = - flippedL * (_calculateMotorAngle(m_legsValue.fl.hight, m_legsValue.fl.shift, 2));
    m_legsValue.fr.angle1 = - flippedR * (_calculateMotorAngle(m_legsValue.fr.hight, m_legsValue.fr.shift, 1));
    m_legsValue.fr.angle2 = flippedR * (_calculateMotorAngle(m_legsValue.fr.hight, m_legsValue.fr.shift, 2));
  }
  if (servoFlag.rearLegsEnable) {
    m_legsValue.rl.angle1 = flippedL * (_calculateMotorAngleExtra(m_legsValue.rl.hight, m_legsValue.rl.shift, 1));
    m_legsValue.rl.angle2 = - flippedL * (_calculateMotorAngleExtra(m_legsValue.rl.hight, m_legsValue.rl.shift, 2));
    m_legsValue.rr.angle1 = - flippedR * (_calculateMotorAngleExtra(m_legsValue.rr.hight, m_legsValue.rr.shift, 1));
    m_legsValue.rr.angle2 = flippedR * (_calculateMotorAngleExtra(m_legsValue.rr.hight, m_legsValue.rr.shift, 2));
  }
  if (servoFlag.extraLegsEnable) {
    m_legsValue.el.angle1 = flippedL * (_calculateMotorAngleExtra2(m_legsValue.el.hight, m_legsValue.el.shift, 1));
    m_legsValue.el.angle2 = - flippedL * (_calculateMotorAngleExtra2(m_legsValue.el.hight, m_legsValue.el.shift, 2));
    m_legsValue.er.angle1 = - flippedR * (_calculateMotorAngleExtra2(m_legsValue.er.hight, m_legsValue.er.shift, 1));
    m_legsValue.er.angle2 = flippedR * (_calculateMotorAngleExtra2(m_legsValue.er.hight, m_legsValue.er.shift, 2));
  }
}

// limit angle value
short _limitMotorValue(short mAngle) {
  if (mAngle > 180) {
    mAngle = 180;
  } else if (mAngle < 0) {
    mAngle = 0;
  }
  return mAngle;
}

// do servo pwm cycle 500, 2500
void _doPWMServo(void) {
  if (servoAttached) {
    if (servoFlag.frontLegsEnable) {
      servo_fl_1.write(_limitMotorValue((short)(m_legsValue.fl.calibration1 + m_legsValue.fl.angle1 + m_legsValue.fl.center1)));
      servo_fl_2.write(_limitMotorValue((short)(m_legsValue.fl.calibration2 + m_legsValue.fl.angle2 + m_legsValue.fl.center2)));
      servo_fr_1.write(_limitMotorValue((short)(m_legsValue.fr.calibration1 + m_legsValue.fr.angle1 + m_legsValue.fr.center1)));
      servo_fr_2.write(_limitMotorValue((short)(m_legsValue.fr.calibration2 + m_legsValue.fr.angle2 + m_legsValue.fr.center2)));
    }
    if (servoFlag.rearLegsEnable) {
      servo_rl_1.write(_limitMotorValue((short)(m_legsValue.rl.calibration1 + m_legsValue.rl.angle1 + m_legsValue.rl.center1)));
      servo_rl_2.write(_limitMotorValue((short)(m_legsValue.rl.calibration2 + m_legsValue.rl.angle2 + m_legsValue.rl.center2)));
      servo_rr_1.write(_limitMotorValue((short)(m_legsValue.rr.calibration1 + m_legsValue.rr.angle1 + m_legsValue.rr.center1)));
      servo_rr_2.write(_limitMotorValue((short)(m_legsValue.rr.calibration2 + m_legsValue.rr.angle2 + m_legsValue.rr.center2)));
    }
    if (servoFlag.extraLegsEnable) {
      servo_el_1.write(_limitMotorValue((short)(m_legsValue.el.calibration1 + m_legsValue.el.angle1 + m_legsValue.el.center1)));
      servo_el_2.write(_limitMotorValue((short)(m_legsValue.el.calibration2 + m_legsValue.el.angle2 + m_legsValue.el.center2)));
      servo_er_1.write(_limitMotorValue((short)(m_legsValue.er.calibration1 + m_legsValue.er.angle1 + m_legsValue.er.center1)));
      servo_er_2.write(_limitMotorValue((short)(m_legsValue.er.calibration2 + m_legsValue.er.angle2 + m_legsValue.er.center2)));
    }
  }
}

// fast motor move
void _moveServosQuick(short mValue1, short mValue2) {
  if (servoAttached) {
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
    if (servoFlag.extraLegsEnable) {
      m_legsValue.el.angle1 = mValue1;
      m_legsValue.el.angle2 = - mValue1;
      m_legsValue.er.angle1 = - mValue2;
      m_legsValue.er.angle2 = mValue2;
    }
  }
  _doPWMServo();
}

// attach servo motors
void attachServo(bool frontE, bool rearE, bool extraE) {
  servoFlag.frontLegsEnable = frontE;
  servoFlag.rearLegsEnable = rearE;
  servoFlag.extraLegsEnable = extraE;
  // correct center value for center motor
  if (!servoAttached) {
    // init motors one by one
    if (servoFlag.frontLegsEnable) {
      servo_fl_1.attach(FL1_MOTOR, 500, 2500);
      servo_fl_1.write(m_legsValue.fl.center1);
      delay(100);
      servo_fr_1.attach(FR1_MOTOR, 500, 2500);
      servo_fr_1.write(m_legsValue.fr.center1);
      delay(100);
      servo_fl_2.attach(FL2_MOTOR, 500, 2500);
      servo_fl_2.write(m_legsValue.fl.center2);
      delay(100);
      servo_fr_2.attach(FR2_MOTOR, 500, 2500);
      servo_fr_2.write(m_legsValue.fr.center2);
      delay(100);
    }
    if (servoFlag.rearLegsEnable) {
      servo_rl_1.attach(RL1_MOTOR, 500, 2500);
      servo_rl_1.write(m_legsValue.rl.center1);
      delay(100);
      servo_rr_1.attach(RR1_MOTOR, 500, 2500);
      servo_rr_1.write(m_legsValue.rr.center1);
      delay(100);
      servo_rl_2.attach(RL2_MOTOR, 500, 2500);
      servo_rl_2.write(m_legsValue.rl.center2);
      delay(100);
      servo_rr_2.attach(RR2_MOTOR, 500, 2500);
      servo_rr_2.write(m_legsValue.rr.center2);
      delay(100);
    }
    if (servoFlag.extraLegsEnable) {
      servo_el_1.attach(EL1_MOTOR, 500, 2500);
      servo_el_1.write(m_legsValue.el.center1);
      delay(100);
      servo_el_2.attach(EL2_MOTOR, 500, 2500);
      servo_el_2.write(m_legsValue.el.center2);
      delay(100);
      servo_er_1.attach(ER1_MOTOR, 500, 2500);
      servo_er_1.write(m_legsValue.er.center1);
      delay(100);
      servo_er_2.attach(ER2_MOTOR, 500, 2500);
      servo_er_2.write(m_legsValue.er.center2);
      delay(100);
    }
    servoAttached = true;
  }
}

// init servo motors
void initServo(bool calibrationMode) {
  if (servoAttached) {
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
      m_legsValue.el.calibration1 = 0;
      m_legsValue.el.calibration2 = 0;
      m_legsValue.er.calibration1 = 0;
      m_legsValue.er.calibration2 = 0;
      m_legsValue.fl.angle1 = 0;
      m_legsValue.fl.angle2 = 0;
      m_legsValue.fr.angle1 = 0;
      m_legsValue.fr.angle2 = 0;
      m_legsValue.rl.angle1 = 0;
      m_legsValue.rl.angle2 = 0;
      m_legsValue.rr.angle1 = 0;
      m_legsValue.rr.angle2 = 0;
      m_legsValue.el.angle1 = 0;
      m_legsValue.el.angle2 = 0;
      m_legsValue.er.angle1 = 0;
      m_legsValue.er.angle2 = 0;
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
            if (servoFlag.extraLegsEnable) {
              m_legsValue.el.calibration1 ++;
              if (m_legsValue.el.calibration1 > SERVO_CALIBRATION_ANGLE_MAX) {
                m_legsValue.el.calibration1 = SERVO_CALIBRATION_ANGLE_MIN;
              }
            } else {
              calibrationStage ++;
            }
          }
          break;
          case 6:
          {
            if (servoFlag.extraLegsEnable) {
              m_legsValue.el.calibration2 ++;
              if (m_legsValue.el.calibration2 > SERVO_CALIBRATION_ANGLE_MAX) {
                m_legsValue.el.calibration2 = SERVO_CALIBRATION_ANGLE_MIN;
              }
            } else {
              calibrationStage ++;
            }
          }
          break;
          case 7:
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
          case 8:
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
          case 9:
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
          case 10:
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
          case 11:
          {
            if (servoFlag.extraLegsEnable) {
              m_legsValue.er.calibration1 ++;
              if (m_legsValue.er.calibration1 > SERVO_CALIBRATION_ANGLE_MAX) {
                m_legsValue.er.calibration1 = SERVO_CALIBRATION_ANGLE_MIN;
              }
            } else {
              calibrationStage ++;
            }
          }
          break;
          case 12:
          {
            if (servoFlag.extraLegsEnable) {
              m_legsValue.er.calibration2 ++;
              if (m_legsValue.er.calibration2 > SERVO_CALIBRATION_ANGLE_MAX) {
                m_legsValue.er.calibration2 = SERVO_CALIBRATION_ANGLE_MIN;
              }
            } else {
              calibrationStage ++;
            }
          }
          break;
          case 13:
          {
            EEPROM.update(1, (unsigned char)(m_legsValue.fl.calibration1 + 128));
            EEPROM.update(2, (unsigned char)(m_legsValue.fl.calibration2 + 128));
            EEPROM.update(3, (unsigned char)(m_legsValue.fr.calibration1 + 128));
            EEPROM.update(4, (unsigned char)(m_legsValue.fr.calibration2 + 128));
            EEPROM.update(5, (unsigned char)(m_legsValue.rl.calibration1 + 128));
            EEPROM.update(6, (unsigned char)(m_legsValue.rl.calibration2 + 128));
            EEPROM.update(7, (unsigned char)(m_legsValue.rr.calibration1 + 128));
            EEPROM.update(8, (unsigned char)(m_legsValue.rr.calibration2 + 128));
            EEPROM.update(9, (unsigned char)(m_legsValue.el.calibration1 + 128));
            EEPROM.update(10, (unsigned char)(m_legsValue.el.calibration2 + 128));
            EEPROM.update(11, (unsigned char)(m_legsValue.er.calibration1 + 128));
            EEPROM.update(12, (unsigned char)(m_legsValue.er.calibration2 + 128));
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
    m_legsValue.el.calibration1 = (short)(EEPROM.read(9) - 128);
    m_legsValue.el.calibration2 = (short)(EEPROM.read(10) - 128);
    m_legsValue.er.calibration1 = (short)(EEPROM.read(11) - 128);
    m_legsValue.er.calibration2 = (short)(EEPROM.read(12) - 128);
    _doPWMServo();
    delay(100);
  }
}

// detach hardware
void detachServo(void) {
  if (servoAttached) {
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
    if (servoFlag.extraLegsEnable) {
      servo_el_1.detach();
      servo_el_2.detach();
      servo_er_1.detach();
      servo_er_2.detach();
    }
  }
  servoAttached = false;
  delay(1000);
}

// linear motor move
void setServo(short hi1, short hi2, short timeDelay) {
  if (servoAttached) {
    m_legsValue.fl.shift = -WALK_SHIFT_MAX;
    m_legsValue.fr.shift = -WALK_SHIFT_MAX;
    m_legsValue.rl.shift = 0;
    m_legsValue.rr.shift = 0;
    m_legsValue.el.shift = WALK_SHIFT_MAX;
    m_legsValue.er.shift = WALK_SHIFT_MAX;
    m_legsValue.fl.hight = hi1;
    m_legsValue.fr.hight = hi2;
    m_legsValue.rl.hight = hi1;
    m_legsValue.rr.hight = hi2;
    m_legsValue.el.hight = hi1;
    m_legsValue.er.hight = hi2;
    _updateLegsGeometry();
    _doPWMServo();
    delay(timeDelay);
  }
}

// set servo motors
void setServoQuick(short angleL, short angleR, short timeDelay) {
  if (servoAttached) {
    _moveServosQuick(angleL, angleR);
    delay(timeDelay);
  }
}

// move leg motors.
void updateLegsServoCount(void) {
  if (servoAttached) {
    _updateLegsGeometry();
    _doPWMServo();
  }
}
