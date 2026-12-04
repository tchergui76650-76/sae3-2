// Tumbller : equilibrage autonome + redressement par balancier avec S2
// Arduino Uno / ATmega328P - MPU6050 - driver moteur double

#include <Arduino.h>
#include <Wire.h>
#include <avr/interrupt.h>

#define AIN1 7
#define PWMA_LEFT 5
#define BIN1 12
#define PWMB_RIGHT 6
#define STBY_PIN 8
#define ENCODER_LEFT_A_PIN 2
#define S2_BUTTON_PIN 10
#define MPU_ADDR 0x68

enum MOTION_MODE {
  STANDBY,      
  STOP,         
  START,         
  RECOVER_WAIT, 
  RECOVER     
};

volatile MOTION_MODE motion_mode = STOP;
volatile bool startupLock = true;

// PARAMETRES DE REDRESSEMENT
unsigned long recoveryStartTime = 0;
unsigned long recoveryPhaseTime = 0;
const unsigned long recoveryWaitMs = 1500;
const unsigned long recoveryPhaseMs = 300;
const int recoverySpeed = 25;
int recoveryDirection = 1;


// MPU6050
void mpuWrite(uint8_t reg, uint8_t value) 
{
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}

// Initialisation du MPU6050
void mpuInit() 
{
  mpuWrite(0x6B, 0x01);
  mpuWrite(0x1B, 0x00);
  mpuWrite(0x1C, 0x00);
}

// Lecture des donnees brutes du MPU6050
bool mpuRead(int16_t &ax, int16_t &ay, int16_t &az,
             int16_t &gx, int16_t &gy, int16_t &gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0)
    return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)14) != 14)
    return false;
  int16_t v[7];
  for (uint8_t i = 0; i < 7; ++i) {
    uint8_t hi = Wire.read();
    uint8_t lo = Wire.read();
    v[i] = (int16_t)((uint16_t)hi << 8 | lo);
  }
  ax = v[0];
  ay = v[1];
  az = v[2];
  gx = v[4];
  gy = v[5];
  gz = v[6];
  return true;
}


// FILTRE DE KALMAN
class KalmanFilter {
public:
  float Gyro_x, Gyro_z, angle = 0;
  void update(int16_t ax, int16_t ay, int16_t az,
              int16_t gx, int16_t gz);
private:
  float q_bias = 0;
  float P[2][2] = {
    {1, 0},
    {0, 1}
  };
};


// Mise a jour du filtre de Kalman
void KalmanFilter::update(int16_t ax, int16_t ay, int16_t az,
                          int16_t gx, int16_t gz) {
  const float dt = 0.005f;
  const float QA = 0.001f;
  const float QG = 0.005f;
  const float RA = 0.5f;
  float measured = atan2((float)ay, (float)az) * 57.3f;
  Gyro_x = (gx - 128.1f) / 131.0f;
  float rate = Gyro_x - q_bias;
  angle += rate * dt;
  float error = measured - angle;
  float p00 = P[0][0] + (QA - P[0][1] - P[1][0]) * dt;
  float p01 = P[0][1] - P[1][1] * dt;
  float p10 = P[1][0] - P[1][1] * dt;
  float p11 = P[1][1] + QG * dt;
  float k0 = p00 / (RA + p00);
  float k1 = p10 / (RA + p00);
  P[0][0] = p00 - k0 * p00;
  P[0][1] = p01 - k0 * p01;
  P[1][0] = p10 - k1 * p00;
  P[1][1] = p11 - k1 * p01;
  angle += k0 * error;
  q_bias += k1 * error;
  Gyro_z = -gz / 131.0f;
}

KalmanFilter kalman;
int16_t ax, ay, az, gx, gy, gz;


// ENCODEURS
volatile unsigned long encL = 0;
volatile unsigned long encR = 0;
int encSpeedL = 0;
int encSpeedR = 0;
int speedPeriod = 0;


// REGLAGES DES REGULATEURS
double kp_balance = 55;
double kd_balance = 0.75;
double kp_speed = 10;
double ki_speed = 0.26;
double kd_turn = 0.5;
double angle_zero = 0;
double angular_velocity_zero = 0;
double speedOutput = 0;
double turnOutput = 0;
double speedIntegral = 0;
double speedFilter = 0;
double oldSpeedFilter = 0;
int targetSpeed = 0;
int targetTurn = 0;
double pwmL = 0;
double pwmR = 0;
float balanceAngle = 0;
const int8_t angleMin = -22;
const int8_t angleMax = 22;


// ARRET DES MOTEURS
void carStop() {
  digitalWrite(AIN1, HIGH);
  digitalWrite(BIN1, LOW);
  digitalWrite(STBY_PIN, HIGH);
  analogWrite(PWMA_LEFT, 0);
  analogWrite(PWMB_RIGHT, 0);
}


// EQUILIBRAGE ET COMMANDE DES MOTEURS

void balanceCar() {
  sei();
  encSpeedL += pwmL < 0 ? -(long)encL : (long)encL;
  encSpeedR += pwmR < 0 ? -(long)encR : (long)encR;
  encL = 0;
  encR = 0;
  if (!mpuRead(ax, ay, az, gx, gy, gz)) {
    carStop();
    return;
  }
  kalman.update(ax, ay, az, gx, gz);
  balanceAngle = kalman.angle;


  // DETECTION DE LA POSITION DE DEPART
  // Au demarrage, le robot est en position couchee. Les moteurs restent arretes.
  // Si le robot est redresse manuellement et reste dans une plage de +/- 8 degres pendant 100 cycles, l'equilibrage normal est automatiquement active.
  static uint8_t uprightTicks = 0;
  if (motion_mode == STOP && startupLock) {
    if (balanceAngle >= -8 && balanceAngle <= 8) {
      if (uprightTicks < 100)
        ++uprightTicks;
      if (uprightTicks >= 100) {
        uprightTicks = 0;
        startupLock = false;
        speedIntegral = 0;
        speedFilter = 0;
        oldSpeedFilter = 0;
        speedOutput = 0;
        turnOutput = 0;
        targetSpeed = 0;
        targetTurn = 0;
        encSpeedL = 0;
        encSpeedR = 0;
        motion_mode = STANDBY;
      }
    } else {
      uprightTicks = 0;
    }
    if (motion_mode == STOP) {
      carStop();
      return;
    }
  }

  
  // ATTENTE APRES APPUI SUR S2
  if (motion_mode == RECOVER_WAIT) {
    carStop();
    return;
  }

  
  // DETECTION DU RETOUR A LA VERTICALE
  // APRES UNE TENTATIVE DE REDRESSEMENT
  if (motion_mode == RECOVER ||
      (motion_mode == STOP && !startupLock)) {
    if (balanceAngle >= -8 && balanceAngle <= 8) {
      if (uprightTicks < 100)
        ++uprightTicks;
      if (uprightTicks >= 100) {
        speedIntegral = 0;
        speedFilter = 0;
        oldSpeedFilter = 0;
        speedOutput = 0;
        turnOutput = 0;
        targetSpeed = 0;
        targetTurn = 0;
        encSpeedL = 0;
        encSpeedR = 0;
        uprightTicks = 0;
        motion_mode = STANDBY;
      }
    } else {
      uprightTicks = 0;
    }
  } else {
    uprightTicks = 0;
  }


  // REGULATEUR D'EQUILIBRAGE PD
  double balanceOutput =
      kp_balance * (balanceAngle - angle_zero)
    + kd_balance * (kalman.Gyro_x - angular_velocity_zero);


  // REGULATEUR DE VITESSE PI ET ROTATION
  if (++speedPeriod >= 8) {
    speedPeriod = 0;
    double carSpeed = (encSpeedL + encSpeedR) * 0.5;
    encSpeedL = 0;
    encSpeedR = 0;
    speedFilter = oldSpeedFilter * 0.7 + carSpeed * 0.3;
    oldSpeedFilter = speedFilter;
    speedIntegral = constrain(
      speedIntegral + speedFilter - targetSpeed,
      -3000, 3000
    );
    speedOutput =
      -kp_speed * speedFilter
      -ki_speed * speedIntegral;
    turnOutput = targetTurn + kd_turn * kalman.Gyro_z;
  }


  // CALCUL DES COMMANDES PWM
  pwmL = constrain(
    balanceOutput - speedOutput - turnOutput,
    -255, 255
  );
  pwmR = constrain(
    balanceOutput - speedOutput + turnOutput,
    -255, 255
  );


  // SECURITE EN CAS DE CHUTE
  if (motion_mode != START &&
      motion_mode != STOP &&
      motion_mode != RECOVER_WAIT &&
      motion_mode != RECOVER &&
      (balanceAngle < angleMin || balanceAngle > angleMax)) {
    motion_mode = STOP;
    carStop();
  }


  // MODE STOP
  if (motion_mode == STOP) {
    speedIntegral = 0;
    targetSpeed = 0;
    pwmL = 0;
    pwmR = 0;
    carStop();
    return;
  }


  // COMMANDE DES MOTEURS
  digitalWrite(AIN1, pwmL < 0);
  analogWrite(
    PWMA_LEFT,
    (int)(pwmL < 0 ? -pwmL : pwmL)
  );
  digitalWrite(BIN1, pwmR < 0);
  analogWrite(
    PWMB_RIGHT,
    (int)(pwmR < 0 ? -pwmR : pwmR)
  );
}


// ENCODEUR GAUCHE
void encoderLeft() {
  ++encL;
}


// TIMER 2 : INTERRUPTION TOUTES LES 1 MS

volatile uint8_t timerTicks = 0;
void setupBalanceTimer() {
  TCCR2A = 0;
  TCCR2B = _BV(CS22);
  TCNT2 = 6;
  TIMSK2 |= _BV(TOIE2);
}
ISR(TIMER2_OVF_vect) {
  TCNT2 = 6;
  if (++timerTicks >= 5) {
    timerTicks = 0;
    balanceCar();
  }
}


// ENCODEUR DROIT
ISR(PCINT2_vect) {
  static uint8_t previous = 0;
  uint8_t current = PIND & _BV(PD4);
  if (current != previous) {
    ++encR;
    previous = current;
  }
}


// INITIALISATION
void setup() {
  pinMode(AIN1, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(PWMA_LEFT, OUTPUT);
  pinMode(PWMB_RIGHT, OUTPUT);
  pinMode(STBY_PIN, OUTPUT);
  pinMode(S2_BUTTON_PIN, INPUT_PULLUP);


  // DEMARRAGE EN MODE COUCHE
  motion_mode = STOP;
  startupLock = true;
  carStop();


  // INITIALISATION DU MPU6050
  Wire.begin();
  mpuInit();


  // INITIALISATION DES ENCODEURS
  attachInterrupt(
    digitalPinToInterrupt(ENCODER_LEFT_A_PIN),
    encoderLeft,
    CHANGE
  );
  PCICR |= _BV(PCIE2);
  PCMSK2 |= _BV(PCINT20);


  // DEMARRAGE DU TIMER
  setupBalanceTimer();
}


// BOUCLE PRINCIPALE
void loop() {


  // DETECTION DU BOUTON S2 AVEC ANTI-REBOND
  static bool lastReading = HIGH;
  static bool stableState = HIGH;
  static unsigned long debounceTime = 0;
  bool reading = digitalRead(S2_BUTTON_PIN);
  if (reading != lastReading) {
    lastReading = reading;
    debounceTime = millis();
  }
  if (millis() - debounceTime >= 30 &&
      reading != stableState) {
    stableState = reading;


    // APPUI SUR S2 LORSQUE LE ROBOT EST EN STOP
    if (stableState == LOW && motion_mode == STOP) {
      startupLock = false;
      recoveryStartTime = millis();
      speedIntegral = 0;
      speedFilter = 0;
      oldSpeedFilter = 0;
      speedOutput = 0;
      turnOutput = 0;
      targetSpeed = 0;
      targetTurn = 0;
      encSpeedL = 0;
      encSpeedR = 0;
      motion_mode = RECOVER_WAIT;
      carStop();
    }
  }


  // FIN DE L'ATTENTE DE 1,5 SECONDE
  // DEMARRAGE DU PREMIER BALANCEMENT
  if (motion_mode == RECOVER_WAIT &&
      millis() - recoveryStartTime >= recoveryWaitMs) {
    recoveryStartTime = millis();
    recoveryPhaseTime = millis();
    recoveryDirection = 1;
    speedIntegral = 0;
    targetSpeed = recoverySpeed;
    motion_mode = RECOVER;
  }


  // BALANCIER AUTOMATIQUE SANS LIMITE DE TENTATIVES
  if (motion_mode == RECOVER) {


    // INVERSION DU SENS TOUTES LES 300 MS
    if (millis() - recoveryPhaseTime >= recoveryPhaseMs) {
      recoveryPhaseTime = millis();
      recoveryDirection = -recoveryDirection;
      targetSpeed = recoveryDirection * recoverySpeed;
      speedIntegral = 0;
    }
  }
}
