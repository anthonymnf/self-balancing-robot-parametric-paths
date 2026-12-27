// ================================================================
// MOTORES - L298N
// ================================================================

#define EN_A 25
#define IN1_POS 26
#define IN2_NEG 27

#define EN_B 33
#define IN3_POS 32
#define IN4_NEG 14

void setupMotors() {
  pinMode(EN_A, OUTPUT);
  pinMode(IN1_POS, OUTPUT);
  pinMode(IN2_NEG, OUTPUT);

  pinMode(EN_B, OUTPUT);
  pinMode(IN3_POS, OUTPUT);
  pinMode(IN4_NEG, OUTPUT);

  rotateMotor(0);
}

// Comando independente para o motor esquerdo.
// speed: -255 a 255.
void setMotorLeft(int speed) {
  speed = constrain(speed, -255, 255);

  if (speed >= 0) {
    digitalWrite(IN1_POS, HIGH);
    digitalWrite(IN2_NEG, LOW);
  } else {
    digitalWrite(IN1_POS, LOW);
    digitalWrite(IN2_NEG, HIGH);
  }

  analogWrite(EN_A, abs(speed));
}

// Comando independente para o motor direito.
// speed: -255 a 255.
void setMotorRight(int speed) {
  speed = constrain(speed, -255, 255);

  if (speed >= 0) {
    digitalWrite(IN3_POS, HIGH);
    digitalWrite(IN4_NEG, LOW);
  } else {
    digitalWrite(IN3_POS, LOW);
    digitalWrite(IN4_NEG, HIGH);
  }

  analogWrite(EN_B, abs(speed));
}

void rotateMotors(int leftSpeed, int rightSpeed) {
  setMotorLeft(leftSpeed);
  setMotorRight(rightSpeed);
}

// Mantem compatibilidade com o restante do projeto.
void rotateMotor(int speed) {
  rotateMotors(speed, speed);
}
