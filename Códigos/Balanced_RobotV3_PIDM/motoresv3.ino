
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

void rotateMotor(int speed) {
  if (speed >= 0) {
    digitalWrite(IN1_POS, HIGH);
    digitalWrite(IN2_NEG, LOW);

    digitalWrite(IN3_POS, HIGH);
    digitalWrite(IN4_NEG, LOW);
  } else {
    digitalWrite(IN1_POS, LOW);
    digitalWrite(IN2_NEG, HIGH);

    digitalWrite(IN3_POS, LOW);
    digitalWrite(IN4_NEG, HIGH);
  }

  speed = abs(speed) + MIN_ABSOLUTE_SPEED;
  speed = constrain(speed, MIN_ABSOLUTE_SPEED, 255);

  analogWrite(EN_A, speed);
  analogWrite(EN_B, speed);
}
