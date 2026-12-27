
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <math.h>

Adafruit_MPU6050 mpu;

// =====================================================
// PINOS I2C - MPU6050
// =====================================================

const int SDA_PIN = 21;
const int SCL_PIN = 22;

// =====================================================
// PINOS L298N
// =====================================================

// Motor esquerdo
const int ENA = 25;
const int IN1 = 18;
const int IN2 = 19;

// Motor direito
const int ENB = 26;
const int IN3 = 16;
const int IN4 = 17;

// =====================================================
// PWM
// =====================================================

const int PWM_FREQ = 20000;
const int PWM_RESOLUTION = 8;

// =====================================================
// PID - VALORES INICIAIS EXPERIMENTAIS
// =====================================================

float Kp = 15.0;
float Ki = 0.0;
float Kd = 0.5;

// =====================================================
// CONTROLE
// =====================================================

float setpoint = 0.0;
float angle = 0.0;

float error = 0.0;
float previousError = 0.0;
float integral = 0.0;
float derivative = 0.0;
float pidOutput = 0.0;

const float MAX_PID = 180.0;
const float MAX_ANGLE = 30.0;

// =====================================================
// FILTRO COMPLEMENTAR
// =====================================================

const float alpha = 0.98;

// =====================================================
// TEMPO
// =====================================================

unsigned long previousMicros = 0;

// =====================================================
// PARAR MOTORES
// =====================================================

void stopMotors() {
  ledcWrite(ENA, 0);
  ledcWrite(ENB, 0);

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

// =====================================================
// MOTOR ESQUERDO
// =====================================================

void setMotorLeft(float speed) {
  speed = constrain(speed, -255.0, 255.0);

  if (speed > 0) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    ledcWrite(ENA, (int)speed);
  }
  else if (speed < 0) {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
    ledcWrite(ENA, (int)(-speed));
  }
  else {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
    ledcWrite(ENA, 0);
  }
}

// =====================================================
// MOTOR DIREITO
// =====================================================

void setMotorRight(float speed) {
  speed = constrain(speed, -255.0, 255.0);

  if (speed > 0) {
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
    ledcWrite(ENB, (int)speed);
  }
  else if (speed < 0) {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
    ledcWrite(ENB, (int)(-speed));
  }
  else {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, LOW);
    ledcWrite(ENB, 0);
  }
}

// =====================================================
// SETUP
// =====================================================

void setup() {
  Serial.begin(115200);

  // I2C
  Wire.begin(SDA_PIN, SCL_PIN);

  // MPU6050
  if (!mpu.begin()) {
    Serial.println("ERRO: MPU6050 nao encontrado!");

    while (true) {
      delay(1000);
    }
  }

  Serial.println("MPU6050 encontrado!");

  mpu.setAccelerometerRange(MPU6050_RANGE_2_G);
  mpu.setGyroRange(MPU6050_RANGE_250_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

  // Pinos dos motores
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  // PWM - API Arduino-ESP32 3.x
  if (!ledcAttach(ENA, PWM_FREQ, PWM_RESOLUTION)) {
    Serial.println("ERRO ao configurar PWM ENA!");
    while (true) delay(1000);
  }

  if (!ledcAttach(ENB, PWM_FREQ, PWM_RESOLUTION)) {
    Serial.println("ERRO ao configurar PWM ENB!");
    while (true) delay(1000);
  }

  stopMotors();

  // Inicializa o angulo com o acelerometro
  sensors_event_t accel;
  sensors_event_t gyro;
  sensors_event_t temp;

  delay(500);
  mpu.getEvent(&accel, &gyro, &temp);

  angle = atan2(
    accel.acceleration.x,
    accel.acceleration.z
  ) * 180.0 / PI;

  previousMicros = micros();

  Serial.println("Sistema pronto.");
  Serial.print("Angulo inicial: ");
  Serial.println(angle);

  Serial.println("Mantenha o robo apoiado durante a verificacao.");
  delay(2000);
}

// =====================================================
// LOOP
// =====================================================

void loop() {
  sensors_event_t accel;
  sensors_event_t gyro;
  sensors_event_t temp;

  mpu.getEvent(&accel, &gyro, &temp);

  // Tempo de amostragem
  unsigned long currentMicros = micros();
  float dt = (currentMicros - previousMicros) / 1000000.0;
  previousMicros = currentMicros;

  if (dt <= 0.0 || dt > 0.1) {
    stopMotors();
    return;
  }

  // Angulo do acelerometro
  float accelAngle = atan2(
    accel.acceleration.x,
    accel.acceleration.z
  ) * 180.0 / PI;

  // Velocidade angular do giroscopio (rad/s para graus/s)
  float gyroRate = gyro.gyro.y * 180.0 / PI;

  // Filtro complementar
  angle = alpha * (angle + gyroRate * dt)
        + (1.0 - alpha) * accelAngle;

  // Erro do controle
  error = setpoint - angle;

  integral += error * dt;
  integral = constrain(integral, -50.0, 50.0);

  derivative = (error - previousError) / dt;
  previousError = error;

  // PID
  pidOutput = Kp * error
            + Ki * integral
            + Kd * derivative;

  pidOutput = constrain(pidOutput, -MAX_PID, MAX_PID);

  // Protecao contra inclinacao excessiva
  if (fabs(angle) > MAX_ANGLE) {
    stopMotors();

    integral = 0.0;
    previousError = 0.0;

    Serial.println("FORA DO LIMITE - MOTORES DESLIGADOS");
    delay(100);
    return;
  }

  // Comando simultaneo dos motores
  setMotorLeft(pidOutput);
  setMotorRight(pidOutput);

  // Monitor Serial
  static unsigned long lastPrint = 0;

  if (millis() - lastPrint >= 50) {
    lastPrint = millis();

    Serial.print("ACC=");
    Serial.print(accelAngle);

    Serial.print(" | ANG=");
    Serial.print(angle);

    Serial.print(" | ERRO=");
    Serial.print(error);

    Serial.print(" | PID=");
    Serial.println(pidOutput);
  }
}