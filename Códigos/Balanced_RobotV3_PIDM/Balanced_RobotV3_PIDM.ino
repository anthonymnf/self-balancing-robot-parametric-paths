#include "PIDController.h"
#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <math.h>
#include "MPU6050_6Axis_MotionApps20.h"

void handleRoot();
void handleUpdate();
void handleDados();

// ================================================================
// SERVIDOR WEB - PONTO DE ACESSO DO ESP32
// ================================================================

const char* ssid = "RobotEquilibrista";
const char* password = "robot123";

WebServer server(80);

// ================================================================
// MPU6050 / DMP
// ================================================================

#define PID_MIN_LIMIT -255
#define PID_MAX_LIMIT 255

#define SETPOINT_PITCH_ANGLE_OFFSET 0
#define MIN_ABSOLUTE_SPEED 0

MPU6050 mpu;

#define INTERRUPT_PIN 5

bool dmpReady = false;
uint8_t mpuIntStatus;
uint8_t devStatus;
uint16_t packetSize;
uint16_t fifoCount;
uint8_t fifoBuffer[64];

Quaternion q;
VectorFloat gravity;
float ypr[3];
VectorInt16 gy;

volatile bool mpuInterrupt = false;

void dmpDataReady() {
  mpuInterrupt = true;
}

// ================================================================
// PARAMETROS DO ROBO
// ================================================================

#define SETPOINT_PITCH_ANGLE_OFFSET 0
#define MIN_ABSOLUTE_SPEED 0

double setpointPitchAngle = SETPOINT_PITCH_ANGLE_OFFSET;
double pitchGyroAngle = 0;
double pitchPIDOutput = 0;

double setpointYawRate = 0;
double yawGyroRate = 0;
double yawPIDOutput = 0;

// Ganhos do PID de inclinacao
double PID_PITCH_KP = 13.57; //9.70;
double PID_PITCH_KI = 74.27;
double PID_PITCH_KD = 0.73;

// Ganhos do PID de guinada - mantidos como no original
#define PID_YAW_KP 0.5
#define PID_YAW_KI 0.5
#define PID_YAW_KD 0

PIDController pitchPID(
  &pitchGyroAngle,
  &pitchPIDOutput,
  &setpointPitchAngle,
  PID_PITCH_KP,
  PID_PITCH_KI,
  PID_PITCH_KD
);

PIDController yawPID(
  &yawGyroRate,
  &yawPIDOutput,
  &setpointYawRate,
  PID_YAW_KP,
  PID_YAW_KI,
  PID_YAW_KD
);

// ================================================================
// CONFIGURACAO DO MPU6050
// ================================================================

void setupMPU() {
  Serial.println("Inicializando I2C...");

  Wire.begin(21, 22);
  Wire.setClock(400000);

  Serial.println("Inicializando MPU6050...");
  mpu.initialize();

  if (!mpu.testConnection()) {
    Serial.println("ERRO: MPU6050 nao encontrado!");
    dmpReady = false;
    return;
  }

  Serial.println("MPU6050 encontrado!");

  pinMode(INTERRUPT_PIN, INPUT);

  Serial.println("Inicializando DMP...");
  devStatus = mpu.dmpInitialize();

  if (devStatus != 0) {
    Serial.print("ERRO ao inicializar DMP. Codigo: ");
    Serial.println(devStatus);
    dmpReady = false;
    return;
  }

  // ==============================================================
  // OFFSETS DA CALIBRACAO DO USUARIO
  // ==============================================================

  mpu.setXAccelOffset(-2548);
  mpu.setYAccelOffset(1827);
  mpu.setZAccelOffset(614);

  mpu.setXGyroOffset(80);
  mpu.setYGyroOffset(-25);
  mpu.setZGyroOffset(13);

  Serial.println("Offsets calibrados aplicados.");

  // Habilita o DMP
  mpu.setDMPEnabled(true);

  mpuIntStatus = mpu.getIntStatus();
  packetSize = mpu.dmpGetFIFOPacketSize();

  if (packetSize == 0 || packetSize > sizeof(fifoBuffer)) {
    Serial.println("ERRO: tamanho de pacote DMP invalido!");
    dmpReady = false;
    return;
  }

  mpu.resetFIFO();
  dmpReady = true;

  Serial.println("DMP habilitado com sucesso.");
  Serial.print("Tamanho do pacote: ");
  Serial.println(packetSize);
}

// ================================================================
// SETUP PRINCIPAL
// ================================================================

void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println();
  Serial.println("====================================");
  Serial.println("ROBO AUTO-EQUILIBRANTE - ESP32");
  Serial.println("====================================");

  setupMotors();
  setupMPU();
  setupPID();

  if (!dmpReady) {
    Serial.println("ATENCAO: DMP indisponivel.");
    Serial.println("Verifique o sensor e reinicie o ESP32.");
  }

  // ==============================================================
  // CRIACAO DA REDE WIFI
  // ==============================================================

  WiFi.mode(WIFI_AP);

  if (!WiFi.softAP(ssid, password)) {
    Serial.println("ERRO ao criar a rede Wi-Fi!");
    return;
  }

  Serial.println();
  Serial.println("Rede Wi-Fi criada.");
  Serial.print("Nome: ");
  Serial.println(ssid);
  Serial.print("Senha: ");
  Serial.println(password);
  Serial.print("Endereco da pagina: http://");
  Serial.println(WiFi.softAPIP());

  // Rotas do servidor
  server.on("/", HTTP_GET, handleRoot);
  server.on("/update", HTTP_GET, handleUpdate);
  server.on("/dados", HTTP_GET, handleDados);

  server.begin();

  Serial.println("Servidor web iniciado.");
  Serial.println("Ajustes PID disponiveis pela pagina web.");
}

// ================================================================
// LOOP PRINCIPAL
// ================================================================

void loop() {
  // Mantem o servidor web responsivo
  server.handleClient();

  if (!dmpReady) {
    rotateMotor(0);
    delay(10);
    return;
  }

  // Le o pacote mais recente do DMP
  if (mpu.dmpGetCurrentFIFOPacket(fifoBuffer)) {
    mpu.dmpGetQuaternion(&q, fifoBuffer);
    mpu.dmpGetGravity(&gravity, &q);
    mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);
    mpu.dmpGetGyro(&gy, fifoBuffer);

    // Angulo de inclinacao em graus
    pitchGyroAngle = ypr[1] * 180.0 / M_PI;

    // Taxa de giro conforme a representacao usada no codigo original
    yawGyroRate = gy.z;

    
    // ============================================================
    // ZONA MORTA: ANGULO ENTRE -0.5 E +0.5 GRAUS
    // ============================================================

    const double DEAD_BAND = 0.5;

    if (pitchGyroAngle >= -DEAD_BAND &&
        pitchGyroAngle <= DEAD_BAND) {

      // Dentro da zona morta, interrompe os motores
      pitchPIDOutput = 0;
      yawPIDOutput = 0;

      rotateMotor(0);

    } else {

      // Fora da zona morta, executa os controladores PID
      pitchPID.Compute();
      yawPID.Compute();

      double motorCommand = pitchPIDOutput + yawPIDOutput;

      motorCommand = constrain(
        motorCommand,
        -PID_MAX_LIMIT,
        PID_MAX_LIMIT
      );

      rotateMotor((int)motorCommand);
    }


    // Dados de depuracao
    #ifdef PRINT_DEBUG_BUILD
      Serial.print("Angulo: ");
      Serial.print(pitchGyroAngle);
      Serial.print(" | Setpoint: ");
      Serial.print(setpointPitchAngle);
      Serial.print(" | PID: ");
      Serial.print(pitchPIDOutput);
      Serial.print(" | Motor: ");
      Serial.println(motorCommand);
    #endif
  }
}

#include "server3.h"
