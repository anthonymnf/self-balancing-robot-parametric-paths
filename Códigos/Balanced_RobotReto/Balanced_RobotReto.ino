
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

volatile bool mpuInterrupt = false;

void dmpDataReady() {
  mpuInterrupt = true;
}

// ================================================================
// PARAMETROS DO ROBO
// ================================================================

double setpointPitchAngle = SETPOINT_PITCH_ANGLE_OFFSET;
double pitchGyroAngle = 0;
double pitchPIDOutput = 0;

// Ganhos do PID de inclinacao

double PID_PITCH_KP = 13.57;
double PID_PITCH_KI = 74.27;
double PID_PITCH_KD = 0.73;

// Controlador PID de equilibrio

PIDController pitchPID(
  &pitchGyroAngle,
  &pitchPIDOutput,
  &setpointPitchAngle,
  PID_PITCH_KP,
  PID_PITCH_KI,
  PID_PITCH_KD
);

// ================================================================
// TRAJETORIA RETILINEA - EQUACOES PARAMETRICAS
// ================================================================

// Ponto inicial (metros)

const double TRAJ_X0 = 0.0;
const double TRAJ_Y0 = 0.0;

// Ponto final (metros)

const double TRAJ_X1 = 1.0;
const double TRAJ_Y1 = 0.0;

// Distancia da trajetoria

const double TRAJ_DISTANCE_M = sqrt(
  pow(TRAJ_X1 - TRAJ_X0, 2) +
  pow(TRAJ_Y1 - TRAJ_Y0, 2)
);

// ================================================================
// CALIBRACAO EXPERIMENTAL DA VELOCIDADE
// ================================================================

// Distancia percorrida no experimento (metros)

const double TRAJ_CALIBRATION_DISTANCE_M = 1.2;

// Mediana do tempo experimental (segundos)

const double TRAJ_CALIBRATION_TIME_S = 4.645;

// Velocidade media estimada (m/s)

const double TRAJ_SPEED_MPS =
  TRAJ_CALIBRATION_DISTANCE_M /
  TRAJ_CALIBRATION_TIME_S;

// Margem de seguranca (5%)

const double TRAJ_SAFETY_FACTOR = 1.05;

// Duracao calculada automaticamente (milissegundos)

const unsigned long TRAJ_DURATION_MS =
  (unsigned long)round(
    (TRAJ_DISTANCE_M / TRAJ_SPEED_MPS) *
    TRAJ_SAFETY_FACTOR * 1000.0
  );

// PWM adicional para deslocamento

const int TRAJ_FORWARD_PWM = 35;

// Faixa de equilibrio para habilitar a trajetoria

const double TRAJ_BALANCE_MIN_DEG = -5.0;
const double TRAJ_BALANCE_MAX_DEG = 5.0;

// Tempo de estabilidade antes de iniciar ou retomar

const unsigned long TRAJ_STABLE_TIME_MS = 1500;

// ================================================================
// VARIAVEIS DE CONTROLE DA TRAJETORIA
// ================================================================

bool trajectoryActive = false;
bool trajectoryCompleted = false;
bool trajectoryHasStarted = false;

unsigned long trajectoryStableSince = 0;
unsigned long trajectoryLastUpdate = 0;

// Tempo acumulado de execucao efetiva

unsigned long trajectoryElapsedMs = 0;

// Parametro da equacao parametrica: 0 <= t <= 1

double trajectoryT = 0.0;

// Coordenadas de referencia

double trajectoryX = TRAJ_X0;
double trajectoryY = TRAJ_Y0;

// Comandos dos motores

int lastLeftMotorCommand = 0;
int lastRightMotorCommand = 0;

double lastCommonMotorCommand = 0.0;

// ================================================================
// ATUALIZACAO DA TRAJETORIA RETILINEA
// ================================================================

void updateTrajectory(unsigned long now) {

  if (!trajectoryActive || trajectoryCompleted) {
    return;
  }

  // Tempo transcorrido desde a ultima atualizacao.

  unsigned long elapsedMs = now - trajectoryLastUpdate;

  trajectoryLastUpdate = now;

  // Acumula somente o tempo de execucao efetiva.

  trajectoryElapsedMs += elapsedMs;

  // Limita o tempo ao valor calculado.

  if (trajectoryElapsedMs >= TRAJ_DURATION_MS) {

    trajectoryElapsedMs = TRAJ_DURATION_MS;

    trajectoryT = 1.0;

  } else {

    trajectoryT =
      (double)trajectoryElapsedMs /
      TRAJ_DURATION_MS;
  }

  // --------------------------------------------------------------
  // EQUACOES PARAMETRICAS DA RETA
  // --------------------------------------------------------------

  trajectoryX =
    TRAJ_X0 + (TRAJ_X1 - TRAJ_X0) * trajectoryT;

  trajectoryY =
    TRAJ_Y0 + (TRAJ_Y1 - TRAJ_Y0) * trajectoryT;

  // --------------------------------------------------------------
  // VERIFICACAO DA CONCLUSAO
  // --------------------------------------------------------------

  if (trajectoryElapsedMs >= TRAJ_DURATION_MS) {

    trajectoryCompleted = true;

    trajectoryActive = false;

    Serial.println();
    Serial.println("====================================");
    Serial.println("TRAJETORIA CONCLUIDA!");
    Serial.println("====================================");

    Serial.print("Parametro t: ");
    Serial.println(trajectoryT, 4);

    Serial.print("X final: ");
    Serial.print(trajectoryX, 3);
    Serial.println(" m");

    Serial.print("Y final: ");
    Serial.print(trajectoryY, 3);
    Serial.println(" m");

    Serial.print("Tempo efetivo: ");
    Serial.print(trajectoryElapsedMs / 1000.0, 3);
    Serial.println(" s");

    Serial.print("Distancia estimada: ");
    Serial.print(
      TRAJ_SPEED_MPS *
      (trajectoryElapsedMs / 1000.0), 3
    );
    Serial.println(" m");

    Serial.println("Deslocamento desativado.");
    Serial.println("Mantendo apenas o autoequilibrio.");
    Serial.println("====================================");
  }
}

// ================================================================
// ACIONAMENTO DOS MOTORES - SOMENTE EQUILIBRIO
// ================================================================

void applyBalanceOnly() {

  double common = constrain(
    pitchPIDOutput,
    -PID_MAX_LIMIT,
    PID_MAX_LIMIT
  );

  int command = (int)round(common);

  lastCommonMotorCommand = common;

  lastLeftMotorCommand = command;
  lastRightMotorCommand = command;

  rotateMotors(command, command);
}

// ================================================================
// ACIONAMENTO DOS MOTORES - TRAJETORIA + EQUILIBRIO
// ================================================================

void applyTrajectoryAndBalance() {

  // PID responsavel pelo equilibrio.
  // PWM adicional responsavel pelo deslocamento.

  double common = pitchPIDOutput + TRAJ_FORWARD_PWM;

  int command = (int)round(common);

  command = constrain(
    command,
    -PID_MAX_LIMIT,
    PID_MAX_LIMIT
  );

  lastCommonMotorCommand = common;

  // Mesmo comando para as duas rodas.

  lastLeftMotorCommand = command;
  lastRightMotorCommand = command;

  rotateMotors(command, command);
}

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

  // Offsets da calibracao

  mpu.setXAccelOffset(-2548);
  mpu.setYAccelOffset(1827);
  mpu.setZAccelOffset(614);

  mpu.setXGyroOffset(80);
  mpu.setYGyroOffset(-25);
  mpu.setZGyroOffset(13);

  Serial.println("Offsets calibrados aplicados.");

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
  Serial.println("TRAJETORIA RETILINEA");
  Serial.println("====================================");

  // Apresentacao dos parametros experimentais.

  Serial.print("Velocidade estimada: ");
  Serial.print(TRAJ_SPEED_MPS, 4);
  Serial.println(" m/s");

  Serial.print("Distancia configurada: ");
  Serial.print(TRAJ_DISTANCE_M, 3);
  Serial.println(" m");

  Serial.print("Margem de seguranca: ");
  Serial.print((TRAJ_SAFETY_FACTOR - 1.0) * 100.0, 1);
  Serial.println("%");

  Serial.print("Tempo calculado: ");
  Serial.print(TRAJ_DURATION_MS / 1000.0, 3);
  Serial.println(" s");

  setupMotors();

  setupMPU();

  // Configuracao do PID de equilibrio (antes feita em setupPID())
  pitchPID.SetOutputLimits(PID_MIN_LIMIT, PID_MAX_LIMIT);
  pitchPID.SetSampleTime(10);
  pitchPID.SetMode(AUTOMATIC);
  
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

  // Rotas do servidor.

  server.on("/", HTTP_GET, handleRoot);
  server.on("/update", HTTP_GET, handleUpdate);
  server.on("/dados", HTTP_GET, handleDados);

  server.begin();

  Serial.println("Servidor web iniciado.");
  Serial.println("Trajetoria parametrica configurada.");
}

// ================================================================
// LOOP PRINCIPAL
// ================================================================

void loop() {

  // Mantem o servidor web responsivo.

  server.handleClient();

  if (!dmpReady) {

    trajectoryActive = false;

    rotateMotor(0);

    lastLeftMotorCommand = 0;
    lastRightMotorCommand = 0;
    lastCommonMotorCommand = 0;

    delay(10);

    return;
  }

  if (mpu.dmpGetCurrentFIFOPacket(fifoBuffer)) {

    mpu.dmpGetQuaternion(&q, fifoBuffer);

    mpu.dmpGetGravity(&gravity, &q);

    mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);

    // Leitura do angulo de inclinacao.

    pitchGyroAngle = ypr[1] * 180.0 / M_PI;

    // PID de equilibrio.

    pitchPID.Compute();

    unsigned long now = millis();

    // ------------------------------------------------------------
    // VERIFICACAO DA FAIXA DE EQUILIBRIO
    // ------------------------------------------------------------

    bool insideBalanceRange =
      pitchGyroAngle >= TRAJ_BALANCE_MIN_DEG &&
      pitchGyroAngle <= TRAJ_BALANCE_MAX_DEG;

    // ------------------------------------------------------------
    // HABILITACAO OU RETOMADA DA TRAJETORIA
    // ------------------------------------------------------------

    if (!trajectoryCompleted && insideBalanceRange) {

      if (trajectoryStableSince == 0) {

        trajectoryStableSince = now;
      }

      if (!trajectoryActive &&
          (now - trajectoryStableSince >= TRAJ_STABLE_TIME_MS)) {

        trajectoryActive = true;

        trajectoryLastUpdate = now;

        Serial.println();

        if (!trajectoryHasStarted) {

          trajectoryHasStarted = true;

          Serial.println("TRAJETORIA RETILINEA INICIADA!");

          Serial.print("Ponto inicial: (");
          Serial.print(TRAJ_X0, 2);
          Serial.print(", ");
          Serial.print(TRAJ_Y0, 2);
          Serial.println(") m");

          Serial.print("Ponto final: (");
          Serial.print(TRAJ_X1, 2);
          Serial.print(", ");
          Serial.print(TRAJ_Y1, 2);
          Serial.println(") m");

          Serial.println("Iniciando deslocamento...");

        } else {

          Serial.println("TRAJETORIA RETOMADA!");
        }
      }

    } else if (!trajectoryCompleted) {

      // Pausa o deslocamento e preserva o progresso.

      trajectoryStableSince = 0;

      trajectoryActive = false;
    }

    // ------------------------------------------------------------
    // ATUALIZACAO E SELECAO DO ACIONAMENTO
    // ------------------------------------------------------------

    if (trajectoryActive && insideBalanceRange) {

      updateTrajectory(now);

      // Se a trajetoria terminou, aplica somente o PID.

      if (trajectoryCompleted) {

        applyBalanceOnly();

      } else {

        applyTrajectoryAndBalance();
      }

    } else {

      // Fora da trajetoria, permanece apenas o autoequilibrio.

      applyBalanceOnly();
    }

    // ------------------------------------------------------------
    // DEBUG
    // ------------------------------------------------------------

    #ifdef PRINT_DEBUG_BUILD

      Serial.print("Angulo: ");
      Serial.print(pitchGyroAngle, 2);

      Serial.print(" | PID: ");
      Serial.print(pitchPIDOutput, 2);

      Serial.print(" | t: ");
      Serial.print(trajectoryT, 4);

      Serial.print(" | X ref: ");
      Serial.print(trajectoryX, 3);

      Serial.print(" | Y ref: ");
      Serial.print(trajectoryY, 3);

      Serial.print(" | Tempo efetivo: ");
      Serial.print(trajectoryElapsedMs / 1000.0, 3);

      Serial.print(" | Distancia estimada: ");
      Serial.print(
        TRAJ_SPEED_MPS *
        (trajectoryElapsedMs / 1000.0), 3
      );

      Serial.print(" | Motor E: ");
      Serial.print(lastLeftMotorCommand);

      Serial.print(" | Motor D: ");
      Serial.print(lastRightMotorCommand);

      Serial.print(" | Traj ativa: ");
      Serial.print(trajectoryActive ? "SIM" : "NAO");

      Serial.print(" | Concluida: ");
      Serial.println(trajectoryCompleted ? "SIM" : "NAO");

    #endif
  }
}

#include "server3.h"
