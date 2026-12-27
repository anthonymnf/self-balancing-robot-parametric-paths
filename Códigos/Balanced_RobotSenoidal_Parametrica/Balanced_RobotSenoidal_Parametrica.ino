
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
// SERVIDOR WEB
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

double PID_PITCH_KP = 13.57;
double PID_PITCH_KI = 74.27;
double PID_PITCH_KD = 0.73;

PIDController pitchPID(
  &pitchGyroAngle,
  &pitchPIDOutput,
  &setpointPitchAngle,
  PID_PITCH_KP,
  PID_PITCH_KI,
  PID_PITCH_KD
);
// ================================================================
// TRAJETORIA SENOIDAL
// ================================================================

// Comprimento horizontal da trajetoria (metros)

const double TRAJ_LENGTH_M = 0.80;

// Amplitude da senoide (metros)

const double TRAJ_AMPLITUDE_M = 0.40;

// Numero de periodos completos

const double TRAJ_PERIODS = 1.0;

// ================================================================
// CALIBRACAO EXPERIMENTAL DA VELOCIDADE
// ================================================================

const double TRAJ_CALIBRATION_DISTANCE_M = 1.2;

const double TRAJ_CALIBRATION_TIME_S = 4.645;

const double TRAJ_SPEED_MPS =
  TRAJ_CALIBRATION_DISTANCE_M /
  TRAJ_CALIBRATION_TIME_S;

// Fator de tempo. A velocidade usada pela trajetoria e
// TRAJ_SPEED_MPS / TRAJ_TIME_FACTOR.
// 1.00 = robo anda na velocidade calibrada.
// > 1  = robo real mais LENTO que a calibracao (trajetoria "espera" mais).
// < 1  = robo real mais RAPIDO que a calibracao.

const double TRAJ_TIME_FACTOR = 1.0;

// Comprimento real aproximado da curva

double TRAJ_CURVE_LENGTH_M = 0.0;

// Duracao calculada automaticamente

unsigned long TRAJ_DURATION_MS = 0;

// ================================================================
// CONTROLE DE DIRECIONAMENTO EM MALHA ABERTA
// ================================================================

// PWM adicional para deslocamento.
// Mesmo valor da trajetoria retilinea, com o qual a velocidade
// TRAJ_SPEED_MPS foi medida (a versao anterior usava 20).

const int TRAJ_FORWARD_PWM = 40;

// Distancia entre os centros das duas rodas (m). MEDIR NO ROBO.

const double TRAJ_TRACK_WIDTH_M = 0.175;

// Fator de calibracao do direcionamento.
// Robo faz a curva MENOS fechada que o desenho -> aumente.
// Robo faz a curva MAIS fechada que o desenho -> diminua.

const double STEER_TRIM = 1;

// Ganho de direcionamento (PWM por 1/m de curvatura).
// Modelo cinematico: omega = v * kappa = (vD - vE) / b
// -> cada roda recebe +/- PWM_frente * b / 2 * kappa.
// (A versao anterior usava 30, sem relacao com o robo.)

const double STEERING_GAIN =
  TRAJ_FORWARD_PWM * TRAJ_TRACK_WIDTH_M / 2.0 * STEER_TRIM;

// Limite do comando diferencial

const int MAX_STEERING_PWM = 40;

// Inverte o sentido da curva se necessario.
// 1 = sentido normal
// -1 = sentido invertido

const int STEERING_DIRECTION = 1;

// ================================================================
// CONDICOES DE EQUILIBRIO
// ================================================================

const double TRAJ_BALANCE_MIN_DEG = -10.0;
const double TRAJ_BALANCE_MAX_DEG = 10.0;

const unsigned long TRAJ_STABLE_TIME_MS = 1000;

// ================================================================
// VARIAVEIS DE CONTROLE DA TRAJETORIA
// ================================================================

bool trajectoryActive = false;
bool trajectoryCompleted = false;
bool trajectoryHasStarted = false;

unsigned long trajectoryStableSince = 0;
unsigned long trajectoryLastUpdate = 0;

unsigned long trajectoryElapsedMs = 0;

double trajectoryT = 0.0;

// Coordenadas de referencia

double trajectoryX = 0.0;
double trajectoryY = 0.0;

// Rumo da tangente da curva (rad, em relacao ao eixo X)

double trajectoryHeadingRad = 0.0;

// Curvatura e comando diferencial

double trajectoryCurvature = 0.0;
double trajectorySteeringPWM = 0.0;

// Comandos dos motores

int lastLeftMotorCommand = 0;
int lastRightMotorCommand = 0;

double lastCommonMotorCommand = 0.0;

// ================================================================
// CALCULO DO COMPRIMENTO DA CURVA
// ================================================================

// Integra numericamente o comprimento da senoide.
// A derivada e utilizada para calcular ds/dt.

double calculateCurveLength() {

  const int STEPS = 2000;

  double dt = 1.0 / STEPS;
  double length = 0.0;

  for (int i = 0; i <= STEPS; i++) {

    double t = i * dt;

    double derivative =
      TRAJ_AMPLITUDE_M *
      (2.0 * M_PI * TRAJ_PERIODS / TRAJ_LENGTH_M) *
      cos(2.0 * M_PI * TRAJ_PERIODS * t);

    double integrand =
      sqrt(1.0 + derivative * derivative);

    // Regra dos trapezios

    if (i == 0 || i == STEPS) {
      length += integrand * 0.5;
    } else {
      length += integrand;
    }
  }

  return TRAJ_LENGTH_M * dt * length;
}

// ================================================================
// EQUACOES PARAMETRICAS DA SENOIDAL
// ================================================================

void calculateTrajectoryReference() {

  // Coordenada X

  trajectoryX = TRAJ_LENGTH_M * trajectoryT;

  // Coordenada Y

  trajectoryY =
    TRAJ_AMPLITUDE_M *
    sin(2.0 * M_PI * TRAJ_PERIODS * trajectoryT);

  // Primeira derivada de Y em relacao a X

  double firstDerivative =
    TRAJ_AMPLITUDE_M *
    (2.0 * M_PI * TRAJ_PERIODS / TRAJ_LENGTH_M) *
    cos(2.0 * M_PI * TRAJ_PERIODS * trajectoryT);

  // Rumo da tangente

  trajectoryHeadingRad = atan(firstDerivative);

  // Segunda derivada de Y em relacao a X

  double secondDerivative =
    -TRAJ_AMPLITUDE_M *
    pow(
      2.0 * M_PI * TRAJ_PERIODS / TRAJ_LENGTH_M,
      2
    ) *
    sin(2.0 * M_PI * TRAJ_PERIODS * trajectoryT);

  // Curvatura da senoide

  trajectoryCurvature =
    secondDerivative /
    pow(
      1.0 + firstDerivative * firstDerivative,
      1.5
    );

  // Conversao da curvatura em comando diferencial

  trajectorySteeringPWM =
    STEERING_DIRECTION *
    STEERING_GAIN *
    trajectoryCurvature;

  trajectorySteeringPWM = constrain(
    trajectorySteeringPWM,
    -MAX_STEERING_PWM,
    MAX_STEERING_PWM
  );
}

// ================================================================
// ATUALIZACAO DA TRAJETORIA
// ================================================================

// Inclinacao dy/dx da senoide no parametro t.

double sineSlope(double t) {

  return TRAJ_AMPLITUDE_M *
         (2.0 * M_PI * TRAJ_PERIODS / TRAJ_LENGTH_M) *
         cos(2.0 * M_PI * TRAJ_PERIODS * t);
}

// Comprimento de arco por unidade de t: ds/dt = L * sqrt(1 + (dy/dx)^2)

double sineArcRate(double t) {

  double slope = sineSlope(t);

  return TRAJ_LENGTH_M * sqrt(1.0 + slope * slope);
}

// O robo anda com velocidade CONSTANTE ao longo da curva (ds = v dt).
// Por isso o parametro t NAO pode ser proporcional ao tempo:
// em cada atualizacao, o comprimento de arco percorrido e convertido
// em avanco de t (metodo do ponto medio).

void updateTrajectory(unsigned long now) {

  if (!trajectoryActive || trajectoryCompleted) {
    return;
  }

  unsigned long elapsedMs =
    now - trajectoryLastUpdate;

  trajectoryLastUpdate = now;

  // Acumula somente o tempo efetivo de deslocamento

  trajectoryElapsedMs += elapsedMs;

  // Comprimento de arco percorrido neste intervalo

  double ds =
    (TRAJ_SPEED_MPS / TRAJ_TIME_FACTOR) *
    (elapsedMs / 1000.0);

  // Avanco do parametro t

  double tMid =
    trajectoryT + 0.5 * ds / sineArcRate(trajectoryT);

  trajectoryT += ds / sineArcRate(tMid);

  if (trajectoryT >= 1.0) {

    trajectoryT = 1.0;

    trajectoryCompleted = true;
    trajectoryActive = false;
  }

  // Equacoes parametricas, curvatura e comando diferencial

  calculateTrajectoryReference();

  // --------------------------------------------------------------
  // CONCLUSAO DA TRAJETORIA
  // --------------------------------------------------------------

  if (trajectoryCompleted) {

    Serial.println();
    Serial.println("====================================");
    Serial.println("TRAJETORIA SENOIDAL CONCLUIDA!");
    Serial.println("====================================");

    Serial.print("Parametro t: ");
    Serial.println(trajectoryT, 4);

    Serial.print("X final: ");
    Serial.print(trajectoryX, 3);
    Serial.println(" m");

    Serial.print("Y final: ");
    Serial.print(trajectoryY, 3);
    Serial.println(" m");

    Serial.print("Comprimento da curva: ");
    Serial.print(TRAJ_CURVE_LENGTH_M, 3);
    Serial.println(" m");

    Serial.print("Tempo efetivo: ");
    Serial.print(trajectoryElapsedMs / 1000.0, 3);
    Serial.println(" s");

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

  // Sem deslocamento: nenhum comando diferencial (apenas informativo).

  trajectoryCurvature = 0.0;
  trajectorySteeringPWM = 0.0;

  rotateMotors(command, command);
}

// ================================================================
// ACIONAMENTO DOS MOTORES - TRAJETORIA + EQUILIBRIO
// ================================================================

void applyTrajectoryAndBalance() {

  // PID de equilibrio + deslocamento para frente

  double common =
    pitchPIDOutput + TRAJ_FORWARD_PWM;

  // Direcionamento em malha aberta

  double steering = trajectorySteeringPWM;

  // Roda esquerda e direita recebem comandos diferentes

  int leftCommand =
    (int)round(common - steering);

  int rightCommand =
    (int)round(common + steering);

  // Limitacao individual dos motores

  leftCommand = constrain(
    leftCommand,
    PID_MIN_LIMIT,
    PID_MAX_LIMIT
  );

  rightCommand = constrain(
    rightCommand,
    PID_MIN_LIMIT,
    PID_MAX_LIMIT
  );

  lastLeftMotorCommand = leftCommand;
  lastRightMotorCommand = rightCommand;

  lastCommonMotorCommand =
    (leftCommand + rightCommand) / 2.0;

  rotateMotors(leftCommand, rightCommand);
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
  Serial.println("ROBO AUTO-EQUILIBRANTE");
  Serial.println("TRAJETORIA SENOIDAL");
  Serial.println("====================================");

  // Calcula o comprimento aproximado da curva

  TRAJ_CURVE_LENGTH_M = calculateCurveLength();

  // Calcula o tempo de execucao

  TRAJ_DURATION_MS =
    (unsigned long)round(
      (TRAJ_CURVE_LENGTH_M / TRAJ_SPEED_MPS) *
      TRAJ_TIME_FACTOR *
      1000.0
    );

  // Apresentacao dos parametros

  Serial.print("Velocidade experimental: ");
  Serial.print(TRAJ_SPEED_MPS, 4);
  Serial.println(" m/s");

  Serial.print("Comprimento horizontal: ");
  Serial.print(TRAJ_LENGTH_M, 3);
  Serial.println(" m");

  Serial.print("Amplitude: ");
  Serial.print(TRAJ_AMPLITUDE_M, 3);
  Serial.println(" m");

  Serial.print("Periodos: ");
  Serial.println(TRAJ_PERIODS, 1);

  Serial.print("Comprimento da curva: ");
  Serial.print(TRAJ_CURVE_LENGTH_M, 3);
  Serial.println(" m");

  Serial.print("Fator de tempo: ");
  Serial.println(TRAJ_TIME_FACTOR, 3);

  Serial.print("PWM de avanco: ");
  Serial.println(TRAJ_FORWARD_PWM);

  Serial.print("Ganho de direcionamento: ");
  Serial.print(STEERING_GAIN, 3);
  Serial.println(" PWM por 1/m");

  {
    double kMax = TRAJ_AMPLITUDE_M *
      pow(2.0 * M_PI * TRAJ_PERIODS / TRAJ_LENGTH_M, 2);

    Serial.print("Curvatura maxima: ");
    Serial.print(kMax, 3);
    Serial.print(" 1/m -> diferencial maximo +/-");
    Serial.println(STEERING_GAIN * kMax, 1);
  }

  Serial.print("Rumo inicial da curva: ");
  Serial.print(
    atan(TRAJ_AMPLITUDE_M *
         (2.0 * M_PI * TRAJ_PERIODS / TRAJ_LENGTH_M)) *
    180.0 / M_PI, 1);
  Serial.println(" graus em relacao ao eixo X (posicione o robo assim)");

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

  server.on("/", HTTP_GET, handleRoot);
  server.on("/update", HTTP_GET, handleUpdate);
  server.on("/dados", HTTP_GET, handleDados);

  server.begin();

  Serial.println("Servidor web iniciado.");
  Serial.println("Trajetoria senoidal configurada.");
}

// ================================================================
// LOOP PRINCIPAL
// ================================================================

void loop() {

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

    pitchGyroAngle = ypr[1] * 180.0 / M_PI;

    // PID de equilibrio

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

          Serial.println("TRAJETORIA SENOIDAL INICIADA!");

          Serial.print("Ponto inicial: (");
          Serial.print(TRAJ_LENGTH_M * 0.0, 2);
          Serial.print(", ");
          Serial.print(0.0, 2);
          Serial.println(") m");

          Serial.print("Comprimento horizontal: ");
          Serial.print(TRAJ_LENGTH_M, 2);
          Serial.println(" m");

          Serial.print("Amplitude: ");
          Serial.print(TRAJ_AMPLITUDE_M, 2);
          Serial.println(" m");

          Serial.println("Iniciando deslocamento...");

        } else {

          Serial.println("TRAJETORIA RETOMADA!");
        }
      }

    } else if (!trajectoryCompleted) {

      // Pausa o deslocamento e preserva o progresso

      trajectoryStableSince = 0;

      trajectoryActive = false;
    }

    // ------------------------------------------------------------
    // ATUALIZACAO E SELECAO DO ACIONAMENTO
    // ------------------------------------------------------------

    if (trajectoryActive && insideBalanceRange) {

      updateTrajectory(now);

      if (trajectoryCompleted) {

        applyBalanceOnly();

      } else {

        applyTrajectoryAndBalance();
      }

    } else {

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

      Serial.print(" | X: ");
      Serial.print(trajectoryX, 3);

      Serial.print(" | Y: ");
      Serial.print(trajectoryY, 3);

      Serial.print(" | Curvatura: ");
      Serial.print(trajectoryCurvature, 4);

      Serial.print(" | Steering: ");
      Serial.print(trajectorySteeringPWM, 2);

      Serial.print(" | Tempo: ");
      Serial.print(trajectoryElapsedMs / 1000.0, 3);

      Serial.print(" | Distancia estimada: ");
      Serial.print(
        TRAJ_SPEED_MPS *
        (trajectoryElapsedMs / 1000.0),
        3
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
