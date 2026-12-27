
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
#define PID_SAMPLE_TIME_IN_MILLI 10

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
double PID_PITCH_KP = 13.57; // 9.70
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
// TRAJETORIA PARAMETRICA - VELOCIDADE E CURVATURA DE REFERENCIA
// ================================================================
//
// Para uma trajetoria (x(t), y(t)), a velocidade linear v e a
// velocidade angular omega de referencia sao:
//
//   v     = sqrt(x'^2 + y'^2)
//   omega = (x' * y'' - y' * x'') / (x'^2 + y'^2)
//
// onde ' e '' sao a primeira e a segunda derivadas em relacao ao
// tempo. Essas duas grandezas viram comandos dos motores:
//
//   v     -> PWM comum das duas rodas (avanco)
//   omega -> PWM diferencial entre as rodas (curva)
//
// O robo percorre a curva com velocidade escalar CONSTANTE
// (TRAJ_REF_SPEED_MPS). Por isso a curva e descrita por um
// parametro u (angulo na circunferencia; distancia em x na reta e
// na senoide) e o tempo entra por du/dt = v / |dr/du|.
// ================================================================

enum TrajType { TRAJ_CIRCLE, TRAJ_LINE, TRAJ_SINE };

// Escolha da trajetoria
const TrajType TRAJ_TYPE = TRAJ_CIRCLE;

// ---- Circunferencia ----
const double TRAJ_RADIUS_M = 0.50;
const double TRAJ_CIRCLE_LAPS = 1.0;          // voltas (0 = continua)

// ---- Reta (ao longo do eixo X) ----
const double TRAJ_LINE_LENGTH_M = 1.0;

// ---- Senoide y = A sin(2 pi P x / L) ----
const double TRAJ_SINE_AMP_M = 0.40;
const double TRAJ_SINE_LENGTH_M = 0.80;       // comprimento em X
const double TRAJ_SINE_PERIODS = 1.0;

// ---- Geometria do robo ----
const double WHEEL_TRACK_M = 0.15;            // distancia entre as rodas (MEDIR)

// ---- Calibracao experimental do avanco ----
// Com TRAJ_FORWARD_PWM somado ao PID, o robo percorreu
// TRAJ_CALIBRATION_DISTANCE_M em TRAJ_CALIBRATION_TIME_S.
const int TRAJ_FORWARD_PWM = 40;
const double TRAJ_CALIBRATION_DISTANCE_M = 1.2;
const double TRAJ_CALIBRATION_TIME_S = 4.645;

const double TRAJ_SPEED_MPS =
  TRAJ_CALIBRATION_DISTANCE_M / TRAJ_CALIBRATION_TIME_S;

// Modelo linear: velocidade = TRAJ_MPS_PER_PWM * PWM
const double TRAJ_MPS_PER_PWM = TRAJ_SPEED_MPS / TRAJ_FORWARD_PWM;

// Velocidade desejada ao longo da curva (m/s). Por padrao, a
// velocidade medida. Reduzir deixa a trajetoria mais lenta, mas a
// relacao linear PWM x velocidade perde precisao em PWM baixo.
const double TRAJ_REF_SPEED_MPS = TRAJ_SPEED_MPS;

// Rampa de partida (s), tambem aplicada ao retomar apos uma pausa
const double TRAJ_RAMP_S = 2.0;

// ---- Curva (omega -> PWM diferencial) ----
// Cinematica: omega = (vD - vE) / b. Cada roda recebe
// +/- omega * b / 2 / TRAJ_MPS_PER_PWM de PWM.
const double TRAJ_TURN_FACTOR = 1.0;          // ajuste fino da curva
const int TRAJ_TURN_DIRECTION = -1;           // inverte o sentido da curva

const double K_TURN_PWM_PER_RAD =
  TRAJ_TURN_FACTOR * WHEEL_TRACK_M / (2.0 * TRAJ_MPS_PER_PWM);

// Limite do PWM diferencial
const double TRAJ_MAX_TURN_PWM = 40.0;

// ---- Avanco: como a velocidade v vira comando ----
// 0 = PWM somado a saida do PID (usa a calibracao acima)
// 1 = inclinacao do setpoint do PID (proposta do orientador)
const int TRAJ_FORWARD_MODE = 0;

// Usados somente no modo 1. K_LEAN e um valor de EXEMPLO e precisa
// ser calibrado (graus de inclinacao por m/s).
const double K_LEAN_DEG_PER_MS = 8.0;
const double TRAJ_MAX_LEAN_DEG = 5.0;

// Sentido da inclinacao. Com o PID em acao DIRETA, a saida e positiva
// quando o angulo esta ABAIXO do setpoint; logo, para andar no sentido
// dos comandos positivos, o setpoint deve ser NEGATIVO (-1).
// Se o robo andar para tras no modo 1, troque para +1.
const int TRAJ_LEAN_DIRECTION = -1;

// ---- Habilitacao da trajetoria ----
const double TRAJ_BALANCE_MIN_DEG = -10.0;
const double TRAJ_BALANCE_MAX_DEG = 10.0;

const unsigned long TRAJ_STABLE_TIME_MS = 1000;

// ---- Estado ----
bool trajectoryActive = false;
bool trajectoryCompleted = false;
bool trajectoryHasStarted = false;

unsigned long trajectoryStableSince = 0;
unsigned long trajectoryLastUpdate = 0;
unsigned long trajectoryRampStart = 0;
unsigned long trajectoryElapsedMs = 0;

double trajectoryU = 0.0;             // parametro da curva
double trajectoryX = 0.0;             // posicao de referencia (m)
double trajectoryY = 0.0;
double trajectoryDistanceM = 0.0;     // distancia de referencia percorrida

double trajectoryV = 0.0;             // v de referencia, com rampa (m/s)
double trajectoryOmega = 0.0;         // omega de referencia, com rampa (rad/s)
double trajectoryCurvature = 0.0;     // curvatura (1/m)

double TRAJ_PATH_LENGTH_M = 0.0;      // calculado no setup

int lastLeftMotorCommand = 0;
int lastRightMotorCommand = 0;
double lastCommonMotorCommand = 0.0;

// ================================================================
// GEOMETRIA DA CURVA: r(u) = (x(u), y(u)) e suas derivadas em u
// ================================================================

void pathAt(double u, double &x, double &y,
            double &dx, double &dy, double &ddx, double &ddy) {

  x = 0.0; y = 0.0; dx = 0.0; dy = 0.0; ddx = 0.0; ddy = 0.0;

  if (TRAJ_TYPE == TRAJ_CIRCLE) {

    // u = angulo (rad)
    x   = TRAJ_RADIUS_M * cos(u);
    y   = TRAJ_RADIUS_M * sin(u);
    dx  = -TRAJ_RADIUS_M * sin(u);
    dy  =  TRAJ_RADIUS_M * cos(u);
    ddx = -TRAJ_RADIUS_M * cos(u);
    ddy = -TRAJ_RADIUS_M * sin(u);

  } else if (TRAJ_TYPE == TRAJ_LINE) {

    // u = distancia em X (m)
    x  = u;
    dx = 1.0;

  } else {

    // u = distancia em X (m)
    double k = 2.0 * M_PI * TRAJ_SINE_PERIODS / TRAJ_SINE_LENGTH_M;

    x   = u;
    y   = TRAJ_SINE_AMP_M * sin(k * u);
    dx  = 1.0;
    dy  = TRAJ_SINE_AMP_M * k * cos(k * u);
    ddy = -TRAJ_SINE_AMP_M * k * k * sin(k * u);
  }
}

// Valor final do parametro u

double pathEndU() {

  if (TRAJ_TYPE == TRAJ_CIRCLE) {
    return (TRAJ_CIRCLE_LAPS <= 0.0) ? 1.0e12
                                     : 2.0 * M_PI * TRAJ_CIRCLE_LAPS;
  }

  if (TRAJ_TYPE == TRAJ_LINE) return TRAJ_LINE_LENGTH_M;

  return TRAJ_SINE_LENGTH_M;
}

// |dr/du|: comprimento de arco por unidade de u

double pathRate(double u) {

  double x, y, dx, dy, ddx, ddy;

  pathAt(u, x, y, dx, dy, ddx, ddy);

  return sqrt(dx * dx + dy * dy);
}

// Comprimento da curva (regra dos trapezios)

double calculatePathLength() {

  double uEnd = pathEndU();

  if (uEnd > 1.0e6) uEnd = 2.0 * M_PI;   // circulo continuo: uma volta

  const int STEPS = 2000;

  double du = uEnd / STEPS;
  double length = 0.0;

  for (int i = 0; i <= STEPS; i++) {

    double r = pathRate(i * du);

    length += (i == 0 || i == STEPS) ? 0.5 * r : r;
  }

  return length * du;
}

// ================================================================
// VELOCIDADE LINEAR E ANGULAR DE REFERENCIA
// ================================================================
//
// Aplica v = sqrt(x'^2 + y'^2) e
// omega = (x' y'' - y' x'') / (x'^2 + y'^2) com derivadas no TEMPO,
// obtidas das derivadas em u pela regra da cadeia (du/dt = speed/|r'|).
// Os termos com u'' se cancelam no numerador de omega.

void trajectoryCommands(double u, double speed,
                        double &v, double &w, double &kappa) {

  double x, y, dx, dy, ddx, ddy;

  pathAt(u, x, y, dx, dy, ddx, ddy);

  double sp2 = dx * dx + dy * dy;

  if (sp2 < 1.0e-12 || speed <= 0.0) {
    v = 0.0;
    w = 0.0;
    kappa = 0.0;
    return;
  }

  double udot = speed / sqrt(sp2);

  double xd  = dx * udot;
  double yd  = dy * udot;
  double xdd = ddx * udot * udot;
  double ydd = ddy * udot * udot;

  double s2 = xd * xd + yd * yd;

  v = sqrt(s2);                          // = speed
  w = (xd * ydd - yd * xdd) / s2;        // rad/s
  kappa = w / v;                         // 1/m
}

// ================================================================
// ATUALIZACAO DA TRAJETORIA
// ================================================================

void updateTrajectory(unsigned long now) {

  if (!trajectoryActive || trajectoryCompleted) return;

  unsigned long elapsedMs = now - trajectoryLastUpdate;

  trajectoryLastUpdate = now;

  // Evita um salto grande no parametro se o loop atrasar.
  if (elapsedMs > 50) elapsedMs = 50;

  double dt = elapsedMs / 1000.0;

  trajectoryElapsedMs += elapsedMs;

  // Rampa de partida: escala v e omega juntos (mantem a curvatura).
  double ramp = 1.0;

  if (TRAJ_RAMP_S > 0.0) {
    ramp = constrain(
      ((now - trajectoryRampStart) / 1000.0) / TRAJ_RAMP_S,
      0.0, 1.0
    );
  }

  // v, omega e curvatura no ponto atual da curva.
  double v, w, kappa;

  trajectoryCommands(trajectoryU, TRAJ_REF_SPEED_MPS, v, w, kappa);

  trajectoryV = v * ramp;
  trajectoryOmega = w * ramp;
  trajectoryCurvature = kappa;

  // Avanca o parametro u: ds = v * dt (metodo do ponto medio).
  double ds = trajectoryV * dt;

  if (ds > 0.0) {

    double uMid = trajectoryU + 0.5 * ds / pathRate(trajectoryU);

    trajectoryU += ds / pathRate(uMid);

    trajectoryDistanceM += ds;
  }

  double uEnd = pathEndU();

  if (trajectoryU >= uEnd) {

    trajectoryU = uEnd;

    trajectoryCompleted = true;
    trajectoryActive = false;
  }

  // Posicao de referencia
  double dx, dy, ddx, ddy;

  pathAt(trajectoryU, trajectoryX, trajectoryY, dx, dy, ddx, ddy);

  if (trajectoryCompleted) {

    trajectoryV = 0.0;
    trajectoryOmega = 0.0;

    Serial.println();
    Serial.println("====================================");
    Serial.println("TRAJETORIA CONCLUIDA!");
    Serial.println("====================================");

    Serial.print("X final: ");
    Serial.print(trajectoryX, 3);
    Serial.println(" m");

    Serial.print("Y final: ");
    Serial.print(trajectoryY, 3);
    Serial.println(" m");

    Serial.print("Distancia de referencia: ");
    Serial.print(trajectoryDistanceM, 3);
    Serial.println(" m");

    Serial.print("Tempo efetivo: ");
    Serial.print(trajectoryElapsedMs / 1000.0, 3);
    Serial.println(" s");

    Serial.println("Mantendo apenas o autoequilibrio.");
    Serial.println("====================================");
  }
}

// ================================================================
// ACIONAMENTO DOS MOTORES - SOMENTE EQUILIBRIO
// ================================================================

void applyBalanceOnly() {

  // Sem trajetoria: setpoint de volta ao valor de equilibrio.
  setpointPitchAngle = SETPOINT_PITCH_ANGLE_OFFSET;

  trajectoryV = 0.0;
  trajectoryOmega = 0.0;

  // O comando dos motores depende somente do PID de equilibrio.
  double common = constrain(
    pitchPIDOutput,
    (double)-PID_MAX_LIMIT,
    (double)PID_MAX_LIMIT
  );

  int command = (int)round(common);

  lastCommonMotorCommand = common;

  lastLeftMotorCommand = command;
  lastRightMotorCommand = command;

  rotateMotors(command, command);
}

// ================================================================
// ACIONAMENTO DOS MOTORES - TRAJETORIA E EQUILIBRIO
// ================================================================

void applyTrajectoryAndBalance() {

  // ---- Avanco (v) ----
  double forwardPWM = 0.0;

  if (TRAJ_FORWARD_MODE == 0) {

    // PWM proporcional a v, somado a saida do PID.
    setpointPitchAngle = SETPOINT_PITCH_ANGLE_OFFSET;

    forwardPWM = trajectoryV / TRAJ_MPS_PER_PWM;

  } else {

    // Inclinacao proporcional a v; o PID segura essa inclinacao.
    double lean = TRAJ_LEAN_DIRECTION * K_LEAN_DEG_PER_MS * trajectoryV;

    lean = constrain(lean, -TRAJ_MAX_LEAN_DEG, TRAJ_MAX_LEAN_DEG);

    setpointPitchAngle = SETPOINT_PITCH_ANGLE_OFFSET + lean;
  }

  // ---- Curva (omega) ----
  double turnPWM =
    TRAJ_TURN_DIRECTION * K_TURN_PWM_PER_RAD * trajectoryOmega;

  turnPWM = constrain(turnPWM, -TRAJ_MAX_TURN_PWM, TRAJ_MAX_TURN_PWM);

  // ---- Comandos das rodas ----
  double common = pitchPIDOutput + forwardPWM;

  int leftCommand = (int)round(common - turnPWM);
  int rightCommand = (int)round(common + turnPWM);

  leftCommand = constrain(leftCommand, -PID_MAX_LIMIT, PID_MAX_LIMIT);
  rightCommand = constrain(rightCommand, -PID_MAX_LIMIT, PID_MAX_LIMIT);

  lastCommonMotorCommand = common;

  lastLeftMotorCommand = leftCommand;
  lastRightMotorCommand = rightCommand;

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

  // ==============================================================
  // OFFSETS DA CALIBRACAO
  // ==============================================================

  mpu.setXAccelOffset(-2548);
  mpu.setYAccelOffset(1827);
  mpu.setZAccelOffset(614);

  mpu.setXGyroOffset(80);
  mpu.setYGyroOffset(-25);
  mpu.setZGyroOffset(13);

  Serial.println("Offsets calibrados aplicados.");

  // Habilita o DMP.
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

  // Resumo da trajetoria
  TRAJ_PATH_LENGTH_M = calculatePathLength();

  Serial.print("Trajetoria: ");
  Serial.println(TRAJ_TYPE == TRAJ_CIRCLE ? "circunferencia" :
                 TRAJ_TYPE == TRAJ_LINE ? "reta" : "senoide");

  Serial.print("Comprimento da curva: ");
  Serial.print(TRAJ_PATH_LENGTH_M, 3);
  Serial.println(" m");

  Serial.print("Velocidade de referencia: ");
  Serial.print(TRAJ_REF_SPEED_MPS, 4);
  Serial.println(" m/s");

  Serial.print("Tempo estimado: ");
  Serial.print(TRAJ_PATH_LENGTH_M / TRAJ_REF_SPEED_MPS + TRAJ_RAMP_S / 2.0, 1);
  Serial.println(" s");

  Serial.print("Ganho de curva: ");
  Serial.print(K_TURN_PWM_PER_RAD, 2);
  Serial.println(" PWM por rad/s");

  setupMotors();
  setupMPU();

  // PID de equilibrio (antes feito em setupPID(), no pidv5.ino)
  pitchPID.SetOutputLimits(PID_MIN_LIMIT, PID_MAX_LIMIT);
  pitchPID.SetSampleTime(PID_SAMPLE_TIME_IN_MILLI);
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
  Serial.println("Ajustes PID disponiveis pela pagina web.");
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

    bool insideBalanceRange =
      pitchGyroAngle >= TRAJ_BALANCE_MIN_DEG &&
      pitchGyroAngle <= TRAJ_BALANCE_MAX_DEG;

    // Habilita ou retoma a trajetoria apos o tempo de estabilidade.
    if (!trajectoryCompleted && insideBalanceRange) {

      if (trajectoryStableSince == 0) {
        trajectoryStableSince = now;
      }

      if (!trajectoryActive &&
          (now - trajectoryStableSince >= TRAJ_STABLE_TIME_MS)) {

        trajectoryActive = true;
        trajectoryLastUpdate = now;
        trajectoryRampStart = now;

        if (!trajectoryHasStarted) {

          trajectoryHasStarted = true;

          Serial.println("Trajetoria iniciada.");

        } else {

          Serial.println("Trajetoria retomada.");
        }
      }

    } else if (!trajectoryCompleted) {

      // Se sair da faixa, pausa a trajetoria e preserva o progresso.
      trajectoryStableSince = 0;
      trajectoryActive = false;
    }

    // Seleciona o acionamento conforme o estado da trajetoria.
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

    // ============================================================
    // DEBUG
    // ============================================================

    #ifdef PRINT_DEBUG_BUILD

      Serial.print("Angulo: ");
      Serial.print(pitchGyroAngle, 2);

      Serial.print(" | Setpoint: ");
      Serial.print(setpointPitchAngle, 2);

      Serial.print(" | PID pitch: ");
      Serial.print(pitchPIDOutput, 2);

      Serial.print(" | u: ");
      Serial.print(trajectoryU, 4);

      Serial.print(" | x ref (m): ");
      Serial.print(trajectoryX, 3);

      Serial.print(" | y ref (m): ");
      Serial.print(trajectoryY, 3);

      Serial.print(" | v (m/s): ");
      Serial.print(trajectoryV, 3);

      Serial.print(" | omega (rad/s): ");
      Serial.print(trajectoryOmega, 3);

      Serial.print(" | curvatura (1/m): ");
      Serial.print(trajectoryCurvature, 3);

      Serial.print(" | motor E: ");
      Serial.print(lastLeftMotorCommand);

      Serial.print(" | motor D: ");
      Serial.print(lastRightMotorCommand);

      Serial.print(" | traj ativa: ");

      Serial.println(trajectoryActive ? "SIM" : "NAO");

    #endif
  }
}

#include "server3.h"
