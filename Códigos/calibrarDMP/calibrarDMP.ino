
#include <Wire.h>
#include "MPU6050_6Axis_MotionApps20.h"

// =====================================================
// MPU6050
// =====================================================

MPU6050 mpu;

uint8_t devStatus = 0;

// =====================================================
// CONFIGURACAO
// =====================================================

#define SDA_PIN 21
#define SCL_PIN 22

// =====================================================
// SETUP
// =====================================================

void setup() {

  Serial.begin(115200);
  delay(1000);

  Serial.println();
  Serial.println("================================================");
  Serial.println("       CALIBRACAO MPU6050 - ESP32 + DMP");
  Serial.println("================================================");

  // Inicializa I2C nos pinos da montagem
  Serial.println();
  Serial.println("Inicializando I2C...");

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);

  // Inicializa o sensor
  Serial.println("Inicializando MPU6050...");

  mpu.initialize();

  // Verifica comunicacao
  if (!mpu.testConnection()) {

    Serial.println();
    Serial.println("ERRO: MPU6050 nao encontrado!");
    Serial.println("Verifique SDA, SCL, VCC e GND.");

    while (true) {
      delay(1000);
    }
  }

  Serial.println("MPU6050 encontrado!");

  // Inicializa DMP
  Serial.println();
  Serial.println("Inicializando DMP...");

  devStatus = mpu.dmpInitialize();

  if (devStatus != 0) {

    Serial.println();
    Serial.println("ERRO ao inicializar o DMP!");
    Serial.print("Codigo do erro: ");
    Serial.println(devStatus);

    while (true) {
      delay(1000);
    }
  }

  Serial.println("DMP inicializado com sucesso!");

  // ===================================================
  // PREPARACAO PARA CALIBRACAO
  // ===================================================

  Serial.println();
  Serial.println("================================================");
  Serial.println("          PREPARACAO PARA CALIBRACAO");
  Serial.println("================================================");

  Serial.println();
  Serial.println("IMPORTANTE:");
  Serial.println("1. Deixe o MPU6050 completamente imovel.");
  Serial.println("2. Mantenha a orientacao final de montagem.");
  Serial.println("3. Nao toque no robo durante a calibracao.");
  Serial.println("4. Apoie o robo em uma superficie estavel.");
  Serial.println();
  Serial.println("Pressione qualquer tecla no Monitor Serial");
  Serial.println("para iniciar a calibracao.");
  Serial.println();

  // Aguarda comando do usuario
  while (Serial.available() == 0) {
    delay(10);
  }

  // Limpa os caracteres recebidos
  while (Serial.available() > 0) {
    Serial.read();
  }

  // ===================================================
  // CALIBRACAO
  // ===================================================

  Serial.println();
  Serial.println("================================================");
  Serial.println("             INICIANDO CALIBRACAO");
  Serial.println("================================================");

  Serial.println();
  Serial.println("Calibrando acelerometro...");
  mpu.CalibrateAccel(6);

  Serial.println();
  Serial.println("Calibrando giroscopio...");
  mpu.CalibrateGyro(6);

  // ===================================================
  // EXIBICAO DOS OFFSETS
  // ===================================================

  Serial.println();
  Serial.println("================================================");
  Serial.println("              OFFSETS CALIBRADOS");
  Serial.println("================================================");

  Serial.println();
  Serial.println("Copie os valores abaixo para guardar:");

  mpu.PrintActiveOffsets();

  Serial.println();
  Serial.println("================================================");
  Serial.println("           CALIBRACAO CONCLUIDA");
  Serial.println("================================================");

  Serial.println();
  Serial.println("Envie a saida completa para analisarmos");
  Serial.println("os offsets antes de atualizar o controle.");
}

// =====================================================
// LOOP
// =====================================================

void loop() {
  // O procedimento de calibracao ocorre uma unica vez.
}
