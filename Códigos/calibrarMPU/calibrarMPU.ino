/*
 * ============================================================
 * CALIBRAÇÃO DO MPU6050 - ESP32
 * ============================================================
 *
 * Biblioteca:
 * Adafruit_MPU6050
 *
 * ESP32:
 * SDA -> GPIO 21
 * SCL -> GPIO 22
 *
 * MPU6050:
 * VCC -> 3.3 V
 * GND -> GND
 * SDA -> GPIO 21
 * SCL -> GPIO 22
 *
 * Procedimento:
 * - Descarta as primeiras 100 leituras
 * - Coleta 1000 amostras
 * - Calcula a média
 * - Calcula os erros (bias)
 * - Repete o procedimento para verificar a calibração
 *
 * IMPORTANTE:
 * O MPU6050 deve permanecer completamente imóvel
 * durante todo o processo.
 * ============================================================
 */

#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

// ============================================================
// CONFIGURAÇÕES
// ============================================================

// Pinos I2C do ESP32
#define SDA_PIN 21
#define SCL_PIN 22

// Quantidade de amostras utilizadas
#define NUM_AMOSTRAS 1000

// Quantidade de leituras descartadas inicialmente
#define DESCARTAR 100

// Número máximo de ciclos de calibração
#define MAX_ITERACOES 10

// Tolerâncias utilizadas na verificação
// Acelerômetro: m/s²
#define TOLERANCIA_ACEL 0.05

// Giroscópio: rad/s
#define TOLERANCIA_GIRO 0.005


// ============================================================
// OBJETO MPU6050
// ============================================================

Adafruit_MPU6050 mpu;


// ============================================================
// VARIÁVEIS
// ============================================================

// Médias das leituras
float mediaAx = 0.0;
float mediaAy = 0.0;
float mediaAz = 0.0;

float mediaGx = 0.0;
float mediaGy = 0.0;
float mediaGz = 0.0;


// ============================================================
// VARIÁVEIS DOS OFFSETS
// ============================================================

float offsetAx = 0.0;
float offsetAy = 0.0;
float offsetAz = 0.0;

float offsetGx = 0.0;
float offsetGy = 0.0;
float offsetGz = 0.0;


// ============================================================
// SETUP
// ============================================================

void setup() {

  Serial.begin(115200);

  delay(2000);

  Serial.println();
  Serial.println("================================================");
  Serial.println("       CALIBRACAO DO MPU6050 - ESP32");
  Serial.println("================================================");
  Serial.println();


  // ----------------------------------------------------------
  // Inicialização do I2C
  // ----------------------------------------------------------

  Serial.println("Inicializando I2C...");

  Wire.begin(SDA_PIN, SCL_PIN);

  delay(500);


  // ----------------------------------------------------------
  // Inicialização do MPU6050
  // ----------------------------------------------------------

  Serial.println("Inicializando MPU6050...");

  if (!mpu.begin(0x68, &Wire)) {

    Serial.println();
    Serial.println("ERRO: MPU6050 nao encontrado!");
    Serial.println();

    Serial.println("Verifique as conexoes:");
    Serial.println();
    Serial.println("MPU6050 VCC -> ESP32 3.3V");
    Serial.println("MPU6050 GND -> ESP32 GND");
    Serial.println("MPU6050 SDA -> ESP32 GPIO 21");
    Serial.println("MPU6050 SCL -> ESP32 GPIO 22");
    Serial.println();

    Serial.println("Se o sensor utilizar endereco 0x69,");
    Serial.println("altere mpu.begin(0x68, &Wire) para:");
    Serial.println();
    Serial.println("mpu.begin(0x69, &Wire)");
    Serial.println();

    while (1) {
      delay(1000);
    }
  }


  Serial.println("MPU6050 encontrado!");
  Serial.println();


  // ----------------------------------------------------------
  // Configuração do acelerômetro
  // ----------------------------------------------------------

  // Escala: ±2 g
  mpu.setAccelerometerRange(MPU6050_RANGE_2_G);


  // ----------------------------------------------------------
  // Configuração do giroscópio
  // ----------------------------------------------------------

  // Escala: ±250 graus/s
  mpu.setGyroRange(MPU6050_RANGE_250_DEG);


  // ----------------------------------------------------------
  // Filtro interno
  // ----------------------------------------------------------

  // Banda de filtragem configurada para 21 Hz.
  // Isso reduz parte do ruído de alta frequência durante
  // a aquisição das amostras.
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);


  delay(1000);


  // ==========================================================
  // INSTRUÇÕES
  // ==========================================================

  Serial.println("================================================");
  Serial.println("       PREPARACAO PARA CALIBRACAO");
  Serial.println("================================================");
  Serial.println();

  Serial.println("IMPORTANTE!");
  Serial.println();

  Serial.println("1. Deixe o MPU6050 completamente PARADO.");
  Serial.println("2. Nao toque no sensor durante a calibracao.");
  Serial.println("3. Coloque o sensor na orientacao horizontal.");
  Serial.println("4. A face dos componentes deve ficar voltada");
  Serial.println("   para cima.");
  Serial.println();

  Serial.println("O sensor sera utilizado como referencia");
  Serial.println("para determinar os erros de aceleracao");
  Serial.println("e velocidade angular.");
  Serial.println();


  // ----------------------------------------------------------
  // Contagem regressiva
  // ----------------------------------------------------------

  Serial.println("A calibracao comecara em:");

  for (int i = 5; i > 0; i--) {

    Serial.print(i);
    Serial.println("...");

    delay(1000);
  }


  Serial.println();
  Serial.println("================================================");
  Serial.println("          INICIANDO CALIBRACAO");
  Serial.println("================================================");
  Serial.println();


  // ==========================================================
  // CALIBRAÇÃO
  // ==========================================================

  realizarCalibracao();


  // ==========================================================
  // RESULTADO FINAL
  // ==========================================================

  Serial.println();
  Serial.println("================================================");
  Serial.println("          CALIBRACAO FINALIZADA");
  Serial.println("================================================");
  Serial.println();

  Serial.println("OFFSETS CALCULADOS:");
  Serial.println();

  Serial.print("Offset AX = ");
  Serial.print(offsetAx, 6);
  Serial.println(" m/s²");

  Serial.print("Offset AY = ");
  Serial.print(offsetAy, 6);
  Serial.println(" m/s²");

  Serial.print("Offset AZ = ");
  Serial.print(offsetAz, 6);
  Serial.println(" m/s²");

  Serial.println();

  Serial.print("Offset GX = ");
  Serial.print(offsetGx, 6);
  Serial.println(" rad/s");

  Serial.print("Offset GY = ");
  Serial.print(offsetGy, 6);
  Serial.println(" rad/s");

  Serial.print("Offset GZ = ");
  Serial.print(offsetGz, 6);
  Serial.println(" rad/s");

  Serial.println();


  // ==========================================================
  // LEITURA FINAL
  // ==========================================================

  Serial.println("================================================");
  Serial.println("       VERIFICACAO APOS CALIBRACAO");
  Serial.println("================================================");
  Serial.println();

  verificarCalibracao();


  Serial.println();
  Serial.println("================================================");
  Serial.println("Fim da calibracao.");
  Serial.println("================================================");
}


// ============================================================
// LOOP
// ============================================================

void loop() {

  /*
   * O loop apenas mostra as leituras atuais.
   *
   * Os valores de offset calculados anteriormente sao
   * subtraidos matematicamente para facilitar a verificacao.
   */

  sensors_event_t acelerometro;
  sensors_event_t giroscopio;
  sensors_event_t temperatura;

  mpu.getEvent(
    &acelerometro,
    &giroscopio,
    &temperatura
  );


  // ----------------------------------------------------------
  // Corrige as leituras utilizando os offsets encontrados
  // ----------------------------------------------------------

  float axCorrigido =
    acelerometro.acceleration.x - offsetAx;

  float ayCorrigido =
    acelerometro.acceleration.y - offsetAy;

  float azCorrigido =
    acelerometro.acceleration.z - offsetAz;


  float gxCorrigido =
    giroscopio.gyro.x - offsetGx;

  float gyCorrigido =
    giroscopio.gyro.y - offsetGy;

  float gzCorrigido =
    giroscopio.gyro.z - offsetGz;


  // ----------------------------------------------------------
  // Exibe os valores
  // ----------------------------------------------------------

  Serial.print("AX: ");
  Serial.print(axCorrigido, 4);

  Serial.print(" | AY: ");
  Serial.print(ayCorrigido, 4);

  Serial.print(" | AZ: ");
  Serial.print(azCorrigido, 4);

  Serial.print(" | GX: ");
  Serial.print(gxCorrigido, 4);

  Serial.print(" | GY: ");
  Serial.print(gyCorrigido, 4);

  Serial.print(" | GZ: ");
  Serial.println(gzCorrigido, 4);


  delay(500);
}


// ============================================================
// FUNÇÃO: REALIZAR CALIBRAÇÃO
// ============================================================

void realizarCalibracao() {

  for (int iteracao = 0;
       iteracao < MAX_ITERACOES;
       iteracao++) {

    Serial.println("-----------------------------------------------");

    Serial.print("Iteracao ");
    Serial.print(iteracao + 1);
    Serial.print(" de ");
    Serial.println(MAX_ITERACOES);

    Serial.println("-----------------------------------------------");


    // --------------------------------------------------------
    // Coleta as médias
    // --------------------------------------------------------

    calcularMedias();


    // --------------------------------------------------------
    // Calcula os offsets
    // --------------------------------------------------------

    /*
     * Para o acelerômetro:
     *
     * AX esperado = 0
     * AY esperado = 0
     * AZ esperado = aproximadamente 9.80665 m/s²
     *
     * O valor de Z representa a gravidade quando o sensor
     * está horizontal com a face superior voltada para cima.
     */

    offsetAx = mediaAx;

    offsetAy = mediaAy;

    offsetAz = mediaAz - 9.80665;


    /*
     * Para o giroscópio:
     *
     * Quando o sensor está parado:
     *
     * GX = 0
     * GY = 0
     * GZ = 0
     */

    offsetGx = mediaGx;

    offsetGy = mediaGy;

    offsetGz = mediaGz;


    // --------------------------------------------------------
    // Mostra os resultados da iteração
    // --------------------------------------------------------

    Serial.println();
    Serial.println("Medias encontradas:");

    Serial.print("AX = ");
    Serial.print(mediaAx, 6);
    Serial.println(" m/s²");

    Serial.print("AY = ");
    Serial.print(mediaAy, 6);
    Serial.println(" m/s²");

    Serial.print("AZ = ");
    Serial.print(mediaAz, 6);
    Serial.println(" m/s²");

    Serial.print("GX = ");
    Serial.print(mediaGx, 6);
    Serial.println(" rad/s");

    Serial.print("GY = ");
    Serial.print(mediaGy, 6);
    Serial.println(" rad/s");

    Serial.print("GZ = ");
    Serial.print(mediaGz, 6);
    Serial.println(" rad/s");

    Serial.println();


    // --------------------------------------------------------
    // Verifica se está dentro da tolerância
    // --------------------------------------------------------

    bool acelerometroOK =
      abs(mediaAx) <= TOLERANCIA_ACEL &&
      abs(mediaAy) <= TOLERANCIA_ACEL &&
      abs(mediaAz - 9.80665) <= TOLERANCIA_ACEL;


    bool giroscopioOK =
      abs(mediaGx) <= TOLERANCIA_GIRO &&
      abs(mediaGy) <= TOLERANCIA_GIRO &&
      abs(mediaGz) <= TOLERANCIA_GIRO;


    if (acelerometroOK && giroscopioOK) {

      Serial.println();
      Serial.println(">>> SENSOR DENTRO DA TOLERANCIA <<<");
      Serial.println();

      break;
    }


    if (iteracao == MAX_ITERACOES - 1) {

      Serial.println();
      Serial.println("Atingido o numero maximo de iteracoes.");
      Serial.println("Os offsets calculados serao utilizados.");
      Serial.println();
    }
  }
}


// ============================================================
// FUNÇÃO: CALCULAR MÉDIAS
// ============================================================

void calcularMedias() {

  // ----------------------------------------------------------
  // Variáveis acumuladoras
  // ----------------------------------------------------------

  double somaAx = 0.0;
  double somaAy = 0.0;
  double somaAz = 0.0;

  double somaGx = 0.0;
  double somaGy = 0.0;
  double somaGz = 0.0;


  sensors_event_t acelerometro;
  sensors_event_t giroscopio;
  sensors_event_t temperatura;


  // ----------------------------------------------------------
  // Descarta as primeiras leituras
  // ----------------------------------------------------------

  Serial.print("Descartando ");
  Serial.print(DESCARTAR);
  Serial.println(" primeiras leituras...");


  for (int i = 0; i < DESCARTAR; i++) {

    mpu.getEvent(
      &acelerometro,
      &giroscopio,
      &temperatura
    );

    delay(2);
  }


  // ----------------------------------------------------------
  // Coleta das 1000 amostras
  // ----------------------------------------------------------

  Serial.print("Coletando ");
  Serial.print(NUM_AMOSTRAS);
  Serial.println(" amostras...");


  for (int i = 0; i < NUM_AMOSTRAS; i++) {

    mpu.getEvent(
      &acelerometro,
      &giroscopio,
      &temperatura
    );


    somaAx += acelerometro.acceleration.x;
    somaAy += acelerometro.acceleration.y;
    somaAz += acelerometro.acceleration.z;


    somaGx += giroscopio.gyro.x;
    somaGy += giroscopio.gyro.y;
    somaGz += giroscopio.gyro.z;


    delay(2);
  }


  // ----------------------------------------------------------
  // Calcula as médias
  // ----------------------------------------------------------

  mediaAx = somaAx / NUM_AMOSTRAS;
  mediaAy = somaAy / NUM_AMOSTRAS;
  mediaAz = somaAz / NUM_AMOSTRAS;

  mediaGx = somaGx / NUM_AMOSTRAS;
  mediaGy = somaGy / NUM_AMOSTRAS;
  mediaGz = somaGz / NUM_AMOSTRAS;


  Serial.println("Coleta concluida.");
}


// ============================================================
// FUNÇÃO: VERIFICAÇÃO FINAL
// ============================================================

void verificarCalibracao() {

  double somaAx = 0.0;
  double somaAy = 0.0;
  double somaAz = 0.0;

  double somaGx = 0.0;
  double somaGy = 0.0;
  double somaGz = 0.0;


  sensors_event_t acelerometro;
  sensors_event_t giroscopio;
  sensors_event_t temperatura;


  Serial.println("Coletando novas amostras...");
  Serial.println();


  // ----------------------------------------------------------
  // Coleta 1000 novas amostras
  // ----------------------------------------------------------

  for (int i = 0; i < NUM_AMOSTRAS; i++) {

    mpu.getEvent(
      &acelerometro,
      &giroscopio,
      &temperatura
    );


    // Aplica os offsets

    somaAx +=
      acelerometro.acceleration.x - offsetAx;

    somaAy +=
      acelerometro.acceleration.y - offsetAy;

    somaAz +=
      acelerometro.acceleration.z - offsetAz;


    somaGx +=
      giroscopio.gyro.x - offsetGx;

    somaGy +=
      giroscopio.gyro.y - offsetGy;

    somaGz +=
      giroscopio.gyro.z - offsetGz;


    delay(2);
  }


  // ----------------------------------------------------------
  // Calcula médias corrigidas
  // ----------------------------------------------------------

  float axFinal = somaAx / NUM_AMOSTRAS;
  float ayFinal = somaAy / NUM_AMOSTRAS;
  float azFinal = somaAz / NUM_AMOSTRAS;

  float gxFinal = somaGx / NUM_AMOSTRAS;
  float gyFinal = somaGy / NUM_AMOSTRAS;
  float gzFinal = somaGz / NUM_AMOSTRAS;


  // ----------------------------------------------------------
  // Mostra resultado
  // ----------------------------------------------------------

  Serial.println("RESULTADO APOS CORRECAO:");
  Serial.println();


  Serial.print("AX = ");
  Serial.print(axFinal, 6);
  Serial.println(" m/s²");


  Serial.print("AY = ");
  Serial.print(ayFinal, 6);
  Serial.println(" m/s²");


  Serial.print("AZ = ");
  Serial.print(azFinal, 6);
  Serial.println(" m/s²");


  Serial.print("GX = ");
  Serial.print(gxFinal, 6);
  Serial.println(" rad/s");


  Serial.print("GY = ");
  Serial.print(gyFinal, 6);
  Serial.println(" rad/s");


  Serial.print("GZ = ");
  Serial.print(gzFinal, 6);
  Serial.println(" rad/s");


  Serial.println();


  Serial.println("Valores esperados aproximadamente:");

  Serial.println("AX -> 0 m/s²");
  Serial.println("AY -> 0 m/s²");
  Serial.println("AZ -> 9.80665 m/s²");

  Serial.println("GX -> 0 rad/s");
  Serial.println("GY -> 0 rad/s");
  Serial.println("GZ -> 0 rad/s");
}
