// ================================================================
// CONTROLADOR PID PROPRIO (SEM BIBLIOTECAS EXTERNAS)
// ================================================================
//
// Implementacao equivalente a biblioteca Arduino PID_v1 (Brett
// Beauregard) no modo usado neste projeto:
//   - Proporcional sobre o ERRO
//   - Derivativo sobre a MEDIDA (evita "chute" ao mudar o setpoint)
//   - Integral com saturacao (anti-windup)
//   - Calculo a cada SampleTime milissegundos
//   - Acao DIRETA (saida sobe quando o erro e positivo)
//
// Equacao discreta, com Ts = SampleTime em segundos:
//
//   erro      = setpoint - entrada
//   integral += Ki * Ts * erro               (limitada a [outMin, outMax])
//   saida     = Kp * erro + integral - (Kd / Ts) * (entrada - entradaAnterior)
//   saida     = limitada a [outMin, outMax]
//
// Os ganhos Kp, Ki e Kd sao os mesmos da pagina web e do codigo
// anterior; nenhuma sintonia automatica e feita aqui.
// ================================================================

#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

#include <Arduino.h>

enum PIDMode { MANUAL = 0, AUTOMATIC = 1 };

class PIDController {
public:
  PIDController(double* input, double* output, double* setpoint,
                double kp, double ki, double kd)
    : myInput(input), myOutput(output), mySetpoint(setpoint),
      outMin(0.0), outMax(255.0),
      sampleTimeMs(100), inAuto(false),
      outputSum(0.0), lastInput(0.0)
  {
    SetTunings(kp, ki, kd);
    lastTime = millis() - sampleTimeMs;
  }

  // Liga (AUTOMATIC) ou desliga (MANUAL) o calculo.
  // Na passagem de MANUAL para AUTOMATIC o controlador e
  // reinicializado para nao haver salto na saida.
  void SetMode(int mode) {
    bool newAuto = (mode == AUTOMATIC);
    if (newAuto && !inAuto) {
      initialize();
    }
    inAuto = newAuto;
  }

  void SetOutputLimits(double minimo, double maximo) {
    if (minimo >= maximo) return;

    outMin = minimo;
    outMax = maximo;

    if (inAuto) {
      *myOutput = constrain(*myOutput, outMin, outMax);
      outputSum = constrain(outputSum, outMin, outMax);
    }
  }

  // Periodo de calculo em milissegundos.
  void SetSampleTime(int newSampleTimeMs) {
    if (newSampleTimeMs <= 0) return;

    sampleTimeMs = (unsigned long)newSampleTimeMs;
    updateInternalGains();
  }

  // Altera os ganhos em tempo de execucao (usado pela pagina web).
  // Ganhos negativos sao ignorados.
  void SetTunings(double kp, double ki, double kd) {
    if (kp < 0 || ki < 0 || kd < 0) return;

    dispKp = kp;
    dispKi = ki;
    dispKd = kd;

    updateInternalGains();
  }

  // Executa um passo do PID se ja passou o tempo de amostragem.
  // Retorna true quando uma nova saida foi calculada.
  bool Compute() {
    if (!inAuto) return false;

    unsigned long now = millis();
    unsigned long timeChange = now - lastTime;

    if (timeChange < sampleTimeMs) return false;

    double input = *myInput;
    double error = *mySetpoint - input;
    double dInput = input - lastInput;

    // Termo integral acumulado, com anti-windup
    outputSum += ki * error;
    outputSum = constrain(outputSum, outMin, outMax);

    // P (sobre o erro) + I - D (sobre a medida)
    double output = kp * error + outputSum - kd * dInput;
    output = constrain(output, outMin, outMax);

    *myOutput = output;

    lastInput = input;
    lastTime = now;
    return true;
  }

  // Ganhos como o usuario informou (Kp, Ki, Kd)
  double GetKp() const { return dispKp; }
  double GetKi() const { return dispKi; }
  double GetKd() const { return dispKd; }

  // Ganhos internos ja convertidos para o periodo de amostragem
  double GetInternalKp() const { return kp; }
  double GetInternalKi() const { return ki; }   // = Ki * Ts
  double GetInternalKd() const { return kd; }   // = Kd / Ts

  unsigned long GetSampleTime() const { return sampleTimeMs; }
  int GetMode() const { return inAuto ? AUTOMATIC : MANUAL; }

private:
  void initialize() {
    outputSum = constrain(*myOutput, outMin, outMax);
    lastInput = *myInput;
  }

  void updateInternalGains() {
    double Ts = (double)sampleTimeMs / 1000.0;

    kp = dispKp;
    ki = dispKi * Ts;
    kd = dispKd / Ts;
  }

  double* myInput;
  double* myOutput;
  double* mySetpoint;

  double dispKp = 0, dispKi = 0, dispKd = 0;   // ganhos do usuario
  double kp = 0, ki = 0, kd = 0;               // ganhos internos

  double outMin, outMax;

  unsigned long sampleTimeMs;
  unsigned long lastTime;

  bool inAuto;
  double outputSum;
  double lastInput;
};

#endif
