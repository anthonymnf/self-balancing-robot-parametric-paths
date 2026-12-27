
double limite = 0.02 * 90.0;

long sustainTime(double entrada, double setpoint) {
  static bool medida_inicio_sustain = true;
  static bool medida_fim_sustain = false;

  static long tempo_inicial_sustain = 0;
  static long tempo_final_sustain = 0;

  if (medida_inicio_sustain &&
      (abs(entrada - setpoint) > limite)) {
    tempo_inicial_sustain = millis();
    medida_inicio_sustain = false;
  }

  if (!medida_inicio_sustain) {
    if (!medida_fim_sustain &&
        (abs(entrada - setpoint) <= limite)) {
      tempo_final_sustain = millis();
      medida_fim_sustain = true;
    }

    if (tempo_final_sustain != 0 &&
        (millis() - tempo_final_sustain) > 500) {
      long Ts = tempo_final_sustain - tempo_inicial_sustain;
      return Ts;
    }

    if (abs(entrada - setpoint) > limite) {
      medida_fim_sustain = false;
      tempo_final_sustain = 0;
    }
  }

  return 0;
}

long UpTime(double entrada, double setpoint) {
  static bool medida_inicio_over = true;
  static bool medida_fim_over = false;

  static long tempo_inicial_over = 0;
  static long tempo_final_over = 0;

  if (medida_inicio_over && ((entrada - setpoint) > 0)) {
    tempo_inicial_over = millis();
    medida_inicio_over = false;
  }

  if (!medida_inicio_over) {
    if (!medida_fim_over && ((entrada - setpoint) <= 0)) {
      tempo_final_over = millis();
      medida_fim_over = true;
    }

    if (tempo_final_over != 0) {
      return tempo_final_over - tempo_inicial_over;
    }
  }

  return 0;
}

long DownTime(double entrada, double setpoint) {
  static bool medida_inicio_under = true;
  static bool medida_fim_under = false;

  static long tempo_inicial_down = 0;
  static long tempo_final_down = 0;

  if (medida_inicio_under && ((entrada - setpoint) < 0)) {
    tempo_inicial_down = millis();
    medida_inicio_under = false;
  }

  if (!medida_inicio_under) {
    if (!medida_fim_under && ((entrada - setpoint) >= 0)) {
      tempo_final_down = millis();
      medida_fim_under = true;
    }

    if (tempo_final_down != 0) {
      return tempo_final_down - tempo_inicial_down;
    }
  }

  return 0;
}

void computeTime(double entrada, double setpoint) {
  static bool printEnable = true;

  long Ts = sustainTime(entrada, setpoint);
  long UpT = UpTime(entrada, setpoint);
  long DnT = DownTime(entrada, setpoint);

  if (printEnable && Ts != 0 && UpT != 0 && DnT != 0) {
    Serial.print("Tempo de Acomodacao: ");
    Serial.println(Ts);

    Serial.print("Tempo de Overshoot: ");
    Serial.println(UpT);

    Serial.print("Tempo de Undershoot: ");
    Serial.println(DnT);

    printEnable = false;
  }
}
