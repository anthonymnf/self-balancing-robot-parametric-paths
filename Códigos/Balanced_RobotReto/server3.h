
#ifndef SERVER3_H
#define SERVER3_H

// ================================================================
// SERVIDOR WEB - MONITORAMENTO DO ROBO E DA TRAJETORIA
// ================================================================

void handleRoot() {

  String html = R"rawliteral(
<!DOCTYPE html>
<html lang="pt-BR">

<head>

  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">

  <title>Robô Equilibrista</title>

  <style>

    * {
      box-sizing: border-box;
    }

    body {
      font-family: Arial, sans-serif;
      max-width: 850px;
      margin: 20px auto;
      padding: 12px;
      background: #f3f5f8;
      color: #172033;
    }

    .card {
      background: white;
      padding: 20px;
      margin-bottom: 18px;
      border-radius: 12px;
      box-shadow: 0 2px 8px #0001;
    }

    h1, h2 {
      margin-top: 0;
    }

    h2 {
      font-size: 20px;
    }

    label {
      display: block;
      margin-top: 12px;
      font-weight: bold;
    }

    input {
      width: 100%;
      padding: 10px;
      margin-top: 5px;
      font-size: 16px;
      border: 1px solid #ccd2dc;
      border-radius: 6px;
    }

    button {
      width: 100%;
      margin-top: 15px;
      padding: 12px;
      border: 0;
      border-radius: 7px;
      background: #245bc5;
      color: white;
      font-size: 16px;
      cursor: pointer;
    }

    button:hover {
      background: #19469b;
    }

    .grid {
      display: grid;
      grid-template-columns:
        repeat(auto-fit, minmax(180px, 1fr));
      gap: 12px;
    }

    .metric {
      padding: 14px;
      background: #f3f5f8;
      border-radius: 8px;
    }

    .metric p {
      margin: 5px 0;
      font-size: 14px;
      color: #596579;
    }

    .value {
      font-weight: bold;
      font-size: 22px;
    }

    .status {
      font-weight: bold;
      padding: 12px;
      border-radius: 7px;
      background: #f3f5f8;
      margin-top: 12px;
    }

    .progress {
      height: 12px;
      background: #e4e8ef;
      border-radius: 8px;
      overflow: hidden;
      margin-top: 12px;
    }

    #progressBar {
      width: 0%;
      height: 100%;
      background: #245bc5;
      transition: width 0.2s linear;
    }

    .note {
      font-size: 13px;
      color: #596579;
      line-height: 1.5;
    }

    .completed {
      background: #d9f3e2;
      color: #176b38;
    }

    .running {
      background: #dce9ff;
      color: #19469b;
    }

    .waiting {
      background: #f3f5f8;
      color: #596579;
    }

  </style>

</head>

<body>

  <div class="card">

    <h1>Robô Equilibrista</h1>

    <h2>Configuração do controlador PID</h2>

    <label>Kp</label>
    <input id="kp" type="number" step="0.01" value="%KP%">

    <label>Ki</label>
    <input id="ki" type="number" step="0.01" value="%KI%">

    <label>Kd</label>
    <input id="kd" type="number" step="0.01" value="%KD%">

    <button onclick="enviar()">Atualizar PID</button>

    <div id="statusPID" class="status waiting">
      Aguardando conexão...
    </div>

  </div>


  <div class="card">

    <h2>Monitoramento do equilíbrio</h2>

    <div class="grid">

      <div class="metric">
        <p>Setpoint</p>
        <span class="value" id="setpoint">--</span> °
      </div>

      <div class="metric">
        <p>Ângulo atual</p>
        <span class="value" id="angulo">--</span> °
      </div>

      <div class="metric">
        <p>Saída PID</p>
        <span class="value" id="pid">--</span>
      </div>

      <div class="metric">
        <p>Comando dos motores</p>
        <span class="value" id="motor">--</span>
      </div>

    </div>

  </div>


  <div class="card">

    <h2>Monitoramento da trajetória retilínea</h2>

    <p class="note">
      Trajetória parametrizada por equações de reta.
      A conclusão é determinada pelo tempo efetivo
      de deslocamento e pela velocidade experimental.
    </p>

    <div id="statusTrajetoria" class="status waiting">
      Aguardando estabilização do robô...
    </div>

    <div class="progress">
      <div id="progressBar"></div>
    </div>

    <br>

    <div class="grid">

      <div class="metric">
        <p>Parâmetro t</p>
        <span class="value" id="parametro">0.0000</span>
      </div>

      <div class="metric">
        <p>Coordenada X de referência</p>
        <span class="value" id="coordX">0.000</span> m
      </div>

      <div class="metric">
        <p>Coordenada Y de referência</p>
        <span class="value" id="coordY">0.000</span> m
      </div>

      <div class="metric">
        <p>Tempo efetivo</p>
        <span class="value" id="tempo">0.00</span> s
      </div>

      <div class="metric">
        <p>Distância estimada</p>
        <span class="value" id="distancia">0.000</span> m
      </div>

      <div class="metric">
        <p>Velocidade estimada</p>
        <span class="value" id="velocidade">0.000</span> m/s
      </div>

      <div class="metric">
        <p>Tempo previsto</p>
        <span class="value" id="tempoPrevisto">0.00</span> s
      </div>

    </div>

    <h3>Referência da trajetória</h3>

    <p>
      Ponto inicial:
      <strong>(0.00, 0.00) m</strong>
    </p>

    <p>
      Ponto final:
      <strong>(1.00, 0.00) m</strong>
    </p>

    <p class="note">
      A distância apresentada é uma estimativa calculada
      a partir da velocidade experimental e do tempo
      efetivo de deslocamento. Não representa uma
      medição direta da posição física do robô.
    </p>

  </div>


  <div class="card">

    <h2>Parâmetros PID aplicados</h2>

    <div class="grid">

      <div class="metric">
        <p>Kp</p>
        <span id="kpAtual" class="value">--</span>
      </div>

      <div class="metric">
        <p>Ki</p>
        <span id="kiAtual" class="value">--</span>
      </div>

      <div class="metric">
        <p>Kd</p>
        <span id="kdAtual" class="value">--</span>
      </div>

    </div>

  </div>


<script>

// ================================================================
// ATUALIZACAO DOS GANHOS PID
// ================================================================

async function enviar() {

  const kp = document.getElementById('kp').value;
  const ki = document.getElementById('ki').value;
  const kd = document.getElementById('kd').value;

  const status = document.getElementById('statusPID');

  try {

    const params = new URLSearchParams({kp, ki, kd});

    const response = await fetch('/update?' + params.toString());

    const resultado = await response.text();

    if (!response.ok) {
      throw new Error(resultado);
    }

    status.textContent = resultado;

    await atualizarDados();

  } catch (error) {

    status.textContent =
      'Falha ao atualizar PID: ' + error.message;

  }
}


// ================================================================
// ATUALIZACAO DOS DADOS
// ================================================================

async function atualizarDados() {

  try {

    const response = await fetch('/dados', {
      cache: 'no-store'
    });

    if (!response.ok) {
      throw new Error('Falha na comunicação');
    }

    const data = await response.json();

    // ------------------------------------------------------------
    // DADOS DO EQUILIBRIO
    // ------------------------------------------------------------

    document.getElementById('setpoint').textContent =
      Number(data.set_point).toFixed(2);

    document.getElementById('angulo').textContent =
      Number(data.posicao_atual).toFixed(2);

    document.getElementById('pid').textContent =
      Number(data.saida_pid).toFixed(2);

    document.getElementById('motor').textContent =
      Number(data.motor).toFixed(2);

    document.getElementById('kpAtual').textContent =
      Number(data.KP).toFixed(3);

    document.getElementById('kiAtual').textContent =
      Number(data.KI).toFixed(3);

    document.getElementById('kdAtual').textContent =
      Number(data.KD).toFixed(3);

    document.getElementById('statusPID').textContent =
      'Comunicação com o ESP32 estabelecida.';

    // ------------------------------------------------------------
    // DADOS DA TRAJETORIA
    // ------------------------------------------------------------

    const t = Number(data.traj_t);

    const x = Number(data.traj_x);

    const y = Number(data.traj_y);

    const tempo = Number(data.traj_tempo);

    const distancia = Number(data.traj_distancia);

    const velocidade = Number(data.traj_velocidade);

    const tempoPrevisto = Number(data.traj_tempo_previsto);

    document.getElementById('parametro').textContent =
      t.toFixed(4);

    document.getElementById('coordX').textContent =
      x.toFixed(3);

    document.getElementById('coordY').textContent =
      y.toFixed(3);

    document.getElementById('tempo').textContent =
      tempo.toFixed(2);

    document.getElementById('distancia').textContent =
      distancia.toFixed(3);

    document.getElementById('velocidade').textContent =
      velocidade.toFixed(3);

    document.getElementById('tempoPrevisto').textContent =
      tempoPrevisto.toFixed(2);

    // Barra de progresso.

    document.getElementById('progressBar').style.width =
      Math.min(100, Math.max(0, t * 100)) + '%';

    // ------------------------------------------------------------
    // ESTADO DA TRAJETORIA
    // ------------------------------------------------------------

    const status = document.getElementById('statusTrajetoria');

    if (data.traj_concluida) {

      status.textContent =
        'TRAJETÓRIA CONCLUÍDA! AUTOEQUILÍBRIO ATIVO.';

      status.className = 'status completed';

    } else if (data.traj_ativa) {

      status.textContent =
        'TRAJETÓRIA EM EXECUÇÃO.';

      status.className = 'status running';

    } else if (data.traj_iniciada) {

      status.textContent =
        'TRAJETÓRIA PAUSADA. Aguardando estabilização para retomar.';

      status.className = 'status waiting';

    } else {

      status.textContent =
        'Aguardando estabilização do robô...';

      status.className = 'status waiting';

    }

  } catch (error) {

    document.getElementById('statusPID').textContent =
      'Sem comunicação com o ESP32.';

  }

}


// ================================================================
// INICIALIZACAO
// ================================================================

atualizarDados();

setInterval(atualizarDados, 100);

</script>

</body>
</html>
)rawliteral";

  html.replace("%KP%", String(PID_PITCH_KP, 3));
  html.replace("%KI%", String(PID_PITCH_KI, 3));
  html.replace("%KD%", String(PID_PITCH_KD, 3));

  server.send(200, "text/html; charset=utf-8", html);
}


// ================================================================
// ATUALIZACAO DOS GANHOS PID
// ================================================================

void handleUpdate() {

  if (!server.hasArg("kp") ||
      !server.hasArg("ki") ||
      !server.hasArg("kd")) {

    server.send(
      400,
      "text/plain",
      "Informe Kp, Ki e Kd."
    );

    return;
  }

  double kp = server.arg("kp").toDouble();
  double ki = server.arg("ki").toDouble();
  double kd = server.arg("kd").toDouble();

  if (!isfinite(kp) || !isfinite(ki) || !isfinite(kd) ||
      kp < 0 || ki < 0 || kd < 0 ||
      kp > 10000 || ki > 10000 || kd > 10000) {

    server.send(
      400,
      "text/plain",
      "Ganhos invalidos."
    );

    return;
  }

  PID_PITCH_KP = kp;
  PID_PITCH_KI = ki;
  PID_PITCH_KD = kd;

  pitchPID.SetTunings(
    PID_PITCH_KP,
    PID_PITCH_KI,
    PID_PITCH_KD
  );

  Serial.println("Ganhos PID atualizados.");

  Serial.print("Kp: ");
  Serial.println(PID_PITCH_KP, 4);

  Serial.print("Ki: ");
  Serial.println(PID_PITCH_KI, 4);

  Serial.print("Kd: ");
  Serial.println(PID_PITCH_KD, 4);

  server.send(
    200,
    "text/plain",
    "PID atualizado com sucesso."
  );
}


// ================================================================
// ENVIO DOS DADOS PARA A PAGINA WEB
// ================================================================

void handleDados() {

  double comandoMotor = constrain(
    lastCommonMotorCommand,
    -255.0,
    255.0
  );

  double tempoEfetivo =
    trajectoryElapsedMs / 1000.0;

  double distanciaEstimada =
    TRAJ_SPEED_MPS * tempoEfetivo;

  String json = "{";

  // --------------------------------------------------------------
  // DADOS DO EQUILIBRIO
  // --------------------------------------------------------------

  json += "\"set_point\":" +
          String(setpointPitchAngle, 3) + ",";

  json += "\"posicao_atual\":" +
          String(pitchGyroAngle, 3) + ",";

  json += "\"saida_pid\":" +
          String(pitchPIDOutput, 3) + ",";

  json += "\"motor\":" +
          String(comandoMotor, 3) + ",";

  // --------------------------------------------------------------
  // GANHOS PID
  // --------------------------------------------------------------

  json += "\"KP\":" +
          String(PID_PITCH_KP, 4) + ",";

  json += "\"KI\":" +
          String(PID_PITCH_KI, 4) + ",";

  json += "\"KD\":" +
          String(PID_PITCH_KD, 4) + ",";

  // --------------------------------------------------------------
  // DADOS DA TRAJETORIA
  // --------------------------------------------------------------

  json += "\"traj_t\":" +
          String(trajectoryT, 4) + ",";

  json += "\"traj_x\":" +
          String(trajectoryX, 4) + ",";

  json += "\"traj_y\":" +
          String(trajectoryY, 4) + ",";

  json += "\"traj_tempo\":" +
          String(tempoEfetivo, 3) + ",";

  json += "\"traj_distancia\":" +
          String(distanciaEstimada, 3) + ",";

  json += "\"traj_velocidade\":" +
          String(TRAJ_SPEED_MPS, 4) + ",";

  json += "\"traj_tempo_previsto\":" +
          String(TRAJ_DURATION_MS / 1000.0, 3) + ",";

  // Estado da trajetoria.

  json += "\"traj_ativa\":";
  json += (trajectoryActive ? "true" : "false");
  json += ",";

  json += "\"traj_iniciada\":";
  json += (trajectoryHasStarted ? "true" : "false");
  json += ",";

  json += "\"traj_concluida\":";
  json += (trajectoryCompleted ? "true" : "false");

  json += "}";

  server.send(
    200,
    "application/json",
    json
  );
}

#endif
