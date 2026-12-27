// ================================================================
// SERVIDOR WEB - PAGINA DE MONITORAMENTO DO PID
// ================================================================

void handleRoot() {
String html = R"rawliteral(
<!DOCTYPE html>
<html lang="pt-BR">
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">

  <title>Monitoramento - Robô Equilibrista</title>

  <style>
    * {
      box-sizing: border-box;
    }

    body {
      font-family: Arial, sans-serif;
      max-width: 1000px;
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

    h1, h2, h3 {
      margin-top: 0;
    }

    h2 {
      font-size: 21px;
    }

    h3 {
      font-size: 17px;
      margin-bottom: 10px;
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

    .value {
      font-weight: bold;
      font-size: 20px;
    }

    .grid {
      display: grid;
      grid-template-columns: repeat(auto-fit, minmax(220px, 1fr));
      gap: 12px;
    }

    .metric {
      padding: 12px;
      background: #f3f5f8;
      border-radius: 8px;
    }

    .metric p {
      margin: 5px 0;
    }

    .chart-container {
      width: 100%;
      overflow: hidden;
      margin-bottom: 22px;
    }

    .chart {
      display: block;
      width: 100%;
      height: auto;
      min-height: 140px;
      background: #fff;
      border: 1px solid #e0e4eb;
      border-radius: 8px;
    }

    .legend {
      font-size: 13px;
      margin: 8px 0;
      color: #424b5c;
    }

    .status {
      margin-top: 12px;
      font-size: 14px;
    }

    .note {
      font-size: 13px;
      color: #596579;
      line-height: 1.5;
    }

    .progress {
      height: 8px;
      background: #e4e8ef;
      border-radius: 5px;
      overflow: hidden;
      margin-top: 10px;
    }

    #progressBar {
      width: 0%;
      height: 100%;
      background: #245bc5;
      transition: width 0.1s linear;
    }

    @media (max-width: 500px) {
      .card {
        padding: 14px;
      }

      h2 {
        font-size: 19px;
      }
    }
  </style>
</head>

<body>

  <!-- ========================================================= -->
  <!-- CONFIGURACAO DO PID                                      -->
  <!-- ========================================================= -->

  <div class="card">
    <h1>Robô Equilibrista</h1>
    <h2>Configuração do controlador PID</h2>

    <label for="kp">Kp</label>
    <input id="kp" type="number" step="0.01" value="%KP%">

    <label for="ki">Ki</label>
    <input id="ki" type="number" step="0.01" value="%KI%">

    <label for="kd">Kd</label>
    <input id="kd" type="number" step="0.01" value="%KD%">

    <button onclick="enviar()">Atualizar PID</button>

    <div id="status" class="status">Aguardando conexão...</div>
  </div>


  <!-- ========================================================= -->
  <!-- VALORES EM TEMPO REAL                                    -->
  <!-- ========================================================= -->

  <div class="card">
    <h2>Monitoramento em tempo real</h2>

    <div class="grid">

      <div class="metric">
        <p>Setpoint</p>
        <span class="value" id="setpoint">--</span> graus
      </div>

      <div class="metric">
        <p>Ângulo atual</p>
        <span class="value" id="posicao">--</span> graus
      </div>

      <div class="metric">
        <p>Erro angular</p>
        <span class="value" id="erro">--</span> graus
      </div>

      <div class="metric">
        <p>Saída PID</p>
        <span class="value" id="saida">--</span>
      </div>

      <div class="metric">
        <p>Comando dos motores</p>
        <span class="value" id="motor">--</span>
      </div>

      <div class="metric">
        <p>Kp aplicado</p>
        <span id="kpAtual">--</span>
      </div>

      <div class="metric">
        <p>Ki aplicado</p>
        <span id="kiAtual">--</span>
      </div>

      <div class="metric">
        <p>Kd aplicado</p>
        <span id="kdAtual">--</span>
      </div>

    </div>

    <p class="note">
      Os valores são atualizados a cada 100 ms aproximadamente.
      A frequência efetiva depende do tempo de resposta do ESP32 e da rede.
    </p>
  </div>


  <!-- ========================================================= -->
  <!-- GRAFICOS EM TEMPO REAL                                   -->
  <!-- ========================================================= -->

  <div class="card">
    <h2>Gráficos em tempo real</h2>

    <p class="note">
      Os gráficos mostram os últimos 20 segundos de dados recebidos
      pela página. O histórico é contínuo enquanto ela permanecer aberta.
    </p>

    <div class="chart-container">
      <h3>Ângulo e setpoint</h3>
      <div class="legend">
        Linha azul: ângulo medido |
        Linha vermelha: setpoint
      </div>
      <svg id="rtAngulo" class="chart"
           viewBox="0 0 600 220"
           role="img"
           aria-label="Gráfico de ângulo e setpoint em tempo real">
      </svg>
    </div>

    <div class="chart-container">
      <h3>Saída do controlador PID</h3>
      <div class="legend">Linha azul: saída PID</div>
      <svg id="rtPID" class="chart"
           viewBox="0 0 600 220"
           role="img"
           aria-label="Gráfico da saída PID em tempo real">
      </svg>
    </div>

    <div class="chart-container">
      <h3>Comando dos motores</h3>
      <div class="legend">
        Linha azul: comando combinado dos motores
      </div>
      <svg id="rtMotor" class="chart"
           viewBox="0 0 600 220"
           role="img"
           aria-label="Gráfico do comando dos motores em tempo real">
      </svg>
    </div>
  </div>


  <!-- ========================================================= -->
  <!-- REGISTRO DOS PRIMEIROS CINCO SEGUNDOS                    -->
  <!-- ========================================================= -->

  <div class="card">
    <h2>Registro dos primeiros cinco segundos</h2>

    <p class="note">
      O registro começa quando a página é aberta. Os gráficos preservam
      as amostras recebidas durante os primeiros cinco segundos de
      observação, mesmo depois que o monitoramento em tempo real continua.
    </p>

    <div id="registroStatus" class="status">
      Aguardando a primeira amostra...
    </div>

    <div class="progress">
      <div id="progressBar"></div>
    </div>

    <div class="chart-container">
      <h3>Ângulo e setpoint</h3>
      <div class="legend">
        Linha azul: ângulo medido |
        Linha vermelha: setpoint
      </div>
      <svg id="fixAngulo" class="chart"
           viewBox="0 0 600 220"
           role="img"
           aria-label="Gráfico de ângulo nos primeiros cinco segundos">
      </svg>
    </div>

    <div class="chart-container">
      <h3>Saída do controlador PID</h3>
      <div class="legend">Linha azul: saída PID</div>
      <svg id="fixPID" class="chart"
           viewBox="0 0 600 220"
           role="img"
           aria-label="Gráfico PID nos primeiros cinco segundos">
      </svg>
    </div>

    <div class="chart-container">
      <h3>Comando dos motores</h3>
      <div class="legend">
        Linha azul: comando combinado dos motores
      </div>
      <svg id="fixMotor" class="chart"
           viewBox="0 0 600 220"
           role="img"
           aria-label="Gráfico dos motores nos primeiros cinco segundos">
      </svg>
    </div>

    <button id="downloadCSV" onclick="baixarCSV()" disabled>
      Baixar dados dos primeiros cinco segundos (CSV)
    </button>

    <button onclick="reiniciarRegistro()">
      Reiniciar registro de cinco segundos
    </button>

    <p class="note">
      O CSV contém o tempo decorrido desde o início do registro,
      o setpoint, o ângulo medido, o erro angular, a saída PID
      e o comando combinado dos motores.
    </p>
  </div>


<script>

// ================================================================
// CONFIGURACOES DOS GRAFICOS E DA COLETA
// ================================================================

const INTERVALO_MS = 100;
const JANELA_TEMPO_REAL = 20;
const DURACAO_REGISTRO = 5;

const MAX_AMOSTRAS_RT =
  Math.ceil(JANELA_TEMPO_REAL * 1000 / INTERVALO_MS) + 5;

let historicoRT = [];
let historico5s = [];

let inicioRegistro = null;
let registroFinalizado = false;
let ultimaAmostra = null;
let consultaEmAndamento = false;


// ================================================================
// ATUALIZACAO DOS GANHOS PID
// ================================================================

async function enviar() {
  const kp = document.getElementById('kp').value;
  const ki = document.getElementById('ki').value;
  const kd = document.getElementById('kd').value;

  const status = document.getElementById('status');

  try {
    const params = new URLSearchParams({kp, ki, kd});

    const response = await fetch('/update?' + params.toString(), {
      cache: 'no-store'
    });

    const resultado = await response.text();

    if (!response.ok) {
      throw new Error(resultado);
    }

    status.textContent = resultado;

    // Atualiza imediatamente os valores exibidos.
    await atualizarDados();

  } catch (error) {
    status.textContent = 'Falha ao atualizar o PID: ' + error.message;
  }
}


// ================================================================
// FUNCOES AUXILIARES DOS GRAFICOS SVG
// ================================================================

function formatarNumero(valor) {
  if (!Number.isFinite(valor)) {
    return '--';
  }

  return valor.toFixed(2);
}


function escaparSVG(texto) {
  return String(texto)
    .replace(/&/g, '&amp;')
    .replace(/</g, '&lt;')
    .replace(/>/g, '&gt;')
    .replace(/"/g, '&quot;');
}


function desenharGrafico(id, series, inicio, fim, tituloEixo) {
  const svg = document.getElementById(id);

  const W = 600;
  const H = 220;

  const margemEsquerda = 58;
  const margemDireita = 18;
  const margemSuperior = 16;
  const margemInferior = 36;

  const largura = W - margemEsquerda - margemDireita;
  const altura = H - margemSuperior - margemInferior;

  let todosValores = [];

  series.forEach(s => {
    s.data.forEach(p => {
      if (Number.isFinite(p.y)) {
        todosValores.push(p.y);
      }
    });
  });

  if (todosValores.length === 0) {
    svg.innerHTML =
      '<text x="300" y="110" text-anchor="middle" ' +
      'font-size="14" fill="#596579">' +
      'Aguardando dados...</text>';
    return;
  }

  let minimo = Math.min(...todosValores);
  let maximo = Math.max(...todosValores);

  if (series.length === 1 &&
      minimo < 0 && maximo > 0) {
    minimo = Math.min(minimo, 0);
    maximo = Math.max(maximo, 0);
  }

  if (maximo === minimo) {
    maximo += 1;
    minimo -= 1;
  }

  const folga = (maximo - minimo) * 0.12;

  minimo -= folga;
  maximo += folga;

  function xEscala(t) {
    return margemEsquerda +
      ((t - inicio) / (fim - inicio)) * largura;
  }

  function yEscala(v) {
    return margemSuperior +
      ((maximo - v) / (maximo - minimo)) * altura;
  }

  let conteudo = '';

  // Grade horizontal e valores do eixo vertical.
  for (let i = 0; i <= 4; i++) {
    const y = margemSuperior + altura * i / 4;
    const valor = maximo - (maximo - minimo) * i / 4;

    conteudo +=
      '<line x1="' + margemEsquerda +
      '" y1="' + y +
      '" x2="' + (W - margemDireita) +
      '" y2="' + y +
      '" stroke="#e3e7ed" stroke-width="1"/>';

    conteudo +=
      '<text x="' + (margemEsquerda - 8) +
      '" y="' + (y + 4) +
      '" text-anchor="end" font-size="11" fill="#596579">' +
      escaparSVG(valor.toFixed(2)) +
      '</text>';
  }

  // Eixo horizontal.
  conteudo +=
    '<line x1="' + margemEsquerda +
    '" y1="' + (H - margemInferior) +
    '" x2="' + (W - margemDireita) +
    '" y2="' + (H - margemInferior) +
    '" stroke="#8993a3" stroke-width="1"/>';

  // Marcas de tempo.
  for (let i = 0; i <= 4; i++) {
    const t = inicio + (fim - inicio) * i / 4;
    const x = xEscala(t);

    conteudo +=
      '<text x="' + x +
      '" y="' + (H - 12) +
      '" text-anchor="middle" font-size="11" fill="#596579">' +
      t.toFixed(1) + ' s</text>';
  }

  // Rótulos dos eixos.
  conteudo +=
    '<text x="15" y="' + (H / 2) +
    '" transform="rotate(-90 15 ' + (H / 2) + ')" ' +
    'text-anchor="middle" font-size="12" fill="#424b5c">' +
    escaparSVG(tituloEixo) +
    '</text>';

  conteudo +=
    '<text x="' + (W / 2) +
    '" y="' + (H - 1) +
    '" text-anchor="middle" font-size="11" fill="#424b5c">' +
    'Tempo (s)</text>';

  // Curvas dos dados.
  series.forEach(s => {
    const pontos = s.data.filter(p =>
      Number.isFinite(p.x) &&
      Number.isFinite(p.y) &&
      p.x >= inicio &&
      p.x <= fim
    );

    if (pontos.length === 0) {
      return;
    }

    const coordenadas = pontos.map(p =>
      xEscala(p.x).toFixed(2) + ',' +
      yEscala(p.y).toFixed(2)
    ).join(' ');

    conteudo +=
      '<polyline points="' + coordenadas +
      '" fill="none" stroke="' + s.cor +
      '" stroke-width="2" stroke-linejoin="round" ' +
      'stroke-linecap="round"/>';
  });

  svg.innerHTML = conteudo;
}


// ================================================================
// DESENHO DOS GRAFICOS EM TEMPO REAL
// ================================================================

function atualizarGraficosRT() {
  if (historicoRT.length === 0) {
    return;
  }

  const agora = historicoRT[historicoRT.length - 1].t;

  const inicio = Math.max(0, agora - JANELA_TEMPO_REAL);
  const fim = Math.max(JANELA_TEMPO_REAL, agora);

  const dadosAngulo = historicoRT.map(p => ({
    x: p.t,
    y: p.posicao
  }));

  const dadosSetpoint = historicoRT.map(p => ({
    x: p.t,
    y: p.setpoint
  }));

  const dadosPID = historicoRT.map(p => ({
    x: p.t,
    y: p.pid
  }));

  const dadosMotor = historicoRT.map(p => ({
    x: p.t,
    y: p.motor
  }));

  desenharGrafico('rtAngulo', [
    {data: dadosAngulo, cor: '#245bc5'},
    {data: dadosSetpoint, cor: '#dc3545'}
  ], inicio, fim, 'Ângulo (graus)');

  desenharGrafico('rtPID', [
    {data: dadosPID, cor: '#245bc5'}
  ], inicio, fim, 'Saída PID');

  desenharGrafico('rtMotor', [
    {data: dadosMotor, cor: '#245bc5'}
  ], inicio, fim, 'Comando');
}


// ================================================================
// DESENHO DOS GRAFICOS DOS PRIMEIROS CINCO SEGUNDOS
// ================================================================

function atualizarGraficos5s() {
  if (historico5s.length === 0) {
    return;
  }

  const dadosAngulo = historico5s.map(p => ({
    x: p.t,
    y: p.posicao
  }));

  const dadosSetpoint = historico5s.map(p => ({
    x: p.t,
    y: p.setpoint
  }));

  const dadosPID = historico5s.map(p => ({
    x: p.t,
    y: p.pid
  }));

  const dadosMotor = historico5s.map(p => ({
    x: p.t,
    y: p.motor
  }));

  desenharGrafico('fixAngulo', [
    {data: dadosAngulo, cor: '#245bc5'},
    {data: dadosSetpoint, cor: '#dc3545'}
  ], 0, DURACAO_REGISTRO, 'Ângulo (graus)');

  desenharGrafico('fixPID', [
    {data: dadosPID, cor: '#245bc5'}
  ], 0, DURACAO_REGISTRO, 'Saída PID');

  desenharGrafico('fixMotor', [
    {data: dadosMotor, cor: '#245bc5'}
  ], 0, DURACAO_REGISTRO, 'Comando');
}


// ================================================================
// REGISTRO DE DADOS
// ================================================================

function registrarAmostra(data) {
  const agora = performance.now() / 1000;

  if (inicioRegistro === null) {
    inicioRegistro = agora;
  }

  const tempoRT = agora - inicioRegistro;

  const amostra = {
    t: tempoRT,
    setpoint: Number(data.set_point),
    posicao: Number(data.posicao_atual),
    erro: Number(data.set_point) - Number(data.posicao_atual),
    pid: Number(data.saida_pid),
    motor: Number(data.motor)
  };

  if (
    !Number.isFinite(amostra.setpoint) ||
    !Number.isFinite(amostra.posicao) ||
    !Number.isFinite(amostra.pid) ||
    !Number.isFinite(amostra.motor)
  ) {
    return;
  }

  historicoRT.push(amostra);

  if (historicoRT.length > MAX_AMOSTRAS_RT) {
    historicoRT.shift();
  }

  // O registro fixo preserva apenas os primeiros cinco segundos.
  if (!registroFinalizado) {
    const tempoDecorrido = agora - inicioRegistro;

    if (tempoDecorrido <= DURACAO_REGISTRO) {
      historico5s.push({
        t: tempoDecorrido,
        setpoint: amostra.setpoint,
        posicao: amostra.posicao,
        erro: amostra.erro,
        pid: amostra.pid,
        motor: amostra.motor
      });
    } else {
      registroFinalizado = true;
    }

    const progresso = Math.min(
      100,
      (tempoDecorrido / DURACAO_REGISTRO) * 100
    );

    document.getElementById('progressBar').style.width =
      progresso + '%';

    if (registroFinalizado) {
      document.getElementById('registroStatus').textContent =
        'Registro concluído. Amostras recebidas: ' +
        historico5s.length;

      document.getElementById('downloadCSV').disabled =
        historico5s.length === 0;
    } else {
      document.getElementById('registroStatus').textContent =
        'Registrando dados: ' +
        tempoDecorrido.toFixed(2) + ' s de 5,00 s';
    }

    atualizarGraficos5s();
  }

  atualizarGraficosRT();
}


// ================================================================
// CONSULTA DOS DADOS DO ESP32
// ================================================================

async function atualizarDados() {
  if (consultaEmAndamento) {
    return;
  }

  consultaEmAndamento = true;

  try {
    const response = await fetch('/dados', {
      cache: 'no-store'
    });

    if (!response.ok) {
      throw new Error('Falha na leitura dos dados');
    }

    const data = await response.json();

    const setpoint = Number(data.set_point);
    const posicao = Number(data.posicao_atual);
    const pid = Number(data.saida_pid);
    const motor = Number(data.motor);

    document.getElementById('setpoint').textContent =
      formatarNumero(setpoint);

    document.getElementById('posicao').textContent =
      formatarNumero(posicao);

    document.getElementById('erro').textContent =
      formatarNumero(setpoint - posicao);

    document.getElementById('saida').textContent =
      formatarNumero(pid);

    document.getElementById('motor').textContent =
      formatarNumero(motor);

    document.getElementById('kpAtual').textContent =
      formatarNumero(Number(data.KP));

    document.getElementById('kiAtual').textContent =
      formatarNumero(Number(data.KI));

    document.getElementById('kdAtual').textContent =
      formatarNumero(Number(data.KD));

    document.getElementById('status').textContent =
      'Comunicação com o ESP32 estabelecida.';

    registrarAmostra(data);

  } catch (error) {
    document.getElementById('status').textContent =
      'Sem comunicação com o ESP32.';

  } finally {
    consultaEmAndamento = false;
  }
}


// ================================================================
// EXPORTACAO DOS DADOS EM CSV
// ================================================================

function baixarCSV() {
  if (historico5s.length === 0) {
    alert('Não existem amostras para exportar.');
    return;
  }

  const cabecalho =
    'tempo_s,setpoint_graus,angulo_graus,erro_graus,' +
    'saida_pid,comando_motor\n';

  const linhas = historico5s.map(p => [
    p.t.toFixed(4),
    p.setpoint.toFixed(4),
    p.posicao.toFixed(4),
    p.erro.toFixed(4),
    p.pid.toFixed(4),
    p.motor.toFixed(4)
  ].join(','));

  const csv = cabecalho + linhas.join('\n');

  const blob = new Blob(
    ['\uFEFF' + csv],
    {type: 'text/csv;charset=utf-8;'}
  );

  const url = URL.createObjectURL(blob);
  const link = document.createElement('a');

  link.href = url;
  link.download = 'dados_equilibrio_5s.csv';

  document.body.appendChild(link);
  link.click();
  document.body.removeChild(link);

  URL.revokeObjectURL(url);
}


// ================================================================
// REINICIO DO REGISTRO DE CINCO SEGUNDOS
// ================================================================

function reiniciarRegistro() {
  historico5s = [];
  inicioRegistro = null;
  registroFinalizado = false;

  document.getElementById('progressBar').style.width = '0%';

  document.getElementById('registroStatus').textContent =
    'Aguardando a próxima amostra...';

  document.getElementById('downloadCSV').disabled = true;

  document.getElementById('fixAngulo').innerHTML = '';
  document.getElementById('fixPID').innerHTML = '';
  document.getElementById('fixMotor').innerHTML = '';
}


// ================================================================
// INICIALIZACAO
// ================================================================

atualizarDados();
setInterval(atualizarDados, INTERVALO_MS);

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

  // Aplica os novos ganhos ao controlador ativo.
  pitchPID.SetTunings(
    PID_PITCH_KP,
    PID_PITCH_KI,
    PID_PITCH_KD
  );

  Serial.println("Ganhos PID atualizados pela pagina web.");

  Serial.print("Kp = ");
  Serial.println(PID_PITCH_KP, 4);

  Serial.print("Ki = ");
  Serial.println(PID_PITCH_KI, 4);

  Serial.print("Kd = ");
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

  double comandoMotor = pitchPIDOutput + yawPIDOutput;

  comandoMotor = constrain(
    comandoMotor,
    -255.0,
    255.0
  );

  String json = "{";

  json += "\"set_point\":" +
          String(setpointPitchAngle, 3) + ",";

  json += "\"posicao_atual\":" +
          String(pitchGyroAngle, 3) + ",";

  json += "\"saida_pid\":" +
          String(pitchPIDOutput, 3) + ",";

  json += "\"motor\":" +
          String(comandoMotor, 3) + ",";

  json += "\"KP\":" +
          String(PID_PITCH_KP, 4) + ",";

  json += "\"KI\":" +
          String(PID_PITCH_KI, 4) + ",";

  json += "\"KD\":" +
          String(PID_PITCH_KD, 4);

  json += "}";

  server.send(
    200,
    "application/json",
    json
  );
}