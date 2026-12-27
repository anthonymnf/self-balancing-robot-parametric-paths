
#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <math.h>

// =====================================================
// WIFI - REDE CRIADA PELO ESP32
// =====================================================

const char* AP_SSID = "MPU6050-Laboratorio";
const char* AP_PASSWORD = "mpu6050teste";

WebServer server(80);

// =====================================================
// MPU6050
// =====================================================

Adafruit_MPU6050 mpu;

const int SDA_PIN = 21;
const int SCL_PIN = 22;

// =====================================================
// PARAMETROS DOS FILTROS
// =====================================================

// Media movel: ultimas 10 amostras
const int MA_SIZE = 10;
float maBuffer[MA_SIZE] = {0};
int maIndex = 0;
int maCount = 0;
float maSum = 0.0;

// Mediana: ultimas 9 amostras
const int MED_SIZE = 9;
float medBuffer[MED_SIZE] = {0};
int medIndex = 0;
int medCount = 0;

// EMA
const float EMA_ALPHA = 0.20;
float emaAngle = 0.0;
bool emaInitialized = false;

// Valores calculados
float rawAngle = 0.0;
float movingAverage = 0.0;
float medianAngle = 0.0;

// =====================================================
// AQUISICAO
// =====================================================

// Amostragem pretendida: 100 Hz
const unsigned long SAMPLE_INTERVAL_US = 10000;
unsigned long lastSampleUs = 0;

// Quantidade de amostras para a análise estatística
const int TOTAL_AMOSTRAS = 200;

float amostrasRaw[TOTAL_AMOSTRAS];
float amostrasMedia[TOTAL_AMOSTRAS];
float amostrasMediana[TOTAL_AMOSTRAS];
float amostrasEMA[TOTAL_AMOSTRAS];

int contadorAmostras = 0;
bool coletaConcluida = false;

// Estatísticas
float mediaRaw = 0, desvioRaw = 0;
float mediaMovel = 0, desvioMovel = 0;
float mediaMediana = 0, desvioMediana = 0;
float mediaEMA = 0, desvioEMA = 0;

// =====================================================
// PAGINA WEB
// =====================================================

const char webpage[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="pt-BR">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>MPU6050 - Laboratorio</title>
<style>
body {
  font-family: Arial, sans-serif;
  background: #f3f5f8;
  color: #172033;
  margin: 0;
  padding: 16px;
}
main {
  max-width: 1000px;
  margin: auto;
}
.card {
  background: white;
  padding: 16px;
  margin-bottom: 14px;
  border-radius: 12px;
  box-shadow: 0 2px 8px #0001;
}
h1 { font-size: 23px; margin-top: 0; }
h2 { font-size: 17px; }
.values {
  display: grid;
  grid-template-columns: repeat(2, minmax(0, 1fr));
  gap: 10px;
}
.value {
  padding: 12px;
  border-radius: 9px;
  background: #f5f7fa;
}
.number {
  font-size: 24px;
  font-weight: bold;
  margin-top: 6px;
}
.blue { color: #2878d0; }
.green { color: #169957; }
.purple { color: #9254d5; }
.orange { color: #d98713; }
canvas {
  display: block;
  width: 100%;
  height: 350px;
}
.small { color: #667085; font-size: 13px; }
button {
  border: 0;
  border-radius: 7px;
  background: #245bc5;
  color: white;
  padding: 10px 14px;
  cursor: pointer;
  margin-right: 6px;
}
@media (max-width: 480px) {
  canvas { height: 280px; }
  .number { font-size: 20px; }
}

.stats {
  margin-top: 24px;
  padding: 18px;
  background: #f4f6f8;
  border-radius: 12px;
}

.stats-grid {
  display: grid;
  grid-template-columns: repeat(auto-fit, minmax(200px, 1fr));
  gap: 12px;
}

.stat-card {
  background: white;
  border-radius: 8px;
  padding: 14px;
  border: 1px solid #ddd;
}

.stat-card h3 {
  margin-top: 0;
  font-size: 16px;
}

.stat-card p {
  margin: 8px 0;
}

.note {
  font-size: 13px;
  color: #555;
}

.raw-chart-card {
  margin-top: 14px;
}

#rawChart {
  width: 100%;
  height: 380px;
  background: white;
  border-radius: 8px;
}

@media (max-width: 480px) {
  #rawChart { height: 300px; }
}

.comparison-200-card {
  margin-top: 14px;
}

#comparison200Chart {
  width: 100%;
  height: 380px;
  background: white;
  border-radius: 8px;
}

.legend-200 {
  display: flex;
  flex-wrap: wrap;
  gap: 16px;
  margin-top: 10px;
  font-size: 13px;
  color: #344054;
}

.legend-200 span {
  display: inline-flex;
  align-items: center;
  gap: 6px;
}

.legend-line {
  display: inline-block;
  width: 24px;
  height: 3px;
  border-radius: 3px;
}

.raw-line { background: #2878d0; }
.avg-line { background: #169957; }
.med-line { background: #9254d5; }

@media (max-width: 480px) {
  #comparison200Chart { height: 300px; }
}

.comparison-chart-card canvas { height: 380px; }
@media (max-width: 480px) { .comparison-chart-card canvas { height: 300px; } }
</style>
</head>
<body>
<main>
  <div class="card">
    <h1>MPU6050 - Laboratorio de filtragem</h1>
    <div id="status">Conectando ao sensor...</div>
    <p class="small">
      Deixe o sensor parado sobre uma superficie firme.
      As curvas mostram o angulo estimado pelo acelerometro.
    </p>
  </div>

  <div class="card">
    <h2>Leituras atuais</h2>
    <div class="values">
      <div class="value">
        <div class="blue">Angulo bruto</div>
        <div class="number" id="raw">--</div>
      </div>
      <div class="value">
        <div class="green">Media movel</div>
        <div class="number" id="avg">--</div>
      </div>
      <div class="value">
        <div class="purple">Mediana</div>
        <div class="number" id="med">--</div>
      </div>
      <div class="value">
        <div class="orange">EMA</div>
        <div class="number" id="ema">--</div>
      </div>
    </div>
  </div>

  <div class="card">
    <h2>Comparacao dos filtros</h2>
    <canvas id="chart"></canvas>
    <p class="small">
      Eixo vertical: angulo em graus. Eixo horizontal: tempo
      aproximado em segundos. Janela de historico: 60 segundos.
    </p>
    <button onclick="clearHistory()">Limpar grafico</button>
  </div>

  <div class="card">
    <h2>Configuracao atual</h2>
    <p>Media movel: 10 amostras</p>
    <p>Mediana: 9 amostras</p>
    <p>EMA: alfa = 0,20</p>
    <p class="small">
      A pagina atualiza aproximadamente a cada 100 ms.
      A aquisicao no ESP32 ocorre nominalmente a cada 10 ms.
    </p>
  </div>

  <section class="stats">
  <h2>Resultados da análise estatística</h2>

  <p id="statusColeta">
    Coletando amostras: 0 de 200
  </p>

  <div class="stats-grid">
    <div class="stat-card">
      <h3>Leitura bruta</h3>
      <p>Média: <span id="mediaRaw">--</span>°</p>
      <p>Desvio-padrão: <span id="desvioRaw">--</span>°</p>
    </div>

    <div class="stat-card">
      <h3>Média móvel</h3>
      <p>Média: <span id="mediaMovel">--</span>°</p>
      <p>Desvio-padrão: <span id="desvioMovel">--</span>°</p>
    </div>

    <div class="stat-card">
      <h3>Mediana</h3>
      <p>Média: <span id="mediaMediana">--</span>°</p>
      <p>Desvio-padrão: <span id="desvioMediana">--</span>°</p>
    </div>

    <div class="stat-card">
      <h3>Filtro exponencial (EMA)</h3>
      <p>Média: <span id="mediaEMA">--</span>°</p>
      <p>Desvio-padrão: <span id="desvioEMA">--</span>°</p>
    </div>
  </div>

  <p class="note">
    Os resultados estatísticos são calculados após a coleta
    das primeiras 200 amostras. Mantenha o sensor imóvel
    durante a coleta para comparar os filtros em condições semelhantes.
  </p>
</section>

  <div class="card raw-chart-card">
    <h2>Leituras brutas - 200 primeiras amostras</h2>
    <canvas id="rawChart"></canvas>
    <p class="small">
      Gráfico das 200 primeiras leituras brutas do ângulo estimado pelo acelerômetro.
      Eixo horizontal: número da amostra. Eixo vertical: ângulo em graus.
      Este gráfico é mantido após o término da coleta para facilitar a análise experimental.
    </p>
    <div id="rawChartStatus" class="small">
      Aguardando a conclusão das 200 amostras...
    </div>
  </div>

  <div class="card comparison-200-card">
    <h2>Comparação das 200 primeiras amostras</h2>
    <canvas id="comparison200Chart"></canvas>
    <div class="legend-200">
      <span><i class="legend-line raw-line"></i>Leitura bruta</span>
      <span><i class="legend-line avg-line"></i>Média móvel (10 amostras)</span>
      <span><i class="legend-line med-line"></i>Mediana (9 amostras)</span>
    </div>
    <p class="small">
      Comparação entre a leitura bruta e os filtros de média móvel e mediana nas 200 primeiras amostras.
      Eixo horizontal: número da amostra. Eixo vertical: ângulo em graus.
    </p>
    <div id="comparison200Status" class="small">
      Aguardando a conclusão das 200 amostras...
    </div>
  </div>

  <div class="card comparison-chart-card">
    <h2>Comparação das 200 primeiras amostras</h2>
    <canvas id="comparisonChart"></canvas>
    <p class="small">
      Comparação entre a leitura bruta, a média móvel de 10 amostras, a mediana de 9 amostras e o filtro EMA.
      Eixo horizontal: número da amostra. Eixo vertical: ângulo em graus.
    </p>
    <div id="comparisonChartStatus" class="small">
      Aguardando a conclusão das 200 amostras...
    </div>
  </div>
</main>

<script>
const canvas = document.getElementById('chart');
const ctx = canvas.getContext('2d');

const history = [];
const MAX_POINTS = 600;
let startTime = Date.now();

function clearHistory() {
  history.length = 0;
  startTime = Date.now();
  drawChart();
}

function addPoint(d) {
  history.push({
    t: (Date.now() - startTime) / 1000,
    raw: d.raw,
    avg: d.avg,
    med: d.med,
    ema: d.ema
  });

  while (history.length > MAX_POINTS) history.shift();
}

function drawChart() {
  const rect = canvas.getBoundingClientRect();
  const w = rect.width;
  const h = rect.height;
  const dpr = window.devicePixelRatio || 1;

  if (!w || !h) return;

  canvas.width = Math.round(w * dpr);
  canvas.height = Math.round(h * dpr);
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, w, h);

  const left = 48, right = 12, top = 15, bottom = 32;
  const pw = w - left - right;
  const ph = h - top - bottom;

  if (history.length < 2) {
    ctx.fillStyle = '#667085';
    ctx.fillText('Aguardando medicoes...', left, top + 20);
    return;
  }

  let minY = Infinity, maxY = -Infinity;
  for (const p of history) {
    minY = Math.min(minY, p.raw, p.avg, p.med, p.ema);
    maxY = Math.max(maxY, p.raw, p.avg, p.med, p.ema);
  }

  if (maxY - minY < 0.5) {
    const mid = (maxY + minY) / 2;
    minY = mid - 0.25;
    maxY = mid + 0.25;
  } else {
    const margin = (maxY - minY) * 0.12;
    minY -= margin;
    maxY += margin;
  }

  const maxT = history[history.length - 1].t;
  const minT = Math.max(0, maxT - 60);
  const timeSpan = Math.max(1, maxT - minT);

  function xPos(t) {
    return left + ((t - minT) / timeSpan) * pw;
  }
  function yPos(v) {
    return top + ((maxY - v) / (maxY - minY)) * ph;
  }

  ctx.font = '11px Arial';
  ctx.lineWidth = 1;
  ctx.strokeStyle = '#e4e7ec';
  ctx.fillStyle = '#667085';

  for (let i = 0; i <= 4; i++) {
    const y = top + ph * i / 4;
    const val = maxY - (maxY - minY) * i / 4;
    ctx.beginPath();
    ctx.moveTo(left, y);
    ctx.lineTo(w - right, y);
    ctx.stroke();
    ctx.fillText(val.toFixed(2) + '°', 2, y + 4);
  }

  for (let i = 0; i <= 4; i++) {
    const x = left + pw * i / 4;
    ctx.beginPath();
    ctx.moveTo(x, top);
    ctx.lineTo(x, top + ph);
    ctx.stroke();
    const t = minT + timeSpan * i / 4;
    ctx.fillText(t.toFixed(0) + 's', x - 9, h - 10);
  }

  const series = [
    {key:'raw', color:'#2878d0'},
    {key:'avg', color:'#169957'},
    {key:'med', color:'#9254d5'},
    {key:'ema', color:'#d98713'}
  ];

  for (const s of series) {
    ctx.beginPath();
    ctx.strokeStyle = s.color;
    ctx.lineWidth = 2;
    let started = false;

    for (const p of history) {
      if (p.t < minT) continue;
      const x = xPos(p.t);
      const y = yPos(p[s.key]);
      if (!started) {
        ctx.moveTo(x, y);
        started = true;
      } else {
        ctx.lineTo(x, y);
      }
    }
    ctx.stroke();
  }
}

async function update() {
  try {
    const response = await fetch('/data', {cache:'no-store'});
    if (!response.ok) throw new Error('HTTP ' + response.status);
    const d = await response.json();

    document.getElementById('status').textContent =
      'Sensor conectado | Dados recebidos';

    document.getElementById('raw').textContent = d.raw.toFixed(3) + '°';
    document.getElementById('avg').textContent = d.avg.toFixed(3) + '°';
    document.getElementById('med').textContent = d.med.toFixed(3) + '°';
    document.getElementById('ema').textContent = d.ema.toFixed(3) + '°';

    addPoint(d);
    drawChart();
  } catch (e) {
    document.getElementById('status').textContent =
      'Sem comunicacao com o ESP32. Tentando novamente...';
  }
}

window.addEventListener('resize', drawChart);
setInterval(update, 100);
drawChart();
</script>
<script>
async function atualizarEstatisticas() {
  try {
    const resposta = await fetch('/data');
    const dados = await resposta.json();

    const status = document.getElementById('statusColeta');

    if (!dados.done) {
      status.textContent =
        `Coletando amostras: ${dados.count} de 200`;
      return;
    }

    status.textContent =
      'Coleta concluída: 200 amostras analisadas.';

    document.getElementById('mediaRaw').textContent =
      dados.meanRaw.toFixed(3);

    document.getElementById('desvioRaw').textContent =
      dados.stdRaw.toFixed(3);

    document.getElementById('mediaMovel').textContent =
      dados.meanAvg.toFixed(3);

    document.getElementById('desvioMovel').textContent =
      dados.stdAvg.toFixed(3);

    document.getElementById('mediaMediana').textContent =
      dados.meanMed.toFixed(3);

    document.getElementById('desvioMediana').textContent =
      dados.stdMed.toFixed(3);

    document.getElementById('mediaEMA').textContent =
      dados.meanEMA.toFixed(3);

    document.getElementById('desvioEMA').textContent =
      dados.stdEMA.toFixed(3);

  } catch (erro) {
    console.error('Erro ao obter estatísticas:', erro);
  }
}

atualizarEstatisticas();
setInterval(atualizarEstatisticas, 500);
</script>

<script>
const comparison200Chart = document.getElementById('comparison200Chart');
const comparison200Ctx = comparison200Chart.getContext('2d');
let comparison200Loaded = false;

function drawComparison200Chart(samples) {
  const rect = comparison200Chart.getBoundingClientRect();
  const w = rect.width;
  const h = rect.height;
  const dpr = window.devicePixelRatio || 1;

  if (!w || !h || samples.length !== 200) return;

  comparison200Chart.width = Math.round(w * dpr);
  comparison200Chart.height = Math.round(h * dpr);
  comparison200Ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  comparison200Ctx.clearRect(0, 0, w, h);

  const left = 58, right = 18, top = 18, bottom = 38;
  const pw = w - left - right;
  const ph = h - top - bottom;

  const series = [
    { key: 'raw', color: '#2878d0' },
    { key: 'avg', color: '#169957' },
    { key: 'med', color: '#9254d5' }
  ];

  let minY = Infinity;
  let maxY = -Infinity;
  for (const p of samples) {
    minY = Math.min(minY, p.raw, p.avg, p.med);
    maxY = Math.max(maxY, p.raw, p.avg, p.med);
  }

  if (maxY - minY < 0.5) {
    const mid = (maxY + minY) / 2;
    minY = mid - 0.25;
    maxY = mid + 0.25;
  } else {
    const margin = (maxY - minY) * 0.10;
    minY -= margin;
    maxY += margin;
  }

  function xPos(i) {
    return left + (i / 199) * pw;
  }

  function yPos(v) {
    return top + ((maxY - v) / (maxY - minY)) * ph;
  }

  comparison200Ctx.font = '11px Arial';
  comparison200Ctx.lineWidth = 1;
  comparison200Ctx.strokeStyle = '#e4e7ec';
  comparison200Ctx.fillStyle = '#667085';

  for (let i = 0; i <= 5; i++) {
    const y = top + ph * i / 5;
    const val = maxY - (maxY - minY) * i / 5;
    comparison200Ctx.beginPath();
    comparison200Ctx.moveTo(left, y);
    comparison200Ctx.lineTo(w - right, y);
    comparison200Ctx.stroke();
    comparison200Ctx.fillText(val.toFixed(2) + '°', 2, y + 4);
  }

  for (let i = 0; i <= 4; i++) {
    const x = left + pw * i / 4;
    comparison200Ctx.beginPath();
    comparison200Ctx.moveTo(x, top);
    comparison200Ctx.lineTo(x, top + ph);
    comparison200Ctx.stroke();
    const sample = Math.round(1 + 199 * i / 4);
    comparison200Ctx.fillText(String(sample), x - 8, h - 12);
  }

  comparison200Ctx.save();
  comparison200Ctx.translate(14, top + ph / 2);
  comparison200Ctx.rotate(-Math.PI / 2);
  comparison200Ctx.textAlign = 'center';
  comparison200Ctx.fillStyle = '#475467';
  comparison200Ctx.fillText('Ângulo (graus)', 0, 0);
  comparison200Ctx.restore();

  comparison200Ctx.fillStyle = '#475467';
  comparison200Ctx.textAlign = 'center';
  comparison200Ctx.fillText('Número da amostra', left + pw / 2, h - 2);
  comparison200Ctx.textAlign = 'start';

  for (const s of series) {
    comparison200Ctx.beginPath();
    comparison200Ctx.strokeStyle = s.color;
    comparison200Ctx.lineWidth = 2;

    samples.forEach((p, i) => {
      const x = xPos(i);
      const y = yPos(p[s.key]);
      if (i === 0) comparison200Ctx.moveTo(x, y);
      else comparison200Ctx.lineTo(x, y);
    });

    comparison200Ctx.stroke();
  }
}

async function carregarGraficoComparativo200() {
  try {
    const resposta = await fetch('/rawdata', {cache: 'no-store'});
    const dados = await resposta.json();

    if (!dados.done || !dados.series ||
        dados.series.raw.length !== 200 ||
        dados.series.avg.length !== 200 ||
        dados.series.med.length !== 200) {
      document.getElementById('comparison200Status').textContent =
        `Aguardando a conclusão das 200 amostras... (${dados.samples.length}/200)`;
      return;
    }

    const samples = dados.series.raw.map((raw, i) => ({
      raw: raw,
      avg: dados.series.avg[i],
      med: dados.series.med[i]
    }));

    drawComparison200Chart(samples);
    comparison200Loaded = true;

    document.getElementById('comparison200Status').textContent =
      'Gráfico atualizado com as 200 primeiras amostras.';
  } catch (erro) {
    console.error('Erro ao obter dados do gráfico comparativo:', erro);
  }
}

window.addEventListener('resize', () => {
  if (comparison200Loaded) carregarGraficoComparativo200();
});

const rawChart = document.getElementById('rawChart');
const rawCtx = rawChart.getContext('2d');

function drawRawChart(samples) {
  const rect = rawChart.getBoundingClientRect();
  const w = rect.width;
  const h = rect.height;
  const dpr = window.devicePixelRatio || 1;

  if (!w || !h || !samples || samples.length < 2) return;

  rawChart.width = Math.round(w * dpr);
  rawChart.height = Math.round(h * dpr);
  rawCtx.setTransform(dpr, 0, 0, dpr, 0, 0);
  rawCtx.clearRect(0, 0, w, h);

  const left = 55;
  const right = 18;
  const top = 20;
  const bottom = 42;

  const pw = w - left - right;
  const ph = h - top - bottom;

  let minY = Math.min(...samples);
  let maxY = Math.max(...samples);

  if (maxY - minY < 0.5) {
    const mid = (maxY + minY) / 2;
    minY = mid - 0.25;
    maxY = mid + 0.25;
  } else {
    const margin = (maxY - minY) * 0.12;
    minY -= margin;
    maxY += margin;
  }

  function xPos(i) {
    return left + (i / (samples.length - 1)) * pw;
  }

  function yPos(v) {
    return top + ((maxY - v) / (maxY - minY)) * ph;
  }

  rawCtx.font = '11px Arial';
  rawCtx.lineWidth = 1;
  rawCtx.strokeStyle = '#e4e7ec';
  rawCtx.fillStyle = '#667085';

  // Linhas horizontais e escala vertical
  for (let i = 0; i <= 5; i++) {
    const y = top + ph * i / 5;
    const val = maxY - (maxY - minY) * i / 5;

    rawCtx.beginPath();
    rawCtx.moveTo(left, y);
    rawCtx.lineTo(w - right, y);
    rawCtx.stroke();

    rawCtx.fillText(val.toFixed(2) + '°', 3, y + 4);
  }

  // Linhas verticais e escala de amostras
  for (let i = 0; i <= 4; i++) {
    const x = left + pw * i / 4;
    const sampleNumber = Math.round(1 + (samples.length - 1) * i / 4);

    rawCtx.beginPath();
    rawCtx.moveTo(x, top);
    rawCtx.lineTo(x, top + ph);
    rawCtx.stroke();

    rawCtx.fillText(String(sampleNumber), x - 10, h - 12);
  }

  // Título dos eixos
  rawCtx.save();
  rawCtx.font = '12px Arial';
  rawCtx.fillStyle = '#344054';
  rawCtx.textAlign = 'center';
  rawCtx.fillText('Número da amostra', left + pw / 2, h - 1);

  rawCtx.translate(14, top + ph / 2);
  rawCtx.rotate(-Math.PI / 2);
  rawCtx.fillText('Ângulo (graus)', 0, 0);
  rawCtx.restore();

  // Linha das leituras brutas
  rawCtx.beginPath();
  rawCtx.strokeStyle = '#2878d0';
  rawCtx.lineWidth = 2;

  for (let i = 0; i < samples.length; i++) {
    const x = xPos(i);
    const y = yPos(samples[i]);

    if (i === 0) {
      rawCtx.moveTo(x, y);
    } else {
      rawCtx.lineTo(x, y);
    }
  }

  rawCtx.stroke();

  // Pontos das leituras
  rawCtx.fillStyle = '#2878d0';

  for (let i = 0; i < samples.length; i++) {
    const x = xPos(i);
    const y = yPos(samples[i]);

    rawCtx.beginPath();
    rawCtx.arc(x, y, 1.8, 0, 2 * Math.PI);
    rawCtx.fill();
  }
}

function drawComparisonChart200(raw, avg, med, ema) {
  const canvas = document.getElementById('comparisonChart');
  const ctx = canvas.getContext('2d');
  const rect = canvas.getBoundingClientRect();
  const w = rect.width, h = rect.height, dpr = window.devicePixelRatio || 1;
  canvas.width = Math.round(w*dpr); canvas.height = Math.round(h*dpr);
  ctx.setTransform(dpr,0,0,dpr,0,0); ctx.clearRect(0,0,w,h);
  const L=58,R=20,T=32,B=42,pw=w-L-R,ph=h-T-B;
  let minY=Infinity,maxY=-Infinity;
  [raw,avg,med,ema].forEach(a=>a.forEach(v=>{minY=Math.min(minY,v);maxY=Math.max(maxY,v)}));
  if(maxY-minY<0.5){const m=(maxY+minY)/2;minY=m-.25;maxY=m+.25;} else {const m=(maxY-minY)*.1;minY-=m;maxY+=m;}
  const x=i=>L+i/199*pw, y=v=>T+(maxY-v)/(maxY-minY)*ph;
  ctx.font='11px Arial'; ctx.fillStyle='#667085'; ctx.strokeStyle='#e4e7ec'; ctx.lineWidth=1;
  for(let i=0;i<=5;i++){let yy=T+ph*i/5,val=maxY-(maxY-minY)*i/5;ctx.beginPath();ctx.moveTo(L,yy);ctx.lineTo(w-R,yy);ctx.stroke();ctx.fillText(val.toFixed(2)+'°',4,yy+4);}
  for(let i=0;i<=4;i++){let xx=L+pw*i/4,n=Math.round(i*199/4)+1;ctx.beginPath();ctx.moveTo(xx,T);ctx.lineTo(xx,T+ph);ctx.stroke();ctx.fillText(String(n),xx-8,h-20);}
  const series=[['Bruto',raw,'#2878d0'],['Média móvel (10)',avg,'#169957'],['Mediana (9)',med,'#9254d5'],['EMA (α=0,20)',ema,'#d98713']];
  for(const [label,data,color] of series){ctx.beginPath();ctx.strokeStyle=color;ctx.lineWidth=2;data.forEach((v,i)=>i?ctx.lineTo(x(i),y(v)):ctx.moveTo(x(i),y(v)));ctx.stroke();}
  let lx=L; ctx.font='bold 12px Arial';
  for(const [label,,color] of series){const tw=ctx.measureText(label).width;ctx.strokeStyle=color;ctx.lineWidth=3;ctx.beginPath();ctx.moveTo(lx,15);ctx.lineTo(lx+22,15);ctx.stroke();ctx.fillStyle='#172033';ctx.fillText(label,lx+28,19);lx+=tw+58;}
  ctx.fillStyle='#344054';ctx.font='12px Arial';ctx.fillText('Número da amostra',L+pw/2-48,h-3);
  ctx.save();ctx.translate(15,T+ph/2+30);ctx.rotate(-Math.PI/2);ctx.fillText('Ângulo (°)',0,0);ctx.restore();
  document.getElementById('comparisonChartStatus').textContent='Gráfico concluído com as 200 primeiras amostras.';
}

async function carregarGraficoBruto() {
  try {
    const resposta = await fetch('/rawdata', {cache: 'no-store'});

    if (!resposta.ok) {
      throw new Error('HTTP ' + resposta.status);
    }

    const dados = await resposta.json();

    if (dados.done && dados.samples.length === 200) {
      drawRawChart(dados.samples);

      document.getElementById('rawChartStatus').textContent =
        'Coleta concluída. 200 amostras brutas exibidas.';
    } else {
      document.getElementById('rawChartStatus').textContent =
        'Aguardando a conclusão das 200 amostras...';
    }

  } catch (erro) {
    console.error('Erro ao carregar gráfico bruto:', erro);
  }
}

window.addEventListener('resize', async () => {
  try {
    const resposta = await fetch('/rawdata', {cache: 'no-store'});
    if (!resposta.ok) return;

    const dados = await resposta.json();

    if (dados.done && dados.samples.length === 200) {
      drawRawChart(dados.samples);
    }
  } catch (erro) {
    console.error('Erro ao redesenhar gráfico bruto:', erro);
  }
});

carregarGraficoBruto();
carregarGraficoComparativo200();
setInterval(carregarGraficoBruto, 1000);
setInterval(carregarGraficoComparativo200, 1000);
</script>

</body>
</html>
)rawliteral";

// =====================================================
// FILTRO DE MEDIANA
// =====================================================

float calculateMedian() {
  float temp[MED_SIZE];

  for (int i = 0; i < medCount; i++) {
    temp[i] = medBuffer[i];
  }

  // Ordenacao por insercao
  for (int i = 1; i < medCount; i++) {
    float key = temp[i];
    int j = i - 1;

    while (j >= 0 && temp[j] > key) {
      temp[j + 1] = temp[j];
      j--;
    }

    temp[j + 1] = key;
  }

  if (medCount == 0) return rawAngle;

  if (medCount % 2 == 1) {
    return temp[medCount / 2];
  }

  return (temp[medCount / 2 - 1] +
          temp[medCount / 2]) / 2.0;
}

// =====================================================
// AQUISICAO E FILTRAGEM
// =====================================================

void sampleSensor() {
  sensors_event_t accel;
  sensors_event_t gyro;
  sensors_event_t temp;

  mpu.getEvent(&accel, &gyro, &temp);

  // Angulo calculado com acelerometro.
  // Pressupoe eixo Z aproximadamente alinhado
  // com a vertical e inclinacao medida no eixo X.
  rawAngle = atan2(
    accel.acceleration.x,
    accel.acceleration.z
  ) * 180.0 / PI;

  // Media movel
  if (maCount == MA_SIZE) {
    maSum -= maBuffer[maIndex];
  } else {
    maCount++;
  }

  maBuffer[maIndex] = rawAngle;
  maSum += rawAngle;
  maIndex = (maIndex + 1) % MA_SIZE;

  movingAverage = maSum / maCount;

  // Mediana
  medBuffer[medIndex] = rawAngle;
  medIndex = (medIndex + 1) % MED_SIZE;

  if (medCount < MED_SIZE) medCount++;

  medianAngle = calculateMedian();

  // Filtro passa-baixas exponencial
  if (!emaInitialized) {
    emaAngle = rawAngle;
    emaInitialized = true;
  } else {
    emaAngle = EMA_ALPHA * rawAngle
             + (1.0 - EMA_ALPHA) * emaAngle;
  }

  // Coleta limitada às primeiras 200 amostras
if (!coletaConcluida && contadorAmostras < TOTAL_AMOSTRAS) {

  amostrasRaw[contadorAmostras] = rawAngle;
  amostrasMedia[contadorAmostras] = movingAverage;
  amostrasMediana[contadorAmostras] = medianAngle;
  amostrasEMA[contadorAmostras] = emaAngle;

  contadorAmostras++;

  if (contadorAmostras >= TOTAL_AMOSTRAS) {

    calcularEstatisticas(
      amostrasRaw, mediaRaw, desvioRaw
    );

    calcularEstatisticas(
      amostrasMedia, mediaMovel, desvioMovel
    );

    calcularEstatisticas(
      amostrasMediana, mediaMediana, desvioMediana
    );

    calcularEstatisticas(
      amostrasEMA, mediaEMA, desvioEMA
    );

    coletaConcluida = true;

    Serial.println("Coleta de 200 amostras concluida!");
    Serial.printf("Bruto: media = %.3f | desvio = %.3f\n",
                  mediaRaw, desvioRaw);
    Serial.printf("Media movel: media = %.3f | desvio = %.3f\n",
                  mediaMovel, desvioMovel);
    Serial.printf("Mediana: media = %.3f | desvio = %.3f\n",
                  mediaMediana, desvioMediana);
    Serial.printf("EMA: media = %.3f | desvio = %.3f\n",
                  mediaEMA, desvioEMA);
  }
}
}


// =====================================================
// ENDPOINT DAS 200 LEITURAS BRUTAS
// =====================================================

void handleRawData() {
  String json = "{";

  json += "\"done\":";
  json += (coletaConcluida ? "true" : "false");
  json += ",";

  // Leitura bruta das 200 primeiras amostras.
  json += "\"samples\":[";
  for (int i = 0; i < TOTAL_AMOSTRAS; i++) {
    if (i > 0) json += ",";
    json += String(amostrasRaw[i], 3);
  }
  json += "],";

  // Series utilizadas no grafico comparativo.
  json += "\"series\":{";

  json += "\"raw\":[";
  for (int i = 0; i < TOTAL_AMOSTRAS; i++) {
    if (i > 0) json += ",";
    json += String(amostrasRaw[i], 3);
  }
  json += "],";

  json += "\"avg\":[";
  for (int i = 0; i < TOTAL_AMOSTRAS; i++) {
    if (i > 0) json += ",";
    json += String(amostrasMedia[i], 3);
  }
  json += "],";

  json += "\"med\":[";
  for (int i = 0; i < TOTAL_AMOSTRAS; i++) {
    if (i > 0) json += ",";
    json += String(amostrasMediana[i], 3);
  }
  json += "]}";

  json += "}";

  server.send(200, "application/json", json);
}

// =====================================================
// ENDPOINT DE DADOS
// =====================================================

void handleData() {
  String json = "{";

  json += "\"raw\":" + String(rawAngle, 3) + ",";
  json += "\"avg\":" + String(movingAverage, 3) + ",";
  json += "\"med\":" + String(medianAngle, 3) + ",";
  json += "\"ema\":" + String(emaAngle, 3) + ",";

  json += "\"count\":" + String(contadorAmostras) + ",";
  json += "\"done\":" + String(coletaConcluida ? "true" : "false") + ",";

  json += "\"meanRaw\":" + String(mediaRaw, 3) + ",";
  json += "\"stdRaw\":" + String(desvioRaw, 3) + ",";

  json += "\"meanAvg\":" + String(mediaMovel, 3) + ",";
  json += "\"stdAvg\":" + String(desvioMovel, 3) + ",";

  json += "\"meanMed\":" + String(mediaMediana, 3) + ",";
  json += "\"stdMed\":" + String(desvioMediana, 3) + ",";

  json += "\"meanEMA\":" + String(mediaEMA, 3) + ",";
  json += "\"stdEMA\":" + String(desvioEMA, 3);

  json += "}";

  server.send(200, "application/json", json);
}

void calcularEstatisticas(
  float dados[],
  float &media,
  float &desvio
) {
  float soma = 0;

  for (int i = 0; i < TOTAL_AMOSTRAS; i++) {
    soma += dados[i];
  }

  media = soma / TOTAL_AMOSTRAS;

  float somaQuadrados = 0;

  for (int i = 0; i < TOTAL_AMOSTRAS; i++) {
    float diferenca = dados[i] - media;
    somaQuadrados += diferenca * diferenca;
  }

  desvio = sqrt(somaQuadrados / TOTAL_AMOSTRAS);
}

// =====================================================
// SETUP
// =====================================================

void setup() {
  Serial.begin(115200);

  Wire.begin(SDA_PIN, SCL_PIN);

  if (!mpu.begin()) {
    Serial.println("ERRO: MPU6050 nao encontrado!");

    while (true) {
      delay(1000);
    }
  }

  Serial.println("MPU6050 encontrado!");

  mpu.setAccelerometerRange(MPU6050_RANGE_2_G);
  mpu.setGyroRange(MPU6050_RANGE_250_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

  // Criar rede Wi-Fi independente
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASSWORD);

  Serial.println();
  Serial.println("Rede Wi-Fi criada!");
  Serial.print("Nome: ");
  Serial.println(AP_SSID);
  Serial.print("Senha: ");
  Serial.println(AP_PASSWORD);
  Serial.print("Acesse: http://");
  Serial.println(WiFi.softAPIP());

  server.on("/", HTTP_GET, []() {
    server.send_P(200, "text/html; charset=utf-8", webpage);
  });

 server.on("/data", handleData);
  server.on("/rawdata", handleRawData);

  server.begin();

  Serial.println("Servidor web iniciado.");
}

// =====================================================
// LOOP
// =====================================================

void loop() {
  server.handleClient();

  unsigned long now = micros();

  if ((unsigned long)(now - lastSampleUs) >= SAMPLE_INTERVAL_US) {
    lastSampleUs = now;
    sampleSensor();
  }
}