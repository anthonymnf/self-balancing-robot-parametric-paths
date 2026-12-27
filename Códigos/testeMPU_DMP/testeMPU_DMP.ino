
#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <math.h>
#include "MPU6050_6Axis_MotionApps20.h"

// =====================================================
// WIFI
// =====================================================

const char* AP_SSID = "MPU6050-Laboratorio";
const char* AP_PASSWORD = "mpu6050teste";

WebServer server(80);

// =====================================================
// MPU6050 + DMP
// =====================================================

MPU6050 mpu;

const int SDA_PIN = 21;
const int SCL_PIN = 22;

uint8_t devStatus = 0;
bool dmpReady = false;

uint8_t fifoBuffer[64];
uint16_t packetSize = 0;

// Offsets obtidos pela calibracao DMP
const int16_t OFFSET_AX = -2500;
const int16_t OFFSET_AY =  1793;
const int16_t OFFSET_AZ =   608;

const int16_t OFFSET_GX =  103;
const int16_t OFFSET_GY =  -23;
const int16_t OFFSET_GZ =    8;

// =====================================================
// PARAMETROS DE AQUISICAO
// =====================================================

const unsigned long SAMPLE_INTERVAL_US = 10000; // 10 ms
unsigned long lastSampleUs = 0;

float rawAngle = 0.0f;

// =====================================================
// MEDIA MOVEL - 10 AMOSTRAS
// =====================================================

const int MA10_SIZE = 10;

float ma10Buffer[MA10_SIZE] = {0};
int ma10Index = 0;
int ma10Count = 0;
float ma10Sum = 0.0f;
float movingAverage10 = 0.0f;

// =====================================================
// MEDIA MOVEL - 20 AMOSTRAS
// =====================================================

const int MA20_SIZE = 20;

float ma20Buffer[MA20_SIZE] = {0};
int ma20Index = 0;
int ma20Count = 0;
float ma20Sum = 0.0f;
float movingAverage20 = 0.0f;

// =====================================================
// MEDIA MOVEL - 30 AMOSTRAS
// =====================================================

const int MA30_SIZE = 30;

float ma30Buffer[MA30_SIZE] = {0};
int ma30Index = 0;
int ma30Count = 0;
float ma30Sum = 0.0f;
float movingAverage30 = 0.0f;

// =====================================================
// MEDIANA - 9 AMOSTRAS
// =====================================================

const int MED_SIZE = 9;

float medBuffer[MED_SIZE] = {0};
int medIndex = 0;
int medCount = 0;
float medianAngle = 0.0f;

// =====================================================
// EMA
// =====================================================

const float EMA_ALPHA = 0.20f;

float emaAngle = 0.0f;
bool emaInitialized = false;

// =====================================================
// COLETA DE 200 AMOSTRAS
// =====================================================

const int TOTAL_AMOSTRAS = 200;

float amostrasRaw[TOTAL_AMOSTRAS] = {0};
float amostrasMedia10[TOTAL_AMOSTRAS] = {0};
float amostrasMedia20[TOTAL_AMOSTRAS] = {0};
float amostrasMedia30[TOTAL_AMOSTRAS] = {0};
float amostrasMediana[TOTAL_AMOSTRAS] = {0};
float amostrasEMA[TOTAL_AMOSTRAS] = {0};

int contadorAmostras = 0;
bool coletaConcluida = false;

// =====================================================
// ESTATISTICAS
// =====================================================

float mediaRaw = 0, desvioRaw = 0;
float mediaMovel10 = 0, desvioMovel10 = 0;
float mediaMovel20 = 0, desvioMovel20 = 0;
float mediaMovel30 = 0, desvioMovel30 = 0;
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
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>MPU6050 - Laboratorio DMP</title>
<style>
body{font-family:Arial,sans-serif;background:#f3f5f8;color:#172033;margin:0;padding:16px}
main{max-width:1100px;margin:auto}
.card,.stats{background:white;padding:16px;margin-bottom:14px;border-radius:12px;box-shadow:0 2px 8px #0001}
h1{font-size:23px;margin-top:0}h2{font-size:18px}
.values{display:grid;grid-template-columns:repeat(auto-fit,minmax(180px,1fr));gap:10px}
.value{padding:12px;border-radius:9px;background:#f5f7fa}
.number{font-size:23px;font-weight:bold;margin-top:6px;overflow-wrap:anywhere}
.blue{color:#2878d0}.green{color:#169957}.cyan{color:#087f8c}
.red{color:#d94841}.purple{color:#9254d5}.orange{color:#d98713}
canvas{display:block;width:100%;height:340px}
.small,.note{color:#667085;font-size:13px}
button{border:0;border-radius:7px;background:#245bc5;color:white;padding:10px 14px;cursor:pointer}
.stats-grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(180px,1fr));gap:12px}
.stat-card{background:#f8f9fb;border-radius:8px;padding:12px;border:1px solid #ddd}
.stat-card h3{font-size:16px;margin-top:0}
.legend{display:flex;flex-wrap:wrap;gap:12px;font-size:13px;margin:10px 0}
.legend span{display:inline-flex;align-items:center;gap:5px}
.legend i{display:inline-block;width:20px;height:3px}
@media(max-width:600px){canvas{height:290px}.number{font-size:20px}}
</style>
</head>
<body>
<main>

<div class="card">
<h1>MPU6050 - Laboratorio de Filtragem com DMP</h1>
<div id="status">Conectando ao ESP32...</div>
<p class="small">
Orientacao calculada pelo DMP do MPU6050. Mantenha o sensor imovel
durante a coleta das 200 amostras.
</p>
<p class="small">A rede e criada pelo ESP32; os dados sao exibidos nesta pagina.</p>
</div>

<div class="card">
<h2>Leituras atuais</h2>
<div class="values">
<div class="value"><div class="blue">Angulo bruto (pitch)</div><div class="number" id="raw">--</div></div>
<div class="value"><div class="green">Media movel - 10</div><div class="number" id="avg10">--</div></div>
<div class="value"><div class="cyan">Media movel - 20</div><div class="number" id="avg20">--</div></div>
<div class="value"><div class="red">Media movel - 30</div><div class="number" id="avg30">--</div></div>
<div class="value"><div class="purple">Mediana - 9</div><div class="number" id="med">--</div></div>
<div class="value"><div class="orange">EMA - alpha = 0,20</div><div class="number" id="ema">--</div></div>
</div>
</div>

<div class="card">
<h2>Filtros em tempo real</h2>
<canvas id="chart"></canvas>
<p class="small">Historico recente das leituras. O eixo vertical representa o angulo em graus.</p>
<button onclick="clearHistory()">Limpar grafico</button>
</div>

<div class="card">
<h2>Configuracao da analise</h2>
<p>Media movel: 10, 20 e 30 amostras.</p>
<p>Mediana: 9 amostras. EMA: alfa = 0,20.</p>
<p>Intervalo nominal de consulta: 10 ms (100 Hz).</p>
<p class="small">A taxa real depende do tempo de processamento, da disponibilidade de pacotes DMP e do atendimento do servidor web.</p>
</div>

<section class="stats">
<h2>Estatisticas das primeiras 200 amostras</h2>
<p id="statusColeta">Coletando: 0 de 200</p>
<div class="stats-grid">
<div class="stat-card"><h3>Leitura bruta</h3><p>Media: <span id="mediaRaw">--</span>°</p><p>Desvio-padrao: <span id="desvioRaw">--</span>°</p></div>
<div class="stat-card"><h3>Media movel 10</h3><p>Media: <span id="mediaMovel10">--</span>°</p><p>Desvio-padrao: <span id="desvioMovel10">--</span>°</p></div>
<div class="stat-card"><h3>Media movel 20</h3><p>Media: <span id="mediaMovel20">--</span>°</p><p>Desvio-padrao: <span id="desvioMovel20">--</span>°</p></div>
<div class="stat-card"><h3>Media movel 30</h3><p>Media: <span id="mediaMovel30">--</span>°</p><p>Desvio-padrao: <span id="desvioMovel30">--</span>°</p></div>
<div class="stat-card"><h3>Mediana 9</h3><p>Media: <span id="mediaMediana">--</span>°</p><p>Desvio-padrao: <span id="desvioMediana">--</span>°</p></div>
<div class="stat-card"><h3>EMA</h3><p>Media: <span id="mediaEMA">--</span>°</p><p>Desvio-padrao: <span id="desvioEMA">--</span>°</p></div>
</div>
<p class="note">A coleta termina apos 200 pacotes validos do DMP. Mantenha o sensor imovel para comparar os filtros nas mesmas condicoes.</p>
</section>

<div class="card">
<h2>Leituras brutas - 200 amostras</h2>
<canvas id="rawChart"></canvas>
<div id="rawChartStatus" class="small">Aguardando coleta...</div>
</div>

<div class="card">
<h2>Comparacao dos filtros - 200 amostras</h2>
<canvas id="comparisonChart"></canvas>
<div class="legend">
<span><i style="background:#2878d0"></i>Bruto</span>
<span><i style="background:#169957"></i>Media 10</span>
<span><i style="background:#087f8c"></i>Media 20</span>
<span><i style="background:#d94841"></i>Media 30</span>
<span><i style="background:#9254d5"></i>Mediana</span>
<span><i style="background:#d98713"></i>EMA</span>
</div>
<div id="comparisonChartStatus" class="small">Aguardando coleta...</div>
</div>

</main>
<script>
const history=[];
const MAX_POINTS=600;
let startTime=Date.now();
let rawChartDrawn=false;

function clearHistory(){history.length=0;startTime=Date.now();drawLiveChart();}

function addPoint(d){
 history.push({t:(Date.now()-startTime)/1000,raw:d.raw,avg10:d.avg10,avg20:d.avg20,avg30:d.avg30,med:d.med,ema:d.ema});
 while(history.length>MAX_POINTS)history.shift();
}

function drawCanvas(id,series,labels){
 const c=document.getElementById(id),ctx=c.getContext('2d');
 const r=c.getBoundingClientRect(),w=r.width,h=r.height,dpr=window.devicePixelRatio||1;
 if(!w||!h)return;
 c.width=Math.round(w*dpr);c.height=Math.round(h*dpr);
 ctx.setTransform(dpr,0,0,dpr,0,0);ctx.clearRect(0,0,w,h);
 if(!series.length||!series[0].data.length){ctx.fillStyle='#667085';ctx.fillText('Aguardando medicoes...',20,30);return;}
 const L=58,R=15,T=24,B=38,pw=w-L-R,ph=h-T-B;
 let all=[];series.forEach(s=>all=all.concat(s.data.filter(Number.isFinite)));
 if(!all.length)return;
 let minY=Math.min(...all),maxY=Math.max(...all);
 if(maxY-minY<0.5){const mid=(maxY+minY)/2;minY=mid-.25;maxY=mid+.25;}
 else{const m=(maxY-minY)*.1;minY-=m;maxY+=m;}
 const n=series[0].data.length;
 const x=i=>L+(n<=1?0:i/(n-1)*pw);
 const y=v=>T+(maxY-v)/(maxY-minY)*ph;
 ctx.font='11px Arial';ctx.lineWidth=1;ctx.strokeStyle='#e4e7ec';ctx.fillStyle='#667085';
 for(let i=0;i<=5;i++){
  const yy=T+ph*i/5,val=maxY-(maxY-minY)*i/5;
  ctx.beginPath();ctx.moveTo(L,yy);ctx.lineTo(w-R,yy);ctx.stroke();
  ctx.fillText(val.toFixed(2)+'°',2,yy+4);
 }
 for(let i=0;i<=4;i++){
  const xx=L+pw*i/4;
  ctx.beginPath();ctx.moveTo(xx,T);ctx.lineTo(xx,T+ph);ctx.stroke();
  ctx.fillText(String(Math.round(1+(n-1)*i/4)),xx-8,h-12);
 }
 series.forEach(s=>{
  ctx.beginPath();ctx.strokeStyle=s.color;ctx.lineWidth=2;
  s.data.forEach((v,i)=>{if(i===0)ctx.moveTo(x(i),y(v));else ctx.lineTo(x(i),y(v));});
  ctx.stroke();
 });
}

function drawLiveChart(){
 const keys=[
  {key:'raw',color:'#2878d0'},
  {key:'avg10',color:'#169957'},
  {key:'avg20',color:'#087f8c'},
  {key:'avg30',color:'#d94841'},
  {key:'med',color:'#9254d5'},
  {key:'ema',color:'#d98713'}
 ];
 const h=history.slice(-MAX_POINTS);
 if(!h.length){drawCanvas('chart',[],[]);return;}
 // O grafico ao vivo usa uma janela temporal aproximada.
 const series=keys.map(s=>({color:s.color,data:h.map(p=>p[s.key])}));
 drawCanvas('chart',series,[]);
}

async function update(){
 try{
  const res=await fetch('/data',{cache:'no-store'});
  if(!res.ok)throw Error('HTTP '+res.status);
  const d=await res.json();
  document.getElementById('status').textContent='ESP32 conectado | DMP ativo';
  ['raw','avg10','avg20','avg30','med','ema'].forEach(k=>{
   document.getElementById(k).textContent=Number(d[k]).toFixed(3)+'°';
  });
  addPoint(d);drawLiveChart();
  document.getElementById('statusColeta').textContent=
   d.done?'Coleta concluida: 200 amostras.':`Coletando: ${d.count} de 200`;
  if(d.done){
   const map=[
    ['mediaRaw','meanRaw'],['desvioRaw','stdRaw'],
    ['mediaMovel10','meanAvg10'],['desvioMovel10','stdAvg10'],
    ['mediaMovel20','meanAvg20'],['desvioMovel20','stdAvg20'],
    ['mediaMovel30','meanAvg30'],['desvioMovel30','stdAvg30'],
    ['mediaMediana','meanMed'],['desvioMediana','stdMed'],
    ['mediaEMA','meanEMA'],['desvioEMA','stdEMA']
   ];
   map.forEach(([id,key])=>document.getElementById(id).textContent=Number(d[key]).toFixed(3));
  }
 }catch(e){
  document.getElementById('status').textContent='Sem comunicacao com o ESP32. Tentando novamente...';
 }
}

async function carregarGraficos(){
 try{
  const res=await fetch('/rawdata',{cache:'no-store'});
  if(!res.ok)return;
  const d=await res.json();
  if(!d.done||d.samples.length!==200)return;
  const colors=['#2878d0','#169957','#087f8c','#d94841','#9254d5','#d98713'];
  const keys=['raw','avg10','avg20','avg30','med','ema'];
  drawCanvas('rawChart',[{color:colors[0],data:d.samples}],[]);
  drawCanvas('comparisonChart',keys.map((k,i)=>({color:colors[i],data:d.series[k]})),[]);
  document.getElementById('rawChartStatus').textContent='Coleta concluida: 200 amostras brutas.';
  document.getElementById('comparisonChartStatus').textContent='Comparacao concluida com as 200 amostras.';
  rawChartDrawn=true;
 }catch(e){console.error(e);}
}

window.addEventListener('resize',()=>{drawLiveChart();if(rawChartDrawn)carregarGraficos();});
setInterval(update,100);
setInterval(carregarGraficos,1000);
update();
</script>
</body>
</html>
)rawliteral";

// =====================================================
// CALCULO DA MEDIANA
// =====================================================

float calculateMedian() {
    if (medCount == 0) return rawAngle;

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

    if (medCount % 2 == 1) {
        return temp[medCount / 2];
    }

    return (temp[medCount / 2 - 1] + temp[medCount / 2]) / 2.0f;
}

// =====================================================
// MEDIA MOVEL
// =====================================================

float calculateMovingAverage(
    float value,
    float *buffer,
    int size,
    int &index,
    int &count,
    float &sum
) {
    if (count == size) {
        sum -= buffer[index];
    } else {
        count++;
    }

    buffer[index] = value;
    sum += value;
    index = (index + 1) % size;

    return sum / count;
}

// =====================================================
// ESTATISTICAS
// =====================================================

void calcularEstatisticas(float dados[], float &media, float &desvio) {
    float soma = 0.0f;

    for (int i = 0; i < TOTAL_AMOSTRAS; i++) {
        soma += dados[i];
    }

    media = soma / TOTAL_AMOSTRAS;

    float somaQuadrados = 0.0f;

    for (int i = 0; i < TOTAL_AMOSTRAS; i++) {
        float diferenca = dados[i] - media;
        somaQuadrados += diferenca * diferenca;
    }

    // Desvio-padrao populacional
    desvio = sqrt(somaQuadrados / TOTAL_AMOSTRAS);
}

// =====================================================
// PROCESSAMENTO DE UM PACOTE DMP
// =====================================================

void sampleSensor() {
    if (!dmpReady) return;

    // A funcao retorna verdadeiro quando ha pacote valido.
    if (!mpu.dmpGetCurrentFIFOPacket(fifoBuffer)) {
        return;
    }

    Quaternion q;
    VectorFloat gravity;
    float ypr[3];

    mpu.dmpGetQuaternion(&q, fifoBuffer);
    mpu.dmpGetGravity(&gravity, &q);
    mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);

    // Yaw = ypr[0], Pitch = ypr[1], Roll = ypr[2].
    // Inicialmente, usamos pitch como angulo de inclinacao.
    rawAngle = ypr[1] * 180.0f / PI;

    // =================================================
    // MEDIA MOVEL - 10
    // =================================================

    movingAverage10 = calculateMovingAverage(
        rawAngle, ma10Buffer, MA10_SIZE,
        ma10Index, ma10Count, ma10Sum
    );

    // =================================================
    // MEDIA MOVEL - 20
    // =================================================

    movingAverage20 = calculateMovingAverage(
        rawAngle, ma20Buffer, MA20_SIZE,
        ma20Index, ma20Count, ma20Sum
    );

    // =================================================
    // MEDIA MOVEL - 30
    // =================================================

    movingAverage30 = calculateMovingAverage(
        rawAngle, ma30Buffer, MA30_SIZE,
        ma30Index, ma30Count, ma30Sum
    );

    // =================================================
    // MEDIANA - 9
    // =================================================

    medBuffer[medIndex] = rawAngle;
    medIndex = (medIndex + 1) % MED_SIZE;

    if (medCount < MED_SIZE) medCount++;

    medianAngle = calculateMedian();

    // =================================================
    // EMA
    // =================================================

    if (!emaInitialized) {
        emaAngle = rawAngle;
        emaInitialized = true;
    } else {
        emaAngle = EMA_ALPHA * rawAngle
                 + (1.0f - EMA_ALPHA) * emaAngle;
    }

    // =================================================
    // COLETA DAS 200 PRIMEIRAS AMOSTRAS VALIDAS
    // =================================================

    if (!coletaConcluida && contadorAmostras < TOTAL_AMOSTRAS) {
        int i = contadorAmostras;

        amostrasRaw[i] = rawAngle;
        amostrasMedia10[i] = movingAverage10;
        amostrasMedia20[i] = movingAverage20;
        amostrasMedia30[i] = movingAverage30;
        amostrasMediana[i] = medianAngle;
        amostrasEMA[i] = emaAngle;

        contadorAmostras++;

        if (contadorAmostras >= TOTAL_AMOSTRAS) {
            calcularEstatisticas(amostrasRaw, mediaRaw, desvioRaw);
            calcularEstatisticas(amostrasMedia10, mediaMovel10, desvioMovel10);
            calcularEstatisticas(amostrasMedia20, mediaMovel20, desvioMovel20);
            calcularEstatisticas(amostrasMedia30, mediaMovel30, desvioMovel30);
            calcularEstatisticas(amostrasMediana, mediaMediana, desvioMediana);
            calcularEstatisticas(amostrasEMA, mediaEMA, desvioEMA);

            coletaConcluida = true;

            Serial.println();
            Serial.println("======================================");
            Serial.println("COLETA DE 200 AMOSTRAS CONCLUIDA");
            Serial.println("======================================");

            Serial.printf("Bruto     : media = %.3f | desvio = %.3f\n", mediaRaw, desvioRaw);
            Serial.printf("Media 10  : media = %.3f | desvio = %.3f\n", mediaMovel10, desvioMovel10);
            Serial.printf("Media 20  : media = %.3f | desvio = %.3f\n", mediaMovel20, desvioMovel20);
            Serial.printf("Media 30  : media = %.3f | desvio = %.3f\n", mediaMovel30, desvioMovel30);
            Serial.printf("Mediana 9 : media = %.3f | desvio = %.3f\n", mediaMediana, desvioMediana);
            Serial.printf("EMA       : media = %.3f | desvio = %.3f\n", mediaEMA, desvioEMA);
            Serial.println("======================================");
        }
    }
}

// =====================================================
// ENDPOINT /DATA
// =====================================================

void handleData() {
    String json = "{";

    json += "\"raw\":" + String(rawAngle, 3) + ",";
    json += "\"avg10\":" + String(movingAverage10, 3) + ",";
    json += "\"avg20\":" + String(movingAverage20, 3) + ",";
    json += "\"avg30\":" + String(movingAverage30, 3) + ",";
    json += "\"med\":" + String(medianAngle, 3) + ",";
    json += "\"ema\":" + String(emaAngle, 3) + ",";

    json += "\"count\":" + String(contadorAmostras) + ",";
    json += "\"done\":";
    json += (coletaConcluida ? "true" : "false");
    json += ",";

    json += "\"meanRaw\":" + String(mediaRaw, 3) + ",";
    json += "\"stdRaw\":" + String(desvioRaw, 3) + ",";
    json += "\"meanAvg10\":" + String(mediaMovel10, 3) + ",";
    json += "\"stdAvg10\":" + String(desvioMovel10, 3) + ",";
    json += "\"meanAvg20\":" + String(mediaMovel20, 3) + ",";
    json += "\"stdAvg20\":" + String(desvioMovel20, 3) + ",";
    json += "\"meanAvg30\":" + String(mediaMovel30, 3) + ",";
    json += "\"stdAvg30\":" + String(desvioMovel30, 3) + ",";
    json += "\"meanMed\":" + String(mediaMediana, 3) + ",";
    json += "\"stdMed\":" + String(desvioMediana, 3) + ",";
    json += "\"meanEMA\":" + String(mediaEMA, 3) + ",";
    json += "\"stdEMA\":" + String(desvioEMA, 3);

    json += "}";

    server.send(200, "application/json", json);
}

// =====================================================
// ENDPOINT /RAWDATA
// =====================================================

void appendArrayJson(String &json, float dados[]) {
    json += "[";

    for (int i = 0; i < TOTAL_AMOSTRAS; i++) {
        if (i > 0) json += ",";
        json += String(dados[i], 3);
    }

    json += "]";
}

void handleRawData() {
    String json;
    json.reserve(18000);

    json += "{\"done\":";
    json += (coletaConcluida ? "true" : "false");
    json += ",\"samples\":";

    appendArrayJson(json, amostrasRaw);

    json += ",\"series\":{";

    json += "\"raw\":";
    appendArrayJson(json, amostrasRaw);

    json += ",\"avg10\":";
    appendArrayJson(json, amostrasMedia10);

    json += ",\"avg20\":";
    appendArrayJson(json, amostrasMedia20);

    json += ",\"avg30\":";
    appendArrayJson(json, amostrasMedia30);

    json += ",\"med\":";
    appendArrayJson(json, amostrasMediana);

    json += ",\"ema\":";
    appendArrayJson(json, amostrasEMA);

    json += "}}";

    server.send(200, "application/json", json);
}

// =====================================================
// SETUP
// =====================================================

void setup() {
    Serial.begin(115200);
    delay(1000);

    Serial.println();
    Serial.println("======================================");
    Serial.println("MPU6050 - LABORATORIO COM DMP");
    Serial.println("======================================");

    // I2C
    Serial.println("Inicializando I2C...");
    Wire.begin(SDA_PIN, SCL_PIN);
    Wire.setClock(400000);

    // Sensor
    Serial.println("Inicializando MPU6050...");
    mpu.initialize();

    if (!mpu.testConnection()) {
        Serial.println("ERRO: MPU6050 nao encontrado!");
        while (true) delay(1000);
    }

    Serial.println("MPU6050 encontrado!");

    // DMP
    Serial.println("Inicializando DMP...");
    devStatus = mpu.dmpInitialize();

    if (devStatus != 0) {
        Serial.println("ERRO ao inicializar o DMP!");
        Serial.print("Codigo do erro: ");
        Serial.println(devStatus);
        while (true) delay(1000);
    }

    // Aplicacao dos offsets calibrados
    mpu.setXAccelOffset(OFFSET_AX);
    mpu.setYAccelOffset(OFFSET_AY);
    mpu.setZAccelOffset(OFFSET_AZ);

    mpu.setXGyroOffset(OFFSET_GX);
    mpu.setYGyroOffset(OFFSET_GY);
    mpu.setZGyroOffset(OFFSET_GZ);

    Serial.println("Offsets DMP aplicados.");

    // Habilita o DMP
    mpu.setDMPEnabled(true);
    packetSize = mpu.dmpGetFIFOPacketSize();

    if (packetSize == 0 || packetSize > sizeof(fifoBuffer)) {
        Serial.println("ERRO: tamanho de pacote DMP invalido!");
        while (true) delay(1000);
    }

    mpu.resetFIFO();
    dmpReady = true;

    Serial.println("DMP habilitado!");
    Serial.print("Tamanho do pacote: ");
    Serial.println(packetSize);

    // Wi-Fi Access Point
    WiFi.mode(WIFI_AP);

    if (!WiFi.softAP(AP_SSID, AP_PASSWORD)) {
        Serial.println("ERRO ao criar a rede Wi-Fi!");
        while (true) delay(1000);
    }

    Serial.println();
    Serial.println("Rede Wi-Fi criada!");
    Serial.print("Nome: ");
    Serial.println(AP_SSID);
    Serial.print("Senha: ");
    Serial.println(AP_PASSWORD);
    Serial.print("Acesse: http://");
    Serial.println(WiFi.softAPIP());

    // Servidor web
    server.on("/", HTTP_GET, []() {
        server.send_P(200, "text/html; charset=utf-8", webpage);
    });

    server.on("/data", HTTP_GET, handleData);
    server.on("/rawdata", HTTP_GET, handleRawData);

    server.begin();

    Serial.println("Servidor web iniciado.");
    Serial.println("Aguardando leituras validas do DMP...");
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
