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
// OFFSETS OBTIDOS NA CALIBRACAO
// =====================================================

// Acelerometro - m/s²
const float OFFSET_AX =  0.366911;
const float OFFSET_AY = -0.121740;
const float OFFSET_AZ =  0.381696;

// Giroscopio - rad/s
const float OFFSET_GX = -0.060490;
const float OFFSET_GY =  0.012535;
const float OFFSET_GZ = -0.003408;

// =====================================================
// PARAMETROS DOS FILTROS
// =====================================================

// -----------------------------------------------------
// MEDIA MOVEL - 10 AMOSTRAS
// -----------------------------------------------------

const int MA10_SIZE = 10;

float ma10Buffer[MA10_SIZE] = {0};
int ma10Index = 0;
int ma10Count = 0;
float ma10Sum = 0.0;

float movingAverage10 = 0.0;

// -----------------------------------------------------
// MEDIA MOVEL - 20 AMOSTRAS
// -----------------------------------------------------

const int MA20_SIZE = 20;

float ma20Buffer[MA20_SIZE] = {0};
int ma20Index = 0;
int ma20Count = 0;
float ma20Sum = 0.0;

float movingAverage20 = 0.0;

// -----------------------------------------------------
// MEDIA MOVEL - 30 AMOSTRAS
// -----------------------------------------------------

const int MA30_SIZE = 30;

float ma30Buffer[MA30_SIZE] = {0};
int ma30Index = 0;
int ma30Count = 0;
float ma30Sum = 0.0;

float movingAverage30 = 0.0;

// -----------------------------------------------------
// MEDIANA - 9 AMOSTRAS
// -----------------------------------------------------

const int MED_SIZE = 9;

float medBuffer[MED_SIZE] = {0};
int medIndex = 0;
int medCount = 0;

float medianAngle = 0.0;

// -----------------------------------------------------
// EMA
// -----------------------------------------------------

const float EMA_ALPHA = 0.20;

float emaAngle = 0.0;
bool emaInitialized = false;

// =====================================================
// VALORES ATUAIS
// =====================================================

float rawAngle = 0.0;

// =====================================================
// AQUISICAO
// =====================================================

// 100 Hz = 10 ms entre amostras
const unsigned long SAMPLE_INTERVAL_US = 10000;

unsigned long lastSampleUs = 0;

// =====================================================
// ANALISE ESTATISTICA
// =====================================================

const int TOTAL_AMOSTRAS = 200;

float amostrasRaw[TOTAL_AMOSTRAS];

float amostrasMedia10[TOTAL_AMOSTRAS];
float amostrasMedia20[TOTAL_AMOSTRAS];
float amostrasMedia30[TOTAL_AMOSTRAS];

float amostrasMediana[TOTAL_AMOSTRAS];
float amostrasEMA[TOTAL_AMOSTRAS];

int contadorAmostras = 0;

bool coletaConcluida = false;

// =====================================================
// ESTATISTICAS
// =====================================================

float mediaRaw = 0.0;
float desvioRaw = 0.0;

float mediaMovel10 = 0.0;
float desvioMovel10 = 0.0;

float mediaMovel20 = 0.0;
float desvioMovel20 = 0.0;

float mediaMovel30 = 0.0;
float desvioMovel30 = 0.0;

float mediaMediana = 0.0;
float desvioMediana = 0.0;

float mediaEMA = 0.0;
float desvioEMA = 0.0;

// =====================================================
// PAGINA WEB
// =====================================================

const char webpage[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="pt-BR">

<head>

<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1">

<title>MPU6050 - Laboratório de Filtragem</title>

<style>

body {
    font-family: Arial, sans-serif;
    background: #f3f5f8;
    color: #172033;
    margin: 0;
    padding: 16px;
}

main {
    max-width: 1100px;
    margin: auto;
}

.card {
    background: white;
    padding: 16px;
    margin-bottom: 14px;
    border-radius: 12px;
    box-shadow: 0 2px 8px #0001;
}

h1 {
    font-size: 23px;
    margin-top: 0;
}

h2 {
    font-size: 17px;
}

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

.blue {
    color: #2878d0;
}

.green {
    color: #169957;
}

.purple {
    color: #9254d5;
}

.orange {
    color: #d98713;
}

.red {
    color: #d94841;
}

.cyan {
    color: #087f8c;
}

canvas {
    display: block;
    width: 100%;
    height: 380px;
}

.small {
    color: #667085;
    font-size: 13px;
}

button {
    border: 0;
    border-radius: 7px;
    background: #245bc5;
    color: white;
    padding: 10px 14px;
    cursor: pointer;
    margin-right: 6px;
}

.stats {
    margin-top: 24px;
    padding: 18px;
    background: #f4f6f8;
    border-radius: 12px;
}

.stats-grid {
    display: grid;
    grid-template-columns:
        repeat(auto-fit, minmax(190px, 1fr));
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

#chart,
#rawChart,
#comparisonChart {
    width: 100%;
    height: 380px;
    background: white;
    border-radius: 8px;
}

.legend {
    display: flex;
    flex-wrap: wrap;
    gap: 15px;
    margin-top: 10px;
    font-size: 13px;
    color: #344054;
}

.legend span {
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

@media (max-width: 600px) {

    .values {
        grid-template-columns: 1fr;
    }

    canvas,
    #chart,
    #rawChart,
    #comparisonChart {
        height: 300px;
    }

    .number {
        font-size: 20px;
    }

}

</style>

</head>

<body>

<main>

<!-- ================================================= -->
<!-- CABECALHO -->
<!-- ================================================= -->

<div class="card">

<h1>
MPU6050 - Laboratório de Filtragem
</h1>

<div id="status">
Conectando ao sensor...
</div>

<p class="small">

Sensor calibrado e mantido imóvel sobre uma superfície firme.

A análise compara a leitura bruta com médias móveis
de diferentes tamanhos, mediana e filtro EMA.

</p>

</div>


<!-- ================================================= -->
<!-- LEITURAS ATUAIS -->
<!-- ================================================= -->

<div class="card">

<h2>
Leituras atuais
</h2>

<div class="values">

<div class="value">
<div class="blue">
Ângulo bruto
</div>

<div class="number" id="raw">
--
</div>
</div>


<div class="value">
<div class="green">
Média móvel - 10
</div>

<div class="number" id="avg10">
--
</div>
</div>


<div class="value">
<div class="cyan">
Média móvel - 20
</div>

<div class="number" id="avg20">
--
</div>
</div>


<div class="value">
<div class="red">
Média móvel - 30
</div>

<div class="number" id="avg30">
--
</div>
</div>


<div class="value">
<div class="purple">
Mediana - 9
</div>

<div class="number" id="med">
--
</div>
</div>


<div class="value">
<div class="orange">
EMA - α = 0,20
</div>

<div class="number" id="ema">
--
</div>
</div>

</div>

</div>


<!-- ================================================= -->
<!-- GRAFICO EM TEMPO REAL -->
<!-- ================================================= -->

<div class="card">

<h2>
Comparação dos filtros em tempo real
</h2>

<canvas id="chart"></canvas>

<p class="small">

Eixo vertical: ângulo em graus.

Eixo horizontal: tempo aproximado em segundos.

Janela de histórico: 60 segundos.

</p>

<button onclick="clearHistory()">
Limpar gráfico
</button>

</div>


<!-- ================================================= -->
<!-- CONFIGURACAO -->
<!-- ================================================= -->

<div class="card">

<h2>
Configuração da análise
</h2>

<p>
Média móvel 1: <strong>10 amostras</strong>
</p>

<p>
Média móvel 2: <strong>20 amostras</strong>
</p>

<p>
Média móvel 3: <strong>30 amostras</strong>
</p>

<p>
Mediana: <strong>9 amostras</strong>
</p>

<p>
EMA: <strong>α = 0,20</strong>
</p>

<p>
Taxa nominal de aquisição:
<strong>100 Hz</strong>
</p>

<p class="small">

A aquisição ocorre aproximadamente a cada 10 ms.
A página web atualiza aproximadamente a cada 100 ms.

</p>

</div>


<!-- ================================================= -->
<!-- ESTATISTICAS -->
<!-- ================================================= -->

<section class="stats">

<h2>
Resultados da análise estatística
</h2>

<p id="statusColeta">
Coletando amostras: 0 de 200
</p>

<div class="stats-grid">


<div class="stat-card">

<h3>
Leitura bruta
</h3>

<p>
Média:
<span id="mediaRaw">--</span>°
</p>

<p>
Desvio-padrão:
<span id="desvioRaw">--</span>°
</p>

</div>


<div class="stat-card">

<h3>
Média móvel - 10
</h3>

<p>
Média:
<span id="mediaMovel10">--</span>°
</p>

<p>
Desvio-padrão:
<span id="desvioMovel10">--</span>°
</p>

</div>


<div class="stat-card">

<h3>
Média móvel - 20
</h3>

<p>
Média:
<span id="mediaMovel20">--</span>°
</p>

<p>
Desvio-padrão:
<span id="desvioMovel20">--</span>°
</p>

</div>


<div class="stat-card">

<h3>
Média móvel - 30
</h3>

<p>
Média:
<span id="mediaMovel30">--</span>°
</p>

<p>
Desvio-padrão:
<span id="desvioMovel30">--</span>°
</p>

</div>


<div class="stat-card">

<h3>
Mediana - 9
</h3>

<p>
Média:
<span id="mediaMediana">--</span>°
</p>

<p>
Desvio-padrão:
<span id="desvioMediana">--</span>°
</p>

</div>


<div class="stat-card">

<h3>
Filtro EMA
</h3>

<p>
Média:
<span id="mediaEMA">--</span>°
</p>

<p>
Desvio-padrão:
<span id="desvioEMA">--</span>°
</p>

</div>


</div>

<p class="note">

Os resultados estatísticos são calculados após a coleta
das primeiras 200 amostras.

Mantenha o sensor imóvel durante a coleta para que
as diferentes estratégias possam ser comparadas
nas mesmas condições experimentais.

</p>

</section>


<!-- ================================================= -->
<!-- LEITURAS BRUTAS -->
<!-- ================================================= -->

<div class="card">

<h2>
Leituras brutas - 200 primeiras amostras
</h2>

<canvas id="rawChart"></canvas>

<p class="small">

Gráfico das 200 primeiras leituras do ângulo
calculado a partir do acelerômetro após a aplicação
dos offsets de calibração.

</p>

<div id="rawChartStatus" class="small">

Aguardando a conclusão das 200 amostras...

</div>

</div>


<!-- ================================================= -->
<!-- COMPARACAO -->
<!-- ================================================= -->

<div class="card">

<h2>
Comparação das 200 primeiras amostras
</h2>

<canvas id="comparisonChart"></canvas>

<div class="legend">

<span>
<i class="legend-line"
style="background:#2878d0"></i>
Leitura bruta
</span>

<span>
<i class="legend-line"
style="background:#169957"></i>
Média móvel 10
</span>

<span>
<i class="legend-line"
style="background:#087f8c"></i>
Média móvel 20
</span>

<span>
<i class="legend-line"
style="background:#d94841"></i>
Média móvel 30
</span>

<span>
<i class="legend-line"
style="background:#9254d5"></i>
Mediana 9
</span>

<span>
<i class="legend-line"
style="background:#d98713"></i>
EMA
</span>

</div>

<p class="small">

Comparação entre a leitura bruta e todas as
estratégias de filtragem nas 200 primeiras amostras.

</p>

<div id="comparisonChartStatus" class="small">

Aguardando a conclusão das 200 amostras...

</div>

</div>

</main>


<script>

// =====================================================
// GRAFICO EM TEMPO REAL
// =====================================================

const canvas =
document.getElementById('chart');

const ctx =
canvas.getContext('2d');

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

        t:
        (Date.now() - startTime) / 1000,

        raw: d.raw,

        avg10: d.avg10,

        avg20: d.avg20,

        avg30: d.avg30,

        med: d.med,

        ema: d.ema

    });


    while(history.length > MAX_POINTS)
        history.shift();

}


function drawChart() {

    const rect =
    canvas.getBoundingClientRect();

    const w = rect.width;
    const h = rect.height;

    const dpr =
    window.devicePixelRatio || 1;

    if(!w || !h)
        return;


    canvas.width =
    Math.round(w * dpr);

    canvas.height =
    Math.round(h * dpr);


    ctx.setTransform(
        dpr, 0, 0, dpr, 0, 0
    );

    ctx.clearRect(0,0,w,h);


    const left = 55;
    const right = 15;
    const top = 20;
    const bottom = 35;

    const pw =
    w - left - right;

    const ph =
    h - top - bottom;


    if(history.length < 2) {

        ctx.fillStyle = '#667085';

        ctx.fillText(
            'Aguardando medições...',
            left,
            top + 20
        );

        return;
    }


    let minY = Infinity;
    let maxY = -Infinity;


    for(const p of history) {

        minY =
        Math.min(
            minY,
            p.raw,
            p.avg10,
            p.avg20,
            p.avg30,
            p.med,
            p.ema
        );

        maxY =
        Math.max(
            maxY,
            p.raw,
            p.avg10,
            p.avg20,
            p.avg30,
            p.med,
            p.ema
        );

    }


    if(maxY - minY < 0.5) {

        const mid =
        (maxY + minY) / 2;

        minY = mid - 0.25;
        maxY = mid + 0.25;

    } else {

        const margin =
        (maxY - minY) * 0.12;

        minY -= margin;
        maxY += margin;

    }


    const maxT =
    history[history.length - 1].t;

    const minT =
    Math.max(0, maxT - 60);

    const timeSpan =
    Math.max(1, maxT - minT);


    function xPos(t) {

        return left +
        ((t - minT) / timeSpan) * pw;

    }


    function yPos(v) {

        return top +
        ((maxY - v) /
        (maxY - minY)) * ph;

    }


    ctx.font = '11px Arial';

    ctx.lineWidth = 1;

    ctx.strokeStyle = '#e4e7ec';

    ctx.fillStyle = '#667085';


    for(let i=0; i<=5; i++) {

        const y =
        top + ph * i / 5;

        const val =
        maxY -
        (maxY - minY) * i / 5;


        ctx.beginPath();

        ctx.moveTo(left,y);

        ctx.lineTo(
            w-right,
            y
        );

        ctx.stroke();


        ctx.fillText(
            val.toFixed(2) + '°',
            2,
            y + 4
        );

    }


    const series = [

        {
            key:'raw',
            color:'#2878d0'
        },

        {
            key:'avg10',
            color:'#169957'
        },

        {
            key:'avg20',
            color:'#087f8c'
        },

        {
            key:'avg30',
            color:'#d94841'
        },

        {
            key:'med',
            color:'#9254d5'
        },

        {
            key:'ema',
            color:'#d98713'
        }

    ];


    for(const s of series) {

        ctx.beginPath();

        ctx.strokeStyle =
        s.color;

        ctx.lineWidth = 2;

        let started = false;


        for(const p of history) {

            if(p.t < minT)
                continue;


            const x =
            xPos(p.t);

            const y =
            yPos(p[s.key]);


            if(!started) {

                ctx.moveTo(x,y);

                started = true;

            } else {

                ctx.lineTo(x,y);

            }

        }

        ctx.stroke();

    }

}


// =====================================================
// ATUALIZACAO DOS DADOS
// =====================================================

async function update() {

    try {

        const response =
        await fetch(
            '/data',
            {cache:'no-store'}
        );


        if(!response.ok)
            throw new Error(
                'HTTP ' + response.status
            );


        const d =
        await response.json();


        document.getElementById(
            'status'
        ).textContent =
        'Sensor conectado | Dados recebidos';


        document.getElementById('raw')
        .textContent =
        d.raw.toFixed(3) + '°';


        document.getElementById('avg10')
        .textContent =
        d.avg10.toFixed(3) + '°';


        document.getElementById('avg20')
        .textContent =
        d.avg20.toFixed(3) + '°';


        document.getElementById('avg30')
        .textContent =
        d.avg30.toFixed(3) + '°';


        document.getElementById('med')
        .textContent =
        d.med.toFixed(3) + '°';


        document.getElementById('ema')
        .textContent =
        d.ema.toFixed(3) + '°';


        addPoint(d);

        drawChart();

    }

    catch(e) {

        document.getElementById(
            'status'
        ).textContent =
        'Sem comunicação com o ESP32. Tentando novamente...';

    }

}


window.addEventListener(
    'resize',
    drawChart
);


setInterval(
    update,
    100
);


drawChart();


// =====================================================
// ESTATISTICAS
// =====================================================

async function atualizarEstatisticas() {

    try {

        const resposta =
        await fetch('/data');


        const dados =
        await resposta.json();


        const status =
        document.getElementById(
            'statusColeta'
        );


        if(!dados.done) {

            status.textContent =
            `Coletando amostras: ${dados.count} de 200`;

            return;
        }


        status.textContent =
        'Coleta concluída: 200 amostras analisadas.';


        document.getElementById(
            'mediaRaw'
        ).textContent =
        dados.meanRaw.toFixed(3);


        document.getElementById(
            'desvioRaw'
        ).textContent =
        dados.stdRaw.toFixed(3);


        document.getElementById(
            'mediaMovel10'
        ).textContent =
        dados.meanAvg10.toFixed(3);


        document.getElementById(
            'desvioMovel10'
        ).textContent =
        dados.stdAvg10.toFixed(3);


        document.getElementById(
            'mediaMovel20'
        ).textContent =
        dados.meanAvg20.toFixed(3);


        document.getElementById(
            'desvioMovel20'
        ).textContent =
        dados.stdAvg20.toFixed(3);


        document.getElementById(
            'mediaMovel30'
        ).textContent =
        dados.meanAvg30.toFixed(3);


        document.getElementById(
            'desvioMovel30'
        ).textContent =
        dados.stdAvg30.toFixed(3);


        document.getElementById(
            'mediaMediana'
        ).textContent =
        dados.meanMed.toFixed(3);


        document.getElementById(
            'desvioMediana'
        ).textContent =
        dados.stdMed.toFixed(3);


        document.getElementById(
            'mediaEMA'
        ).textContent =
        dados.meanEMA.toFixed(3);


        document.getElementById(
            'desvioEMA'
        ).textContent =
        dados.stdEMA.toFixed(3);

    }

    catch(erro) {

        console.error(
            'Erro ao obter estatísticas:',
            erro
        );

    }

}


atualizarEstatisticas();

setInterval(
    atualizarEstatisticas,
    500
);


// =====================================================
// GRAFICO DAS 200 AMOSTRAS
// =====================================================

const comparisonChart =
document.getElementById(
    'comparisonChart'
);

const comparisonCtx =
comparisonChart.getContext('2d');


function drawComparisonChart(
    dados
) {

    const rect =
    comparisonChart
    .getBoundingClientRect();


    const w = rect.width;
    const h = rect.height;

    const dpr =
    window.devicePixelRatio || 1;


    comparisonChart.width =
    Math.round(w*dpr);

    comparisonChart.height =
    Math.round(h*dpr);


    comparisonCtx.setTransform(
        dpr,0,0,dpr,0,0
    );


    comparisonCtx.clearRect(
        0,0,w,h
    );


    const L = 60;
    const R = 20;
    const T = 35;
    const B = 45;


    const pw =
    w - L - R;

    const ph =
    h - T - B;


    const arrays = [

        dados.raw,
        dados.avg10,
        dados.avg20,
        dados.avg30,
        dados.med,
        dados.ema

    ];


    let minY = Infinity;
    let maxY = -Infinity;


    arrays.forEach(arr => {

        arr.forEach(v => {

            minY =
            Math.min(minY,v);

            maxY =
            Math.max(maxY,v);

        });

    });


    if(maxY-minY < 0.5) {

        const m =
        (maxY+minY)/2;

        minY = m-0.25;
        maxY = m+0.25;

    }

    else {

        const margin =
        (maxY-minY)*0.10;

        minY -= margin;
        maxY += margin;

    }


    function x(i) {

        return L +
        i / 199 * pw;

    }


    function y(v) {

        return T +
        (maxY-v) /
        (maxY-minY) * ph;

    }


    comparisonCtx.font =
    '11px Arial';

    comparisonCtx.fillStyle =
    '#667085';

    comparisonCtx.strokeStyle =
    '#e4e7ec';

    comparisonCtx.lineWidth = 1;


    // Grade horizontal

    for(let i=0;i<=5;i++) {

        const yy =
        T + ph*i/5;

        const val =
        maxY -
        (maxY-minY)*i/5;


        comparisonCtx.beginPath();

        comparisonCtx.moveTo(
            L,
            yy
        );

        comparisonCtx.lineTo(
            w-R,
            yy
        );

        comparisonCtx.stroke();


        comparisonCtx.fillText(
            val.toFixed(2)+'°',
            4,
            yy+4
        );

    }


    // Grade vertical

    for(let i=0;i<=4;i++) {

        const xx =
        L + pw*i/4;

        const sample =
        Math.round(
            1 + 199*i/4
        );


        comparisonCtx.beginPath();

        comparisonCtx.moveTo(
            xx,
            T
        );

        comparisonCtx.lineTo(
            xx,
            T+ph
        );

        comparisonCtx.stroke();


        comparisonCtx.fillText(
            String(sample),
            xx-8,
            h-18
        );

    }


    const series = [

        {
            name:'Bruto',
            data:dados.raw,
            color:'#2878d0'
        },

        {
            name:'Média móvel (10)',
            data:dados.avg10,
            color:'#169957'
        },

        {
            name:'Média móvel (20)',
            data:dados.avg20,
            color:'#087f8c'
        },

        {
            name:'Média móvel (30)',
            data:dados.avg30,
            color:'#d94841'
        },

        {
            name:'Mediana (9)',
            data:dados.med,
            color:'#9254d5'
        },

        {
            name:'EMA (α=0,20)',
            data:dados.ema,
            color:'#d98713'
        }

    ];


    // Desenha as curvas

    series.forEach(s => {

        comparisonCtx.beginPath();

        comparisonCtx.strokeStyle =
        s.color;

        comparisonCtx.lineWidth = 2;


        s.data.forEach(
            (v,i) => {

                if(i === 0)

                    comparisonCtx.moveTo(
                        x(i),
                        y(v)
                    );

                else

                    comparisonCtx.lineTo(
                        x(i),
                        y(v)
                    );

            }
        );


        comparisonCtx.stroke();

    });


    // Legenda superior

    let legendX = L;

    comparisonCtx.font =
    '11px Arial';


    series.forEach(s => {

        comparisonCtx.strokeStyle =
        s.color;

        comparisonCtx.lineWidth = 3;


        comparisonCtx.beginPath();

        comparisonCtx.moveTo(
            legendX,
            18
        );

        comparisonCtx.lineTo(
            legendX+18,
            18
        );

        comparisonCtx.stroke();


        comparisonCtx.fillStyle =
        '#172033';


        comparisonCtx.fillText(
            s.name,
            legendX+24,
            22
        );


        legendX +=
        comparisonCtx.measureText(
            s.name
        ).width + 55;

    });


    comparisonCtx.fillStyle =
    '#344054';

    comparisonCtx.font =
    '12px Arial';


    comparisonCtx.textAlign =
    'center';


    comparisonCtx.fillText(
        'Número da amostra',
        L+pw/2,
        h-3
    );


    comparisonCtx.save();

    comparisonCtx.translate(
        15,
        T+ph/2
    );

    comparisonCtx.rotate(
        -Math.PI/2
    );


    comparisonCtx.fillText(
        'Ângulo (°)',
        0,
        0
    );


    comparisonCtx.restore();


    comparisonCtx.textAlign =
    'start';


    document.getElementById(
        'comparisonChartStatus'
    ).textContent =
    'Gráfico concluído com as 200 primeiras amostras.';

}


// =====================================================
// GRAFICO BRUTO
// =====================================================

const rawChart =
document.getElementById(
    'rawChart'
);

const rawCtx =
rawChart.getContext('2d');


function drawRawChart(samples) {

    const rect =
    rawChart.getBoundingClientRect();


    const w = rect.width;
    const h = rect.height;

    const dpr =
    window.devicePixelRatio || 1;


    rawChart.width =
    Math.round(w*dpr);

    rawChart.height =
    Math.round(h*dpr);


    rawCtx.setTransform(
        dpr,0,0,dpr,0,0
    );


    rawCtx.clearRect(
        0,0,w,h
    );


    const L = 55;
    const R = 18;
    const T = 20;
    const B = 42;


    const pw =
    w-L-R;

    const ph =
    h-T-B;


    let minY =
    Math.min(...samples);

    let maxY =
    Math.max(...samples);


    if(maxY-minY < 0.5) {

        const mid =
        (maxY+minY)/2;

        minY =
        mid-0.25;

        maxY =
        mid+0.25;

    }

    else {

        const margin =
        (maxY-minY)*0.12;

        minY -= margin;
        maxY += margin;

    }


    function x(i) {

        return L +
        i/(samples.length-1)*pw;

    }


    function y(v) {

        return T +
        (maxY-v)/
        (maxY-minY)*ph;

    }


    rawCtx.font =
    '11px Arial';

    rawCtx.lineWidth = 1;

    rawCtx.strokeStyle =
    '#e4e7ec';

    rawCtx.fillStyle =
    '#667085';


    for(let i=0;i<=5;i++) {

        const yy =
        T+ph*i/5;

        const val =
        maxY-
        (maxY-minY)*i/5;


        rawCtx.beginPath();

        rawCtx.moveTo(
            L,
            yy
        );

        rawCtx.lineTo(
            w-R,
            yy
        );

        rawCtx.stroke();


        rawCtx.fillText(
            val.toFixed(2)+'°',
            3,
            yy+4
        );

    }


    for(let i=0;i<=4;i++) {

        const xx =
        L+pw*i/4;

        const sample =
        Math.round(
            1+(samples.length-1)*i/4
        );


        rawCtx.beginPath();

        rawCtx.moveTo(
            xx,
            T
        );

        rawCtx.lineTo(
            xx,
            T+ph
        );

        rawCtx.stroke();


        rawCtx.fillText(
            String(sample),
            xx-10,
            h-12
        );

    }


    rawCtx.beginPath();

    rawCtx.strokeStyle =
    '#2878d0';

    rawCtx.lineWidth = 2;


    samples.forEach(
        (v,i) => {

            if(i===0)

                rawCtx.moveTo(
                    x(i),
                    y(v)
                );

            else

                rawCtx.lineTo(
                    x(i),
                    y(v)
                );

        }
    );


    rawCtx.stroke();


    rawCtx.fillStyle =
    '#2878d0';


    samples.forEach(
        (v,i) => {

            rawCtx.beginPath();

            rawCtx.arc(
                x(i),
                y(v),
                1.8,
                0,
                2*Math.PI
            );

            rawCtx.fill();

        }
    );

}


// =====================================================
// CARREGAR OS DADOS DAS 200 AMOSTRAS
// =====================================================

async function carregarGraficos() {

    try {

        const resposta =
        await fetch(
            '/rawdata',
            {cache:'no-store'}
        );


        if(!resposta.ok)
            return;


        const dados =
        await resposta.json();


        if(
            dados.done &&
            dados.samples.length === 200
        ) {

            drawRawChart(
                dados.samples
            );


            drawComparisonChart({

                raw:
                dados.series.raw,

                avg10:
                dados.series.avg10,

                avg20:
                dados.series.avg20,

                avg30:
                dados.series.avg30,

                med:
                dados.series.med,

                ema:
                dados.series.ema

            });


            document.getElementById(
                'rawChartStatus'
            ).textContent =
            'Coleta concluída. 200 amostras brutas exibidas.';

        }

    }

    catch(erro) {

        console.error(
            'Erro ao carregar gráficos:',
            erro
        );

    }

}


window.addEventListener(
    'resize',
    carregarGraficos
);


carregarGraficos();


setInterval(
    carregarGraficos,
    1000
);

</script>

</body>

</html>

)rawliteral";


// =====================================================
// FUNCAO DE CALCULO DA MEDIANA
// =====================================================

float calculateMedian() {

    float temp[MED_SIZE];


    for(int i=0;i<medCount;i++) {

        temp[i] =
        medBuffer[i];

    }


    // Ordenacao por insercao

    for(int i=1;i<medCount;i++) {

        float key =
        temp[i];

        int j = i-1;


        while(
            j>=0 &&
            temp[j]>key
        ) {

            temp[j+1] =
            temp[j];

            j--;

        }


        temp[j+1] =
        key;

    }


    if(medCount == 0)
        return rawAngle;


    if(medCount % 2 == 1)

        return temp[
            medCount/2
        ];


    return (
        temp[medCount/2-1] +
        temp[medCount/2]
    ) / 2.0;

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

    if(count == size) {

        sum -=
        buffer[index];

    }

    else {

        count++;

    }


    buffer[index] =
    value;

    sum +=
    value;


    index =
    (index+1)%size;


    return sum/count;

}


// =====================================================
// AQUISICAO E FILTRAGEM
// =====================================================

void sampleSensor() {

    sensors_event_t accel;
    sensors_event_t gyro;
    sensors_event_t temp;


    mpu.getEvent(
        &accel,
        &gyro,
        &temp
    );


    // =================================================
    // CORRECAO DOS OFFSETS
    // =================================================

    float accelXCorrigido =
        accel.acceleration.x
        - OFFSET_AX;


    float accelYCorrigido =
        accel.acceleration.y
        - OFFSET_AY;


    float accelZCorrigido =
        accel.acceleration.z
        - OFFSET_AZ;


    float gyroXCorrigido =
        gyro.gyro.x
        - OFFSET_GX;


    float gyroYCorrigido =
        gyro.gyro.y
        - OFFSET_GY;


    float gyroZCorrigido =
        gyro.gyro.z
        - OFFSET_GZ;


    // Evita warnings do compilador
    (void)accelYCorrigido;
    (void)gyroXCorrigido;
    (void)gyroYCorrigido;
    (void)gyroZCorrigido;


    // =================================================
    // CALCULO DO ANGULO
    // =================================================

    rawAngle =
        atan2(
            accelXCorrigido,
            accelZCorrigido
        )
        * 180.0 / PI;


    // =================================================
    // MEDIA MOVEL - 10
    // =================================================

    movingAverage10 =
        calculateMovingAverage(
            rawAngle,
            ma10Buffer,
            MA10_SIZE,
            ma10Index,
            ma10Count,
            ma10Sum
        );


    // =================================================
    // MEDIA MOVEL - 20
    // =================================================

    movingAverage20 =
        calculateMovingAverage(
            rawAngle,
            ma20Buffer,
            MA20_SIZE,
            ma20Index,
            ma20Count,
            ma20Sum
        );


    // =================================================
    // MEDIA MOVEL - 30
    // =================================================

    movingAverage30 =
        calculateMovingAverage(
            rawAngle,
            ma30Buffer,
            MA30_SIZE,
            ma30Index,
            ma30Count,
            ma30Sum
        );


    // =================================================
    // MEDIANA
    // =================================================

    medBuffer[medIndex] =
        rawAngle;


    medIndex =
        (medIndex+1)%MED_SIZE;


    if(medCount < MED_SIZE)
        medCount++;


    medianAngle =
        calculateMedian();


    // =================================================
    // EMA
    // =================================================

    if(!emaInitialized) {

        emaAngle =
        rawAngle;

        emaInitialized =
        true;

    }

    else {

        emaAngle =
            EMA_ALPHA * rawAngle
            +
            (1.0-EMA_ALPHA)
            * emaAngle;

    }


    // =================================================
    // COLETA DAS 200 AMOSTRAS
    // =================================================

    if(
        !coletaConcluida &&
        contadorAmostras < TOTAL_AMOSTRAS
    ) {

        amostrasRaw[
            contadorAmostras
        ] =
        rawAngle;


        amostrasMedia10[
            contadorAmostras
        ] =
        movingAverage10;


        amostrasMedia20[
            contadorAmostras
        ] =
        movingAverage20;


        amostrasMedia30[
            contadorAmostras
        ] =
        movingAverage30;


        amostrasMediana[
            contadorAmostras
        ] =
        medianAngle;


        amostrasEMA[
            contadorAmostras
        ] =
        emaAngle;


        contadorAmostras++;


        // =================================================
        // FINAL DA COLETA
        // =================================================

        if(
            contadorAmostras >=
            TOTAL_AMOSTRAS
        ) {

            calcularEstatisticas(
                amostrasRaw,
                mediaRaw,
                desvioRaw
            );


            calcularEstatisticas(
                amostrasMedia10,
                mediaMovel10,
                desvioMovel10
            );


            calcularEstatisticas(
                amostrasMedia20,
                mediaMovel20,
                desvioMovel20
            );


            calcularEstatisticas(
                amostrasMedia30,
                mediaMovel30,
                desvioMovel30
            );


            calcularEstatisticas(
                amostrasMediana,
                mediaMediana,
                desvioMediana
            );


            calcularEstatisticas(
                amostrasEMA,
                mediaEMA,
                desvioEMA
            );


            coletaConcluida =
            true;


            Serial.println();
            Serial.println(
                "======================================"
            );

            Serial.println(
                "COLETA DE 200 AMOSTRAS CONCLUIDA"
            );

            Serial.println(
                "======================================"
            );


            Serial.printf(
                "Bruto       : media = %.3f | desvio = %.3f\n",
                mediaRaw,
                desvioRaw
            );


            Serial.printf(
                "Media 10    : media = %.3f | desvio = %.3f\n",
                mediaMovel10,
                desvioMovel10
            );


            Serial.printf(
                "Media 20    : media = %.3f | desvio = %.3f\n",
                mediaMovel20,
                desvioMovel20
            );


            Serial.printf(
                "Media 30    : media = %.3f | desvio = %.3f\n",
                mediaMovel30,
                desvioMovel30
            );


            Serial.printf(
                "Mediana 9   : media = %.3f | desvio = %.3f\n",
                mediaMediana,
                desvioMediana
            );


            Serial.printf(
                "EMA         : media = %.3f | desvio = %.3f\n",
                mediaEMA,
                desvioEMA
            );


            Serial.println(
                "======================================"
            );

        }

    }

}


// =====================================================
// CALCULO DAS ESTATISTICAS
// =====================================================

void calcularEstatisticas(
    float dados[],
    float &media,
    float &desvio
) {

    float soma = 0.0;


    for(
        int i=0;
        i<TOTAL_AMOSTRAS;
        i++
    ) {

        soma +=
        dados[i];

    }


    media =
    soma / TOTAL_AMOSTRAS;


    float somaQuadrados =
    0.0;


    for(
        int i=0;
        i<TOTAL_AMOSTRAS;
        i++
    ) {

        float diferenca =
        dados[i] - media;


        somaQuadrados +=
        diferenca * diferenca;

    }


    // Desvio-padrao populacional

    desvio =
    sqrt(
        somaQuadrados /
        TOTAL_AMOSTRAS
    );

}


// =====================================================
// ENDPOINT /DATA
// =====================================================

void handleData() {

    String json =
    "{";


    json +=
    "\"raw\":" +
    String(rawAngle,3) +
    ",";


    json +=
    "\"avg10\":" +
    String(movingAverage10,3) +
    ",";


    json +=
    "\"avg20\":" +
    String(movingAverage20,3) +
    ",";


    json +=
    "\"avg30\":" +
    String(movingAverage30,3) +
    ",";


    json +=
    "\"med\":" +
    String(medianAngle,3) +
    ",";


    json +=
    "\"ema\":" +
    String(emaAngle,3) +
    ",";


    // Quantidade de amostras

    json +=
    "\"count\":" +
    String(contadorAmostras) +
    ",";


    json +=
    "\"done\":" +
    String(
        coletaConcluida
        ? "true"
        : "false"
    ) +
    ",";


    // Bruto

    json +=
    "\"meanRaw\":" +
    String(mediaRaw,3) +
    ",";


    json +=
    "\"stdRaw\":" +
    String(desvioRaw,3) +
    ",";


    // Media 10

    json +=
    "\"meanAvg10\":" +
    String(mediaMovel10,3) +
    ",";


    json +=
    "\"stdAvg10\":" +
    String(desvioMovel10,3) +
    ",";


    // Media 20

    json +=
    "\"meanAvg20\":" +
    String(mediaMovel20,3) +
    ",";


    json +=
    "\"stdAvg20\":" +
    String(desvioMovel20,3) +
    ",";


    // Media 30

    json +=
    "\"meanAvg30\":" +
    String(mediaMovel30,3) +
    ",";


    json +=
    "\"stdAvg30\":" +
    String(desvioMovel30,3) +
    ",";


    // Mediana

    json +=
    "\"meanMed\":" +
    String(mediaMediana,3) +
    ",";


    json +=
    "\"stdMed\":" +
    String(desvioMediana,3) +
    ",";


    // EMA

    json +=
    "\"meanEMA\":" +
    String(mediaEMA,3) +
    ",";


    json +=
    "\"stdEMA\":" +
    String(desvioEMA,3);


    json +=
    "}";


    server.send(
        200,
        "application/json",
        json
    );

}


// =====================================================
// ENDPOINT /RAWDATA
// =====================================================

void handleRawData() {

    String json =
    "{";


    json +=
    "\"done\":";

    json +=
    (
        coletaConcluida
        ? "true"
        : "false"
    );

    json +=
    ",";


    // ================================================
    // AMOSTRAS BRUTAS
    // ================================================

    json +=
    "\"samples\":[";


    for(
        int i=0;
        i<TOTAL_AMOSTRAS;
        i++
    ) {

        if(i>0)
            json += ",";


        json +=
        String(
            amostrasRaw[i],
            3
        );

    }


    json +=
    "],";


    // ================================================
    // SERIES
    // ================================================

    json +=
    "\"series\":{";


    // Bruto

    json +=
    "\"raw\":[";


    for(
        int i=0;
        i<TOTAL_AMOSTRAS;
        i++
    ) {

        if(i>0)
            json += ",";


        json +=
        String(
            amostrasRaw[i],
            3
        );

    }


    json +=
    "],";


    // Media 10

    json +=
    "\"avg10\":[";


    for(
        int i=0;
        i<TOTAL_AMOSTRAS;
        i++
    ) {

        if(i>0)
            json += ",";


        json +=
        String(
            amostrasMedia10[i],
            3
        );

    }


    json +=
    "],";


    // Media 20

    json +=
    "\"avg20\":[";


    for(
        int i=0;
        i<TOTAL_AMOSTRAS;
        i++
    ) {

        if(i>0)
            json += ",";


        json +=
        String(
            amostrasMedia20[i],
            3
        );

    }


    json +=
    "],";


    // Media 30

    json +=
    "\"avg30\":[";


    for(
        int i=0;
        i<TOTAL_AMOSTRAS;
        i++
    ) {

        if(i>0)
            json += ",";


        json +=
        String(
            amostrasMedia30[i],
            3
        );

    }


    json +=
    "],";


    // Mediana

    json +=
    "\"med\":[";


    for(
        int i=0;
        i<TOTAL_AMOSTRAS;
        i++
    ) {

        if(i>0)
            json += ",";


        json +=
        String(
            amostrasMediana[i],
            3
        );

    }


    json +=
    "],";


    // EMA

    json +=
    "\"ema\":[";


    for(
        int i=0;
        i<TOTAL_AMOSTRAS;
        i++
    ) {

        if(i>0)
            json += ",";


        json +=
        String(
            amostrasEMA[i],
            3
        );

    }


    json +=
    "]";


    json +=
    "}";


    json +=
    "}";


    server.send(
        200,
        "application/json",
        json
    );

}


// =====================================================
// SETUP
// =====================================================

void setup() {

    Serial.begin(115200);


    // ================================================
    // I2C
    // ================================================

    Wire.begin(
        SDA_PIN,
        SCL_PIN
    );


    Serial.println();
    Serial.println(
        "======================================"
    );

    Serial.println(
        "MPU6050 - LABORATORIO"
    );

    Serial.println(
        "======================================"
    );


    Serial.println(
        "Inicializando I2C..."
    );


    Serial.println(
        "Inicializando MPU6050..."
    );


    // ================================================
    // MPU6050
    // ================================================

    if(!mpu.begin()) {

        Serial.println(
            "ERRO: MPU6050 nao encontrado!"
        );


        while(true) {

            delay(1000);

        }

    }


    Serial.println(
        "MPU6050 encontrado!"
    );


    // ================================================
    // CONFIGURACAO DO SENSOR
    // ================================================

    mpu.setAccelerometerRange(
        MPU6050_RANGE_2_G
    );


    mpu.setGyroRange(
        MPU6050_RANGE_250_DEG
    );


    mpu.setFilterBandwidth(
        MPU6050_BAND_21_HZ
    );


    // ================================================
    // INFORMACOES DA CALIBRACAO
    // ================================================

    Serial.println();
    Serial.println(
        "Offsets de calibracao aplicados:"
    );


    Serial.printf(
        "AX = %.6f m/s2\n",
        OFFSET_AX
    );

    Serial.printf(
        "AY = %.6f m/s2\n",
        OFFSET_AY
    );

    Serial.printf(
        "AZ = %.6f m/s2\n",
        OFFSET_AZ
    );


    Serial.printf(
        "GX = %.6f rad/s\n",
        OFFSET_GX
    );

    Serial.printf(
        "GY = %.6f rad/s\n",
        OFFSET_GY
    );

    Serial.printf(
        "GZ = %.6f rad/s\n",
        OFFSET_GZ
    );


    Serial.println();


    // ================================================
    // WIFI
    // ================================================

    WiFi.mode(
        WIFI_AP
    );


    WiFi.softAP(
        AP_SSID,
        AP_PASSWORD
    );


    Serial.println(
        "Rede Wi-Fi criada!"
    );


    Serial.print(
        "Nome: "
    );

    Serial.println(
        AP_SSID
    );


    Serial.print(
        "Senha: "
    );

    Serial.println(
        AP_PASSWORD
    );


    Serial.print(
        "Acesse: http://"
    );

    Serial.println(
        WiFi.softAPIP()
    );


    // ================================================
    // SERVIDOR WEB
    // ================================================

    server.on(
        "/",
        HTTP_GET,
        []() {

            server.send_P(
                200,
                "text/html; charset=utf-8",
                webpage
            );

        }
    );


    server.on(
        "/data",
        handleData
    );


    server.on(
        "/rawdata",
        handleRawData
    );


    server.begin();


    Serial.println(
        "Servidor web iniciado."
    );


    Serial.println();
    Serial.println(
        "Sensor pronto para coleta."
    );

}


// =====================================================
// LOOP
// =====================================================

void loop() {

    server.handleClient();


    unsigned long now =
    micros();


    if(
        (unsigned long)
        (now-lastSampleUs)
        >= SAMPLE_INTERVAL_US
    ) {

        lastSampleUs =
        now;


        sampleSensor();

    }

}