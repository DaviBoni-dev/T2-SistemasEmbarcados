
// /*
//  * ============================================================
//  *  Controlador de reservatório - código do ESP32-CAM
//  * ============================================================
//  *  Função: ponte entre a interface web e o Arduino Nano/Uno (ATmega328P).
//  *
//  *  - Serve a página web (guardada abaixo, em PAGINA_HTML)
//  *  - GET /dados  -> devolve em JSON os valores recebidos do Arduino
//  *  - GET /set    -> recebe novos valores (Kp, Ki, Kd, nível) e repassa ao Arduino
//  *  - GET /servo  -> envia comando do guincho da mangueira (U, D ou 0) ao Arduino
//  *
//  *  Placa na IDE Arduino: "AI Thinker ESP32-CAM"
//  *  Bibliotecas: todas já vêm com o pacote "esp32" (WiFi, WebServer, ESPmDNS).
//  *
//  *  Ligação ESP32-CAM <-> ATmega328P (UART física):
//  *      ESP32-CAM GPIO14 (RX)  <-  Arduino D1 / PD1 (TX) *via divisor de tensão*
//  *      ESP32-CAM GPIO15 (TX)  ->  Arduino D0 / PD0 (RX)
//  *      GND com GND (obrigatório)
//  *
//  *  Protocolo serial (texto, uma mensagem por linha, terminada em '\n'):
//  *      Arduino -> ESP : D,kp,ki,kd,nivel,setpoint,pwm
//  *      ESP -> Arduino : K,kp,ki,kd      (novas constantes)
//  *      ESP -> Arduino : SP,valor        (novo nível desejado, em cm)
//  *      ESP -> Arduino : SV,U | SV,D | SV,0  (elevar, abaixar ou parar mangueira)
//  * ============================================================
//  */

// #include <WiFi.h>
// #include <WebServer.h>
// #include <ESPmDNS.h>

// // ===================== CONFIGURAÇÕES =====================

// // Rede Wi-Fi da sua casa/escola (o ESP tenta conectar nela primeiro)
// const char* WIFI_SSID  = "iPhone";
// const char* WIFI_SENHA = "12345678";

// // Se não conseguir conectar, o ESP cria a própria rede (endereço 192.168.4.1)
// const char* AP_SSID  = "Reservatorio";
// const char* AP_SENHA = "12345678";       // mínimo de 8 caracteres

// const uint32_t WIFI_TIMEOUT_MS = 15000;  // tempo máximo tentando conectar

// // Comunicação com o Arduino
// #define PINO_RX_ARDUINO  14
// #define PINO_TX_ARDUINO  15
// #define BAUD_ARDUINO     9600            // deve ser igual ao do Arduino

// // Limites usados para validar o que chega da interface
// const float ALTURA_MAX_CM = 30.0;        // use o mesmo valor do HTML (CFG.ALTURA_MAX_CM)
// const float K_MAX_ABS     = 10000.0;

// // Se o Arduino ficar esse tempo sem enviar dados, a interface mostra "sem conexão"
// const uint32_t TIMEOUT_ARDUINO_MS = 3000;

// // ===================== VARIÁVEIS GLOBAIS =====================

// WebServer      server(80);
// HardwareSerial SerialArduino(1);

// struct Telemetria {
//   float    kp, ki, kd;
//   float    nivel, setpoint, pwm;
//   uint32_t ultimaMs;   // quando chegou o último pacote
//   bool     valido;     // já chegou pelo menos um pacote?
// };
// Telemetria tel = {0, 0, 0, 0, 0, 0, 0, false};

// char     bufferRx[96];
// uint8_t  indiceRx = 0;

// // ===================== PÁGINA WEB =====================

// const char PAGINA_HTML[] PROGMEM = R"rawliteral(
// <!DOCTYPE html>
// <html lang="pt-BR">
// <head>
// <meta charset="UTF-8">
// <meta name="viewport" content="width=device-width, initial-scale=1">
// <title>Controlador de reservatório</title>
// <style>
//   :root {
//     --fundo: #e8eef1;
//     --painel: #f7fafb;
//     --tinta: #12303b;
//     --tinta-suave: #5a7380;
//     --linha: #c5d3da;
//     --agua: #1f7fb8;
//     --agua-clara: #7fc0e3;
//     --meta: #d9482b;
//     --bomba: #c98a0b;
//     --ok: #2e8b57;
//     --erro: #b3261e;
//   }
//   * { box-sizing: border-box; }
//   body {
//     margin: 0;
//     background: var(--fundo);
//     color: var(--tinta);
//     font-family: "Segoe UI", system-ui, -apple-system, Roboto, Arial, sans-serif;
//     line-height: 1.45;
//   }
//   .num { font-variant-numeric: tabular-nums; }
//   header {
//     display: flex; align-items: center; justify-content: space-between;
//     gap: 12px; padding: 18px clamp(16px, 4vw, 40px);
//     border-bottom: 1px solid var(--linha);
//   }
//   h1 { font-size: 1.25rem; margin: 0; font-weight: 700; letter-spacing: .01em; }
//   .status { display: flex; align-items: center; gap: 8px; font-size: .9rem; color: var(--tinta-suave); }
//   .status i { width: 10px; height: 10px; border-radius: 50%; background: var(--erro); display: inline-block; }
//   .status.on i { background: var(--ok); }

//   main {
//     display: grid; gap: 20px;
//     grid-template-columns: minmax(280px, 380px) 1fr;
//     padding: clamp(16px, 4vw, 40px);
//     max-width: 1100px; margin: 0 auto;
//   }
//   @media (max-width: 760px) { main { grid-template-columns: 1fr; } }

//   section {
//     background: var(--painel);
//     border: 1px solid var(--linha);
//     border-radius: 10px;
//     padding: 18px;
//   }
//   h2 { font-size: 1rem; margin: 0 0 14px; font-weight: 700; }

//   /* Tanque */
//   .tanque-area { grid-row: span 2; }
//   .tanque-wrap { display: flex; gap: 16px; align-items: stretch; }
//   .escala {
//     display: flex; flex-direction: column; justify-content: space-between;
//     font-size: .75rem; color: var(--tinta-suave); text-align: right; padding: 2px 0;
//   }
//   .tanque {
//     position: relative; flex: 1; height: 340px;
//     border: 3px solid var(--tinta); border-top-width: 0;
//     border-radius: 0 0 14px 14px; background: #fff; overflow: hidden;
//   }
//   .agua {
//     position: absolute; left: 0; right: 0; bottom: 0; height: 0%;
//     background: linear-gradient(var(--agua-clara), var(--agua));
//     transition: height .8s ease;
//   }
//   .agua::before {
//     content: ""; position: absolute; left: 0; right: 0; top: 0; height: 3px;
//     background: rgba(255,255,255,.7);
//   }
//   .meta-linha {
//     position: absolute; left: 0; right: 0; bottom: 0;
//     border-top: 2px dashed var(--meta);
//     transition: bottom .5s ease;
//   }
//   .meta-linha span {
//     position: absolute; right: 6px; top: -22px;
//     background: var(--meta); color: #fff; font-size: .72rem;
//     padding: 1px 7px; border-radius: 4px; font-weight: 600;
//   }
//   .leituras { display: grid; grid-template-columns: 1fr 1fr 1fr; gap: 10px; margin-top: 16px; }
//   .leitura small { display: block; color: var(--tinta-suave); font-size: .78rem; }
//   .leitura b { font-size: 1.5rem; font-weight: 700; }
//   .leitura.agua-v b { color: var(--agua); }
//   .leitura.meta-v b { color: var(--meta); }
//   .leitura b em { font-size: .85rem; font-style: normal; font-weight: 500; color: var(--tinta-suave); }

//   /* Formulários */
//   .campos { display: grid; gap: 12px; grid-template-columns: repeat(3, 1fr); }
//   @media (max-width: 460px) { .campos { grid-template-columns: 1fr; } }
//   .campo label { display: block; font-weight: 600; margin-bottom: 4px; }
//   .campo .atual { font-size: .8rem; color: var(--tinta-suave); margin-bottom: 6px; }
//   .campo .atual b { color: var(--tinta); }
//   input[type=number] {
//     width: 100%; font: inherit; padding: 8px 10px;
//     border: 1px solid var(--linha); border-radius: 6px; background: #fff; color: var(--tinta);
//   }
//   input[type=number]:focus-visible, button:focus-visible {
//     outline: 3px solid var(--agua-clara); outline-offset: 1px;
//   }
//   .linha-acao { display: flex; align-items: center; gap: 12px; margin-top: 14px; flex-wrap: wrap; }
//   button {
//     font: inherit; font-weight: 600; cursor: pointer;
//     background: var(--tinta); color: #fff; border: 0; border-radius: 6px; padding: 9px 16px;
//   }
//   button:hover { background: #1d4757; }
//   button:disabled { opacity: .5; cursor: not-allowed; }
//   button.btn-parar { background: var(--erro); }
//   button.btn-parar:hover { background: #8c1d18; }
//   .servo-acoes { display: flex; gap: 10px; flex-wrap: wrap; }
//   .servo-acoes button { flex: 1; min-width: 120px; }
//   .msg { font-size: .88rem; color: var(--tinta-suave); }
//   .msg.ok { color: var(--ok); }
//   .msg.erro { color: var(--erro); }
//   .nivel-campo { display: flex; gap: 12px; align-items: flex-end; flex-wrap: wrap; }
//   .nivel-campo .campo { flex: 1; min-width: 160px; }

//   /* PWM */
//   .pwm-topo { display: flex; justify-content: space-between; align-items: baseline; margin-bottom: 8px; }
//   .pwm-topo b { font-size: 1.5rem; color: var(--bomba); }
//   .pwm-barra {
//     position: relative; height: 18px; background: #fff;
//     border: 1px solid var(--linha); border-radius: 9px; overflow: hidden;
//   }
//   .pwm-barra .preenche {
//     position: absolute; top: 0; bottom: 0; background: var(--bomba);
//     transition: left .4s ease, width .4s ease;
//   }
//   .pwm-barra .zero { position: absolute; left: 50%; top: 0; bottom: 0; width: 2px; background: var(--tinta); opacity: .5; }
//   .pwm-escala { display: flex; justify-content: space-between; font-size: .72rem; color: var(--tinta-suave); margin-top: 4px; }

//   /* Gráfico */
//   canvas { width: 100%; height: 200px; display: block; }
//   .legenda { display: flex; gap: 16px; font-size: .8rem; color: var(--tinta-suave); margin-top: 8px; }
//   .legenda i { display: inline-block; width: 18px; height: 0; border-top: 3px solid; vertical-align: middle; margin-right: 6px; }

//   .col-dir { display: grid; gap: 20px; align-content: start; }

//   @media (prefers-reduced-motion: reduce) {
//     .agua, .meta-linha, .pwm-barra .preenche { transition: none; }
//   }
// </style>
// </head>
// <body>

// <header>
//   <h1>Controlador de reservatório</h1>
//   <div class="status" id="status"><i></i><span id="statusTxt">Sem conexão com o ESP</span></div>
// </header>

// <main>
//   <!-- Tanque e leituras -->
//   <section class="tanque-area">
//     <h2>Tanque principal</h2>
//     <div class="tanque-wrap">
//       <div class="escala num" id="escala"></div>
//       <div class="tanque" id="tanque">
//         <div class="agua" id="agua"></div>
//         <div class="meta-linha" id="metaLinha"><span id="metaTag">meta</span></div>
//       </div>
//     </div>
//     <div class="leituras">
//       <div class="leitura agua-v"><small>Nível atual</small><b class="num" id="nivelAtual">--<em> cm</em></b></div>
//       <div class="leitura meta-v"><small>Nível desejado</small><b class="num" id="metaAtual">--<em> cm</em></b></div>
//       <div class="leitura"><small>Diferença</small><b class="num" id="erroAtual">--<em> cm</em></b></div>
//     </div>
//   </section>

//   <div class="col-dir">
//     <!-- Nível desejado -->
//     <section>
//       <h2>Nível desejado</h2>
//       <div class="nivel-campo">
//         <div class="campo">
//           <label for="inSp">Novo nível (cm)</label>
//           <input type="number" id="inSp" step="0.1" min="0" inputmode="decimal">
//         </div>
//         <button id="btnSp">Enviar nível</button>
//       </div>
//       <div class="linha-acao"><span class="msg" id="msgSp"></span></div>
//     </section>

//     <!-- Constantes -->
//     <section>
//       <h2>Constantes do controlador</h2>
//       <div class="campos">
//         <div class="campo">
//           <label for="inKp">Kp</label>
//           <div class="atual">No Arduino: <b class="num" id="atualKp">--</b></div>
//           <input type="number" id="inKp" step="any" inputmode="decimal">
//         </div>
//         <div class="campo">
//           <label for="inKi">Ki</label>
//           <div class="atual">No Arduino: <b class="num" id="atualKi">--</b></div>
//           <input type="number" id="inKi" step="any" inputmode="decimal">
//         </div>
//         <div class="campo">
//           <label for="inKd">Kd</label>
//           <div class="atual">No Arduino: <b class="num" id="atualKd">--</b></div>
//           <input type="number" id="inKd" step="any" inputmode="decimal">
//         </div>
//       </div>
//       <div class="linha-acao">
//         <button id="btnK">Enviar constantes</button>
//         <span class="msg" id="msgK"></span>
//       </div>
//     </section>

//     <!-- PWM -->
//     <section>
//       <h2>Bomba</h2>
//       <div class="pwm-topo">
//         <span id="pwmEstado">Sem dados</span>
//         <b class="num" id="pwmValor">--</b>
//       </div>
//       <div class="pwm-barra">
//         <div class="preenche" id="pwmBarra" style="left:50%;width:0"></div>
//         <div class="zero"></div>
//       </div>
//       <div class="pwm-escala num"><span>-255</span><span>0</span><span>255</span></div>
//     </section>

//     <!-- Mangueira / Servo -->
//     <section>
//       <h2>Mangueira de vazão (Perturbação)</h2>
//       <div class="servo-acoes">
//         <button id="btnSubir">&#8593; Elevar</button>
//         <button id="btnDescer">&#8595; Abaixar</button>
//         <button id="btnParar" class="btn-parar">&#9632; Parar</button>
//       </div>
//       <div class="linha-acao"><span class="msg" id="msgSv"></span></div>
//     </section>

//     <!-- Histórico -->
//     <section>
//       <h2>Histórico do nível</h2>
//       <canvas id="grafico"></canvas>
//       <div class="legenda">
//         <span><i style="border-color:var(--agua)"></i>Nível atual</span>
//         <span><i style="border-color:var(--meta);border-top-style:dashed"></i>Nível desejado</span>
//       </div>
//     </section>
//   </div>
// </main>

// <script>
// /* ============ CONFIGURAÇÃO ============ */
// const CFG = {
//   ALTURA_MAX_CM: 30,      // altura útil do tanque (escala do desenho)
//   INTERVALO_MS: 1000,     // de quanto em quanto tempo pedir dados ao ESP
//   PONTOS_GRAFICO: 120,    // quantos pontos guardar no histórico
//   URL_DADOS: "/dados",    // GET  -> {"kp":..,"ki":..,"kd":..,"nivel":..,"setpoint":..,"pwm":..}
//   URL_ENVIAR: "/set",     // GET  -> /set?kp=1.2&ki=0.3&kd=0.1&sp=15
//   URL_SERVO: "/servo",    // GET  -> /servo?cmd=U | D | 0
//   PWM_MAX: 255,
//   MODO_DEMO: location.protocol === "file:" || location.search.includes("demo")
// };

// /* ============ ELEMENTOS ============ */
// const $ = id => document.getElementById(id);
// const el = {
//   status: $("status"), statusTxt: $("statusTxt"),
//   agua: $("agua"), metaLinha: $("metaLinha"), metaTag: $("metaTag"), escala: $("escala"),
//   nivelAtual: $("nivelAtual"), metaAtual: $("metaAtual"), erroAtual: $("erroAtual"),
//   inSp: $("inSp"), inKp: $("inKp"), inKi: $("inKi"), inKd: $("inKd"),
//   atualKp: $("atualKp"), atualKi: $("atualKi"), atualKd: $("atualKd"),
//   btnSp: $("btnSp"), btnK: $("btnK"), msgSp: $("msgSp"), msgK: $("msgK"),
//   btnSubir: $("btnSubir"), btnDescer: $("btnDescer"), btnParar: $("btnParar"), msgSv: $("msgSv"),
//   pwmEstado: $("pwmEstado"), pwmValor: $("pwmValor"), pwmBarra: $("pwmBarra"),
//   grafico: $("grafico")
// };

// let ultimo = null;                 // último pacote de dados recebido
// let pendente = { k: null, sp: null }; // valores enviados aguardando confirmação do Arduino
// const dirty = { sp: false, kp: false, ki: false, kd: false };
// const historico = [];

// /* ============ ESCALA DO TANQUE ============ */
// (function montarEscala() {
//   const passos = 5;
//   let html = "";
//   for (let i = passos; i >= 0; i--) {
//     html += `<span>${Math.round(CFG.ALTURA_MAX_CM * i / passos)}</span>`;
//   }
//   el.escala.innerHTML = html;
// })();

// /* ============ COMUNICAÇÃO ============ */
// async function buscarDados() {
//   if (CFG.MODO_DEMO) return simularDados();
//   const r = await fetch(CFG.URL_DADOS, { cache: "no-store" });
//   if (!r.ok) throw new Error("HTTP " + r.status);
//   return r.json();
// }

// async function enviar(params) {
//   if (CFG.MODO_DEMO) { aplicarNaSimulacao(params); return; }
//   const qs = new URLSearchParams(params).toString();
//   const r = await fetch(CFG.URL_ENVIAR + "?" + qs, { cache: "no-store" });
//   if (!r.ok) throw new Error("HTTP " + r.status);
// }

// async function enviarServo(cmd, textoOk) {
//   if (cmd !== "0") {
//     el.btnSubir.disabled = true;
//     el.btnDescer.disabled = true;
//   }
//   try {
//     if (!CFG.MODO_DEMO) {
//       const r = await fetch(CFG.URL_SERVO + "?cmd=" + encodeURIComponent(cmd), { cache: "no-store" });
//       if (!r.ok) throw new Error("HTTP " + r.status);
//     }
//     mostrarMsg(el.msgSv, textoOk, "ok");
//   } catch (e) {
//     mostrarMsg(el.msgSv, "Falha ao enviar comando do servo. Verifique a conexão.", "erro");
//   } finally {
//     if (cmd !== "0") {
//       setTimeout(() => {
//         el.btnSubir.disabled = false;
//         el.btnDescer.disabled = false;
//       }, 450);
//     }
//   }
// }

// async function ciclo() {
//   try {
//     const d = await buscarDados();
//     ultimo = d;
//     definirStatus(true);
//     atualizarTela(d);
//   } catch (e) {
//     definirStatus(false);
//   }
// }

// function definirStatus(on) {
//   el.status.classList.toggle("on", on);
//   el.statusTxt.textContent = on
//     ? (CFG.MODO_DEMO ? "Modo demonstração (sem ESP)" : "Conectado ao ESP")
//     : "Sem conexão com o ESP";
// }

// /* ============ ATUALIZAÇÃO DA TELA ============ */
// const fmt = (v, c = 2) => Number(v).toFixed(c);
// const limitar = (v, a, b) => Math.min(b, Math.max(a, v));

// function atualizarTela(d) {
//   const pct = v => limitar(v / CFG.ALTURA_MAX_CM * 100, 0, 100);

//   // Tanque
//   el.agua.style.height = pct(d.nivel) + "%";
//   el.metaLinha.style.bottom = pct(d.setpoint) + "%";
//   el.metaTag.textContent = "meta " + fmt(d.setpoint, 1) + " cm";

//   // Leituras
//   el.nivelAtual.innerHTML = fmt(d.nivel, 1) + "<em> cm</em>";
//   el.metaAtual.innerHTML = fmt(d.setpoint, 1) + "<em> cm</em>";
//   const erro = d.setpoint - d.nivel;
//   el.erroAtual.innerHTML = (erro > 0 ? "+" : "") + fmt(erro, 1) + "<em> cm</em>";

//   // Constantes atuais (valores que o Arduino está usando)
//   el.atualKp.textContent = fmt(d.kp, 3);
//   el.atualKi.textContent = fmt(d.ki, 3);
//   el.atualKd.textContent = fmt(d.kd, 3);

//   // Preenche os campos na primeira leitura e enquanto o usuário não editou
//   preencherCampo("sp", el.inSp, d.setpoint, 1);
//   preencherCampo("kp", el.inKp, d.kp, 3);
//   preencherCampo("ki", el.inKi, d.ki, 3);
//   preencherCampo("kd", el.inKd, d.kd, 3);

//   confirmarEnvios(d);
//   atualizarPwm(d.pwm);

//   // Histórico
//   historico.push({ nivel: d.nivel, sp: d.setpoint });
//   if (historico.length > CFG.PONTOS_GRAFICO) historico.shift();
//   desenharGrafico();
// }

// function preencherCampo(chave, input, valor, casas) {
//   if (!dirty[chave] && document.activeElement !== input) {
//     input.value = fmt(valor, casas);
//   }
// }

// function atualizarPwm(pwm) {
//   const p = limitar(Number(pwm), -CFG.PWM_MAX, CFG.PWM_MAX);
//   const metade = Math.abs(p) / CFG.PWM_MAX * 50;
//   el.pwmBarra.style.width = metade + "%";
//   el.pwmBarra.style.left = (p >= 0 ? 50 : 50 - metade) + "%";
//   el.pwmValor.textContent = Math.round(p) + " (" + Math.round(Math.abs(p) / CFG.PWM_MAX * 100) + "%)";
//   el.pwmEstado.textContent = p > 0 ? "Enchendo o tanque" : p < 0 ? "Esvaziando o tanque" : "Bomba parada";
// }

// /* ============ ENVIO DE VALORES ============ */
// function mostrarMsg(elemento, texto, tipo) {
//   elemento.textContent = texto;
//   elemento.className = "msg" + (tipo ? " " + tipo : "");
// }

// ["sp", "kp", "ki", "kd"].forEach(chave => {
//   const input = { sp: el.inSp, kp: el.inKp, ki: el.inKi, kd: el.inKd }[chave];
//   input.addEventListener("input", () => { dirty[chave] = true; });
// });

// el.btnSp.addEventListener("click", async () => {
//   const sp = parseFloat(el.inSp.value);
//   if (isNaN(sp) || sp < 0 || sp > CFG.ALTURA_MAX_CM) {
//     mostrarMsg(el.msgSp, `Digite um nível entre 0 e ${CFG.ALTURA_MAX_CM} cm.`, "erro");
//     return;
//   }
//   el.btnSp.disabled = true;
//   try {
//     await enviar({ sp: sp });
//     pendente.sp = sp;
//     dirty.sp = false;
//     mostrarMsg(el.msgSp, "Enviado. Aguardando confirmação do Arduino...", "");
//   } catch (e) {
//     mostrarMsg(el.msgSp, "Não foi possível enviar. Verifique a conexão com o ESP.", "erro");
//   }
//   el.btnSp.disabled = false;
// });

// el.btnK.addEventListener("click", async () => {
//   const kp = parseFloat(el.inKp.value);
//   const ki = parseFloat(el.inKi.value);
//   const kd = parseFloat(el.inKd.value);
//   if ([kp, ki, kd].some(isNaN)) {
//     mostrarMsg(el.msgK, "Preencha Kp, Ki e Kd com números.", "erro");
//     return;
//   }
//   el.btnK.disabled = true;
//   try {
//     await enviar({ kp: kp, ki: ki, kd: kd });
//     pendente.k = { kp, ki, kd };
//     dirty.kp = dirty.ki = dirty.kd = false;
//     mostrarMsg(el.msgK, "Enviado. Aguardando confirmação do Arduino...", "");
//   } catch (e) {
//     mostrarMsg(el.msgK, "Não foi possível enviar. Verifique a conexão com o ESP.", "erro");
//   }
//   el.btnK.disabled = false;
// });

// el.btnSubir.addEventListener("click", () => enviarServo("U", "Passo enviado: elevando mangueira."));
// el.btnDescer.addEventListener("click", () => enviarServo("D", "Passo enviado: abaixando mangueira."));
// el.btnParar.addEventListener("click", () => enviarServo("0", "Parada imediata enviada."));

// // Confirma quando o Arduino devolve os mesmos valores que foram enviados
// function confirmarEnvios(d) {
//   const igual = (a, b) => Math.abs(a - b) < 0.0005;
//   if (pendente.sp !== null && igual(d.setpoint, pendente.sp)) {
//     mostrarMsg(el.msgSp, "Nível desejado aplicado.", "ok");
//     pendente.sp = null;
//   }
//   if (pendente.k && igual(d.kp, pendente.k.kp) && igual(d.ki, pendente.k.ki) && igual(d.kd, pendente.k.kd)) {
//     mostrarMsg(el.msgK, "Constantes aplicadas.", "ok");
//     pendente.k = null;
//   }
// }

// /* ============ GRÁFICO ============ */
// function desenharGrafico() {
//   const c = el.grafico;
//   const dpr = window.devicePixelRatio || 1;
//   const w = c.clientWidth, h = c.clientHeight;
//   c.width = w * dpr; c.height = h * dpr;
//   const g = c.getContext("2d");
//   g.scale(dpr, dpr);
//   g.clearRect(0, 0, w, h);

//   const m = { l: 34, r: 8, t: 8, b: 8 };
//   const iw = w - m.l - m.r, ih = h - m.t - m.b;
//   const y = v => m.t + ih - limitar(v / CFG.ALTURA_MAX_CM, 0, 1) * ih;

//   // grade
//   g.font = "11px sans-serif"; g.fillStyle = "#5a7380"; g.strokeStyle = "#c5d3da"; g.lineWidth = 1;
//   for (let i = 0; i <= 5; i++) {
//     const v = CFG.ALTURA_MAX_CM * i / 5;
//     g.beginPath(); g.moveTo(m.l, y(v)); g.lineTo(w - m.r, y(v)); g.stroke();
//     g.fillText(Math.round(v), 4, y(v) + 4);
//   }
//   if (historico.length < 2) return;

//   const x = i => m.l + i / (CFG.PONTOS_GRAFICO - 1) * iw;
//   const offset = CFG.PONTOS_GRAFICO - historico.length;

//   function linha(campo, cor, tracejada) {
//     g.beginPath();
//     g.setLineDash(tracejada ? [6, 4] : []);
//     g.strokeStyle = cor; g.lineWidth = 2;
//     historico.forEach((p, i) => {
//       const px = x(i + offset), py = y(p[campo]);
//       i === 0 ? g.moveTo(px, py) : g.lineTo(px, py);
//     });
//     g.stroke();
//     g.setLineDash([]);
//   }
//   linha("sp", "#d9482b", true);
//   linha("nivel", "#1f7fb8", false);
// }
// window.addEventListener("resize", desenharGrafico);

// /* ============ MODO DEMONSTRAÇÃO (só para testar no computador) ============ */
// const sim = { kp: 2.0, ki: 0.5, kd: 0.1, nivel: 5, setpoint: 15, pwm: 0 };
// function simularDados() {
//   const erro = sim.setpoint - sim.nivel;
//   sim.pwm = limitar(erro * sim.kp * 12, -255, 255);
//   sim.nivel = limitar(sim.nivel + sim.pwm / 255 * 0.8 + (Math.random() - 0.5) * 0.05, 0, CFG.ALTURA_MAX_CM);
//   return Promise.resolve({ ...sim });
// }
// function aplicarNaSimulacao(p) {
//   if (p.kp !== undefined) sim.kp = p.kp;
//   if (p.ki !== undefined) sim.ki = p.ki;
//   if (p.kd !== undefined) sim.kd = p.kd;
//   if (p.sp !== undefined) sim.setpoint = p.sp;
// }

// /* ============ INÍCIO ============ */
// ciclo();
// setInterval(ciclo, CFG.INTERVALO_MS);
// desenharGrafico();
// </script>
// </body>
// </html>
// )rawliteral";

// // ===================== LEITURA DO ARDUINO =====================

// // Trata uma linha completa recebida. Formato: D,kp,ki,kd,nivel,setpoint,pwm
// void processarLinha(char* linha) {
//   if (linha[0] != 'D' || linha[1] != ',') return;   // ignora mensagens desconhecidas

//   float valores[6];
//   uint8_t n = 0;
//   char* contexto;
//   char* token = strtok_r(linha + 2, ",", &contexto);
//   while (token != NULL && n < 6) {
//     valores[n++] = atof(token);
//     token = strtok_r(NULL, ",", &contexto);
//   }
//   if (n != 6) return;                               // pacote incompleto: descarta

//   tel.kp       = valores[0];
//   tel.ki       = valores[1];
//   tel.kd       = valores[2];
//   tel.nivel    = valores[3];
//   tel.setpoint = valores[4];
//   tel.pwm      = valores[5];
//   tel.ultimaMs = millis();
//   tel.valido   = true;
// }

// // Lê a serial sem travar o programa, montando uma linha por vez
// void lerArduino() {
//   while (SerialArduino.available()) {
//     char c = (char)SerialArduino.read();
//     if (c == '\n') {
//       bufferRx[indiceRx] = '\0';
//       processarLinha(bufferRx);
//       indiceRx = 0;
//     } else if (c != '\r') {
//       if (indiceRx < sizeof(bufferRx) - 1) {
//         bufferRx[indiceRx++] = c;
//       } else {
//         indiceRx = 0;                               // linha grande demais: recomeça
//       }
//     }
//   }
// }

// // ===================== ROTAS DO SERVIDOR =====================

// void handleRaiz() {
//   server.sendHeader("Cache-Control", "no-store");
//   server.send_P(200, "text/html; charset=utf-8", PAGINA_HTML);
// }

// // GET /dados
// void handleDados() {
//   server.sendHeader("Cache-Control", "no-store");

//   bool arduinoVivo = tel.valido && (millis() - tel.ultimaMs <= TIMEOUT_ARDUINO_MS);
//   if (!arduinoVivo) {
//     server.send(503, "application/json", "{\"erro\":\"sem dados do Arduino\"}");
//     return;
//   }

//   char json[160];
//   snprintf(json, sizeof(json),
//            "{\"kp\":%.4f,\"ki\":%.4f,\"kd\":%.4f,\"nivel\":%.2f,\"setpoint\":%.2f,\"pwm\":%.0f}",
//            tel.kp, tel.ki, tel.kd, tel.nivel, tel.setpoint, tel.pwm);
//   server.send(200, "application/json", json);
// }

// // Lê um argumento numérico da URL. Devolve false se não existir ou for inválido.
// bool lerArgFloat(const char* nome, float& saida) {
//   if (!server.hasArg(nome)) return false;
//   String s = server.arg(nome);
//   s.trim();
//   if (s.length() == 0) return false;
//   char* fim;
//   double v = strtod(s.c_str(), &fim);
//   if (*fim != '\0' || !isfinite(v)) return false;
//   saida = (float)v;
//   return true;
// }

// // GET /set?kp=..&ki=..&kd=..   e/ou   /set?sp=..
// void handleSet() {
//   server.sendHeader("Cache-Control", "no-store");

//   bool pediuK  = server.hasArg("kp") || server.hasArg("ki") || server.hasArg("kd");
//   bool pediuSp = server.hasArg("sp");

//   if (!pediuK && !pediuSp) {
//     server.send(400, "text/plain", "Nenhum parametro informado");
//     return;
//   }

//   float kp, ki, kd, sp;

//   if (pediuK) {
//     // As três constantes precisam vir juntas e ser válidas
//     if (!lerArgFloat("kp", kp) || !lerArgFloat("ki", ki) || !lerArgFloat("kd", kd) ||
//         fabsf(kp) > K_MAX_ABS || fabsf(ki) > K_MAX_ABS || fabsf(kd) > K_MAX_ABS) {
//       server.send(400, "text/plain", "Kp, Ki e Kd invalidos");
//       return;
//     }
//   }
//   if (pediuSp) {
//     if (!lerArgFloat("sp", sp) || sp < 0.0f || sp > ALTURA_MAX_CM) {
//       server.send(400, "text/plain", "Nivel invalido");
//       return;
//     }
//   }

//   // Tudo validado: envia ao Arduino
//   if (pediuK)  SerialArduino.printf("K,%.4f,%.4f,%.4f\n", kp, ki, kd);
//   if (pediuSp) SerialArduino.printf("SP,%.2f\n", sp);

//   server.send(200, "text/plain", "OK");
// }

// // GET /servo?cmd=U | D | 0
// void handleServo() {
//   server.sendHeader("Cache-Control", "no-store");

//   if (!server.hasArg("cmd")) {
//     server.send(400, "text/plain", "Comando ausente");
//     return;
//   }

//   String cmd = server.arg("cmd");
//   cmd.trim();

//   if (cmd == "U" || cmd == "D" || cmd == "0") {
//     SerialArduino.printf("SV,%s\n", cmd.c_str());
//     server.send(200, "text/plain", "OK");
//   } else {
//     server.send(400, "text/plain", "Comando invalido");
//   }
// }

// void handleNaoEncontrado() {
//   server.send(404, "text/plain", "Nao encontrado");
// }

// // ===================== WI-FI =====================

// void conectarWiFi() {
//   Serial.printf("Conectando em %s", WIFI_SSID);
//   WiFi.mode(WIFI_STA);
//   WiFi.begin(WIFI_SSID, WIFI_SENHA);

//   uint32_t inicio = millis();
//   while (WiFi.status() != WL_CONNECTED && millis() - inicio < WIFI_TIMEOUT_MS) {
//     delay(300);
//     Serial.print(".");
//   }

//   if (WiFi.status() == WL_CONNECTED) {
//     Serial.printf("\nConectado! Acesse: http://%s\n", WiFi.localIP().toString().c_str());
//   } else {
//     Serial.println("\nSem rede. Criando ponto de acesso proprio...");
//     WiFi.mode(WIFI_AP);
//     WiFi.softAP(AP_SSID, AP_SENHA);
//     Serial.printf("Rede: %s | Acesse: http://%s\n", AP_SSID, WiFi.softAPIP().toString().c_str());
//   }
// }

// // ===================== SETUP E LOOP =====================

// void setup() {
//   Serial.begin(115200);   // só para mensagens de depuração no computador
//   SerialArduino.begin(BAUD_ARDUINO, SERIAL_8N1, PINO_RX_ARDUINO, PINO_TX_ARDUINO);

//   conectarWiFi();

//   if (MDNS.begin("reservatorio")) {
//     Serial.println("Tambem disponivel em: http://reservatorio.local");
//   }

//   server.on("/", HTTP_GET, handleRaiz);
//   server.on("/dados", HTTP_GET, handleDados);
//   server.on("/set", HTTP_GET, handleSet);
//   server.on("/servo", HTTP_GET, handleServo);
//   server.onNotFound(handleNaoEncontrado);
//   server.begin();
// }

// void loop() {
//   server.handleClient();
//   lerArduino();

//   // Se a rede cair, tenta reconectar sem reiniciar
//   static uint32_t ultimaChecagem = 0;
//   if (WiFi.getMode() == WIFI_STA && millis() - ultimaChecagem > 10000) {
//     ultimaChecagem = millis();
//     if (WiFi.status() != WL_CONNECTED) {
//       Serial.println("Wi-Fi caiu. Reconectando...");
//       WiFi.disconnect();
//       WiFi.begin(WIFI_SSID, WIFI_SENHA);
//     }
//   }
// }






/*
 * ============================================================
 *  Controlador de reservatório - código do ESP32-CAM
 * ============================================================
 *  Função: ponte entre a interface web e o Arduino Nano/Uno (ATmega328P).
 *
 *  - Serve a página web em tela única (sem rolagem no desktop)
 *  - GET /dados  -> devolve em JSON os valores recebidos do Arduino + erro
 *  - GET /set    -> recebe novos valores (Kp, Ki, Kd, nível) e repassa ao Arduino
 *  - GET /servo  -> envia comando do guincho da mangueira (U, D ou 0) ao Arduino
 *
 *  Ligação ESP32-CAM <-> ATmega328P (UART física):
 *      ESP32-CAM GPIO14 (RX)  <-  Arduino D1 / PD1 (TX) *via divisor de tensão*
 *      ESP32-CAM GPIO15 (TX)  ->  Arduino D0 / PD0 (RX)
 *      GND com GND (obrigatório)
 * ============================================================
 */

#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>

// ===================== CONFIGURAÇÕES =====================

const char* WIFI_SSID  = "iPhone";
const char* WIFI_SENHA = "12345678";

const char* AP_SSID  = "Reservatorio";
const char* AP_SENHA = "12345678";

const uint32_t WIFI_TIMEOUT_MS = 15000;

#define PINO_RX_ARDUINO  14
#define PINO_TX_ARDUINO  15
#define BAUD_ARDUINO     9600

const float ALTURA_MAX_CM = 30.0;
const float K_MAX_ABS     = 10000.0;

const uint32_t TIMEOUT_ARDUINO_MS = 3000;

// ===================== VARIÁVEIS GLOBAIS =====================

WebServer      server(80);
HardwareSerial SerialArduino(1);

struct Telemetria {
  float    kp, ki, kd;
  float    nivel, setpoint, pwm;
  uint32_t ultimaMs;
  bool     valido;
};
Telemetria tel = {0, 0, 0, 0, 0, 0, 0, false};

char     bufferRx[96];
uint8_t  indiceRx = 0;

// ===================== PÁGINA WEB =====================

const char PAGINA_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="pt-BR">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Controlador de reservatório</title>
<style>
  :root {
    --fundo: #e8eef1;
    --painel: #f7fafb;
    --tinta: #12303b;
    --tinta-suave: #5a7380;
    --linha: #c5d3da;
    --agua: #1f7fb8;
    --agua-clara: #7fc0e3;
    --meta: #d9482b;
    --bomba: #c98a0b;
    --ok: #2e8b57;
    --erro: #b3261e;
  }
  * { box-sizing: border-box; }
  html, body { height: 100%; margin: 0; }
  body {
    display: flex; flex-direction: column;
    background: var(--fundo); color: var(--tinta);
    font-family: "Segoe UI", system-ui, -apple-system, Roboto, Arial, sans-serif;
    line-height: 1.3;
    overflow: hidden;
  }
  .num { font-variant-numeric: tabular-nums; }

  header {
    flex: 0 0 auto;
    display: flex; align-items: center; justify-content: space-between;
    gap: 12px; padding: 10px 20px;
    border-bottom: 1px solid var(--linha);
    background: var(--painel);
  }
  h1 { font-size: 1.1rem; margin: 0; font-weight: 700; }
  .status { display: flex; align-items: center; gap: 8px; font-size: .85rem; color: var(--tinta-suave); }
  .status i { width: 9px; height: 9px; border-radius: 50%; background: var(--erro); display: inline-block; }
  .status.on i { background: var(--ok); }

  main {
    flex: 1; min-height: 0;
    display: grid; gap: 12px;
    grid-template-columns: 310px 1fr;
    padding: 12px 20px;
    max-width: 1440px; width: 100%; margin: 0 auto;
  }

  section {
    background: var(--painel);
    border: 1px solid var(--linha);
    border-radius: 10px;
    padding: 12px 14px;
    display: flex; flex-direction: column;
    min-height: 0;
  }
  h2 { font-size: .92rem; margin: 0 0 8px; font-weight: 700; }

  /* Coluna Esquerda: Tanque */
  .tanque-area { height: 100%; }
  .tanque-wrap { flex: 1; min-height: 160px; display: flex; gap: 12px; align-items: stretch; }
  .escala {
    display: flex; flex-direction: column; justify-content: space-between;
    font-size: .72rem; color: var(--tinta-suave); text-align: right; padding: 2px 0;
  }
  .tanque {
    position: relative; flex: 1;
    border: 3px solid var(--tinta); border-top-width: 0;
    border-radius: 0 0 12px 12px; background: #fff; overflow: hidden;
  }
  .agua {
    position: absolute; left: 0; right: 0; bottom: 0; height: 0%;
    background: linear-gradient(var(--agua-clara), var(--agua));
    transition: height .6s ease;
  }
  .agua::before {
    content: ""; position: absolute; left: 0; right: 0; top: 0; height: 3px;
    background: rgba(255,255,255,.7);
  }
  .meta-linha {
    position: absolute; left: 0; right: 0; bottom: 0;
    border-top: 2px dashed var(--meta);
    transition: bottom .4s ease;
  }
  .meta-linha span {
    position: absolute; right: 6px; top: -20px;
    background: var(--meta); color: #fff; font-size: .7rem;
    padding: 1px 6px; border-radius: 4px; font-weight: 600;
  }
  .leituras {
    display: grid; grid-template-columns: repeat(3, 1fr); gap: 8px;
    margin-top: 12px; padding-top: 10px; border-top: 1px solid var(--linha);
  }
  .leitura small { display: block; color: var(--tinta-suave); font-size: .72rem; }
  .leitura b { font-size: 1.2rem; font-weight: 700; }
  .leitura.agua-v b { color: var(--agua); }
  .leitura.meta-v b { color: var(--meta); }
  .leitura.erro-ok b { color: var(--ok); }
  .leitura.erro-alto b { color: var(--erro); }
  .leitura b em { font-size: .75rem; font-style: normal; font-weight: 500; color: var(--tinta-suave); }

  /* Coluna Direita: Grade compacta */
  .col-dir {
    display: grid; gap: 12px;
    grid-template-rows: auto auto 1fr;
    min-height: 0;
  }
  .linha-dupla {
    display: grid; gap: 12px;
    grid-template-columns: 1fr 1fr;
  }

  /* Formulários */
  .campos { display: grid; gap: 8px; grid-template-columns: repeat(3, 1fr); }
  .campo label { display: block; font-weight: 600; font-size: .82rem; margin-bottom: 2px; }
  .campo .atual { font-size: .74rem; color: var(--tinta-suave); margin-bottom: 4px; }
  .campo .atual b { color: var(--tinta); }
  input[type=number] {
    width: 100%; font: inherit; font-size: .9rem; padding: 6px 8px;
    border: 1px solid var(--linha); border-radius: 6px; background: #fff; color: var(--tinta);
  }
  input[type=number]:focus-visible, button:focus-visible {
    outline: 2px solid var(--agua-clara); outline-offset: 1px;
  }
  .linha-acao { display: flex; align-items: center; gap: 10px; margin-top: 8px; min-height: 18px; }
  button {
    font: inherit; font-size: .86rem; font-weight: 600; cursor: pointer;
    background: var(--tinta); color: #fff; border: 0; border-radius: 6px; padding: 7px 12px;
    white-space: nowrap;
  }
  button:hover { background: #1d4757; }
  button:disabled { opacity: .5; cursor: not-allowed; }
  button.btn-parar { background: var(--erro); }
  button.btn-parar:hover { background: #8c1d18; }
  .servo-acoes { display: grid; grid-template-columns: 1fr 1fr 1fr; gap: 8px; }
  .msg { font-size: .78rem; color: var(--tinta-suave); }
  .msg.ok { color: var(--ok); }
  .msg.erro { color: var(--erro); }
  .nivel-campo { display: flex; gap: 8px; align-items: flex-end; }
  .nivel-campo .campo { flex: 1; }

  /* PWM */
  .pwm-wrap { flex: 1; display: flex; flex-direction: column; justify-content: center; }
  .pwm-topo { display: flex; justify-content: space-between; align-items: baseline; margin-bottom: 6px; font-size: .85rem; }
  .pwm-topo b { font-size: 1.25rem; color: var(--bomba); }
  .pwm-barra {
    position: relative; height: 16px; background: #fff;
    border: 1px solid var(--linha); border-radius: 8px; overflow: hidden;
  }
  .pwm-barra .preenche {
    position: absolute; top: 0; bottom: 0; background: var(--bomba);
    transition: left .4s ease, width .4s ease;
  }
  .pwm-barra .zero { position: absolute; left: 50%; top: 0; bottom: 0; width: 2px; background: var(--tinta); opacity: .5; }
  .pwm-escala { display: flex; justify-content: space-between; font-size: .7rem; color: var(--tinta-suave); margin-top: 3px; }

  /* Gráfico */
  .grafico-area { min-height: 0; }
  .grafico-topo { display: flex; justify-content: space-between; align-items: center; margin-bottom: 6px; }
  .grafico-topo h2 { margin: 0; }
  .legenda { display: flex; gap: 14px; font-size: .76rem; color: var(--tinta-suave); }
  .legenda i { display: inline-block; width: 16px; height: 0; border-top: 3px solid; vertical-align: middle; margin-right: 5px; }
  .canvas-wrap { flex: 1; min-height: 110px; position: relative; }
  canvas { position: absolute; inset: 0; width: 100%; height: 100%; display: block; }

  /* Mobile / telas estreitas voltam a rolar normalmente */
  @media (max-width: 900px) {
    body { height: auto; overflow: auto; }
    main { grid-template-columns: 1fr; }
    .linha-dupla { grid-template-columns: 1fr; }
    .tanque-wrap { min-height: 260px; }
    .canvas-wrap { min-height: 180px; }
  }
</style>
</head>
<body>

<header>
  <h1>Controlador de reservatório</h1>
  <div class="status" id="status"><i></i><span id="statusTxt">Sem conexão com o ESP</span></div>
</header>

<main>
  <!-- Coluna esquerda: Tanque + Leituras + Erro -->
  <section class="tanque-area">
    <h2>Tanque principal</h2>
    <div class="tanque-wrap">
      <div class="escala num" id="escala"></div>
      <div class="tanque" id="tanque">
        <div class="agua" id="agua"></div>
        <div class="meta-linha" id="metaLinha"><span id="metaTag">meta</span></div>
      </div>
    </div>
    <div class="leituras">
      <div class="leitura agua-v"><small>Nível atual</small><b class="num" id="nivelAtual">--<em> cm</em></b></div>
      <div class="leitura meta-v"><small>Setpoint</small><b class="num" id="metaAtual">--<em> cm</em></b></div>
      <div class="leitura" id="boxErro"><small>Erro (SP-N)</small><b class="num" id="erroAtual">--<em> cm</em></b></div>
    </div>
  </section>

  <!-- Coluna direita: Controles + Gráfico -->
  <div class="col-dir">
    <div class="linha-dupla">
      <!-- Setpoint -->
      <section>
        <h2>Nível desejado (Setpoint)</h2>
        <div class="nivel-campo">
          <div class="campo">
            <label for="inSp">Novo nível (cm)</label>
            <input type="number" id="inSp" step="0.1" min="0" inputmode="decimal">
          </div>
          <button id="btnSp">Enviar</button>
        </div>
        <div class="linha-acao"><span class="msg" id="msgSp"></span></div>
      </section>

      <!-- Mangueira / Servo -->
      <section>
        <h2>Mangueira de vazão (Perturbação)</h2>
        <div class="servo-acoes">
          <button id="btnSubir">&#8593; Elevar</button>
          <button id="btnDescer">&#8595; Abaixar</button>
          <button id="btnParar" class="btn-parar">&#9632; Parar</button>
        </div>
        <div class="linha-acao"><span class="msg" id="msgSv"></span></div>
      </section>
    </div>

    <div class="linha-dupla">
      <!-- Constantes PID -->
      <section>
        <h2>Constantes do controlador (PID)</h2>
        <div class="campos">
          <div class="campo">
            <label for="inKp">Kp</label>
            <div class="atual">Atual: <b class="num" id="atualKp">--</b></div>
            <input type="number" id="inKp" step="any" inputmode="decimal">
          </div>
          <div class="campo">
            <label for="inKi">Ki</label>
            <div class="atual">Atual: <b class="num" id="atualKi">--</b></div>
            <input type="number" id="inKi" step="any" inputmode="decimal">
          </div>
          <div class="campo">
            <label for="inKd">Kd</label>
            <div class="atual">Atual: <b class="num" id="atualKd">--</b></div>
            <input type="number" id="inKd" step="any" inputmode="decimal">
          </div>
        </div>
        <div class="linha-acao">
          <button id="btnK">Enviar PID</button>
          <span class="msg" id="msgK"></span>
        </div>
      </section>

      <!-- Bomba / PWM -->
      <section>
        <h2>Bomba (PWM)</h2>
        <div class="pwm-wrap">
          <div class="pwm-topo">
            <span id="pwmEstado">Sem dados</span>
            <b class="num" id="pwmValor">--</b>
          </div>
          <div class="pwm-barra">
            <div class="preenche" id="pwmBarra" style="left:50%;width:0"></div>
            <div class="zero"></div>
          </div>
          <div class="pwm-escala num"><span>-255</span><span>0</span><span>255</span></div>
        </div>
      </section>
    </div>

    <!-- Histórico -->
    <section class="grafico-area">
      <div class="grafico-topo">
        <h2>Histórico do nível</h2>
        <div class="legenda">
          <span><i style="border-color:var(--agua)"></i>Nível atual</span>
          <span><i style="border-color:var(--meta);border-top-style:dashed"></i>Setpoint</span>
        </div>
      </div>
      <div class="canvas-wrap">
        <canvas id="grafico"></canvas>
      </div>
    </section>
  </div>
</main>

<script>
const CFG = {
  ALTURA_MAX_CM: 30,
  INTERVALO_MS: 1000,
  PONTOS_GRAFICO: 120,
  URL_DADOS: "/dados",
  URL_ENVIAR: "/set",
  URL_SERVO: "/servo",
  PWM_MAX: 255,
  MODO_DEMO: location.protocol === "file:" || location.search.includes("demo")
};

const $ = id => document.getElementById(id);
const el = {
  status: $("status"), statusTxt: $("statusTxt"),
  agua: $("agua"), metaLinha: $("metaLinha"), metaTag: $("metaTag"), escala: $("escala"),
  nivelAtual: $("nivelAtual"), metaAtual: $("metaAtual"), erroAtual: $("erroAtual"), boxErro: $("boxErro"),
  inSp: $("inSp"), inKp: $("inKp"), inKi: $("inKi"), inKd: $("inKd"),
  atualKp: $("atualKp"), atualKi: $("atualKi"), atualKd: $("atualKd"),
  btnSp: $("btnSp"), btnK: $("btnK"), msgSp: $("msgSp"), msgK: $("msgK"),
  btnSubir: $("btnSubir"), btnDescer: $("btnDescer"), btnParar: $("btnParar"), msgSv: $("msgSv"),
  pwmEstado: $("pwmEstado"), pwmValor: $("pwmValor"), pwmBarra: $("pwmBarra"),
  grafico: $("grafico")
};

let pendente = { k: null, sp: null };
const dirty = { sp: false, kp: false, ki: false, kd: false };
const historico = [];

(function montarEscala() {
  const passos = 5;
  let html = "";
  for (let i = passos; i >= 0; i--) {
    html += `<span>${Math.round(CFG.ALTURA_MAX_CM * i / passos)}</span>`;
  }
  el.escala.innerHTML = html;
})();

async function buscarDados() {
  if (CFG.MODO_DEMO) return simularDados();
  const r = await fetch(CFG.URL_DADOS, { cache: "no-store" });
  if (!r.ok) throw new Error("HTTP " + r.status);
  return r.json();
}

async function enviar(params) {
  if (CFG.MODO_DEMO) { aplicarNaSimulacao(params); return; }
  const qs = new URLSearchParams(params).toString();
  const r = await fetch(CFG.URL_ENVIAR + "?" + qs, { cache: "no-store" });
  if (!r.ok) throw new Error("HTTP " + r.status);
}

async function enviarServo(cmd, textoOk) {
  if (cmd !== "0") {
    el.btnSubir.disabled = true;
    el.btnDescer.disabled = true;
  }
  try {
    if (!CFG.MODO_DEMO) {
      const r = await fetch(CFG.URL_SERVO + "?cmd=" + encodeURIComponent(cmd), { cache: "no-store" });
      if (!r.ok) throw new Error("HTTP " + r.status);
    }
    mostrarMsg(el.msgSv, textoOk, "ok");
  } catch (e) {
    mostrarMsg(el.msgSv, "Falha ao enviar comando.", "erro");
  } finally {
    if (cmd !== "0") {
      setTimeout(() => {
        el.btnSubir.disabled = false;
        el.btnDescer.disabled = false;
      }, 450);
    }
  }
}

async function ciclo() {
  try {
    const d = await buscarDados();
    definirStatus(true);
    atualizarTela(d);
  } catch (e) {
    definirStatus(false);
  }
}

function definirStatus(on) {
  el.status.classList.toggle("on", on);
  el.statusTxt.textContent = on
    ? (CFG.MODO_DEMO ? "Modo demonstração" : "Conectado ao ESP")
    : "Sem conexão com o ESP";
}

const fmt = (v, c = 2) => Number(v).toFixed(c);
const limitar = (v, a, b) => Math.min(b, Math.max(a, v));

function atualizarTela(d) {
  const pct = v => limitar(v / CFG.ALTURA_MAX_CM * 100, 0, 100);

  el.agua.style.height = pct(d.nivel) + "%";
  el.metaLinha.style.bottom = pct(d.setpoint) + "%";
  el.metaTag.textContent = "meta " + fmt(d.setpoint, 1) + " cm";

  el.nivelAtual.innerHTML = fmt(d.nivel, 1) + "<em> cm</em>";
  el.metaAtual.innerHTML = fmt(d.setpoint, 1) + "<em> cm</em>";

  const erro = (d.erro !== undefined) ? d.erro : (d.setpoint - d.nivel);
  el.erroAtual.innerHTML = (erro > 0 ? "+" : "") + fmt(erro, 1) + "<em> cm</em>";
  el.boxErro.classList.toggle("erro-ok", Math.abs(erro) <= 0.3);
  el.boxErro.classList.toggle("erro-alto", Math.abs(erro) > 1.0);

  el.atualKp.textContent = fmt(d.kp, 3);
  el.atualKi.textContent = fmt(d.ki, 3);
  el.atualKd.textContent = fmt(d.kd, 3);

  preencherCampo("sp", el.inSp, d.setpoint, 1);
  preencherCampo("kp", el.inKp, d.kp, 3);
  preencherCampo("ki", el.inKi, d.ki, 3);
  preencherCampo("kd", el.inKd, d.kd, 3);

  confirmarEnvios(d);
  atualizarPwm(d.pwm);

  historico.push({ nivel: d.nivel, sp: d.setpoint });
  if (historico.length > CFG.PONTOS_GRAFICO) historico.shift();
  desenharGrafico();
}

function preencherCampo(chave, input, valor, casas) {
  if (!dirty[chave] && document.activeElement !== input) {
    input.value = fmt(valor, casas);
  }
}

function atualizarPwm(pwm) {
  const p = limitar(Number(pwm), -CFG.PWM_MAX, CFG.PWM_MAX);
  const metade = Math.abs(p) / CFG.PWM_MAX * 50;
  el.pwmBarra.style.width = metade + "%";
  el.pwmBarra.style.left = (p >= 0 ? 50 : 50 - metade) + "%";
  el.pwmValor.textContent = Math.round(p) + " (" + Math.round(Math.abs(p) / CFG.PWM_MAX * 100) + "%)";
  el.pwmEstado.textContent = p > 0 ? "Enchendo o tanque" : p < 0 ? "Esvaziando" : "Bomba parada";
}

function mostrarMsg(elemento, texto, tipo) {
  elemento.textContent = texto;
  elemento.className = "msg" + (tipo ? " " + tipo : "");
}

["sp", "kp", "ki", "kd"].forEach(chave => {
  const input = { sp: el.inSp, kp: el.inKp, ki: el.inKi, kd: el.inKd }[chave];
  input.addEventListener("input", () => { dirty[chave] = true; });
});

el.btnSp.addEventListener("click", async () => {
  const sp = parseFloat(el.inSp.value);
  if (isNaN(sp) || sp < 0 || sp > CFG.ALTURA_MAX_CM) {
    mostrarMsg(el.msgSp, `Digite entre 0 e ${CFG.ALTURA_MAX_CM} cm.`, "erro");
    return;
  }
  el.btnSp.disabled = true;
  try {
    await enviar({ sp: sp });
    pendente.sp = sp;
    dirty.sp = false;
    mostrarMsg(el.msgSp, "Enviado. Aguardando Arduino...", "");
  } catch (e) {
    mostrarMsg(el.msgSp, "Falha ao enviar.", "erro");
  }
  el.btnSp.disabled = false;
});

el.btnK.addEventListener("click", async () => {
  const kp = parseFloat(el.inKp.value);
  const ki = parseFloat(el.inKi.value);
  const kd = parseFloat(el.inKd.value);
  if ([kp, ki, kd].some(isNaN)) {
    mostrarMsg(el.msgK, "Preencha Kp, Ki e Kd.", "erro");
    return;
  }
  el.btnK.disabled = true;
  try {
    await enviar({ kp: kp, ki: ki, kd: kd });
    pendente.k = { kp, ki, kd };
    dirty.kp = dirty.ki = dirty.kd = false;
    mostrarMsg(el.msgK, "Enviado. Aguardando Arduino...", "");
  } catch (e) {
    mostrarMsg(el.msgK, "Falha ao enviar.", "erro");
  }
  el.btnK.disabled = false;
});

el.btnSubir.addEventListener("click", () => enviarServo("U", "Elevando mangueira."));
el.btnDescer.addEventListener("click", () => enviarServo("D", "Abaixando mangueira."));
el.btnParar.addEventListener("click", () => enviarServo("0", "Parada imediata enviada."));

function confirmarEnvios(d) {
  const igual = (a, b) => Math.abs(a - b) < 0.0005;
  if (pendente.sp !== null && igual(d.setpoint, pendente.sp)) {
    mostrarMsg(el.msgSp, "Setpoint aplicado.", "ok");
    pendente.sp = null;
  }
  if (pendente.k && igual(d.kp, pendente.k.kp) && igual(d.ki, pendente.k.ki) && igual(d.kd, pendente.k.kd)) {
    mostrarMsg(el.msgK, "Constantes aplicadas.", "ok");
    pendente.k = null;
  }
}

function desenharGrafico() {
  const c = el.grafico;
  const dpr = window.devicePixelRatio || 1;
  const w = c.clientWidth, h = c.clientHeight;
  if (!w || !h) return;
  c.width = w * dpr; c.height = h * dpr;
  const g = c.getContext("2d");
  g.scale(dpr, dpr);
  g.clearRect(0, 0, w, h);

  const m = { l: 30, r: 8, t: 8, b: 8 };
  const iw = w - m.l - m.r, ih = h - m.t - m.b;
  const y = v => m.t + ih - limitar(v / CFG.ALTURA_MAX_CM, 0, 1) * ih;

  g.font = "11px sans-serif"; g.fillStyle = "#5a7380"; g.strokeStyle = "#c5d3da"; g.lineWidth = 1;
  for (let i = 0; i <= 5; i++) {
    const v = CFG.ALTURA_MAX_CM * i / 5;
    g.beginPath(); g.moveTo(m.l, y(v)); g.lineTo(w - m.r, y(v)); g.stroke();
    g.fillText(Math.round(v), 4, y(v) + 4);
  }
  if (historico.length < 2) return;

  const x = i => m.l + i / (CFG.PONTOS_GRAFICO - 1) * iw;
  const offset = CFG.PONTOS_GRAFICO - historico.length;

  function linha(campo, cor, tracejada) {
    g.beginPath();
    g.setLineDash(tracejada ? [6, 4] : []);
    g.strokeStyle = cor; g.lineWidth = 2;
    historico.forEach((p, i) => {
      const px = x(i + offset), py = y(p[campo]);
      i === 0 ? g.moveTo(px, py) : g.lineTo(px, py);
    });
    g.stroke();
    g.setLineDash([]);
  }
  linha("sp", "#d9482b", true);
  linha("nivel", "#1f7fb8", false);
}
window.addEventListener("resize", desenharGrafico);

const sim = { kp: 2.0, ki: 0.5, kd: 0.1, nivel: 5, setpoint: 15, pwm: 0 };
function simularDados() {
  const erro = sim.setpoint - sim.nivel;
  sim.pwm = limitar(erro * sim.kp * 12, -255, 255);
  sim.nivel = limitar(sim.nivel + sim.pwm / 255 * 0.8 + (Math.random() - 0.5) * 0.05, 0, CFG.ALTURA_MAX_CM);
  return Promise.resolve({ ...sim, erro: sim.setpoint - sim.nivel });
}
function aplicarNaSimulacao(p) {
  if (p.kp !== undefined) sim.kp = p.kp;
  if (p.ki !== undefined) sim.ki = p.ki;
  if (p.kd !== undefined) sim.kd = p.kd;
  if (p.sp !== undefined) sim.setpoint = p.sp;
}

ciclo();
setInterval(ciclo, CFG.INTERVALO_MS);
desenharGrafico();
</script>
</body>
</html>
)rawliteral";

// ===================== LEITURA DO ARDUINO =====================

void processarLinha(char* linha) {
  if (linha[0] != 'D' || linha[1] != ',') return;

  float valores[6];
  uint8_t n = 0;
  char* contexto;
  char* token = strtok_r(linha + 2, ",", &contexto);
  while (token != NULL && n < 6) {
    valores[n++] = atof(token);
    token = strtok_r(NULL, ",", &contexto);
  }
  if (n != 6) return;

  tel.kp       = valores[0];
  tel.ki       = valores[1];
  tel.kd       = valores[2];
  tel.nivel    = valores[3];
  tel.setpoint = valores[4];
  tel.pwm      = valores[5];
  tel.ultimaMs = millis();
  tel.valido   = true;
}

void lerArduino() {
  while (SerialArduino.available()) {
    char c = (char)SerialArduino.read();
    if (c == '\n') {
      bufferRx[indiceRx] = '\0';
      processarLinha(bufferRx);
      indiceRx = 0;
    } else if (c != '\r') {
      if (indiceRx < sizeof(bufferRx) - 1) {
        bufferRx[indiceRx++] = c;
      } else {
        indiceRx = 0;
      }
    }
  }
}

// ===================== ROTAS DO SERVIDOR =====================

void handleRaiz() {
  server.sendHeader("Cache-Control", "no-store");
  server.send_P(200, "text/html; charset=utf-8", PAGINA_HTML);
}

void handleDados() {
  server.sendHeader("Cache-Control", "no-store");

  bool arduinoVivo = tel.valido && (millis() - tel.ultimaMs <= TIMEOUT_ARDUINO_MS);
  if (!arduinoVivo) {
    server.send(503, "application/json", "{\"erro\":\"sem dados do Arduino\"}");
    return;
  }

  float erro = tel.setpoint - tel.nivel;
  char json[192];
  snprintf(json, sizeof(json),
           "{\"kp\":%.4f,\"ki\":%.4f,\"kd\":%.4f,\"nivel\":%.2f,\"setpoint\":%.2f,\"erro\":%.2f,\"pwm\":%.0f}",
           tel.kp, tel.ki, tel.kd, tel.nivel, tel.setpoint, erro, tel.pwm);
  server.send(200, "application/json", json);
}

bool lerArgFloat(const char* nome, float& saida) {
  if (!server.hasArg(nome)) return false;
  String s = server.arg(nome);
  s.trim();
  if (s.length() == 0) return false;
  char* fim;
  double v = strtod(s.c_str(), &fim);
  if (*fim != '\0' || !isfinite(v)) return false;
  saida = (float)v;
  return true;
}

void handleSet() {
  server.sendHeader("Cache-Control", "no-store");

  bool pediuK  = server.hasArg("kp") || server.hasArg("ki") || server.hasArg("kd");
  bool pediuSp = server.hasArg("sp");

  if (!pediuK && !pediuSp) {
    server.send(400, "text/plain", "Nenhum parametro informado");
    return;
  }

  float kp, ki, kd, sp;

  if (pediuK) {
    if (!lerArgFloat("kp", kp) || !lerArgFloat("ki", ki) || !lerArgFloat("kd", kd) ||
        fabsf(kp) > K_MAX_ABS || fabsf(ki) > K_MAX_ABS || fabsf(kd) > K_MAX_ABS) {
      server.send(400, "text/plain", "Kp, Ki e Kd invalidos");
      return;
    }
  }
  if (pediuSp) {
    if (!lerArgFloat("sp", sp) || sp < 0.0f || sp > ALTURA_MAX_CM) {
      server.send(400, "text/plain", "Nivel invalido");
      return;
    }
  }

  if (pediuK)  SerialArduino.printf("K,%.4f,%.4f,%.4f\n", kp, ki, kd);
  if (pediuSp) SerialArduino.printf("SP,%.2f\n", sp);

  server.send(200, "text/plain", "OK");
}

void handleServo() {
  server.sendHeader("Cache-Control", "no-store");

  if (!server.hasArg("cmd")) {
    server.send(400, "text/plain", "Comando ausente");
    return;
  }

  String cmd = server.arg("cmd");
  cmd.trim();

  if (cmd == "U" || cmd == "D" || cmd == "0") {
    SerialArduino.printf("SV,%s\n", cmd.c_str());
    server.send(200, "text/plain", "OK");
  } else {
    server.send(400, "text/plain", "Comando invalido");
  }
}

void handleNaoEncontrado() {
  server.send(404, "text/plain", "Nao encontrado");
}

// ===================== WI-FI =====================

void conectarWiFi() {
  Serial.printf("Conectando em %s", WIFI_SSID);
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_SENHA);

  uint32_t inicio = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - inicio < WIFI_TIMEOUT_MS) {
    delay(300);
    Serial.print(".");
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("\nConectado! Acesse: http://%s\n", WiFi.localIP().toString().c_str());
  } else {
    Serial.println("\nSem rede. Criando ponto de acesso proprio...");
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_SENHA);
    Serial.printf("Rede: %s | Acesse: http://%s\n", AP_SSID, WiFi.softAPIP().toString().c_str());
  }
}

// ===================== SETUP E LOOP =====================

void setup() {
  Serial.begin(115200);
  SerialArduino.begin(BAUD_ARDUINO, SERIAL_8N1, PINO_RX_ARDUINO, PINO_TX_ARDUINO);

  conectarWiFi();

  if (MDNS.begin("reservatorio")) {
    Serial.println("Tambem disponivel em: http://reservatorio.local");
  }

  server.on("/", HTTP_GET, handleRaiz);
  server.on("/dados", HTTP_GET, handleDados);
  server.on("/set", HTTP_GET, handleSet);
  server.on("/servo", HTTP_GET, handleServo);
  server.onNotFound(handleNaoEncontrado);
  server.begin();
}

void loop() {
  server.handleClient();
  lerArduino();

  static uint32_t ultimaChecagem = 0;
  if (WiFi.getMode() == WIFI_STA && millis() - ultimaChecagem > 10000) {
    ultimaChecagem = millis();
    if (WiFi.status() != WL_CONNECTED) {
      Serial.println("Wi-Fi caiu. Reconectando...");
      WiFi.disconnect();
      WiFi.begin(WIFI_SSID, WIFI_SENHA);
    }
  }
}