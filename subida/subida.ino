// PENDULO DE FURUTA - v16: COMECA PARADO EMBAIXO, SOBE SOZINHO E EQUILIBRA
// Como usar: haste PENDURADA PARA BAIXO E PARADA -> aperte reset -> afaste as maos.
// Depois de 3 s o codigo define "isto aqui e embaixo" (inclinacao = -180),
// da um arranque para iniciar o balanco e empurra com forca maxima ate subir.
//
// COMANDOS (Monitor Serial, 115200): letra + numero + Enter
//   r  = RE-ZERA (com a haste parada embaixo) e comeca a subir sem apertar reset
//   x  = PARA O MOTOR
//   f255 FORCA_SUBIDA  g255 FORCA_MEDIA  e255 FORCA_FINAL  k200 FORCA_KICK
//   z90 ZONA_EMPURRAO  p60 KP  d1.5 KD  m60 FORCA_MINIMA  t10 TEMPO_MAXIMO

// ---------- SENTIDO ----------
int   SENTIDO        = -1;
// ---------- SUBIDA ----------
int   FORCA_SUBIDA   = 255;
int   FORCA_MEDIA    = 255;
int   FORCA_FINAL    = 255;    // se passar do ponto em cima, baixe: e200
int   FORCA_KICK     = 255;    // arranque quando a haste esta parada embaixo
float ZONA_EMPURRAO  = 90.0;
float TEMPO_MAXIMO   = 10.0;   // s (curto para proteger motor e L298N)
// ---------- EQUILIBRIO ----------
float KP             = 60.0;
float KD             = 1.5;
int   FORCA_MINIMA   = 60;
float ANGULO_PEGA    = 20.0;
float VEL_PEGA       = 300.0;  // graus/s maximos para o equilibrio assumir
float ANGULO_SOLTA   = 40.0;
// --------------------------------

const int PINO_A = 2, PINO_B = 3;
const int ENA = 9, IN1 = 7, IN2 = 8;
const long CONTAGENS_VOLTA = 2400;
const float GRAUS_POR_CONTAGEM = 360.0 / CONTAGENS_VOLTA;
const unsigned long PERIODO_US = 5000;   // 200 Hz
const float DT = PERIODO_US / 1000000.0;

volatile long contagem = 0;
long contagemAnterior = 0;
float velFiltrada = 0, velAnterior = 0;
float pico = 0, picoParcial = 0;
float tempoSemEquilibrio = 0;
float tKick = 0;
int ladoKick = 1;
int direcao = 1;
bool equilibrando = false, parado = false;
unsigned long proximo = 0, ultimoPrint = 0;

void lerA() { if (digitalRead(PINO_A) == digitalRead(PINO_B)) contagem--; else contagem++; }
void lerB() { if (digitalRead(PINO_A) == digitalRead(PINO_B)) contagem++; else contagem--; }

void motor(int comando) {
  comando = constrain(comando, -255, 255);
  if (comando == 0) {
    analogWrite(ENA, 0);
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
    return;
  }
  digitalWrite(IN1, comando > 0 ? HIGH : LOW);
  digitalWrite(IN2, comando > 0 ? LOW : HIGH);
  analogWrite(ENA, abs(comando));
}

// define a posicao atual como "pendurada embaixo" e reinicia a subida
void zeraEmbaixo() {
  motor(0);
  noInterrupts();
  contagem = 0;
  interrupts();
  contagemAnterior = 0;
  velFiltrada = 0; velAnterior = 0;
  pico = 0; picoParcial = 0;
  tempoSemEquilibrio = 0;
  tKick = 0; ladoKick = 1; direcao = 1;
  equilibrando = false;
  parado = false;
}

void lerComando() {
  if (!Serial.available()) return;
  char letra = Serial.read();
  if (letra == 'x') { parado = true; motor(0); Serial.println(">>> PARADO. Digite r (haste parada embaixo) ou reset."); return; }
  if (letra == 'r') { zeraEmbaixo(); Serial.println(">>> Zerado embaixo. Subindo..."); return; }
  if (strchr("fgekzpdmt", letra)) {
    float v = Serial.parseFloat();
    if (letra == 'f') FORCA_SUBIDA = constrain((int)v, 0, 255);
    if (letra == 'g') FORCA_MEDIA  = constrain((int)v, 0, 255);
    if (letra == 'e') FORCA_FINAL  = constrain((int)v, 0, 255);
    if (letra == 'k') FORCA_KICK   = constrain((int)v, 0, 255);
    if (letra == 'z') ZONA_EMPURRAO = v;
    if (letra == 'p') KP = v;
    if (letra == 'd') KD = v;
    if (letra == 'm') FORCA_MINIMA = (int)v;
    if (letra == 't' && v > 1) TEMPO_MAXIMO = v;
    Serial.print(">>> SUBIDA="); Serial.print(FORCA_SUBIDA);
    Serial.print(" MEDIA="); Serial.print(FORCA_MEDIA);
    Serial.print(" FINAL="); Serial.print(FORCA_FINAL);
    Serial.print(" KICK="); Serial.print(FORCA_KICK);
    Serial.print(" ZONA="); Serial.print(ZONA_EMPURRAO, 0);
    Serial.print(" KP="); Serial.print(KP, 1);
    Serial.print(" KD="); Serial.print(KD, 1);
    Serial.print(" MIN="); Serial.print(FORCA_MINIMA);
    Serial.print(" TEMPO="); Serial.println(TEMPO_MAXIMO, 0);
  }
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(50);
  pinMode(PINO_A, INPUT_PULLUP);
  pinMode(PINO_B, INPUT_PULLUP);
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  motor(0);
  attachInterrupt(digitalPinToInterrupt(PINO_A), lerA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PINO_B), lerB, CHANGE);

  Serial.println("Deixe a haste PENDURADA PARA BAIXO e PARADA...");
  delay(3000);
  zeraEmbaixo();
  Serial.println("Zerado: aqui = embaixo (inclinacao -180). Subindo! (x para parar)");
  proximo = micros() + PERIODO_US;
}

void loop() {
  if ((long)(micros() - proximo) < 0) return;
  proximo += PERIODO_US;

  noInterrupts();
  long c = contagem;
  interrupts();

  float vel = (c - contagemAnterior) * GRAUS_POR_CONTAGEM / DT;
  contagemAnterior = c;
  velFiltrada = 0.7 * velFiltrada + 0.3 * vel;

  long m = c % CONTAGENS_VOLTA;
  if (m < 0) m += CONTAGENS_VOLTA;
  float erro = m * GRAUS_POR_CONTAGEM - 180.0;   // 0 = em pe, +-180 = embaixo
  float doFundo = 180.0 - abs(erro);             // 0 = embaixo, 180 = em pe

  if (doFundo > picoParcial) picoParcial = doFundo;
  if ((velFiltrada > 0) != (velAnterior > 0)) {
    pico = picoParcial;
    picoParcial = doFundo;
  }
  velAnterior = velFiltrada;

  if (velFiltrada > 5.0) direcao = 1;
  else if (velFiltrada < -5.0) direcao = -1;

  int comando = 0;

  if (parado) {
    comando = 0;
  } else if (equilibrando) {
    if (abs(erro) > ANGULO_SOLTA) {
      equilibrando = false;            // caiu: volta a subir
      tempoSemEquilibrio = 0;
      tKick = 0;
    } else {
      float u = KP * erro + KD * velFiltrada;
      if (u > 0.5) u += FORCA_MINIMA;
      else if (u < -0.5) u -= FORCA_MINIMA;
      else u = 0;
      u = constrain(u, -255.0, 255.0);
      comando = SENTIDO * (int)u;
    }
  } else {
    // ----- SUBIDA -----
    tempoSemEquilibrio += DT;
    if (abs(erro) < ANGULO_PEGA && abs(velFiltrada) < VEL_PEGA) {
      equilibrando = true;
      tempoSemEquilibrio = 0;
      Serial.println(">>> CAPTURADO. Equilibrando.");
    } else if (tempoSemEquilibrio > TEMPO_MAXIMO) {
      parado = true;
      motor(0);
      Serial.println("Tempo esgotado. Motor desligado. Deixe esfriar; r ou reset.");
    } else if (doFundo < ZONA_EMPURRAO) {
      if (abs(velFiltrada) < 8.0 && doFundo < 25.0) {
        // haste parada embaixo: arranque curto, alternando o lado, para iniciar o balanco
        tKick += DT;
        if (tKick < 0.15) comando = SENTIDO * FORCA_KICK * ladoKick;
        else if (tKick > 0.7) { tKick = 0; ladoKick = -ladoKick; }
      } else {
        tKick = 0;
        int forca = FORCA_SUBIDA;
        if (pico > 100) forca = FORCA_MEDIA;
        if (pico > 150) forca = FORCA_FINAL;
        if (pico > 172) forca = 0;
        comando = SENTIDO * forca * direcao;
      }
    }
  }
  motor(comando);

  lerComando();

  if (millis() - ultimoPrint > 250) {
    ultimoPrint = millis();
    Serial.print(parado ? "PARADO  " : (equilibrando ? "EQUILIBRIO  " : "SUBIDA  "));
    Serial.print("altura do balanco: ");
    Serial.print(pico, 0);
    Serial.print("  inclinacao: ");
    Serial.print(erro, 1);
    Serial.print("  forca: ");
    Serial.println(comando);
  }
}