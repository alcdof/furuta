// PENDULO DE FURUTA - MODO "FICAR EMBAIXO" (anti-balanço)
// Uso: haste PARADA EMBAIXO -> reset -> afaste as mãos -> dê empurrões.
// COMANDOS (115200, Nova linha): letra + número + Enter
//   x = para motor   r = re-zera (haste parada embaixo)
//   d2.0 GANHO (amortecimento)   p0.5 GANHO_POS   m60 FORCA_MINIMA
//   s1 / s-1 SENTIDO   l30 LIMITE_FORCA (0-255)

int   SENTIDO      = -1;     // se a oscilação AUMENTAR em vez de diminuir, mande s1
float GANHO        = 2.0;    // amortecimento (sobre a velocidade, graus/s)
float GANHO_POS    = 0.5;    // puxa para o centro (embaixo)
int   FORCA_MINIMA = 60;     // vence o atrito/zona morta do motor
int   LIMITE_FORCA = 200;    // teto de força (0-255)
float ZONA_MORTA   = 15.0;    // graus: dentro disso e quase parado, motor desligado
float VEL_MORTA    = 60.0;    // graus/s
float ANGULO_FALHA = 180;  // se passar disso, algo deu errado: para

const int PINO_A = 2, PINO_B = 3;
const int ENA = 9, IN1 = 7, IN2 = 8;
const long CONTAGENS_VOLTA = 2400;
const float GRAUS_POR_CONTAGEM = 360.0 / CONTAGENS_VOLTA;
const unsigned long PERIODO_US = 5000;   // 200 Hz
const float DT = PERIODO_US / 1000000.0;

volatile long contagem = 0;
long contagemAnterior = 0;
float velFiltrada = 0;
bool parado = false;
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

void zeraEmbaixo() {
  motor(0);
  noInterrupts(); contagem = 0; interrupts();
  contagemAnterior = 0;
  velFiltrada = 0;
  parado = false;
}

void lerComando() {
  if (!Serial.available()) return;
  char letra = Serial.read();
  if (letra == 'x') { parado = true; motor(0); Serial.println(">>> PARADO. r para reiniciar."); return; }
  if (letra == 'r') { zeraEmbaixo(); Serial.println(">>> Zerado embaixo."); return; }
  if (letra != 0 && strchr("dpmsl", letra)) {
    float v = Serial.parseFloat();
    if (letra == 'd') GANHO = v;
    if (letra == 'p') GANHO_POS = v;
    if (letra == 'm') FORCA_MINIMA = constrain((int)v, 0, 255);
    if (letra == 's') SENTIDO = (v < 0) ? -1 : 1;
    if (letra == 'l') LIMITE_FORCA = constrain((int)v, 0, 255);
    if (letra == 'z') ZONA_MORTA = v;
    if (letra == 'v') VEL_MORTA = v;
    Serial.print(">>> GANHO="); Serial.print(GANHO, 2);
    Serial.print(" POS="); Serial.print(GANHO_POS, 2);
    Serial.print(" MIN="); Serial.print(FORCA_MINIMA);
    Serial.print(" SENTIDO="); Serial.print(SENTIDO);
    Serial.print(" LIMITE="); Serial.println(LIMITE_FORCA);
  }
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(50);
  pinMode(PINO_A, INPUT_PULLUP);
  pinMode(PINO_B, INPUT_PULLUP);
  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  motor(0);
  attachInterrupt(digitalPinToInterrupt(PINO_A), lerA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PINO_B), lerB, CHANGE);
  Serial.println("Deixe a haste PARADA EMBAIXO...");
  delay(3000);
  zeraEmbaixo();
  Serial.println("Pronto. Dê empurrões na haste. (x para parar)");
  proximo = micros() + PERIODO_US;
}

void loop() {
  if ((long)(micros() - proximo) < 0) return;
  proximo += PERIODO_US;

  noInterrupts(); long c = contagem; interrupts();

  float vel = (c - contagemAnterior) * GRAUS_POR_CONTAGEM / DT;
  contagemAnterior = c;
  velFiltrada = 0.8 * velFiltrada + 0.2 * vel;

  // desvio em relação a EMBAIXO: 0 = embaixo, +-180 = em pé
  long m = c % CONTAGENS_VOLTA;
  if (m < 0) m += CONTAGENS_VOLTA;
  float desvio = m * GRAUS_POR_CONTAGEM;
  if (desvio > 180.0) desvio -= 360.0;

  int comando = 0;

  if (!parado) {
    if (abs(desvio) > ANGULO_FALHA) {
      parado = true;
      Serial.println(">>> Passou do limite (oscilação crescendo ou encoder errado). PARADO. Tente s1 ou s-1.");
    } else if (abs(desvio) < ZONA_MORTA && abs(velFiltrada) < VEL_MORTA) {
      comando = 0;   // já está quieto embaixo
    } else {
      float u = GANHO * velFiltrada + GANHO_POS * desvio;
      if (u > 0.5) u += FORCA_MINIMA;
      else if (u < -0.5) u -= FORCA_MINIMA;
      else u = 0;
      u = constrain(u, -LIMITE_FORCA, LIMITE_FORCA);
      comando = SENTIDO * (int)u;
    }
  }
  motor(comando);

  lerComando();

  if (millis() - ultimoPrint > 250) {
    ultimoPrint = millis();
    Serial.print(parado ? "PARADO  " : "AMORTECENDO  ");
    Serial.print("desvio: "); Serial.print(desvio, 1);
    Serial.print("  vel: "); Serial.print(velFiltrada, 0);
    Serial.print("  forca: "); Serial.println(comando);
  }
}