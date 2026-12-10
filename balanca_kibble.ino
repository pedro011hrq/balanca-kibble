/*
  Balança de Kibble didática (1 bobina) — firmware para Arduino UNO
  Física III — versão com 2× CA3140 + L298N (ver projeto-balanca.md)

  Pinos:
    A0  canal U (CA3140 nº 1, ganho 21, repouso ~2,5 V)
    A1  canal I (CA3140 nº 2, ganho 21, shunt 1 ohm)
    A2  potenciômetro (modo manual)
    A4/A5  I2C: MPU6050 (0x68) + LCD 1602 com PCF8574 (0x27 ou 0x3F, detectado sozinho)
    D9  IN1 do L298N (PWM Timer1, 10 bits, 15,6 kHz)
    D8  IN2 do L298N (sempre LOW)
    D7  LED "EQ"
    D2  botão 1 (marca a medida no serial)
    D3  botão 2 (tara)

  Não precisa de nenhuma biblioteca extra: o LCD e o MPU6050 são lidos direto pelo Wire.
  Serial: 115200 baud, fim de linha "Nova linha" (ou "Ambos").

  Comandos (digitar no Monitor Serial):
    ?        ajuda
    e        mostra a configuração e as calibrações
    r        monitor cru (A0, A1, A2 em volts, ângulo, giroscópio) — para depurar o hardware
    b        viés: roda PARADA, chaves em V, PWM 0. Mede o repouso de U, I e do giroscópio
    d        MODO V: calibração. Girar a roda à mão. Imprime  t_ms  U_mV  v_mm/s
    a        inverte o sinal de v (se as colunas de U e v andarem ao contrário)
    s        para tudo (PWM 0). No modo V, calcula e guarda o BL
    k 5.652  define o BL na mão (V·s/m)
    z        guarda o ângulo atual como posição de equilíbrio (roda sem massa, PWM 0, parada)
    f        MODO F com controle automático (PID) segurando a roda no ângulo do "z"
    m        MODO F manual: o potenciômetro (A2) controla o PWM
    p 300    MODO F com PWM fixo (0 a 1023, limitado a PWM_MAX). "p 0" zera
    t        tara elétrica: guarda a corrente atual como zero (use em equilíbrio, sem massa)
    i        inverte o sentido do PID (se no "f" a roda fugir em vez de voltar)
    kp 8000 / ki 3000 / kd 4000   ajusta o PID
    c 1.012  fator de calibração do canal I (corrente do multímetro / corrente do Arduino)
  BL, viés, ângulo de equilíbrio, tara, sentidos e PID ficam salvos na EEPROM.
*/

#include <Wire.h>
#include <EEPROM.h>
#include <math.h>

// ================== AJUSTES (conferir antes de gravar) ==================
const float VCC      = 5.00;    // 5V REAL do Arduino, medido com multímetro (LCD ligado)
const float R_BRACO  = 0.200;   // raio efetivo: eixo até o fio de suspensão da bobina (m)
const float G_U      = 21.0;    // ganho do canal U (1 + 20k/1k). Ganho 41 se trocar o Rg
const float G_I      = 21.0;    // ganho do canal I (16 se Rf = 15k)
const float R_SHUNT  = 1.0;     // shunt (ohm)
const float G_LOCAL  = 9.785;   // gravidade local (m/s²) — usar o valor da sua cidade
const uint16_t PWM_MAX = 900;   // limite do PWM (de 1023)
const uint8_t EIXO_GIRO = 2;    // eixo do MPU6050 paralelo ao eixo da roda: 0=X, 1=Y, 2=Z
const float V_MIN    = 0.002;   // modo V: só usa pontos com |v| > 2 mm/s no ajuste do BL

// Equilíbrio (modo F)
const float TOL_ANG   = 0.0035; // rad (~0,2°) em torno do ângulo do "z"
const float TOL_OMEGA = 0.010;  // rad/s: roda praticamente parada
const uint16_t T_EQ_MS = 800;   // tempo dentro da tolerância para acender o EQ

// ================== PINOS ==================
const uint8_t PIN_U = A0, PIN_I = A1, PIN_POT = A2;
const uint8_t PIN_PWM = 9, PIN_IN2 = 8, PIN_LED = 7, PIN_BT1 = 2, PIN_BT2 = 3;
const uint8_t MPU_ADDR = 0x68;

// ================== DADOS SALVOS NA EEPROM ==================
struct Config {
  uint32_t magic;
  float BL;         // V·s/m
  float U0;         // tensão em A0 em repouso (V)
  float I0;         // tensão em A1 com PWM 0 (V)
  float gyroBias;   // contagens do giroscópio em repouso
  float angRef;     // ângulo de equilíbrio (rad)
  float Itara;      // corrente de tara (A)
  float kp, ki, kd;
  float calI;       // fator de calibração do canal I
  int8_t sinalV;    // +1 / -1
  int8_t sinalPID;  // +1 / -1
};
const uint32_t MAGIC = 0x4B49424C; // "KIBL"
Config cfg;

void cfgPadrao() {
  cfg.magic = MAGIC; cfg.BL = 0; cfg.U0 = 2.5; cfg.I0 = 0.1; cfg.gyroBias = 0;
  cfg.angRef = 0; cfg.Itara = 0; cfg.kp = 8000; cfg.ki = 3000; cfg.kd = 4000;
  cfg.calI = 1.0; cfg.sinalV = 1; cfg.sinalPID = 1;
}
void cfgSalva() { EEPROM.put(0, cfg); }

// ================== ESTADO ==================
enum Modo { PARADO, MONITOR, MODO_V, F_PID, F_POT, F_FIXO };
Modo modo = PARADO;

bool mpuOk = false;
float ang = 0, angAnt = 0, dAng = 0;   // ângulo filtrado (rad) e derivada (rad/s)
float omega = 0;                       // giroscópio (rad/s), sem viés
bool angIni = false;

uint16_t pwmAtual = 0, pwmFixo = 0;
float integ = 0;
float Ifilt = 0;          // corrente filtrada (A)
float Ieq = 0;            // corrente média em equilíbrio (A)
bool eq = false;
uint32_t tDentro = 0;

// acumuladores do modo V
double sUV = 0, sVV = 0, sUU = 0;
uint32_t nPts = 0, nSat = 0;
uint32_t tInicioV = 0;

uint32_t tAmostra = 0, tImpressao = 0, tLcd = 0;

// ================== PWM 10 bits (Timer1, D9) ==================
void pwmSetup() {
  pinMode(PIN_PWM, OUTPUT);
  digitalWrite(PIN_PWM, LOW);
  TCCR1A = _BV(WGM11) | _BV(WGM10);   // Fast PWM 10 bits (saída desligada até pwmSet > 0)
  TCCR1B = _BV(WGM12) | _BV(CS10);    // 16 MHz / 1024 = 15,6 kHz
  OCR1A = 0;
}
void pwmSet(uint16_t v) {
  if (v > PWM_MAX) v = PWM_MAX;
  pwmAtual = v;
  if (v == 0) { TCCR1A &= ~_BV(COM1A1); digitalWrite(PIN_PWM, LOW); }
  else        { OCR1A = v; TCCR1A |= _BV(COM1A1); }
}

// ================== ADC ==================
float lerV(uint8_t pino, uint8_t n) {       // média de n leituras, em volts
  uint32_t s = 0;
  for (uint8_t k = 0; k < n; k++) s += analogRead(pino);
  return (s / (float)n) * VCC / 1024.0;
}
float tensaoU(float vA0) { return (vA0 - cfg.U0) / G_U; }                          // V na bobina
float corrente(float vA1) { return cfg.calI * (vA1 - cfg.I0) / (G_I * R_SHUNT); } // A

// ================== MPU6050 ==================
void mpuEscreve(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR); Wire.write(reg); Wire.write(val); Wire.endTransmission();
}
bool mpuSetup() {
  Wire.beginTransmission(MPU_ADDR);
  if (Wire.endTransmission() != 0) return false;
  mpuEscreve(0x6B, 0x01);   // acorda, clock do giroscópio X
  mpuEscreve(0x1A, 0x03);   // filtro passa-baixa ~44 Hz
  mpuEscreve(0x1B, 0x00);   // giroscópio ±250 °/s (131 LSB por °/s)
  mpuEscreve(0x1C, 0x00);   // acelerômetro ±2 g
  return true;
}
bool mpuLe(int16_t acc[3], int16_t gyr[3]) {
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)14) != 14) return false;
  for (uint8_t k = 0; k < 3; k++) acc[k] = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read();                           // temperatura
  for (uint8_t k = 0; k < 3; k++) gyr[k] = (Wire.read() << 8) | Wire.read();
  return true;
}
int16_t gyroCru = 0;
void atualizaMovimento(float dt) {
  int16_t a[3], g[3];
  if (!mpuOk || !mpuLe(a, g)) return;
  gyroCru = g[EIXO_GIRO];
  omega = (gyroCru - cfg.gyroBias) * (PI / 180.0) / 131.0;
  // ângulo da roda pela gravidade, nos dois eixos perpendiculares ao eixo da roda
  float a1 = a[(EIXO_GIRO + 1) % 3], a2 = a[(EIXO_GIRO + 2) % 3];
  float bruto = atan2(a1, a2);
  if (!angIni) { ang = bruto; angAnt = bruto; angIni = true; }
  float alfa = dt / (0.08 + dt);                      // filtro de ~80 ms
  ang += alfa * (bruto - ang);
  float d = (ang - angAnt) / dt; angAnt = ang;
  dAng += alfa * (d - dAng);
}

// ================== LCD 1602 via PCF8574 (sem biblioteca) ==================
uint8_t lcdAddr = 0;
const uint8_t LCD_BL = 0x08, LCD_EN = 0x04, LCD_RS = 0x01;
void lcdEnvia(uint8_t valor, uint8_t rs) {
  uint8_t hi = (valor & 0xF0) | rs | LCD_BL, lo = ((valor << 4) & 0xF0) | rs | LCD_BL;
  Wire.beginTransmission(lcdAddr);
  Wire.write(hi | LCD_EN); Wire.write(hi); Wire.write(lo | LCD_EN); Wire.write(lo);
  Wire.endTransmission();
}
void lcdNibble(uint8_t n) {
  uint8_t v = (n << 4) | LCD_BL;
  Wire.beginTransmission(lcdAddr); Wire.write(v | LCD_EN); Wire.write(v); Wire.endTransmission();
}
void lcdLinha(uint8_t linha, const char *txt) {     // escreve 16 caracteres, completa com espaço
  if (!lcdAddr) return;
  lcdEnvia(0x80 | (linha ? 0x40 : 0x00), 0);
  bool fim = false;
  for (uint8_t k = 0; k < 16; k++) {
    if (!txt[k]) fim = true;
    lcdEnvia(fim ? ' ' : txt[k], LCD_RS);
  }
}
void lcdSetup() {
  const uint8_t enderecos[2] = {0x27, 0x3F};
  for (uint8_t k = 0; k < 2 && !lcdAddr; k++) {
    Wire.beginTransmission(enderecos[k]);
    if (Wire.endTransmission() == 0) lcdAddr = enderecos[k];
  }
  if (!lcdAddr) return;
  delay(50);
  lcdNibble(0x03); delay(5); lcdNibble(0x03); delay(5); lcdNibble(0x03); delay(1);
  lcdNibble(0x02); delay(1);                          // modo 4 bits
  lcdEnvia(0x28, 0); lcdEnvia(0x0C, 0); lcdEnvia(0x06, 0);
  lcdEnvia(0x01, 0); delay(3);                        // limpa (só aqui)
}

void lcdOcioso() {
  char l[17], n[10];
  lcdLinha(0, "Balanca Kibble");
  dtostrf(cfg.BL, 6, 3, n);
  snprintf(l, sizeof l, "BL=%s Vs/m", n);
  lcdLinha(1, cfg.BL > 0 ? l : "BL: falta modo V");
}
void lcdPesagem(float m_kg, float I_A, bool equil) {
  char l[17], n[10];
  if (equil) { dtostrf(m_kg, 7, 4, n); snprintf(l, sizeof l, "m=%s kg", n); }
  else       snprintf(l, sizeof l, "m=    ---");
  lcdLinha(0, l);
  dtostrf(I_A * 1000.0, 6, 1, n);
  snprintf(l, sizeof l, "I=%s mA  %s", n, equil ? "EQ" : "  ");
  lcdLinha(1, l);
}
void lcdCalibracao(float BL) {
  char l[17], n[10];
  dtostrf(BL, 6, 3, n);
  snprintf(l, sizeof l, "BL=%s Vs/m", n);
  lcdLinha(0, "Modo V: pronto");
  lcdLinha(1, l);
}

// ================== AÇÕES ==================
void parar() {
  pwmSet(0); integ = 0; eq = false; digitalWrite(PIN_LED, LOW);
  modo = PARADO;
  lcdOcioso();
}

float massa() {   // kg
  return fabs(cfg.BL) * (Ieq - cfg.Itara) / G_LOCAL;
}

void fazVies() {
  parar();
  Serial.println(F("# Medindo vies (roda parada, chaves em V, PWM 0)..."));
  delay(300);
  float su = 0, si = 0, sg = 0; uint16_t ng = 0;
  for (uint16_t k = 0; k < 256; k++) {
    su += lerV(PIN_U, 1); si += lerV(PIN_I, 1);
    int16_t a[3], g[3];
    if (mpuOk && mpuLe(a, g)) { sg += g[EIXO_GIRO]; ng++; }
    delay(4);
  }
  cfg.U0 = su / 256; cfg.I0 = si / 256;
  if (ng) cfg.gyroBias = sg / ng;
  cfgSalva();
  Serial.print(F("#VIES U0=")); Serial.print(cfg.U0, 4);
  Serial.print(F(" V  I0=")); Serial.print(cfg.I0, 4);
  Serial.print(F(" V  gyro=")); Serial.println(cfg.gyroBias, 1);
  if (cfg.U0 < 1.5 || cfg.U0 > 3.5) Serial.println(F("# AVISO: A0 longe de 2,5 V. Ajustar o trimpot do V_ref."));
  if (cfg.I0 > 0.5) Serial.println(F("# AVISO: A1 alto com PWM 0. Ajustar o trimpot de offset (~0,1 V)."));
}

void iniciaV() {
  parar();
  sUV = sVV = sUU = 0; nPts = nSat = 0; tInicioV = millis();
  modo = MODO_V;
  lcdLinha(0, "Modo V: girando"); lcdLinha(1, "s para terminar");
  Serial.println(F("# MODO V: gire a roda devagar, para os dois lados. 's' termina."));
  Serial.println(F("t_ms\tU_mV\tv_mm_s"));
}

void terminaV() {
  modo = PARADO;
  Serial.print(F("# pontos usados: ")); Serial.print(nPts);
  Serial.print(F("  saturados (ignorados): ")); Serial.println(nSat);
  if (nPts < 50 || sVV <= 0) {
    Serial.println(F("# ERRO: poucos pontos com movimento. BL nao alterado."));
    lcdOcioso(); return;
  }
  float BL = sUV / sVV;                       // mínimos quadrados de U = BL·v (reta pela origem)
  float r = sUV / sqrt(sVV * sUU);            // correlação
  cfg.BL = fabs(BL); cfgSalva();
  Serial.print(F("#BL ")); Serial.print(cfg.BL, 4);
  Serial.print(F(" Vs/m   r=")); Serial.println(r, 4);
  if (BL < 0) Serial.println(F("# (U e v com sinais opostos: use 'a' se quiser as colunas juntas; o BL ja foi salvo em modulo)"));
  if (fabs(r) < 0.9) Serial.println(F("# AVISO: correlacao baixa, U ruidoso ou eixo do giroscopio errado (EIXO_GIRO)."));
  lcdCalibracao(cfg.BL);
}

void iniciaF(Modo m) {
  if (modo == MODO_V) terminaV();
  pwmSet(0); integ = 0; eq = false; tDentro = 0;
  Ifilt = 0; Ieq = 0;
  modo = m;
  if (cfg.BL <= 0) Serial.println(F("# AVISO: sem BL. Faça o modo V ('d') ou use 'k'."));
  Serial.println(F("# MODO F. Colunas: t_ms ang_mrad w_mrad_s pwm I_mA EQ m_g"));
}

// ================== SERIAL ==================
char buf[32]; uint8_t nbuf = 0;

void ajuda() {
  Serial.println(F("# ? ajuda | e config | r monitor | b vies | d modo V | a inverte v | s parar"));
  Serial.println(F("# k BL | z angulo eq | f PID | m potenciometro | p N pwm | t tara | i inverte PID"));
  Serial.println(F("# kp/ki/kd valor | c fator canal I"));
}

void mostraConfig() {
  Serial.print(F("# BL=")); Serial.print(cfg.BL, 4);
  Serial.print(F(" U0=")); Serial.print(cfg.U0, 4);
  Serial.print(F(" I0=")); Serial.print(cfg.I0, 4);
  Serial.print(F(" gyro=")); Serial.print(cfg.gyroBias, 1);
  Serial.print(F(" angRef=")); Serial.print(cfg.angRef * 1000, 2);
  Serial.print(F("mrad Itara=")); Serial.print(cfg.Itara * 1000, 2);
  Serial.println(F("mA"));
  Serial.print(F("# kp=")); Serial.print(cfg.kp); Serial.print(F(" ki=")); Serial.print(cfg.ki);
  Serial.print(F(" kd=")); Serial.print(cfg.kd); Serial.print(F(" calI=")); Serial.print(cfg.calI, 4);
  Serial.print(F(" sinalV=")); Serial.print(cfg.sinalV); Serial.print(F(" sinalPID=")); Serial.println(cfg.sinalPID);
  Serial.print(F("# VCC=")); Serial.print(VCC, 3); Serial.print(F(" R=")); Serial.print(R_BRACO, 3);
  Serial.print(F(" g=")); Serial.print(G_LOCAL, 3); Serial.print(F(" PWM_MAX=")); Serial.println(PWM_MAX);
  Serial.print(F("# MPU6050: ")); Serial.print(mpuOk ? F("ok") : F("NAO ENCONTRADO"));
  Serial.print(F("  LCD: ")); if (lcdAddr) Serial.println(lcdAddr, HEX); else Serial.println(F("nao encontrado"));
}

void comando(char *c) {
  while (*c == ' ') c++;
  if (!*c) return;
  char *arg = c; while (*arg && *arg != ' ') arg++;
  float val = atof(arg);
  bool temArg = (*arg != 0);
  if (*arg) *arg = 0;     // separa o nome do comando

  if      (!strcmp(c, "?")) ajuda();
  else if (!strcmp(c, "e")) mostraConfig();
  else if (!strcmp(c, "s")) { if (modo == MODO_V) terminaV(); parar(); Serial.println(F("# parado, PWM 0")); }
  else if (!strcmp(c, "b")) fazVies();
  else if (!strcmp(c, "d")) iniciaV();
  else if (!strcmp(c, "a")) { cfg.sinalV = -cfg.sinalV; cfgSalva(); Serial.print(F("# sinal de v = ")); Serial.println(cfg.sinalV); }
  else if (!strcmp(c, "r")) { parar(); modo = MONITOR; Serial.println(F("# A0_V A1_V A2_V U_mV I_mA ang_mrad w_mrad_s ('s' sai)")); }
  else if (!strcmp(c, "k") && temArg) { cfg.BL = val; cfgSalva(); Serial.print(F("#BL ")); Serial.println(cfg.BL, 4); }
  else if (!strcmp(c, "z")) { cfg.angRef = ang; cfgSalva(); Serial.print(F("# angulo de equilibrio = ")); Serial.print(ang * 1000, 2); Serial.println(F(" mrad")); }
  else if (!strcmp(c, "f")) iniciaF(F_PID);
  else if (!strcmp(c, "m")) iniciaF(F_POT);
  else if (!strcmp(c, "p") && temArg) {
    long v = (long)val; if (v < 0) v = 0; if (v > PWM_MAX) v = PWM_MAX;
    if (modo != F_FIXO) iniciaF(F_FIXO);
    pwmFixo = v; Serial.print(F("# PWM = ")); Serial.println(pwmFixo);
  }
  else if (!strcmp(c, "t")) { cfg.Itara = (Ieq != 0 ? Ieq : Ifilt); cfgSalva(); Serial.print(F("# tara = ")); Serial.print(cfg.Itara * 1000, 2); Serial.println(F(" mA")); }
  else if (!strcmp(c, "i")) { cfg.sinalPID = -cfg.sinalPID; integ = 0; cfgSalva(); Serial.print(F("# sentido do PID = ")); Serial.println(cfg.sinalPID); }
  else if (!strcmp(c, "kp") && temArg) { cfg.kp = val; cfgSalva(); mostraConfig(); }
  else if (!strcmp(c, "ki") && temArg) { cfg.ki = val; integ = 0; cfgSalva(); mostraConfig(); }
  else if (!strcmp(c, "kd") && temArg) { cfg.kd = val; cfgSalva(); mostraConfig(); }
  else if (!strcmp(c, "c") && temArg && val > 0.5 && val < 1.5) { cfg.calI = val; cfgSalva(); mostraConfig(); }
  else { Serial.print(F("# comando desconhecido: ")); Serial.println(c); }
}

void lerSerial() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') { buf[nbuf] = 0; if (nbuf) comando(buf); nbuf = 0; }
    else if (nbuf < sizeof(buf) - 1) buf[nbuf++] = ch;
  }
}

// ================== BOTÕES ==================
void botoes() {
  static uint8_t ant1 = HIGH, ant2 = HIGH; static uint32_t t1 = 0, t2 = 0;
  uint8_t b1 = digitalRead(PIN_BT1), b2 = digitalRead(PIN_BT2);
  if (b1 == LOW && ant1 == HIGH && millis() - t1 > 250) {
    t1 = millis();
    Serial.print(F("#MARCA I_mA=")); Serial.print(Ieq * 1000, 3);
    Serial.print(F(" m_g=")); Serial.print(massa() * 1000, 2);
    Serial.println(eq ? F(" EQ") : F(" (fora do equilibrio)"));
  }
  if (b2 == LOW && ant2 == HIGH && millis() - t2 > 250) { t2 = millis(); comando((char*)"t"); }
  ant1 = b1; ant2 = b2;
}

// ================== SETUP / LOOP ==================
void setup() {
  pinMode(PIN_IN2, OUTPUT); digitalWrite(PIN_IN2, LOW);
  pinMode(PIN_LED, OUTPUT); digitalWrite(PIN_LED, LOW);
  pinMode(PIN_BT1, INPUT_PULLUP); pinMode(PIN_BT2, INPUT_PULLUP);
  pwmSetup();
  Serial.begin(115200);

  EEPROM.get(0, cfg);
  if (cfg.magic != MAGIC) { cfgPadrao(); cfgSalva(); }

  Wire.begin();
  Wire.setClock(100000);              // 100 kHz: PCF8574 e fio longo do MPU
  Wire.setWireTimeout(3000, true);    // não trava se um fio do I2C soltar
  mpuOk = mpuSetup();
  lcdSetup();

  Serial.println(F("# Balanca de Kibble pronta. '?' para ajuda."));
  mostraConfig();
  lcdOcioso();
  tAmostra = micros();
}

void loop() {
  lerSerial();
  botoes();

  uint32_t agora = micros();
  if (agora - tAmostra < 5000) return;         // 200 amostras por segundo
  float dt = (agora - tAmostra) * 1e-6;
  tAmostra = agora;
  if (dt > 0.1) dt = 0.1;                      // depois de uma pausa (LCD, comando)

  atualizaMovimento(dt);

  if (modo == MODO_V) {
    int rawU = analogRead(PIN_U);
    float vA0 = lerV(PIN_U, 4);
    float U = tensaoU(vA0);
    float v = cfg.sinalV * omega * R_BRACO;
    if (rawU < 10 || rawU > 1013) nSat++;      // canal U saturado: ponto não entra
    else if (fabs(v) > V_MIN) { sUV += U * v; sVV += v * v; sUU += U * U; nPts++; }
    static bool alterna = false; alterna = !alterna;
    if (alterna) {                             // imprime a 100 Hz
      Serial.print(millis() - tInicioV); Serial.print('\t');
      Serial.print(U * 1000, 3); Serial.print('\t');
      Serial.println(v * 1000, 2);
    }
    return;                                    // LCD não é tocado durante a aquisição
  }

  if (modo == MONITOR) {
    if (millis() - tImpressao >= 200) {
      tImpressao = millis();
      float a0 = lerV(PIN_U, 8), a1 = lerV(PIN_I, 8), a2 = lerV(PIN_POT, 4);
      Serial.print(a0, 3); Serial.print('\t'); Serial.print(a1, 3); Serial.print('\t');
      Serial.print(a2, 3); Serial.print('\t'); Serial.print(tensaoU(a0) * 1000, 2); Serial.print('\t');
      Serial.print(corrente(a1) * 1000, 2); Serial.print('\t');
      Serial.print(ang * 1000, 1); Serial.print('\t'); Serial.println(omega * 1000, 1);
    }
    return;
  }

  if (modo == F_PID || modo == F_POT || modo == F_FIXO) {
    // corrente média (o filtro RC de 10 ms no A1 já tira o ripple do PWM)
    float I = corrente(lerV(PIN_I, 8));
    Ifilt += (dt / (0.2 + dt)) * (I - Ifilt);

    // erro de ângulo: positivo = lado A abaixo do equilíbrio (corrigir com 'i' se for o contrário)
    float erro = cfg.sinalPID * (ang - cfg.angRef);

    if (modo == F_PID) {
      float u = cfg.kp * erro + cfg.ki * integ + cfg.kd * cfg.sinalPID * dAng;
      bool satAlto = (u >= PWM_MAX), satBaixo = (u <= 0);
      if (!(satAlto && erro > 0) && !(satBaixo && erro < 0)) integ += erro * dt;   // anti-windup
      u = cfg.kp * erro + cfg.ki * integ + cfg.kd * cfg.sinalPID * dAng;
      pwmSet(u <= 0 ? 0 : (u >= PWM_MAX ? PWM_MAX : (uint16_t)u));
    } else if (modo == F_POT) {
      pwmSet((uint32_t)analogRead(PIN_POT) * PWM_MAX / 1023);
    } else {
      pwmSet(pwmFixo);
    }

    // equilíbrio: perto do ângulo de referência e parada por um tempo
    bool dentro = fabs(ang - cfg.angRef) < TOL_ANG && fabs(omega) < TOL_OMEGA;
    if (!dentro) { tDentro = 0; eq = false; }
    else if (!tDentro) tDentro = millis() | 1;
    else if (millis() - tDentro > T_EQ_MS) {
      if (!eq) Ieq = Ifilt;
      eq = true;
    }
    if (eq) Ieq += (dt / (1.0 + dt)) * (I - Ieq);   // média de ~1 s em equilíbrio
    digitalWrite(PIN_LED, eq ? HIGH : LOW);

    if (millis() - tImpressao >= 100) {        // 10 linhas por segundo
      tImpressao = millis();
      Serial.print(millis()); Serial.print('\t');
      Serial.print((ang - cfg.angRef) * 1000, 2); Serial.print('\t');
      Serial.print(omega * 1000, 1); Serial.print('\t');
      Serial.print(pwmAtual); Serial.print('\t');
      Serial.print((eq ? Ieq : Ifilt) * 1000, 3); Serial.print('\t');
      Serial.print(eq ? 1 : 0); Serial.print('\t');
      if (eq) Serial.println(massa() * 1000, 2); else Serial.println(F("---"));
      if (I > 0.95 * (VCC - 0.1) / (G_I * R_SHUNT)) Serial.println(F("# AVISO: canal I perto do fundo de escala"));
    }
    if (millis() - tLcd >= 500) {              // LCD 2x por segundo, entre dois ciclos
      tLcd = millis();
      lcdPesagem(massa(), eq ? Ieq : Ifilt, eq);
    }
  }
}
