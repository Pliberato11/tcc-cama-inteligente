// Programação do TCC (Cama Inteligente)
// Autores: André de Oliveira, João Henrique Vilaça da Silva, Pedro Henrique Lavorente Liberato, Valter Kauan Nogueira de Souza

// PINAGEM

// Módulo HX711:
// GND - GND
// VCC - 5V (Power)
// DT - D2
// SCK - D3 
// =======================
// Acelerômetro MPU 6050:
// GND - GND (Power)
// VCC - Vin (Power)
// SCL - SCL do Arduino
// SDA - SDA do Arduino
// ==================
// Display LCD 16x2:
// GND - GND (Power)
// VCC - 5V (Power)
// SDA - D6
// SCL - D7
// ==================
// COMANDOS NO MONITOR SERIAL (sem "fim de linha" de preferencia):
//   t = tara | r = calibrar | c = editar fator de calibracao
// ================================================================

#include <Wire.h>
#include <math.h>
#include <EEPROM.h>
#include <HX711_ADC.h>


// PINAGEM - CÉLULAS DE CARGA E DISPLAY LCD

const int HX711_dout = 2;
const int HX711_sck  = 3;
#define LCD_SDA_PIN 6
#define LCD_SCL_PIN 7
#define SOFT_DELAY_US 5

// BALANÇA
HX711_ADC LoadCell(HX711_dout, HX711_sck);
const int calVal_eepromAdress = 0;
float pesoAtual = 0;

// TELA LCD 16x2
inline void sdaAlto()  { pinMode(LCD_SDA_PIN, INPUT); }
inline void sdaBaixo() { digitalWrite(LCD_SDA_PIN, LOW); pinMode(LCD_SDA_PIN, OUTPUT); }
inline void sclAlto()  { pinMode(LCD_SCL_PIN, INPUT); }
inline void sclBaixo() { digitalWrite(LCD_SCL_PIN, LOW); pinMode(LCD_SCL_PIN, OUTPUT); }

void softIniciar() {
  sdaAlto();
  sclAlto();
}

void softStart() {
  sdaAlto(); sclAlto(); delayMicroseconds(SOFT_DELAY_US);
  sdaBaixo(); delayMicroseconds(SOFT_DELAY_US);
  sclBaixo();
}

void softStop() {
  sdaBaixo(); delayMicroseconds(SOFT_DELAY_US);
  sclAlto();  delayMicroseconds(SOFT_DELAY_US);
  sdaAlto();  delayMicroseconds(SOFT_DELAY_US);
}

bool softEscreverByte(byte dado) {
  for (byte i = 0; i < 8; i++) {
    if (dado & 0x80) sdaAlto(); else sdaBaixo();
    dado <<= 1;
    delayMicroseconds(SOFT_DELAY_US);
    sclAlto();  delayMicroseconds(SOFT_DELAY_US);
    sclBaixo();
  }
  sdaAlto();
  delayMicroseconds(SOFT_DELAY_US);
  sclAlto();
  delayMicroseconds(SOFT_DELAY_US);
  bool ack = (digitalRead(LCD_SDA_PIN) == LOW);
  sclBaixo();
  return ack;
}

bool softEnviar(byte endereco, byte dado) {
  softStart();
  bool ok = softEscreverByte(endereco << 1);
  if (ok) ok = softEscreverByte(dado);
  softStop();
  return ok;
}

bool softPresente(byte endereco) {
  softStart();
  bool ok = softEscreverByte(endereco << 1);
  softStop();
  return ok;
}

#define LCD_RS         0x01
#define LCD_EN         0x04
#define LCD_BACKLIGHT  0x08

byte lcdAddr = 0;
bool lcdOK = false;

void lcdExpander(byte valor) {
  softEnviar(lcdAddr, valor | LCD_BACKLIGHT);
}

void lcdPulso(byte valor) {
  lcdExpander(valor | LCD_EN);
  delayMicroseconds(1);
  lcdExpander(valor & ~LCD_EN);
  delayMicroseconds(50);
}

void lcdEnviar4(byte nibbleAlto, byte rs) {
  byte valor = (nibbleAlto & 0xF0) | rs;
  lcdExpander(valor);
  lcdPulso(valor);
}

void lcdEnviar(byte dado, byte rs) {
  lcdEnviar4(dado & 0xF0, rs);
  lcdEnviar4((dado << 4) & 0xF0, rs);
}

void lcdComando(byte comando) {
  lcdEnviar(comando, 0);
}

void lcdLimpar() {
  if (!lcdOK) return;
  lcdComando(0x01);
  delay(3);
}

void lcdPosicao(byte coluna, byte linha) {
  if (!lcdOK) return;
  byte base = (linha == 0) ? 0x00 : 0x40;
  lcdComando(0x80 | (base + coluna));
}

void lcdTexto(const char *texto) {
  if (!lcdOK) return;
  while (*texto) {
    lcdEnviar(*texto, LCD_RS);
    texto++;
  }
}

// Escreve uma linha completa (16 colunas) sem limpar a tela
void lcdLinha(byte linha, const char *texto) {
  if (!lcdOK) return;
  lcdPosicao(0, linha);
  for (byte i = 0; i < 16; i++) {
    if (*texto) { lcdEnviar(*texto, LCD_RS); texto++; }
    else lcdEnviar(' ', LCD_RS);
  }
}

void lcdMensagem(const char *linha1, const char *linha2) {
  if (!lcdOK) return;
  lcdLinha(0, linha1);
  lcdLinha(1, linha2);
}

bool iniciarLCD() {
  softIniciar();

  if (softPresente(0x27))      lcdAddr = 0x27;
  else if (softPresente(0x3F)) lcdAddr = 0x3F;
  else return false;

  lcdOK = true;
  delay(50);
  lcdExpander(0x00);
  delay(50);

  lcdEnviar4(0x30, 0); delay(5);
  lcdEnviar4(0x30, 0); delay(5);
  lcdEnviar4(0x30, 0); delayMicroseconds(200);
  lcdEnviar4(0x20, 0); delayMicroseconds(200);

  lcdComando(0x28);
  lcdComando(0x0C);
  lcdComando(0x06);
  lcdLimpar();

  return true;
}


// ACELERÔMETRO

#define SENSOR_NENHUM   0
#define SENSOR_MPU      1
#define SENSOR_ADXL     2

byte  tipoSensor = SENSOR_NENHUM;
byte  sensorAddr = 0;
byte  regDados   = 0;
float escalaG    = 1.0;

#define MPU_WHO_AM_I      0x75
#define MPU_PWR_MGMT_1    0x6B
#define MPU_ACCEL_CONFIG  0x1C
#define MPU_ACCEL_XOUT_H  0x3B

#define ADXL_POWER_CTL    0x2D
#define ADXL_DATA_FORMAT  0x31
#define ADXL_DATAX0       0x32

bool sensorPresente(byte endereco) {
  Wire.beginTransmission(endereco);
  return (Wire.endTransmission() == 0);
}

bool escreverRegistrador(byte registrador, byte valor) {
  Wire.beginTransmission(sensorAddr);
  Wire.write(registrador);
  Wire.write(valor);
  return (Wire.endTransmission() == 0);
}

byte lerRegistrador(byte endereco, byte registrador) {
  Wire.beginTransmission(endereco);
  Wire.write(registrador);
  if (Wire.endTransmission(false) != 0) return 0;

  Wire.requestFrom(endereco, (byte)1);
  if (Wire.available()) return Wire.read();
  return 0;
}

bool lerEixosBrutos(int16_t &rawX, int16_t &rawY, int16_t &rawZ) {
  Wire.beginTransmission(sensorAddr);
  Wire.write(regDados);
  if (Wire.endTransmission(false) != 0) return false;

  Wire.requestFrom(sensorAddr, (byte)6);
  if (Wire.available() >= 6) {
    byte b0 = Wire.read();
    byte b1 = Wire.read();
    byte b2 = Wire.read();
    byte b3 = Wire.read();
    byte b4 = Wire.read();
    byte b5 = Wire.read();

    if (tipoSensor == SENSOR_MPU) {
      rawX = (int16_t)((b0 << 8) | b1);
      rawY = (int16_t)((b2 << 8) | b3);
      rawZ = (int16_t)((b4 << 8) | b5);
    } else {
      rawX = (int16_t)((b1 << 8) | b0);
      rawY = (int16_t)((b3 << 8) | b2);
      rawZ = (int16_t)((b5 << 8) | b4);
    }
    return true;
  }
  return false;
}

bool iniciarSensor() {
  byte enderecoMPU = 0;

  if (sensorPresente(0x68))      enderecoMPU = 0x68;
  else if (sensorPresente(0x69)) enderecoMPU = 0x69;

  if (enderecoMPU != 0) {
    byte id = lerRegistrador(enderecoMPU, MPU_WHO_AM_I);
    Serial.print("Sensor em 0x");
    Serial.print(enderecoMPU, HEX);
    Serial.print(" ID 0x");
    Serial.println(id, HEX);

    if (id == 0x68 || id == 0x70 || id == 0x71 || id == 0x72 || id == 0x73) {
      sensorAddr = enderecoMPU;
      tipoSensor = SENSOR_MPU;

      if (!escreverRegistrador(MPU_PWR_MGMT_1, 0x00)) return false;
      delay(50);
      if (!escreverRegistrador(MPU_ACCEL_CONFIG, 0x00)) return false; // +/- 2G
      delay(50);

      regDados = MPU_ACCEL_XOUT_H;
      escalaG  = 16384.0;
      return true;
    }
  }

  if (sensorPresente(0x53)) {
    sensorAddr = 0x53;
    tipoSensor = SENSOR_ADXL;

    if (!escreverRegistrador(ADXL_POWER_CTL, 0x08)) return false;
    if (!escreverRegistrador(ADXL_DATA_FORMAT, 0x08)) return false; // +/- 2G
    delay(50);

    regDados = ADXL_DATAX0;
    escalaG  = 256.0;
    return true;
  }

  return false;
}

// Funcionamento da cama: LIMITES DE MOVIMENTO

#define PARADA             0
#define MOVIMENTO_LEVE     1
#define MOVIMENTO_INTENSO  2

// Os dados serão expressados no Serial Monitor e conforme a variação limites diferentes são expressados pelo LCD
const float limiteLeve    = 0.10;
const float limiteIntenso = 0.60;
const float histerese     = 0.02;

int   estadoAtual        = -1;
float baseline           = 1.0;
float movimentoFiltrado  = 0.0;

float lerMagnitude(float &x, float &y, float &z) {
  int16_t rawX = 0, rawY = 0, rawZ = 0;
  if (lerEixosBrutos(rawX, rawY, rawZ)) {
    x = rawX / escalaG;
    y = rawY / escalaG;
    z = rawZ / escalaG;
    return sqrt((x * x) + (y * y) + (z * z));
  }
  return baseline;
}

void calibrarAcelerometro() {
  float soma = 0;
  float x, y, z;

  for (int i = 0; i < 30; i++) {
    soma += lerMagnitude(x, y, z);
    delay(30);
  }
  baseline = soma / 30.0;
  Serial.print("Baseline: ");
  Serial.println(baseline, 3);
}

void mostrarEstado(int novoEstado) {
  if (novoEstado == estadoAtual) return;
  estadoAtual = novoEstado;

  switch (novoEstado) {
    case PARADA:            lcdLinha(1, "CAMA PARADA");   break;
    case MOVIMENTO_LEVE:    lcdLinha(1, "MOVIMENTO LEVE"); break;
    case MOVIMENTO_INTENSO: lcdLinha(1, "MOV. INTENSO!"); break;
  }
}

// CALIBRAÇÃO DA BALANÇA

void salvarCalEEPROM(float valor) {
  EEPROM.put(calVal_eepromAdress, valor);
  EEPROM.get(calVal_eepromAdress, valor);
  Serial.print("Salvo: ");
  Serial.println(valor);
}

// Pergunta y/n e salva se 'y'
void perguntarSalvar(float valor) {
  Serial.println("Salvar na EEPROM? y/n");
  while (true) {
    LoadCell.update();
    if (Serial.available() > 0) {
      char c = Serial.read();
      if (c == 'y') { salvarCalEEPROM(valor); return; }
      if (c == 'n') { Serial.println("Nao salvo"); return; }
    }
  }
}

void calibrarBalanca() {
  lcdMensagem("CALIBRAR BALANCA", "Veja o Serial");
  Serial.println("***");
  Serial.println("Calibracao: retire a carga e envie 't'");

  bool pronto = false;
  while (!pronto) {
    LoadCell.update();
    if (Serial.available() > 0) {
      if (Serial.read() == 't') LoadCell.tareNoDelay();
    }
    if (LoadCell.getTareStatus() == true) {
      Serial.println("Tara OK");
      pronto = true;
    }
  }

  Serial.println("Coloque a massa e envie o valor (ex: 100.0)");
  float known_mass = 0;
  pronto = false;
  while (!pronto) {
    LoadCell.update();
    if (Serial.available() > 0) {
      known_mass = Serial.parseFloat();
      if (known_mass != 0) {
        Serial.print("Massa: ");
        Serial.println(known_mass);
        pronto = true;
      }
    }
  }

  LoadCell.refreshDataSet();
  float novoCal = LoadCell.getNewCalibration(known_mass);
  Serial.print("Novo fator: ");
  Serial.println(novoCal);
  perguntarSalvar(novoCal);

  Serial.println("Fim calibracao ***");
  lcdMensagem("BALANCA", "CALIBRADA");
  delay(1000);
  estadoAtual = -1; // força redesenhar o estado
}

void editarFatorCal() {
  Serial.println("***");
  Serial.print("Fator atual: ");
  Serial.println(LoadCell.getCalFactor());
  Serial.println("Envie o novo valor (ex: 696.0)");

  float novoCal = 0;
  while (novoCal == 0) {
    LoadCell.update();
    if (Serial.available() > 0) novoCal = Serial.parseFloat();
  }
  Serial.print("Novo fator: ");
  Serial.println(novoCal);
  LoadCell.setCalFactor(novoCal);
  perguntarSalvar(novoCal);
  Serial.println("***");
}

void comandosSerial() {
  if (Serial.available() > 0) {
    char c = Serial.read();
    if (c == 't') LoadCell.tareNoDelay();
    else if (c == 'r') calibrarBalanca();
    else if (c == 'c') editarFatorCal();
  }
  if (LoadCell.getTareStatus() == true) {
    Serial.println("Tara OK");
  }
}

// SETUP

void setup() {
  Serial.begin(9600);
  Wire.begin();
  Wire.setClock(100000);

  if (iniciarLCD()) {
    lcdMensagem("CAMA", "INTELIGENTE");
    delay(1500);
  } else {
    Serial.println("AVISO: LCD nao encontrado (D6/D7)");
  }

// SETUP ACELERÔMETRO

  if (!iniciarSensor()) {
    Serial.println("ERRO: acelerometro nao encontrado");
    lcdMensagem("ERRO SENSOR", "VERIFIQUE A4/A5");
    while (true) delay(1000);
  }

// SETUP BALANÇA

  lcdMensagem("INICIANDO", "BALANCA...");
  LoadCell.begin();
  LoadCell.start(9000, true); // 9 segundos de estabilização + tara
  if (LoadCell.getTareTimeoutFlag() || LoadCell.getSignalTimeoutFlag()) {
    Serial.println("ERRO: HX711 sem resposta (D2/D3)");
    lcdMensagem("ERRO BALANCA", "VERIFIQUE D2/D3");
    while (true) delay(1000);
  }

  float calSalvo;
  EEPROM.get(calVal_eepromAdress, calSalvo);
  if (isnan(calSalvo) || calSalvo == 0) {
    calSalvo = 1.0;
    Serial.println("Sem calibracao salva. Envie 'r' para calibrar");
  }
  LoadCell.setCalFactor(calSalvo);
  while (!LoadCell.update());

// Calibração do Acelerômetro
  lcdMensagem("CALIBRANDO...", "MANTENHA PARADO");
  calibrarAcelerometro();

  lcdMensagem("SISTEMA", "PRONTO!");
  delay(1000);
  lcdLimpar();
  mostrarEstado(PARADA);
}

// LOOP

unsigned long tAcel = 0, tLcd = 0, tSerial = 0;

void loop() {
// Balanca
  if (LoadCell.update()) pesoAtual = LoadCell.getData();

  comandosSerial();

// Acelerometro a cada 50 ms
  if (millis() - tAcel >= 50) {
    tAcel = millis();

    float x, y, z;
    float aceleracao = lerMagnitude(x, y, z);
    float movimentoInstantaneo = fabs(aceleracao - baseline);

    movimentoFiltrado = (movimentoFiltrado * 0.75) + (movimentoInstantaneo * 0.25);

    int novoEstado = estadoAtual;
// Mudanças de estado
    if (estadoAtual == PARADA) {
      if (movimentoFiltrado >= limiteIntenso)   novoEstado = MOVIMENTO_INTENSO;
      else if (movimentoFiltrado >= limiteLeve) novoEstado = MOVIMENTO_LEVE;
    }
    else if (estadoAtual == MOVIMENTO_LEVE) {
      if (movimentoFiltrado >= limiteIntenso)                novoEstado = MOVIMENTO_INTENSO;
      else if (movimentoFiltrado < (limiteLeve - histerese)) novoEstado = PARADA;
    }
    else if (estadoAtual == MOVIMENTO_INTENSO) {
      if (movimentoFiltrado < (limiteIntenso - histerese)) {
        novoEstado = (movimentoFiltrado >= limiteLeve) ? MOVIMENTO_LEVE : PARADA;
      }
    }
    else {
      novoEstado = PARADA;
    }

    mostrarEstado(novoEstado);
  }

  // Peso no LCD a cada 500 ms (linha 1)
  if (millis() - tLcd >= 500) {
    tLcd = millis();
    char num[12];
    char linha[17];
    dtostrf(pesoAtual, 7, 1, num);
    snprintf(linha, sizeof(linha), "Peso:%s", num);
    lcdLinha(0, linha);
  }

  if (millis() - tSerial >= 1000) {
    tSerial = millis();
    Serial.print("Peso: ");
    Serial.print(pesoAtual, 1);
    Serial.print(" | Mov: ");
    Serial.println(movimentoFiltrado, 3);
    if (fabs(pesoAtual) < 5) pesoAtual = 0;
  }
}