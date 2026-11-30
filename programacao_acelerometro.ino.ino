// Programação TCC Cama Inteligente
// Autores: André de Oliveira, João Henrique Vilaça da Silva, Pedro Henrique Lavorente Liberato, Valter Kauan Nogueira de Souza

// PINAGEM

// Acelerômetro MPU 6050:
// GND - GND (Power)
// VCC - Vin (Power)
// SCL - SCL do Arduino
// SDA - SDA do Arduino
// =======================
// Display LCD 16x2:
// GND - GND (Power)
// VCC - 5V (Power)
// SDA - D3
// SCL - D4
// ==================

#include <Wire.h>
#include <math.h>


//Display LCD 16x2

#define LCD_SDA_PIN 3
#define LCD_SCL_PIN 4
// Esses de cima definem a conexão do display LCD
#define SOFT_DELAY_US 5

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

// Retorna true se o escravo respondeu com ACK
bool softEscreverByte(byte dado) {
  for (byte i = 0; i < 8; i++) {
    if (dado & 0x80) sdaAlto(); else sdaBaixo();
    dado <<= 1;
    delayMicroseconds(SOFT_DELAY_US);
    sclAlto();  delayMicroseconds(SOFT_DELAY_US);
    sclBaixo();
  }
  sdaAlto(); // libera para o ACK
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


// DRIVER LCD I2C (PCF8574) - via I2C por software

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

void lcdMensagem(const char *linha1, const char *linha2) {
  if (!lcdOK) return;
  lcdLimpar();
  lcdPosicao(0, 0);
  lcdTexto(linha1);
  lcdPosicao(0, 1);
  lcdTexto(linha2);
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


// Acelerômetro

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

// Leitura continua dos 6 bytes de dados (X, Y, Z) em 1 unico burst I2C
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
      // Big Endian: byte alto primeiro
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
    Serial.print("Sensor detectado em 0x");
    Serial.print(enderecoMPU, HEX);
    Serial.print(" | ID: 0x");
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


// Estados de Movimento: Cama Parada, Movimento Leve, Movimento Intenso

#define PARADA             0
#define MOVIMENTO_LEVE     1
#define MOVIMENTO_INTENSO  2

const float limiteLeve    = 0.10; //A partir deste é Movimento Leve
const float limiteIntenso = 0.60; //A partir deste é Movimento Intenso!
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

void calibrar() {
  float soma = 0;
  float x, y, z;

  for (int i = 0; i < 30; i++) {
    soma += lerMagnitude(x, y, z);
    delay(30);
  }
  baseline = soma / 30.0;
  Serial.print("Calibracao concluida. Baseline: ");
  Serial.println(baseline, 3);
}

void mostrarEstado(int novoEstado) {
  if (novoEstado == estadoAtual) return;
  estadoAtual = novoEstado;

  switch (novoEstado) {
    case PARADA:
      lcdMensagem("CAMA", "PARADA");
      break;
    case MOVIMENTO_LEVE:
      lcdMensagem("MOVIMENTO", "LEVE");
      break;
    case MOVIMENTO_INTENSO:
      lcdMensagem("MOVIMENTO", "INTENSO!");
      break;
  }
}

void setup() {
  Serial.begin(1200);
  Wire.begin();
  Wire.setClock(100000);

  if (iniciarLCD()) {
    lcdMensagem("CAMA", "INTELIGENTE");
    delay(1500);
  } else {
    Serial.println("AVISO: LCD nao encontrado (D4/D5).");
  }

  if (!iniciarSensor()) {
    Serial.println("ERRO: Acelerometro nao identificado!");
    lcdMensagem("ERRO SENSOR", "VERIFIQUE A4/A5");
    while (true) delay(1000);
  }

  lcdMensagem("CALIBRANDO...", "MANTENHA PARADO");
  calibrar();

  lcdMensagem("SISTEMA", "PRONTO!");
  delay(1000);
  mostrarEstado(PARADA);
}

void loop() {
  float x, y, z;
  float aceleracao = lerMagnitude(x, y, z);
  float movimentoInstantaneo = fabs(aceleracao - baseline);

  // Mudança de Estados
  movimentoFiltrado = (movimentoFiltrado * 0.75) + (movimentoInstantaneo * 0.25);

  int novoEstado = estadoAtual;

  if (estadoAtual == PARADA) {
    if (movimentoFiltrado >= limiteIntenso)       novoEstado = MOVIMENTO_INTENSO;
    else if (movimentoFiltrado >= limiteLeve)     novoEstado = MOVIMENTO_LEVE;
  }
  else if (estadoAtual == MOVIMENTO_LEVE) {
    if (movimentoFiltrado >= limiteIntenso)       novoEstado = MOVIMENTO_INTENSO;
    else if (movimentoFiltrado < (limiteLeve - histerese)) novoEstado = PARADA;
  }
  else if (estadoAtual == MOVIMENTO_INTENSO) {
    if (movimentoFiltrado < (limiteIntenso - histerese)) {
      novoEstado = (movimentoFiltrado >= limiteLeve) ? MOVIMENTO_LEVE : PARADA;
    }
  }

  mostrarEstado(novoEstado);

  Serial.print("Mov: ");
  Serial.println(movimentoFiltrado, 3);

  delay(50);
}