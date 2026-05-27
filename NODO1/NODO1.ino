#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <Arduino_GFX_Library.h>
#include <math.h>
#include <string.h>

// ================= ESP-NOW =================
// Reemplace esta MAC por la direccion WiFi STA del Nodo 2.
uint8_t MAC_NODO2[] = {0xF4,0x12,0xFA,0x9F,0xFA,0xC4};
const char* WIFI_SSID_REFERENCIA = "Pruebaesp32";
uint8_t canalEspNow = 1;

typedef struct {
  uint32_t secuencia;
  float bpm;
  float spo2;
  float ax;
  float ay;
  float az;
  float gx;
  float gy;
  float gz;
  float nivelEstres;
  char estado[12];
  bool alertaActiva;
} DatosNodo1;

typedef struct {
  uint32_t secuencia;
  float bpmMin;
  float bpmMax;
  float spo2Min;
  float spo2Max;
  float sensibilidadMovimiento;
  float sensibilidadGiroscopio;
  float nivelEstresPermitido;
  bool alertasHabilitadas;
  bool motoresHabilitados;
  float histBpmProm;
  float histSpo2Prom;
  float histAccProm;
  float histGyroProm;
  float histEstresProm;
  uint16_t histCantidad;
  bool historicoDisponible;
} ContextoNodo2;

DatosNodo1 paquete;
ContextoNodo2 contexto;

uint32_t secuenciaEnvio = 0;
uint32_t secuenciaContexto = 0;
bool ultimoEnvioOk = false;
bool contextoRecibido = false;

// ================= PANTALLA =================
#define LCD_BL    2
#define LCD_CS    9
#define LCD_DC    8
#define LCD_RST   14
#define LCD_SCLK  10
#define LCD_MOSI  11
#define LCD_MISO  -1

#define BLACK 0x0000
#define WHITE 0xFFFF
#define RED   0xF800
#define GREEN 0x07E0
#define YELLOW 0xFFE0
#define CYAN 0x07FF

Arduino_DataBus *bus = new Arduino_ESP32SPI(
  LCD_DC, LCD_CS, LCD_SCLK, LCD_MOSI, LCD_MISO
);

Arduino_GFX *gfx = new Arduino_GC9A01(
  bus, LCD_RST, 0, true
);

// ================= MAX30100 RAW =================
#define SDA_MAX30100 15
#define SCL_MAX30100 16
#define MAX30100_ADDR 0x57

// ================= QMI8658 =================
#define SDA_IMU 6
#define SCL_IMU 7
#define QMI8658_ADDR 0x6B

TwoWire WireIMU = TwoWire(1);

// ================= VARIABLES =================
float bpm = 0;
float spo2 = 0;
uint16_t irValue = 0;
uint16_t redValue = 0;

float ax = 0;
float ay = 0;
float az = 0;
float gx = 0;
float gy = 0;
float gz = 0;
float nivelEstres = 0;

unsigned long tiempoAnteriorLectura = 0;
unsigned long tiempoAnteriorEnvio = 0;
unsigned long tiempoAnteriorPantalla = 0;
unsigned long ultimoContextoMs = 0;

const unsigned long INTERVALO_LECTURA = 50;
const unsigned long INTERVALO_PANTALLA = 1000;
const unsigned long INTERVALO_ENVIO = 1000;
const unsigned long TIMEOUT_CONTEXTO = 15000;

// ================= ALERTA LOCAL =================
const int LECTURAS_ALTAS_ALERTA = 8;
const int LECTURAS_NORMALES_APAGADO = 8;
int conteoBpmAlto = 0;
int conteoBpmNormal = 0;
bool alertaEstres = false;

// ================= BPM SIMPLE =================
uint16_t irAnterior = 0;
bool subiendo = false;
unsigned long ultimoLatido = 0;

const int UMBRAL_IR = 30000;
const int MIN_TIEMPO_LATIDO = 300;
const int MAX_TIEMPO_LATIDO = 2000;

// ================= MAX30100 FUNCIONES =================
void writeMAX30100(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MAX30100_ADDR);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}

uint8_t readMAX30100(uint8_t reg) {
  Wire.beginTransmission(MAX30100_ADDR);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom(MAX30100_ADDR, 1);

  if (Wire.available()) return Wire.read();
  return 0;
}

void readMAX30100FIFO(uint16_t &ir, uint16_t &red) {
  Wire.beginTransmission(MAX30100_ADDR);
  Wire.write(0x05);
  Wire.endTransmission(false);
  Wire.requestFrom(MAX30100_ADDR, 4);

  if (Wire.available() >= 4) {
    ir = Wire.read() << 8;
    ir |= Wire.read();
    red = Wire.read() << 8;
    red |= Wire.read();
  }
}

void iniciarMAX30100() {
  Serial.println("Iniciando MAX30100 RAW...");

  uint8_t partID = readMAX30100(0xFF);
  uint8_t revID = readMAX30100(0xFE);

  Serial.print("PART ID: 0x");
  Serial.println(partID, HEX);
  Serial.print("REV ID: 0x");
  Serial.println(revID, HEX);

  writeMAX30100(0x06, 0x40);
  delay(100);
  writeMAX30100(0x06, 0x03);
  writeMAX30100(0x07, 0x47);
  writeMAX30100(0x09, 0xFF);
  writeMAX30100(0x02, 0x00);
  writeMAX30100(0x03, 0x00);
  writeMAX30100(0x04, 0x00);

  Serial.println("MAX30100 listo");
}

void calcularBPM() {
  if (irValue > irAnterior) {
    subiendo = true;
  }

  if (subiendo && irValue < irAnterior && irAnterior > UMBRAL_IR) {
    subiendo = false;
    unsigned long ahora = millis();
    unsigned long diferencia = ahora - ultimoLatido;

    if (diferencia > MIN_TIEMPO_LATIDO && diferencia < MAX_TIEMPO_LATIDO) {
      bpm = 60000.0 / diferencia;
    }

    ultimoLatido = ahora;
  }

  irAnterior = irValue;
}

void calcularSpO2Simple() {
  if (irValue > 10000 && redValue > 10000) {
    float relacion = (float)redValue / (float)irValue;
    spo2 = 110.0 - 25.0 * relacion;

    if (spo2 > 100) spo2 = 100;
    if (spo2 < 70) spo2 = 70;
  } else {
    spo2 = 0;
  }
}

// ================= QMI8658 =================
void escribirRegistroQMI8658(uint8_t reg, uint8_t valor) {
  WireIMU.beginTransmission(QMI8658_ADDR);
  WireIMU.write(reg);
  WireIMU.write(valor);
  WireIMU.endTransmission();
}

uint8_t leerRegistroQMI8658(uint8_t reg) {
  WireIMU.beginTransmission(QMI8658_ADDR);
  WireIMU.write(reg);
  WireIMU.endTransmission(false);
  WireIMU.requestFrom(QMI8658_ADDR, (uint8_t)1);

  if (WireIMU.available()) return WireIMU.read();
  return 0;
}

int16_t leerInt16QMI8658(uint8_t regLow) {
  WireIMU.beginTransmission(QMI8658_ADDR);
  WireIMU.write(regLow);
  WireIMU.endTransmission(false);
  WireIMU.requestFrom(QMI8658_ADDR, (uint8_t)2);

  uint8_t low = 0;
  uint8_t high = 0;

  if (WireIMU.available() >= 2) {
    low = WireIMU.read();
    high = WireIMU.read();
  }

  return (int16_t)((high << 8) | low);
}

void iniciarQMI8658() {
  Serial.println("Iniciando QMI8658...");

  uint8_t who = leerRegistroQMI8658(0x00);
  Serial.print("WHO_AM_I QMI8658: 0x");
  Serial.println(who, HEX);

  escribirRegistroQMI8658(0x02, 0x60);
  escribirRegistroQMI8658(0x03, 0x23);
  escribirRegistroQMI8658(0x04, 0x53);
  escribirRegistroQMI8658(0x08, 0x03);
  delay(100);
}

void leerIMU() {
  int16_t rawAx = leerInt16QMI8658(0x35);
  int16_t rawAy = leerInt16QMI8658(0x37);
  int16_t rawAz = leerInt16QMI8658(0x39);
  int16_t rawGx = leerInt16QMI8658(0x3B);
  int16_t rawGy = leerInt16QMI8658(0x3D);
  int16_t rawGz = leerInt16QMI8658(0x3F);

  ax = rawAx / 4096.0;
  ay = rawAy / 4096.0;
  az = rawAz / 4096.0;
  gx = rawGx / 64.0;
  gy = rawGy / 64.0;
  gz = rawGz / 64.0;
}

// ================= ESTRES CON CONTEXTO DEL SERVIDOR =================
float magnitudAceleracion() {
  return sqrt(ax * ax + ay * ay + az * az);
}

float magnitudGiroscopio() {
  return sqrt(gx * gx + gy * gy + gz * gz);
}

bool contextoVigente() {
  bool umbralesValidos = contexto.bpmMax > contexto.bpmMin &&
                         contexto.spo2Min > 0 &&
                         contexto.sensibilidadMovimiento > 0 &&
                         contexto.sensibilidadGiroscopio > 0 &&
                         contexto.nivelEstresPermitido > 0;

  return contextoRecibido &&
         umbralesValidos &&
         (millis() - ultimoContextoMs <= TIMEOUT_CONTEXTO);
}

const char* motivoSinContexto() {
  if (!contextoRecibido) return "no recibido";
  if (millis() - ultimoContextoMs > TIMEOUT_CONTEXTO) return "vencido";
  if (contexto.bpmMax <= contexto.bpmMin) return "bpm invalido";
  if (contexto.spo2Min <= 0) return "spo2 invalido";
  if (contexto.sensibilidadMovimiento <= 0) return "movimiento invalido";
  if (contexto.sensibilidadGiroscopio <= 0) return "giro invalido";
  if (contexto.nivelEstresPermitido <= 0) return "estres invalido";
  return "ok";
}

float calcularEstres() {
  if (!contextoVigente()) {
    return 0;
  }

  float accTotal = magnitudAceleracion();
  float gyroTotal = magnitudGiroscopio();
  float bpmBase = contexto.historicoDisponible && contexto.histCantidad > 0 ? contexto.histBpmProm : bpm;
  float spo2Base = contexto.historicoDisponible && contexto.histCantidad > 0 ? contexto.histSpo2Prom : spo2;
  float accBase = contexto.historicoDisponible && contexto.histCantidad > 0 ? contexto.histAccProm : accTotal;
  float gyroBase = contexto.historicoDisponible && contexto.histCantidad > 0 ? contexto.histGyroProm : gyroTotal;

  float bpmCombinado = (bpm * 0.55) + (bpmBase * 0.45);
  float spo2Combinado = (spo2 * 0.55) + (spo2Base * 0.45);
  float accCombinado = (accTotal * 0.55) + (accBase * 0.45);
  float gyroCombinado = (gyroTotal * 0.55) + (gyroBase * 0.45);

  float estres = 0;
  float rangoBpm = max(1.0f, contexto.bpmMax - contexto.bpmMin);
  float excesoBpm = (bpmCombinado - contexto.bpmMin) / rangoBpm;
  estres += constrain(excesoBpm, 0.0f, 1.0f) * 45.0f;

  if (spo2Combinado > 0 && spo2Combinado < contexto.spo2Min) {
    float deficitSpo2 = (contexto.spo2Min - spo2Combinado) / max(1.0f, contexto.spo2Min - 70.0f);
    estres += constrain(deficitSpo2, 0.0f, 1.0f) * 25.0f;
  }

  estres += constrain(accCombinado / max(0.1f, contexto.sensibilidadMovimiento), 0.0f, 1.0f) * 15.0f;
  estres += constrain(gyroCombinado / max(1.0f, contexto.sensibilidadGiroscopio), 0.0f, 1.0f) * 15.0f;

  if (contexto.historicoDisponible && contexto.histEstresProm > contexto.nivelEstresPermitido) {
    estres += 10.0f;
  }

  return constrain(estres, 0.0f, 100.0f);
}

const char* obtenerEstado() {
  if (!contextoVigente()) return "SIN_CTX";
  if (nivelEstres < 30) return "BAJO";
  if (nivelEstres < contexto.nivelEstresPermitido) return "MEDIO";
  return "ALTO";
}

bool condicionCompatibleConEstres() {
  if (!contextoVigente()) return false;

  bool bpmElevado = bpm > contexto.bpmMax;
  bool spo2Normal = spo2 >= contexto.spo2Min && spo2 <= contexto.spo2Max;
  bool movimientoNoAlto = magnitudAceleracion() <= contexto.sensibilidadMovimiento &&
                          magnitudGiroscopio() <= contexto.sensibilidadGiroscopio;

  return bpmElevado && spo2Normal && movimientoNoAlto;
}

void actualizarAlertaLocal() {
  if (!contextoVigente() || !contexto.alertasHabilitadas) {
    alertaEstres = false;
    conteoBpmAlto = 0;
    conteoBpmNormal = 0;
    return;
  }

  if (bpm > contexto.bpmMax) {
    conteoBpmAlto++;
    conteoBpmNormal = 0;
  } else if (bpm > 0 && bpm <= contexto.bpmMax) {
    conteoBpmNormal++;
    if (conteoBpmNormal >= 10) {
      conteoBpmAlto = 0;
    }
  }

  if (!alertaEstres &&
      conteoBpmAlto >= LECTURAS_ALTAS_ALERTA &&
      condicionCompatibleConEstres()) {
    alertaEstres = true;
    conteoBpmNormal = 0;
  }

  if (alertaEstres && conteoBpmNormal >= LECTURAS_NORMALES_APAGADO) {
    alertaEstres = false;
    conteoBpmAlto = 0;
  }
}

// ================= ESP-NOW =================
void onDataSent(const wifi_tx_info_t *tx_info, esp_now_send_status_t status) {
  ultimoEnvioOk = (status == ESP_NOW_SEND_SUCCESS);
}

void onDataRecv(const esp_now_recv_info_t *info, const uint8_t *incomingData, int len) {
  if (len != sizeof(ContextoNodo2)) {
    Serial.print("Contexto ESP-NOW con tamano inesperado: ");
    Serial.println(len);
    return;
  }

  memcpy(&contexto, incomingData, sizeof(contexto));
  secuenciaContexto = contexto.secuencia;
  contextoRecibido = true;
  ultimoContextoMs = millis();

  Serial.println("Contexto recibido desde Nodo 2");
  Serial.print("BPM max servidor: ");
  Serial.println(contexto.bpmMax);
  Serial.print("Historico BPM prom: ");
  Serial.println(contexto.histBpmProm);
}

void iniciarEspNow() {
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();

  int redes = WiFi.scanNetworks();
  for (int i = 0; i < redes; i++) {
    if (WiFi.SSID(i) == WIFI_SSID_REFERENCIA) {
      canalEspNow = WiFi.channel(i);
      break;
    }
  }

  esp_wifi_set_channel(canalEspNow, WIFI_SECOND_CHAN_NONE);

  if (esp_now_init() != ESP_OK) {
    Serial.println("Error iniciando ESP-NOW");
    return;
  }

  esp_now_register_send_cb(onDataSent);
  esp_now_register_recv_cb(onDataRecv);

  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, MAC_NODO2, 6);
  peerInfo.channel = canalEspNow;
  peerInfo.encrypt = false;

  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    Serial.println("No se pudo registrar el peer ESP-NOW");
  }

  Serial.print("MAC Nodo 1: ");
  Serial.println(WiFi.macAddress());
  Serial.print("Canal ESP-NOW Nodo 1: ");
  Serial.println(canalEspNow);
  Serial.println("ESP-NOW iniciado");
}

void enviarDatosEspNow() {
  paquete.secuencia = ++secuenciaEnvio;
  paquete.bpm = bpm;
  paquete.spo2 = spo2;
  paquete.ax = ax;
  paquete.ay = ay;
  paquete.az = az;
  paquete.gx = gx;
  paquete.gy = gy;
  paquete.gz = gz;
  paquete.nivelEstres = nivelEstres;
  paquete.alertaActiva = alertaEstres;
  strncpy(paquete.estado, obtenerEstado(), sizeof(paquete.estado));
  paquete.estado[sizeof(paquete.estado) - 1] = '\0';

  esp_err_t resultado = esp_now_send(MAC_NODO2, (uint8_t *)&paquete, sizeof(paquete));
  if (resultado != ESP_OK) {
    Serial.print("Error enviando ESP-NOW: ");
    Serial.println(resultado);
  }
}

// ================= PANTALLA =================
void mostrarPantalla() {
  gfx->fillScreen(BLACK);

  gfx->setTextColor(WHITE);
  gfx->setTextSize(2);
  gfx->setCursor(60, 16);
  gfx->println("NODO 1");

  gfx->setTextSize(1);
  gfx->setCursor(28, 48);
  gfx->print("BPM: ");
  gfx->println(bpm, 1);

  gfx->setCursor(28, 66);
  gfx->print("SpO2: ");
  gfx->print(spo2, 0);
  gfx->println(" %");

  gfx->setCursor(28, 90);
  gfx->print("AX:");
  gfx->print(ax, 2);
  gfx->print(" AY:");
  gfx->println(ay, 2);

  gfx->setCursor(28, 108);
  gfx->print("AZ:");
  gfx->println(az, 2);

  gfx->setCursor(28, 132);
  gfx->print("GX:");
  gfx->print(gx, 1);
  gfx->print(" GY:");
  gfx->println(gy, 1);

  gfx->setCursor(28, 150);
  gfx->print("GZ:");
  gfx->println(gz, 1);

  gfx->setCursor(28, 174);
  gfx->print("Estres: ");
  gfx->print(nivelEstres, 0);
  gfx->println(" %");

  gfx->setCursor(28, 190);
  gfx->print("Hist: ");
  if (contextoVigente() && contexto.historicoDisponible) {
    gfx->print(contexto.histCantidad);
    gfx->print(" reg");
  } else {
    gfx->print("esperando");
  }

  if (alertaEstres) {
    gfx->setTextColor(RED);
    gfx->setTextSize(2);
    gfx->setCursor(34, 206);
    gfx->println("ALERTA");
    gfx->setCursor(34, 226);
    gfx->println("ESTRES");
  } else {
    if (!contextoVigente()) gfx->setTextColor(CYAN);
    else if (nivelEstres >= contexto.nivelEstresPermitido) gfx->setTextColor(RED);
    else if (nivelEstres >= 30) gfx->setTextColor(YELLOW);
    else gfx->setTextColor(GREEN);

    gfx->setCursor(28, 214);
    gfx->setTextSize(1);
    gfx->print("Estado: ");
    gfx->println(obtenerEstado());
  }
}

void mostrarSerial() {
  Serial.println("========== NODO 1 ==========");
  Serial.print("Contexto servidor: ");
  Serial.println(contextoVigente() ? "SI" : "NO");
  Serial.print("Motivo contexto: ");
  Serial.println(motivoSinContexto());
  Serial.print("Umbrales BPM min/max: ");
  Serial.print(contexto.bpmMin);
  Serial.print(" / ");
  Serial.println(contexto.bpmMax);
  Serial.print("Secuencia contexto: ");
  Serial.println(secuenciaContexto);
  Serial.print("BPM: ");
  Serial.println(bpm);
  Serial.print("SpO2: ");
  Serial.println(spo2);
  Serial.print("AX AY AZ: ");
  Serial.print(ax);
  Serial.print(", ");
  Serial.print(ay);
  Serial.print(", ");
  Serial.println(az);
  Serial.print("GX GY GZ: ");
  Serial.print(gx);
  Serial.print(", ");
  Serial.print(gy);
  Serial.print(", ");
  Serial.println(gz);
  Serial.print("Estres calculado con historico: ");
  Serial.println(nivelEstres);
  Serial.print("Estado: ");
  Serial.println(obtenerEstado());
  Serial.print("Alerta: ");
  Serial.println(alertaEstres ? "ALERTA ESTRES" : "NO");
  Serial.print("ESP-NOW ultimo envio: ");
  Serial.println(ultimoEnvioOk ? "OK" : "PENDIENTE/FALLO");
  Serial.println("============================");
}

// ================= SETUP =================
void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println("Iniciando Nodo 1 ESP-NOW...");

  pinMode(LCD_BL, OUTPUT);
  digitalWrite(LCD_BL, HIGH);

  gfx->begin();
  gfx->fillScreen(BLACK);
  gfx->setTextColor(WHITE);
  gfx->setTextSize(2);
  gfx->setCursor(35, 100);
  gfx->println("Iniciando...");

  Wire.begin(SDA_MAX30100, SCL_MAX30100);
  Wire.setClock(100000);

  WireIMU.begin(SDA_IMU, SCL_IMU);
  WireIMU.setClock(100000);

  iniciarMAX30100();
  iniciarQMI8658();
  iniciarEspNow();

  gfx->fillScreen(BLACK);
  gfx->setTextColor(GREEN);
  gfx->setTextSize(2);
  gfx->setCursor(60, 100);
  gfx->println("LISTO");
  delay(1000);
}

// ================= LOOP =================
void loop() {
  unsigned long tiempoActual = millis();

  if (tiempoActual - tiempoAnteriorLectura >= INTERVALO_LECTURA) {
    tiempoAnteriorLectura = tiempoActual;

    readMAX30100FIFO(irValue, redValue);
    calcularBPM();
    calcularSpO2Simple();
    leerIMU();
    nivelEstres = calcularEstres();
    actualizarAlertaLocal();
  }

  if (tiempoActual - tiempoAnteriorPantalla >= INTERVALO_PANTALLA) {
    tiempoAnteriorPantalla = tiempoActual;
    mostrarSerial();
    mostrarPantalla();
  }

  if (tiempoActual - tiempoAnteriorEnvio >= INTERVALO_ENVIO) {
    tiempoAnteriorEnvio = tiempoActual;
    enviarDatosEspNow();
  }
}
