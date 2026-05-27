#include <Arduino.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <math.h>
#include <string.h>

// ================= WIFI =================
const char* ssid = "Pruebaesp32";
const char* password = "12345678";

// ================= SERVER XAMPP =================
const char* serverGuardar =
  "http://10.127.109.182/monitoreo_conductor/guardar_datos.php";

const char* serverUmbrales =
  "http://10.127.109.182/monitoreo_conductor/obtener_umbrales.php";

const char* serverHistorico =
  "http://10.127.109.182/monitoreo_conductor/historico_promedios.php?minutos=5";

// ================= ACTUADORES =================
// Conectar motores mediante transistor/driver, no directamente al pin del ESP32.
const int MOTOR_1_PIN = 33;
const int MOTOR_2_PIN = 34;
const int LED_ALERTA_PIN = 35;

// ================= ESTRUCTURAS ESP-NOW =================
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

DatosNodo1 datosRecibidos;
ContextoNodo2 contexto;
bool datosNuevos = false;
bool nodo1Registrado = false;
uint8_t macNodo1[6] = {0};
uint32_t secuenciaContexto = 0;

// ================= ESTADO =================
bool alertaActiva = false;
bool motoresActivos = false;

unsigned long ultimoEnvioServidor = 0;
unsigned long ultimaLecturaUmbrales = 0;
unsigned long ultimaLecturaHistorico = 0;
unsigned long ultimoEnvioContexto = 0;
unsigned long ultimoDatoRecibido = 0;
unsigned long ultimoAvisoSinDatos = 0;

const unsigned long INTERVALO_ENVIO_SERVIDOR = 1000;
const unsigned long INTERVALO_UMBRALES = 15000;
const unsigned long INTERVALO_HISTORICO = 5000;
const unsigned long INTERVALO_CONTEXTO = 1000;
const unsigned long INTERVALO_AVISO_SIN_DATOS = 5000;
const unsigned long TIMEOUT_DATOS = 10000;

// ================= UTILIDADES =================
float magnitudAceleracion(const DatosNodo1 &datos) {
  return sqrt(datos.ax * datos.ax + datos.ay * datos.ay + datos.az * datos.az);
}

float magnitudGiroscopio(const DatosNodo1 &datos) {
  return sqrt(datos.gx * datos.gx + datos.gy * datos.gy + datos.gz * datos.gz);
}

bool leerBoolTexto(String texto) {
  texto.trim();
  texto.toLowerCase();
  return texto == "1" || texto == "true" || texto == "si" || texto == "on";
}

float extraerFloat(String payload, const char* clave, float valorActual) {
  String keyJson = String("\"") + clave + "\"";
  int pos = payload.indexOf(keyJson);

  if (pos >= 0) {
    pos = payload.indexOf(':', pos);
  } else {
    pos = payload.indexOf(String(clave) + "=");
    if (pos >= 0) pos = payload.indexOf('=', pos);
  }

  if (pos < 0) return valorActual;

  int inicio = pos + 1;
  while (inicio < payload.length() &&
         (payload[inicio] == ' ' || payload[inicio] == '"' || payload[inicio] == '\'')) {
    inicio++;
  }

  int fin = inicio;
  while (fin < payload.length() &&
         (isDigit(payload[fin]) || payload[fin] == '.' || payload[fin] == '-')) {
    fin++;
  }

  if (fin <= inicio) return valorActual;
  return payload.substring(inicio, fin).toFloat();
}

bool extraerBool(String payload, const char* clave, bool valorActual) {
  String keyJson = String("\"") + clave + "\"";
  int pos = payload.indexOf(keyJson);

  if (pos >= 0) {
    pos = payload.indexOf(':', pos);
  } else {
    pos = payload.indexOf(String(clave) + "=");
    if (pos >= 0) pos = payload.indexOf('=', pos);
  }

  if (pos < 0) return valorActual;

  int inicio = pos + 1;
  while (inicio < payload.length() &&
         (payload[inicio] == ' ' || payload[inicio] == '"' || payload[inicio] == '\'')) {
    inicio++;
  }

  int fin = inicio;
  while (fin < payload.length() &&
         payload[fin] != ',' && payload[fin] != '&' &&
         payload[fin] != '}' && payload[fin] != '"' && payload[fin] != '\'') {
    fin++;
  }

  return leerBoolTexto(payload.substring(inicio, fin));
}

bool extraerPromedioCampo(String payload, const char* clave, float &promedio, uint16_t &cantidad) {
  String keyJson = String("\"") + clave + "\"";
  String keyHtml = String(clave);
  int pos = 0;
  float suma = 0;
  uint16_t n = 0;

  while (pos >= 0 && pos < payload.length()) {
    int keyPos = payload.indexOf(keyJson, pos);
    if (keyPos < 0) keyPos = payload.indexOf(keyHtml, pos);
    if (keyPos < 0) break;

    int sep = payload.indexOf(':', keyPos);
    int sep2 = payload.indexOf('=', keyPos);
    if (sep < 0 || (sep2 >= 0 && sep2 < sep)) sep = sep2;
    if (sep < 0) break;

    int inicio = sep + 1;
    while (inicio < payload.length() &&
           !isDigit(payload[inicio]) && payload[inicio] != '-' && payload[inicio] != '.') {
      inicio++;
    }

    int fin = inicio;
    while (fin < payload.length() &&
           (isDigit(payload[fin]) || payload[fin] == '.' || payload[fin] == '-')) {
      fin++;
    }

    if (fin > inicio) {
      suma += payload.substring(inicio, fin).toFloat();
      n++;
    }

    pos = fin + 1;
  }

  if (n == 0) return false;

  promedio = suma / n;
  cantidad = n;
  return true;
}

// ================= WIFI =================
void conectarWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);

  Serial.print("Conectando Nodo 2 a WiFi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }

  Serial.println();
  Serial.println("WiFi conectado");
  Serial.print("IP Nodo 2: ");
  Serial.println(WiFi.localIP());
  Serial.print("MAC Nodo 2: ");
  Serial.println(WiFi.macAddress());
  Serial.print("Canal WiFi/ESP-NOW: ");
  Serial.println(WiFi.channel());
}

void verificarWiFi() {
  if (WiFi.status() == WL_CONNECTED) return;

  Serial.println("WiFi desconectado, reconectando...");
  WiFi.disconnect();
  WiFi.begin(ssid, password);
}

// ================= SERVIDOR: UMBRALES E HISTORICO =================
void cargarUmbralesServidor() {
  if (WiFi.status() != WL_CONNECTED) return;

  HTTPClient http;
  http.begin(serverUmbrales);
  http.setTimeout(5000);

  int codigo = http.GET();
  if (codigo == 200) {
    String respuesta = http.getString();

    contexto.bpmMin = extraerFloat(respuesta, "bpm_min", contexto.bpmMin);
    contexto.bpmMin = extraerFloat(respuesta, "bpm_minimo", contexto.bpmMin);
    contexto.bpmMax = extraerFloat(respuesta, "bpm_max", contexto.bpmMax);
    contexto.bpmMax = extraerFloat(respuesta, "bpm_maximo", contexto.bpmMax);
    contexto.bpmMax = extraerFloat(respuesta, "bpmAlto", contexto.bpmMax);
    contexto.spo2Min = extraerFloat(respuesta, "spo2_min", contexto.spo2Min);
    contexto.spo2Min = extraerFloat(respuesta, "spo2_minimo", contexto.spo2Min);
    contexto.spo2Min = extraerFloat(respuesta, "spo2Bajo", contexto.spo2Min);
    contexto.spo2Max = extraerFloat(respuesta, "spo2_max", contexto.spo2Max);
    contexto.spo2Max = extraerFloat(respuesta, "spo2_maximo", contexto.spo2Max);
    contexto.sensibilidadMovimiento = extraerFloat(respuesta, "sensibilidad_movimiento", contexto.sensibilidadMovimiento);
    contexto.sensibilidadMovimiento = extraerFloat(respuesta, "movimiento_max", contexto.sensibilidadMovimiento);
    contexto.sensibilidadMovimiento = extraerFloat(respuesta, "aceleracionAlta", contexto.sensibilidadMovimiento);
    contexto.sensibilidadGiroscopio = extraerFloat(respuesta, "sensibilidad_giroscopio", contexto.sensibilidadGiroscopio);
    contexto.sensibilidadGiroscopio = extraerFloat(respuesta, "giroscopio_max", contexto.sensibilidadGiroscopio);
    contexto.sensibilidadGiroscopio = extraerFloat(respuesta, "giroAlto", contexto.sensibilidadGiroscopio);
    contexto.nivelEstresPermitido = extraerFloat(respuesta, "nivel_estres_permitido", contexto.nivelEstresPermitido);
    contexto.nivelEstresPermitido = extraerFloat(respuesta, "estres_max", contexto.nivelEstresPermitido);
    contexto.alertasHabilitadas = extraerBool(respuesta, "alertas_habilitadas", contexto.alertasHabilitadas);
    contexto.alertasHabilitadas = extraerBool(respuesta, "alertas", contexto.alertasHabilitadas);
    contexto.motoresHabilitados = extraerBool(respuesta, "motores_habilitados", contexto.motoresHabilitados);
    contexto.motoresHabilitados = extraerBool(respuesta, "motores", contexto.motoresHabilitados);

    Serial.println("Umbrales actualizados desde obtener_umbrales.php");
    Serial.print("BPM min/max: ");
    Serial.print(contexto.bpmMin);
    Serial.print(" / ");
    Serial.println(contexto.bpmMax);
    Serial.print("SpO2 min/max: ");
    Serial.print(contexto.spo2Min);
    Serial.print(" / ");
    Serial.println(contexto.spo2Max);
    Serial.print("Movimiento/Giro max: ");
    Serial.print(contexto.sensibilidadMovimiento);
    Serial.print(" / ");
    Serial.println(contexto.sensibilidadGiroscopio);
    Serial.print("Estres permitido: ");
    Serial.println(contexto.nivelEstresPermitido);
  } else {
    Serial.print("No se pudieron leer umbrales. HTTP: ");
    Serial.println(codigo);
  }

  http.end();
}

void cargarHistoricoServidor() {
  if (WiFi.status() != WL_CONNECTED) return;

  HTTPClient http;
  http.begin(serverHistorico);
  http.setTimeout(8000);

  int codigo = http.GET();
  if (codigo == 200) {
    String respuesta = http.getString();

    contexto.histCantidad = (uint16_t)extraerFloat(respuesta, "cantidad", contexto.histCantidad);
    contexto.histBpmProm = extraerFloat(respuesta, "bpm_prom", contexto.histBpmProm);
    contexto.histSpo2Prom = extraerFloat(respuesta, "spo2_prom", contexto.histSpo2Prom);
    contexto.histAccProm = extraerFloat(respuesta, "acc_prom", contexto.histAccProm);
    contexto.histGyroProm = extraerFloat(respuesta, "gyro_prom", contexto.histGyroProm);
    contexto.histEstresProm = extraerFloat(respuesta, "estres_prom", contexto.histEstresProm);
    contexto.historicoDisponible = extraerBool(respuesta, "ok", false) && contexto.histCantidad > 0;

    Serial.print("Historico actualizado. Registros detectados: ");
    Serial.println(contexto.histCantidad);
  } else {
    Serial.print("No se pudo leer historico. HTTP: ");
    Serial.println(codigo);
  }

  http.end();
}

// ================= ESP-NOW =================
void registrarPeerNodo1(const uint8_t *mac) {
  if (esp_now_is_peer_exist(mac)) {
    nodo1Registrado = true;
    return;
  }

  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, mac, 6);
  peerInfo.channel = WiFi.channel();
  peerInfo.encrypt = false;

  if (esp_now_add_peer(&peerInfo) == ESP_OK) {
    nodo1Registrado = true;
    Serial.println("Nodo 1 registrado como peer ESP-NOW");
  } else {
    Serial.println("No se pudo registrar Nodo 1 como peer");
  }
}

void enviarContextoNodo1() {
  if (!nodo1Registrado) return;

  contexto.secuencia = ++secuenciaContexto;
  esp_err_t resultado = esp_now_send(macNodo1, (uint8_t *)&contexto, sizeof(contexto));

  if (resultado != ESP_OK) {
    Serial.print("Error enviando contexto al Nodo 1: ");
    Serial.println(resultado);
  }
}

void onDataRecv(const esp_now_recv_info_t *info, const uint8_t *incomingData, int len) {
  if (len != sizeof(DatosNodo1)) {
    Serial.print("Paquete ESP-NOW con tamano inesperado: ");
    Serial.println(len);
    return;
  }

  memcpy(&datosRecibidos, incomingData, sizeof(datosRecibidos));
  memcpy(macNodo1, info->src_addr, 6);
  registrarPeerNodo1(macNodo1);
  datosNuevos = true;
  ultimoDatoRecibido = millis();
}

void iniciarEspNow() {
  if (esp_now_init() != ESP_OK) {
    Serial.println("Error iniciando ESP-NOW");
    return;
  }

  esp_now_register_recv_cb(onDataRecv);
  Serial.println("ESP-NOW listo para recibir datos del Nodo 1");
}

// ================= ALERTAS / ACTUADORES =================
void actualizarActuadores() {
  alertaActiva = datosRecibidos.alertaActiva;
  motoresActivos = alertaActiva &&
                   contexto.motoresHabilitados &&
                   datosRecibidos.nivelEstres >= contexto.nivelEstresPermitido;

  digitalWrite(MOTOR_1_PIN, motoresActivos ? HIGH : LOW);
  digitalWrite(MOTOR_2_PIN, motoresActivos ? HIGH : LOW);
  digitalWrite(LED_ALERTA_PIN, alertaActiva ? HIGH : LOW);
}

void procesarDatosRecibidos() {
  actualizarActuadores();

  Serial.println("===== DATOS NODO 1 RECIBIDOS =====");
  Serial.print("Secuencia: ");
  Serial.println(datosRecibidos.secuencia);
  Serial.print("BPM: ");
  Serial.println(datosRecibidos.bpm);
  Serial.print("SpO2: ");
  Serial.println(datosRecibidos.spo2);
  Serial.print("Estres calculado por Nodo 1: ");
  Serial.println(datosRecibidos.nivelEstres);
  Serial.print("Estado: ");
  Serial.println(datosRecibidos.estado);
  Serial.print("Alerta: ");
  Serial.println(alertaActiva ? "ALERTA ESTRES" : "NO");
  Serial.print("Motores: ");
  Serial.println(motoresActivos ? "ACTIVOS" : "INACTIVOS");
  Serial.println("==================================");
}

// ================= SERVIDOR: GUARDADO =================
void enviarServidor() {
  if (WiFi.status() != WL_CONNECTED) {
    verificarWiFi();
    return;
  }

  HTTPClient http;
  http.begin(serverGuardar);
  http.setTimeout(10000);
  http.addHeader("Content-Type", "application/x-www-form-urlencoded");

  String postData =
    "bpm=" + String(datosRecibidos.bpm, 2) +
    "&spo2=" + String(datosRecibidos.spo2, 2) +
    "&ax=" + String(datosRecibidos.ax, 3) +
    "&ay=" + String(datosRecibidos.ay, 3) +
    "&az=" + String(datosRecibidos.az, 3) +
    "&gx=" + String(datosRecibidos.gx, 3) +
    "&gy=" + String(datosRecibidos.gy, 3) +
    "&gz=" + String(datosRecibidos.gz, 3) +
    "&estres=" + String(datosRecibidos.nivelEstres, 2) +
    "&estado=" + String(datosRecibidos.estado) +
    "&alerta=" + String(alertaActiva ? 1 : 0) +
    "&motores=" + String(motoresActivos ? 1 : 0) +
    "&secuencia=" + String(datosRecibidos.secuencia);

  Serial.println("Enviando datos al servidor:");
  Serial.println(postData);

  int httpResponseCode = http.POST(postData);
  Serial.print("HTTP: ");
  Serial.println(httpResponseCode);

  if (httpResponseCode > 0) {
    Serial.println(http.getString());
  } else {
    Serial.print("Error HTTP: ");
    Serial.println(http.errorToString(httpResponseCode));
  }

  http.end();
}

// ================= SETUP =================
void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println("Iniciando Nodo 2 ESP-NOW + WiFi + Servidor...");

  memset(&contexto, 0, sizeof(contexto));
  contexto.bpmMin = 50.0;
  contexto.bpmMax = 120.0;
  contexto.spo2Min = 95.0;
  contexto.spo2Max = 100.0;
  contexto.sensibilidadMovimiento = 1.8;
  contexto.sensibilidadGiroscopio = 150.0;
  contexto.nivelEstresPermitido = 60.0;
  contexto.alertasHabilitadas = true;
  contexto.motoresHabilitados = true;

  pinMode(MOTOR_1_PIN, OUTPUT);
  pinMode(MOTOR_2_PIN, OUTPUT);
  pinMode(LED_ALERTA_PIN, OUTPUT);
  digitalWrite(MOTOR_1_PIN, LOW);
  digitalWrite(MOTOR_2_PIN, LOW);
  digitalWrite(LED_ALERTA_PIN, LOW);

  conectarWiFi();
  iniciarEspNow();
  cargarUmbralesServidor();
  cargarHistoricoServidor();

  Serial.println("Nodo 2 listo");
}

// ================= LOOP =================
void loop() {
  unsigned long ahora = millis();

  verificarWiFi();

  if (ahora - ultimaLecturaUmbrales >= INTERVALO_UMBRALES) {
    ultimaLecturaUmbrales = ahora;
    cargarUmbralesServidor();
  }

  if (ahora - ultimaLecturaHistorico >= INTERVALO_HISTORICO) {
    ultimaLecturaHistorico = ahora;
    cargarHistoricoServidor();
  }

  if (datosNuevos) {
    datosNuevos = false;
    procesarDatosRecibidos();
  }

  if (ultimoDatoRecibido == 0 && ahora - ultimoAvisoSinDatos >= INTERVALO_AVISO_SIN_DATOS) {
    ultimoAvisoSinDatos = ahora;
    Serial.println("Esperando datos ESP-NOW del Nodo 1...");
  }

  if (nodo1Registrado && ahora - ultimoEnvioContexto >= INTERVALO_CONTEXTO) {
    ultimoEnvioContexto = ahora;
    enviarContextoNodo1();
  }

  if (ultimoDatoRecibido > 0 &&
      ahora - ultimoDatoRecibido > TIMEOUT_DATOS &&
      (alertaActiva || motoresActivos)) {
    alertaActiva = false;
    motoresActivos = false;
    digitalWrite(MOTOR_1_PIN, LOW);
    digitalWrite(MOTOR_2_PIN, LOW);
    digitalWrite(LED_ALERTA_PIN, LOW);
    Serial.println("Sin datos recientes: alerta y motores desactivados");
  }

  if (ultimoDatoRecibido > 0 &&
      ahora - ultimoEnvioServidor >= INTERVALO_ENVIO_SERVIDOR) {
    ultimoEnvioServidor = ahora;
    enviarServidor();
  }

  delay(10);
}
