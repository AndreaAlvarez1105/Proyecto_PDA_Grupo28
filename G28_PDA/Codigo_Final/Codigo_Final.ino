// v4 - WIM dinamico + Telemetria IoT (Adafruit IO via MQTT):

#include "HX711.h"
#include <Preferences.h>
#include <Wire.h>
#include <U8g2lib.h>
#include <math.h>
#include <WiFi.h>
#include "Adafruit_MQTT.h"
#include "Adafruit_MQTT_Client.h"

#define WIFI_SSID       "--------"
#define WIFI_PASS       "--------"

#define AIO_SERVER      "io.adafruit.com"
#define AIO_SERVERPORT  1883
#define AIO_USERNAME    "AndreaAlvarez"
#define AIO_KEY         "--------"

WiFiClient wifiClient;
Adafruit_MQTT_Client mqtt(&wifiClient, AIO_SERVER, AIO_SERVERPORT, AIO_USERNAME, AIO_KEY);

Adafruit_MQTT_Publish feedPeso      = Adafruit_MQTT_Publish(&mqtt, AIO_USERNAME "/feeds/peso-kg");
Adafruit_MQTT_Publish feedVelocidad = Adafruit_MQTT_Publish(&mqtt, AIO_USERNAME "/feeds/velocidad-ms");
Adafruit_MQTT_Publish feedConteo    = Adafruit_MQTT_Publish(&mqtt, AIO_USERNAME "/feeds/conteo-camiones");
Adafruit_MQTT_Publish feedEstado    = Adafruit_MQTT_Publish(&mqtt, AIO_USERNAME "/feeds/estado-vmt");

U8G2_SH1106_128X64_NONAME_F_HW_I2C oled(U8G2_R0, U8X8_PIN_NONE);  

// --- PINES ---
const int PIN_DT        = 4;
const int PIN_SCK       = 5;
const int PIN_SDA       = 21;
const int PIN_SCL       = 22;
const int PIN_IR1       = 32;  // x = 10 cm
const int PIN_IR2       = 33;  // x = 40 cm
const int PIN_IR3       = 25;  // x = 82 cm
const int PIN_IR4       = 26;  // x = 105 cm
const int PIN_BUZZER    = 27;
const int PIN_LED_VERDE = 18;
const int PIN_LED_ROJO  = 19;

const int NUM_IR = 4;
const int PIN_IR[NUM_IR] = {PIN_IR1, PIN_IR2, PIN_IR3, PIN_IR4};

const int  IR_DETECTA    = LOW;
const bool BUZZER_ACTIVO = false;

const float FACTOR_POR_DEFECTO = -279.8540f;
const float ZONA_MUERTA_G      = 0.5f;

const float DIST_IR1_IR2_M = 0.30f;
const float DIST_IR2_IR3_M = 0.42f;   // 82 - 40 cm
const float DIST_IR3_IR4_M = 0.23f;   // 105 - 82 cm
const float PESO_MAXIMO_G     = 6000.0f; // Limite operativo: 6.00 kg
const float VELOCIDAD_MAX_MS  = 0.50f;
const float VEL_FISICA_MAX_MS = 2.0f;    // el camion NUNCA va mas rapido que esto (descarta ruido)

// Tiempo minimo fisicamente posible entre sensores (si un IR dispara antes, es ruido)
const unsigned long MIN_MS_IR1_IR2 = (unsigned long)(DIST_IR1_IR2_M / VEL_FISICA_MAX_MS * 1000.0f);
const unsigned long MIN_MS_IR2_IR3 = (unsigned long)(DIST_IR2_IR3_M / VEL_FISICA_MAX_MS * 1000.0f);
const unsigned long MIN_MS_IR3_IR4 = (unsigned long)(DIST_IR3_IR4_M / VEL_FISICA_MAX_MS * 1000.0f);

const unsigned long IR_DEBOUNCE_MS   = 30;    // un IR debe estar estable 30 ms para contar
const unsigned long IR_ATASCADO_MS   = 4000;  // IR activo mas de 4 s en reposo = atascado

// Ventana de pesaje alrededor del instante en que IR3 dispara.
// PREVIA: muestras de los ms ANTES de IR3 
// POSTERIOR: ms DESPUES de IR3 (el camion ya esta saliendo
const unsigned long VENTANA_PREVIA_MS    = 300;
const unsigned long VENTANA_POSTERIOR_MS = 0;
const int           MIN_MUESTRAS_PESO    = 2;

const unsigned long TIMEOUT_PASO_MS   = 10000;
const unsigned long HOLD_RESULTADO_MS = 12000; 
const unsigned long MAX_MOSTRANDO_MS  = 15000; 
const unsigned long MQTT_PING_MS      = 15000; 

const bool DEBUG_MUESTRAS = true;  // imprime la curva de peso durante cada paso

HX711 bascula;
Preferences prefs;

long  offsetCero = 0;
float factorCalibracion = FACTOR_POR_DEFECTO;

enum Estado { E_IR1, E_IR2, E_IR3, E_PESANDO, E_IR4, E_MOSTRANDO };
Estado estado = E_IR1;

unsigned long t1 = 0, t2 = 0, tIR3 = 0, tUltimoPaso = 0, tMostrado = 0, tUltimoPing = 0;
unsigned long conteoCamiones = 0;

float velocidadMs = 0.0f;
float pesoCapturadoG = 0.0f;
bool  pesoValido = false;
bool  ir4Visto = false;
bool  modoPruebaIR = false;
int   atascoActual = -1;

// Estado filtrado de los IR
bool irOcupado[NUM_IR];
bool irCrudoPrev[NUM_IR];
bool irFlanco[NUM_IR];              // true solo en la vuelta en que pasa de libre a ocupado
unsigned long irCambio[NUM_IR];     // instante del ultimo cambio crudo
unsigned long irTFlanco[NUM_IR];    // instante real del flanco (antes del antirruido)

// Buffer 
const int BUF_N = 64;
long bufCrudo[BUF_N];
unsigned long bufT[BUF_N];
int bufIdx = 0, bufCont = 0;

// Declaracion adelantada para usar en telemetria
void mostrarEstadoOLED(const char* linea1, const char* linea2);

// =========================================================================
// TELEMETRIA WI-FI + ADAFRUIT IO (MQTT)
// =========================================================================
void conectarWiFi() {
  Serial.print("[WIFI] Conectando a ");
  Serial.print(WIFI_SSID);
  mostrarEstadoOLED("Conectando WiFi", WIFI_SSID);

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  int intentos = 0;
  while (WiFi.status() != WL_CONNECTED && intentos < 20) { // max ~10 s
    delay(500);
    Serial.print(".");
    intentos++;
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("[WIFI] Conectado. IP: ");
    Serial.println(WiFi.localIP());
  } else {
    Serial.println("[WIFI] No se pudo conectar. El sistema operara en modo local.");
  }
}

bool asegurarMQTT() {
  if (WiFi.status() != WL_CONNECTED) return false;
  if (mqtt.connected()) return true;

  Serial.print("[AIO] Conectando a Adafruit IO... ");
  int8_t ret;
  uint8_t reintentos = 2; // limite corto para no bloquear el sistema
  while ((ret = mqtt.connect()) != 0) {
    Serial.println(mqtt.connectErrorString(ret));
    mqtt.disconnect();
    if (--reintentos == 0) {
      Serial.println("[AIO] Sin conexion MQTT por ahora.");
      return false;
    }
    delay(400);
  }
  Serial.println("OK.");
  return true;
}

void mantenerMQTTEnReposo(unsigned long ahora) {
  if (WiFi.status() != WL_CONNECTED) return;
  if (!mqtt.connected()) return;
  if (ahora - tUltimoPing >= MQTT_PING_MS) {
    tUltimoPing = ahora;
    if (!mqtt.ping()) {
      mqtt.disconnect();
    }
  }
}

void publicarAdafruitIO(float pesoG, float velMs, unsigned long conteo, const char* estadoTxt) {
  if (!asegurarMQTT()) {
    Serial.println("[AIO] Publicacion omitida (sin conexion).");
    return;
  }

  double pesoKg = (double)(pesoG / 1000.0f);
  bool okPeso   = feedPeso.publish(pesoKg, 2);
  bool okVel    = feedVelocidad.publish((double)velMs, 2);
  bool okConteo = feedConteo.publish((uint32_t)conteo);
  bool okEstado = feedEstado.publish(estadoTxt);

  tUltimoPing = millis();

  if (okPeso && okVel && okConteo && okEstado) {
    Serial.println("[AIO] 4 feeds publicados correctamente (peso-kg, velocidad-ms, conteo-camiones, estado-vmt).");
  } else {
    Serial.printf("[AIO] Error parcial al publicar -> peso:%d vel:%d conteo:%d estado:%d\n",
                  okPeso, okVel, okConteo, okEstado);
  }
}

// =========================================================================
// PESAJE BLOQUEANTE (solo para setup y comandos del monitor serial)
// =========================================================================
bool leerCrudoFiltrado(int muestras, int descartarPorLado, double &promedioOut) {
  if (muestras > 50) muestras = 50;
  if (descartarPorLado * 2 >= muestras) descartarPorLado = 0;

  long buf[50];
  int capturadas = 0;
  for (int i = 0; i < muestras; i++) {
    if (bascula.wait_ready_timeout(300)) buf[capturadas++] = bascula.read();
  }
  if (capturadas < (descartarPorLado * 2 + 1)) return false;

  for (int i = 1; i < capturadas; i++) {
    long clave = buf[i];
    int j = i - 1;
    while (j >= 0 && buf[j] > clave) { buf[j + 1] = buf[j]; j--; }
    buf[j + 1] = clave;
  }
  int inicio = descartarPorLado;
  int fin = capturadas - descartarPorLado;
  double suma = 0.0;
  for (int i = inicio; i < fin; i++) suma += (double)buf[i];
  promedioOut = suma / (double)(fin - inicio);
  return true;
}

bool leerGramosFiltrados(int muestras, int descartarPorLado, float &gramosOut) {
  double crudo = 0.0;
  if (!leerCrudoFiltrado(muestras, descartarPorLado, crudo)) return false;
  double neto = crudo - (double)offsetCero;
  float g = (float)(neto / (double)factorCalibracion);
  if (fabs(g) < ZONA_MUERTA_G) g = 0.0f;
  gramosOut = g;
  return true;
}

void tararFiltrado() {
  Serial.println("[INFO] Tarando (~2.5 s)... no toques la plancha.");
  double crudo = 0.0;
  if (leerCrudoFiltrado(25, 5, crudo)) {
    offsetCero = (long)round(crudo);
    bascula.set_offset(offsetCero);
    Serial.println("[OK] Cero actualizado.\n");
  } else {
    Serial.println("[ERROR] Fallo al leer HX711 durante la tara.\n");
  }
}

void guardarFactorNVS(float nuevoFactor) {
  factorCalibracion = nuevoFactor;
  prefs.putFloat("factor", factorCalibracion);
  Serial.print("[NVS] Factor guardado permanentemente: ");
  Serial.println(factorCalibracion, 6);
}

// =========================================================================
// LEDs, BUZZER Y OLED
// =========================================================================
void apagarLEDs() {
  digitalWrite(PIN_LED_VERDE, LOW);
  digitalWrite(PIN_LED_ROJO, LOW);
}

void sonarBuzzer(int freqHz, int duracionMs) {
  if (BUZZER_ACTIVO) {
    digitalWrite(PIN_BUZZER, HIGH);
    delay(duracionMs);
    digitalWrite(PIN_BUZZER, LOW);
  } else {
    tone(PIN_BUZZER, freqHz);
    delay(duracionMs);
    noTone(PIN_BUZZER);
  }
}

void alertaPasoOK() {
  digitalWrite(PIN_LED_ROJO, LOW);
  digitalWrite(PIN_LED_VERDE, HIGH);
  sonarBuzzer(3000, 120);
}

void alertaInfraccion() {
  digitalWrite(PIN_LED_VERDE, LOW);
  digitalWrite(PIN_LED_ROJO, HIGH);
  for (int i = 0; i < 3; i++) {
    sonarBuzzer(3800, 150);
    delay(100);
  }
}

void probarLEDs() {
  Serial.println("[TEST] LED verde (GPIO 18) 1 s...");
  digitalWrite(PIN_LED_VERDE, HIGH); delay(1000); digitalWrite(PIN_LED_VERDE, LOW);
  Serial.println("[TEST] LED rojo (GPIO 19) 1 s...");
  digitalWrite(PIN_LED_ROJO, HIGH);  delay(1000); digitalWrite(PIN_LED_ROJO, LOW);
  sonarBuzzer(3000, 150);
  Serial.println("[TEST] Fin.\n");
}

void mostrarEstadoOLED(const char* linea1, const char* linea2) {
  oled.clearBuffer();
  oled.setFont(u8g2_font_6x13B_tr);
  oled.drawStr(0, 14, "CONTROL WIM - VMT");
  oled.drawHLine(0, 18, 128);
  oled.setFont(u8g2_font_6x13_tr);
  oled.drawStr(0, 38, linea1);
  oled.drawStr(0, 56, linea2);
  oled.sendBuffer();
}

void mostrarResultadoOLED(float pesoG, float velMs, const char* estadoTxt) {
  char bufPeso[28];
  char bufVel[28];
  snprintf(bufPeso, sizeof(bufPeso), "Peso: %.2f kg", pesoG / 1000.0f);
  snprintf(bufVel,  sizeof(bufVel),  "Vel:  %.2f m/s", velMs);

  oled.clearBuffer();
  oled.setFont(u8g2_font_6x13B_tr);
  oled.drawStr(0, 13, "CONTROL WIM - VMT");
  oled.drawHLine(0, 17, 128);
  oled.setFont(u8g2_font_7x14_tr);
  oled.drawStr(0, 34, bufPeso);
  oled.drawStr(0, 49, bufVel);
  oled.setFont(u8g2_font_6x13B_tr);
  oled.drawStr(0, 63, estadoTxt);
  oled.sendBuffer();
}

// =========================================================================
// SENSORES IR (antirruido + flancos) Y MUESTREO CONTINUO DEL HX711
// =========================================================================
void inicializarIR() {
  unsigned long ahora = millis();
  for (int i = 0; i < NUM_IR; i++) {
    bool crudo = (digitalRead(PIN_IR[i]) == IR_DETECTA);
    irCrudoPrev[i] = crudo;
    irOcupado[i] = crudo;
    irFlanco[i] = false;
    irCambio[i] = ahora;
    irTFlanco[i] = ahora;
  }
}

void actualizarIR() {
  unsigned long ahora = millis();
  for (int i = 0; i < NUM_IR; i++) {
    irFlanco[i] = false;
    bool crudo = (digitalRead(PIN_IR[i]) == IR_DETECTA);
    if (crudo != irCrudoPrev[i]) {
      irCrudoPrev[i] = crudo;
      irCambio[i] = ahora;
    } else if (crudo != irOcupado[i] && (ahora - irCambio[i]) >= IR_DEBOUNCE_MS) {
      irOcupado[i] = crudo;
      if (crudo) {
        irFlanco[i] = true;
        irTFlanco[i] = irCambio[i];   //instante en que realmente empezo la deteccion
      }
    }
  }
}

// Lee el HX711 sin bloquear: solo si ya hay dato listo.
void muestrearHX711() {
  if (!bascula.is_ready()) return;
  long v = bascula.read();
  unsigned long ahora = millis();
  bufCrudo[bufIdx] = v;
  bufT[bufIdx] = ahora;
  bufIdx = (bufIdx + 1) % BUF_N;
  if (bufCont < BUF_N) bufCont++;

  if (DEBUG_MUESTRAS && estado != E_IR1 && estado != E_MOSTRANDO) {
    float g = (float)(((double)v - (double)offsetCero) / (double)factorCalibracion);
    Serial.printf("[W] t=%lu ms  %.1f g\n", ahora - t1, g);
  }
}

// Mediana de las muestras dentro de la ventana alrededor de tIR3.
bool pesoDeVentana(float &gOut) {
  long v[BUF_N];
  int n = 0;
  for (int i = 0; i < bufCont; i++) {
    long rel = (long)(bufT[i] - tIR3);
    if (rel >= -(long)VENTANA_PREVIA_MS && rel <= (long)VENTANA_POSTERIOR_MS) v[n++] = bufCrudo[i];
  }
  Serial.print("  -> muestras usadas en la ventana: "); Serial.println(n);
  if (n < MIN_MUESTRAS_PESO) return false;

  for (int i = 1; i < n; i++) {
    long clave = v[i];
    int j = i - 1;
    while (j >= 0 && v[j] > clave) { v[j + 1] = v[j]; j--; }
    v[j + 1] = clave;
  }
  double crudo = (n % 2) ? (double)v[n / 2] : ((double)v[n / 2 - 1] + (double)v[n / 2]) / 2.0;
  float g = (float)((crudo - (double)offsetCero) / (double)factorCalibracion);
  if (fabs(g) < ZONA_MUERTA_G) g = 0.0f;
  gOut = g;
  return true;
}

// Avisa en la OLED si algun IR queda activo "para siempre" (cable suelto, sensibilidad, luz...).
void detectarAtascos(unsigned long ahora) {
  int s = -1;
  for (int i = 0; i < NUM_IR; i++) {
    if (irOcupado[i] && (ahora - irCambio[i]) > IR_ATASCADO_MS) { s = i; break; }
  }
  if (s != atascoActual) {
    atascoActual = s;
    if (s >= 0) {
      char b[24];
      snprintf(b, sizeof(b), "IR%d siempre activo", s + 1);
      mostrarEstadoOLED(b, "Revisar sensor");
      Serial.print("[ALERTA] "); Serial.println(b);
    } else {
      mostrarEstadoOLED("Sistema LISTO", "Siguiente camion");
    }
  }
}

void volverAListo() {
  estado = E_IR1;
  ir4Visto = false;
  atascoActual = -1;
  mostrarEstadoOLED("Sistema LISTO", "Siguiente camion");
}

bool ir4Valido() {
  if (!irFlanco[3]) return false;
  if (irTFlanco[3] - tIR3 < MIN_MS_IR3_IR4) {
    Serial.println("[AVISO] IR4 disparo demasiado pronto tras IR3: ignorado (ruido?).");
    return false;
  }
  return true;
}

// =========================================================================
// COMANDOS POR MONITOR SERIAL
// =========================================================================
void procesarComandosSerial() {
  if (Serial.available() == 0) return;

  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  if (cmd.length() == 0) return;

  char c0 = cmd[0];

  if (cmd.equalsIgnoreCase("t")) {
    apagarLEDs();
    mostrarEstadoOLED("Tarando...", "No tocar plancha");
    tararFiltrado();
    volverAListo();
  }
  else if (cmd.equalsIgnoreCase("p")) {
    Serial.println("[INFO] Midiendo peso estatico (~3 s)...");
    float g = 0.0f;
    if (leerGramosFiltrados(31, 6, g)) {
      Serial.print("[ESTATICO] "); Serial.print(g, 2);
      Serial.print(" g  ("); Serial.print(g / 1000.0f, 3); Serial.println(" kg)\n");
    }
  }
  else if (cmd.equalsIgnoreCase("s")) {
    modoPruebaIR = !modoPruebaIR;
    if (!modoPruebaIR) { inicializarIR(); volverAListo(); }
    Serial.println(modoPruebaIR ? "[INFO] Modo prueba IR ACTIVADO (envia 's' para salir)."
                                : "[INFO] Modo prueba IR DESACTIVADO.");
  }
  else if (cmd.equalsIgnoreCase("l")) {
    probarLEDs();
  }
  else if (c0 == 'f' || c0 == 'F') {
    float f = cmd.substring(1).toFloat();
    if (fabs(f) > 0.0001f) guardarFactorNVS(f);
    else Serial.println("[ERROR] Ejemplo: f-279.8540\n");
  }
  else if (c0 == 'c' || c0 == 'C') {
    float pesoPatron = cmd.substring(1).toFloat();
    if (pesoPatron > 0.0f) {
      double crudo = 0.0;
      if (leerCrudoFiltrado(31, 6, crudo)) {
        float nuevoFactor = (float)((crudo - (double)offsetCero) / (double)pesoPatron);
        if (fabs(nuevoFactor) > 0.0001f) guardarFactorNVS(nuevoFactor);
      }
    }
  }
  else if (cmd.equalsIgnoreCase("i")) {
    Serial.print("[INFO] Factor NVS: "); Serial.print(factorCalibracion, 4);
    Serial.print(" | Offset: "); Serial.print(offsetCero);
    Serial.print(" | Estado: "); Serial.print((int)estado);
    Serial.print(" | Limites: "); Serial.print(PESO_MAXIMO_G, 0);
    Serial.print(" g, "); Serial.print(VELOCIDAD_MAX_MS, 2);
    Serial.print(" m/s | WiFi: "); Serial.print(WiFi.status() == WL_CONNECTED ? "OK" : "OFF");
    Serial.print(" | MQTT: "); Serial.println(mqtt.connected() ? "OK" : "OFF");
  }
}



void setup() {
  Serial.begin(115200);
  Serial.setTimeout(30);   
  delay(1000);

  // INPUT_PULLUP: un cable suelto se lee como "libre" y no como deteccion falsa
  for (int i = 0; i < NUM_IR; i++) pinMode(PIN_IR[i], INPUT_PULLUP);

  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_LED_VERDE, OUTPUT);
  pinMode(PIN_LED_ROJO, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);
  apagarLEDs();

  Wire.begin(PIN_SDA, PIN_SCL);
  oled.begin();
  oled.setBusClock(400000);   
  mostrarEstadoOLED("Iniciando WIM...", "Probando LEDs");

  Serial.println("\n=========================================================");
  Serial.println("  SISTEMA WIM DINAMICO v4 - ESP32 + 4 IR + ADAFRUIT IO   ");
  Serial.println("=========================================================");

  probarLEDs();  

  conectarWiFi();
  if (WiFi.status() == WL_CONNECTED) {
    mostrarEstadoOLED("Conectando IoT", "Adafruit IO...");
    asegurarMQTT();
  }

  mostrarEstadoOLED("Iniciando WIM...", "Verificando HX711");
  bascula.begin(PIN_DT, PIN_SCK);
  while (!bascula.wait_ready_timeout(1500)) {   
    Serial.println("ERROR: No se detecta el HX711 en DT=GPIO 4 / SCK=GPIO 5.");
    mostrarEstadoOLED("ERROR HX711", "Revisar cables");
    delay(500);
  }

  prefs.begin("bascula", false);
  factorCalibracion = prefs.getFloat("factor", FACTOR_POR_DEFECTO);
  if (fabs(factorCalibracion) < 0.0001f) factorCalibracion = FACTOR_POR_DEFECTO;
  Serial.print("Factor activo (NVS): ");
  Serial.println(factorCalibracion, 4);

  mostrarEstadoOLED("Tarando...", "Plancha vacia");
  delay(1500);
  tararFiltrado();

  inicializarIR();
  volverAListo();

  Serial.println("Comandos: t (tarar) | p (peso estatico) | s (probar 4 IR) | l (probar LEDs) | f... | c... | i");
  Serial.println("Listo. IR1 debe estar LIBRE al arrancar; haz pasar el camion desde x=0 cm...\n");
}



void loop() {
  procesarComandosSerial();

  if (modoPruebaIR) {
    Serial.print("IR1(G32): ");     Serial.print(digitalRead(PIN_IR1) == IR_DETECTA ? "DETECTA" : "libre  ");
    Serial.print(" | IR2(G33): ");  Serial.print(digitalRead(PIN_IR2) == IR_DETECTA ? "DETECTA" : "libre  ");
    Serial.print(" | IR3(G25): ");  Serial.print(digitalRead(PIN_IR3) == IR_DETECTA ? "DETECTA" : "libre  ");
    Serial.print(" | IR4(G26): ");  Serial.println(digitalRead(PIN_IR4) == IR_DETECTA ? "DETECTA" : "libre");
    delay(250);
    return;
  }

  actualizarIR();
  muestrearHX711();
  unsigned long ahora = millis();

  // Timeout del recorrido (IR2 .. IR4)
  if (estado >= E_IR2 && estado <= E_IR4 && (ahora - tUltimoPaso > TIMEOUT_PASO_MS)) {
    Serial.println("[AVISO] Tiempo agotado sin completar el recorrido. Reiniciando a espera.\n");
    apagarLEDs();
    volverAListo();
    return;
  }

  switch (estado) {

    case E_IR1:
      detectarAtascos(ahora);
      mantenerMQTTEnReposo(ahora);
      if (irFlanco[0]) {
        t1 = irTFlanco[0];
        tUltimoPaso = ahora;
        ir4Visto = false;
        apagarLEDs();   // borra el resultado del camion anterior
        estado = E_IR2;
        Serial.println("[IR #1 - 10 cm] Camion detectado. Cronometro iniciado...");
        mostrarEstadoOLED("Camion en pista", "Midiendo vel...");
      }
      break;

    case E_IR2:
      if (irFlanco[1]) {
        unsigned long dtMs = irTFlanco[1] - t1;
        if (dtMs < MIN_MS_IR1_IR2) {
          Serial.println("[AVISO] IR2 disparo demasiado pronto tras IR1: ignorado (ruido?).");
          break;
        }
        t2 = irTFlanco[1];
        tUltimoPaso = ahora;
        velocidadMs = DIST_IR1_IR2_M / (dtMs / 1000.0f);
        estado = E_IR3;
        Serial.print("[IR #2 - 40 cm] dt = "); Serial.print(dtMs);
        Serial.print(" ms -> Velocidad = "); Serial.print(velocidadMs, 2);
        Serial.print(" m/s ("); Serial.print(velocidadMs * 100.0f, 1); Serial.println(" cm/s)");
        mostrarEstadoOLED("En bascula...", "Esperando IR #3");
      }
      break;

    case E_IR3:
      if (irFlanco[2]) {
        if (irTFlanco[2] - t2 < MIN_MS_IR2_IR3) {
          Serial.println("[AVISO] IR3 disparo demasiado pronto tras IR2: ignorado (ruido?).");
          break;
        }
        tIR3 = irTFlanco[2];
        tUltimoPaso = ahora;
        estado = E_PESANDO;
        Serial.println("[IR #3 - 82 cm] Camion en el extremo de la plataforma. Calculando peso...");
      }
      break;

    case E_PESANDO:
      if (ir4Valido()) ir4Visto = true;   // IR4 puede llegar mientras se cierra la ventana
      if ((long)(ahora - (tIR3 + VENTANA_POSTERIOR_MS)) >= 0) {
        float g = 0.0f;
        pesoValido = pesoDeVentana(g);
        pesoCapturadoG = pesoValido ? g : 0.0f;
        if (pesoValido) {
          Serial.print("  -> Peso capturado: "); Serial.print(pesoCapturadoG, 1);
          Serial.print(" g ("); Serial.print(pesoCapturadoG / 1000.0f, 3); Serial.println(" kg)");
        } else {
          Serial.println("  -> [ERROR] Muestras insuficientes del HX711 en la ventana.");
        }
        tUltimoPaso = ahora;
        estado = E_IR4;
      }
      break;

    case E_IR4:
      if (ir4Valido()) ir4Visto = true;
      if (ir4Visto) {
        conteoCamiones++;

        bool pesoOK      = pesoValido && (pesoCapturadoG <= PESO_MAXIMO_G);
        bool velocidadOK = (velocidadMs <= VELOCIDAD_MAX_MS);

        const char* estadoVMT = "ESTADO: OK";
        if (!pesoValido)                  estadoVMT = "ERROR PESO";
        else if (!pesoOK && !velocidadOK) estadoVMT = "SOBREPESO + VEL!";
        else if (!pesoOK)                 estadoVMT = "ALERTA SOBREPESO";
        else if (!velocidadOK)            estadoVMT = "EXCESO VELOCIDAD";

        // 1. Alertas locales inmediatas (independientes de la red)
        mostrarResultadoOLED(pesoCapturadoG, velocidadMs, estadoVMT);

        if (pesoOK && velocidadOK) alertaPasoOK();     // LED verde
        else                       alertaInfraccion(); // LED rojo

        Serial.println("================= REPORTE VMT =================");
        Serial.print("Camion #:  "); Serial.println(conteoCamiones);
        Serial.print("Velocidad: "); Serial.print(velocidadMs, 2);
        Serial.print(" m/s -> "); Serial.println(velocidadOK ? "OK" : "EXCEDIDA");
        Serial.print("Peso:      "); Serial.print(pesoCapturadoG, 1);
        Serial.print(" g -> "); Serial.println(!pesoValido ? "ERROR" : (pesoOK ? "OK" : "SOBREPESO"));
        Serial.print("LED activo: "); Serial.println((pesoOK && velocidadOK) ? "VERDE" : "ROJO");
        Serial.print("Dictamen:  "); Serial.println(estadoVMT);
        Serial.println("===============================================\n");

        // 2. Telemetria remota hacia Adafruit IO
        publicarAdafruitIO(pesoCapturadoG, velocidadMs, conteoCamiones, estadoVMT);

        tMostrado = millis();
        estado = E_MOSTRANDO;
      }
      break;

    case E_MOSTRANDO: {
      bool tiempoMinimo = (ahora - tMostrado) >= HOLD_RESULTADO_MS;
      bool ir4Libre     = !irOcupado[3] && (ahora - irCambio[3]) >= 400;
      bool demasiado    = (ahora - tMostrado) >= MAX_MOSTRANDO_MS;
      if (tiempoMinimo && (ir4Libre || demasiado)) {
        volverAListo();
        Serial.println("[LISTO] Pista despejada. Esperando siguiente camion...\n");
      }
      break;
    }
  }
}