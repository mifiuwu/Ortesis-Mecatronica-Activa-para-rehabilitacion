/*
  ORTESIS DE DEDO INDICE - PROGRAMA v5.5
  Circuito: el de la fase 2A + dos pulsadores opcionales para el angulo maximo.

  NOVEDADES v5.5
  - Giro invertido (INVERTIR_GIRO) y MODO RECORRIDO: 'r' o SUBIR+BAJAR 3 s. Mueves el servo
    poco a poco, guardas el INICIO y el FINAL, y quedan en la memoria interna.

  NOVEDADES v5.4
  - CALIBRACION_FIJA: al encender solo mide 3 s la mano quieta y usa un contraste fijo.
    Ya no hay que mover el dedo para calibrar. 'c' o BOOT 2 s siguen haciendo la completa.

  NOVEDADES v5.3 (mas sensible)
  - Umbral 10 % (antes 20 %), minimo 3 %, piso de ruido 2 sigmas (antes 2,5).
  - La referencia de la calibracion es el percentil 75 de tus movimientos (antes 90):
    un movimiento normal marca mas "fuerza".
  - Se activa con 40 ms sobre el umbral (antes 60 ms).

  NOVEDADES v5.2
  - Filtro de la RED ELECTRICA (60 Hz en Peru, y sus armonicos 120 y 180 Hz).
    El zumbido de 60 Hz que captan los cables y el cuerpo subia el "reposo" (de 75 a 170)
    y tapaba el movimiento del dedo. Si vives en un pais de 50 Hz, cambia FREC_RED a 50.
  - En la calibracion muestra cuanto zumbido de red habia (diagnostico).

  NOVEDADES v5.1
  - Calibracion VALIDA con menos contraste (1,3 veces el reposo y 4 veces el ruido).

  NOVEDADES v5
  - La calibracion se hace con el MISMO movimiento del ejercicio: doblar y estirar
    el indice varias veces. La referencia es el pico tipico (percentil 90) de esos
    movimientos, no un apreton fuerte. Asi un movimiento normal del indice llega
    a ~100 % de "fuerza" en el Serial Plotter.
  - Umbral inicial 20 % de ese pico: ignora los temblores y movimientos pequenos.
  - Ajustes guardados en un espacio de memoria nuevo ("ortesis5"): no usa los de v4.

  NOVEDADES v4
    - La calibracion, la sensibilidad y el angulo maximo se GUARDAN en la memoria del ESP32:
      al encender ya no hay que calibrar (mantener BOOT 2 s recalibra cuando quieras).
    - Pulsadores para SUBIR y BAJAR el angulo maximo de flexion (de 5 en 5 grados).
    - Detecta la contraccion SOSTENIDA: mientras mantienes el dedo apretado, el servo se queda;
      al relajar regresa en unos 0,3 s.
    - Se activa con menos fuerza y responde mas rapido.

  CONEXIONES
    GPIO34 -> salida A del sensor EMG SEN0240 (sensor con 3V3)
    GPIO18 -> R6 220 ohm -> cable naranja del servo MG996R
    GPIO26 -> R7 330 ohm -> LED -> GND
    GPIO21 -> SDA OLED  |  GPIO22 -> SCL OLED  |  OLED VCC -> 3V3, GND -> GND
    GPIO25 -> R5 1 kohm -> base de Q2; buzzer entre 3V3 y el colector de Q2
    GPIO32 -> pulsador SUBIR angulo  -> GND   (sin resistencia: usa la interna del ESP32)
    GPIO33 -> pulsador BAJAR angulo  -> GND
    Boton BOOT de la placa: presionar = PARO; presionar en paro = reanudar; mantener 2 s = recalibrar

  Librerias: "ESP32Servo" (Kevin Harrington), "Adafruit SSD1306" + "Adafruit GFX Library"
  Placa: "ESP32 Dev Module"     Monitor Serie / Serial Plotter: 115200 baudios

  Comandos (Monitor Serie):
    c = calibrar   m = modo   s = demostracion   x = paro / reanudar   p = graficas
    + / - = mas / menos sensible     a / z = subir / bajar angulo maximo
    i = ver ajustes guardados        b = borrar lo guardado (vuelve a valores de fabrica)
*/

#include <ESP32Servo.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Preferences.h>

// ================= PINES =================
const int PIN_EMG    = 34;
const int PIN_SERVO  = 18;
const int PIN_LED    = 26;
const int PIN_BUZZER = 25;
const int PIN_BOOT   = 0;     // boton BOOT de la placa
const int PIN_SDA    = 21;
const int PIN_SCL    = 22;
const int PIN_SUBIR  = 32;    // pulsador: subir angulo maximo
const int PIN_BAJAR  = 33;    // pulsador: bajar angulo maximo

// ================= PANTALLA =================
const int  OLED_ANCHO = 128;
const int  OLED_ALTO  = 64;
const byte OLED_DIR   = 0x3C;  // si no aparece nada, prueba 0x3D

// ================= SONIDO =================
const bool BUZZER_PASIVO      = false;  // true si tu buzzer solo suena con tone()
const bool SONIDO_MOVIMIENTO  = true;   // pitido corto al iniciar cada flexion

// ================= RANGO DEL DEDO =================
const float ANG_ABIERTO = 60.0;    // angulo LOGICO del dedo estirado (el programa cuenta desde aqui)

// ---- RECORRIDO REAL DEL SERVO (v5.5) ----
// El programa piensa en "grados de flexion" desde ANG_ABIERTO. Estas dos variables dicen
// a que angulo FISICO del servo corresponde el dedo estirado y hacia que lado gira al doblar.
// Se ensenan con el modo recorrido ('r' en el Monitor Serie, o SUBIR+BAJAR juntos 3 s)
// y quedan guardadas en la memoria interna.
const bool  INVERTIR_GIRO = false;         // solo se usa si todavia no ensenaron el recorrido
const float ANG_INICIO_PRIMERA_VEZ = 90.0; // donde arranca el modo recorrido si no hay nada guardado
float abiertoFis = INVERTIR_GIRO ? 120.0 : 60.0;  // angulo fisico con el dedo estirado
int   dirGiro    = INVERTIR_GIRO ? -1 : +1;       // +1 = doblar sube el angulo, -1 = lo baja
bool  recorridoGuardado = false;
float       angCerrado  = 150.0;  // angulo maximo de flexion (se ajusta con los pulsadores y se guarda)
const float ANG_MAX_LIMITE = 180.0; // nunca pasar de aqui
const float ANG_MIN_RANGO  = 15.0;  // el angulo maximo queda al menos 15 grados sobre el abierto
const float PASO_ANGULO    = 5.0;   // cada pulsacion cambia 5 grados
const int   US_0   = 500;
const int   US_180 = 2400;

// ================= PROCESAMIENTO EMG =================
const float HP_A      = 0.888;    // pasa-altos ~20 Hz
// ---- CALIBRACION PREDETERMINADA (v5.4) ----
// true = no pide mover el dedo: al encender mide 3 s la mano quieta (sola, sin pitidos de "mueve")
//        y usa un contraste fijo sacado de sus pruebas (reposo ~80, movimiento ~115-135).
// Si con estos valores le cuesta activarse, BAJA CONTRASTE_FIJO (ej. 25); si se activa solo, SUBELO (ej. 45).
const bool  CALIBRACION_FIJA = true;
const float CONTRASTE_FIJO   = 35.0;   // cuanto sube la senal con un movimiento normal del indice
const float RUIDO_MIN_FIJO   = 3.0;    // ruido minimo supuesto (evita un umbral demasiado bajo)
const bool  USAR_CALIBRACION_GUARDADA = false;  // false = calibra siempre al encender (ignora la memoria)
const bool  BORRAR_MEMORIA_AL_INICIAR = false;  // true = borra todo lo guardado al encender (usalo una vez)
const float FREC_RED  = 60.0;     // frecuencia de la red electrica: Peru = 60 Hz (Europa = 50)
const bool  FILTRO_RED = true;    // quita el zumbido de la red (60, 120 y 180 Hz)
const float Q_RED     = 8.0;      // que tan angosto es el filtro (ancho ~7 Hz)
const int   VENT_RMS  = 75;       // ventana RMS 75 ms (antes 100: responde mas rapido)
const float LP_ALPHA  = 0.03;     // suavizado ~33 ms

// ================= TIEMPOS DE CALIBRACION =================
const unsigned long CAL_ESPERA_MS = 8000;
const unsigned long CAL_REPOSO_MS = 5000;
const unsigned long CAL_PAUSA_MS  = 4000;
const unsigned long CAL_FUERZA_MS = 6000;

// ================= COMPENSACION DE DERIVA =================
const bool  COMPENSAR_DERIVA = true;
const float TAU_DERIVA_S     = 4.0;   // en reposo: descuenta subidas lentas del fondo
                                      // (con el dedo flexionado se congela para detectar el sostenido)
// Deteccion del SOSTENIDO: el programa sigue tu nivel de fuerza mientras aprietas
// (incluso si baja poco a poco por cansancio) y solo regresa cuando cae de golpe.
const float SOLTAR_FRACCION  = 0.40;  // regresa si la fuerza cae bajo el 40 % de tu nivel sostenido
const float TAU_SOST_SUBE    = 0.3;   // s: rapidez con que el nivel sostenido sigue una subida
const float TAU_SOST_BAJA    = 1.5;   // s: rapidez con que sigue una bajada lenta (cansancio)

// ================= MODO ASISTIDO =================
const unsigned long T_ON_MS  = 40;   // v5.3: antes 60
const unsigned long T_OFF_MS = 200;
const unsigned long T_MOV_MS = 900;

// ================= SENSIBILIDAD =================
// Umbral de activacion como fraccion de tu contraccion calibrada.
// 0.20 = hay que llegar al 20 % de la fuerza de calibracion. Mas bajo = se activa con menos fuerza.
// Tambien se ajusta sin reprogramar: '+' = mas sensible, '-' = menos sensible (Monitor Serie).
float UMBRAL_FRACCION = 0.10;   // v5.3: antes 0.20
const float UMBRAL_MIN = 0.03;      // no bajar de aqui: el ruido podria activarlo solo
const float RUIDO_SIGMAS = 2.0;     // v5.3: el umbral nunca queda por debajo de 2 veces el ruido de reposo

// ================= SEGURIDAD =================
const unsigned long T_MAX_FLEXION_MS  = 15000; // maximo tiempo con el dedo flexionado (15 s)
const float         FACTOR_ANORMAL    = 4.0;   // senal mayor a 4 veces la contraccion calibrada = anormal
const unsigned long T_ANORMAL_MS      = 300;   // cuanto debe durar la senal anormal para parar
const unsigned long T_SIN_LECTURA_MS  = 200;   // si el muestreo no avanza en 200 ms, paro

// ================= MODO PROPORCIONAL =================
const float ZONA_MUERTA = 0.10;
const float BANDA_GRAD  = 1.5;
const float KP          = 8.0;
const float V_MAX       = 150.0;
const float A_MAX       = 800.0;

// ================= VARIABLES =================
Servo servo;
Adafruit_SSD1306 oled(OLED_ANCHO, OLED_ALTO, &Wire, -1);
bool oledOk = false;

enum Modo { ASISTIDO, PROPORCIONAL };
Modo modo = ASISTIDO;
enum Estado { REPOSO, FLEXIONANDO, SOSTENIDO, EXTENDIENDO };
volatile Estado estado = REPOSO;
const char* NOMBRE_ESTADO[] = {"REPOSO", "FLEXIONA", "SOSTIENE", "EXTIENDE"};

// senal (la actualiza la tarea de muestreo)
volatile float env = 0;
volatile int   muestrasSaturadas = 0;
volatile bool  reiniciarFiltroPedido = false;
float xPrev = 0, hp = 0;
float sq[VENT_RMS];
int   iSq = 0;
double sumSq = 0;

// calibracion
float envReposo = 0, sdReposo = 0, envMax = 1;
float reposoDin = 0, nivelSost = 0;   // nivelSost: tu nivel de fuerza mientras sostienes
bool  armado = true;
float umbralOn = 0, umbralOff = 0;
bool  calibValida = false, pausado = false, graficar = true;

// movimiento
float pos = ANG_ABIERTO, vel = 0, objetivoProp = ANG_ABIERTO;
float trayIni = ANG_ABIERTO, trayFin = ANG_ABIERTO;
unsigned long trayT0 = 0, trayDur = 1;
bool trayActiva = false;

unsigned long tCtrl = 0, tPlot = 0, tOled = 0, tSobre = 0, tBajo = 0, tBoot = 0;
unsigned long buzzerHasta = 0;

// seguridad
volatile unsigned long latidos = 0;   // aumenta con cada lectura del sensor
bool  enParo = false;
const char* motivoParo = "";
unsigned long tFlexIni = 0, tAnormal = 0, tPropAlto = 0;
bool  bloqueoProp = false;
bool  bootLargo = false, pulsoEnParo = false;
bool  buzzerEstado = false;

// memoria y pulsadores
Preferences memoria;
bool  guardarPendiente = false;
unsigned long tCambioAjuste = 0, tMsg = 0;
char  msgTexto[24] = "";
unsigned long tSubir = 0, tBajar = 0, tRepSubir = 0, tRepBajar = 0;

// Declaraciones anticipadas (funciones definidas mas abajo)
void pantallaCuenta(const char* titulo, long segundos);
void pantallaTexto(const char* l1, const char* l2, const char* l3);
void iniciarPantalla();
void activarParo(const char* motivo);
void reanudar();
void calcularUmbrales();
void iniciarTrayectoria(float destino);
void marcarCambio();
float nivelUmbral();

// ================= UTILIDADES =================
int  angToUs(float a) { return (int)(US_0 + (US_180 - US_0) * a / 180.0 + 0.5); }
float angFisico(float logico) { return constrain(abiertoFis + dirGiro * (logico - ANG_ABIERTO), 0.0f, 180.0f); }
void moverServo()     { servo.writeMicroseconds(angToUs(angFisico(pos))); }
// angulo logico maximo que cabe dentro de 0-180 fisicos
float angMaxPermitido() {
  float espacio = (dirGiro > 0) ? (180.0f - abiertoFis) : abiertoFis;
  return min(ANG_MAX_LIMITE, ANG_ABIERTO + espacio);
}

void buzzerOn()  { if (BUZZER_PASIVO) tone(PIN_BUZZER, 2000); else digitalWrite(PIN_BUZZER, HIGH); }
void buzzerOff() { if (BUZZER_PASIVO) noTone(PIN_BUZZER);     else digitalWrite(PIN_BUZZER, LOW); }
void beep(int ms) { buzzerOn(); delay(ms); buzzerOff(); }
void pitidos(int n, int ms) { for (int i = 0; i < n; i++) { beep(ms); delay(ms); } }
void beepSinEsperar(int ms) { buzzerOn(); buzzerHasta = millis() + ms; }   // no detiene el programa

// ================= MUESTREO EN SEGUNDO PLANO =================
// Una tarea propia lee el sensor 1000 veces por segundo en el otro nucleo del ESP32.
// Asi la pantalla (que tarda en actualizarse) no interrumpe la lectura del musculo.
// ---- Filtro rechaza-banda (notch) para el zumbido de la red ----
struct Notch {
  float b0, b1, b2, a1, a2, z1 = 0, z2 = 0;
  void configurar(float f, float fs, float q) {
    float w = 2 * 3.14159265f * f / fs, al = sin(w) / (2 * q), a0 = 1 + al;
    b0 = 1 / a0; b1 = -2 * cos(w) / a0; b2 = 1 / a0;
    a1 = -2 * cos(w) / a0; a2 = (1 - al) / a0;
    z1 = z2 = 0;
  }
  float filtrar(float x) {               // forma directa II transpuesta
    float y = b0 * x + z1;
    z1 = b1 * x - a1 * y + z2;
    z2 = b2 * x - a2 * y;
    return y;
  }
  void reiniciar() { z1 = z2 = 0; }
};
Notch notch1, notch2, notch3;
volatile float envSinFiltroRed = 0;     // solo para diagnostico
float sqB[VENT_RMS]; double sumSqB = 0;

void tareaMuestreo(void *arg) {
  TickType_t ultimo = xTaskGetTickCount();
  while (true) {
    if (reiniciarFiltroPedido) {
      for (int i = 0; i < VENT_RMS; i++) sq[i] = 0;
      for (int i = 0; i < VENT_RMS; i++) sqB[i] = 0;
      sumSq = 0; sumSqB = 0; iSq = 0; hp = 0; env = 0; envSinFiltroRed = 0;
      notch1.reiniciar(); notch2.reiniciar(); notch3.reiniciar();
      xPrev = analogRead(PIN_EMG);
      reiniciarFiltroPedido = false;
    }
    int raw = analogRead(PIN_EMG);
    if (raw < 20 || raw > 4075) muestrasSaturadas = muestrasSaturadas + 1; else muestrasSaturadas = 0;
    float x = raw;
    hp = HP_A * (hp + x - xPrev);                // pasa-altos
    xPrev = x;
    // diagnostico: envolvente SIN filtro de red
    float sb = hp * hp;
    sumSqB += sb - sqB[iSq]; sqB[iSq] = sb;
    if (sumSqB < 0) sumSqB = 0;
    envSinFiltroRed = envSinFiltroRed + LP_ALPHA * (sqrt(sumSqB / VENT_RMS) - envSinFiltroRed);
    // filtro de la red electrica
    float y = hp;
    if (FILTRO_RED) y = notch3.filtrar(notch2.filtrar(notch1.filtrar(y)));
    float s = y * y;                           // RMS de 100 ms
    sumSq += s - sq[iSq];
    sq[iSq] = s;
    iSq = (iSq + 1) % VENT_RMS;
    if (sumSq < 0) sumSq = 0;
    float rms = sqrt(sumSq / VENT_RMS);
    env = env + LP_ALPHA * (rms - env);          // envolvente
    latidos = latidos + 1;                       // senal de vida para la vigilancia
    vTaskDelayUntil(&ultimo, 1);                 // 1 ms
  }
}

// Promedio y desviacion de la envolvente durante "ms" (con cuenta regresiva opcional)
void medir(unsigned long ms, float &media, float &desv, const char* titulo) {
  double s = 0, s2 = 0; unsigned long n = 0;
  unsigned long t0 = millis();
  long ultimo = -1;
  while (millis() - t0 < ms) {
    float e = env;
    s += e; s2 += (double)e * e; n++;
    if (titulo != nullptr) {
      long resta = (long)((ms - (millis() - t0) + 999) / 1000);
      if (resta != ultimo) { ultimo = resta; Serial.printf("      %ld...\n", resta); pantallaCuenta(titulo, resta); }
    }
    delay(1);
  }
  media = n ? s / n : 0;
  double v = n ? s2 / n - (double)media * media : 0;
  desv = v > 0 ? sqrt(v) : 0;
}

// Mide el "pico tipico" de varios movimientos: guarda una muestra cada 10 ms
// y devuelve el percentil 90 (ignora el 10 % mas alto, que suele ser ruido o golpes).
float medirPico(unsigned long ms, const char* titulo) {
  const int MAXM = 800;
  static float buf[MAXM];
  int n = 0;
  unsigned long t0 = millis(), tm = 0;
  long ultimo = -1;
  while (millis() - t0 < ms) {
    if (millis() - tm >= 10 && n < MAXM) { tm = millis(); buf[n++] = env; }
    long resta = (long)((ms - (millis() - t0) + 999) / 1000);
    if (resta != ultimo) { ultimo = resta; Serial.printf("      %ld...\n", resta); pantallaCuenta(titulo, resta); }
    delay(1);
  }
  if (n == 0) return 0;
  // ordenamiento simple (n <= 800, tarda unos milisegundos)
  for (int i = 1; i < n; i++) { float v = buf[i]; int j = i - 1; while (j >= 0 && buf[j] > v) { buf[j + 1] = buf[j]; j--; } buf[j + 1] = v; }
  return buf[(int)(n * 0.75f)];   // v5.3: percentil 75 (antes 90)
}

float rangoCalib() { float r = envMax - envReposo; return r > 0.001 ? r : 0.001; }

float nivel() {
  float n = (env - reposoDin) / rangoCalib();
  if (n < 0) n = 0;
  if (n > 1.2) n = 1.2;
  return n;
}

float nivelUmbral() { return (umbralOn - envReposo) / rangoCalib(); }

void actualizarDeriva(float dt) {
  if (!COMPENSAR_DERIVA) { reposoDin = envReposo; return; }
  float e = env;
  if (e < reposoDin) reposoDin += 0.3f * (e - reposoDin);
  else if (!(estado == FLEXIONANDO || estado == SOSTENIDO)) {
    reposoDin += (dt / TAU_DERIVA_S) * (e - reposoDin);   // con el dedo flexionado no se ajusta
  }
  if (reposoDin < envReposo * 0.5f) reposoDin = envReposo * 0.5f;
}

// ================= PANTALLA =================
void pantallaTexto(const char* l1, const char* l2, const char* l3) {
  if (!oledOk) return;
  oled.clearDisplay();
  oled.setTextColor(SSD1306_WHITE);
  oled.setTextSize(1); oled.setCursor(0, 0);  oled.print(l1);
  oled.setTextSize(2); oled.setCursor(0, 18); oled.print(l2);
  oled.setTextSize(1); oled.setCursor(0, 48); oled.print(l3);
  oled.display();
}

void pantallaCuenta(const char* titulo, long segundos) {
  if (!oledOk) return;
  oled.clearDisplay();
  oled.setTextColor(SSD1306_WHITE);
  oled.setTextSize(1); oled.setCursor(0, 0); oled.print("CALIBRACION");
  oled.setTextSize(2); oled.setCursor(0, 16); oled.print(titulo);
  oled.setTextSize(3); oled.setCursor(52, 38); oled.print(segundos);
  oled.display();
}

void pantallaTrabajo() {
  if (!oledOk) return;
  oled.clearDisplay();
  oled.setTextColor(SSD1306_WHITE);
  oled.setTextSize(1);

  if (!calibValida) {
    pantallaTexto("CALIBRACION", "NO VALIDA", "Manten BOOT 2 s");
    return;
  }
  // linea 1: modo y estado
  oled.setCursor(0, 0);
  oled.print(modo == ASISTIDO ? "ASISTIDO" : "PROPORC.");
  oled.setCursor(72, 0);
  oled.print(NOMBRE_ESTADO[estado]);

  // barra de fuerza con marca del umbral
  oled.setCursor(0, 14); oled.print("Fuerza");
  int x0 = 40, ancho = 86, y0 = 13, alto = 9;
  float n = nivel();
  int lleno = (int)(ancho * min(n / 1.2f, 1.0f));
  oled.drawRect(x0, y0, ancho, alto, SSD1306_WHITE);
  oled.fillRect(x0, y0, lleno, alto, SSD1306_WHITE);
  int xu = x0 + (int)(ancho * min(nivelUmbral() / 1.2f, 1.0f));
  oled.drawFastVLine(xu, y0 - 3, alto + 6, SSD1306_WHITE);

  // angulo grande
  oled.setCursor(0, 32); oled.print("Angulo");
  oled.setTextSize(3);
  oled.setCursor(44, 28);
  oled.print((int)(pos + 0.5));
  oled.setTextSize(1);
  oled.cp437(true);
  oled.write(248);                               // simbolo de grados

  // angulo maximo configurado
  oled.setCursor(98, 32); oled.print("max");
  oled.setCursor(98, 42); oled.print((int)angCerrado);
  // mensaje temporal (por ejemplo, al cambiar el angulo maximo)
  if (tMsg && millis() - tMsg < 1500) {
    oled.fillRect(0, 22, 128, 14, SSD1306_BLACK);
    oled.drawRect(0, 22, 128, 14, SSD1306_WHITE);
    oled.setCursor(4, 25); oled.print(msgTexto);
  }

  // barra del recorrido del dedo
  int xr = 0, yr = 58, ar = 128;
  float frac = (pos - ANG_ABIERTO) / (angCerrado - ANG_ABIERTO);
  oled.drawRect(xr, yr, ar, 6, SSD1306_WHITE);
  oled.fillRect(xr, yr, (int)(ar * constrain(frac, 0.0f, 1.0f)), 6, SSD1306_WHITE);
  oled.display();
}

// Intenta encender la pantalla varias veces (algunas no responden al primer intento)
void iniciarPantalla() {
  for (int i = 0; i < 5 && !oledOk; i++) {
    oledOk = oled.begin(SSD1306_SWITCHCAPVCC, OLED_DIR);
    if (!oledOk) delay(200);
  }
  if (oledOk) { oled.clearDisplay(); oled.display(); }
}

void pantallaParo() {
  if (!oledOk) return;
  oled.clearDisplay();
  oled.setTextColor(SSD1306_WHITE);
  oled.setTextSize(1); oled.setCursor(0, 0);  oled.print("SEGURIDAD");
  oled.setTextSize(3); oled.setCursor(22, 12); oled.print("PARO");
  oled.setTextSize(1); oled.setCursor(0, 40); oled.print(motivoParo);
  oled.setCursor(0, 54); oled.print("BOOT: reanudar");
  oled.display();
}

// ================= PARO DE EMERGENCIA POR PROGRAMA =================
void ponerBuzzer(bool on) {
  if (on == buzzerEstado) return;
  buzzerEstado = on;
  if (on) buzzerOn(); else buzzerOff();
}

void activarParo(const char* motivo) {
  if (enParo) return;
  enParo = true;
  motivoParo = motivo;
  trayActiva = false; vel = 0; estado = REPOSO;
  servo.detach();                               // el servo deja de recibir pulsos: queda sin fuerza
  buzzerHasta = 0;
  Serial.printf("\n!!! PARO: %s. Servo sin fuerza. Presiona BOOT (o escribe x) para reanudar.\n", motivo);
  pantallaParo();
}

void reanudar() {
  if (!enParo) return;
  ponerBuzzer(false);
  servo.setPeriodHertz(50);
  servo.attach(PIN_SERVO, US_0, US_180);
  pos = ANG_ABIERTO; objetivoProp = ANG_ABIERTO; vel = 0;
  moverServo();                                 // vuelve a la posicion abierta (la mas segura)
  estado = REPOSO; armado = false; trayActiva = false;
  tSobre = tBajo = millis(); tAnormal = 0; tPropAlto = 0; bloqueoProp = false;
  enParo = false;
  Serial.println("Reanudado: servo en posicion abierta.");
  beep(120);
}

void calcularUmbrales() {
  float contraste = envMax - envReposo;
  umbralOn  = envReposo + max(RUIDO_SIGMAS * sdReposo, UMBRAL_FRACCION * contraste);
  umbralOff = envReposo + 0.6f * (umbralOn - envReposo);
}

void cambiarSensibilidad(float delta) {
  UMBRAL_FRACCION = constrain(UMBRAL_FRACCION + delta, UMBRAL_MIN, 0.50f);
  calcularUmbrales();
  marcarCambio();
  Serial.printf("Umbral: %.0f %% de tu contraccion calibrada (umbral real: %.0f %%)\n",
                UMBRAL_FRACCION * 100, nivelUmbral() * 100);
  beep(40);
}

// ================= MEMORIA (se conserva al apagar) =================
void guardarAjustes() {
  memoria.begin("ortesis5", false);
  memoria.putBool("valida", calibValida);
  memoria.putFloat("reposo", envReposo);
  memoria.putFloat("ruido", sdReposo);
  memoria.putFloat("max", envMax);
  memoria.putFloat("umbral", UMBRAL_FRACCION);
  memoria.putFloat("angMax2", angCerrado);
  memoria.putUChar("modo", (uint8_t)modo);
  memoria.end();
  Serial.println("Ajustes guardados en la memoria.");
}

bool cargarAjustes() {
  memoria.begin("ortesis5", true);
  bool hay = memoria.getBool("valida", false);
  if (hay) {
    envReposo       = memoria.getFloat("reposo", 0);
    sdReposo        = memoria.getFloat("ruido", 0);
    envMax          = memoria.getFloat("max", 1);
    UMBRAL_FRACCION = memoria.getFloat("umbral", UMBRAL_FRACCION);
    angCerrado      = memoria.getFloat("angMax2", angCerrado);
    modo            = (Modo)memoria.getUChar("modo", 0);
  }
  memoria.end();
  angCerrado = constrain(angCerrado, ANG_ABIERTO + ANG_MIN_RANGO, angMaxPermitido());
  return hay && envMax > envReposo;
}

void borrarAjustes() {
  memoria.begin("ortesis5", false);
  memoria.clear();
  memoria.end();
  Serial.println("Memoria borrada. Al reiniciar se pedira una calibracion nueva.");
}

void mostrarAjustes() {
  Serial.printf("Calibracion: %s | Reposo %.1f | Contraccion %.1f | Umbral %.0f %% | Angulo max %.0f | Modo %s\n",
                calibValida ? "valida" : "NO valida", envReposo, envMax, UMBRAL_FRACCION * 100,
                angCerrado, modo == ASISTIDO ? "ASISTIDO" : "PROPORCIONAL");
  Serial.printf("Servo: inicio %.0f grados fisicos -> final %.0f (giro %s)%s\n", abiertoFis, angFisico(angCerrado),
                dirGiro > 0 ? "sube" : "baja", recorridoGuardado ? "" : " [sin ensenar: usa 'r']");
}

// Pide guardar unos segundos despues del ultimo cambio (asi no se escribe la memoria en cada pulsacion)
void marcarCambio() { guardarPendiente = true; tCambioAjuste = millis(); }

void mensajePantalla(const char* txt) {
  strncpy(msgTexto, txt, sizeof(msgTexto) - 1);
  msgTexto[sizeof(msgTexto) - 1] = 0;
  tMsg = millis();
}

// ================= ANGULO MAXIMO =================
void cambiarAnguloMax(float delta) {
  float nuevo = constrain(angCerrado + delta, ANG_ABIERTO + ANG_MIN_RANGO, angMaxPermitido());
  if (nuevo == angCerrado) { beep(150); return; }       // llego al limite
  angCerrado = nuevo;
  char t[24];
  snprintf(t, sizeof(t), "ANG MAX %d", (int)angCerrado);
  mensajePantalla(t);
  Serial.printf("Angulo maximo: %.0f grados\n", angCerrado);
  beepSinEsperar(30);
  // si el dedo esta flexionado, se mueve suave al nuevo angulo
  if (!enParo && (estado == SOSTENIDO || estado == FLEXIONANDO) && modo == ASISTIDO) iniciarTrayectoria(angCerrado);
  marcarCambio();
}

// Lee un pulsador con antirrebote; si lo mantienes, repite cada 300 ms
void leerPulsador(int pin, unsigned long &tPres, unsigned long &tRep, float delta, unsigned long ms) {
  if (digitalRead(pin) == LOW) {
    if (tPres == 0) { tPres = ms; tRep = ms; }
    else if (ms - tPres > 30 && tRep == tPres) { cambiarAnguloMax(delta); tRep = ms + 300; }  // primera vez
    else if (tRep != tPres && (long)(ms - tRep) >= 0 && ms - tPres > 600) { cambiarAnguloMax(delta); tRep = ms + 300; }
  } else tPres = 0;
}

// ================= RECORRIDO DEL SERVO (v5.5) =================
void cargarRecorrido() {
  memoria.begin("ortesis5", true);
  recorridoGuardado = memoria.getBool("rec", false); angCerrado = memoria.getFloat("angMax2", angCerrado);
  if (recorridoGuardado) {
    abiertoFis = memoria.getFloat("abFis", abiertoFis);
    dirGiro    = memoria.getUChar("dir", dirGiro > 0 ? 1 : 0) ? +1 : -1;
    angCerrado = memoria.getFloat("angMax2", angCerrado);
  }
  memoria.end();
  angCerrado = constrain(angCerrado, ANG_ABIERTO + ANG_MIN_RANGO, angMaxPermitido());
  if (recorridoGuardado)
    Serial.printf("Recorrido guardado: inicio %.0f grados fisicos, final %.0f, giro %s\n",
                  abiertoFis, angFisico(angCerrado), dirGiro > 0 ? "sube" : "baja");
  else
    Serial.println("Sin recorrido guardado: escribe 'r' (o SUBIR+BAJAR 3 s) para ensenarlo.");
}

void guardarRecorrido() {
  memoria.begin("ortesis5", false);
  memoria.putBool("rec", true);
  memoria.putFloat("abFis", abiertoFis);
  memoria.putUChar("dir", dirGiro > 0 ? 1 : 0);
  memoria.putFloat("angMax2", angCerrado);
  memoria.end();
  recorridoGuardado = true;
}

// Espera a que se suelte un boton (antirrebote)
void esperarSoltar(int pin) { delay(30); while (digitalRead(pin) == LOW) delay(10); delay(30); }

// Modo para ensenar el recorrido: mueves el servo poco a poco y guardas INICIO y FINAL.
// Teclas: a = +2 grados, z = -2 grados, A = +10, Z = -10, g = guardar punto, q = cancelar.
// Sin laptop: SUBIR / BAJAR mueven 2 grados (mantener = repetir), BOOT corto = guardar punto.
void modoRecorrido() {
  if (enParo) reanudar();
  estado = REPOSO; trayActiva = false; vel = 0;
  float f = recorridoGuardado ? abiertoFis : ANG_INICIO_PRIMERA_VEZ;
  servo.setPeriodHertz(50);
  servo.attach(PIN_SERVO, US_0, US_180);
  servo.writeMicroseconds(angToUs(f));
  Serial.println();
  Serial.println("=========== MODO RECORRIDO ===========");
  Serial.println("Mueve el servo con a/z (2 grados) o A/Z (10). SUBIR/BAJAR tambien sirven.");
  Serial.println("1) Llevalo al punto de INICIO (dedo estirado) y escribe g (o BOOT corto).");
  Serial.println("2) Llevalo al punto FINAL (dedo doblado) y escribe g otra vez. q = cancelar.");
  Serial.printf("Angulo fisico actual: %.0f\n", f);
  int paso = 0;            // 0 = buscando inicio, 1 = buscando final
  float inicio = f;
  unsigned long tRep = 0;
  while (paso < 2) {
    float delta = 0;
    bool guardar = false;
    if (Serial.available()) {
      char c = Serial.read();
      if (c == 'a') delta = +2; if (c == 'z') delta = -2;
      if (c == 'A') delta = +10; if (c == 'Z') delta = -10;
      if (c == 'g') guardar = true;
      if (c == 'q') { Serial.println("Modo recorrido cancelado."); break; }
    }
    bool sub = digitalRead(PIN_SUBIR) == LOW, baj = digitalRead(PIN_BAJAR) == LOW;
    if ((sub || baj) && millis() - tRep > 150) { delta = sub ? +2 : -2; tRep = millis(); }
    if (digitalRead(PIN_BOOT) == LOW) { esperarSoltar(PIN_BOOT); guardar = true; }
    if (delta != 0) {
      f = constrain(f + delta, 0.0f, 180.0f);
      servo.writeMicroseconds(angToUs(f));
      Serial.printf("Angulo fisico: %.0f\n", f);
      char t[24]; snprintf(t, sizeof(t), "ANGULO %d", (int)f);
      pantallaTexto("RECORRIDO", paso == 0 ? "INICIO?" : "FINAL?", t);
    }
    if (guardar) {
      if (paso == 0) {
        inicio = f; paso = 1;
        Serial.printf("INICIO guardado en %.0f. Ahora lleva el servo al FINAL y escribe g.\n", f);
        pantallaTexto("RECORRIDO", "INICIO OK", "Ahora el FINAL");
        beep(150);
      } else {
        float rango = fabs(f - inicio);
        if (rango < ANG_MIN_RANGO) {
          Serial.printf("El final esta muy cerca del inicio (%.0f grados). Necesita al menos %.0f.\n", rango, ANG_MIN_RANGO);
          pitidos(2, 80);
        } else {
          abiertoFis = inicio;
          dirGiro = (f > inicio) ? +1 : -1;
          angCerrado = constrain(ANG_ABIERTO + rango, ANG_ABIERTO + ANG_MIN_RANGO, angMaxPermitido());
          guardarRecorrido();
          Serial.printf("FINAL guardado en %.0f. Recorrido de %.0f grados, giro %s. Guardado en memoria.\n",
                        f, rango, dirGiro > 0 ? "sube" : "baja");
          pantallaTexto("RECORRIDO", "GUARDADO", "Volviendo al inicio");
          beep(400);
          paso = 2;
        }
      }
    }
    delay(10);
  }
  // vuelve despacio al inicio guardado
  pos = ANG_ABIERTO; objetivoProp = ANG_ABIERTO;
  float fFin = angFisico(ANG_ABIERTO);
  for (int i = 1; i <= 50; i++) { servo.writeMicroseconds(angToUs(f + (fFin - f) * i / 50.0f)); delay(20); }
  moverServo();
  estado = REPOSO; armado = false; tSobre = tBajo = millis();
}

// ================= CALIBRACION =================
void cuentaRegresiva(unsigned long ms, const char* titulo) {
  unsigned long t0 = millis();
  long ultimo = -1;
  while (millis() - t0 < ms) {
    long resta = (long)((ms - (millis() - t0) + 999) / 1000);
    if (resta != ultimo) { ultimo = resta; Serial.printf("      %ld...\n", resta); pantallaCuenta(titulo, resta); }
    digitalWrite(PIN_LED, ((millis() - t0) / 250) % 2);
    delay(5);
  }
  digitalWrite(PIN_LED, LOW);
}

void calibracionFija() {
  calibValida = false;
  estado = REPOSO; trayActiva = false; vel = 0;
  pos = ANG_ABIERTO; moverServo();
  Serial.println();
  Serial.println("=== CALIBRACION PREDETERMINADA: deja la mano quieta 3 s ===");
  pantallaTexto("INICIO", "MANO QUIETA", "3 segundos");
  reiniciarFiltroPedido = true;
  delay(800);
  float m, d;
  medir(500, m, d, "QUIETO");
  medir(3000, envReposo, sdReposo, "QUIETO");
  sdReposo = max(sdReposo, RUIDO_MIN_FIJO);
  envMax = envReposo + CONTRASTE_FIJO;
  calibValida = true;
  reposoDin = envReposo;
  calcularUmbrales();
  Serial.printf("Reposo medido: %.1f (ruido %.1f) | Contraste fijo: %.1f | Umbral ON: %.1f\n",
                envReposo, sdReposo, CONTRASTE_FIJO, umbralOn);
  if (envReposo > 150) Serial.println("AVISO: reposo alto (>150). Desenchufa la laptop y revisa los electrodos.");
  Serial.println("Listo. Si quieres la calibracion completa escribe 'c' o manten BOOT 2 s.");
  pantallaTexto("LISTO", "Calibracion fija", "c / BOOT 2s: completa");
  beep(300);
  delay(800);
  tSobre = tBajo = millis();
}

void calibrar() {
  if (enParo) reanudar();
  calibValida = false;
  estado = REPOSO; trayActiva = false; vel = 0;
  pos = ANG_ABIERTO; moverServo();
  buzzerOff();

  Serial.println();
  Serial.println("=========== CALIBRACION ===========");
  reiniciarFiltroPedido = true;
  delay(600);                                    // deja asentar los filtros

  Serial.println("PREPARATE: electrodos puestos, brazo apoyado y relajado.");
  pantallaTexto("CALIBRACION", "PREPARATE", "Brazo apoyado y quieto");
  delay(1500);
  cuentaRegresiva(CAL_ESPERA_MS, "PREPARATE");

  Serial.printf(">>> 1) RELAJA la mano (%lu s)\n", CAL_REPOSO_MS / 1000);
  beep(150);
  digitalWrite(PIN_LED, HIGH);
  float m, d;
  medir(500, m, d, "RELAJA");
  medir(CAL_REPOSO_MS - 500, envReposo, sdReposo, "RELAJA");
  float zumbido = envSinFiltroRed;
  Serial.printf("Diagnostico: reposo sin filtro de red %.1f -> con filtro %.1f", zumbido, envReposo);
  if (zumbido > envReposo * 1.5) Serial.println("  (habia zumbido de la red: el filtro lo quito)");
  else Serial.println("  (casi sin zumbido de la red)");
  digitalWrite(PIN_LED, LOW);

  Serial.println("Sigue relajado. Preparate para MOVER el indice en:");
  cuentaRegresiva(CAL_PAUSA_MS, "LISTO...");

  Serial.printf(">>> 2) MUEVE el indice: doblalo y estiralo varias veces, como en el ejercicio (%lu s)\n", CAL_FUERZA_MS / 1000);
  pitidos(2, 120);
  digitalWrite(PIN_LED, HIGH);
  envMax = medirPico(CAL_FUERZA_MS, "MUEVE");
  digitalWrite(PIN_LED, LOW);
  Serial.println("Listo, ya puedes relajar.");

  float contraste = envMax - envReposo;
  // v5.1: el movimiento libre del indice da una senal mas debil que un apreton fuerte,
  // asi que se acepta con menos contraste. Con solo ruido (sin mover) el pico seria
  // reposo + ~1,3 ruido, por eso exigir 4 veces el ruido sigue rechazando una mala calibracion.
  calibValida = (envMax > envReposo * 1.3) && (contraste > 4 * sdReposo) && (muestrasSaturadas < 100);
  reposoDin = envReposo;
  calcularUmbrales();

  Serial.printf("Reposo: %.1f (ruido %.1f) | Contraccion: %.1f | Umbral ON: %.1f | OFF: %.1f\n",
                envReposo, sdReposo, envMax, umbralOn, umbralOff);
  if (calibValida) {
    Serial.printf("Calibracion VALIDA. Modo: %s. Umbral: %.0f %% (usa + / - para ajustarlo)\n",
                  modo == ASISTIDO ? "ASISTIDO" : "PROPORCIONAL", nivelUmbral() * 100);
    pantallaTexto("CALIBRACION", "VALIDA", "Guardada en memoria");
    guardarAjustes();
    beep(500);
    delay(1000);
  } else {
    Serial.printf("Calibracion NO VALIDA: el movimiento es %.1f veces el reposo (se necesita 1,3) y %.1f veces el ruido (se necesita 4).\n", envMax / max(envReposo, 0.001f), contraste / max(sdReposo, 0.001f));
    Serial.println("Revisa electrodos y laptop desenchufada. Manten BOOT 2 s o escribe 'c'.");
    pantallaTexto("CALIBRACION", "NO VALIDA", "Manten BOOT 2 s");
    pitidos(3, 80);
  }
  tSobre = tBajo = millis();
}

// ================= TRAYECTORIA SUAVE =================
void iniciarTrayectoria(float destino) {
  trayIni = pos; trayFin = destino;
  float frac = fabs(destino - pos) / (angCerrado - ANG_ABIERTO);
  trayDur = (unsigned long)(T_MOV_MS * frac);
  if (trayDur < 150) trayDur = 150;
  trayT0 = millis();
  trayActiva = true;
}

void avanzarTrayectoria() {
  if (!trayActiva) return;
  float t = (millis() - trayT0) / (float)trayDur;
  if (t >= 1.0) { pos = trayFin; trayActiva = false; return; }
  float s = t * t * t * (10 + t * (-15 + 6 * t));
  pos = trayIni + (trayFin - trayIni) * s;
}

// ================= MODO ASISTIDO =================
void controlAsistido(unsigned long ms) {
  float n    = nivel();
  float nOn  = nivelUmbral();
  float nOff = (umbralOff - envReposo) / rangoCalib();
  bool activo = n > nOn && env < envMax * 3;
  if (estado == FLEXIONANDO || estado == SOSTENIDO) {
    float tau = (n > nivelSost) ? TAU_SOST_SUBE : TAU_SOST_BAJA;
    nivelSost += (0.02f / tau) * (n - nivelSost);          // sigue tu nivel mientras sostienes
  } else nivelSost = n;
  bool relajado = (n < nOff) || (n < nivelSost * SOLTAR_FRACCION);
  if (n < nOn) armado = true;                              // basta con bajar del umbral para rearmar
  if (!armado) activo = false;
  if (!activo)   tSobre = ms;
  if (!relajado) tBajo  = ms;

  switch (estado) {
    case REPOSO:
      if (ms - tSobre >= T_ON_MS) {
        estado = FLEXIONANDO; nivelSost = n; tFlexIni = ms; iniciarTrayectoria(angCerrado);
        if (SONIDO_MOVIMIENTO) beepSinEsperar(40);
      }
      break;
    case FLEXIONANDO:
      if (!trayActiva) estado = SOSTENIDO;
      break;
    case SOSTENIDO:
      if (ms - tBajo >= T_OFF_MS) { estado = EXTENDIENDO; armado = false; tSobre = ms; iniciarTrayectoria(ANG_ABIERTO); }
      else if (ms - tFlexIni >= T_MAX_FLEXION_MS) {
        Serial.println("Limite de tiempo flexionado: el servo extiende el dedo. Relaja para volver a usarlo.");
        estado = EXTENDIENDO; armado = false; tSobre = ms; iniciarTrayectoria(ANG_ABIERTO);
        beepSinEsperar(250);
      }
      break;
    case EXTENDIENDO:
      if (ms - tSobre >= T_ON_MS) { estado = FLEXIONANDO; nivelSost = n; tFlexIni = ms; iniciarTrayectoria(angCerrado); }
      else if (!trayActiva) estado = REPOSO;
      break;
  }
  avanzarTrayectoria();
}

// ================= MODO PROPORCIONAL =================
void controlProporcional(float dt) {
  float n = nivel();
  if (n < ZONA_MUERTA) n = 0;
  else n = (n - ZONA_MUERTA) / (1.0 - ZONA_MUERTA);
  if (n > 1) n = 1;
  // limite de tiempo flexionado: despues de T_MAX_FLEXION_MS abre y espera una relajacion real
  unsigned long ahora = millis();
  if (n == 0) { tPropAlto = 0; bloqueoProp = false; }
  else {
    if (tPropAlto == 0) tPropAlto = ahora;
    if (!bloqueoProp && ahora - tPropAlto >= T_MAX_FLEXION_MS) {
      bloqueoProp = true;
      Serial.println("Limite de tiempo flexionado: el servo extiende el dedo. Relaja para volver a usarlo.");
      beepSinEsperar(250);
    }
  }
  if (bloqueoProp) n = 0;
  float nuevo = ANG_ABIERTO + n * (angCerrado - ANG_ABIERTO);
  if (fabs(nuevo - objetivoProp) >= BANDA_GRAD || n == 0 || n == 1) objetivoProp = nuevo;
  float err  = objetivoProp - pos;
  float vDes = constrain(err * KP, -V_MAX, V_MAX);
  float dv   = constrain(vDes - vel, -A_MAX * dt, A_MAX * dt);
  vel += dv;
  pos += vel * dt;
  if (fabs(err) < 0.3 && fabs(vel) < 2) { pos = objetivoProp; vel = 0; }
  pos = constrain(pos, ANG_ABIERTO, angCerrado);
  estado = (n > 0) ? SOSTENIDO : REPOSO;
  if (bloqueoProp) estado = EXTENDIENDO;
}

// ================= DEMOSTRACION =================
void demostracion() {
  if (enParo) { Serial.println("Primero reanuda (BOOT o x)."); return; }
  Serial.println("Demostracion: dos flexiones suaves...");
  pantallaTexto("PRUEBA", "DEMO", "Dos flexiones suaves");
  for (int c = 0; c < 2; c++) {
    float destinos[2] = {angCerrado, ANG_ABIERTO};
    for (int k = 0; k < 2; k++) {
      iniciarTrayectoria(destinos[k]);
      while (trayActiva) {
        if (digitalRead(PIN_BOOT) == LOW) { activarParo("BOTON BOOT"); tBoot = millis(); pulsoEnParo = false; return; }
        avanzarTrayectoria(); moverServo(); delay(20);
      }
      delay(400);
    }
  }
  estado = REPOSO; vel = 0; objetivoProp = ANG_ABIERTO;
}

// ================= SETUP =================
void setup() {
  Serial.begin(115200);
  delay(300);
  pinMode(PIN_LED, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_BOOT, INPUT_PULLUP);
  pinMode(PIN_SUBIR, INPUT_PULLUP);
  pinMode(PIN_BAJAR, INPUT_PULLUP);
  buzzerOff();
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);
  delay(250);                                   // algunas pantallas tardan en despertar al recibir energia
  iniciarPantalla();
  if (!oledOk) Serial.println("AVISO: no se encontro la pantalla OLED (revisa SDA=21, SCL=22, VCC=3V3, GND). Sigo intentando.");
  pantallaTexto("ORTESIS INDICE", "v5", "Iniciando...");

  cargarRecorrido();                           // inicio y sentido de giro guardados
  servo.setPeriodHertz(50);
  servo.attach(PIN_SERVO, US_0, US_180);
  pos = ANG_ABIERTO;
  moverServo();

  // muestreo del EMG en el nucleo 0, con prioridad alta
  notch1.configurar(FREC_RED, 1000, Q_RED);
  notch2.configurar(FREC_RED * 2, 1000, Q_RED);
  notch3.configurar(FREC_RED * 3, 1000, Q_RED);
  xTaskCreatePinnedToCore(tareaMuestreo, "muestreo", 4096, nullptr, 2, nullptr, 0);

  Serial.println("Ortesis de indice - programa v5.5");
  beep(80);
  delay(800);
  if (BORRAR_MEMORIA_AL_INICIAR) borrarAjustes();
  if (CALIBRACION_FIJA) {
    calibracionFija();
  } else if (USAR_CALIBRACION_GUARDADA && cargarAjustes()) {
    // hay una calibracion guardada: se usa sin pedir otra
    calibValida = true;
    reiniciarFiltroPedido = true;
    delay(600);
    reposoDin = envReposo;
    calcularUmbrales();
    Serial.println("Calibracion cargada de la memoria. Manten BOOT 2 s si quieres recalibrar.");
    mostrarAjustes();
    pantallaTexto("CALIBRACION", "CARGADA", "BOOT 2s: recalibrar");
    beep(300);
    delay(1500);
    tSobre = tBajo = millis();
  } else {
    Serial.println("No hay calibracion guardada: empezando una nueva.");
    calibrar();
  }
}

// ================= LOOP =================
void loop() {
  unsigned long ms = millis();

  // 1) Control y servo cada 20 ms
  if (ms - tCtrl >= 20) {
    float dt = (ms - tCtrl) / 1000.0;
    tCtrl = ms;
    // --- vigilancia: el muestreo debe seguir avanzando ---
    static unsigned long ultLatido = 0, tLatido = 0;
    unsigned long l = latidos;
    if (l != ultLatido) { ultLatido = l; tLatido = ms; }
    else if (ms - tLatido > T_SIN_LECTURA_MS) activarParo("LECTURA DETENIDA");

    // --- senal anormal sostenida ---
    if (calibValida && env > envMax * FACTOR_ANORMAL) {
      if (tAnormal == 0) tAnormal = ms;
      else if (ms - tAnormal > T_ANORMAL_MS) activarParo("SENAL ANORMAL");
    } else tAnormal = 0;

    actualizarDeriva(dt);
    if (!enParo) {
    bool saturado   = muestrasSaturadas > 150;
    bool habilitado = calibValida && !saturado;

    if (!habilitado) {
      if (pos > ANG_ABIERTO + 0.5 && !trayActiva) iniciarTrayectoria(ANG_ABIERTO);
      avanzarTrayectoria();
      estado = REPOSO; vel = 0; objetivoProp = ANG_ABIERTO; tSobre = ms;
    } else if (modo == ASISTIDO) {
      controlAsistido(ms);
    } else {
      controlProporcional(dt);
    }
    moverServo();

    if (!habilitado) digitalWrite(PIN_LED, (ms / 150) % 2);
    else             digitalWrite(PIN_LED, nivel() > nivelUmbral() ? HIGH : LOW);
    }
  }

  // alarma durante el paro: tres pitidos cada 2 s y LED parpadeando
  if (enParo) {
    unsigned long f = ms % 2000;
    ponerBuzzer(f < 600 && (f % 200) < 100);
    digitalWrite(PIN_LED, (ms / 100) % 2);
  }

  // 2) Apagar el pitido corto cuando corresponda
  if (!enParo && buzzerHasta && (long)(ms - buzzerHasta) >= 0) { buzzerOff(); buzzerHasta = 0; }

  // 3) Pantalla cada 100 ms (si no respondio al inicio, reintenta cada 2 s)
  if (ms - tOled >= 100) {
    tOled = ms;
    static unsigned long tReintento = 0;
    if (!oledOk && ms - tReintento > 2000) {
      tReintento = ms;
      iniciarPantalla();
      if (oledOk) Serial.println("Pantalla OLED encontrada.");
    }
    if (enParo) pantallaParo(); else pantallaTrabajo();
  }

  // 4) Graficas cada 20 ms
  if (graficar && ms - tPlot >= 20) {
    tPlot = ms;
    Serial.printf("fuerza:%.0f,umbral:%.0f,angulo:%.1f\n", nivel() * 100, nivelUmbral() * 100, pos);
  }

  // 5) Boton BOOT: presionar = PARO inmediato; presionar en paro = reanudar; mantener 2 s = recalibrar
  if (digitalRead(PIN_BOOT) == LOW) {
    if (tBoot == 0) {                                     // se acaba de presionar
      tBoot = ms; bootLargo = false;
      pulsoEnParo = enParo;
      if (!enParo) activarParo("BOTON BOOT");             // actua al instante, sin esperar a soltar
    }
    if (!bootLargo && ms - tBoot > 2000) {
      bootLargo = true;
      pantallaTexto("BOOT", "SUELTA", "para recalibrar");
      while (digitalRead(PIN_BOOT) == LOW) delay(10);
      calibrar();                                         // calibrar() reanuda si estaba en paro
      tBoot = 0;
    }
  } else if (tBoot != 0) {                                // se acaba de soltar
    if (!bootLargo && pulsoEnParo && ms - tBoot < 1000) reanudar();
    tBoot = 0;
  }

  // 6) SUBIR + BAJAR juntos 3 s = modo recorrido
  static unsigned long tAmbos = 0;
  if (digitalRead(PIN_SUBIR) == LOW && digitalRead(PIN_BAJAR) == LOW) {
    if (tAmbos == 0) tAmbos = ms;
    else if (ms - tAmbos > 3000) {
      esperarSoltar(PIN_SUBIR); esperarSoltar(PIN_BAJAR);
      modoRecorrido(); tAmbos = 0; tSubir = tBajar = 0;
      return;
    }
    return;                                            // mientras estan los dos, no cambia el angulo
  } else tAmbos = 0;

  // 6b) Pulsadores del angulo maximo
  leerPulsador(PIN_SUBIR, tSubir, tRepSubir, +PASO_ANGULO, ms);
  leerPulsador(PIN_BAJAR, tBajar, tRepBajar, -PASO_ANGULO, ms);

  // 7) Guardar ajustes 3 s despues del ultimo cambio
  if (guardarPendiente && ms - tCambioAjuste > 3000) { guardarPendiente = false; guardarAjustes(); }

  // 8) Comandos por el Monitor Serie
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'c') calibrar();
    if (c == 's') demostracion();
    if (c == 'p') graficar = !graficar;
    if (c == 'x') { if (enParo) reanudar(); else activarParo("MONITOR SERIE"); }
    if (c == 'a') cambiarAnguloMax(+PASO_ANGULO);
    if (c == 'z') cambiarAnguloMax(-PASO_ANGULO);
    if (c == 'i') mostrarAjustes();
    if (c == 'r') modoRecorrido();
    if (c == 'b') borrarAjustes();
    if (c == '+') cambiarSensibilidad(-0.02f);   // mas sensible: umbral mas bajo
    if (c == '-') cambiarSensibilidad(+0.02f);   // menos sensible: umbral mas alto
    if (c == 'm') {
      modo = (modo == ASISTIDO) ? PROPORCIONAL : ASISTIDO;
      estado = REPOSO; vel = 0; objetivoProp = pos;
      Serial.printf("Modo: %s\n", modo == ASISTIDO ? "ASISTIDO" : "PROPORCIONAL");
      beep(60);
      marcarCambio();
    }
  }
}
