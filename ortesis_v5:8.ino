/*
  ORTESIS DE DEDO INDICE - PROGRAMA v5.8  (base: v5.5)
  Circuito: el de la fase 2A + dos pulsadores opcionales para el angulo maximo.

  NOVEDADES v5.8  (los angulos NO cambian respecto a v5.7 / v5.5)
  - Velocidad del servo ajustable de 20 a 150 % (VEL:100). Se guarda en la memoria. Por encima o por
    debajo de 100 % escala los recorridos, los escalones y el modo proporcional.
  - Modo MANUAL (MODE:MANUAL o MODE:3): el servo sigue el comando MAN:<grados>, de 0 a 75 y nunca mas
    que thetaMax. No usa la senal muscular. Vuelve a thetaMin tras 60 s flexionado sin ordenes nuevas.
    La letra m sigue rotando solo los tres modos de terapia.
  - A velocidad menor que 100 %, relajar despues de 900 ms interrumpe la flexion en modo ASISTIDO.
  - La trama DATA agrega al final vel (%) y man (grados pedidos).

  NOVEDADES v5.7
  - EL MOVIMIENTO DEL SERVO ES EL DE v5.5: dedo extendido en 60 grados fisicos y flexion de fabrica
    hasta 150 (90 grados de flexion), con tope en 180. La memoria se lee igual que en v5.5.
  - La logica y la telemetria se expresan en grados de flexion desde la extension: fisico = 60 + theta.
  - Limites guardados en la memoria: thetaMin (0 a 70, defecto 0) y thetaMax (5 a 120, defecto 90),
    siempre thetaMax >= thetaMin + 5. El diseno del articulo es 75: para usarlo envia TMAX:75.
  - Tres modos: ASISTIDO (limite 15 s), PROPORCIONAL (limite 15 s) y ESCALONADO (limite 60 s).
  - Contador de repeticiones.
  - Protocolo USB bidireccional para NeuroHand Studio, con lector de comandos sin bloqueo.
  - Modo recorrido sin bloqueo: la telemetria sigue saliendo mientras se mueve el servo.
  - Los paros de seguridad tambien se vigilan durante la calibracion y la demostracion.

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
  Placa: "ESP32 Dev Module"     Monitor Serie: 115200 baudios

  COMANDOS (con o sin Enter los de una letra; los de texto terminan en Enter)
    X / x = paro o reanudar (reanudar solo 1 s despues del paro)     STOP = paro (nunca reanuda)
    C / c = calibracion completa     F = calibracion fija de 3 s     S / s = demostracion
    R / r = entrar o salir del modo recorrido   (dentro: a/z = 2 grados, A/Z = 10, g = guardar, q = cancelar)
    M / m = rotar modo               e = modo escalonado
    MODE:0|1|2|3  o  MODE:ASISTIDO|PROPORCIONAL|ESCALONADO|MANUAL
    VEL:100   MAN:30  (MAN solo en modo MANUAL)
    TMIN:25   TMAX:75   STEP_DEG:4   STEP_MS:3500   SENS:0.12
    + / - = mas / menos sensible     a / z = subir / bajar thetaMax 5 grados
    i = ver ajustes     p = telemetria si/no     B / b = borrar la memoria

  TELEMETRIA (50 Hz). Los mensajes de texto empiezan con "# ".
    DATA,ang:..,tmin:..,tmax:..,na:..,env:..,base:..,uon:..,uoff:..,modo:..,est:..,paro:..,motivo:..,
         sdeg:..,sms:..,reps:..,cal:..,max:..,vel:..,man:..
    na = nivel de activacion (0 = reposo, 1 = contraccion calibrada)
    env, base, uon, uoff, cal, max = unidades del ADC (base = reposo con deriva compensada;
    cal = reposo calibrado; max = envolvente de contraccion calibrada)

  COMPATIBILIDAD con la aplicacion de escritorio NeuroHand Studio (.NET 8)
    Esa aplicacion usa las tramas T, E e I y envia '?' cada segundo. Al recibir '?' el programa cambia
    solo a ese protocolo (hasta reiniciar): ahi 'X' solo detiene y acepta M60, N20, K4, W3500, U0.12.
*/

#include <ESP32Servo.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Preferences.h>
#include <stdarg.h>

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
const byte OLED_DIR   = 0x3C;

// ================= SONIDO =================
const bool BUZZER_PASIVO     = false;  // true si tu buzzer solo suena con tone()
const bool SONIDO_MOVIMIENTO = true;

// ================= SERVO Y RECORRIDO =================
const bool  INVERTIR_GIRO          = false;  // solo si todavia no ensenaron el recorrido
const float ANG_INICIO_PRIMERA_VEZ = 90.0;   // donde arranca el modo recorrido si no hay nada guardado
const float FIS_ABIERTO_FABRICA    = INVERTIR_GIRO ? 120.0 : 60.0;
// ANGULOS: IDENTICOS A v5.5 (el servo esta fijado y ensamblado segun ellos). No cambiar.
const float ANG_BASE_V55           = 60.0;   // "ANG_ABIERTO" de v5.5: solo para leer y escribir la memoria
const float THETA_FABRICA          = 90.0;   // flexion de fabrica: v5.5 iba de 60 a 150
const float THETA_TOPE             = 120.0;  // tope de v5.5: 180 - 60
const float THETA_MIN_TOPE         = 70.0;
const float MIN_ESPAN              = 5.0;    // thetaMax - thetaMin como minimo
const float RECORRIDO_MINIMO       = 15.0;   // al ensenar el recorrido fisico
const float PASO_ANGULO            = 5.0;
const int   US_0   = 500;
const int   US_180 = 2400;

// ================= PROCESAMIENTO EMG =================
const float HP_A      = 0.888;    // pasa-altos ~20 Hz
const bool  CALIBRACION_FIJA = true;
const float CONTRASTE_FIJO   = 35.0;
const float RUIDO_MIN_FIJO   = 3.0;
const bool  USAR_CALIBRACION_GUARDADA = false;
const bool  BORRAR_MEMORIA_AL_INICIAR = false;
const float FREC_RED  = 60.0;     // Peru = 60 Hz
const bool  FILTRO_RED = true;    // notch 60, 120 y 180 Hz
const float Q_RED     = 8.0;
const int   VENT_RMS  = 75;       // ventana RMS 75 ms
const float LP_ALPHA  = 0.03;

// ================= TIEMPOS DE CALIBRACION =================
const unsigned long CAL_ESPERA_MS = 8000;
const unsigned long CAL_REPOSO_MS = 5000;
const unsigned long CAL_PAUSA_MS  = 4000;
const unsigned long CAL_FUERZA_MS = 6000;

// ================= DERIVA Y SOSTENIDO =================
const bool  COMPENSAR_DERIVA = true;
const float TAU_DERIVA_S     = 4.0;
const float SOLTAR_FRACCION  = 0.40;
const float TAU_SOST_SUBE    = 0.3;
const float TAU_SOST_BAJA    = 1.5;

// ================= MODOS =================
const unsigned long T_ON_MS      = 40;
const unsigned long T_OFF_MS     = 200;
const unsigned long T_MOV_MS     = 900;   // recorrido completo thetaMin -> thetaMax
const unsigned long T_ESCALON_MS = 300;   // cada escalon
const float         STEP_DEG_MIN = 2.0,  STEP_DEG_MAX = 15.0;
const unsigned long STEP_MS_MIN  = 1000, STEP_MS_MAX  = 8000;

// ================= VELOCIDAD Y MODO MANUAL =================
const float VEL_MIN_PCT = 20.0, VEL_MAX_PCT = 150.0;
const float MAN_TOPE    = 75.0;    // tope del posicionamiento manual (ademas nunca supera thetaMax)
const float MAN_V       = 90.0;    // grados por segundo al 100 %
const float MAN_A       = 600.0;   // grados por segundo^2 al 100 %
const unsigned long T_MAX_FLEXION_MANUAL_MS = 60000;   // sin ordenes nuevas

// ================= SENSIBILIDAD =================
float UMBRAL_FRACCION = 0.10;
const float UMBRAL_MIN   = 0.03;
const float UMBRAL_MAX   = 0.50;
const float RUIDO_SIGMAS = 2.0;

// ================= SEGURIDAD =================
const unsigned long T_MAX_FLEXION_MS            = 15000;  // ASISTIDO y PROPORCIONAL
const unsigned long T_MAX_FLEXION_ESCALONADO_MS = 60000;  // solo ESCALONADO
const float         FACTOR_ANORMAL   = 4.0;    // envolvente mayor que 4 veces la de contraccion (igual que v5.5)
const unsigned long T_ANORMAL_MS     = 300;
const unsigned long T_SIN_LECTURA_MS = 200;
const unsigned long T_MIN_REANUDAR   = 1000;   // evita que una doble pulsacion de X reanude

// ================= MODO PROPORCIONAL =================
const float ZONA_MUERTA = 0.10;
const float BANDA_GRAD  = 1.5;
const float KP          = 8.0;
const float V_MAX       = 150.0;
const float A_MAX       = 800.0;

// ================= COMUNICACION =================
const unsigned long T_CONTROL_MS    = 20;
const unsigned long T_TELEMETRIA_MS = 20;     // 50 Hz
const unsigned long T_LETRA_MS      = 30;     // una letra sin Enter se ejecuta tras esta pausa
const unsigned long T_LINEA_MS      = 1000;   // una linea sin Enter se descarta
const int           TX_BUFFER_BYTES = 2048;

// ================= TIPOS =================
enum Modo   { ASISTIDO = 0, PROPORCIONAL = 1, ESCALONADO = 2, MANUAL = 3 };
enum Estado { REPOSO, FLEXIONANDO, SOSTENIDO, EXTENDIENDO };
enum Protocolo { PROTO_DATA, PROTO_APP_ESCRITORIO };

const char* NOMBRE_MODO[]      = {"ASISTIDO", "PROPORCIONAL", "ESCALONADO", "MANUAL"};
const char* NOMBRE_MODO_OLED[] = {"ASISTIDO", "PROPORC.", "ESCALON.", "MANUAL"};
const char* NOMBRE_ESTADO[]    = {"REPOSO", "FLEXIONA", "SOSTIENE", "EXTIENDE"};

// ================= OBJETOS =================
Servo servo;
Adafruit_SSD1306 oled(OLED_ANCHO, OLED_ALTO, &Wire, -1);
Preferences memoria;
bool oledOk = false;

// ================= VARIABLES =================
Modo modo = ASISTIDO;
volatile Estado estado = REPOSO;
Protocolo protocolo = PROTO_DATA;

// senal (la actualiza la tarea de muestreo)
volatile float env = 0;
volatile int   muestrasSaturadas = 0;
volatile bool  reiniciarFiltroPedido = false;
volatile float envSinFiltroRed = 0;
volatile unsigned long latidos = 0;
float xPrev = 0, hp = 0;
float sq[VENT_RMS];
float sqB[VENT_RMS];
int   iSq = 0;
double sumSq = 0, sumSqB = 0;

// calibracion
float envReposo = 0, sdReposo = 0, envMax = 1;
float reposoDin = 0, nivelSost = 0;
float umbralOn = 0, umbralOff = 0;
bool  armado = true;
bool  calibValida = false, graficar = true;

// recorrido fisico y limites (grados de flexion MCP)
float abiertoFis = FIS_ABIERTO_FABRICA;
int   dirGiro    = INVERTIR_GIRO ? -1 : +1;
bool  recorridoGuardado = false;
float thetaMin = 0.0;
float thetaMax = THETA_FABRICA;
float stepDeg  = 4.0;
unsigned long stepMs = 3500;
unsigned long reps = 0;
bool  cicloAbierto = false;
float velPct = 100.0;              // velocidad del servo en porcentaje
float manObjetivo = 0;             // posicion pedida en modo MANUAL
unsigned long tMan = 0;            // ultima orden manual
float factorVel() { return velPct / 100.0f; }

// movimiento
float pos = 0, vel = 0, objetivoProp = 0;
float trayIni = 0, trayFin = 0;
unsigned long trayT0 = 0, trayDur = 1;
bool  trayActiva = false;
unsigned long tEscPausa = 0;

// tiempos
unsigned long tCtrl = 0, tTele = 0, tOled = 0, tSobre = 0, tBajo = 0, tBoot = 0;
unsigned long buzzerHasta = 0;

// seguridad
bool  enParo = false;
char  motivoParo[24] = "NINGUNO";
unsigned long tParo = 0, tFlexIni = 0, tAnormal = 0, tPropAlto = 0;
unsigned long ultLatido = 0, tLatido = 0;
bool  bloqueoProp = false;
bool  bootLargo = false, pulsoEnParo = false;
bool  buzzerEstado = false;
bool  ocupado = false;     // calibrando o en demostracion

// memoria, pantalla y pulsadores
bool  guardarPendiente = false;
unsigned long tCambioAjuste = 0, tMsg = 0;
char  msgTexto[24] = "";
unsigned long tSubir = 0, tBajar = 0, tRepSubir = 0, tRepBajar = 0;
unsigned long tAmbos = 0;
bool  esperarSoltarAmbos = false;

// modo recorrido (sin bloqueo)
bool  enRecorrido = false;
int   recPaso = 0;                 // 0 = buscando inicio, 1 = buscando final, 2 = volviendo
float recFis = 0, recRef = 0, recInicio = 0, recDesde = 0, recHasta = 0;
unsigned long recT0 = 0, recRep = 0;
bool  recBootAntes = false, recEsperaBotones = false;

// lector de comandos
char    rxBuf[64];
uint8_t rxLen = 0;
unsigned long rxT = 0;

// ================= DECLARACIONES =================
void activarParo(const char* motivo);
void reanudar();
void alternarParo();
void calibrar();
void calibracionFija();
void demostracion();
void iniciarRecorrido();
void comandoRecorrido(char c);
void ejecutarComando(char c);
void ejecutarLinea(const char* s);
void leerSerial();
void emitirTelemetria();
void emitirEvento(const char* tipo, const char* detalle);
void emitirInfo();
void vigilar(unsigned long ms);
void atender();
void esperarAtendiendo(unsigned long ms);
void iniciarTrayectoria(float destino);
void iniciarTrayectoriaDur(float destino, unsigned long durMs);
void marcarCambio();
void pantallaTexto(const char* l1, const char* l2, const char* l3);
void pantallaCuenta(const char* titulo, long segundos);
void pantallaParo();
void calcularUmbrales();

// ================= MENSAJES =================
// En el protocolo DATA los textos llevan "# " para distinguirlos de las tramas.
void aviso(const char* formato, ...) {
  char linea[200];
  va_list args;
  va_start(args, formato);
  vsnprintf(linea, sizeof(linea), formato, args);
  va_end(args);
  if (protocolo == PROTO_DATA) Serial.print("# ");
  Serial.println(linea);
}

// ================= SERVO =================
int angToUs(float a) { return (int)(US_0 + (US_180 - US_0) * a / 180.0f + 0.5f); }
float angFisico(float thetaFlex) { return constrain(abiertoFis + dirGiro * thetaFlex, 0.0f, 180.0f); }
void moverServo() { if (!enParo) servo.writeMicroseconds(angToUs(angFisico(pos))); }
void conectarServo() { servo.setPeriodHertz(50); servo.attach(PIN_SERVO, US_0, US_180); }

// flexion maxima que cabe dentro de 0-180 grados fisicos
float flexionPermitida() {
  float espacio = (dirGiro > 0) ? (180.0f - abiertoFis) : abiertoFis;
  return constrain(espacio, MIN_ESPAN, THETA_TOPE);
}

void asegurarLimites() {
  thetaMax = constrain(thetaMax, MIN_ESPAN, flexionPermitida());
  thetaMin = constrain(thetaMin, 0.0f, max(0.0f, min(THETA_MIN_TOPE, thetaMax - MIN_ESPAN)));
}

// ================= SONIDO =================
void buzzerOn()  { if (BUZZER_PASIVO) tone(PIN_BUZZER, 2000); else digitalWrite(PIN_BUZZER, HIGH); }
void buzzerOff() { if (BUZZER_PASIVO) noTone(PIN_BUZZER);     else digitalWrite(PIN_BUZZER, LOW); }
void beepSinEsperar(int ms) { buzzerOn(); buzzerHasta = millis() + ms; }
void beepAtendiendo(int ms) { buzzerOn(); esperarAtendiendo(ms); buzzerOff(); }
void pitidos(int n, int ms) { for (int i = 0; i < n; i++) { beepAtendiendo(ms); esperarAtendiendo(ms); } }
void ponerBuzzer(bool on) {
  if (on == buzzerEstado) return;
  buzzerEstado = on;
  if (on) buzzerOn(); else buzzerOff();
}

// ================= MUESTREO EN SEGUNDO PLANO (nucleo 0, 1000 Hz) =================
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
    float s = y * y;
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

// ================= NIVEL Y UMBRALES =================
float rangoCalib() { float r = envMax - envReposo; return r > 0.001f ? r : 0.001f; }

float nivel() {
  float n = (env - reposoDin) / rangoCalib();
  return constrain(n, 0.0f, 1.2f);
}

float nivelUmbral()    { return (umbralOn  - envReposo) / rangoCalib(); }
float nivelLiberacion(){ return (umbralOff - envReposo) / rangoCalib(); }

void calcularUmbrales() {
  float contraste = envMax - envReposo;
  umbralOn  = envReposo + max(RUIDO_SIGMAS * sdReposo, UMBRAL_FRACCION * contraste);
  umbralOff = envReposo + 0.6f * (umbralOn - envReposo);
}

void actualizarDeriva(float dt) {
  if (!COMPENSAR_DERIVA) { reposoDin = envReposo; return; }
  float e = env;
  if (e < reposoDin) reposoDin += 0.3f * (e - reposoDin);
  else if (!(estado == FLEXIONANDO || estado == SOSTENIDO)) reposoDin += (dt / TAU_DERIVA_S) * (e - reposoDin);
  if (reposoDin < envReposo * 0.5f) reposoDin = envReposo * 0.5f;
}

// ================= TELEMETRIA =================
float anguloRecorrido() {
  float ref = (recPaso >= 1) ? recInicio : recRef;
  return constrain(fabs(recFis - ref), 0.0f, 90.0f);
}

void enviarSiCabe(const char* linea, int n) {
  if (n > 0 && Serial.availableForWrite() >= n) Serial.write((const uint8_t*)linea, n);   // nunca frena el control
}

void emitirTelemetria() {
  if (!graficar) return;
  unsigned long ms = millis();
  if (ms - tTele < T_TELEMETRIA_MS) return;
  tTele += T_TELEMETRIA_MS;
  if (ms - tTele >= T_TELEMETRIA_MS) tTele = ms;
  char linea[256];
  int n;
  float ang = enRecorrido ? anguloRecorrido() : pos;
  if (protocolo == PROTO_DATA) {
    n = snprintf(linea, sizeof(linea),
      "DATA,ang:%.1f,tmin:%.1f,tmax:%.1f,na:%.3f,env:%.1f,base:%.1f,uon:%.1f,uoff:%.1f,modo:%s,est:%s,paro:%d,motivo:%s,sdeg:%.1f,sms:%lu,reps:%lu,cal:%.1f,max:%.1f,vel:%.0f,man:%.0f\n",
      ang, thetaMin, thetaMax, nivel(), (float)env, reposoDin, umbralOn, umbralOff,
      NOMBRE_MODO[modo], enParo ? "PARO" : NOMBRE_ESTADO[estado], enParo ? 1 : 0, enParo ? motivoParo : "NINGUNO",
      stepDeg, stepMs, reps, envReposo, envMax, velPct, manObjetivo);
  } else {
    if (enRecorrido) return;
    n = snprintf(linea, sizeof(linea), "T,%lu,%d,%d,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.2f,%.1f,%.1f,%d,%.1f\n",
      ms, enParo ? 4 : (int)estado, (int)modo, nivel() * 100.0f, nivelUmbral() * 100.0f, nivelLiberacion() * 100.0f,
      (float)env, reposoDin, nivelSost * 100.0f, pos, thetaMax, (float)envSinFiltroRed,
      muestrasSaturadas > 150 ? 1 : 0, thetaMin);
  }
  if (n >= (int)sizeof(linea)) return;
  enviarSiCabe(linea, n);
}

void emitirEvento(const char* tipo, const char* detalle) {
  char limpio[48];
  strncpy(limpio, detalle, sizeof(limpio) - 1);
  limpio[sizeof(limpio) - 1] = 0;
  for (char* p = limpio; *p; p++) if (*p == ',' || *p == '\n' || *p == '\r') *p = ' ';
  if (protocolo == PROTO_DATA) aviso("EVENTO %s %s", tipo, limpio);
  else Serial.printf("E,%lu,%s,%s\n", millis(), tipo, limpio);
}

void emitirInfo() {
  if (protocolo != PROTO_APP_ESCRITORIO) return;     // en DATA todo viaja en cada trama
  Serial.printf("I,%.2f,%.2f,%.2f,%.3f,%.1f,%d,%.1f,%d,%.1f,%.1f,%lu\n",
                envReposo, sdReposo, envMax, UMBRAL_FRACCION, thetaMax, (int)modo, abiertoFis, dirGiro,
                thetaMin, stepDeg, stepMs);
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

void pantallaTrabajo() {
  if (!oledOk) return;
  if (!calibValida && !enRecorrido && modo != MANUAL) { pantallaTexto("CALIBRACION", "NO VALIDA", "Manten BOOT 2 s"); return; }
  oled.clearDisplay();
  oled.setTextColor(SSD1306_WHITE);
  oled.setTextSize(1);

  // linea 1: modo y estado
  oled.setCursor(0, 0);  oled.print(NOMBRE_MODO_OLED[modo]);
  oled.setCursor(72, 0); oled.print(enRecorrido ? "RECORR." : NOMBRE_ESTADO[estado]);

  // barra de fuerza con marca del umbral
  oled.setCursor(0, 14); oled.print("Fuerza");
  int x0 = 40, ancho = 86, y0 = 13, alto = 9;
  int lleno = (int)(ancho * min(nivel() / 1.2f, 1.0f));
  oled.drawRect(x0, y0, ancho, alto, SSD1306_WHITE);
  oled.fillRect(x0, y0, lleno, alto, SSD1306_WHITE);
  int xu = x0 + (int)(ancho * constrain(nivelUmbral() / 1.2f, 0.0f, 1.0f));
  oled.drawFastVLine(xu, y0 - 3, alto + 6, SSD1306_WHITE);

  // angulo grande
  oled.setCursor(0, 32); oled.print("Ang");
  oled.setTextSize(3);
  oled.setCursor(30, 28);
  oled.print((int)((enRecorrido ? anguloRecorrido() : pos) + 0.5f));
  oled.setTextSize(1);
  oled.cp437(true);
  oled.write(248);

  // rango configurado
  oled.setCursor(86, 30); oled.print("min "); oled.print((int)(thetaMin + 0.5f));
  oled.setCursor(86, 42); oled.print("max "); oled.print((int)(thetaMax + 0.5f));

  if (tMsg && millis() - tMsg < 1500) {
    oled.fillRect(0, 22, 128, 14, SSD1306_BLACK);
    oled.drawRect(0, 22, 128, 14, SSD1306_WHITE);
    oled.setCursor(4, 25); oled.print(msgTexto);
  }

  // barra del recorrido thetaMin -> thetaMax
  float frac = (pos - thetaMin) / max(thetaMax - thetaMin, 1.0f);
  oled.drawRect(0, 58, 128, 6, SSD1306_WHITE);
  oled.fillRect(0, 58, (int)(128 * constrain(frac, 0.0f, 1.0f)), 6, SSD1306_WHITE);
  oled.display();
}

void iniciarPantalla() {
  for (int i = 0; i < 5 && !oledOk; i++) {
    oledOk = oled.begin(SSD1306_SWITCHCAPVCC, OLED_DIR);
    if (!oledOk) delay(200);
  }
  if (oledOk) { oled.clearDisplay(); oled.display(); }
}

void mensajePantalla(const char* txt) {
  strncpy(msgTexto, txt, sizeof(msgTexto) - 1);
  msgTexto[sizeof(msgTexto) - 1] = 0;
  tMsg = millis();
}

// ================= SEGURIDAD =================
void activarParo(const char* motivo) {
  if (enParo) return;
  enParo = true;
  tParo = millis();
  strncpy(motivoParo, motivo, sizeof(motivoParo) - 1);
  motivoParo[sizeof(motivoParo) - 1] = 0;
  trayActiva = false; vel = 0; estado = REPOSO; cicloAbierto = false;
  manObjetivo = thetaMin;
  servo.detach();                               // el servo deja de recibir pulsos: queda sin fuerza
  if (enRecorrido) { enRecorrido = false; emitirEvento("RECORRIDO_CANCELADO", "por paro"); }
  buzzerHasta = 0;
  aviso("!!! PARO: %s. Servo sin fuerza. Presiona BOOT (o envia x) para reanudar.", motivoParo);
  emitirEvento("PARO", motivoParo);
  pantallaParo();
}

void reanudar() {
  if (!enParo) return;
  ponerBuzzer(false);
  conectarServo();
  enParo = false;
  pos = thetaMin; objetivoProp = thetaMin; manObjetivo = thetaMin; vel = 0;
  moverServo();                                 // vuelve a la posicion de descanso
  estado = REPOSO; armado = false; trayActiva = false; cicloAbierto = false;
  tSobre = tBajo = millis(); tAnormal = 0; tPropAlto = 0; bloqueoProp = false;
  strcpy(motivoParo, "NINGUNO");
  aviso("Reanudado: servo en thetaMin = %.0f grados.", thetaMin);
  emitirEvento("REANUDAR", "servo en reposo");
  beepSinEsperar(120);
}

void alternarParo() {
  if (!enParo) activarParo("USB SERIAL");
  else if (millis() - tParo >= T_MIN_REANUDAR) reanudar();
  else aviso("Reanudacion ignorada: espera 1 s despues del paro.");
}

// Los paros 2 y 3 (senal anormal y lectura detenida) y el boton BOOT durante rutinas largas.
void vigilar(unsigned long ms) {
  unsigned long l = latidos;
  if (l != ultLatido) { ultLatido = l; tLatido = ms; }
  else if (ms - tLatido > T_SIN_LECTURA_MS) activarParo("LECTURA DETENIDA");

  if (calibValida && env > envMax * FACTOR_ANORMAL) {
    if (tAnormal == 0) tAnormal = ms;
    else if (ms - tAnormal > T_ANORMAL_MS) activarParo("SENAL ANORMAL");
  } else tAnormal = 0;
}

void atender() {
  leerSerial();
  unsigned long ms = millis();
  if (digitalRead(PIN_BOOT) == LOW && !enParo) {
    activarParo("BOTON BOOT");
    tBoot = ms; bootLargo = true; pulsoEnParo = false;
  }
  vigilar(ms);
  emitirTelemetria();
}

void esperarAtendiendo(unsigned long ms) {
  unsigned long t0 = millis();
  while (millis() - t0 < ms) { atender(); delay(2); }
}

// ================= TRAYECTORIA SUAVE (minimum-jerk) =================
float minimoTiron(float t) { return t * t * t * (10 + t * (-15 + 6 * t)); }

void iniciarTrayectoria(float destino) {
  trayIni = pos; trayFin = destino;
  float frac = fabs(destino - pos) / max(thetaMax - thetaMin, 1.0f);
  trayDur = (unsigned long)(T_MOV_MS * frac);
  if (trayDur < 150) trayDur = 150;
  trayDur = (unsigned long)(trayDur / factorVel());
  trayT0 = millis();
  trayActiva = true;
}

void iniciarTrayectoriaDur(float destino, unsigned long durMs) {
  trayIni = pos; trayFin = destino;
  trayDur = (unsigned long)((durMs < 100 ? 100 : durMs) / factorVel());
  trayT0 = millis();
  trayActiva = true;
}

void avanzarTrayectoria() {
  if (!trayActiva) return;
  float t = (millis() - trayT0) / (float)trayDur;
  if (t >= 1.0f) { pos = trayFin; trayActiva = false; return; }
  pos = trayIni + (trayFin - trayIni) * minimoTiron(t);
}

void irAReposoSuave() {
  if (enParo) return;
  if (fabs(pos - thetaMin) > 0.5f) {
    iniciarTrayectoria(thetaMin);
    while (trayActiva && !enParo) { avanzarTrayectoria(); moverServo(); esperarAtendiendo(20); }
  }
  pos = thetaMin; objetivoProp = thetaMin; manObjetivo = thetaMin; vel = 0; trayActiva = false;
  moverServo();
}

// ================= MEMORIA ("ortesis5") =================
void guardarAjustes() {
  memoria.begin("ortesis5", false);
  memoria.putBool("valida", calibValida);
  memoria.putFloat("reposo", envReposo);
  memoria.putFloat("ruido", sdReposo);
  memoria.putFloat("max", envMax);
  memoria.putFloat("umbral", UMBRAL_FRACCION);
  memoria.putUChar("modo", (uint8_t)modo);
  memoria.putFloat("angMax2", ANG_BASE_V55 + thetaMax);     // mismo formato que v5.5
  memoria.putFloat("angMin", thetaMin);
  memoria.putFloat("paso", stepDeg);
  memoria.putULong("pausa", stepMs);
  memoria.putFloat("vel", velPct);
  memoria.end();
  aviso("Ajustes guardados en la memoria.");
}

bool cargarAjustes() {
  memoria.begin("ortesis5", true);
  bool hay = memoria.getBool("valida", false);
  if (hay) {
    envReposo       = memoria.getFloat("reposo", 0);
    sdReposo        = memoria.getFloat("ruido", 0);
    envMax          = memoria.getFloat("max", 1);
    UMBRAL_FRACCION = memoria.getFloat("umbral", UMBRAL_FRACCION);
    int m           = memoria.getUChar("modo", 0);
    modo            = (Modo)(m > 2 ? 0 : m);          // nunca se arranca en MANUAL
  }
  memoria.end();
  return hay && envMax > envReposo;
}

// Recorrido fisico y limites articulares: se cargan siempre.
void cargarRecorridoYLimites() {
  memoria.begin("ortesis5", true);
  recorridoGuardado = memoria.getBool("rec", false);
  if (recorridoGuardado) {
    abiertoFis = memoria.getFloat("abFis", abiertoFis);
    dirGiro    = memoria.getUChar("dir", dirGiro > 0 ? 1 : 0) ? +1 : -1;
  }
  thetaMax = memoria.getFloat("angMax2", ANG_BASE_V55 + THETA_FABRICA) - ANG_BASE_V55;   // igual que v5.5
  thetaMin = memoria.getFloat("angMin", 0.0f);
  stepDeg  = constrain(memoria.getFloat("paso", 4.0f), STEP_DEG_MIN, STEP_DEG_MAX);
  stepMs   = constrain((unsigned long)memoria.getULong("pausa", 3500), STEP_MS_MIN, STEP_MS_MAX);
  velPct   = constrain(memoria.getFloat("vel", 100.0f), VEL_MIN_PCT, VEL_MAX_PCT);
  memoria.end();
  asegurarLimites();
  if (recorridoGuardado) aviso("Recorrido guardado: extendido en %.0f grados fisicos, giro %s", abiertoFis, dirGiro > 0 ? "sube" : "baja");
  else aviso("Sin recorrido guardado: envia R (o SUBIR+BAJAR 3 s) para ensenarlo.");
}

void guardarRecorrido() {
  memoria.begin("ortesis5", false);
  memoria.putBool("rec", true);
  memoria.putFloat("abFis", abiertoFis);
  memoria.putUChar("dir", dirGiro > 0 ? 1 : 0);
  memoria.putFloat("angMax2", ANG_BASE_V55 + thetaMax);
  memoria.end();
  recorridoGuardado = true;
}

void borrarAjustes() {
  memoria.begin("ortesis5", false);
  memoria.clear();
  memoria.end();
  guardarPendiente = false;
  aviso("Memoria borrada. Reinicia el equipo para volver a los valores de fabrica.");
}

void marcarCambio() { guardarPendiente = true; tCambioAjuste = millis(); }

void mostrarAjustes() {
  aviso("Calibracion %s | reposo %.1f | contraccion %.1f | umbral %.0f %% | modo %s",
       calibValida ? "valida" : "NO valida", envReposo, envMax, UMBRAL_FRACCION * 100, NOMBRE_MODO[modo]);
  aviso("Rango %.0f-%.0f grados | escalon %.1f grados cada %lu ms | repeticiones %lu",
       thetaMin, thetaMax, stepDeg, stepMs, reps);
  aviso("Velocidad del servo: %.0f %%", velPct);
  aviso("Servo: extendido %.0f grados fisicos, flexion maxima %.0f (giro %s)%s",
       abiertoFis, angFisico(thetaMax), dirGiro > 0 ? "sube" : "baja", recorridoGuardado ? "" : " [sin ensenar]");
}

// ================= AJUSTES =================
void cambiarSensibilidadA(float valor) {
  UMBRAL_FRACCION = constrain(valor, UMBRAL_MIN, UMBRAL_MAX);
  calcularUmbrales();
  marcarCambio();
  aviso("Umbral: %.0f %% de la contraccion calibrada", UMBRAL_FRACCION * 100);
  beepSinEsperar(40);
  emitirInfo();
}

void fijarThetaMax(float valor) {
  float tope = flexionPermitida();
  float nuevo = constrain(valor, min(thetaMin + MIN_ESPAN, tope), tope);
  if (fabs(nuevo - thetaMax) < 0.01f) { beepSinEsperar(150); emitirInfo(); return; }
  thetaMax = nuevo;
  asegurarLimites();
  manObjetivo = min(manObjetivo, thetaMax);
  char t[24]; snprintf(t, sizeof(t), "ANG MAX %d", (int)(thetaMax + 0.5f));
  mensajePantalla(t);
  aviso("thetaMax: %.0f grados", thetaMax);
  beepSinEsperar(30);
  if (!enParo && !enRecorrido) {
    if (modo == ASISTIDO && (estado == SOSTENIDO || estado == FLEXIONANDO)) iniciarTrayectoria(thetaMax);
    if (modo == ESCALONADO && pos > thetaMax + 0.05f) iniciarTrayectoriaDur(thetaMax, T_ESCALON_MS);
  }
  marcarCambio();
  emitirInfo();
}

void fijarThetaMin(float valor) {
  float nuevo = constrain(valor, 0.0f, max(0.0f, min(THETA_MIN_TOPE, thetaMax - MIN_ESPAN)));
  if (fabs(nuevo - thetaMin) < 0.01f) { emitirInfo(); return; }
  thetaMin = nuevo;
  char t[24]; snprintf(t, sizeof(t), "ANG MIN %d", (int)(thetaMin + 0.5f));
  mensajePantalla(t);
  aviso("thetaMin: %.0f grados", thetaMin);
  beepSinEsperar(30);
  if (!enParo && !enRecorrido) {                  // en reposo se desplaza suavemente
    objetivoProp = thetaMin;
    if ((modo == ASISTIDO || modo == ESCALONADO) && (estado == REPOSO || estado == EXTENDIENDO)) iniciarTrayectoria(thetaMin);
  }
  marcarCambio();
  emitirInfo();
}

void fijarStepDeg(float v) { stepDeg = constrain(v, STEP_DEG_MIN, STEP_DEG_MAX); aviso("Escalon: %.1f grados", stepDeg); beepSinEsperar(30); marcarCambio(); emitirInfo(); }
void fijarStepMs(long v)   { stepMs = (unsigned long)constrain(v, (long)STEP_MS_MIN, (long)STEP_MS_MAX); aviso("Pausa entre escalones: %lu ms", stepMs); beepSinEsperar(30); marcarCambio(); emitirInfo(); }

void fijarVelocidad(float v) {
  velPct = constrain((float)(int)(v + 0.5f), VEL_MIN_PCT, VEL_MAX_PCT);
  aviso("Velocidad del servo: %.0f %%", velPct);
  marcarCambio();
  emitirInfo();
}

// Orden de posicion en modo MANUAL: llega muchas veces por segundo, por eso no escribe mensajes.
void fijarManual(float v) {
  if (modo != MANUAL || enParo) { aviso("MAN ignorado: activa MODE:MANUAL y quita el paro."); return; }
  manObjetivo = constrain(v, 0.0f, min(MAN_TOPE, thetaMax));
  tMan = millis();
}

void cambiarModo(Modo nuevo) {
  modo = nuevo;
  estado = REPOSO; vel = 0; armado = false; tSobre = tBajo = millis();
  tPropAlto = 0; bloqueoProp = false; cicloAbierto = false;
  objetivoProp = thetaMin; trayActiva = false;
  manObjetivo = thetaMin; tMan = millis();
  if (!enParo && modo != PROPORCIONAL && fabs(pos - thetaMin) > 0.5f) iniciarTrayectoria(thetaMin);
  aviso("Modo: %s", NOMBRE_MODO[modo]);
  emitirEvento("CAMBIO_MODO", NOMBRE_MODO[modo]);
  beepSinEsperar(60);
  marcarCambio();
  emitirInfo();
}

// ================= CALIBRACION =================
void medir(unsigned long ms, float &media, float &desv, const char* titulo) {
  double s = 0, s2 = 0; unsigned long n = 0;
  unsigned long t0 = millis();
  long ultimo = -1;
  while (millis() - t0 < ms) {
    float e = env;
    s += e; s2 += (double)e * e; n++;
    long resta = (long)((ms - (millis() - t0) + 999) / 1000);
    if (resta != ultimo) { ultimo = resta; aviso("      %ld...", resta); pantallaCuenta(titulo, resta); }
    atender();
    delay(1);
  }
  media = n ? s / n : 0;
  double v = n ? s2 / n - (double)media * media : 0;
  desv = v > 0 ? sqrt(v) : 0;
}

float medirPico(unsigned long ms, const char* titulo) {
  const int MAXM = 800;
  static float buf[MAXM];
  int n = 0;
  unsigned long t0 = millis(), tm = 0;
  long ultimo = -1;
  while (millis() - t0 < ms) {
    if (millis() - tm >= 10 && n < MAXM) { tm = millis(); buf[n++] = env; }
    long resta = (long)((ms - (millis() - t0) + 999) / 1000);
    if (resta != ultimo) { ultimo = resta; aviso("      %ld...", resta); pantallaCuenta(titulo, resta); }
    atender();
    delay(1);
  }
  if (n == 0) return 0;
  for (int i = 1; i < n; i++) { float v = buf[i]; int j = i - 1; while (j >= 0 && buf[j] > v) { buf[j + 1] = buf[j]; j--; } buf[j + 1] = v; }
  return buf[(int)(n * 0.75f)];                // percentil 75
}

void cuentaRegresiva(unsigned long ms, const char* titulo) {
  unsigned long t0 = millis();
  long ultimo = -1;
  while (millis() - t0 < ms) {
    long resta = (long)((ms - (millis() - t0) + 999) / 1000);
    if (resta != ultimo) { ultimo = resta; aviso("      %ld...", resta); pantallaCuenta(titulo, resta); }
    digitalWrite(PIN_LED, ((millis() - t0) / 250) % 2);
    atender();
    delay(5);
  }
  digitalWrite(PIN_LED, LOW);
}

void calibracionFija() {
  if (ocupado) return;
  if (enParo) reanudar();
  ocupado = true;
  calibValida = false;
  estado = REPOSO; vel = 0;
  irAReposoSuave();
  aviso("=== CALIBRACION PREDETERMINADA: deja la mano quieta 3 s ===");
  emitirEvento("CALIBRACION_INICIO", "fija: mano quieta 3 s");
  pantallaTexto("INICIO", "MANO QUIETA", "3 segundos");
  reiniciarFiltroPedido = true;
  esperarAtendiendo(800);
  float m, d;
  medir(500, m, d, "QUIETO");
  medir(3000, envReposo, sdReposo, "QUIETO");
  sdReposo = max(sdReposo, RUIDO_MIN_FIJO);
  envMax = envReposo + CONTRASTE_FIJO;
  reposoDin = envReposo;
  calcularUmbrales();
  calibValida = true;
  aviso("Reposo %.1f (ruido %.1f) | contraste fijo %.1f | umbral ON %.1f", envReposo, sdReposo, CONTRASTE_FIJO, umbralOn);
  if (envReposo > 150) aviso("AVISO: reposo alto (>150). Desenchufa la laptop y revisa los electrodos.");
  aviso("Calibracion valida (fija). Para la completa envia C o manten BOOT 2 s.");
  emitirEvento("CALIBRACION_OK", "fija");
  if (!enParo) { pantallaTexto("LISTO", "Calibracion fija", "c / BOOT 2s: completa"); beepAtendiendo(300); esperarAtendiendo(500); }
  armado = false; tSobre = tBajo = millis();
  ocupado = false;
  emitirInfo();
}

void calibrar() {
  if (ocupado) return;
  if (enParo) reanudar();
  ocupado = true;
  calibValida = false;
  estado = REPOSO; vel = 0;
  irAReposoSuave();
  buzzerOff();
  aviso("=========== CALIBRACION COMPLETA ===========");
  emitirEvento("CALIBRACION_INICIO", "completa");
  reiniciarFiltroPedido = true;
  esperarAtendiendo(600);

  aviso("PREPARATE: electrodos puestos, brazo apoyado y relajado.");
  pantallaTexto("CALIBRACION", "PREPARATE", "Brazo apoyado y quieto");
  esperarAtendiendo(1500);
  cuentaRegresiva(CAL_ESPERA_MS, "PREPARATE");

  aviso(">>> 1) RELAJA la mano (%lu s)", CAL_REPOSO_MS / 1000);
  beepAtendiendo(150);
  digitalWrite(PIN_LED, HIGH);
  float m, d;
  medir(500, m, d, "RELAJA");
  medir(CAL_REPOSO_MS - 500, envReposo, sdReposo, "RELAJA");
  aviso("Diagnostico: reposo sin filtro de red %.1f -> con filtro %.1f", (float)envSinFiltroRed, envReposo);
  digitalWrite(PIN_LED, LOW);

  aviso("Sigue relajado. Preparate para MOVER el indice.");
  cuentaRegresiva(CAL_PAUSA_MS, "LISTO...");

  aviso(">>> 2) MUEVE el indice: doblalo y estiralo varias veces (%lu s)", CAL_FUERZA_MS / 1000);
  pitidos(2, 120);
  digitalWrite(PIN_LED, HIGH);
  envMax = medirPico(CAL_FUERZA_MS, "MUEVE");
  digitalWrite(PIN_LED, LOW);
  aviso("Listo, ya puedes relajar.");

  float contraste = envMax - envReposo;
  calibValida = (envMax > envReposo * 1.3f) && (contraste > 4 * sdReposo) && (muestrasSaturadas < 100);
  reposoDin = envReposo;
  calcularUmbrales();
  aviso("Reposo %.1f (ruido %.1f) | contraccion %.1f | umbral ON %.1f | OFF %.1f", envReposo, sdReposo, envMax, umbralOn, umbralOff);
  if (calibValida) {
    aviso("Calibracion valida. Modo %s, umbral %.0f %%", NOMBRE_MODO[modo], nivelUmbral() * 100);
    guardarAjustes();
    emitirEvento("CALIBRACION_OK", "completa");
    if (!enParo) { pantallaTexto("CALIBRACION", "VALIDA", "Guardada en memoria"); beepAtendiendo(500); esperarAtendiendo(500); }
  } else {
    aviso("Calibracion NO VALIDA: movimiento %.1f veces el reposo (minimo 1.3) y %.1f veces el ruido (minimo 4).",
         envMax / max(envReposo, 0.001f), contraste / max(sdReposo, 0.001f));
    aviso("Revisa electrodos y laptop desenchufada. Envia C o manten BOOT 2 s.");
    emitirEvento("CALIBRACION_FAIL", "revisar electrodos");
    if (!enParo) { pantallaTexto("CALIBRACION", "NO VALIDA", "Manten BOOT 2 s"); pitidos(3, 80); }
  }
  armado = false; tSobre = tBajo = millis();
  ocupado = false;
  emitirInfo();
}

// ================= DEMOSTRACION =================
void demostracion() {
  if (ocupado) return;
  if (enParo) { aviso("Primero reanuda (BOOT o x)."); return; }
  ocupado = true;
  aviso("Demostracion: dos flexiones suaves...");
  pantallaTexto("PRUEBA", "DEMO", "Dos flexiones suaves");
  emitirEvento("DEMO_INICIO", "2 ciclos");
  for (int c = 0; c < 2 && !enParo; c++) {
    for (int k = 0; k < 2 && !enParo; k++) {
      iniciarTrayectoria(k == 0 ? thetaMax : thetaMin);
      estado = (k == 0) ? FLEXIONANDO : EXTENDIENDO;
      while (trayActiva && !enParo) { avanzarTrayectoria(); moverServo(); esperarAtendiendo(20); }
      if (enParo) break;
      estado = (k == 0) ? SOSTENIDO : REPOSO;
      esperarAtendiendo(400);
    }
  }
  emitirEvento("DEMO_FIN", enParo ? "interrumpida" : "completa");
  estado = REPOSO; vel = 0; objetivoProp = thetaMin; manObjetivo = thetaMin; cicloAbierto = false;
  armado = false; tSobre = tBajo = millis();
  ocupado = false;
}

// ================= MODO RECORRIDO (sin bloqueo) =================
void informarAnguloFisico() {
  char a[12]; snprintf(a, sizeof(a), "%.0f", recFis);
  emitirEvento("RECORRIDO_ANGULO", a);
  char t[24]; snprintf(t, sizeof(t), "FIS %d", (int)recFis);
  mensajePantalla(t);
}

void iniciarRecorrido() {
  if (ocupado || enRecorrido) return;
  if (enParo) reanudar();
  enRecorrido = true;
  estado = REPOSO; trayActiva = false; vel = 0; cicloAbierto = false;
  recPaso = 0;
  recFis = recorridoGuardado ? abiertoFis : ANG_INICIO_PRIMERA_VEZ;
  recRef = recFis;
  recBootAntes = digitalRead(PIN_BOOT) == LOW;
  recEsperaBotones = digitalRead(PIN_SUBIR) == LOW || digitalRead(PIN_BAJAR) == LOW;
  conectarServo();
  servo.writeMicroseconds(angToUs(recFis));
  aviso("=========== MODO RECORRIDO ===========");
  aviso("a/z = 2 grados, A/Z = 10. g (o BOOT corto) guarda. q o R sale.");
  aviso("Paso 1: lleva el servo al punto de INICIO (dedo estirado) y envia g.");
  emitirEvento("RECORRIDO_INICIO", "paso 1: punto inicial");
  informarAnguloFisico();
}

void volverDeRecorrido(float destinoFis) {
  recPaso = 2;
  recDesde = recFis; recHasta = destinoFis;
  recT0 = millis();
}

void guardarPuntoRecorrido() {
  if (recPaso == 0) {
    recInicio = recFis; recPaso = 1;
    aviso("INICIO guardado en %.0f. Paso 2: lleva el servo al FINAL y envia g.", recFis);
    emitirEvento("RECORRIDO_PASO", "paso 2: punto final");
    mensajePantalla("INICIO OK");
    beepSinEsperar(150);
  } else if (recPaso == 1) {
    float rango = fabs(recFis - recInicio);
    if (rango < RECORRIDO_MINIMO) {
      aviso("El final esta muy cerca del inicio (%.0f grados). Necesita al menos %.0f.", rango, RECORRIDO_MINIMO);
      beepSinEsperar(300);
      return;
    }
    abiertoFis = recInicio;
    dirGiro = (recFis > recInicio) ? +1 : -1;
    thetaMax = min(rango, THETA_TOPE);
    asegurarLimites();
    guardarRecorrido();
    aviso("FINAL guardado. Recorrido util de %.0f grados, giro %s.", thetaMax, dirGiro > 0 ? "sube" : "baja");
    char d[32]; snprintf(d, sizeof(d), "rango %d giro %d", (int)thetaMax, dirGiro);
    emitirEvento("RECORRIDO_GUARDADO", d);
    beepSinEsperar(300);
    volverDeRecorrido(angFisico(thetaMin));
  }
}

void comandoRecorrido(char c) {
  if (recPaso == 2) return;                       // ya esta volviendo
  float delta = 0;
  if (c == 'a') delta = +2;
  if (c == 'z') delta = -2;
  if (c == 'A') delta = +10;
  if (c == 'Z') delta = -10;
  if (delta != 0) {
    recFis = constrain(recFis + delta, 0.0f, 180.0f);
    servo.writeMicroseconds(angToUs(recFis));
    aviso("Angulo fisico: %.0f", recFis);
    informarAnguloFisico();
  } else if (c == 'g') guardarPuntoRecorrido();
  else if (c == 'q' || c == 'r' || c == 'R') {
    aviso("Modo recorrido cancelado.");
    emitirEvento("RECORRIDO_CANCELADO", "por comando");
    volverDeRecorrido(angFisico(thetaMin));
  }
}

void tareaRecorrido(unsigned long ms) {
  if (recPaso == 2) {                             // regreso suave de 1 s
    float t = (ms - recT0) / 1000.0f;
    if (t >= 1.0f) {
      recFis = recHasta;
      servo.writeMicroseconds(angToUs(recFis));
      enRecorrido = false;
      pos = thetaMin; objetivoProp = thetaMin; manObjetivo = thetaMin; estado = REPOSO; armado = false; tSobre = tBajo = ms;
      emitirInfo();
    } else {
      recFis = recDesde + (recHasta - recDesde) * minimoTiron(t);
      servo.writeMicroseconds(angToUs(recFis));
    }
    return;
  }
  bool sub = digitalRead(PIN_SUBIR) == LOW, baj = digitalRead(PIN_BAJAR) == LOW;
  if (recEsperaBotones) { if (!sub && !baj) recEsperaBotones = false; }
  else if (sub != baj && ms - recRep > 150) { recRep = ms; comandoRecorrido(sub ? 'a' : 'z'); }
  bool boot = digitalRead(PIN_BOOT) == LOW;
  if (!boot && recBootAntes) comandoRecorrido('g');      // BOOT corto = guardar punto
  recBootAntes = boot;
}

// ================= CONTROL =================
// Deteccion comun: devuelve el nivel y actualiza nivel sostenido, rearme y temporizadores.
float observarMusculo(unsigned long ms) {
  float n    = nivel();
  float nOn  = nivelUmbral();
  float nOff = nivelLiberacion();
  bool activo = n > nOn && env < envMax * 3;
  if (estado == FLEXIONANDO || estado == SOSTENIDO) {
    float tau = (n > nivelSost) ? TAU_SOST_SUBE : TAU_SOST_BAJA;
    nivelSost += (0.02f / tau) * (n - nivelSost);
  } else nivelSost = n;
  bool relajado = (n < nOff) || (n < nivelSost * SOLTAR_FRACCION);
  if (n < nOn) armado = true;
  if (!armado) activo = false;
  if (!activo)   tSobre = ms;
  if (!relajado) tBajo  = ms;
  return n;
}

void volverAThetaMin(unsigned long ms) {
  estado = EXTENDIENDO; armado = false; tSobre = ms;
  iniciarTrayectoria(thetaMin);
}

void limiteDeTiempo(unsigned long ms, const char* detalle) {
  aviso("Limite de tiempo flexionado (%s): el dedo regresa. Relaja para volver a usarlo.", detalle);
  emitirEvento("LIMITE_15S", detalle);
  volverAThetaMin(ms);
  beepSinEsperar(250);
}

void controlAsistido(unsigned long ms) {
  float n = observarMusculo(ms);
  switch (estado) {
    case REPOSO:
      if (ms - tSobre >= T_ON_MS) {
        estado = FLEXIONANDO; nivelSost = n; tFlexIni = ms; iniciarTrayectoria(thetaMax);
        if (SONIDO_MOVIMIENTO) beepSinEsperar(40);
      }
      break;
    case FLEXIONANDO:                           // como en v5.5: los primeros 900 ms se completan siempre
      if (ms - tFlexIni >= T_MOV_MS && ms - tBajo >= T_OFF_MS) volverAThetaMin(ms);   // solo ocurre a velocidad < 100 %
      else if (!trayActiva) estado = SOSTENIDO;
      break;
    case SOSTENIDO:
      if (ms - tBajo >= T_OFF_MS) volverAThetaMin(ms);
      else if (ms - tFlexIni >= T_MAX_FLEXION_MS) limiteDeTiempo(ms, "asistido");
      break;
    case EXTENDIENDO:
      if (ms - tSobre >= T_ON_MS) { estado = FLEXIONANDO; nivelSost = n; tFlexIni = ms; iniciarTrayectoria(thetaMax); }
      else if (!trayActiva) estado = REPOSO;
      break;
  }
  avanzarTrayectoria();
}

void siguienteEscalon() {
  float destino = min(pos + stepDeg, thetaMax);
  iniciarTrayectoriaDur(destino, T_ESCALON_MS);
}

void controlEscalonado(unsigned long ms) {
  float n = observarMusculo(ms);
  switch (estado) {
    case REPOSO:
      if (ms - tSobre >= T_ON_MS) {
        estado = FLEXIONANDO; nivelSost = n; tFlexIni = ms; siguienteEscalon();
        if (SONIDO_MOVIMIENTO) beepSinEsperar(40);
      }
      break;
    case FLEXIONANDO:
      if (ms - tBajo >= T_OFF_MS) volverAThetaMin(ms);
      else if (!trayActiva) { estado = SOSTENIDO; tEscPausa = ms; }
      break;
    case SOSTENIDO:
      if (ms - tBajo >= T_OFF_MS) volverAThetaMin(ms);
      else if (ms - tFlexIni >= T_MAX_FLEXION_ESCALONADO_MS) limiteDeTiempo(ms, "escalonado");
      else if (pos < thetaMax - 0.05f && ms - tEscPausa >= stepMs) { estado = FLEXIONANDO; siguienteEscalon(); }
      break;
    case EXTENDIENDO:
      if (ms - tSobre >= T_ON_MS) { estado = FLEXIONANDO; nivelSost = n; tFlexIni = ms; siguienteEscalon(); }
      else if (!trayActiva) estado = REPOSO;
      break;
  }
  avanzarTrayectoria();
}

// Acerca pos al destino con velocidad y aceleracion limitadas.
void seguirObjetivo(float destino, float vMax, float aMax, float dt) {
  float err  = destino - pos;
  float vDes = constrain(err * KP, -vMax, vMax);
  vel += constrain(vDes - vel, -aMax * dt, aMax * dt);
  pos += vel * dt;
  if (fabs(err) < 0.3f && fabs(vel) < 2) { pos = destino; vel = 0; }
}

void controlManual(unsigned long ms, float dt) {
  nivelSost = nivel();
  if (pos > thetaMin + 0.5f && ms - tMan >= T_MAX_FLEXION_MANUAL_MS) {
    manObjetivo = thetaMin; tMan = ms;
    aviso("Limite de tiempo flexionado (manual): el dedo regresa.");
    emitirEvento("LIMITE_15S", "manual");
    beepSinEsperar(250);
  }
  trayActiva = false;
  seguirObjetivo(constrain(manObjetivo, 0.0f, min(MAN_TOPE, thetaMax)), MAN_V * factorVel(), MAN_A * factorVel(), dt);
  if (vel > 1)                   estado = FLEXIONANDO;
  else if (vel < -1)             estado = EXTENDIENDO;
  else if (pos > thetaMin + 0.5f) estado = SOSTENIDO;
  else                           estado = REPOSO;
}

void controlProporcional(unsigned long ms, float dt) {
  float n = nivel();
  nivelSost = n;
  if (n < ZONA_MUERTA) n = 0;
  else n = (n - ZONA_MUERTA) / (1.0f - ZONA_MUERTA);
  if (n > 1) n = 1;
  if (n == 0) { tPropAlto = 0; bloqueoProp = false; }
  else {
    if (tPropAlto == 0) tPropAlto = ms;
    if (!bloqueoProp && ms - tPropAlto >= T_MAX_FLEXION_MS) {
      bloqueoProp = true;
      aviso("Limite de tiempo flexionado (proporcional): el dedo regresa. Relaja para volver a usarlo.");
      emitirEvento("LIMITE_15S", "proporcional");
      beepSinEsperar(250);
    }
  }
  if (bloqueoProp) n = 0;
  float nuevo = thetaMin + n * (thetaMax - thetaMin);
  if (fabs(nuevo - objetivoProp) >= BANDA_GRAD || n == 0 || n == 1) objetivoProp = nuevo;
  float anterior = pos;
  seguirObjetivo(objetivoProp, V_MAX * factorVel(), A_MAX * factorVel(), dt);
  // si cambiaron los limites, se entra al rango suavemente en vez de saltar
  pos = constrain(pos, min(thetaMin, anterior), max(thetaMax, anterior));
  if (bloqueoProp)               estado = (pos > thetaMin + 0.5f) ? EXTENDIENDO : REPOSO;
  else if (n > 0)                estado = SOSTENIDO;
  else if (pos > thetaMin + 0.5f) estado = EXTENDIENDO;
  else                           estado = REPOSO;
}

// Una repeticion = el dedo flexiona y vuelve a thetaMin.
void contarRepeticiones() {
  float minimo = (modo == PROPORCIONAL) ? 0.25f * (thetaMax - thetaMin) : 1.5f;
  if (pos > thetaMin + minimo) cicloAbierto = true;
  else if (cicloAbierto && estado == REPOSO && pos <= thetaMin + 0.5f) {
    cicloAbierto = false;
    reps++;
  }
}

void controlar(unsigned long ms, float dt) {
  bool saturado   = muestrasSaturadas > 150;
  bool habilitado = calibValida && !saturado;
  if (modo == MANUAL) {                           // posicionamiento por software: no depende del EMG
    controlManual(ms, dt);
    moverServo();
    cicloAbierto = false;
    digitalWrite(PIN_LED, habilitado && nivel() > nivelUmbral() ? HIGH : LOW);
    return;
  }
  if (!habilitado) {
    if (fabs(pos - thetaMin) > 0.5f && !trayActiva) iniciarTrayectoria(thetaMin);
    avanzarTrayectoria();
    estado = REPOSO; vel = 0; objetivoProp = thetaMin; tSobre = ms; cicloAbierto = false;
  } else if (modo == ASISTIDO)   controlAsistido(ms);
  else if (modo == ESCALONADO)   controlEscalonado(ms);
  else                           controlProporcional(ms, dt);
  moverServo();
  if (habilitado) contarRepeticiones();
  if (!habilitado) digitalWrite(PIN_LED, (ms / 150) % 2);
  else             digitalWrite(PIN_LED, nivel() > nivelUmbral() ? HIGH : LOW);
}

// ================= COMANDOS =================
void ejecutarComando(char c) {
  if (c == '?') { protocolo = PROTO_APP_ESCRITORIO; emitirEvento("PONG", "0"); return; }

  if (ocupado) {                                  // calibrando o en demo: solo se atiende el paro
    if (c == 'x' || c == 'X') activarParo("USB SERIAL");
    else if (c == 'i') emitirInfo();
    return;
  }
  if (c == 'X') { if (protocolo == PROTO_APP_ESCRITORIO) activarParo("APP"); else alternarParo(); return; }
  if (c == 'x') { alternarParo(); return; }
  if (enRecorrido) { comandoRecorrido(c); return; }

  switch (c) {
    case 'c': case 'C': calibrar(); break;
    case 'f': case 'F': calibracionFija(); break;
    case 's': case 'S': demostracion(); break;
    case 'r': case 'R': iniciarRecorrido(); break;
    case 'm': case 'M': cambiarModo(modo >= ESCALONADO ? ASISTIDO : (Modo)((int)modo + 1)); break;
    case 'e': cambiarModo(ESCALONADO); break;
    case '+': cambiarSensibilidadA(UMBRAL_FRACCION - 0.02f); break;   // mas sensible
    case '-': cambiarSensibilidadA(UMBRAL_FRACCION + 0.02f); break;   // menos sensible
    case 'a': fijarThetaMax(thetaMax + PASO_ANGULO); break;
    case 'z': fijarThetaMax(thetaMax - PASO_ANGULO); break;
    case 'i': mostrarAjustes(); emitirInfo(); break;
    case 'p': graficar = !graficar; break;
    case 'b': case 'B': borrarAjustes(); break;
    default: break;
  }
}

bool leerNumero(const char* s, float &v) {
  char* fin;
  v = strtof(s, &fin);
  while (*fin == ' ') fin++;
  return fin != s && *fin == 0 && isfinite(v);
}

void ejecutarLinea(const char* s) {
  if (strlen(s) == 1) { ejecutarComando(s[0]); return; }
  if (strcmp(s, "STOP") == 0) { activarParo("APP"); return; }       // nunca reanuda
  if (ocupado || enRecorrido) { aviso("Comando ignorado mientras el equipo esta ocupado: %s", s); return; }

  float v;
  if (strncmp(s, "MODE:", 5) == 0) {
    const char* a = s + 5;
    for (int i = 0; i < 4; i++) {
      if ((a[0] == '0' + i && a[1] == 0) || strcasecmp(a, NOMBRE_MODO[i]) == 0) { cambiarModo((Modo)i); return; }
    }
  }
  else if (strncmp(s, "VEL:", 4) == 0      && leerNumero(s + 4, v)) { fijarVelocidad(v); return; }
  else if (strncmp(s, "MAN:", 4) == 0      && leerNumero(s + 4, v)) { fijarManual(v); return; }
  else if (strncmp(s, "TMIN:", 5) == 0     && leerNumero(s + 5, v)) { fijarThetaMin(v); return; }
  else if (strncmp(s, "TMAX:", 5) == 0     && leerNumero(s + 5, v)) { fijarThetaMax(v); return; }
  else if (strncmp(s, "STEP_DEG:", 9) == 0 && leerNumero(s + 9, v)) { fijarStepDeg(v); return; }
  else if (strncmp(s, "STEP_MS:", 8) == 0  && leerNumero(s + 8, v)) { fijarStepMs((long)v); return; }
  else if (strncmp(s, "SENS:", 5) == 0     && leerNumero(s + 5, v)) { cambiarSensibilidadA(v); return; }
  // formas cortas de la aplicacion de escritorio
  else if (s[0] == 'M' && leerNumero(s + 1, v)) { fijarThetaMax(v); return; }
  else if (s[0] == 'N' && leerNumero(s + 1, v)) { fijarThetaMin(v); return; }
  else if (s[0] == 'K' && leerNumero(s + 1, v)) { fijarStepDeg(v); return; }
  else if (s[0] == 'W' && leerNumero(s + 1, v)) { fijarStepMs((long)v); return; }
  else if (s[0] == 'U' && leerNumero(s + 1, v)) { cambiarSensibilidadA(v); return; }
  aviso("Comando no reconocido: %s", s);
}

// Letras que pueden ser un comando suelto o el comienzo de uno de texto.
bool puedeSerInicio(char c) { return strchr("SMTNKWUV", c) != nullptr && c != 0; }

bool continuaComando(char c) {
  if (memchr(rxBuf, ':', rxLen) != nullptr) return true;                 // ya vienen los valores
  static const char* PALABRAS[] = {"STOP", "SENS:", "STEP_DEG:", "STEP_MS:", "MODE:", "TMIN:", "TMAX:", "VEL:", "MAN:"};
  char candidato[sizeof(rxBuf)];
  memcpy(candidato, rxBuf, rxLen);
  candidato[rxLen] = c; candidato[rxLen + 1] = 0;
  for (const char* p : PALABRAS) if (strncmp(p, candidato, rxLen + 1) == 0) return true;
  if (strchr("MNKWU", rxBuf[0]) != nullptr && (isdigit((unsigned char)c) || c == '.'))
    return rxLen == 1 || isdigit((unsigned char)rxBuf[1]) || rxBuf[1] == '.';
  return false;
}

void ejecutarBuffer() {
  char copia[sizeof(rxBuf)];
  memcpy(copia, rxBuf, rxLen);
  copia[rxLen] = 0;
  rxLen = 0;                         // se vacia ANTES de ejecutar: una calibracion vuelve a leer el Serial
  ejecutarLinea(copia);
}

void procesarByte(char c) {
  if (c == '\r') return;
  if (c == '\n') { if (rxLen) ejecutarBuffer(); return; }
  if (rxLen > 0) {
    if (rxLen >= sizeof(rxBuf) - 2) { rxLen = 0; return; }
    if (continuaComando(c)) { rxBuf[rxLen++] = c; rxT = millis(); return; }
    if (rxLen == 1) ejecutarBuffer(); else rxLen = 0;
  }
  if (c == ' ') return;
  if (puedeSerInicio(c)) { rxBuf[0] = c; rxLen = 1; rxT = millis(); }
  else ejecutarComando(c);
}

void leerSerial() {
  int leidos = 0;
  while (Serial.available() && leidos++ < 128) procesarByte((char)Serial.read());
  if (rxLen == 1 && millis() - rxT > T_LETRA_MS && !Serial.available()) ejecutarBuffer();
  else if (rxLen > 1 && millis() - rxT > T_LINEA_MS) rxLen = 0;
}

// ================= PULSADORES =================
void leerPulsador(int pin, unsigned long &tPres, unsigned long &tRep, float delta, unsigned long ms) {
  if (digitalRead(pin) == LOW) {
    if (tPres == 0) { tPres = ms; tRep = ms; }
    else if (ms - tPres > 30 && tRep == tPres) { fijarThetaMax(thetaMax + delta); tRep = ms + 300; }
    else if (tRep != tPres && (long)(ms - tRep) >= 0 && ms - tPres > 600) { fijarThetaMax(thetaMax + delta); tRep = ms + 300; }
  } else tPres = 0;
}

void gestionarBoot(unsigned long ms) {
  if (digitalRead(PIN_BOOT) == LOW) {
    if (tBoot == 0) {
      tBoot = ms; bootLargo = false;
      pulsoEnParo = enParo;
      if (!enParo) activarParo("BOTON BOOT");           // actua al instante
    }
    if (!bootLargo && ms - tBoot > 2000) {
      bootLargo = true;
      pantallaTexto("BOOT", "SUELTA", "para recalibrar");
      unsigned long t0 = millis();
      while (digitalRead(PIN_BOOT) == LOW && millis() - t0 < 10000) { leerSerial(); emitirTelemetria(); delay(5); }
      if (digitalRead(PIN_BOOT) == HIGH) { calibrar(); tBoot = 0; }
    }
  } else if (tBoot != 0) {
    if (!bootLargo && pulsoEnParo && ms - tBoot < 1000) reanudar();
    tBoot = 0;
  }
}

void gestionarPulsadores(unsigned long ms) {
  bool sub = digitalRead(PIN_SUBIR) == LOW, baj = digitalRead(PIN_BAJAR) == LOW;
  if (esperarSoltarAmbos) { if (!sub && !baj) { esperarSoltarAmbos = false; iniciarRecorrido(); } return; }
  if (sub && baj) {                                  // SUBIR + BAJAR 3 s = modo recorrido
    if (tAmbos == 0) tAmbos = ms;
    else if (ms - tAmbos > 3000) { esperarSoltarAmbos = true; tAmbos = 0; mensajePantalla("SUELTA AMBOS"); }
    tSubir = tBajar = 0;
    return;
  }
  tAmbos = 0;
  leerPulsador(PIN_SUBIR, tSubir, tRepSubir, +PASO_ANGULO, ms);
  leerPulsador(PIN_BAJAR, tBajar, tRepBajar, -PASO_ANGULO, ms);
}

// ================= SETUP =================
void setup() {
  Serial.setTxBufferSize(TX_BUFFER_BYTES);      // antes de begin()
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
  delay(250);
  iniciarPantalla();
  if (!oledOk) aviso("AVISO: no se encontro la pantalla OLED (SDA=21, SCL=22, VCC=3V3). Sigo intentando.");
  pantallaTexto("ORTESIS INDICE", "v5.8", "Iniciando...");

  if (BORRAR_MEMORIA_AL_INICIAR) borrarAjustes();
  cargarRecorridoYLimites();
  conectarServo();
  pos = thetaMin; objetivoProp = thetaMin;
  moverServo();

  notch1.configurar(FREC_RED, 1000, Q_RED);
  notch2.configurar(FREC_RED * 2, 1000, Q_RED);
  notch3.configurar(FREC_RED * 3, 1000, Q_RED);
  xTaskCreatePinnedToCore(tareaMuestreo, "muestreo", 4096, nullptr, 2, nullptr, 0);

  aviso("Ortesis de indice - programa v5.8");
  delay(100);                                    // la tarea de muestreo empieza a latir
  ultLatido = latidos; tLatido = millis();
  beepSinEsperar(80);
  ocupado = true;
  esperarAtendiendo(700);
  ocupado = false;
  buzzerOff(); buzzerHasta = 0;

  if (CALIBRACION_FIJA) calibracionFija();
  else if (USAR_CALIBRACION_GUARDADA && cargarAjustes()) {
    reiniciarFiltroPedido = true;
    esperarAtendiendo(600);
    reposoDin = envReposo;
    calcularUmbrales();
    calibValida = true;
    aviso("Calibracion cargada de la memoria.");
    mostrarAjustes();
    tSobre = tBajo = millis();
  } else calibrar();
  tCtrl = millis();
}

// ================= LOOP =================
void loop() {
  leerSerial();
  unsigned long ms = millis();

  // 1) Seguridad, control y servo cada 20 ms
  if (ms - tCtrl >= T_CONTROL_MS) {
    float dt = (ms - tCtrl) / 1000.0f;
    if (dt > 0.05f) dt = 0.05f;
    tCtrl = ms;
    vigilar(ms);
    actualizarDeriva(dt);
    if (!enParo) {
      if (enRecorrido) tareaRecorrido(ms);
      else controlar(ms, dt);
    }
  }

  // 2) Alarma durante el paro: tres pitidos cada 2 s y LED parpadeando
  if (enParo) {
    unsigned long f = ms % 2000;
    ponerBuzzer(f < 600 && (f % 200) < 100);
    digitalWrite(PIN_LED, (ms / 100) % 2);
  }

  // 3) Apagar el pitido corto
  if (!enParo && buzzerHasta && (long)(millis() - buzzerHasta) >= 0) { buzzerOff(); buzzerHasta = 0; }

  // 4) Pantalla cada 100 ms
  if (ms - tOled >= 100) {
    tOled = ms;
    static unsigned long tReintento = 0;
    if (!oledOk && ms - tReintento > 2000) {
      tReintento = ms;
      iniciarPantalla();
      if (oledOk) aviso("Pantalla OLED encontrada.");
    }
    if (enParo) pantallaParo(); else pantallaTrabajo();
  }

  // 5) Telemetria a 50 Hz
  emitirTelemetria();

  // 6) Pulsadores (en modo recorrido los atiende tareaRecorrido)
  if (!enRecorrido) {
    gestionarBoot(millis());
    gestionarPulsadores(millis());
  }

  // 7) Guardar ajustes 3 s despues del ultimo cambio
  if (guardarPendiente && millis() - tCambioAjuste > 3000) {
    guardarPendiente = false;
    guardarAjustes();
  }
}
