/*
  KEYPAD ESP-NOW -> PUENTE -> LinuxCNC (ESP32-S3)
  Arduino IDE

  Modulo de entradas: teclado matricial 4x4. Manda al puente el estado de
  las 16 teclas por ESP-NOW, con el mismo formato que las perillas:

    Modulo -> puente:  KN|KEYS|K<hhhh>   estado de las teclas, 16 bits en hex
                                         (bit 0 = tecla 00 ... bit 15 = tecla 15)
                                         Se manda al instante cuando cambia una tecla y se
                                         repite cada 1 s (sirve tambien como latido).
                       KN|KEYS|T<n>      ActiveTool (u32 en decimal); llega a
                                         LinuxCNC como knobs.io.in-0. Se manda al cambiar y cada 1 s.
    Puente -> modulo:  KN|KEYS|O<a>,<b>  dos valores u32 en decimal (salidas).
                                         LinuxCNC los manda al cambiar y cada 1 s.
                                         Se reciben en la funcion recibirSalidas(a, b).

  Numeracion: tecla = fila * 4 + columna (fila y columna desde 0)
      Fila 1:  00 01 02 03
      Fila 2:  04 05 06 07
      Fila 3:  08 09 10 11
      Fila 4:  12 13 14 15

  Conexion (los 8 pines del teclado, filas primero, de izquierda a derecha):
    Filas    1..4 -> GPIO 4, 5, 6, 7        (salidas)
    Columnas 1..4 -> GPIO 15, 16, 17, 18    (entradas con pull-up interno)

  Pantalla OLED I2C (SSD1306, 128x64):
    VCC -> 3.3V   GND -> GND   SDA -> GPIO 8   SCL -> GPIO 9
    Libreria: Adafruit SSD1306 (y Adafruit GFX).

  Salida 0-10 V (tarjeta PW1VA01, convierte PWM a voltaje):
    GPIO 10 -> PWM (signal+)     GND del ESP32 -> GND de la señal PWM
    Vin de la tarjeta -> fuente de 12 a 30 V (no del ESP32)
    GND de la fuente debe unirse al GND del ESP32
    La salida es el valor A: 0 .. A_MAX -> 0 .. 100 % de PWM

  LED RGB integrado (WS2812):
    Copia el valor A: A = 0 -> apagado, A = A_MAX -> rojo al maximo.
    Si el LED no esta en el pin por defecto de tu placa, cambia LED_PIN.

  Encoder absoluto de 8 bits en codigo Gray:
    Bit 0 (LSB) .. bit 7 (MSB) -> GPIO 1, 2, 11, 12, 13, 14, 21, 47
    Comun / GND del encoder -> GND del ESP32
    Las entradas NO aceptan 5 V ni 24 V: usa salidas NPN de colector abierto,
    contactos a GND, o adapta el nivel (optoacopladores).
    El valor decimal (0..255) se muestra en la OLED como "RAW = ".

  Si tu teclado resulta al reves (filas y columnas cambiadas), no pasa nada
  grave: solo cambia la numeracion. Se arregla con INVERTIR_EJES.

  Antes de cargarlo:
    - Copiar la MAC del puente en BRIDGE_MAC (la misma que usan tus perillas).
    - Mismo CANAL que el puente y las perillas.
    - Tools > USB CDC On Boot > Enabled si quieres ver mensajes de prueba
      por el monitor serial.

  Sin diodos, si se presionan 3 o mas teclas a la vez puede haber teclas
  fantasma. Con una tecla a la vez no hay problema.
*/
#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// ---- Configuracion ---------------------------------------------------------

// MAC del puente (la misma BRIDGE_MAC de tus perillas). Verificala: el puente
// la imprime por serial al arrancar.
const uint8_t BRIDGE_MAC[6] = {0xE0, 0x72, 0xA1, 0xF3, 0xD4, 0x54};
const uint8_t CANAL = 1;                 // mismo canal en puente y perillas

const uint8_t PIN_FILAS[4] = {4, 5, 6, 7};
const uint8_t PIN_COLS[4]  = {15, 16, 17, 18};
const bool INVERTIR_EJES = false;        // true si filas y columnas estan cambiadas

const uint32_t DEBOUNCE_MS = 20;         // antirrebote
const uint32_t SCAN_MS     = 2;          // cada cuanto se barre el teclado
const uint32_t LATIDO_MS   = 1000;       // reenvio del estado aunque no cambie
const bool DEBUG_SERIAL = true;          // imprime las teclas por el monitor serial

// Si dejan de llegar las salidas de LinuxCNC (PC apagada, puente caido...),
// se llama a recibirSalidas(0, 0) para dejar todo en un estado seguro.
const bool SALIDAS_A_CERO_SIN_DATOS = true;
const uint32_t TIMEOUT_SALIDAS_MS = 3000;

// ---- Salida PWM (valor A -> 0-10 V con la tarjeta PW1VA01) ----------------
const uint8_t  PIN_PWM  = 10;            // señal PWM hacia la tarjeta
const uint32_t PWM_FREC = 1000;          // Hz (revisa el rango que acepta tu tarjeta)
const uint8_t  PWM_BITS = 10;            // resolucion: 0..1023
const uint32_t A_MAX    = 1000;          // A = 0 -> 0 V, A = 1000 -> 10 V

// ---- LED RGB integrado (WS2812) -------------------------------------------
// GPIO 48 en las DevKitC-1 v1.0, GPIO 38 en las v1.1. Si tu placa define
// RGB_BUILTIN se usa ese; si no, se usa 48.
#ifdef RGB_BUILTIN
  const uint8_t LED_PIN = RGB_BUILTIN;
#else
  const uint8_t LED_PIN = 48;
#endif
const uint8_t LED_BRILLO_MAX = 255;      // brillo del rojo cuando A = A_MAX (0..255)

// ---- Pantalla OLED ---------------------------------------------------------
const uint8_t OLED_ANCHO = 128;
const uint8_t OLED_ALTO  = 64;
const uint8_t OLED_ADDR  = 0x3C;         // si no funciona, prueba 0x3D
const uint8_t PIN_SDA = 8;
const uint8_t PIN_SCL = 9;

Adafruit_SSD1306 display(OLED_ANCHO, OLED_ALTO, &Wire, -1);
bool oledOk = false;                     // false si no se encontro la pantalla

// ---- Encoder Gray de 8 bits ------------------------------------------------
const uint8_t PIN_ENC[8] = {1, 2, 11, 12, 13, 14, 21, 47};  // bit 0 .. bit 7
const bool ENC_ACTIVO_BAJO = true;       // true: la señal en GND vale 1
const uint32_t ENC_ESTABLE_MS = 3;       // filtro contra ruido y rebotes
const uint32_t OLED_REFRESCO_MS = 50;    // maximo 20 redibujos por segundo

uint8_t  encValor = 0;                   // valor decimal confirmado (0..255)
uint8_t  encCandidato = 0;
uint32_t tEnc = 0;
uint32_t vistaA = 0, vistaB = 0;         // valores A y B que se muestran
volatile bool refrescar = true;          // la lee la tarea de la pantalla

// ---- Estado ----------------------------------------------------------------
uint16_t estable   = 0;                  // estado confirmado (ya sin rebotes)
uint16_t candidato = 0;                  // ultima lectura cruda
uint32_t tCandidato = 0;                 // desde cuando se mantiene esa lectura
uint32_t tScan  = 0;
uint32_t tEnvio = 0;

// Valores recibidos desde LinuxCNC (los escribe el callback ESP-NOW, que corre
// en la tarea WiFi; el loop los lee con la seccion critica de abajo)
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
volatile uint32_t rxA = 0, rxB = 0;
volatile bool rxNuevo = false;
volatile uint32_t tRx = 0;
bool salidasVivas = false;               // true mientras sigan llegando datos

// Variable que se manda a LinuxCNC como entrada u32 (knobs.io.in-0)
uint32_t ActiveTool = 0;
uint32_t tEnvioTool = 0;


//TIMISA
const int pinSalida_1 = 39;
const int pinSalida_2 = 40;
const int pinSalida_3 = 41;
const int pinSalida_4 = 42;


// Envia "KN|KEYS|T<ActiveTool>" al puente
void enviarActiveTool() {
  char buf[32];
  int n = snprintf(buf, sizeof(buf), "KN|KEYS|T%lu", (unsigned long)ActiveTool);
  esp_now_send(BRIDGE_MAC, (const uint8_t *)buf, n);
  tEnvioTool = millis();
}

// ===========================================================================
//  AQUI RECIBES LOS 2 VALORES u32 DE LinuxCNC
//    a = knobs.io.out-0     b = knobs.io.out-1
//  Se llama al cambiar el valor y cada ~1 s (aunque no cambie).
// ===========================================================================
void mostrarSalidas(uint32_t a, uint32_t b) {
  vistaA = a;
  vistaB = b;
  refrescar = true;                      // se dibuja desde loop()
}


const uint8_t NUM_HTAS = 12;   // cambia aqui: 8, 10, 12, 21...


uint8_t Htas(uint8_t VAL);

void raw2ToolNumber() {

 ActiveTool = Htas(encValor);

}



// ---- Engrane animado (esquina inferior derecha, 42x42) ----------------------
uint8_t  animar = 0;                     // 0 = quieto, 1 = girando
int      anguloEngrane = 0;              // grados
uint32_t tAnim = 0;
const uint32_t ANIM_MS = 80;             // menor = gira mas rapido

void dibujarEngrane() {                  // engrane central + 4 flechas, 42x42
  const float cx = 106.5f, cy = 42.5f;
  auto px = [&](float ang, float r) { return (int)lroundf(cx + r * cosf(ang * DEG_TO_RAD)); };
  auto py = [&](float ang, float r) { return (int)lroundf(cy + r * sinf(ang * DEG_TO_RAD)); };

  // Engrane central de 8 dientes
  for (int i = 0; i < 8; i++) {
    float a = anguloEngrane + i * 45;
    int x1 = px(a - 17, 6.5), y1 = py(a - 17, 6.5);
    int x2 = px(a - 10, 10.5), y2 = py(a - 10, 10.5);
    int x3 = px(a + 10, 10.5), y3 = py(a + 10, 10.5);
    int x4 = px(a + 17, 6.5), y4 = py(a + 17, 6.5);
    display.fillTriangle(x1, y1, x2, y2, x3, y3, SSD1306_WHITE);
    display.fillTriangle(x1, y1, x3, y3, x4, y4, SSD1306_WHITE);
  }
  display.fillCircle(106, 42, 7, SSD1306_WHITE);
  display.fillCircle(106, 42, 3, SSD1306_BLACK);

  // 4 flechas en sentido horario
  for (int k = 0; k < 4; k++) {
    float ini = anguloEngrane + k * 90;
    float fin = ini + 55;
    for (float r = 15.5f; r <= 17.5f; r += 1.0f) {
      for (int g = 0; g < 55; g += 5) {
        display.drawLine(px(ini + g, r), py(ini + g, r),
                         px(ini + g + 5, r), py(ini + g + 5, r), SSD1306_WHITE);
      }
    }
    display.fillTriangle(px(fin + 24, 16.5), py(fin + 24, 16.5),
                         px(fin, 13),        py(fin, 13),
                         px(fin, 20.5),      py(fin, 20.5), SSD1306_WHITE);
  }
}

// ---- Cambio de herramienta -------------------------------------------------
uint32_t htaPedida = 0;                  // ultimo valor B valido recibido
bool     enCambio = false;
bool     primerDato = true;              // primer B recibido tras encender

// Se llama UNA vez cuando el carrusel llega a la herramienta pedida
void llegueAHta() {
  enCambio = false;
  animar = 0;                            // el engrane se detiene
  refrescar = true;
  // Aqui va codigo (detener el motor, meter el seguro, etc.)
secuencia();

}

// Espera los segundos indicados sin descuidar el encoder ni el puente

//TIMISA3

void secuencia() {

 espera(0.1);
  digitalWrite(pinSalida_1, LOW);
  digitalWrite(pinSalida_2, HIGH);
  espera(1);
  digitalWrite(pinSalida_2, LOW);

}


void espera(float segundos) {
  uint32_t inicio = millis();
  uint32_t duracion = segundos * 1000;

  while (millis() - inicio < duracion) {
    uint32_t ahora = millis();

    // Encoder
    uint8_t lectura = leerEncoder();
    if (lectura != encCandidato) {
      encCandidato = lectura;
      tEnc = ahora;
    } else if (encCandidato != encValor && ahora - tEnc >= ENC_ESTABLE_MS) {
      encValor = encCandidato;
      raw2ToolNumber();
      enviarActiveTool();
      refrescar = true;
    }

    // Llegada a la herramienta durante la espera
    if (enCambio && ActiveTool == htaPedida) llegueAHta();

    // Latidos hacia el puente
    if (ahora - tEnvio >= LATIDO_MS) enviarEstado();
    if (ahora - tEnvioTool >= LATIDO_MS) enviarActiveTool();

    // Animacion del engrane
    if (animar == 1 && ahora - tAnim >= ANIM_MS) {
      tAnim = ahora;
      anguloEngrane = (anguloEngrane + 15) % 360;
      refrescar = true;
    }

    delay(1);
  }
}

// Se llama UNA vez cada que LinuxCNC cambia el valor B (Asked Tool)
void EjecutaCambio(uint32_t pedida) {
  enCambio = true;
  animar = 1;                            // el engrane gira durante el cambio

  digitalWrite(pinSalida_1, HIGH);


}

void revisarAskedTool(uint32_t b) {
  if (primerDato) {                      // solo se guarda, no hay cambio
    primerDato = false;
    htaPedida = b;
    return;
  }
  if (b < 1 || b > NUM_HTAS || b == htaPedida) return;
  htaPedida = b;
  EjecutaCambio(b);
}

void dibujarPantalla() {
  if (!oledOk) return;
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.print("A = ");
  display.print((unsigned long)vistaA);
  display.setCursor(0, 16);
  display.print("Asked Tool = ");
  display.print((unsigned long)vistaB);
  display.setCursor(0, 32);
  display.print("RAW = ");
  display.print(encValor);
  display.setCursor(0, 48);
  display.print("Tool Nmb: ");
  display.print((unsigned long)ActiveTool);
  dibujarEngrane();
  display.display();
}

// Dibuja la OLED en el nucleo 0 para no frenar la lectura del encoder en loop()
void tareaPantalla(void *param) {
  for (;;) {
    if (refrescar) {
      refrescar = false;
      dibujarPantalla();
    }
    vTaskDelay(pdMS_TO_TICKS(OLED_REFRESCO_MS));
  }
}

// Lee los 8 bits en Gray y los convierte a binario
uint8_t leerEncoder() {
  uint8_t gray = 0;
  for (uint8_t i = 0; i < 8; i++) {
    bool bit = digitalRead(PIN_ENC[i]);
    if (ENC_ACTIVO_BAJO) bit = !bit;
    if (bit) gray |= (1 << i);
  }
  gray ^= gray >> 4;
  gray ^= gray >> 2;
  gray ^= gray >> 1;
  return gray;
}

// Convierte A (0..A_MAX) a ciclo de trabajo PWM (0..100 %)
void aplicarPWM(uint32_t a) {
  const uint32_t maxDuty = (1UL << PWM_BITS) - 1;
  if (a > A_MAX) a = A_MAX;
  uint32_t duty = (uint32_t)(((uint64_t)a * maxDuty) / A_MAX);
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
  ledcWrite(PIN_PWM, duty);
#else
  ledcWrite(0, duty);                    // canal 0
#endif
}

// Copia A al LED RGB: 0 = apagado, A_MAX = rojo al maximo (LED_BRILLO_MAX)
void aplicarLED(uint32_t a) {
  if (a > A_MAX) a = A_MAX;
  uint8_t rojo = (uint32_t)a * LED_BRILLO_MAX / A_MAX;
  neopixelWrite(LED_PIN, rojo, 0, 0);    // R, G, B
}

void recibirSalidas(uint32_t a, uint32_t b) {
  // Solo redibuja la pantalla si cambio algun valor (evita parpadeo y
  // no gasta tiempo del loop en cada latido de 1 s)
  static bool primera = true;
  static uint32_t ultA = 0, ultB = 0;
  if (primera || a != ultA || b != ultB) {
    primera = false;
    ultA = a;
    ultB = b;
    mostrarSalidas(a, b);
  }

  aplicarPWM(a);                         // A -> salida PWM -> 0-10 V
  aplicarLED(a);                         // A -> LED rojo (0 = apagado)

  if (DEBUG_SERIAL) {
    Serial.printf("Salidas: a=%lu b=%lu\n", (unsigned long)a, (unsigned long)b);
  }
}

// Paquete del puente: "KN|KEYS|O<a>,<b>". Corre en la tarea WiFi: aqui solo
// se guardan los datos; recibirSalidas() se llama desde loop().
void procesarPaquete(const uint8_t *data, int len) {
  char buf[40];
  if (len <= 9 || len >= (int)sizeof(buf)) return;
  memcpy(buf, data, len);
  buf[len] = 0;
  if (strncmp(buf, "KN|KEYS|O", 9) != 0) return;   // otro rol u otro mensaje
  char *fin;
  uint32_t a = strtoul(buf + 9, &fin, 10);
  if (*fin != ',') return;
  uint32_t b = strtoul(fin + 1, &fin, 10);
  portENTER_CRITICAL(&mux);
  rxA = a;
  rxB = b;
  tRx = millis();
  rxNuevo = true;
  portEXIT_CRITICAL(&mux);
}

#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  procesarPaquete(data, len);
}
#else
void onRecv(const uint8_t *mac, const uint8_t *data, int len) {
  procesarPaquete(data, len);
}
#endif

// Barre el teclado: pone una fila en LOW a la vez y lee las columnas.
// Las filas inactivas quedan en alta impedancia (INPUT) para que dos filas
// nunca queden en corto a traves de teclas presionadas.
uint16_t escanear() {
  uint16_t mascara = 0;
  for (uint8_t f = 0; f < 4; f++) {
    pinMode(PIN_FILAS[f], OUTPUT);
    digitalWrite(PIN_FILAS[f], LOW);
    delayMicroseconds(10);               // deja estabilizar la linea
    for (uint8_t c = 0; c < 4; c++) {
      if (digitalRead(PIN_COLS[c]) == LOW) {
        uint8_t tecla = INVERTIR_EJES ? (c * 4 + f) : (f * 4 + c);
        mascara |= (uint16_t)1 << tecla;
      }
    }
    pinMode(PIN_FILAS[f], INPUT);
  }
  return mascara;
}

// Envia "KN|KEYS|K<hhhh>" al puente
void enviarEstado() {
  char buf[24];
  int n = snprintf(buf, sizeof(buf), "KN|KEYS|K%04X", estable);
  esp_now_send(BRIDGE_MAC, (const uint8_t *)buf, n);
  tEnvio = millis();
}

void setup() {
  if (DEBUG_SERIAL) Serial.begin(115200);

  for (uint8_t f = 0; f < 4; f++) pinMode(PIN_FILAS[f], INPUT);
  for (uint8_t c = 0; c < 4; c++) pinMode(PIN_COLS[c], INPUT_PULLUP);

  for (uint8_t i = 0; i < 8; i++) pinMode(PIN_ENC[i], INPUT_PULLUP);
  delay(5);
  encValor = encCandidato = leerEncoder();


//TIMISA
  pinMode(pinSalida_1, OUTPUT);
  pinMode(pinSalida_2, OUTPUT);
  pinMode(pinSalida_3, OUTPUT);
  pinMode(pinSalida_4, OUTPUT);




  raw2ToolNumber();
  // LED RGB apagado al arrancar
  aplicarLED(0);

  // Pantalla OLED (si no responde, el teclado sigue funcionando igual)
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);
  oledOk = display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR);
  if (DEBUG_SERIAL && !oledOk) Serial.println("OLED no encontrada");
  mostrarSalidas(0, 0);

  // Salida PWM (empieza en 0 V)
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
  ledcAttach(PIN_PWM, PWM_FREC, PWM_BITS);
#else
  ledcSetup(0, PWM_FREC, PWM_BITS);
  ledcAttachPin(PIN_PWM, 0);
#endif
  aplicarPWM(0);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_channel(CANAL, WIFI_SECOND_CHAN_NONE);

  if (esp_now_init() != ESP_OK) {
    if (DEBUG_SERIAL) Serial.println("ERROR ESP-NOW");
    while (true) delay(1000);
  }
  esp_now_register_recv_cb(onRecv);

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, BRIDGE_MAC, 6);
  peer.channel = CANAL;
  peer.encrypt = false;
  esp_now_add_peer(&peer);

  if (DEBUG_SERIAL) {
    Serial.print("KEYPAD listo. MAC de este modulo: ");
    Serial.println(WiFi.macAddress());
  }
  enviarEstado();
  enviarActiveTool();

  if (oledOk) {
    xTaskCreatePinnedToCore(tareaPantalla, "oled", 4096, NULL, 1, NULL, 0);
  }
}

void loop() {
  uint32_t ahora = millis();

  // Barrido del teclado con antirrebote
  if (ahora - tScan >= SCAN_MS) {
    tScan = ahora;
    uint16_t lectura = escanear();
    if (lectura != candidato) {
      candidato = lectura;
      tCandidato = ahora;                // cambio: reinicia el conteo
    } else if (candidato != estable && ahora - tCandidato >= DEBOUNCE_MS) {
      estable = candidato;               // lectura estable: se confirma
      enviarEstado();                    // aviso inmediato al puente
      if (DEBUG_SERIAL) {
        Serial.print("Teclas: 0x");
        Serial.println(estable, HEX);
      }
    }
  }

  // Encoder: se acepta el valor cuando se mantiene estable
  uint8_t lecturaEnc = leerEncoder();
  if (lecturaEnc != encCandidato) {
    encCandidato = lecturaEnc;
    tEnc = ahora;
  } else if (encCandidato != encValor && ahora - tEnc >= ENC_ESTABLE_MS) {
    encValor = encCandidato;
    
    
   
    
    raw2ToolNumber();

    enviarActiveTool();
    
    
    
    refrescar = true;
  }

  // Pantalla: solo si algo cambio
  // Cambio terminado: el carrusel llego a la herramienta pedida
  if (enCambio && ActiveTool == htaPedida) llegueAHta();

  if (animar == 1 && ahora - tAnim >= ANIM_MS) {
    tAnim = ahora;
    anguloEngrane = (anguloEngrane + 15) % 360;
    refrescar = true;
  }

  // Salidas recibidas de LinuxCNC -> funcion del usuario
  if (rxNuevo) {
    uint32_t a, b;
    portENTER_CRITICAL(&mux);
    a = rxA;
    b = rxB;
    rxNuevo = false;
    portEXIT_CRITICAL(&mux);
    salidasVivas = true;
    recibirSalidas(a, b);
    revisarAskedTool(b);
  } else if (SALIDAS_A_CERO_SIN_DATOS && salidasVivas &&
             ahora - tRx > TIMEOUT_SALIDAS_MS) {
    salidasVivas = false;
    enCambio = false;                    // sin enlace: cancelar el cambio
    animar = 0;
    // Aqui tambien debes detener el motor
    recibirSalidas(0, 0);                // sin datos de LinuxCNC: estado seguro
  }

  // Latido: se repite el estado para que LinuxCNC sepa que el modulo esta vivo
  // y para recuperarse de un paquete perdido
  if (ahora - tEnvio >= LATIDO_MS) {
    enviarEstado();
  }
  if (ahora - tEnvioTool >= LATIDO_MS) {
    enviarActiveTool();
  }
}

// Convierte RAW (0..255) en numero de herramienta (1..NUM_HTAS)
uint8_t Htas(uint8_t VAL) {
  if (VAL == 0) return 1;      // pon 99 si 0 debe ser error
  return (VAL - 1) * NUM_HTAS / 255 + 1;
}
