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
bool     refrescar = true;
uint32_t tOled = 0;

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


void raw2ToolNumber() {

 ActiveTool = Htas_12(encValor);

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
  display.print("B = ");
  display.print((unsigned long)vistaB);
  display.setCursor(0, 32);
  display.print("RAW = ");
  display.print(encValor);
  display.setCursor(0, 48);
  display.print("Tool Nmb: ");
  display.print((unsigned long)ActiveTool);
  display.display();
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
  if (refrescar && ahora - tOled >= OLED_REFRESCO_MS) {
    tOled = ahora;
    refrescar = false;
    dibujarPantalla();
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
  } else if (SALIDAS_A_CERO_SIN_DATOS && salidasVivas &&
             ahora - tRx > TIMEOUT_SALIDAS_MS) {
    salidasVivas = false;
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


uint8_t Htas_8(uint8_t VAL) {
  return (VAL - 1) / 32 + 1;   // bloques de 32 pasos
}
/*
Herramienta	RAW	Centro aprox.
1	1 a 32	16
2	33 a 64	48
3	65 a 96	80
4	97 a 128	112
5	129 a 160	144
6	161 a 192	176
7	193 a 224	208
8	225 a 255	240
*/

uint8_t Htas_10(uint8_t VAL) {
  return (VAL - 1) * 10 / 255 + 1;   // bloques de 25 o 26 pasos
}

/*
1	1 a 26	13
2	27 a 51	39
3	52 a 77	64
4	78 a 102	90
5	103 a 128	115
6	129 a 153	141
7	154 a 179	166
8	180 a 204	192
9	205 a 230	218
10	231 a 255	243
*/


uint8_t Htas_12(uint8_t VAL) {
  return (VAL - 1) * 12 / 255 + 1;   // bloques de 21 o 22 pasos
}

/*
1	1 a 22	11
2	23 a 43	33
3	44 a 64	54
4	65 a 85	75
5	86 a 107	96
6	108 a 128	118
7	129 a 149	139
8	150 a 170	160
9	171 a 192	181
10	193 a 213	203
11	214 a 234	224
12	235 a 255	245
*/

uint8_t Htas_21(uint8_t VAL) {
  return (VAL - 1) * 21 / 255 + 1;   // bloques de 12 o 13 pasos
}
/*
Htta.	RAW	Htta.	RAW
1	1 a 13	12	135 a 146
2	14 a 25	13	147 a 158
3	26 a 37	14	159 a 170
4	38 a 49	15	171 a 183
5	50 a 61	16	184 a 195
6	62 a 73	17	196 a 207
7	74 a 85	18	208 a 219
8	86 a 98	19	220 a 231
9	99 a 110	20	232 a 243
10	111 a 122	21	244 a 255
11	123 a 134
*/












