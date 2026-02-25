#include <Arduino.h>
#include <EEPROM.h>

// =================================================
// ATtiny3226 – SORAA DALI LED-Treiber
// DALI Slave (Gear) mit vollständiger Unterstützung:
// - Dimming, Fading, Gruppen, Szenen
// - EEPROM-Speicherung aller Einstellungen
// - Serial Debug auf PB2(TX)/PB3(RX)
// =================================================


/*
Empfehlung: 10 MHz
Hardware-PWM: 10MHz/256 = 39 kHz (unhörbar!)
~50% weniger Stromverbrauch als 20MHz
Serial 115200 funktioniert noch
Genug Reserve für DALI-Timing
Für Batterie/Low-Power: 5 MHz mit 57600 Baud Serial
*/

// Clock-Konfiguration für ATtiny3226
// Default: 20MHz mit Prescaler 6 = 3.33MHz
// Wir setzen Prescaler auf 1 → 20MHz
void setup_clock_20mhz() {
  // CCP (Configuration Change Protection) freigeben
  CCP = CCP_IOREG_gc;
  // Main Clock Prescaler auf 1 (keine Teilung) = 20MHz
  CLKCTRL.MCLKCTRLB = 0;  // PEN=0 (Prescaler disabled)
  
  // Warten auf Clock-Stabilisierung
  while (CLKCTRL.MCLKSTATUS & CLKCTRL_SOSC_bm) {
    ;
  }
}

// Debug aktivieren (Serial auf PB2/PB3)
#define DEBUG_SERIAL 1

// ================== Pin Mapping ==================
#define PIN_DALI_OFF   PIN_PA3   // -> LT3517 SHDN: LOW=Shutdown, HIGH=Enable
#define PIN_DIM_PWM    PIN_PA6   // -> LT3517 PWM: Software-PWM für Dimming
#define PIN_CTRL_PWM   PIN_PA7   // -> LT3517 CTRL: Software-PWM für Strom
#define PIN_LED_RUN    PIN_PB5   // RUN LED (Lebenszeichen)

// DALI Bus Pins (Active-LOW: Idle = HIGH, Active = LOW)
#define PIN_DALI_IN    PIN_PA2   // DALI RX
#define PIN_DALI_OUT   PIN_PA1   // DALI TX

// Serial Debug (USART0 auf PB2/PB3)
// PB2 = TXD, PB3 = RXD (Default Mux)

// ================== DALI Timing Konstanten ==================
// Manchester: 1200 baud → Half-Bit = 416.67μs, Full-Bit = 833.33μs
#define DALI_HALF_BIT_US     417
#define DALI_BIT_US          833
#define DALI_MIN_HALF_BIT    250   // Minimum Half-Bit (erweiterte Toleranz)
#define DALI_MAX_HALF_BIT    600   // Maximum Half-Bit (erweitert)
#define DALI_MIN_FULL_BIT    600   // Minimum Full-Bit (angepasst)
#define DALI_MAX_FULL_BIT    1100  // Maximum Full-Bit (erweitert)
#define DALI_FRAME_TIMEOUT   3000  // Frame-Timeout in μs

// DALI Frame: 1 Start-Bit + 8 Address + 8 Command = 17 Bits Manchester = 34 Flanken max
#define DALI_FRAME_BITS      17

// ================== DALI Kommandos (IEC 62386-102) ==================
// Indirect Arc Power Commands (0x00-0x1F)
#define DALI_CMD_OFF              0x00
#define DALI_CMD_UP               0x01  // Dimmen mit Fade
#define DALI_CMD_DOWN             0x02  // Dimmen mit Fade
#define DALI_CMD_STEP_UP          0x03
#define DALI_CMD_STEP_DOWN        0x04
#define DALI_CMD_MAX              0x05
#define DALI_CMD_MIN              0x06
#define DALI_CMD_STEP_DOWN_OFF    0x07  // Bei Min ausschalten
#define DALI_CMD_ON_STEP_UP       0x08  // Einschalten und hoch
#define DALI_CMD_ENABLE_DAPC_SEQ  0x09
#define DALI_CMD_GO_TO_SCENE      0x10  // 0x10-0x1F = Szene 0-15

// Configuration Commands (0x20-0x2F)
#define DALI_CMD_RESET            0x20
#define DALI_CMD_STORE_DTR_LEVEL  0x21  // Store actual level in DTR
#define DALI_CMD_STORE_DTR_MAX    0x2A  // Store DTR as MAX level
#define DALI_CMD_STORE_DTR_MIN    0x2B  // Store DTR as MIN level
#define DALI_CMD_STORE_DTR_FAIL   0x2C  // Store DTR as system failure level
#define DALI_CMD_STORE_DTR_POWON  0x2D  // Store DTR as power on level
#define DALI_CMD_STORE_DTR_FADE   0x2E  // Store DTR as fade time
#define DALI_CMD_STORE_DTR_RATE   0x2F  // Store DTR as fade rate

// Scene/Group Commands (0x40-0x7F)
#define DALI_CMD_STORE_SCENE      0x40  // 0x40-0x4F = Store DTR as Scene 0-15
#define DALI_CMD_REMOVE_SCENE     0x50  // 0x50-0x5F = Remove from Scene 0-15
#define DALI_CMD_ADD_GROUP        0x60  // 0x60-0x6F = Add to Group 0-15
#define DALI_CMD_REMOVE_GROUP     0x70  // 0x70-0x7F = Remove from Group 0-15

// Address Commands (0x80)
#define DALI_CMD_STORE_DTR_ADDR   0x80  // Store DTR as short address
#define DALI_CMD_ENABLE_WRITE_MEM 0x81

// Query Commands (0x90-0xFF)
#define DALI_CMD_QUERY_STATUS     0x90
#define DALI_CMD_QUERY_BALLAST    0x91
#define DALI_CMD_QUERY_LAMP_FAIL  0x92
#define DALI_CMD_QUERY_LAMP_ON    0x93
#define DALI_CMD_QUERY_LIMIT_ERR  0x94
#define DALI_CMD_QUERY_RESET_ST   0x95
#define DALI_CMD_QUERY_MISS_ADDR  0x96
#define DALI_CMD_QUERY_VERSION    0x97
#define DALI_CMD_QUERY_DTR        0x98
#define DALI_CMD_QUERY_DEV_TYPE   0x99
#define DALI_CMD_QUERY_PHYS_MIN   0x9A
#define DALI_CMD_QUERY_PWR_FAIL   0x9B
#define DALI_CMD_QUERY_DTR1       0x9C
#define DALI_CMD_QUERY_DTR2       0x9D
#define DALI_CMD_QUERY_LEVEL      0xA0
#define DALI_CMD_QUERY_MAX        0xA1
#define DALI_CMD_QUERY_MIN        0xA2
#define DALI_CMD_QUERY_POWON      0xA3
#define DALI_CMD_QUERY_FAIL_LEV   0xA4
#define DALI_CMD_QUERY_FADE       0xA5
#define DALI_CMD_QUERY_SCENE      0xB0  // 0xB0-0xBF = Query Scene 0-15
#define DALI_CMD_QUERY_GROUPS_07  0xC0
#define DALI_CMD_QUERY_GROUPS_8F  0xC1
#define DALI_CMD_QUERY_RANDOM_H   0xC2
#define DALI_CMD_QUERY_RANDOM_M   0xC3
#define DALI_CMD_QUERY_RANDOM_L   0xC4

// Special Commands (Address 0xA1-0xFD ungerade)
#define DALI_SPECIAL_TERMINATE    0xA1
#define DALI_SPECIAL_DTR          0xA3  // Set DTR
#define DALI_SPECIAL_INITIALISE   0xA5
#define DALI_SPECIAL_RANDOMISE    0xA7
#define DALI_SPECIAL_COMPARE      0xA9
#define DALI_SPECIAL_WITHDRAW     0xAB
#define DALI_SPECIAL_SEARCHADDRH  0xB1
#define DALI_SPECIAL_SEARCHADDRM  0xB3
#define DALI_SPECIAL_SEARCHADDRL  0xB5
#define DALI_SPECIAL_PROG_SHORT   0xB7
#define DALI_SPECIAL_VERIFY_SHORT 0xB9
#define DALI_SPECIAL_QUERY_SHORT  0xBB
#define DALI_SPECIAL_PHYS_SEL     0xBD
#define DALI_SPECIAL_ENABLE_DT    0xC1  // Enable Device Type X
#define DALI_SPECIAL_DTR1         0xC3  // Set DTR1
#define DALI_SPECIAL_DTR2         0xC5  // Set DTR2
#define DALI_SPECIAL_WRITE_MEM    0xC7

// EEPROM Adressen
#define EEPROM_MAGIC       0x00  // Magic Byte (0xDA = DALI valid)
#define EEPROM_ADDR        0x01  // Short Address
#define EEPROM_POWON       0x02  // Power On Level
#define EEPROM_FAIL        0x03  // System Failure Level
#define EEPROM_MIN         0x04  // Min Level
#define EEPROM_MAX         0x05  // Max Level
#define EEPROM_FADE_TIME   0x06  // Fade Time
#define EEPROM_FADE_RATE   0x07  // Fade Rate
#define EEPROM_GROUPS_L    0x08  // Groups 0-7
#define EEPROM_GROUPS_H    0x09  // Groups 8-15
#define EEPROM_SCENES      0x10  // Scenes 0-15 (16 bytes)
#define EEPROM_RANDOM_H    0x20  // Random Address High
#define EEPROM_RANDOM_M    0x21  // Random Address Middle
#define EEPROM_RANDOM_L    0x22  // Random Address Low
#define EEPROM_MAGIC_VALUE 0xDA  // "DALI"

// ================== DALI State Machine ==================
enum DaliRxState {
  DALI_IDLE,          // Warten auf Start-Bit
  DALI_START_BIT,     // Start-Bit erkannt
  DALI_RECEIVING,     // Daten empfangen
  DALI_COMPLETE       // Frame komplett
};

volatile DaliRxState daliState = DALI_IDLE;
volatile uint32_t daliLastEdge = 0;
volatile uint8_t daliBitCount = 0;
volatile uint16_t daliRxData = 0;      // 16-Bit für Address + Command
volatile bool daliFrameReady = false;
volatile uint8_t daliAddress = 0;
volatile uint8_t daliCommand = 0;
volatile bool daliLastBitValue = false;  // Letzter dekodierter Bit-Wert
volatile bool daliWaitingSecondHalf = false;  // Warten auf zweite Hälfte

// ================== DALI Slave Konfiguration ==================
uint8_t myDaliAddress = 0xFF;      // Short Address (0-63), 0xFF = keine Adresse
uint8_t daliActualLevel = 0;       // Aktueller Dimm-Level (0-254)
uint8_t daliMaxLevel = 254;
uint8_t daliMinLevel = 1;
uint8_t daliPowerOnLevel = 0;      // Startet AUS
uint8_t daliFailLevel = 254;       // System Failure Level
uint8_t daliFadeTime = 0;          // Fade Time (0=instantan, 1-15)
uint8_t daliFadeRate = 7;          // Fade Rate
uint16_t daliGroups = 0;           // Gruppenzugehörigkeit (Bit 0-15)
uint8_t daliScenes[16];            // Szenen 0-15

// DTR Register
uint8_t daliDTR = 0;               // Data Transfer Register
uint8_t daliDTR1 = 0;              // Data Transfer Register 1
uint8_t daliDTR2 = 0;              // Data Transfer Register 2

// DALI Device Type
#define DALI_DEVICE_TYPE  6        // Type 6 = LED Module
#define DALI_VERSION      1        // Version 1.0

// ================== DALI Commissioning State ==================
bool daliInitialised = false;      // Im Initialisierungs-Modus?
uint32_t daliInitTimeout = 0;      // Timeout für Initialisierung (15min)
uint32_t daliRandomAddr = 0;       // 24-Bit Random Address
uint8_t daliSearchAddrH = 0;       // Search Address High
uint8_t daliSearchAddrM = 0;       // Search Address Middle
uint8_t daliSearchAddrL = 0;       // Search Address Low
bool daliWithdrawn = false;        // Aus dem Such-Prozess zurückgezogen?
bool daliCompareAnswered = false;  // Haben wir auf COMPARE mit YES geantwortet?

// Random Address aus einzigartigen Chip-Daten generieren
void dali_generate_random_addr() {
  // Nutze Chip-Signatur und micros() für Pseudo-Random
  uint32_t sig = SIGROW.SERNUM0 ^ SIGROW.SERNUM1 ^ SIGROW.SERNUM2;
  sig ^= (uint32_t)micros();
  sig ^= ((uint32_t)SIGROW.SERNUM3 << 8);
  daliRandomAddr = sig & 0xFFFFFF;  // 24-Bit
  
#if DEBUG_SERIAL
  Serial.print(F("Random Addr: 0x"));
  Serial.println(daliRandomAddr, HEX);
#endif
}

// ================== Software-PWM (~150Hz, 8-Bit) ==================
// Timer läuft bei 20MHz / 512 = 39kHz
// 8-Bit PWM (256 Stufen): 39kHz / 256 = ~152Hz
// Das ist hörbar beim Pfeifen, aber funktioniert für LED-Dimming
volatile uint8_t dimPwmValue = 0;      // DIM: 0-255
volatile uint8_t dimPwmCounter = 0;
volatile uint8_t ctrlPwmValue = 0;     // CTRL: 0-255
volatile uint8_t ctrlPwmCounter = 0;

#define CTRL_MIN_PERCENT  30
#define CTRL_MAX_PERCENT  100

// ================== Globale Variablen ==================
static uint32_t lastBlinkMs = 0;
static bool ledState = false;
static uint32_t lastDebugMs = 0;
static uint32_t loopCounter = 0;
volatile uint32_t isrCounter = 0;     // DEBUG: Zählt ISR-Aufrufe
volatile uint32_t lastIsrDuration = 0; // DEBUG: Letzte Flanken-Dauer
volatile uint8_t debugLastState = 0;   // DEBUG: Letzter State vor Wechsel
volatile bool debugGotFrame = false;   // DEBUG: Wurde ein Frame erkannt?

// DEBUG: Ringbuffer für Flanken-Timings
#define DEBUG_TIMING_SIZE 40
volatile uint16_t debugTimings[DEBUG_TIMING_SIZE];
volatile uint8_t debugTimingIdx = 0;

// ================== Funktionsprototypen ==================
void dali_process_frame();
void set_dim_level(uint8_t level);
void dali_send_backward(uint8_t data);
void eeprom_load_settings();
void eeprom_save_settings();
void eeprom_save_address();
void eeprom_factory_reset();

// ================== EEPROM Funktionen ==================
void eeprom_load_settings() {
  if (EEPROM.read(EEPROM_MAGIC) != EEPROM_MAGIC_VALUE) {
    // Erster Start - Defaults setzen
#if DEBUG_SERIAL
    Serial.println(F("EEPROM: First boot, setting defaults"));
#endif
    eeprom_factory_reset();
    return;
  }
  
  myDaliAddress = EEPROM.read(EEPROM_ADDR);
  daliPowerOnLevel = EEPROM.read(EEPROM_POWON);
  daliFailLevel = EEPROM.read(EEPROM_FAIL);
  daliMinLevel = EEPROM.read(EEPROM_MIN);
  daliMaxLevel = EEPROM.read(EEPROM_MAX);
  daliFadeTime = EEPROM.read(EEPROM_FADE_TIME);
  daliFadeRate = EEPROM.read(EEPROM_FADE_RATE);
  daliGroups = EEPROM.read(EEPROM_GROUPS_L) | (EEPROM.read(EEPROM_GROUPS_H) << 8);
  
  for (uint8_t i = 0; i < 16; i++) {
    daliScenes[i] = EEPROM.read(EEPROM_SCENES + i);
  }
  
  daliRandomAddr = ((uint32_t)EEPROM.read(EEPROM_RANDOM_H) << 16) |
                   ((uint32_t)EEPROM.read(EEPROM_RANDOM_M) << 8) |
                   EEPROM.read(EEPROM_RANDOM_L);

#if DEBUG_SERIAL
  Serial.print(F("EEPROM: Addr="));
  Serial.print(myDaliAddress);
  Serial.print(F(" Groups=0x"));
  Serial.println(daliGroups, HEX);
#endif
}

void eeprom_save_settings() {
  EEPROM.update(EEPROM_MAGIC, EEPROM_MAGIC_VALUE);
  EEPROM.update(EEPROM_ADDR, myDaliAddress);
  EEPROM.update(EEPROM_POWON, daliPowerOnLevel);
  EEPROM.update(EEPROM_FAIL, daliFailLevel);
  EEPROM.update(EEPROM_MIN, daliMinLevel);
  EEPROM.update(EEPROM_MAX, daliMaxLevel);
  EEPROM.update(EEPROM_FADE_TIME, daliFadeTime);
  EEPROM.update(EEPROM_FADE_RATE, daliFadeRate);
  EEPROM.update(EEPROM_GROUPS_L, daliGroups & 0xFF);
  EEPROM.update(EEPROM_GROUPS_H, (daliGroups >> 8) & 0xFF);
  
  for (uint8_t i = 0; i < 16; i++) {
    EEPROM.update(EEPROM_SCENES + i, daliScenes[i]);
  }
  
  EEPROM.update(EEPROM_RANDOM_H, (daliRandomAddr >> 16) & 0xFF);
  EEPROM.update(EEPROM_RANDOM_M, (daliRandomAddr >> 8) & 0xFF);
  EEPROM.update(EEPROM_RANDOM_L, daliRandomAddr & 0xFF);

#if DEBUG_SERIAL
  Serial.println(F("EEPROM: Settings saved"));
#endif
}

void eeprom_save_address() {
  EEPROM.update(EEPROM_MAGIC, EEPROM_MAGIC_VALUE);
  EEPROM.update(EEPROM_ADDR, myDaliAddress);
#if DEBUG_SERIAL
  Serial.print(F("EEPROM: Addr saved: "));
  Serial.println(myDaliAddress);
#endif
}

void eeprom_factory_reset() {
  myDaliAddress = 0xFF;
  daliPowerOnLevel = 0;
  daliFailLevel = 254;
  daliMinLevel = 1;
  daliMaxLevel = 254;
  daliFadeTime = 0;
  daliFadeRate = 7;
  daliGroups = 0;
  for (uint8_t i = 0; i < 16; i++) {
    daliScenes[i] = 0xFF;  // MASK = ungültig
  }
  daliRandomAddr = 0;
  eeprom_save_settings();
#if DEBUG_SERIAL
  Serial.println(F("EEPROM: Factory reset"));
#endif
}

// ================== RUN LED Blinker ==================
void blink_run_led(uint32_t nowMs, uint16_t periodMs = 500) {
  if (nowMs - lastBlinkMs >= periodMs) {
    lastBlinkMs = nowMs;
    ledState = !ledState;
    digitalWrite(PIN_LED_RUN, ledState);
  }
}

// ================== LT3517 Steuerung ==================
inline void driver_enable(bool on) {
  digitalWrite(PIN_DALI_OFF, on ? HIGH : LOW);
}

uint8_t calculate_ctrl_from_dim(uint8_t dimLevel) {
  if (dimLevel == 0) return 0;
  return CTRL_MIN_PERCENT + ((uint16_t)dimLevel * (CTRL_MAX_PERCENT - CTRL_MIN_PERCENT) / 254);
}

void set_dim_level(uint8_t level) {
  daliActualLevel = level;
  
  if (level == 0) {
    dimPwmValue = 0;
    ctrlPwmValue = 0;
    driver_enable(false);
#if DEBUG_SERIAL
    Serial.println(F("LED OFF"));
#endif
  } else {
    // Level 1-254 direkt auf PWM 1-255 mappen
    dimPwmValue = level;
    uint8_t ctrlPercent = calculate_ctrl_from_dim(level);
    ctrlPwmValue = (uint16_t)ctrlPercent * 255 / 100;
    driver_enable(true);
#if DEBUG_SERIAL
    Serial.print(F("LED Level: "));
    Serial.print(level);
    Serial.print(F(" CTRL%: "));
    Serial.println(ctrlPercent);
#endif
  }
}

// ================== Software-PWM Timer (TCB0) ==================
void setup_software_pwm() {
  // TCB0 für ~31kHz PWM
  TCB0.CTRLA = 0;
  TCB0.CTRLB = TCB_CNTMODE_INT_gc;
  TCB0.CCMP = 512;  // 16MHz / 512 = 31.25kHz
  TCB0.INTCTRL = TCB_CAPT_bm;
  TCB0.CTRLA = TCB_CLKSEL_DIV1_gc | TCB_ENABLE_bm;
}

ISR(TCB0_INT_vect) {
  TCB0.INTFLAGS = TCB_CAPT_bm;
  
  // DIM PWM (PA6) - 8-Bit (~150Hz)
  dimPwmCounter++;
  if (dimPwmCounter < dimPwmValue) {
    PORTA.OUTSET = PIN6_bm;
  } else {
    PORTA.OUTCLR = PIN6_bm;
  }
  
  // CTRL PWM (PA7) - 8-Bit (~150Hz)
  ctrlPwmCounter++;
  if (ctrlPwmCounter < ctrlPwmValue) {
    PORTA.OUTSET = PIN7_bm;
  } else {
    PORTA.OUTCLR = PIN7_bm;
  }
}

// ================== DALI Manchester Senden ==================
void dali_send_bit(bool bit) {
  if (bit) {
    // '1' = LOW-HIGH Übergang in der Mitte
    PORTA.OUTCLR = PIN1_bm;
    delayMicroseconds(DALI_HALF_BIT_US);
    PORTA.OUTSET = PIN1_bm;
    delayMicroseconds(DALI_HALF_BIT_US);
  } else {
    // '0' = HIGH-LOW Übergang in der Mitte
    PORTA.OUTSET = PIN1_bm;
    delayMicroseconds(DALI_HALF_BIT_US);
    PORTA.OUTCLR = PIN1_bm;
    delayMicroseconds(DALI_HALF_BIT_US);
  }
}

void dali_send_backward(uint8_t data) {
  noInterrupts();
  
  // Settling Time (7-22 Half-Bit-Times nach Forward Frame)
  delayMicroseconds(DALI_HALF_BIT_US * 7);
  
  // Start-Bit (immer '1')
  dali_send_bit(true);
  
  // 8 Datenbits (MSB first)
  for (int8_t i = 7; i >= 0; i--) {
    dali_send_bit((data >> i) & 0x01);
  }
  
  // Stop-Condition (4 Half-Bit-Times HIGH)
  PORTA.OUTSET = PIN1_bm;
  delayMicroseconds(DALI_BIT_US * 2);
  
  interrupts();
  
#if DEBUG_SERIAL
  Serial.print(F("TX: 0x"));
  Serial.println(data, HEX);
#endif
}

// ================== DALI Manchester Empfang (Polling-basiert) ==================
// Pin-Change-Interrupt für DALI RX (PA2) - nur Start-Bit Detection
ISR(PORTA_PORT_vect) {
  uint8_t flags = PORTA.INTFLAGS;
  PORTA.INTFLAGS = flags;  // Flags löschen
  
  if (!(flags & PIN2_bm)) return;  // Nicht unser Pin
  
  isrCounter++;  // DEBUG: Zähle jeden ISR-Aufruf
  
  // Wenn wir schon empfangen, ignorieren (Polling übernimmt)
  if (daliState != DALI_IDLE) return;
  
  // Auf fallende Flanke warten (Start-Bit beginnt mit LOW)
  bool busLevel = (PORTA.IN & PIN2_bm) ? true : false;
  if (busLevel) return;  // Nur bei LOW reagieren
  
  // Start-Bit erkannt! Deaktiviere weitere Interrupts
  PORTA.PIN2CTRL = 0;  // Interrupt aus
  
  // Polling-basierter Empfang (ähnlich Manchester-Library)
  uint16_t rxData = 0;
  uint8_t bitCount = 0;
  
  // Warte auf Mitte des Start-Bits (Half-Bit verzögern)
  delayMicroseconds(DALI_HALF_BIT_US / 2);
  
  // Bestätige dass wir noch auf LOW sind (Start-Bit erste Hälfte)
  if (PORTA.IN & PIN2_bm) goto exit_rx;  // Fehler: nicht mehr LOW
  
  // Warte bis zur Mitte der zweiten Hälfte des Start-Bits
  delayMicroseconds(DALI_HALF_BIT_US);
  
  // Jetzt sollte HIGH sein (Start-Bit = Manchester '1')
  if (!(PORTA.IN & PIN2_bm)) goto exit_rx;  // Fehler: nicht HIGH
  
  // Start-Bit OK! Jetzt 16 Datenbits empfangen (8 Addr + 8 Data)
  for (uint8_t i = 0; i < 16; i++) {
    // Warte ein volles Bit (zur Mitte des nächsten Bits)
    delayMicroseconds(DALI_BIT_US);
    
    // Sample den Bus-Pegel
    rxData = (rxData << 1);
    if (PORTA.IN & PIN2_bm) {
      rxData |= 1;  // HIGH = '1'
    }
    bitCount++;
  }
  
  // 16 Bits empfangen!
  daliBitCount = bitCount;
  daliRxData = rxData;
  daliAddress = (rxData >> 8) & 0xFF;
  daliCommand = rxData & 0xFF;
  daliFrameReady = true;
  daliState = DALI_COMPLETE;
  
  // DEBUG: Speichere empfangene Daten
  if (debugTimingIdx < DEBUG_TIMING_SIZE) {
    debugTimings[debugTimingIdx++] = daliAddress;
    debugTimings[debugTimingIdx++] = daliCommand;
  }
  
exit_rx:
  // Interrupt wieder aktivieren
  PORTA.PIN2CTRL = PORT_ISC_BOTHEDGES_gc;
  if (daliState != DALI_COMPLETE) {
    daliState = DALI_IDLE;
  }
}

void setup_dali_rx() {
  pinMode(PIN_DALI_IN, INPUT);
  // Interrupt auf beide Flanken
  PORTA.PIN2CTRL = PORT_ISC_BOTHEDGES_gc;
}

// ================== DALI Special Commands (Commissioning) ==================
void dali_process_special_command() {
  // Special Commands haben Addr-Byte >= 0xA1
  uint32_t searchAddr = ((uint32_t)daliSearchAddrH << 16) | 
                        ((uint32_t)daliSearchAddrM << 8) | 
                        daliSearchAddrL;

#if DEBUG_SERIAL
  Serial.print(F("Special Cmd: 0x"));
  Serial.print(daliAddress, HEX);
  Serial.print(F(" Data: 0x"));
  Serial.println(daliCommand, HEX);
#endif

  switch (daliAddress) {
    case DALI_SPECIAL_TERMINATE:
      // Ende des Commissioning
      daliInitialised = false;
      daliWithdrawn = false;
#if DEBUG_SERIAL
      Serial.println(F("TERMINATE"));
#endif
      break;
      
    case DALI_SPECIAL_INITIALISE:
      // Starte Commissioning
      // Data: 0xFF = alle, 0x00 = ohne Adresse, sonst spezifische Adresse
      if (daliCommand == 0xFF || 
          (daliCommand == 0x00 && myDaliAddress == 0xFF) ||
          (daliCommand != 0x00 && daliCommand != 0xFF && ((daliCommand >> 1) & 0x3F) == myDaliAddress)) {
        daliInitialised = true;
        daliWithdrawn = false;
        daliInitTimeout = millis() + 900000UL;  // 15 Minuten Timeout
#if DEBUG_SERIAL
        Serial.println(F("INITIALISE - active"));
#endif
      }
      break;
      
    case DALI_SPECIAL_RANDOMISE:
      if (daliInitialised && !daliWithdrawn) {
        dali_generate_random_addr();
      }
      break;
      
    case DALI_SPECIAL_COMPARE:
      if (daliInitialised && !daliWithdrawn) {
        // Antworten wenn RandomAddr <= SearchAddr
        if (daliRandomAddr <= searchAddr) {
          dali_send_backward(0xFF);  // YES
          daliCompareAnswered = true;  // Merken dass wir geantwortet haben
#if DEBUG_SERIAL
          Serial.print(F("COMPARE: YES ("));
          Serial.print(daliRandomAddr, HEX);
          Serial.print(F(" <= "));
          Serial.print(searchAddr, HEX);
          Serial.println(F(")"));
#endif
        }
      }
      break;
      
    case DALI_SPECIAL_WITHDRAW:
      if (daliInitialised && !daliWithdrawn) {
        // Ziehe mich zurück wenn meine Adresse exakt passt
        if (daliRandomAddr == searchAddr) {
          daliWithdrawn = true;
#if DEBUG_SERIAL
          Serial.println(F("WITHDRAW"));
#endif
        }
      }
      break;
      
    case DALI_SPECIAL_SEARCHADDRH:
      if (daliInitialised) {
        daliSearchAddrH = daliCommand;
      }
      break;
      
    case DALI_SPECIAL_SEARCHADDRM:
      if (daliInitialised) {
        daliSearchAddrM = daliCommand;
      }
      break;
      
    case DALI_SPECIAL_SEARCHADDRL:
      if (daliInitialised) {
        daliSearchAddrL = daliCommand;
      }
      break;
      
    case DALI_SPECIAL_PROG_SHORT:
      // PROGRAM SHORT akzeptieren wenn:
      // 1. Random-Addr exakt passt ODER
      // 2. Wir haben auf COMPARE mit YES geantwortet (für manuelle Vergabe)
      if (daliInitialised && (daliRandomAddr == searchAddr || daliCompareAnswered)) {
        uint8_t newAddr = (daliCommand >> 1) & 0x3F;
        // 0xFF im Data = Adresse löschen
        if (daliCommand == 0xFF) {
          myDaliAddress = 0xFF;  // Keine Adresse
        } else {
          myDaliAddress = newAddr;
        }
        daliCompareAnswered = false;
        eeprom_save_address();  // Im EEPROM speichern!
#if DEBUG_SERIAL
        Serial.print(F("PROGRAM SHORT: "));
        Serial.println(myDaliAddress);
#endif
      }
      break;
      
    case DALI_SPECIAL_VERIFY_SHORT:
      if (daliInitialised) {
        uint8_t checkAddr = (daliCommand >> 1) & 0x3F;
        if (checkAddr == myDaliAddress) {
          dali_send_backward(0xFF);  // YES, das bin ich
        }
      }
      break;
      
    case DALI_SPECIAL_QUERY_SHORT:
      if (daliInitialised && !daliWithdrawn) {
        if (daliRandomAddr == searchAddr) {
          dali_send_backward((myDaliAddress << 1) | 0x01);
        }
      }
      break;
      
    case DALI_SPECIAL_DTR:
      daliDTR = daliCommand;
#if DEBUG_SERIAL
      Serial.print(F("DTR = "));
      Serial.println(daliDTR);
#endif
      break;
      
    case DALI_SPECIAL_DTR1:
      daliDTR1 = daliCommand;
      break;
      
    case DALI_SPECIAL_DTR2:
      daliDTR2 = daliCommand;
      break;
      
    case DALI_SPECIAL_ENABLE_DT:
      // Enable Device Type - wir sind Type 6 (LED)
#if DEBUG_SERIAL
      Serial.print(F("ENABLE DT: "));
      Serial.println(daliCommand);
#endif
      break;
  }
}

// ================== DALI Frame Verarbeitung ==================
void dali_process_frame() {
  bool isForMe = false;
  bool isDirectLevel = false;
  
#if DEBUG_SERIAL
  Serial.print(F("RX: Addr=0x"));
  Serial.print(daliAddress, HEX);
  Serial.print(F(" Cmd=0x"));
  Serial.println(daliCommand, HEX);
#endif

  // Special Commands (Commissioning) erkennen
  // Addr-Byte >= 0xA1 und <= 0xFB sind Special Commands
  if (daliAddress >= 0xA1 && daliAddress <= 0xFB && (daliAddress & 0x01)) {
    dali_process_special_command();
    return;
  }
  
  // Address-Byte Dekodierung
  if (daliAddress & 0x80) {
    // Broadcast oder Gruppe
    if (daliAddress == 0xFF || daliAddress == 0xFE) {
      isForMe = true;  // Broadcast
      isDirectLevel = !(daliAddress & 0x01);
    } else if ((daliAddress & 0xE0) == 0x80) {
      // Gruppenadresse: 100GGGGG  (G = Gruppe 0-15)
      uint8_t group = (daliAddress >> 1) & 0x0F;
      if (daliGroups & (1 << group)) {
        isForMe = true;  // Wir sind in dieser Gruppe
        isDirectLevel = !(daliAddress & 0x01);
      }
    }
  } else {
    // Short Address
    uint8_t shortAddr = (daliAddress >> 1) & 0x3F;
    if (shortAddr == myDaliAddress) {
      isForMe = true;
      isDirectLevel = !(daliAddress & 0x01);
    }
  }
  
  if (!isForMe) {
#if DEBUG_SERIAL
    Serial.println(F("Not for me"));
#endif
    return;
  }
  
  // Direct Arc Power Level
  if (isDirectLevel) {
    set_dim_level(daliCommand);
    return;
  }
  
  // Kommando verarbeiten
  switch (daliCommand) {
    case DALI_CMD_OFF:
      set_dim_level(0);
      break;
      
    case DALI_CMD_UP:
    case DALI_CMD_STEP_UP:
      if (daliActualLevel < daliMaxLevel) {
        set_dim_level(daliActualLevel + 1);
      }
      break;
      
    case DALI_CMD_DOWN:
    case DALI_CMD_STEP_DOWN:
      if (daliActualLevel > daliMinLevel) {
        set_dim_level(daliActualLevel - 1);
      } else {
        set_dim_level(0);
      }
      break;
      
    case DALI_CMD_MAX:
      set_dim_level(daliMaxLevel);
      break;
      
    case DALI_CMD_MIN:
      set_dim_level(daliMinLevel);
      break;
      
    case DALI_CMD_RESET:
      set_dim_level(daliPowerOnLevel);
      break;
      
    // Query Kommandos
    case DALI_CMD_QUERY_STATUS:
      dali_send_backward(0x00);
      break;
      
    case DALI_CMD_QUERY_BALLAST:
      dali_send_backward(0xFF);
      break;
      
    case DALI_CMD_QUERY_LAMP_ON:
      dali_send_backward(daliActualLevel > 0 ? 0xFF : 0x00);
      break;
      
    case DALI_CMD_QUERY_LEVEL:
      dali_send_backward(daliActualLevel);
      break;
      
    case DALI_CMD_QUERY_MAX:
      dali_send_backward(daliMaxLevel);
      break;
      
    case DALI_CMD_QUERY_MIN:
      dali_send_backward(daliMinLevel);
      break;
      
    // Erweiterte Dimm-Befehle
    case DALI_CMD_STEP_DOWN_OFF:
      if (daliActualLevel > daliMinLevel) {
        set_dim_level(daliActualLevel - 1);
      } else {
        set_dim_level(0);  // Bei Min ausschalten
      }
      break;
      
    case DALI_CMD_ON_STEP_UP:
      if (daliActualLevel == 0) {
        set_dim_level(daliMinLevel);  // Einschalten
      } else if (daliActualLevel < daliMaxLevel) {
        set_dim_level(daliActualLevel + 1);
      }
      break;
      
    // Erweiterte Queries
    case DALI_CMD_QUERY_VERSION:
      dali_send_backward(DALI_VERSION);
      break;
      
    case DALI_CMD_QUERY_DTR:
      dali_send_backward(daliDTR);
      break;
      
    case DALI_CMD_QUERY_DEV_TYPE:
      dali_send_backward(DALI_DEVICE_TYPE);
      break;
      
    case DALI_CMD_QUERY_PHYS_MIN:
      dali_send_backward(1);  // Physical minimum = 1
      break;
      
    case DALI_CMD_QUERY_DTR1:
      dali_send_backward(daliDTR1);
      break;
      
    case DALI_CMD_QUERY_DTR2:
      dali_send_backward(daliDTR2);
      break;
      
    case DALI_CMD_QUERY_POWON:
      dali_send_backward(daliPowerOnLevel);
      break;
      
    case DALI_CMD_QUERY_FAIL_LEV:
      dali_send_backward(daliFailLevel);
      break;
      
    case DALI_CMD_QUERY_FADE:
      dali_send_backward((daliFadeTime << 4) | daliFadeRate);
      break;
      
    case DALI_CMD_QUERY_GROUPS_07:
      dali_send_backward(daliGroups & 0xFF);
      break;
      
    case DALI_CMD_QUERY_GROUPS_8F:
      dali_send_backward((daliGroups >> 8) & 0xFF);
      break;
      
    case DALI_CMD_QUERY_RANDOM_H:
      dali_send_backward((daliRandomAddr >> 16) & 0xFF);
      break;
      
    case DALI_CMD_QUERY_RANDOM_M:
      dali_send_backward((daliRandomAddr >> 8) & 0xFF);
      break;
      
    case DALI_CMD_QUERY_RANDOM_L:
      dali_send_backward(daliRandomAddr & 0xFF);
      break;
      
    case DALI_CMD_QUERY_MISS_ADDR:
      dali_send_backward(myDaliAddress == 0xFF ? 0xFF : 0x00);
      break;
      
    case DALI_CMD_QUERY_LAMP_FAIL:
      dali_send_backward(0x00);  // Kein Lampenfehler
      break;
      
    case DALI_CMD_QUERY_PWR_FAIL:
      dali_send_backward(0x00);  // Kein Stromausfall
      break;
      
    // Store DTR Befehle
    case DALI_CMD_STORE_DTR_LEVEL:
      daliDTR = daliActualLevel;
      break;
      
    case DALI_CMD_STORE_DTR_MAX:
      daliMaxLevel = daliDTR;
      eeprom_save_settings();
      break;
      
    case DALI_CMD_STORE_DTR_MIN:
      daliMinLevel = daliDTR;
      eeprom_save_settings();
      break;
      
    case DALI_CMD_STORE_DTR_FAIL:
      daliFailLevel = daliDTR;
      eeprom_save_settings();
      break;
      
    case DALI_CMD_STORE_DTR_POWON:
      daliPowerOnLevel = daliDTR;
      eeprom_save_settings();
      break;
      
    case DALI_CMD_STORE_DTR_FADE:
      daliFadeTime = daliDTR & 0x0F;
      eeprom_save_settings();
      break;
      
    case DALI_CMD_STORE_DTR_RATE:
      daliFadeRate = daliDTR & 0x0F;
      eeprom_save_settings();
      break;
      
    case DALI_CMD_STORE_DTR_ADDR:
      if (daliDTR == 0xFF) {
        myDaliAddress = 0xFF;  // Adresse löschen
      } else {
        myDaliAddress = (daliDTR >> 1) & 0x3F;
      }
      eeprom_save_address();
      break;
      
    default:
      // Szenen abfragen (0xB0-0xBF)
      if (daliCommand >= DALI_CMD_QUERY_SCENE && daliCommand <= (DALI_CMD_QUERY_SCENE + 15)) {
        uint8_t scene = daliCommand - DALI_CMD_QUERY_SCENE;
        dali_send_backward(daliScenes[scene]);
      }
      // Szene abrufen (0x10-0x1F)
      else if (daliCommand >= DALI_CMD_GO_TO_SCENE && daliCommand <= (DALI_CMD_GO_TO_SCENE + 15)) {
        uint8_t scene = daliCommand - DALI_CMD_GO_TO_SCENE;
        if (daliScenes[scene] != 0xFF) {  // 0xFF = MASK = ungültig
          set_dim_level(daliScenes[scene]);
        }
      }
      // Szene speichern (0x40-0x4F)
      else if (daliCommand >= DALI_CMD_STORE_SCENE && daliCommand <= (DALI_CMD_STORE_SCENE + 15)) {
        uint8_t scene = daliCommand - DALI_CMD_STORE_SCENE;
        daliScenes[scene] = daliDTR;
        eeprom_save_settings();
#if DEBUG_SERIAL
        Serial.print(F("Scene "));
        Serial.print(scene);
        Serial.print(F(" = "));
        Serial.println(daliDTR);
#endif
      }
      // Szene entfernen (0x50-0x5F)
      else if (daliCommand >= DALI_CMD_REMOVE_SCENE && daliCommand <= (DALI_CMD_REMOVE_SCENE + 15)) {
        uint8_t scene = daliCommand - DALI_CMD_REMOVE_SCENE;
        daliScenes[scene] = 0xFF;  // MASK = ungültig
        eeprom_save_settings();
      }
      // Zur Gruppe hinzufügen (0x60-0x6F)
      else if (daliCommand >= DALI_CMD_ADD_GROUP && daliCommand <= (DALI_CMD_ADD_GROUP + 15)) {
        uint8_t group = daliCommand - DALI_CMD_ADD_GROUP;
        daliGroups |= (1 << group);
        eeprom_save_settings();
#if DEBUG_SERIAL
        Serial.print(F("Added to Group "));
        Serial.println(group);
#endif
      }
      // Aus Gruppe entfernen (0x70-0x7F)
      else if (daliCommand >= DALI_CMD_REMOVE_GROUP && daliCommand <= (DALI_CMD_REMOVE_GROUP + 15)) {
        uint8_t group = daliCommand - DALI_CMD_REMOVE_GROUP;
        daliGroups &= ~(1 << group);
        eeprom_save_settings();
#if DEBUG_SERIAL
        Serial.print(F("Removed from Group "));
        Serial.println(group);
#endif
      }
      break;
  }
}

// ================== Setup ==================
void setup() {
  // WICHTIG: Zuerst Clock auf 20MHz setzen!
  setup_clock_20mhz();
  
#if DEBUG_SERIAL
  // Serial auf PB2 (TX) / PB3 (RX) - USART0 Default
  // Baudrate basiert auf 20MHz Clock!
  Serial.begin(115200);
  Serial.println(F("\n=== SORAA DALI Slave ==="));
#endif

  // DALI-Einstellungen aus EEPROM laden
  eeprom_load_settings();
  
#if DEBUG_SERIAL
  Serial.print(F("Address: "));
  Serial.println(myDaliAddress);
  Serial.println(F("Clock: 20MHz"));
#endif
  
  // RUN-LED
  pinMode(PIN_LED_RUN, OUTPUT);
  digitalWrite(PIN_LED_RUN, LOW);
  
  // DALI_OFF (SHDN) - Start im Shutdown!
  pinMode(PIN_DALI_OFF, OUTPUT);
  digitalWrite(PIN_DALI_OFF, LOW);
  
  // PWM Pins
  pinMode(PIN_DIM_PWM, OUTPUT);
  digitalWrite(PIN_DIM_PWM, LOW);
  pinMode(PIN_CTRL_PWM, OUTPUT);
  digitalWrite(PIN_CTRL_PWM, LOW);
  
  // DALI TX (Idle = HIGH)
  pinMode(PIN_DALI_OUT, OUTPUT);
  digitalWrite(PIN_DALI_OUT, HIGH);
  
  // Software-PWM Timer
  setup_software_pwm();
  
  // DALI RX Interrupt
  setup_dali_rx();
  
  sei();
  
  // Start im AUS-Zustand
  set_dim_level(0);
  
#if DEBUG_SERIAL
  Serial.println(F("Ready - waiting for DALI commands"));
#endif

// Nach "Ready - waiting for DALI commands"
//delay(2000);
//Serial.println(F("TEST: Sending backward frame..."));
//dali_send_backward(0xAA);  // Test-Muster (10101010)
}

// ================== Main Loop ==================
void loop() {
  uint32_t nowMs = millis();
  loopCounter++;
  
  // LED blinkt als Lebenszeichen
  blink_run_led(nowMs, 500);
  
  // DALI Frame verarbeiten
  if (daliFrameReady) {
    daliFrameReady = false;
    dali_process_frame();
    daliState = DALI_IDLE;  // Bereit für nächsten Frame
  }
  
  // Timeout-Check (falls im RECEIVING-State hängen geblieben)
  if (daliState == DALI_RECEIVING && (micros() - daliLastEdge) > DALI_FRAME_TIMEOUT * 2) {
    daliState = DALI_IDLE;
  }
  
#if DEBUG_SERIAL
  // Status alle 2 Sekunden ausgeben
  if (nowMs - lastDebugMs >= 2000) {
    lastDebugMs = nowMs;
    Serial.print(F("["));
    Serial.print(nowMs / 1000);
    Serial.print(F("s] ISR="));
    Serial.print(isrCounter);
    Serial.print(F(" Bits="));
    Serial.print(daliBitCount);
    Serial.print(F(" State="));
    Serial.println(daliState);
    
    // DEBUG: Wenn Timings aufgezeichnet wurden, ausgeben
    if (debugTimingIdx > 0) {
      Serial.print(F("Timings["));
      Serial.print(debugTimingIdx);
      Serial.print(F("]: "));
      for (uint8_t i = 0; i < debugTimingIdx && i < 20; i++) {
        Serial.print(debugTimings[i]);
        Serial.print(F(" "));
      }
      Serial.println();
      debugTimingIdx = 0;  // Buffer zurücksetzen
    }
  }
#endif
}
