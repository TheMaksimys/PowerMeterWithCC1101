/**
 * Power Monitoring System
 * 
 * System supports individual household with Single-phase AC connection and the maximum net current consumption of 32 Apms
 * Monitors incoming and outgoing power using SDM120CT energy meter
 * Transmits data via CC1101 RF module
 * 
 * Hardware:
 * - Arduino (Uno/Nano) compatible, with new bootloader
 * - SDM120CT Modbus energy meter
 * - CC1101 RF module
 * - Status LED with indicator patterns
 * 
 * Author: Maksims Latkovskis
 * Version: 1.0
 * Date: 2026-08-24
 */

// TODO: Since OLD bootloader didn't support adequate watchdog system reset, review the softReset() once new nano V3 arrives

#include <ModbusMaster.h>
#include <SoftwareSerial.h>
#include <cc1101.h>
#include <TimerOne.h>
#include <avr/wdt.h>

#define DEBUG_MODE

#define LED_PORT PORTD
#define LED_BIT PD6

// ============================================================================
// Configuration Constants
// ============================================================================

// Pin Definitions
const uint8_t PIN_RS485_RX = 3;    // RS485 to TTL RX
const uint8_t PIN_RS485_TX = 2;    // RS485 to TTL TX
const uint8_t PIN_CC1101_CS = 10;  // CC1101 Chip Select
// LED is driven between D6 and D5.
// D5 is permanent LOW; D6 controls LED state.
const uint8_t PIN_LED_POS = 6;  // LED positive terminal
const uint8_t PIN_LED_NEG = 5;  // LED negative terminal


// Communication Parameters
const uint32_t MODBUS_BAUD_RATE = 9600;
const uint8_t MODBUS_SLAVE_ID = 1;
const uint16_t MODBUS_REGISTER_COUNT = 32;
const uint16_t MODBUS_START_REGISTER = 0x0000;

const float RF_FREQUENCY_MHZ = 433.92;
const float RF_OUTPUT_POWER_DBM = 10.0;
const float RF_DEVIATION_KHZ = 20.0;
const float RF_BANDWIDTH_KHZ = 100.0;
const uint8_t RF_MAX_PACKET_LENGTH = 32;

const uint32_t DEVICE_ID = 0xA1B2C3D4;      // Unique device identifier
const uint16_t TRANSMIT_INTERVAL_MS = 500;  // Time between transmissions

// Timer Configuration
const uint32_t TIMER_INTERVAL_US = 50000;  // 50ms = 20Hz
const uint16_t TICKS_PER_SECOND = 20;      // Based on 20Hz timer

// LED Pattern Timing (in ticks, 50ms per tick)
const uint16_t LED_PATTERN_MEDIUM_CYCLE = TICKS_PER_SECOND;  // 1s cycle
const uint16_t LED_MEDIUM_DUTY = TICKS_PER_SECOND / 2;       // 0.5s duty cycle
const uint16_t LED_FAST_CYCLE = TICKS_PER_SECOND / 10;       // 0.1s cycle
const uint16_t LED_FAST_DUTY = TICKS_PER_SECOND / 20;        // 0.05s on

// Heartbeat timing
const uint16_t HEARTBEAT_WAIT_TICKS = TICKS_PER_SECOND * 9 / 10;  // 900ms
const uint16_t HEARTBEAT_PULSE_TICKS = TICKS_PER_SECOND / 10;     // 100ms

// SOS Pattern (in ticks, 50ms per tick)
// Format: [space, dot duration, space, dot duration, space, dot, space, dash, ...]
const uint16_t SOS_PATTERN[] = { 2, 2, 2, 2, 2, 2, 2, 6, 2, 6, 2, 6, 2, 2, 2, 2, 2, 2, 20 };
const uint8_t SOS_PATTERN_LENGTH = sizeof(SOS_PATTERN) / sizeof(SOS_PATTERN[0]);

// ============================================================================
// Type Definitions
// ============================================================================

/**
 * LED blink regimes for device status indication
 */
enum class BlinkRegime : uint8_t {
  OFF,       // LED always off
  ON,        // LED always on
  MEDIUM,    // 500ms ON / 500ms OFF
  FAST,      // 50ms ON / 50ms OFF
  SOS,       // SOS pattern (error indication)
  HEARTBEAT  // Heartbeat pattern (operation without data)
};

/**
 * Device operation states
 */
enum class DeviceState : uint8_t {
  INITIALIZING,
  RUNNING,
  ERROR_MODBUS,
  ERROR_RF,
  ERROR_TX
};

/**
 * Payload structure for RF transmission
 * Packed to ensure consistent size across platforms
 */
struct __attribute__((packed)) Payload {
  uint32_t deviceId;       // Unique device identifier
  uint16_t packetCounter;  // Sequence number

  int16_t power;       // Active power (W)
  int16_t voltage;     // Voltage (V * 10)
  int16_t current;     // Current (mA)
  int8_t powerFactor;  // Power factor (% * 100)
};

// ============================================================================
// Global Variables
// ============================================================================

// Communication interfaces
SoftwareSerial rs485Serial(PIN_RS485_RX, PIN_RS485_TX);
ModbusMaster sdm120ct;
CC1101::Radio rfRadio(PIN_CC1101_CS);

// Device state
DeviceState currentDeviceState = DeviceState::INITIALIZING;
uint8_t resetCause __attribute__((section(".noinit")));
uint16_t packetCounter __attribute__((section(".noinit")));
uint16_t packetCounterMagic __attribute__((section(".noinit")));
static unsigned long lastTransmitTime = 0;
uint32_t lastSuccessfulRead = 0;
uint32_t lastSuccessfulTx = 0;
bool transmissionFlag = false;
uint8_t reconnectAttempt = 0;
constexpr uint16_t PACKET_COUNTER_MAGIC = 0xA55A;

// Payload data
Payload payload;
static const uint8_t* payloadDataPtr = (uint8_t*)&payload;

// LED control (interrupt-safe)
static volatile BlinkRegime currentBlinkRegime = BlinkRegime::ON;
static volatile bool ledState = false;
static volatile uint16_t patternStep = 0;
static volatile uint16_t patternCounter = 0;
static volatile bool heartbeatPhase = false;

// ============================================================================
// Function Prototypes
// ============================================================================

void initializeSerial();
void initializeModbus();
void deinitializeModbus();
DeviceState initializeRF();
void initializeLED();
void initializePacketCounter();
void updateLED();
void setBlinkRegime(BlinkRegime newRegime);
void resetBlinkRegime();
float registersToFloat(uint16_t highReg, uint16_t lowReg);
bool readSDM120CTData(float& voltage, float& current, float& power, float& pf);
bool transmitData();
void updatePayload(float voltage, float current, float power, float pf);
void printStatus(float voltage, float current, float power, float pf, bool txSuccess);
void handleErrors();
void readResetFlags();
void (*softReset)(void) = 0;  //reset by navigating to starting memory address

// Timer interrupt service routine
void blinkTimerISR();

// ============================================================================
// Setup
// ============================================================================

void setup() {

  readResetFlags();
  wdt_enable(WDTO_8S);  // Enable watchdog in case chip runs in the hard fault

#ifdef DEBUG_MODE
  initializeSerial();
  if (resetCause & _BV(WDRF)) {
    Serial.println(F("System restarted by watchdog"));
  }
#endif

  initializeModbus();

  DeviceState tmpState = initializeRF();

  initializePacketCounter();
  initializeLED();

  wdt_reset();

  payload.deviceId = DEVICE_ID;

  currentDeviceState = tmpState;

#ifdef DEBUG_MODE
  Serial.println(F("System ready - Power Monitor v1.0"));
#endif
}

// ============================================================================
// Main Loop
// ============================================================================

void loop() {

  // Only run if we're in a valid state
  if (currentDeviceState == DeviceState::RUNNING) {
    if (millis() - lastTransmitTime >= TRANSMIT_INTERVAL_MS) {
      lastTransmitTime = millis();

      float voltage = 0, current = 0, activePower = 0, pf = 0;

      if (readSDM120CTData(voltage, current, activePower, pf)) {
        // Successful read - update LED and payload
        setBlinkRegime(BlinkRegime::MEDIUM);
        updatePayload(voltage, current, activePower, pf);
        lastSuccessfulRead = millis();

        if (transmitData()) {
          // Successful transmission
          lastSuccessfulTx = millis();
          transmissionFlag = true;
        } else {
          // Transmission failed
          transmissionFlag = false;
          if (millis() - lastSuccessfulTx > 5000) {
            // More than 5 seconds without transmit
            currentDeviceState = DeviceState::ERROR_TX;
          } else {
            // Short-term failure - Fast blink indication
            setBlinkRegime(BlinkRegime::FAST);
          }
        }
        printStatus(voltage, current, activePower, pf, transmissionFlag);

      } else {
        // Modbus read failed
        if (millis() - lastSuccessfulRead > 5000) {
          // More than 5 seconds without data
          currentDeviceState = DeviceState::ERROR_MODBUS;
        } else {
          // Short-term failure - Fast blink indication
          setBlinkRegime(BlinkRegime::FAST);
        }
      }
    }
  } else {
    // Error state handling
    handleErrors();
  }
  wdt_reset();
}

// ============================================================================
// Hardware Initialization
// ============================================================================

void initializeSerial() {
#ifdef DEBUG_MODE
  Serial.begin(115200);
  while (!Serial && millis() < 3000) {
    // Wait for serial connection (max 3 seconds)
  }
#endif
}

void initializeModbus() {
  pinMode(PIN_RS485_RX, INPUT);
  pinMode(PIN_RS485_TX, OUTPUT);
  rs485Serial.begin(MODBUS_BAUD_RATE);

  // Flush anything left in RX buffer
  while (rs485Serial.available()) {
    rs485Serial.read();
  }
  sdm120ct.begin(MODBUS_SLAVE_ID, rs485Serial);

#ifdef DEBUG_MODE
  Serial.println(F("Modbus initialized"));
#endif
}

void deinitializeModbus() {
  rs485Serial.end();  // disable SoftwareSerial
  pinMode(PIN_RS485_RX, INPUT_PULLUP);
  pinMode(PIN_RS485_TX, INPUT_PULLUP);

#ifdef DEBUG_MODE
  Serial.println(F("Modbus deinitialized"));
#endif
}

DeviceState initializeRF() {

  uint8_t initAttemptCounter = 0;
  while (rfRadio.begin(CC1101::MOD_2FSK, RF_FREQUENCY_MHZ, RF_OUTPUT_POWER_DBM) != CC1101::STATUS_OK) {
#ifdef DEBUG_MODE
    Serial.println(F("CRITICAL: CC1101 init failed"));
#endif
    setBlinkRegime(BlinkRegime::FAST);
    if (initAttemptCounter > 19) {
      return DeviceState::ERROR_RF;
    }
    initAttemptCounter++;
    delay(100);  // Give it some time and restart
  }

  rfRadio.setFrequencyDeviation(RF_DEVIATION_KHZ);
  rfRadio.setRxBandwidth(RF_BANDWIDTH_KHZ);
  rfRadio.setOutputPower(RF_OUTPUT_POWER_DBM);
  rfRadio.setPacketLengthMode(CC1101::PKT_LEN_MODE_VARIABLE, RF_MAX_PACKET_LENGTH);
  rfRadio.setCrc(true);
  rfRadio.setWhitening(true);

#ifdef DEBUG_MODE
  Serial.println(F("RF module initialized"));
#endif

  lastSuccessfulTx = millis();
  return DeviceState::RUNNING;
}

void initializeLED() {
  pinMode(PIN_LED_POS, OUTPUT);
  pinMode(PIN_LED_NEG, OUTPUT);
  digitalWrite(PIN_LED_POS, LOW);
  digitalWrite(PIN_LED_NEG, LOW);

  // Initialize timer for LED patterns
  Timer1.initialize(TIMER_INTERVAL_US);
  Timer1.attachInterrupt(blinkTimerISR);

  setBlinkRegime(BlinkRegime::ON);
}

void initializePacketCounter()
{
    if (packetCounterMagic != PACKET_COUNTER_MAGIC) {
        packetCounter = 0;
        packetCounterMagic = PACKET_COUNTER_MAGIC;
    }
}

void readResetFlags() {
  cli();
  resetCause = MCUSR;
  MCUSR = 0;
  wdt_disable();
  sei();
  if (!(resetCause & _BV(WDRF))) {
    packetCounterMagic = 0;
  }
}

// ============================================================================
// LED Control Functions
// ============================================================================

void blinkTimerISR() {
  switch (currentBlinkRegime) {
    case BlinkRegime::OFF:
      ledState = false;
      break;

    case BlinkRegime::ON:
      ledState = true;
      break;

    case BlinkRegime::MEDIUM:
      patternCounter = (patternCounter + 1) % LED_PATTERN_MEDIUM_CYCLE;
      ledState = (patternCounter < LED_MEDIUM_DUTY);
      break;

    case BlinkRegime::FAST:
      patternCounter = (patternCounter + 1) % LED_FAST_CYCLE;
      ledState = (patternCounter < LED_FAST_DUTY);
      break;

    case BlinkRegime::SOS:
      if (patternStep < SOS_PATTERN_LENGTH) {
        if (patternCounter < SOS_PATTERN[patternStep]) {
          patternCounter++;
          // Pattern starts with OFF and alternates OFF/ON
          ledState = (patternStep % 2 == 1);
        } else {
          patternStep = (patternStep + 1) % SOS_PATTERN_LENGTH;
          patternCounter = 0;
        }
      }
      break;

    case BlinkRegime::HEARTBEAT:
      patternCounter++;

      if (!heartbeatPhase) {
        // Waiting phase
        ledState = false;
        if (patternCounter >= HEARTBEAT_WAIT_TICKS) {
          heartbeatPhase = true;
          patternCounter = 0;
        }
      } else {
        // Heartbeat phase - two quick pulses
        if (patternCounter < HEARTBEAT_PULSE_TICKS) {
          ledState = true;  // First pulse ON
        } else if (patternCounter < HEARTBEAT_PULSE_TICKS * 2) {
          ledState = false;  // First pulse OFF
        } else if (patternCounter < HEARTBEAT_PULSE_TICKS * 3) {
          ledState = true;  // Second pulse ON
        } else if (patternCounter < HEARTBEAT_PULSE_TICKS * 4) {
          ledState = false;  // Second pulse OFF
        } else {
          heartbeatPhase = false;
          patternCounter = 0;
        }
      }
      break;
  }

  // Update LED pin
  ledState ? LED_PORT |= (1 << LED_BIT) : LED_PORT &= ~(1 << LED_BIT);
}

void setBlinkRegime(BlinkRegime newRegime) {
  if (newRegime != currentBlinkRegime) {
    noInterrupts();
    currentBlinkRegime = newRegime;
    resetBlinkRegime();
    interrupts();
  }
}

void resetBlinkRegime() {
  ledState = false;
  digitalWrite(PIN_LED_POS, ledState);
  patternStep = 0;
  patternCounter = 0;
  heartbeatPhase = false;
}

// ============================================================================
// Data Acquisition Functions
// ============================================================================

bool readSDM120CTData(float& voltage, float& current, float& power, float& pf) {
  uint8_t result = sdm120ct.readInputRegisters(MODBUS_START_REGISTER, MODBUS_REGISTER_COUNT);

  if (result == sdm120ct.ku8MBSuccess) {
    voltage = registersToFloat(sdm120ct.getResponseBuffer(0),
                               sdm120ct.getResponseBuffer(1));

    current = registersToFloat(sdm120ct.getResponseBuffer(6),
                               sdm120ct.getResponseBuffer(7));

    power = registersToFloat(sdm120ct.getResponseBuffer(12),
                             sdm120ct.getResponseBuffer(13));

    pf = registersToFloat(sdm120ct.getResponseBuffer(30),
                          sdm120ct.getResponseBuffer(31));
    reconnectAttempt = 0;
    return true;
  }

#ifdef DEBUG_MODE
  Serial.print(F("Modbus error: "));
  Serial.println(result);
#endif

  return false;
}

float registersToFloat(uint16_t highReg, uint16_t lowReg) {
  union {
    uint32_t u32;
    float f;
  } converter;

  converter.u32 = ((uint32_t)highReg << 16) | lowReg;
  return converter.f;
}

void updatePayload(float voltage, float current, float power, float pf) {
  packetCounter++;
  payload.packetCounter = packetCounter;

  payload.power = (int16_t)power;
  payload.voltage = (int16_t)(voltage * 10);    // Store as V * 10
  payload.current = (int16_t)(current * 1000);  // Store as mA
  payload.powerFactor = (int8_t)(pf * 100);     // Store as % * 100
}

// ============================================================================
// RF Transmission Functions
// ============================================================================

bool transmitData() {
  CC1101::Status status = rfRadio.transmit(payloadDataPtr, sizeof(Payload));

  if (status == CC1101::STATUS_OK) {
    return true;
  }

#ifdef DEBUG_MODE
  Serial.print(F("TX error: "));
  Serial.println(status);
#endif

  return false;
}

// ============================================================================
// Status and Error Handling
// ============================================================================

void printStatus(float voltage, float current, float power, float pf, bool txSuccess) {
#ifdef DEBUG_MODE
  Serial.print(F("Packet #"));
  Serial.print(packetCounter);
  Serial.print(F(" | Power: "));
  Serial.print(power);
  Serial.print(F("W  V:"));
  Serial.print(voltage);
  Serial.print(F("  I:"));
  Serial.print(current);
  Serial.print(F("  PF:"));
  Serial.print(pf);
  Serial.print(F("  TX:"));
  Serial.println(txSuccess ? F("OK") : F("FAIL"));
#endif
}

void handleErrors() {
  switch (currentDeviceState) {
    case DeviceState::ERROR_MODBUS:
      if (reconnectAttempt >= 10) {
#ifdef DEBUG_MODE
        Serial.println(F("Reconnect attempts failed"));
        Serial.println(F("Perform system reset"));
#endif
        softReset();
        break;
      } else {
#ifdef DEBUG_MODE
        Serial.println(F("ERROR: Modbus communication failed"));
        Serial.print(F("Reconnect attempt: "));
        Serial.println(reconnectAttempt);
#endif
        reconnectAttempt++;
        delay(100);  // Make sure peripheral restart attempts are adequately time-spaced
        deinitializeModbus();
        initializeModbus();
        currentDeviceState = DeviceState::RUNNING;
        
        break;
      }
    case DeviceState::ERROR_TX:
#ifdef DEBUG_MODE
      Serial.println(F("ERROR: TX failure"));
      Serial.print(F("Performing RF module restart: "));
#endif
      currentDeviceState = initializeRF();
      break;

    case DeviceState::ERROR_RF:
#ifdef DEBUG_MODE
      Serial.println(F("ERROR: RF module failure"));
      Serial.println(F("Perform system reset"));
#endif
      softReset();
      break;

    default:
      break;
  }
}
