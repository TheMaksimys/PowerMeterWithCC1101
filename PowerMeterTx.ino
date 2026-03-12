/**
 * Power Monitoring System
 * 
 * Monitors incoming and outgoing power using SDM120CT energy meter
 * Transmits data via CC1101 RF module
 * 
 * Hardware:
 * - Arduino (Uno/Nano) compatible
 * - SDM120CT Modbus energy meter
 * - CC1101 RF module
 * - Status LED with indicator patterns
 * 
 * Author: Maksims Latkovskis
 * Version: 1.4
 * Date: 2026-03-12
 */

#include <ModbusMaster.h>
#include <SoftwareSerial.h>
#include <cc1101.h>
#include <TimerOne.h>
#include <avr/wdt.h>

#define DEBUG_MODE

// ============================================================================
// Configuration Constants
// ============================================================================

// Pin Definitions
const uint8_t PIN_RS485_RX = 3;      // RS485 to TTL RX
const uint8_t PIN_RS485_TX = 2;      // RS485 to TTL TX
const uint8_t PIN_CC1101_CS = 10;    // CC1101 Chip Select
const uint8_t PIN_LED_POS = 6;       // LED positive terminal
const uint8_t PIN_LED_NEG = 5;       // LED negative terminal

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

const uint32_t DEVICE_ID = 0xA1B2C3D4;  // Unique device identifier
const uint16_t TRANSMIT_INTERVAL_MS = 500;  // Time between transmissions

// Timer Configuration
const uint32_t TIMER_INTERVAL_US = 10000;  // 10ms = 100Hz
const uint16_t TICKS_PER_SECOND = 100;     // Based on 100Hz timer

// LED Pattern Timing (in ticks, 10ms per tick)
const uint16_t LED_PATTERN_MEDIUM_CYCLE = TICKS_PER_SECOND;      // 1s cycle
const uint16_t LED_MEDIUM_DUTY = TICKS_PER_SECOND / 2;           // 0.5s cycle
const uint16_t LED_FAST_CYCLE = TICKS_PER_SECOND * 2 / 5;        // 0.4s cycle
const uint16_t LED_FAST_DUTY = TICKS_PER_SECOND / 5;             // 0.2s on

// Heartbeat timing
const uint16_t HEARTBEAT_WAIT_TICKS = TICKS_PER_SECOND * 9 / 10;  // 900ms
const uint16_t HEARTBEAT_PULSE_TICKS = TICKS_PER_SECOND / 10;     // 100ms

// SOS Pattern (in ticks, 10ms per tick)
// Format: [dot duration, space, dot duration, space, dot, space, dash, ...]
const uint16_t SOS_PATTERN[] = {20, 20, 20, 20, 20, 20, 60, 20, 20, 20, 20, 20, 60, 20, 20, 20, 20, 20, 200};
const uint8_t SOS_PATTERN_LENGTH = sizeof(SOS_PATTERN) / sizeof(SOS_PATTERN[0]);

// ============================================================================
// Type Definitions
// ============================================================================

/**
 * LED blink regimes for device status indication
 */
enum class BlinkRegime : uint8_t {
  OFF,        // LED always off
  ON,         // LED always on
  MEDIUM,     // 0.5Hz blink
  FAST,       // 2.5Hz blink
  SOS,        // SOS pattern (error indication)
  HEARTBEAT   // Heartbeat pattern (operation without data)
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
  uint32_t deviceId;      // Unique device identifier
  uint16_t packetCounter; // Sequence number
  
  int16_t power;          // Active power (W)
  int16_t voltage;       // Voltage (V * 10)
  int16_t current;       // Current (mA)
  int8_t powerFactor;    // Power factor (% * 100)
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
static unsigned long lastTransmitTime = 0;
uint16_t packetCounter = 0;
uint32_t lastSuccessfulRead = 0;
uint32_t lastSuccessfulTx = 0;
bool transmissionFlag = false;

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
void initializeRF();
void initializeLED();
void updateLED();
void setBlinkRegime(BlinkRegime newRegime);
void resetBlinkRegime();
float registersToFloat(uint16_t highReg, uint16_t lowReg);
bool readSDM120CTData(float& voltage, float& current, float& power, float& pf);
bool transmitData();
void updatePayload(float voltage, float current, float power, float pf);
void printStatus(float voltage, float current, float power, float pf, bool txSuccess);
void handleErrors();

// Timer interrupt service routine
void blinkTimerISR();

// ============================================================================
// Setup
// ============================================================================

void setup() {
  wdt_enable(WDTO_4S); // watchdog for 4 sec idles

  initializeSerial();
  initializeModbus();
  initializeRF();
  initializeLED();
  
  // Initialize payload with constant data
  payload.deviceId = DEVICE_ID;
  
  // Initial delay for hardware stabilization
  delay(1000);
  
  wdt_reset();
  currentDeviceState = DeviceState::RUNNING;
  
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
        printStatus(voltage,  current, activePower,  pf, transmissionFlag);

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
  sdm120ct.begin(MODBUS_SLAVE_ID, rs485Serial);
  
#ifdef DEBUG_MODE
  Serial.println(F("Modbus initialized"));
#endif
}

void deinitializeModbus(){
  rs485Serial.end();      // disable SoftwareSerial
  pinMode(PIN_RS485_RX, INPUT);
  pinMode(PIN_RS485_TX, INPUT);

#ifdef DEBUG_MODE
  Serial.println(F("Modbus deinitialized"));
#endif
}

void initializeRF() {

  uint8_t initAttemptCounter = 0;
  while (rfRadio.begin(CC1101::MOD_2FSK, RF_FREQUENCY_MHZ, RF_OUTPUT_POWER_DBM) != CC1101::STATUS_OK) {
#ifdef DEBUG_MODE
    Serial.println(F("CRITICAL: CC1101 init failed"));
#endif
    setBlinkRegime(BlinkRegime::SOS);
    if (initAttemptCounter > 19) {
      currentDeviceState = DeviceState::ERROR_RF;
      return;
    }
    initAttemptCounter++;
    delay(100); // Give it some time and restart
  }
  
  rfRadio.setFrequencyDeviation(RF_DEVIATION_KHZ);
  rfRadio.setRxBandwidth(RF_BANDWIDTH_KHZ);
  rfRadio.setOutputPower(RF_OUTPUT_POWER_DBM);
  rfRadio.setPacketLengthMode(CC1101::PKT_LEN_MODE_VARIABLE, RF_MAX_PACKET_LENGTH);
  rfRadio.setCrc(true);
  rfRadio.setWhitening(true);

  currentDeviceState = DeviceState::RUNNING;
  
#ifdef DEBUG_MODE
  Serial.println(F("RF module initialized"));
#endif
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
          // LED is ON for odd steps (1,3,5...), OFF for even steps (0,2,4...)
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
          ledState = true;   // First pulse ON
        } else if (patternCounter < HEARTBEAT_PULSE_TICKS * 2) {
          ledState = false;  // First pulse OFF
        } else if (patternCounter < HEARTBEAT_PULSE_TICKS * 3) {
          ledState = true;   // Second pulse ON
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
  ledState ?  PORTD |= (1 << PIN_LED_POS) : PORTD &= ~(1 << PIN_LED_POS);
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
    wdt_reset();
    return true;
  }
  
#ifdef DEBUG_MODE
  Serial.print(F("Modbus error: "));
  Serial.println(result);
#endif
  
  wdt_reset();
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
  payload.voltage = (int16_t)(voltage * 10);      // Store as V * 10
  payload.current = (int16_t)(current * 1000);    // Store as mA
  payload.powerFactor = (int8_t)(pf * 100);       // Store as % * 100
}

// ============================================================================
// RF Transmission Functions
// ============================================================================

bool transmitData() {
  CC1101::Status status = rfRadio.transmit(payloadDataPtr, sizeof(Payload));
  wdt_reset();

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
#ifdef DEBUG_MODE
      Serial.println(F("ERROR: Modbus communication failed"));
#endif
      deinitializeModbus();
      initializeModbus();
      currentDeviceState = DeviceState::RUNNING;
      break;
      
    case DeviceState::ERROR_TX:
#ifdef DEBUG_MODE
      Serial.println(F("ERROR: TX failure"));
#endif
      initializeRF();
      currentDeviceState = DeviceState::RUNNING;
      break;

    case DeviceState::ERROR_RF:
#ifdef DEBUG_MODE
      Serial.println(F("ERROR: RF module failure"));
#endif
      while(1) {} // this one triggers watchdog reset  
      break;
 
    default:
      break;
  }
}
