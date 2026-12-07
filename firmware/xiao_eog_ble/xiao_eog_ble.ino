// 250 Hz, 12-bit ADC streaming to the companion Bluefy page.
// Seeed nRF52 non-mbed core (Bluefruit) or Espressif Arduino 3.x core.
#include <Arduino.h>
#if defined(ARDUINO_ARCH_NRF52) && !defined(ARDUINO_ARCH_MBED)
#include <bluefruit.h>
#define EOG_NRF52 1
#elif defined(ARDUINO_ARCH_ESP32)
#include <BLEDevice.h>
#include <BLE2902.h>
#else
#error Select a BLE-capable XIAO with the Seeed nRF52 non-mbed or ESP32 Arduino core.
#endif

namespace {
constexpr char DEVICE_NAME[] = "XIAO-EOG";
constexpr char SERVICE_UUID[] = "6b6f1000-92b2-4732-9baa-5d568a260e0f";
constexpr char NOTIFY_UUID[] = "6b6f1001-92b2-4732-9baa-5d568a260e0f";
constexpr int ADC_PIN = A0;
constexpr uint32_t SAMPLE_US = 4000;
constexpr uint16_t MAGIC = 0xe001;
constexpr uint8_t BATCH_SIZE = 8;
constexpr uint8_t PACKET_SIZE = 4 + BATCH_SIZE * 2;

uint8_t packet[PACKET_SIZE];
uint8_t filled = 0;
uint16_t sequence = 0;
uint32_t nextSampleUs = 0;

#if defined(EOG_NRF52)
BLEService eogService(SERVICE_UUID);
BLECharacteristic adcNotify(NOTIFY_UUID);
#else
BLEServer* server = nullptr;
BLECharacteristic* adcNotify = nullptr;
bool wasConnected = false;
#endif

void put16(uint8_t offset, uint16_t value) {
  packet[offset] = static_cast<uint8_t>(value);
  packet[offset + 1] = static_cast<uint8_t>(value >> 8);
}

void startBluetooth() {
#if defined(EOG_NRF52)
  Bluefruit.begin(1, 0);
  Bluefruit.setName(DEVICE_NAME);
  eogService.begin();
  adcNotify.setProperties(CHR_PROPS_NOTIFY);
  adcNotify.setPermission(SECMODE_OPEN, SECMODE_NO_ACCESS);
  adcNotify.setFixedLen(PACKET_SIZE);
  adcNotify.begin();

  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addService(eogService);
  Bluefruit.ScanResponse.addName();
  Bluefruit.Advertising.restartOnDisconnect(true);
  Bluefruit.Advertising.setInterval(32, 160);
  Bluefruit.Advertising.start(0);
#else
  BLEDevice::init(DEVICE_NAME);
  server = BLEDevice::createServer();
  BLEService* service = server->createService(SERVICE_UUID);
  adcNotify = service->createCharacteristic(NOTIFY_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  adcNotify->addDescriptor(new BLE2902());
  service->start();

  BLEAdvertising* advertising = BLEDevice::getAdvertising();
  advertising->addServiceUUID(SERVICE_UUID);
  advertising->setScanResponse(true);
  advertising->start();
#endif
}

bool connected() {
#if defined(EOG_NRF52)
  return Bluefruit.connected();
#else
  const bool active = server->getConnectedCount() > 0;
  if (wasConnected && !active) BLEDevice::startAdvertising();
  wasConnected = active;
  return active;
#endif
}

void sendPacket() {
#if defined(EOG_NRF52)
  if (adcNotify.notifyEnabled()) adcNotify.notify(packet, PACKET_SIZE);
#else
  adcNotify->setValue(packet, PACKET_SIZE);
  adcNotify->notify();
#endif
}
}

void setup() {
  pinMode(ADC_PIN, INPUT);
  analogReadResolution(12);
  put16(0, MAGIC);
  startBluetooth();
  nextSampleUs = micros();
}

void loop() {
  if (!connected()) {
    filled = 0;
    sequence = 0;
    nextSampleUs = micros() + SAMPLE_US;
    delay(1);
    return;
  }
  const uint32_t now = micros();
  const int32_t late = static_cast<int32_t>(now - nextSampleUs);
  if (late < 0) {
    yield();
    return;
  }
  if (late >= static_cast<int32_t>(SAMPLE_US)) {
    const uint32_t skipped = static_cast<uint32_t>(late) / SAMPLE_US;
    sequence += skipped;
    nextSampleUs += skipped * SAMPLE_US;
    // Drop the partial packet so sample indices within each packet are contiguous.
    filled = 0;
  }
  nextSampleUs += SAMPLE_US;
  if (filled == 0) put16(2, sequence);
  put16(4 + filled * 2, static_cast<uint16_t>(analogRead(ADC_PIN)));
  sequence++;
  filled++;
  if (filled == BATCH_SIZE) {
    sendPacket();
    filled = 0;
  }
}
