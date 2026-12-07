// 250 Hz, 12-bit ADC streaming to the companion Bluefy page.
// XIAO MG24 (BLE Arduino or BLE Silabs), Seeed nRF52 non-mbed or ESP32.
#include <Arduino.h>
#if defined(ARDUINO_BOARD_XIAO_MG24) || defined(ARDUINO_XIAO_MG24)
#define EOG_MG24 1
#if defined(ARDUINO_SILABS_STACK_BLE_ARDUINO) || defined(BLE_STACK_ARDUINO)
#include <ArduinoBLE.h>
#define EOG_MG24_ARDUINO 1
#elif defined(ARDUINO_SILABS_STACK_BLE_SILABS) || defined(BLE_STACK_SILABS)
#include <atomic>
#include <cstring>
#include <sl_bt_api.h>
#define EOG_MG24_SILABS 1
#else
#error XIAO MG24: Select Tools > Protocol stack > BLE (Arduino) or BLE (Silabs).
#endif
#elif defined(ARDUINO_ARCH_NRF52) && !defined(ARDUINO_ARCH_MBED)
#include <bluefruit.h>
#define EOG_NRF52 1
#elif defined(ARDUINO_ARCH_ESP32)
#include <BLEDevice.h>
#include <BLE2902.h>
#else
#error Select a supported XIAO MG24, nRF52840 or ESP32 board.
#endif

namespace {
#if defined(EOG_MG24_ARDUINO)
// The original CSV recorder accepts this service and 5 ADC samples per packet.
constexpr char DEVICE_NAME[] = "XIAO_EOG";
constexpr char SERVICE_UUID[] = "19b10000-e8f2-537e-4f6c-d104768a1214";
constexpr char NOTIFY_UUID[] = "19b10001-e8f2-537e-4f6c-d104768a1214";
#else
constexpr char DEVICE_NAME[] = "XIAO-EOG";
#if !defined(EOG_MG24_SILABS)
constexpr char SERVICE_UUID[] = "6b6f1000-92b2-4732-9baa-5d568a260e0f";
constexpr char NOTIFY_UUID[] = "6b6f1001-92b2-4732-9baa-5d568a260e0f";
#endif
#endif
#if defined(EOG_MG24)
constexpr PinName ADC_PIN = PC0;  // MG24 D0/A0.
#else
constexpr int ADC_PIN = A0;
#endif
constexpr uint32_t SAMPLE_US = 4000;
#if defined(EOG_MG24_ARDUINO)
constexpr uint8_t BATCH_SIZE = 5;
uint32_t sequence = 0;
#else
constexpr uint16_t MAGIC = 0xe001;
constexpr uint8_t BATCH_SIZE = 8;
uint16_t sequence = 0;
#endif
constexpr uint8_t PACKET_SIZE = 4 + BATCH_SIZE * 2;

uint8_t packet[PACKET_SIZE];
uint8_t filled = 0;
uint32_t nextSampleUs = 0;

#if defined(EOG_MG24_ARDUINO)
BLEService eogService(SERVICE_UUID);
BLECharacteristic adcNotify(NOTIFY_UUID, BLENotify, PACKET_SIZE, true);
bool advertisingReady = false;
#elif defined(EOG_MG24_SILABS)
// The Silicon Labs API expects UUIDs in little-endian byte order.
constexpr uint8_t SERVICE_UUID[] = {
    0x0f, 0x0e, 0x26, 0x8a, 0x56, 0x5d, 0xaa, 0x9b,
    0x32, 0x47, 0xb2, 0x92, 0x00, 0x10, 0x6f, 0x6b};
constexpr uuid_128 NOTIFY_UUID = {{
    0x0f, 0x0e, 0x26, 0x8a, 0x56, 0x5d, 0xaa, 0x9b,
    0x32, 0x47, 0xb2, 0x92, 0x01, 0x10, 0x6f, 0x6b}};
constexpr uint8_t NO_SUBSCRIBER = 0xff;
std::atomic<uint8_t> subscribedConnection{NO_SUBSCRIBER};
uint8_t advertisingSet = 0xff;
uint16_t notifyHandle = 0;

void startMg24Advertising() {
  app_assert_status(sl_bt_legacy_advertiser_start(
      advertisingSet, sl_bt_advertiser_connectable_scannable));
}

void initializeMg24Gatt() {
  uint16_t session;
  uint16_t gapService;
  uint16_t nameHandle;
  uint16_t eogService;
  const uint8_t gapUuid[] = {0x00, 0x18};
  const sl_bt_uuid_16_t nameUuid = {{0x00, 0x2a}};
  const uint8_t initialPacket[PACKET_SIZE] = {};
  constexpr size_t nameLength = sizeof(DEVICE_NAME) - 1;

  app_assert_status(sl_bt_gattdb_new_session(&session));
  app_assert_status(sl_bt_gattdb_add_service(
      session, sl_bt_gattdb_primary_service, 0, sizeof(gapUuid), gapUuid, &gapService));
  app_assert_status(sl_bt_gattdb_add_uuid16_characteristic(
      session, gapService, SL_BT_GATTDB_CHARACTERISTIC_READ, 0, 0, nameUuid,
      sl_bt_gattdb_fixed_length_value, nameLength, nameLength,
      reinterpret_cast<const uint8_t*>(DEVICE_NAME), &nameHandle));
  app_assert_status(sl_bt_gattdb_start_service(session, gapService));
  app_assert_status(sl_bt_gattdb_add_service(
      session, sl_bt_gattdb_primary_service, SL_BT_GATTDB_ADVERTISED_SERVICE,
      sizeof(SERVICE_UUID), SERVICE_UUID, &eogService));
  app_assert_status(sl_bt_gattdb_add_uuid128_characteristic(
      session, eogService, SL_BT_GATTDB_CHARACTERISTIC_NOTIFY, 0, 0, NOTIFY_UUID,
      sl_bt_gattdb_fixed_length_value, PACKET_SIZE, PACKET_SIZE, initialPacket, &notifyHandle));
  app_assert_status(sl_bt_gattdb_start_service(session, eogService));
  app_assert_status(sl_bt_gattdb_commit(session));

  // Put the service UUID in the primary advertisement for Bluefy's BLE filter.
  constexpr size_t nameOffset = 5 + sizeof(SERVICE_UUID);
  uint8_t advertisement[nameOffset + 2 + nameLength] = {
      2, 0x01, 0x06, 1 + sizeof(SERVICE_UUID), 0x07};
  static_assert(sizeof(advertisement) <= 31, "Legacy BLE advertisement is too long");
  std::memcpy(advertisement + 5, SERVICE_UUID, sizeof(SERVICE_UUID));
  advertisement[nameOffset] = 1 + nameLength;
  advertisement[nameOffset + 1] = 0x09;
  std::memcpy(advertisement + nameOffset + 2, DEVICE_NAME, nameLength);
  app_assert_status(sl_bt_advertiser_create_set(&advertisingSet));
  app_assert_status(sl_bt_advertiser_set_timing(advertisingSet, 32, 160, 0, 0));
  app_assert_status(sl_bt_legacy_advertiser_set_data(
      advertisingSet, sl_bt_advertiser_advertising_data_packet,
      sizeof(advertisement), advertisement));
  startMg24Advertising();
}
#elif defined(EOG_NRF52)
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

void writePacketStart() {
#if defined(EOG_MG24_ARDUINO)
  put16(0, static_cast<uint16_t>(sequence));
  put16(2, static_cast<uint16_t>(sequence >> 16));
#else
  put16(2, sequence);
#endif
}

void startBluetooth() {
#if defined(EOG_MG24)
  // Enable the board's RF switch and select its built-in antenna.
  pinMode(PB4, OUTPUT);
  digitalWrite(PB4, LOW);
  pinMode(PB5, OUTPUT);
  digitalWrite(PB5, HIGH);
#endif
#if defined(EOG_MG24_ARDUINO)
  Serial.begin(115200);
  if (!BLE.begin()) {
    Serial.println("MG24 EOG: ArduinoBLE initialization failed");
    return;
  }
  BLE.setLocalName(DEVICE_NAME);
  BLE.setDeviceName(DEVICE_NAME);
  BLE.setAdvertisedService(eogService);
  eogService.addCharacteristic(adcNotify);
  BLE.addService(eogService);
  adcNotify.writeValue(packet, PACKET_SIZE);
  advertisingReady = BLE.advertise();
  if (advertisingReady) {
    Serial.println("MG24 EOG: XIAO_EOG advertising, 250 Hz stream");
  } else {
    Serial.println("MG24 EOG: BLE advertising failed");
  }
#elif defined(EOG_NRF52)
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
#elif !defined(EOG_MG24_SILABS)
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
#if defined(EOG_MG24_ARDUINO)
  if (!advertisingReady) return false;
  BLE.poll();
  return BLE.connected() && adcNotify.subscribed();
#elif defined(EOG_MG24_SILABS)
  return subscribedConnection.load() != NO_SUBSCRIBER;
#elif defined(EOG_NRF52)
  return Bluefruit.connected();
#else
  const bool active = server->getConnectedCount() > 0;
  if (wasConnected && !active) BLEDevice::startAdvertising();
  wasConnected = active;
  return active;
#endif
}

void sendPacket() {
#if defined(EOG_MG24_ARDUINO)
  adcNotify.writeValue(packet, PACKET_SIZE);
#elif defined(EOG_MG24_SILABS)
  const uint8_t connection = subscribedConnection.load();
  if (connection != NO_SUBSCRIBER) {
    // A busy stack can drop a packet. The sample counter lets Bluefy detect it.
    sl_bt_gatt_server_send_notification(connection, notifyHandle, PACKET_SIZE, packet);
  }
#elif defined(EOG_NRF52)
  if (adcNotify.notifyEnabled()) adcNotify.notify(packet, PACKET_SIZE);
#else
  adcNotify->setValue(packet, PACKET_SIZE);
  adcNotify->notify();
#endif
}
}

#if defined(EOG_MG24_SILABS)
void sl_bt_on_event(sl_bt_msg_t* event) {
  switch (SL_BT_MSG_ID(event->header)) {
    case sl_bt_evt_system_boot_id:
      initializeMg24Gatt();
      break;
    case sl_bt_evt_connection_closed_id:
      subscribedConnection.store(NO_SUBSCRIBER);
      startMg24Advertising();
      break;
    case sl_bt_evt_gatt_server_characteristic_status_id: {
      const auto& status = event->data.evt_gatt_server_characteristic_status;
      if (status.characteristic == notifyHandle &&
          status.status_flags == sl_bt_gatt_server_client_config) {
        const bool enabled = status.client_config_flags & sl_bt_gatt_notification;
        subscribedConnection.store(enabled ? status.connection : NO_SUBSCRIBER);
      }
      break;
    }
    default:
      break;
  }
}
#endif

void setup() {
  pinMode(ADC_PIN, INPUT);
  analogReadResolution(12);
#if !defined(EOG_MG24_ARDUINO)
  put16(0, MAGIC);
#endif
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
  if (filled == 0) writePacketStart();
  put16(4 + filled * 2, static_cast<uint16_t>(analogRead(ADC_PIN)));
  sequence++;
  filled++;
  if (filled == BATCH_SIZE) {
    sendPacket();
    filled = 0;
  }
}
