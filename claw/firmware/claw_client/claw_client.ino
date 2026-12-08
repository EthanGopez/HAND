// ---------------------------------------------------------------------------
// Claw client: BLE client + servo controller (runs on the claw's Nano ESP32)
//
// Receives a pose number (one byte, 0-4) from the glove server over BLE
// notifications and moves the three servos to that pose.
// ---------------------------------------------------------------------------
#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>
#include <SCServo.h>

// ===========================================================================
// Servo section
// ===========================================================================
SMS_STS st;

// Symbolic pin names work in either Nano ESP32 pin-numbering mode.
// D0 = GPIO44 (RX), D1 = GPIO43 (TX).
#define S_RXD D0
#define S_TXD D1

const int NUM_SERVOS = 3;

// Each servo needs a unique ID (set them one at a time beforehand).
const uint8_t SERVO_IDS[NUM_SERVOS] = {1, 2, 3};

struct GripPose {
  int16_t  pos[NUM_SERVOS];  // target position per servo (same order as SERVO_IDS)
  uint16_t speed;            // tune later
  uint8_t  acc;              // tune later
};

const GripPose POSES[] = {
  // 5 poses including rest
  //  servo1  servo2  servo3   speed  acc
  { { 4095,   4095,   4095 },  3400,  50 },  // pose 0 (placeholder, rest)
  { { 3095,   3095,   3095 },  3400,  50 },  // pose 1 (placeholder)
  { { 2095,   2095,   2095 },  3400,  50 },  // pose 2 (placeholder)
  { { 1095,      0,   4095 },  3400,  50 },  // pose 3 (placeholder)
  { {    0,      0,      0 },  3400,  50 },  // pose 4 (placeholder)
};
const int NUM_POSES = sizeof(POSES) / sizeof(POSES[0]);

// volatile: written by the BLE callback task, read by loop().
volatile int posNum = 0;
int lastSentPos = -1;

void updateGrip(int pos) {
  if (pos < 0 || pos >= NUM_POSES) {
    Serial.printf("updateGrip: pose %d out of range (0-%d)\n", pos, NUM_POSES - 1);
    return;
  }

  const GripPose &p = POSES[pos];
  for (int i = 0; i < NUM_SERVOS; i++) {
    st.WritePosEx(SERVO_IDS[i], p.pos[i], p.speed, p.acc);
  }
}

// ===========================================================================
// BLE section
// ===========================================================================
static BLEUUID serviceUUID("4fafc201-1fb5-459e-8fcc-c5c9c331914b");
static BLEUUID charUUID("beb5483e-36e1-4688-b7f5-ea07361b26a8");

static boolean doConnect = false;
static boolean connected = false;
static boolean doScan = false;
static BLERemoteCharacteristic* pRemoteCharacteristic;
static BLEAdvertisedDevice* myDevice;

// Triggered when the server notifies us of a new pose.
// This runs in the BLE task, so it only records the request;
// loop() does the actual servo commands.
static void notifyCallback(BLERemoteCharacteristic* pBLERemoteCharacteristic,
                           uint8_t* pData, size_t length, bool isNotify) {
  if (length < 1) return;

  int value = pData[0];
  if (value < 0 || value >= NUM_POSES) {
    Serial.printf("Ignoring out-of-range pose %d\n", value);
    return;
  }

  Serial.printf("Received pose %d\n", value);
  posNum = value;
}

class MyClientCallback : public BLEClientCallbacks {
  void onConnect(BLEClient* pclient) {}
  void onDisconnect(BLEClient* pclient) {
    connected = false;
    doScan = true;
    Serial.println("Disconnected from server. Scanning again...");
  }
};

bool connectToServer() {
  BLEClient* pClient = BLEDevice::createClient();
  pClient->setClientCallbacks(new MyClientCallback());
  pClient->connect(myDevice);

  BLERemoteService* pRemoteService = pClient->getService(serviceUUID);
  if (pRemoteService == nullptr) {
    pClient->disconnect();
    return false;
  }

  pRemoteCharacteristic = pRemoteService->getCharacteristic(charUUID);
  if (pRemoteCharacteristic == nullptr) {
    pClient->disconnect();
    return false;
  }

  if (pRemoteCharacteristic->canNotify()) {
    pRemoteCharacteristic->registerForNotify(notifyCallback);
  }

  connected = true;
  return true;
}

class MyAdvertisedDeviceCallbacks : public BLEAdvertisedDeviceCallbacks {
  void onResult(BLEAdvertisedDevice advertisedDevice) {
    if (advertisedDevice.haveServiceUUID() && advertisedDevice.isAdvertisingService(serviceUUID)) {
      BLEDevice::getScan()->stop();
      myDevice = new BLEAdvertisedDevice(advertisedDevice);
      doConnect = true;
      doScan = true;
    }
  }
};

// ===========================================================================
void setup() {
  Serial.begin(115200);
  delay(1500);  // give USB serial time to come up on the Nano ESP32
  Serial.println("Claw client starting...");

  // Servos first, so the claw goes to the rest pose right away.
  Serial1.begin(1000000, SERIAL_8N1, S_RXD, S_TXD);
  st.pSerial = &Serial1;
  updateGrip(posNum);       // pose 0 (rest)
  lastSentPos = posNum;

  // Then BLE.
  BLEDevice::init("");
  BLEScan* pBLEScan = BLEDevice::getScan();
  pBLEScan->setAdvertisedDeviceCallbacks(new MyAdvertisedDeviceCallbacks());
  pBLEScan->setInterval(1349);
  pBLEScan->setWindow(449);
  pBLEScan->setActiveScan(true);
  pBLEScan->start(5, false);

  // If the server wasn't found in the first 5 seconds, keep scanning.
  if (!doConnect) {
    Serial.println("Server not found yet, will keep scanning...");
    doScan = true;
  }
}

void loop() {
  // Servo update goes first, so a blocking scan below can't delay it.
  // Only sends a command when the requested pose actually changes.
  int requested = posNum;
  if (requested != lastSentPos) {
    updateGrip(requested);
    Serial.println("reading load...");
    delay(1000);
    int load1 = st.ReadLoad(1);
    Serial.print("load 1: ");
    Serial.println(load1);
    int load2 = st.ReadLoad(2);
    Serial.print("load 2: ");
    Serial.println(load2);
    int load3 = st.ReadLoad(3);
    Serial.print("load 3: ");
    Serial.println(load3);
    lastSentPos = requested;
  }

  if (doConnect) {
    if (connectToServer()) {
      Serial.println("Connected to server. Waiting for pose numbers...");
    } else {
      Serial.println("Failed to connect.");
    }
    doConnect = false;
  }

  if (!connected && doScan) {
    BLEDevice::getScan()->start(0);
  }

  delay(50);
}
