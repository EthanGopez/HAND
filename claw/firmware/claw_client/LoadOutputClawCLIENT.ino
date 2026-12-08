#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>
#include <SCServo.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

SMS_STS st;

#define S_RXD D0
#define S_TXD D1

const uint8_t SERVO_IDS[] = {1, 2, 3};
const int NUM_SERVOS = 3;
const uint8_t POSITION_MODE = 0;
const uint8_t WHEEL_MODE = 1;

// Tune these on the assembled claw. ReadLoad is a load estimate (0-1000),
// not a calibrated torque measurement.
const int LOAD_THRESHOLD = 420;
const int16_t CLOSE_SPEED = 900;  // Reverse sign if this opens your claw.
const uint8_t CLOSE_ACC = 40;
const unsigned long LOAD_SAMPLE_MS = 50;
const unsigned long MAX_CLOSE_MS = 50000;

struct GripPose {
  int16_t pos[NUM_SERVOS];
  uint16_t speed;
  uint8_t acc;
};

// Only poses 2 and 3 use target positions. Replace placeholders after calibration.
const GripPose POSE_2 = {{3095, 3095, 3095}, 3400, 50};
const GripPose POSE_3 = {{0, 0, 0}, 3400, 50};

bool closing = false;
bool holding = false;   // after a manual stop, pose 2 may follow unless pose 1 is active
bool loadLimitReached = false;  // after a load stop, only pose 3 may follow
bool inPose1 = false;  // from a pose 1 request until pose 3 reaches its target
unsigned long closeStartedAt = 0;
unsigned long lastLoadSampleAt = 0;

static BLEUUID serviceUUID("4fafc201-1fb5-459e-8fcc-c5c9c331914b");
static BLEUUID charUUID("beb5483e-36e1-4688-b7f5-ea07361b26a8");
// Client writes six bytes to this second characteristic: one little-endian
// uint16_t load magnitude for each servo ID 1, 2, and 3 (range 0..1000).
static BLEUUID loadCharUUID("beb5483e-36e1-4688-b7f5-ea07361b26a9");
static volatile bool doConnect = false;
static volatile bool connected = false;
static volatile bool doScan = false;
static BLEClient *client = nullptr;
static BLEAdvertisedDevice *myDevice = nullptr;
static BLERemoteCharacteristic *loadCharacteristic = nullptr;
static QueueHandle_t commandQueue = nullptr;

void sendLoadMagnitudes(const uint16_t magnitudes[NUM_SERVOS]) {
  if (!connected || loadCharacteristic == nullptr) return;
  uint8_t payload[NUM_SERVOS * 2];
  for (int i = 0; i < NUM_SERVOS; ++i) {
    payload[2 * i] = magnitudes[i] & 0xFF;
    payload[2 * i + 1] = magnitudes[i] >> 8;
  }
  // A write without response keeps the 50 ms load-sampling loop responsive.
  loadCharacteristic->writeValue(payload, sizeof(payload), false);
}

// BLE notifications may arrive on another task. Keep servo access in loop().
static void notifyCallback(BLERemoteCharacteristic *, uint8_t *data,
                           size_t length, bool) {
  for (size_t i = 0; i < length; ++i) {
    const uint8_t value = data[i];
    char command;
    if (value <= 3) command = '0' + value;  // Binary pose/stop values.
    else if (value >= '0' && value <= '3') command = value;
    else if (value == '\n' || value == '\r' || value == ' ') continue;
    else {
      Serial.printf("Ignoring BLE command %u; expected 0, 1, 2, or 3.\n", value);
      continue;
    }
    if (xQueueSend(commandQueue, &command, 0) != pdTRUE) {
      Serial.println("BLE command queue full; command dropped.");
    }
  }
}

class MyClientCallback : public BLEClientCallbacks {
  void onConnect(BLEClient *) {}
  void onDisconnect(BLEClient *) {
    connected = false;
    loadCharacteristic = nullptr;
    doScan = true;
    Serial.println("Disconnected; scanning again.");
  }
};

bool connectToServer() {
  if (myDevice == nullptr) return false;
  if (client == nullptr) {
    client = BLEDevice::createClient();
    client->setClientCallbacks(new MyClientCallback());
  }
  if (!client->connect(myDevice)) return false;
  BLERemoteService *service = client->getService(serviceUUID);
  if (!service) {
    client->disconnect();
    return false;
  }
  BLERemoteCharacteristic *characteristic = service->getCharacteristic(charUUID);
  if (!characteristic || !characteristic->canNotify()) {
    client->disconnect();
    return false;
  }
  BLERemoteCharacteristic *loads = service->getCharacteristic(loadCharUUID);
  if (!loads || !loads->canWriteNoResponse()) {
    Serial.println("Server has no writable load-feedback characteristic.");
    client->disconnect();
    return false;
  }
  loadCharacteristic = loads;
  characteristic->registerForNotify(notifyCallback);
  connected = true;
  doScan = false;
  return true;
}

class MyAdvertisedDeviceCallbacks : public BLEAdvertisedDeviceCallbacks {
  void onResult(BLEAdvertisedDevice device) {
    if (device.haveServiceUUID() && device.isAdvertisingService(serviceUUID)) {
      BLEDevice::getScan()->stop();
      delete myDevice;
      myDevice = new BLEAdvertisedDevice(device);
      doConnect = true;
      doScan = false;
    }
  }
};


bool setMode(uint8_t id, uint8_t mode) {
  if (st.readByte(id, SMS_STS_MODE) == mode) return true;
  st.unLockEprom(id);
  const bool unlocked = st.readByte(id, SMS_STS_LOCK) == 0;
  if (unlocked) st.writeByte(id, SMS_STS_MODE, mode);
  st.LockEprom(id);
  return unlocked && st.readByte(id, SMS_STS_MODE) == mode &&
         st.readByte(id, SMS_STS_LOCK) == 1;
}

void stopAndHold() {
  // Stop every motor first, before reading positions or changing modes.
  holding = true;
  for (int i = 0; i < NUM_SERVOS; ++i) {
    st.WriteSpe(SERVO_IDS[i], 0, CLOSE_ACC);
  }
  closing = false;

  for (int i = 0; i < NUM_SERVOS; ++i) {
    const uint8_t id = SERVO_IDS[i];
    const int position = st.ReadPos(id);
    if (position < 0 || position > 4095) {
      Serial.printf("Servo %u: cannot read hold position; wheel speed set to zero.\n", id);
      continue;
    }
    // Preload the current position so changing back to position mode does
    // not command a jump to an old target.
    st.writeWord(id, SMS_STS_GOAL_POSITION_L, position);
    if (!setMode(id, POSITION_MODE)) {
      Serial.printf("Servo %u: could not confirm position mode.\n", id);
      continue;
    }
    st.EnableTorque(id, 1);
  }
  
}

bool startLoadClose() {
  // Clear old speed targets before enabling continuous rotation.
  for (int i = 0; i < NUM_SERVOS; ++i) {
    const uint8_t id = SERVO_IDS[i];
    st.WriteSpe(id, 0, CLOSE_ACC);
    if (!setMode(id, WHEEL_MODE)) {
      Serial.printf("Servo %u: wheel mode failed.\n", id);
      stopAndHold();
      return false;
    }
    st.EnableTorque(id, 1);
  }
  for (int i = 0; i < NUM_SERVOS; ++i) {
    st.WriteSpe(SERVO_IDS[i], CLOSE_SPEED, CLOSE_ACC);
  }
  closeStartedAt = millis();
  lastLoadSampleAt = closeStartedAt;
  closing = true;
  Serial.println("Pose 1: closing until average load reaches threshold.");
  return true;
}

void moveToPose(const GripPose &pose) {
  if (closing) stopAndHold();
  for (int i = 0; i < NUM_SERVOS; ++i) {
    const uint8_t id = SERVO_IDS[i];
    if (!setMode(id, POSITION_MODE)) {
      Serial.printf("Servo %u: position mode failed.\n", id);
      continue;
    }
    st.EnableTorque(id, 1);

    st.WritePosEx(id, pose.pos[i], pose.speed, pose.acc);
  }
  holding = false;
}

// Blocks until every servo is within POSITION_TOLERANCE of its target in
// `pose`, or until WAIT_TIMEOUT_MS passes so a jammed claw can't freeze the code.
bool waitForPose(const GripPose &pose) {
  const int POSITION_TOLERANCE = 20;           // steps
  const unsigned long WAIT_TIMEOUT_MS = 5000;
  const unsigned long startedAt = millis();

  while (true) {
    bool allThere = true;
    for (int i = 0; i < NUM_SERVOS; ++i) {
      const int position = st.ReadPos(SERVO_IDS[i]);
      if (position < 0 || position > 4095) {
        allThere = false;  // bad read: keep waiting
        continue;
      }
      int diff = abs(position - pose.pos[i]);
      if (diff > 2048) diff = 4096 - diff;  // shortest way round: 4095 is next to 0
      if (diff > POSITION_TOLERANCE) allThere = false;
    }
    if (allThere) {
      Serial.println("Pose reached; accepting commands.");
      return true;
    }
    if (millis() - startedAt >= WAIT_TIMEOUT_MS) {
      Serial.println("Pose wait timed out; accepting commands.");
      return false;
    }
    delay(10);
  }
}

void checkClosingLoad() {
  if (!closing) return;
  const unsigned long now = millis();
  if (now - closeStartedAt >= MAX_CLOSE_MS) {
    Serial.println("Closing timeout; stopping.");
    stopAndHold();
    return;
  }
  if (now - lastLoadSampleAt < LOAD_SAMPLE_MS) return;
  lastLoadSampleAt = now;

  int totalLoad = 0;
  uint16_t magnitudes[NUM_SERVOS];
  for (int i = 0; i < NUM_SERVOS; ++i) {
    const int load = st.ReadLoad(SERVO_IDS[i]);
    if (load < -1000 || load > 1000 || load == -1) {
      Serial.printf("Servo %u: invalid load reading; stopping.\n", SERVO_IDS[i]);
      stopAndHold();
      return;
    }
    magnitudes[i] = abs(load);  // Load sign indicates direction, not force magnitude.
    totalLoad += magnitudes[i];
  }
  const int averageLoad = totalLoad / NUM_SERVOS;
  Serial.printf("Average load: %d / %d\n", averageLoad, LOAD_THRESHOLD);
  if (averageLoad >= LOAD_THRESHOLD) {
    Serial.println("Load threshold reached; stopping.");
    stopAndHold();
    loadLimitReached = true;
  }
  sendLoadMagnitudes(magnitudes);
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial1.begin(1000000, SERIAL_8N1, S_RXD, S_TXD);
  st.pSerial = &Serial1;
  commandQueue = xQueueCreate(16, sizeof(char));
  if (commandQueue == nullptr) {
    Serial.println("Cannot create BLE command queue.");
    while (true) delay(1000);
  }
  BLEDevice::init("");
  BLEScan *scan = BLEDevice::getScan();
  scan->setAdvertisedDeviceCallbacks(new MyAdvertisedDeviceCallbacks());
  scan->setInterval(1349);
  scan->setWindow(449);
  scan->setActiveScan(true);
  scan->start(5, false);
  scan->clearResults();
  if (!doConnect) doScan = true;
  Serial.println("BLE commands: 1, 2, or 3 for a pose; 0 to stop and hold.");
}

void loop() {
  char command;
  while (xQueueReceive(commandQueue, &command, 0) == pdTRUE) {
    if (loadLimitReached && command != '3') {
      Serial.println("Load limit reached: only pose 3 is allowed.");
      continue;
    }
    if (inPose1 && command == '2') {
      Serial.println("In pose 1: pose 2 is not allowed. Send 3 to open first.");
      continue;
    }
    if (holding && !inPose1 && !loadLimitReached && command != '2' && command != '0') {
      Serial.println("Holding: only pose 2 is allowed. Send 2 to release first.");
      continue;
    }

    if (command == '1') {
      Serial.println("Pose 1 requested.");
      inPose1 = true;
      holding = true;
      if (closing) stopAndHold();
      startLoadClose();
    } else if (command == '2') {
      Serial.println("Pose 2 requested.");
      moveToPose(POSE_2);
    } else if (command == '3') {
      Serial.println("Pose 3 requested.");
      moveToPose(POSE_3);
      const bool poseReached = waitForPose(POSE_3);  // blocking until open or timeout
      // Throw away commands received during the wait.
      xQueueReset(commandQueue);
      if (poseReached) {
        loadLimitReached = false;
        inPose1 = false;
      }
    } else if (command == '0') {
      Serial.println("Stop requested.");
      stopAndHold();
    } else {
      Serial.println("Enter 1, 2, 3, or 0 to stop.");
    }
  }
  checkClosingLoad();

  if (doConnect && !closing) {
    doConnect = false;
    if (connectToServer()) Serial.println("Connected; waiting for poses.");
    else {
      Serial.println("Connection failed; scanning again.");
      doScan = true;
    }
  }
  // Short scans keep load monitoring responsive if BLE disconnects.
  if (!connected && doScan && !closing && !doConnect) {
    BLEDevice::getScan()->start(1, false);
    BLEDevice::getScan()->clearResults();
  }
  delay(10);
}
