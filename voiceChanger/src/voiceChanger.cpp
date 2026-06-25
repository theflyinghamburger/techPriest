#include <Arduino.h>
#include <driver/i2s.h>
#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEServer.h>
#include <BLESecurity.h>
#include <BLE2902.h>

// BLE UUIDs (shared across all Tech Priest props)
#define SERVICE_UUID "09d2abe8-30ec-4519-86ff-ba0cbaf79160"
#define CHARACTERISTIC_UUID "102d8bfe-dc7b-44d2-8cfe-0e09f2ee6107"

// BLE pairing
#define PASSKEY 123456

// I2S pins (ESP32-C3 GPIO)
#define I2S_MIC_SD_PIN   3  // INMP441 SD → I2S RX
#define I2S_WS_PIN       4  // shared LRCLK
#define I2S_SCK_PIN      5  // shared BCLK
#define I2S_AMP_DIN_PIN  2  // I2S TX → MAX98357A DIN

// I2S config
#define I2S_NUM I2S_NUM_0
#define I2S_SAMPLE_RATE 16000
#define I2S_BYTES_PER_SAMPLE 2  // 16-bit
#define I2S_BUFFER_SIZE 256     // 128 samples × 2 bytes

// BLE control byte: (preset << 4) | (gain & 0x0F)
#define PRESET_BYPASS     0
#define PRESET_SERVO      1
#define PRESET_TECHPRIEST 2
#define PRESET_OMNISSE    3

// Status LED (ESP32-C3 SuperMini onboard LED, active-low)
#define LED_PIN 8
#define LED_BLINK_MS 500

// BLE server handles
BLEServer *pServer = nullptr;
BLECharacteristic *pCharacteristic = nullptr;
bool deviceConnected = false;
bool oldDeviceConnected = false;

// Current settings (BLE-controlled)
volatile uint8_t gControlByte = 0x00; // preset 0 (bypass), gain 0 (mute)

// Ring modulator phase accumulator (single, duplicated to both channels)
static float ringPhase = 0.0f;

// Comb filter reverb: circular delay line
// 100ms delay at 16kHz = 1600 samples
#define REVERB_DELAY_SAMPLES 1600
static float reverbBuffer[REVERB_DELAY_SAMPLES] = {0};
static size_t reverbWritePos = 0;

// ponytail: single comb filter reverb. Multiple parallel combs + all-pass would sound better but cost RAM/CPU.
// 100ms delay = cathedral-like decay. Feedback 0.3-0.7 controls tail length.

// Biquad bandpass: 100Hz–2600Hz, f0=510Hz, Q=0.204, sr=16kHz
// Direct form II transposed
static const float bp_b0 = 0.32778f;
static const float bp_b1 = 0.0f;
static const float bp_b2 = -0.32778f;
static const float bp_a1 = -1.31758f;
static const float bp_a2 = 0.34445f;
static float bp_x1 = 0.0f, bp_x2 = 0.0f;
static float bp_y1 = 0.0f, bp_y2 = 0.0f;

// ponytail: single bandpass biquad, f0=sqrt(100*2600)=510Hz, Q=f0/BW=0.204

// Bandpass filter (single channel state, duplicated to L/R)
static inline float bandpass(float x0) {
    float y = bp_b0 * x0 + bp_x1 - bp_a1 * bp_y1 - bp_a2 * bp_y2;
    bp_x2 = bp_x1;
    bp_x1 = bp_b1 * x0 + bp_b2 * bp_x2;
    bp_y2 = bp_y1;
    bp_y1 = y;
    return y;
}

// Bit crush: truncate LSBs for digital/robotic quality
static inline int16_t bitCrush(int16_t sample, uint8_t bits) {
    if (bits == 0) return sample;
    return (sample >> bits) << bits;
}

// Ring modulator: multiply sample by phase-accumulated sine carrier
static inline float ringModulate(float sample, float carrierFreq) {
    float increment = 2.0f * 3.14159265f * carrierFreq / (float)I2S_SAMPLE_RATE;
    ringPhase += increment;
    if (ringPhase >= 2.0f * 3.14159265f) {
        ringPhase -= 2.0f * 3.14159265f;
    }
    return sample * sinf(ringPhase);
}

// Comb filter reverb: single delay line with feedback
// feedback: 0.0-0.9 (higher = longer tail)
// wetMix: 0.0-1.0 (higher = more reverb)
static inline float combReverb(float sample, float feedback, float wetMix) {
    size_t readPos = (reverbWritePos - 1 + REVERB_DELAY_SAMPLES) % REVERB_DELAY_SAMPLES;
    float delayed = reverbBuffer[readPos];

    // Feed input into delay line + feedback from tail
    float output = sample + delayed * feedback;
    reverbBuffer[reverbWritePos] = output;
    reverbWritePos = (reverbWritePos + 1) % REVERB_DELAY_SAMPLES;

    // Dry/wet mix
    return sample * (1.0f - wetMix) + delayed * wetMix;
}

// Apply voice effects pipeline to a single sample
static inline int16_t applyEffects(int16_t sample, uint8_t preset, uint8_t gain) {
    if (gain == 0) return 0; // mute

    float f = (float)sample;

    switch (preset) {
        case PRESET_BYPASS:
            // passthrough, no effects
            break;

        case PRESET_SERVO:
            // bit crush 2 bits, ring mod 80Hz carrier, 80% wet, light reverb
            f = (float)bitCrush((int16_t)f, 2);
            f = ringModulate(f, 80.0f) * 0.8f + f * 0.2f;
            f = combReverb(f, 0.3f, 0.3f);
            break;

        case PRESET_TECHPRIEST:
            // bit crush 3 bits, ring mod 150Hz carrier, 80% wet, medium reverb
            f = (float)bitCrush((int16_t)f, 3);
            f = ringModulate(f, 150.0f) * 0.8f + f * 0.2f;
            f = combReverb(f, 0.5f, 0.5f);
            break;

        case PRESET_OMNISSE:
            // bit crush 4 bits, ring mod 250Hz carrier, 80% wet, heavy reverb
            f = (float)bitCrush((int16_t)f, 4);
            f = ringModulate(f, 250.0f) * 0.8f + f * 0.2f;
            f = combReverb(f, 0.7f, 0.7f);
            break;

        default:
            // reserved presets → bypass
            break;
    }

    // Apply gain: 1-15 linear scale (1/16 to 15/16 of full range)
    f *= (float)gain / 15.0f;

    // Clamp to int16_t range
    if (f > 32767.0f) f = 32767.0f;
    if (f < -32768.0f) f = -32768.0f;

    return (int16_t)f;
}

// BLE callback: handle write from armDisplay or nRF Connect
class VoiceWriteHandler : public BLECharacteristicCallbacks {
    void onWrite(BLECharacteristic *pCharacteristic) {
        std::string data = pCharacteristic->getValue();
        if (data.length() >= 1) {
            gControlByte = (uint8_t)data[0];
            uint8_t preset = (gControlByte >> 4) & 0x0F;
            uint8_t gain = gControlByte & 0x0F;

            Serial.print("BLE: preset=");
            Serial.print(preset);
            Serial.print(", gain=");
            Serial.println(gain);

            // Echo back current control byte
            uint8_t echo = gControlByte;
            pCharacteristic->setValue(&echo, 1);
            pCharacteristic->notify();
        }
    }
};

class SecurityCallback : public BLESecurityCallbacks {
    uint32_t onPassKeyRequest() {
        return PASSKEY;
    }
    void onPassKeyNotify(uint32_t pass_key) {}
    bool onConfirmPIN(uint32_t pass_key) { return true; }
    bool onSecurityRequest() { return true; }
    void onAuthenticationComplete(esp_ble_auth_cmpl_t cmpl) {
        if (cmpl.success) {
            Serial.println("BLE: Auth success");
            deviceConnected = true;
            BLEDevice::startAdvertising();
        } else {
            Serial.println("BLE: Auth failure");
            if (pServer) {
                pServer->removePeerDevice(pServer->getConnId(), true);
            }
        }
    }
};

class MyServerCallbacks : public BLEServerCallbacks {
    void onConnect(BLEServer *pServer) {
        deviceConnected = true;
        Serial.println("BLE: Device connected");
    }
    void onDisconnect(BLEServer *pServer) {
        deviceConnected = false;
        Serial.println("BLE: Device disconnected");
    }
};

void setupBLE() {
    BLEDevice::init("TechPriest_Voice");
    BLEDevice::setEncryptionLevel(ESP_BLE_SEC_ENCRYPT);
    BLEDevice::setSecurityCallbacks(new SecurityCallback());

    pServer = BLEDevice::createServer();
    pServer->setCallbacks(new MyServerCallbacks());

    BLEService *pService = pServer->createService(SERVICE_UUID);

    pCharacteristic = pService->createCharacteristic(
        CHARACTERISTIC_UUID,
        BLECharacteristic::PROPERTY_NOTIFY | BLECharacteristic::PROPERTY_WRITE
    );
    pCharacteristic->setAccessPermissions(ESP_GATT_PERM_READ_ENCRYPTED | ESP_GATT_PERM_WRITE_ENCRYPTED);

    BLEDescriptor *pDescr = new BLEDescriptor((uint16_t)0x2901);
    pDescr->setValue("Voice_Changer_Control");
    pCharacteristic->addDescriptor(pDescr);

    BLE2902 *pBLE2902 = new BLE2902();
    pBLE2902->setNotifications(true);
    pCharacteristic->addDescriptor(pBLE2902);

    pService->start();

    BLEAdvertising *pAdvertising = pServer->getAdvertising();
    pAdvertising->addServiceUUID(SERVICE_UUID);
    BLEDevice::startAdvertising();

    // Static passkey security
    esp_ble_auth_req_t auth_req = ESP_LE_AUTH_REQ_SC_MITM_BOND;
    esp_ble_io_cap_t iocap = ESP_IO_CAP_NONE;
    uint8_t key_size = 16;
    uint8_t init_key = ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK;
    uint8_t rsp_key = ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK;
    uint32_t passkey = PASSKEY;
    uint8_t auth_option = ESP_BLE_ONLY_ACCEPT_SPECIFIED_AUTH_DISABLE;
    esp_ble_gap_set_security_param(ESP_BLE_SM_SET_STATIC_PASSKEY, &passkey, sizeof(uint32_t));
    esp_ble_gap_set_security_param(ESP_BLE_SM_AUTHEN_REQ_MODE, &auth_req, sizeof(uint8_t));
    esp_ble_gap_set_security_param(ESP_BLE_SM_IOCAP_MODE, &iocap, sizeof(uint8_t));
    esp_ble_gap_set_security_param(ESP_BLE_SM_MAX_KEY_SIZE, &key_size, sizeof(uint8_t));
    esp_ble_gap_set_security_param(ESP_BLE_SM_ONLY_ACCEPT_SPECIFIED_SEC_AUTH, &auth_option, sizeof(uint8_t));
    esp_ble_gap_set_security_param(ESP_BLE_SM_SET_INIT_KEY, &init_key, sizeof(uint8_t));
    esp_ble_gap_set_security_param(ESP_BLE_SM_SET_RSP_KEY, &rsp_key, sizeof(uint8_t));

    Serial.println("BLE: Advertising as TechPriest_Voice");
}

void setupI2S() {
    // I2S full-duplex config for ESP32-C3
    // RX: INMP441 mic (I2S slave mode)
    // TX: MAX98357A amp (I2S DAC)

    i2s_config_t i2s_config = {
        .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX | I2S_MODE_TX),
        .sample_rate = I2S_SAMPLE_RATE,
        .bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT,
        .channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT,
        .communication_format = (i2s_comm_format_t)(I2S_COMM_FORMAT_STAND_I2S),
        .dma_buf_count = 4,
        .dma_buf_len = I2S_BUFFER_SIZE / I2S_BYTES_PER_SAMPLE,
        .use_apll = false,
        .tx_desc_auto_clear = true,
        .fixed_mclk = 0
    };

    i2s_pin_config_t pin_config = {
        .bck_io_num = I2S_SCK_PIN,
        .ws_io_num = I2S_WS_PIN,
        .data_out_num = I2S_AMP_DIN_PIN,
        .data_in_num = I2S_MIC_SD_PIN
    };

    i2s_driver_install(I2S_NUM, &i2s_config, 0, NULL);
    i2s_set_pin(I2S_NUM, &pin_config);
    i2s_zero_dma_buffer(I2S_NUM);

    Serial.println("I2S: Full-duplex initialized (16kHz, 16-bit)");
}

void setup() {
    Serial.begin(115200);
    esp_log_level_set("*", ESP_LOG_WARN);

    Serial.println("TechPriest Voice Changer starting...");

    setupI2S();
    setupBLE();

    // Default: bypass, gain 15 (full volume)
    gControlByte = (PRESET_BYPASS << 4) | 15;
    Serial.println("Default: bypass preset, gain 15");

    // Status LED
    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, LOW);
}

void loop() {
    uint8_t buffer[I2S_BUFFER_SIZE];
    size_t bytesRead = 0;

    // Read from mic
    i2s_read(I2S_NUM, buffer, I2S_BUFFER_SIZE, &bytesRead, portMAX_DELAY);

    if (bytesRead > 0) {
        uint8_t preset = (gControlByte >> 4) & 0x0F;
        uint8_t gain = gControlByte & 0x0F;

        // Process left channel only, duplicate to right
        for (size_t i = 0; i < bytesRead; i += I2S_BYTES_PER_SAMPLE * 2) {
            int16_t sample = (int16_t)((buffer[i + 1] << 8) | buffer[i]);

            // Bandpass filter (100-2600Hz) and effects
            int16_t out = applyEffects((int16_t)bandpass((float)sample), preset, gain);

            // Duplicate to both channels
            buffer[i] = out & 0xFF;
            buffer[i + 1] = (out >> 8) & 0xFF;
            buffer[i + 2] = out & 0xFF;
            buffer[i + 3] = (out >> 8) & 0xFF;
        }

        // Write processed audio to amp
        size_t bytesWritten = 0;
        i2s_write(I2S_NUM, buffer, bytesRead, &bytesWritten, portMAX_DELAY);
    }

    // Re-advertise on disconnect
    if (!deviceConnected && oldDeviceConnected) {
        delay(500);
        pServer->startAdvertising();
        oldDeviceConnected = deviceConnected;
    }
    if (deviceConnected && !oldDeviceConnected) {
        oldDeviceConnected = deviceConnected;
    }

    // Non-blocking status LED blink
    static unsigned long lastLedToggle = 0;
    if (millis() - lastLedToggle >= LED_BLINK_MS) {
        lastLedToggle = millis();
        digitalWrite(LED_PIN, !digitalRead(LED_PIN));
    }
}
