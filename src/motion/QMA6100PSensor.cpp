#include "QMA6100PSensor.h"
#include "../modules/DetectionSensorModule.h"

#if !defined(ARCH_STM32WL) && !MESHTASTIC_EXCLUDE_I2C && defined(HAS_QMA6100P)

QMA6100PSensor::QMA6100PSensor(ScanI2C::FoundDevice foundDevice) : MotionSensor::MotionSensor(foundDevice) {}

bool QMA6100PSensor::init()
{
    // Initialise the sensor
    sensor = QMA6100PSingleton::GetInstance();
    if (!sensor->init(device))
        return false;

    // Enable simple Wake on Motion
    return sensor->setWakeOnMotion();
}

#ifdef QMA_6100P_INT_PIN

static bool QMA6100P_prev_high = true;

int32_t QMA6100PSensor::runOnce()
{
    bool pinHigh = (digitalRead(QMA_6100P_INT_PIN) == HIGH);

    static uint32_t lastStateLog = 0;
    if (millis() - lastStateLog >= 2000) {
        uint8_t st0 = 0;
        sensor->readRegisterRegion(SFE_QMA6100P_INT_ST0, &st0, 1);
        LOG_DEBUG("QMA6100P pin=%d INT_ST0=0x%02x [v13]", pinHigh ? 1 : 0, st0);
        lastStateLog = millis();
    }

    if (!pinHigh && QMA6100P_prev_high) {
        uint8_t st0 = 0;
        sensor->readRegisterRegion(SFE_QMA6100P_INT_ST0, &st0, 1); // clears latch
        LOG_DEBUG("QMA6100P motion detected INT_ST0=0x%02x [v13]", st0);
        wakeScreen();
        if (detectionSensorModule) {
            detectionSensorModule->forceDetection();
        }
    }
    QMA6100P_prev_high = pinHigh;
    return MOTION_SENSOR_CHECK_INTERVAL_MS;
}

#else

int32_t QMA6100PSensor::runOnce()
{
    // Wake on motion using polling  - this is not as efficient as using hardware interrupt pin (see above)

    uint8_t tempVal;
    if (!sensor->readRegisterRegion(SFE_QMA6100P_INT_ST0, &tempVal, 1)) {
        LOG_DEBUG("QMA6100PS isWakeOnMotion failed to read interrupts");
        return MOTION_SENSOR_CHECK_INTERVAL_MS;
    }

    if ((tempVal & 7) != 0) {
        // Wake up!
        wakeScreen();
    }
    return MOTION_SENSOR_CHECK_INTERVAL_MS;
}

#endif

// ----------------------------------------------------------------------
// QMA6100PSingleton
// ----------------------------------------------------------------------

// Get a singleton wrapper for an Sparkfun QMA_6100P_I2C
QMA6100PSingleton *QMA6100PSingleton::GetInstance()
{
    if (pinstance == nullptr) {
        pinstance = new QMA6100PSingleton();
    }
    return pinstance;
}

QMA6100PSingleton::QMA6100PSingleton() {}

QMA6100PSingleton::~QMA6100PSingleton() {}

QMA6100PSingleton *QMA6100PSingleton::pinstance{nullptr};

// Initialise the QMA6100P Sensor
bool QMA6100PSingleton::init(ScanI2C::FoundDevice device)
{

// startup
#ifdef Wire1
    bool status = begin(device.address.address, device.address.port == ScanI2C::I2CPort::WIRE1 ? &Wire1 : &Wire);
#else
    // check chip id
    bool status = begin(device.address.address, &Wire);
#endif
    if (status != true) {
        LOG_WARN("QMA6100P init begin failed");
        return false;
    }
    delay(20);
    // SW reset to make sure the device starts in a known state
    if (softwareReset() != true) {
        LOG_WARN("QMA6100P init reset failed");
        return false;
    }
    delay(20);
    // Set range
    if (!setRange(QMA_6100P_MPU_ACCEL_SCALE)) {
        LOG_WARN("QMA6100P init range failed");
        return false;
    }
    // set active mode
    if (!enableAccel()) {
        LOG_WARN("ERROR QMA6100P active mode set failed");
    }
    // set calibrateoffsets
    if (!calibrateOffsets()) {
        LOG_WARN("ERROR QMA6100P calibration failed");
    }

#ifdef QMA_6100P_INT_PIN
    uint8_t tempVal;
    if (!readRegisterRegion(SFE_QMA6100P_INTPINT_CONF, &tempVal, 1))
        return false;
    tempVal = (tempVal & ~0b00000011); // INT1_OD=0 (push-pull), INT1_LVL=0 (active low)
    if (!writeRegisterByte(SFE_QMA6100P_INTPINT_CONF, tempVal))
        return false;
    pinMode(QMA_6100P_INT_PIN, INPUT);
#endif
    return true;
}

bool QMA6100PSingleton::setWakeOnMotion()
{
    LOG_DEBUG("QMA6100P setWakeOnMotion [v13]");

    // ANY_MOT_DUR = 1 sample (bits 1:0 = 0x00)
    uint8_t conf0;
    if (!readRegisterRegion(SFE_QMA6100P_MOT_CONF0, &conf0, 1))
        return false;
    conf0 = (conf0 & 0xFC) | 0x00;
    if (!writeRegisterByte(SFE_QMA6100P_MOT_CONF0, conf0))
        return false;

    // ANY_MOT_TH at 0x2E: threshold = TH * 16 LSBs. 0x01 = 16 LSBs ≈ 62mg
    if (!writeRegisterByte(SFE_QMA6100P_MOT_CONF2, 0x01))
        return false;

    // Enable ANY_MOT on all axes (INT_EN2 bit0=X, bit1=Y, bit2=Z per datasheet)
    if (!writeRegisterByte(SFE_QMA6100P_INT_EN2, 0x07))
        return false;

    // INT_CFG: LATCH_INT is bit 0. Read-modify-write to preserve defaults (0x0C).
    uint8_t intCfg;
    if (!readRegisterRegion(SFE_QMA6100P_INT_CFG, &intCfg, 1))
        return false;
    intCfg |= 0x01;
    if (!writeRegisterByte(SFE_QMA6100P_INT_CFG, intCfg))
        return false;

    // Map ANY_MOT to INT1 (INT_MAP1 bit 0 per datasheet)
    uint8_t tempVal;
    if (!readRegisterRegion(SFE_QMA6100P_INT_MAP1, &tempVal, 1))
        return false;
    tempVal |= 0x01;
    if (!writeRegisterByte(SFE_QMA6100P_INT_MAP1, tempVal))
        return false;

    // Read back all config registers to verify writes took effect
    uint8_t v;
    readRegisterRegion(SFE_QMA6100P_INTPINT_CONF, &v, 1);
    LOG_DEBUG("QMA6100P INTPIN_CONF=0x%02x (want 0x00: push-pull active-low)", v);
    readRegisterRegion(SFE_QMA6100P_INT_EN2, &v, 1);
    LOG_DEBUG("QMA6100P INT_EN2=0x%02x (want 0x07)", v);
    readRegisterRegion(SFE_QMA6100P_INT_MAP1, &v, 1);
    LOG_DEBUG("QMA6100P INT_MAP1=0x%02x (want bit0=1)", v);
    readRegisterRegion(SFE_QMA6100P_INT_CFG, &v, 1);
    LOG_DEBUG("QMA6100P INT_CFG=0x%02x (want bit0=1 LATCH_INT)", v);
    readRegisterRegion(SFE_QMA6100P_MOT_CONF2, &v, 1);
    LOG_DEBUG("QMA6100P MOT_CONF2=0x%02x (ANY_MOT_TH, want 0x01)", v);
    readRegisterRegion(SFE_QMA6100P_INT_ST0, &v, 1);
    LOG_DEBUG("QMA6100P INT_ST0=0x%02x pin=%d before delay", v, digitalRead(QMA_6100P_INT_PIN));

    delay(100);

    readRegisterRegion(SFE_QMA6100P_INT_ST0, &v, 1);
    LOG_DEBUG("QMA6100P INT_ST0=0x%02x pin=%d after delay", v, digitalRead(QMA_6100P_INT_PIN));

    return true;
}

bool QMA6100PSingleton::getRawXYZ(int16_t &x, int16_t &y, int16_t &z)
{
    uint8_t buf[6];
    if (!readRegisterRegion(SFE_QMA6100P_DX_L, buf, 6))
        return false;
    x = (int16_t)(((uint16_t)buf[1] << 8) | buf[0]) >> 2;
    y = (int16_t)(((uint16_t)buf[3] << 8) | buf[2]) >> 2;
    z = (int16_t)(((uint16_t)buf[5] << 8) | buf[4]) >> 2;
    return true;
}

#endif
