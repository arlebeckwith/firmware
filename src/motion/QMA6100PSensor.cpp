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

static int16_t QMA6100P_prev_x = 0, QMA6100P_prev_y = 0, QMA6100P_prev_z = 0;
static int QMA6100P_warmup = 0;

int32_t QMA6100PSensor::runOnce()
{
    int16_t x, y, z;
    if (!sensor->getRawXYZ(x, y, z))
        return MOTION_SENSOR_CHECK_INTERVAL_MS;

    // Skip first 10 readings (~500ms) to let the sensor settle after init
    if (QMA6100P_warmup < 10) {
        QMA6100P_warmup++;
        QMA6100P_prev_x = x;
        QMA6100P_prev_y = y;
        QMA6100P_prev_z = z;
        return MOTION_SENSOR_CHECK_INTERVAL_MS;
    }

    int32_t delta = abs((int32_t)x - QMA6100P_prev_x) + abs((int32_t)y - QMA6100P_prev_y) + abs((int32_t)z - QMA6100P_prev_z);

    static uint32_t lastStateLog = 0;
    if (millis() - lastStateLog >= 2000) {
        LOG_DEBUG("QMA6100P xyz=%d,%d,%d delta=%d [v8]", x, y, z, (int)delta);
        lastStateLog = millis();
    }

    // At 32G range, 1g ≈ 256 counts. Threshold of 150 ≈ 0.6g delta per poll cycle.
    if (delta > 150) {
        LOG_DEBUG("QMA6100P motion detected delta=%d [v8]", (int)delta);
        wakeScreen();
        if (detectionSensorModule) {
            detectionSensorModule->forceDetection();
        }
    }

    QMA6100P_prev_x = x;
    QMA6100P_prev_y = y;
    QMA6100P_prev_z = z;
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
    return true;
}

bool QMA6100PSingleton::setWakeOnMotion()
{
    // Motion detection is done in software via runOnce() — no hardware interrupt needed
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
