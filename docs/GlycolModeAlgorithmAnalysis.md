# Glycol Mode Technical Documentation

## Overview

BrewPiLess implements a specialized "Glycol Mode" designed for glycol-based fermentation cooling systems. This mode differs significantly from the standard compressor-controlled cooling mode inherited from BrewPi. This document provides a technical analysis of the algorithms, their differences, and the practical implications for brewers.

## Standard BrewPi Cooling Mode (Compressor-Based)

### Design Philosophy

The original BrewPi was designed to control a refrigerator or freezer containing a fermenter. In this setup:

- A **fridge sensor** measures the air temperature inside the refrigerator chamber
- A **beer sensor** measures the actual beer temperature inside the fermenter
- The **cooler actuator** controls the refrigerator compressor (or freezer)

The system uses the fridge air temperature as the intermediate control variable because:
1. Compressors have significant thermal inertia - they take time to cool the chamber
2. Compressors must not short-cycle (on/off too rapidly) or they risk damage
3. The fridge air temperature responds faster than beer temperature, enabling predictive control

### Control Algorithm Flow

```
Beer Setting (Target)
       │
       ▼
   PID Controller ───► Fridge Setting (Calculated)
       │                      │
       │                      ▼
       │              Hysteresis Control
       │                      │
       │                      ▼
       │              Compressor On/Off
       │                      │
       ▼                      ▼
Beer Temp ◄────────── Fridge Temp ◄──── Chamber Cooling
```

### PID Algorithm Details

The PID controller in standard mode (`TempControl.cpp:130-208`) calculates the fridge setpoint based on beer temperature error:

```cpp
// Beer temperature error as PID input
cv.beerDiff = cs.beerSetting - beerSensor->readSlowFiltered();
cv.beerSlope = beerSensor->readSlope();

// PID calculation
cv.p = multiplyFactorTemperatureDiff(cc.Kp, cv.beerDiff);  // Proportional
cv.i = multiplyFactorTemperatureDiffLong(cc.Ki, cv.diffIntegral);  // Integral
cv.d = multiplyFactorTemperatureDiff(cc.Kd, cv.beerSlope);  // Derivative

// New fridge setting = beer setting + PID adjustments
newFridgeSetting = cs.beerSetting + cv.p + cv.i + cv.d;
```

**Default PID Values:**
- `Kp = 5.0` - Proportional gain
- `Ki = 0.25` - Integral gain
- `Kd = -1.5` - Derivative gain (negative to counteract rate of change)
- `pidMax = 10.0` - Maximum offset from beer setting

### Minimum Time Enforcement

Standard mode enforces strict timing constraints to protect compressors:

| Parameter | Default Value | Purpose |
|-----------|--------------|---------|
| `minCoolTime` | 180 seconds | Minimum compressor ON time |
| `minCoolIdleTime` | 300 seconds | Minimum compressor OFF time |
| `minHeatTime` | 180 seconds | Minimum heater ON time |
| `minHeatIdleTime` | 300 seconds | Minimum heater OFF time |
| `mutexDeadTime` | 600 seconds | Minimum time between heating↔cooling |

### Overshoot Estimation

The standard algorithm includes sophisticated overshoot estimation (`TempControl.cpp:380-388`):

```cpp
void TempControl::updateEstimatedPeak(uint16_t timeLimit, temperature estimator, uint16_t sinceIdle) {
    uint16_t activeTime = min(timeLimit, sinceIdle);
    temperature estimatedOvershoot = ((long_temperature) estimator * activeTime) / 3600;
    if (stateIsCooling()) {
        estimatedOvershoot = -estimatedOvershoot;
    }
    cv.estimatedPeak = fridgeSensor->readFastFiltered() + estimatedOvershoot;
}
```

This predicts where the temperature will "coast" to after the compressor turns off, accounting for thermal mass.

---

## Glycol Mode Operation

### Design Philosophy

Glycol cooling systems work differently from refrigerators:

- Glycol (a heat transfer fluid) circulates through a jacket or coil around/inside the fermenter
- An external glycol chiller maintains a reservoir of cold glycol
- A **pump** circulates glycol to the fermenter when cooling is needed
- The glycol provides **direct heat transfer** rather than cooling air around the fermenter

Key differences:
1. Glycol pumps can be switched rapidly without damage
2. There is minimal thermal inertia between the glycol and the beer
3. A separate "fridge sensor" measuring glycol jacket temperature may not exist or may not be meaningful

### Sensor Fallback Mechanism

The core glycol mode feature is the **fridge sensor fallback** mechanism (`TempSensor.cpp:41-54`):

```cpp
void TempSensor::update() {
    temperature temp;

    // Try primary sensor first
    if (_sensor && (temp = _sensor->read()) != TEMP_SENSOR_DISCONNECTED) {
        _useBackupSensor = false;
    }
    // Fall back to backup sensor (beer sensor)
    else if (_backupSensor && (temp = _backupSensor->read()) != TEMP_SENSOR_DISCONNECTED) {
        _useBackupSensor = true;
    }
    else {
        failedReadCount++;
        return;
    }

    // Apply filtering
    fastFilter.add(temp);
    slowFilter.add(temp);
}
```

When glycol mode is enabled:
1. The fridge sensor is configured with the beer sensor as its backup
2. If no fridge sensor is installed, the system automatically uses the beer sensor reading for both beer AND fridge temperatures
3. This allows single-sensor operation

### Enabling Glycol Mode

Glycol mode is enabled in `BrewPiLess.cpp:1764`:

```cpp
deviceManager.setFridgeSensorFallBack(theSettings.systemConfiguration()->glycolChilling != 0);
```

And in `DeviceManager.cpp:424-427`, when installing sensors:

```cpp
if (fridgeSensorFallBack) {
    if (config.deviceFunction == DEVICE_BEER_TEMP)
        tempControl.fridgeSensor->setBackupSensor(s);
}
```

### Recommended Configuration for Glycol Mode

According to the documentation (`docs/F0.glycol.md`):

1. **Enable glycol chilling** in system configuration

2. **Reduce minimum timing constraints**:
```json
{"minCoolTime":10,"minCoolIdleTime":10,"minHeatTime":10,"minHeatIdleTime":10,"deadTime":10}
```

3. **Optional: Set PID coefficients to zero**:
```json
{"Kp":0,"Ki":0,"Kd":0}
```

When PID = 0, the fridge setting equals the beer setting directly:
```cpp
newFridgeSetting = cs.beerSetting + 0 + 0 + 0;  // = cs.beerSetting
```

### Control Flow in Glycol Mode

With single-sensor operation and PID=0:

```
Beer Setting (Target)
       │
       ▼
Fridge Setting = Beer Setting (PID disabled)
       │
       ▼
Hysteresis Control (idleRangeHigh/Low)
       │
       ▼
Glycol Pump On/Off
       │
       ▼
Beer Temp (measured by single sensor)
```

The hysteresis control (`TempControl.cpp:259-314`) operates on beer temperature directly:

```cpp
// Cooling trigger: beer temp > setting + idleRangeHigh
if (fridgeFast > (cs.fridgeSetting + cc.idleRangeHigh)) {
    // Start cooling
}

// Heating trigger: beer temp < setting + idleRangeLow
else if (fridgeFast < (cs.fridgeSetting + cc.idleRangeLow)) {
    // Start heating
}
```

Default hysteresis values:
- `idleRangeHigh = +1.0°C`
- `idleRangeLow = -1.0°C`

---

## Parasite Temperature Control (PTC)

For advanced glycol setups, BrewPiLess includes a **Parasite Temperature Controller** (`ParasiteTempController.cpp`) that independently controls the glycol reservoir temperature.

### Purpose

The PTC maintains the glycol reservoir at a target temperature using:
- **Room/ambient sensor** to monitor glycol temperature
- **Separate actuator** to control the glycol chiller compressor

This allows:
1. The main temperature controller to manage beer temperature via glycol pump
2. The PTC to keep the glycol reservoir cold enough for effective cooling

### PTC Algorithm

Simple on/off control with hysteresis (`ParasiteTempController.cpp:42-76`):

```cpp
void ParasiteTempController::run() {
    if (!_validSetting || cooler == &defaultActuator) return;

    temperature rawTemp = tempControl.getRoomTemp();
    _currentTemp = temperatureFloatValue(rawTemp);

    if (cooler->isActive()) {
        // Currently cooling - stop when temp <= target
        if (_currentTemp <= _settings->setTemp) {
            if (now - _lastSwitchedTime > _settings->minCoolingTime) {
                _setCooling(false);
            }
        }
    } else {
        // Currently idle - start when temp > trigger threshold
        if (_currentTemp > _settings->maxIdleTemp) {
            if (now - _lastSwitchedTime > _settings->minIdleTime) {
                _setCooling(true);
            }
        }
    }
}
```

### PTC Parameters

| Parameter | Constraint | Description |
|-----------|-----------|-------------|
| `setTemp` | Target temperature | Cooling stops when glycol reaches this temp |
| `maxIdleTemp` | > setTemp + 0.5°C | Cooling starts when glycol exceeds this temp |
| `minCoolingTime` | >= 180 seconds | Minimum chiller ON time (protects compressor) |
| `minIdleTime` | >= 180 seconds | Minimum chiller OFF time (protects compressor) |

---

## Algorithm Comparison Summary

| Aspect | Standard Mode | Glycol Mode |
|--------|--------------|-------------|
| **Sensors Required** | Beer + Fridge (separate) | Beer only (fridge falls back) |
| **Control Target** | Fridge air temperature | Beer temperature directly |
| **PID Controller** | Active (calculates fridge offset) | Optional (can be disabled) |
| **Min Cool Time** | 180s (compressor protection) | 10s (pump can cycle faster) |
| **Min Idle Time** | 300s | 10s |
| **Dead Time** | 600s | 10s |
| **Overshoot Estimation** | Yes (thermal inertia) | Less critical (faster response) |
| **Actuator** | Refrigerator compressor | Glycol circulation pump |

---

## Strengths of Glycol Mode

### 1. Simplified Sensor Setup
- Only requires a single beer temperature sensor
- Eliminates the need to install and calibrate a fridge sensor
- Reduces hardware complexity and potential failure points

### 2. Direct Temperature Control
- Glycol provides direct heat transfer to/from the beer
- Faster response times than air-based cooling
- More precise temperature control possible

### 3. Faster Control Cycling
- Glycol pumps can be cycled rapidly without damage
- Reduced minimum on/off times allow tighter temperature control
- No risk of compressor short-cycling damage

### 4. Scalability
- Same glycol chiller can serve multiple fermenters
- Each fermenter has independent pump control
- The PTC maintains shared glycol reservoir temperature

### 5. Filter Difference Visibility
Even with a single sensor, beer and fridge readings may differ slightly due to different filtering parameters:
- `beerFastFilter`, `beerSlowFilter`, `beerSlopeFilter`
- `fridgeFastFilter`, `fridgeSlowFilter`, `fridgeSlopeFilter`

This allows the system to maintain separate fast/slow readings for display and control purposes.

---

## Potential Pitfalls and Considerations

### 1. PID Tuning Confusion
**Issue:** With PID enabled and single-sensor mode, the PID still calculates offsets that may not make physical sense.

**Solution:** Set PID to zero (`Kp=0, Ki=0, Kd=0`) for pure hysteresis control, or carefully tune PID understanding that "fridge" and "beer" represent the same physical measurement.

### 2. Overshoot Estimation Less Relevant
**Issue:** The overshoot estimators are designed for compressor/fridge thermal inertia. With direct glycol cooling, overshoot behavior differs.

**Consideration:** Monitor actual temperature behavior and adjust `coolEstimator` and `heatEstimator` if needed, or rely on faster cycling to compensate.

### 3. Minimum Time Settings Must Be Changed
**Issue:** Default minimum times (180s on, 300s off) are designed for compressors. Using these with a glycol pump results in sluggish control.

**Critical:** Must manually configure reduced timing via JSON commands:
```json
{"minCoolTime":10,"minCoolIdleTime":10,"minHeatTime":10,"minHeatIdleTime":10,"deadTime":10}
```

### 4. PTC Configuration Required for Full Systems
**Issue:** The main controller only controls the glycol pump to the fermenter, not the glycol chiller itself.

**Solution:** Configure PTC with:
- Room sensor monitoring glycol reservoir temperature
- Separate actuator controlling glycol chiller
- Appropriate temperature range and timing parameters

### 5. Sensor Assignment Order
**Issue:** The fallback mechanism requires the beer sensor to be installed first.

**Technical Detail:** In `DeviceManager.cpp:424-427`, the backup sensor is assigned when the beer sensor is installed:
```cpp
if (fridgeSensorFallBack) {
    if (config.deviceFunction == DEVICE_BEER_TEMP)
        tempControl.fridgeSensor->setBackupSensor(s);
}
```

### 6. Filter Parameter Tuning
**Issue:** With the same physical sensor providing both readings, filter parameters affect how quickly the system responds.

**Recommendation:** Consider adjusting filter coefficients for your glycol system's thermal characteristics:
- Lower filter values = faster response, more noise
- Higher filter values = smoother readings, slower response

Configure via JSON:
```json
{"fridgeFastFilt":1,"fridgeSlowFilt":4,"fridgeSlopeFilt":3,"beerFastFilt":3,"beerSlowFilt":4,"beerSlopeFilt":4}
```

### 7. Mode Selection Still Available
**Issue:** Users may not realize that MODE_FRIDGE_CONSTANT and MODE_BEER_CONSTANT behave differently even in glycol mode.

**Clarification:**
- `MODE_BEER_CONSTANT` ('b'): PID active, targets beer temperature
- `MODE_FRIDGE_CONSTANT` ('f'): Direct control, no PID
- `MODE_BEER_PROFILE` ('p'): Follows schedule, PID active

For glycol mode with PID=0, all modes effectively work similarly.

---

## Configuration Checklist for Glycol Mode

1. [ ] Enable "Glycol Chilling" in System Configuration page
2. [ ] Install beer temperature sensor
3. [ ] Install glycol pump as cooling actuator
4. [ ] Configure reduced minimum times via JSON command
5. [ ] (Optional) Set PID to zero if direct control desired
6. [ ] (Optional) Configure PTC for glycol chiller control
7. [ ] (Optional) Adjust filter parameters for system response

## JSON Configuration Commands Reference

Access via `http://brewpiless.local/testcmd.htm`

### Minimum Timing
```json
j{"minCoolTime":10,"minCoolIdleTime":10,"minHeatTime":10,"minHeatIdleTime":10,"deadTime":10}
```

### PID Disable
```json
j{"Kp":0,"Ki":0,"Kd":0}
```

### Filter Adjustment
```json
j{"fridgeFastFilt":1,"fridgeSlowFilt":4,"fridgeSlopeFilt":3,"beerFastFilt":3,"beerSlowFilt":4,"beerSlopeFilt":4}
```

### Read Current Settings
```
c
```

---

## Code References

| Component | File | Key Lines |
|-----------|------|-----------|
| Glycol setting storage | `BPLSettings.h` | Line 22 (`glycolChilling` field) |
| Fallback initialization | `BrewPiLess.cpp` | Line 1764 |
| Sensor fallback logic | `TempSensor.cpp` | Lines 44-54 |
| Backup sensor assignment | `DeviceManager.cpp` | Lines 424-427, 340-343 |
| PID algorithm | `TempControl.cpp` | Lines 130-208 |
| State machine | `TempControl.cpp` | Lines 210-378 |
| Default constants | `TempControl.cpp` | Lines 652-699 |
| PTC controller | `ParasiteTempController.cpp` | Lines 42-76 |
| Minimum time constraints | `EepromStructs.h` | Lines 44-48 |

---

## Version History

- **BrewPiLess 4.3.1+**: Glycol Chilling option added to System Configuration page
- Sensor fallback mechanism introduced to support single-sensor operation
- PTC (Parasite Temperature Control) added for glycol chiller control
