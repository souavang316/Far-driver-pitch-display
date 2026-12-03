// ============================================================================
// AXP2101 power setup — copied from Waveshare's factory BSP (bsp_board.cpp, 20261021).
// Without this the PMIC sits at its power-on defaults (ALDO3 3.0 V, ALDO4 1.8 V, DC5 off)
// and the ST7796 panel stays black even though SPI writes succeed and the backlight works.
// Battery charging / PMU watchdog / IRQ setup from the factory code is deliberately NOT copied
// (the watchdog would reset the board unless fed every 2 s).
// ============================================================================
#include <Arduino.h>
#include <Wire.h>
#define XPOWERS_CHIP_AXP2101
#include <XPowersLib.h>

static XPowersPMU pmu;

bool boardPowerInit() {
    if (!pmu.begin(Wire, AXP2101_SLAVE_ADDRESS, 8, 7)) {
        Serial.println("[pmu] AXP2101 NOT FOUND");
        return false;
    }
    Serial.printf("[pmu] before: DCDC en=0x%02X  LDO en=0x%02X  ALDO1..4 %u/%u/%u/%u mV\n",
                  pmu.readRegister(0x80), pmu.readRegister(0x90),
                  pmu.getALDO1Voltage(), pmu.getALDO2Voltage(), pmu.getALDO3Voltage(), pmu.getALDO4Voltage());
    pmu.setVbusVoltageLimit(XPOWERS_AXP2101_VBUS_VOL_LIM_4V36);
    pmu.setVbusCurrentLimit(XPOWERS_AXP2101_VBUS_CUR_LIM_1500MA);
    pmu.setSysPowerDownVoltage(2600);
    pmu.setDC1Voltage(3300);
    pmu.setDC2Voltage(1000);
    pmu.setDC3Voltage(3300);
    pmu.setDC4Voltage(1000);
    pmu.setDC5Voltage(3300);
    pmu.setALDO1Voltage(3300);
    pmu.setALDO2Voltage(3300);
    pmu.setALDO3Voltage(3300);
    pmu.setALDO4Voltage(3300);
    pmu.setBLDO1Voltage(1500);
    pmu.setBLDO2Voltage(2800);
    pmu.setCPUSLDOVoltage(1000);
    pmu.setDLDO1Voltage(3300);
    pmu.enableDC2(); pmu.enableDC3(); pmu.enableDC4(); pmu.enableDC5();
    pmu.enableALDO1(); pmu.enableALDO2(); pmu.enableALDO3(); pmu.enableALDO4();
    pmu.enableBLDO1(); pmu.enableBLDO2(); pmu.enableCPUSLDO();
    pmu.enableDLDO1(); pmu.enableDLDO2();
    pmu.setPowerKeyPressOffTime(XPOWERS_POWEROFF_4S);
    pmu.setPowerKeyPressOnTime(XPOWERS_POWERON_128MS);
    pmu.disableTSPinMeasure();
    pmu.enableBattDetection();
    pmu.enableVbusVoltageMeasure();
    pmu.enableBattVoltageMeasure();
    pmu.enableSystemVoltageMeasure();
    pmu.disableIRQ(XPOWERS_AXP2101_ALL_IRQ);
    pmu.clearIrqStatus();
    pmu.settDC1WorkModeToPwm(true);            // factory: stops low-brightness flicker on the 3.3 V rail
    delay(50);                                 // let the rails settle before the LCD reset
    Serial.printf("[pmu] after:  DCDC en=0x%02X  LDO en=0x%02X  ALDO1..4 %u/%u/%u/%u mV  DC5 %u mV\n",
                  pmu.readRegister(0x80), pmu.readRegister(0x90),
                  pmu.getALDO1Voltage(), pmu.getALDO2Voltage(), pmu.getALDO3Voltage(), pmu.getALDO4Voltage(),
                  pmu.getDC5Voltage());
    return true;
}

