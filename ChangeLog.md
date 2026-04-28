# Initial commit (**1.6.8.S**)

## SW version **1.6.10.S** change list

1. Balancing min cell voltage update bug fixed.
2. Charge under current threshold windows are modified.
3. Alert based fault duration is modified to *7 seconds*.
4. Modification in filter cell voltage compensation. Hardcore value 15 is removed and variable is assigned.
5. In serial monitor transfer, bug in @BMS\_NUMBER is modified.



## SW version **2.8.14.S** change list

1. CAN frame is modified (Thermal run away status, BMS software and client version are added, uSD card status).
2. UART frame is modified (Thermal run away status, BMS software and client version are added, uSD card status).
3. During charging SOC is stopped after 98 percentage.
4. UART Config update issue is resolved by adding error clear ISR.

## SW version **2.9.14.5.S** change list

1. CUV charge allow is removed and charger allow is implemented based on charger connection status.
2. EEPROM space allocation is modified.
3. Charge current limit, OCC\_1 threshold, OCC\_1 trigger delay, CAN based charger set voltage are added in EEPROM section.



## SW version **2.11.20.5.S** change list

1. Charger termination trigger delay is added.
2. Thermal Runaway condition is implemented based on 2 level i.e. dT/dt and higher temp cut-off.
3. At 60 degree cell temperature MOSFET is turned OFF and audio-visual alarm is implemented.
4. Timer 2 interrupt priority is increased to "1".
5. Buzzer frequency is modified during runtime based on the fault type.
6. Regeneration current is modified and independent of charge related fault.
7. User command process format is modified.
8. CAN matrix is modified.
9. Ignition key bug is fixed.

## SW version **3.0.0.6.S** change list

1. dT/dt feature is removed.
2. EEPROM cycle count update changed from 10 cycle to 5 cycle.
3. MOSFET temperature fault threshold is modified from 85 to 90 degree.
4. Internal temperature fault threshold is modified from 75 to 85 degree.
5. Configuration storage format is modified in EEPROM section.
6. BMS unique ID \& current calibration can be modified from CAN.
7. UART frame \& CAN frame is improvised.
8. uSD card timer1 \& timer2 data type is modified from uint8\_t to uint16\_t.
9. Buzzer beeping frequency is modified.
10. Cell voltage \& balancing status is printed sequentially i.e. for 14S BMS, C15 \& C16 will be 0V \& 0V.

## HW:31, SW:3.2.0.6.S, CV:0.4.32.0.0

1. variable PUV threshold is changed from "HPUV + (300 \* numberOfCells)" to "HPUV + (500 \* numberOfCells)".
2. UTF fault threshold is set to -10 degree and recovery threshold is set to -8 degree.
3. CAN based charger default current is set to 20 Amp.
4. Thermal runaway maxTemp is changed from 70 degree to 80 degree.
5. Thermal runaway dT is changed from 15 degree to 20 degree.
6. Temperature based shutdown threshold is set at 90 degree.
7. OCC L2 trigger delay is set to 419 mSec.
8. Buzzer control from HEART\_BEAT\_LED is removed.
9. CC gain transmission in CAN config frame is changed from big-endian to little-endian.
10. SOH drop percentage is changed from 50% to 30%.
11. uSD card storage format is modified with v3.0 and MR is stored separately from CV version.
12. In internal temperature sensor gain is set to 1.014.
13. Temperature lookup table bug is fixed.
14. Firmware minor version is added in UART frame.

## HW:31, SW:3.3.0.6.S, CV:0.4.33.0.0

1. COV recovery delay is changed from 420 seconds to 90 seconds.
2. OCC L1 trigger threshold is changed to 60 Amp.
3. Regeneration current stop accumulator reinitialize to -1 if any discharge current flows was removed by mistake, it is added now.

## HW:31, SW:3.4.0.6.S, CV:0.4.34.0.0

1. Configuration is changed from LFP to NMC.
2. BLE restart time is changed to 3 hours.
3. Both MOSFET OFF logic bug is resolved (some times due to change in current polarity, this was unable to turn OFF both MOSFET, as body diode was triggered).

## HW:31, SW:4.0.0.6.S, CV:0.4.35.0.0

## HW:35, SW:5.0.0.6.S, CV:0.4.36.0.0

1. SD Card feature is enabled.
2. ADC reference voltage value is changed from 2481 mV to 2500 mV.
3. ADC data reading timeout is implemented while waiting for the read complete interrupt.

## HW:35, SW:5.0.1.6.S, CV:0.4.36.0.1

1. 12V/5V supply is mapped to buzzer beeping pattern.
2. Pin based shutdown feature is disabled.

## HW:35, SW:5.0.1.6.S, CV:0.4.36.0.2

## HW:35, SW:5.1.0.6.S, CV:0.4.36.0.3

1. Temperature sensor TL413 pin based calibration is changed from gain based to offset based.
2. STM32 software gain is replaced with BQ software gain.
3. Extra 2 degree offset from STM32 temperature is removed.
4. External ADC reference voltage is changed from 2500 mV to 2485 mV.
5. pack pin \& LD pin gain is calibrated.

## HW:39, SW:5.4.0.6.S, CV:0.13.38.0.1

1. BMS config parameters like charge termination and temperature sensor ignore bug is fixed.
2. MOSFET temperature and TS4 temperature printing interchange is fixed.
3. Cell balancing serial print bug is fixed.

## HW:44, SW:6.0.0.6.S, CV:0.13.39.0.0

1. BMS config type is changed from 60A to 45A.
2. Sense resistor is changed from 3 to 4 number.
3. Cell balancing filter count is changed from 3 to 16.
4. EEPROM bug is fixed.
5. TS4 \& MOSFET temperature pin is swapped inside the firmware to avoid conflict.
6. Cell 1 voltage corruption bug is fixed.

## HW:45, SW:6.1.0.6.S, CV:0.13.40.0.0

2. Temperature sensor max ignore is  changed from 1 to 2.
3. Total cell temperature sensor is changed from 4 to 6.
4. Additional CAN communication line is added.
5. Additional UART is removed.

## HW:45, SW:6.2.0.6.S, CV:0.13.41.0.0

1. PUV DOD control trigger delta per cell is changed from 500 mV to 650 mV.
2. Failure temperature sensor absolute min value is changed from -15 degree to -22 degree.
3. Load detect delay is changed to fix the SCDL recovery duration bug.
4. External EEPROM bug is fixed.
5. User config update through CAN frame failure response bug is fixed.
6. For charger wire impedance POV + 1V \& PUV - 0.5 V is sent in Webber charger CAN protocol.
7. Pack voltage garbage data during idle is set to 0.
8. SPI speed is changed from 1.5 Mbps to 375 Kbps.
9. During BLE restart, UART is not reinitialized to avoid UART ISR disable.
10. Average cell temperature calculation during all cell temperature failure bug is fixed.
11. Charge termination current parameter is removed.

## HW:45, SW:6.2.2.6.S, CV:0.13.41.0.2

1. Predischarge timeout is changed from 200 mSec to 100 mSec.
2. Cell low balancing feature bug is fixed.

## HW:45, SW:6.2.3.6.S, CV:0.13.41.0.3

1\. TS4 \& TS5 based resistance calculation bug is fixed.

2\. BMS feature config bug is fixed.

3\. Thermal runaway recovery is changed from macros to variable.

4\. BMS previous data update during RTC time modification bug is fixed.

## HW:54, SW:7.0.0.6.S, CV:0.19.42.0.0

1\. Pinout are modified as per HW.

2\. We need to improve the firmware after testing.

## HW:54, SW:7.1.1.6.S, CV:0.19.12.0.5

1\. PWM channel selection bug is fixed.

2\. PWM frequency was set 80KHz in previous firmware, which is rectified to 20KHz in this revision.

3\. Current limit start voltage difference is changed from 500 mV to 2000 mV.

4\. PWM max duty is changed from 85% to 89%.

5\. Parameters are changed from NMC to LFP.

6\. CFET Permanent fail is disabled from AFE and enabled from microcontroller (as during CFET OFF, we can charge from current limiting circuit).

7\. PI loop is optimised for smooth \& faster current control.

8\. Commit from 0.19.12.0.0 to 0.19.12.0.5 are summarised in this commit.

## HW:54, SW:7.1.1.6.S, CV:0.19.12.0.6

1\. Parameters are changed from NMC to LFP.

## HW:54, SW:8.0.0.6.S, CV:0.19.43.0.0

1\. OCC L1 is changed from 10 A to 60 A (for testing it was kept 10A).

2\. In auto addressing 'zero serial number node' detection bug is fixed (once zero node was added, it was unable to remove it).

3\. Additional data is added from node BMS i.e. all faults, cell temperature etc.

4\. In CAN charger, all BMS node data summary are added.

5\. NON-CAN CMOS enable during auto addressing logic enabled, bug is fixed.

6\. Both MOSFET OFF during charge related fault is disabled, as this BMS will be used for ESS application.

## HW:54, SW:8.1.0.6.S, CV:0.19.43.0.1

1\. BMS type is changed from 80 A to 100 A configuration.

2\. SCD value is set to 320 A (so that inhouse testing can be configured to all the SCD range).

## HW:54, SW:8.1.0.6.S, CV:0.19.12.0.9

1\. CAN based charger 2A command during stand alone operation bug is fixed.

## HW:54, SW:8.1.1.6.S, CV:0.19.12.0.10

1\. In auto addressing serial number filter bug is fixed (ID is modified from 0x1801A1F0 to 0x1801A2F0).

2\. OCC recovery threshold is changed from 150 mA to 7000 mA (as through current limiting circuit 5 A can flow).

## HW:54, SW:8.1.1.6.S, CV:0.19.12.0.11

1\. CC3 sample is changed from 80 to 20.

2\. PDSG time is changed from 100 mSec to 500 mSec (to make compatible with inverter).

3\. Average battery current is replaced with sum battery current.

4\. KI value rapid correction based on the current threshold is changed from 1.5 A to 7 A.

## HW:54, SW:8.1.2.6.S, CV:0.19.12.0.12

1\. CC3 is updated in every 100 mSec for current limit control.

2\. In ESS info 1, duty is sent in 2 bytes (previously, it was one byte).

3\. Current limit hold accumulator bytes are shifted by 1 byte.

## HW:54, SW:8.1.3.6.S, CV:0.19.12.0.13

1\. Average SOC variable was 1 byte, as a result wrong SOC was stored. The bug is fixed.

2\. Duty cycle absolute value was transmitted, now % of duty also transmitted.

3\. Current limit circuit maximum current value is transmitted in CAN.

4\. Total auto addressing node is changed from 5 to 20.

5\. Capacity is changed from 50Ah to 200 Ah.

## HW:54, SW:8.1.4.6.S, CV:0.19.43.0.2

1\. Time format is default initialised to 24.

2\. During CAN tool connection if minutes changes, it set back to CAN tool minutes due to some seconds mismatch. The bug is fixed \& now at least 2 minutes difference required to reset the RTC time.

3\. BMS restart due to 100 mSec loop, logic is improved.

## HW:54, SW:8.2.0.6.S, CV:0.19.43.0.3

1\. Node sorting bug is fixed.

## HW:54, SW:8.3.0.6.S, CV:0.19.43.0.4

1\. Configuration improvement is implemented.

2\. Slave NTC printing issue is fixed.

3\. Current limit send in CAN bug is fixed.

## HW:54, SW:8.3.1.6.S, CV:0.19.12.0.21

1\. Identical node detection bug is fixed.

2\. SCD threshold lower set point limit is changed from 50 A to 40 A.

3\. HW version is transmitted in slave data.

4\. Duty cycle "%" transmission bug is fixed.

5\. High voltage BMS command is ignored.

## HW:54, SW:8.4.0.6.S, CV:0.19.12.0.22

1\. Current limiting circuit PWM timer control is changed from TIM2\_CH3 to TIM3\_CH1 (to add charge detect CH2\_CH4).

2\. Standard CAN filter is added for generic frame filter.

## HW:54, SW:8.4.0.6.S, CV:146.2.43.0.0

1. Firmware reference is taken from CV:0.19.12.0.22
2. Total No. of used cells set to 15S from 16S.
3. POV Fault Threshold set to 53100 mV from 56640 mV.
4. POV Fault Recovery threshold set to 52500 mV from 56000 mV.
5. PUV Fault Threshold set to 39750 mV from 42400 mV.
6. PUV Fault Recovery threshold set to 40500 mV from 43200.
7. Voltage is set to 539 V from 575 V.
8. Maximum Cell Voltage set to 51900 mV from 55360 mV.
9. Minimum Cell Voltage set to 51000 mV from 54400 mV.


