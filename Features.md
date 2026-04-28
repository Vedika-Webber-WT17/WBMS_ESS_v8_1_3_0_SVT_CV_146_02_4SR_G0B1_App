# DAUGHTER BOARD 3.2.4.1234.4a 
## BQ769xx AFE WITH STM32G0B1CBT6 CONTROLLER

1. _BQ769xx_ contain all low level driver that communicate with **BQ769xx**.
   - It can communicate through Direct command, sub command and data memory setting.
2. Ignition key is used to decide whether to enable or disable *DSGFET*.
   - When Ignition key gives rising edge, DSGFET turn ON and when Ignition key gives falling edge, DSGFET turn OFF. 
3. Host receives `alert` from BQ769xx in every 500mSec, 500mSec, 1000mSec in normal mode, balance mode, sleep mode respectively.
4. Alert signal triggers when fault is triggered.
5. CHGFET is controlled by subcommand while DSGFET is controlled by DSGFET pin.
6. Body diode protection is added for CHGFET and DSGFET in Controller side.
7. ***Code structure***
   - First rest signal is sent to BQ and then data memory configuration is updated.
   - Rest of the task is implemented inside the **Pendsv handler**
   - Heart beat LED is added to indicate BMS status.
   - Cell voltage filter is added to avoid spikes during cell balance ON.

8. BMS Temperature faults(OTD, OTF, OTC, UTD, UTC) related to charge, discharge and MOSFET are analysed inside the controller, 
   BQ769x2 gives only raw ADC data for temperature reading.
9. SOC status is implemented and indicated through LEDs.
10. Safety status and permanent fail status is indicated through same LEDs which are used for heart beat indication.
11. *bms_config.h* contain all configuration for the BMS and also have configuration in *bq769xx_data_memory_config.c* for the BQ769xx data memory settings.
12. *bms_isr.c* contain all the BMS ISR handlers.
13. Charge termination condition is added.
14. Internal RTC is implemented inside timer counter 0.
15. Board accumulated charge offset feature is added from controller side.
16. SSD1306 128x32 OLED display is implemented to print voltage, current, SOC and faults.
17. CAN communication is implemented.
18. 2 ignition are implemented. ignition_1 is on board ignition and ignition_2 is implemented in OLED display.
19. Temperature sensor is calibrated in @tmperatureOffsetAndGainCalibration function.
20. Pack over voltage and pack under voltage are implemented.
21. Software based BMS configuration updated is added and the updated configuration is stored in Emulated EEPROM inside the controller.
22. Restart count and cycle count is implemented.
23. OCD1 threshold received from user command is verified using sense register value.
24. After user apply config command is received BMS stop communicating with BQ, so that REG1 is toggled and controller is restarted.
25. BLE data transmit frame is added for ESP32.
26. User command processing is added.
27. Alert on fault is triggered.
28. In charge related faults (e.g.- COV, OCC, CHG_UC, POV) except OTC and UTC, both FET turn OFF for configured  time period. 

SW version **2.8.14.S** feature list
------------------------------------
30. uSD card is implemented with last 60 days data backup. SD Card writing frequency is set to 1 second interval.
31. CAN based charger is implemented.
32. SOP table is implemented.
33. Two level OCC is implemented.
34. Regeneration current is allowed during charging related fault for configurable time interval.
35. CAN based charger current limiting fault is added.
36. Buzzer is turned ON during thermal runaway condition.

SW version **2.9.14.5.S** feature list
--------------------------------------
37. Thermal runaway feature is implemented according to ARAI 156 amendment.

SW version **2.11.20.5.S** feature list
---------------------------------------
38. CAN based charger current limit feature is modified and now it is based on maximum cell voltage and cell voltage difference.
39. Non CAN bases charger fault is implemented.
40. SOC upgradation though CAN Communication.
41. Through CAN BMS can be restarted.

SW version **3.0.0.6.S** feature list
---------------------------------------
1. Variable PUV controlled DOD feature is implemented.
2. Ah based charge termination is implemented.
3. CC-CV charge control feature is implemented and disabled by default.
4. Failure temperature sensor detection and compensation feature is implemented.
5. CAN based configuration update & parameter update feature is implemented.
6. Ignition control from CAN feature is implemented.
7. Filter current feature is implemented and disabled by default.
8. Cycle count based SOH feature is implemented.
9. NON CAN based charger fault is implemented.

HW:31, SW:3.2.0.6.S, CV:0.4.32.0.0
----------------------------------
1. Cell balance trigger delay (10 seconds) is added.
2. BMS user configuration parameters are updated with v3.0.
3. Pinout are reconfigured according to 3.1.1.18s board.
4. Charge and discharge efficiency is added with 99%.
5. Accumulated charge upper limit is set to "SOH * InitialCapacity" and lower limit is set to "(SOH - 100%) * InitialCapacity".
6. SOH dependent cycle count is changed to SOH independent cycle count.
7. Ah based charge termination is removed.
8. CC gain configuration limit is set to +- 20% from the macro mentioned in the firmware.
9. User config erase command is implemented.
10. Thermal runaway dT is implemented with "maxCellTemp - secondMaxCellTemp".
11. NCU18XH103F60RB temperature sensor logic is implemented from MOSFET temperature sensor.
12. NON-CAN charger fault logic is improvised.

HW:31, SW:3.3.0.6.S, CV:0.4.33.0.0
----------------------------------
1. Firmware reference is taken from 0.4.32.0.0.
2. COV or POV based charge termination is implemented.
3. BMS internal CC-CV loop feature is enabled.
4. BLE power through GPIO pin feature is implemented.
5. IdleAfterCharge state to idle state timeout is reduced to 1 hour, to allow charging if capacity is reduced due to self discharge.
6. In idle state balancing is allowed for 48 hours.
7. uSD card timings are optimised to protect the BMS from restarting due to uSD communication.
8. If the CV loop falls below 3 ampere, then BMS set lower request to 3 ampere. So that COV or POV can trigger.

HW:31, SW:3.4.0.6.S, CV:0.4.34.0.0
----------------------------------
1. Firmware reference is taken from 0.4.34.0.0.
2. If any cell or MOSFET temperature value is <= -15 degree or >= 127 degree, then that sensor is considered as failure sensor.
3. SD card communication retry feature is enabled.

HW:31, SW:4.0.0.6.S, CV:0.4.35.0.0
----------------------------------
1. Firmware reference is taken from 0.4.34.0.0.
2. EEPROM feature is implemented.

HW:35, SW:5.0.0.6.S, CV:0.4.36.0.0
----------------------------------
1. Firmware reference is taken from 0.4.35.0.0.
2. ADC error calibration using TL413 reference voltage is implemented.
3. SD_Card or EEPROM power supply control from software is implemented using LDO control through GPIO.
4. External 12v or 5V power control through GPIO is implemented.
5. LDO power control during SD_Card or EEPROM retry is implemented.

HW:35, SW:5.0.1.6.S, CV:0.4.36.0.1
----------------------------------
1. Firmware reference is taken from 0.4.36.0.0.

HW:35, SW:5.0.1.6.S, CV:0.4.36.0.2
----------------------------------
1. Firmware reference is taken from 0.4.36.0.1.
2. Buzzer turn ON period is increased to test the 12V switching pattern (tester can detect through multi-meter).

HW:35, SW:5.1.0.6.S, CV:0.4.36.0.3
----------------------------------
1. Firmware reference is taken from 0.4.36.0.2.
2. BMS shutdown through GPIO is disabled.
3. CAN STB pin is added to make compatible with Non-ISO CAN BMS v2.
4. Auto ADC calibration is implemented.

HW:39, SW:5.4.0.6.S, CV:0.13.38.0.1
-----------------------------------
1. Firmware reference is taken from 0.13.38.0.1.
2. During software update command immediate switch to bootloader mode is implemented.

HW:44, SW:6.0.0.6.S, CV:0.13.39.0.0
-----------------------------------
1. Firmware reference is taken from 0.13.38.0.1.
2. Pinout is changed as per new HW design.
3. Additional UART is enabled and not used.
4. Load detect time is optimized to fix SCDL recovery time bug.

HW:45, SW:6.1.0.6.S, CV:0.13.40.0.0
-----------------------------------
1. Firmware reference is taken from 0.13.39.0.0.

HW:45, SW:6.2.0.6.S, CV:0.13.41.0.0
-----------------------------------
1. Firmware reference is taken from 0.13.40.0.0.
2. UART generic command is implemented.
3. RTC time update through generic command & CAN command is implemented.
4. RTC time is transmitted through CAN.
5. Cell balancing number of cells configuration based bug is fixed.
6. Old UART config update is removed.
7. 100 ampere current rating BMS type is implemented.
8. PDSG time, SCD value, features control (Low balancing, NON-CAN, DOD control) are added in user configuration parameters.
9. User config parameters range are modified as per (0.1.4.3).
10. During ADC calibration, if it not calibrated, BMS got stuck, the logic is change to restart logic.
11. Pack voltage & charge detect is added in BLE frame.
12. Cell voltage filter logic is added.
13. Cell temperature sensor filter logic is added.
14. Temperature sensor accuracy is improved & failure sensor recovery bug is fixed.
15. ADC oversampling is set.

HW:45, SW:6.2.2.6.S, CV:0.13.41.0.2
-----------------------------------
1. Firmware reference is taken from 0.13.41.0.1.
2. Firmware is migrated to 0.4.37.0.0.

HW:45, SW:6.2.3.6.S, CV:0.13.41.0.3
-----------------------------------
1. Firmware reference is taken from 0.13.41.0.2.

HW:54, SW:7.0.0.6.S, CV:0.19.42.0.0
-----------------------------------
1. Firmware reference is taken from 0.13.41.0.3.

HW:54, SW:7.1.1.6.S, CV:0.19.12.0.5
-----------------------------------
1. Firmware reference is taken from 0.19.42.0.0.
2. CMOS & DMOS are controlled independently (with BMS sequential logic).
3. Close loop current control is implemented.
4. Current control loop frequency is set to 100 mSec interval (during BMS operation, it can exceed up to 110 mSec).
5. If BMS restart command is sent, PDSG control will be disabled.

HW:54, SW:7.1.1.6.S, CV:0.19.12.0.5
-----------------------------------
1. Firmware reference is taken from 0.19.12.0.5.

HW:54, SW:8.0.0.6.S, CV:0.19.43.0.0
-----------------------------------
1. Firmware reference is taken from 0.19.12.0.6.
2. New microcontroller STM32G0B1CC is implemented with 256 KB flash memory.
3. Auto addressing is enabled (using single CAN node i.e. CAN IC-1).
4. Node data summary is added inside the driver to make it simpler to integrate with other architecture.
5. Generic CAN data analysis is introduced to off-load the task from CAN ISR.
6. In case of no current flows during current limiting circuit activation state, current limiting duty is limited to 30% to avoid surge current from other node.
7. Long file name option is disabled for SD card HAL driver.
8. NON-CAN charge allow logic is disabled (as in ESS architecture charging & discharging will be in continuously happened).

HW:54, SW:8.1.0.6.S, CV:0.19.43.0.1
-----------------------------------
1. Firmware reference is taken from 0.19.43.0.0.
2. In parallel CAN node, new CAN matrix with less IDs are implemented.
3. In parallel node ID, additional data are transmitted (total node, master flag, slave flag etc.).
4. All the basic activity of BMS  like own data transmit, FOTA, configuration is done using CAN 1.
5. As we have two CAN node, if we connect the CAN charger with any BMS, it will communicate and start charging the BMS.
6. ESS specific info is sent on CAN 1 (current limiting information).
7. Pre-charge flag is integrated in CAN based charger.
8. RS485 raw data filter is added with 115200 bps.

HW:54, SW:8.1.0.6.S, CV:0.19.12.0.9
-----------------------------------
1. Firmware reference is taken from 0.19.43.0.1.

HW:54, SW:8.1.1.6.S, CV:0.19.12.0.10
------------------------------------
1. Firmware reference is taken from 0.19.43.0.9.
2. If current limiting surge protect logic is activated (limit to 30%) & once the pack voltage is >= "BAT + 2V", limit is disabled.

HW:54, SW:8.1.1.6.S, CV:0.19.12.0.11
------------------------------------
1. Firmware reference is taken from 0.19.43.0.10.
2. CC3 current is fed to current limiting circuit, as inverter will provide ripple current.

HW:54, SW:8.1.2.6.S, CV:0.19.12.0.12
------------------------------------
1. Firmware reference is taken from 0.19.43.0.11.
2. MOSFET temperature based current limit threshold is changed from 5 A to 2 A range.

HW:54, SW:8.1.3.6.S, CV:0.19.12.0.13
------------------------------------
1. Firmware reference is taken from 0.19.43.0.12.

HW:54, SW:8.1.4.6.S, CV:0.19.43.0.2
------------------------------------
1. Firmware reference is taken from 0.19.12.0.13.
2. RTC backup is updated during initialisation.
3. If average cell voltage is >= 3470 mV, current is <= C/10, charge current is flowing, min cell voltage >= 3300 mV for 5 seconds, SOC is calibrated to 100%.
4. In SD card, RTC time, current limiting circuit & auto addressing information are added.

HW:54, SW:8.2.0.6.S, CV:0.19.43.0.3
-----------------------------------
1. Firmware reference is taken from 0.19.43.0.2.
2. Auto addressing logic is improved.
3. Separate serial number for parallel CAN communication is implemented (serial number should be updated through parallel CAN node).
4. New CAN ID are added in parallel path on query & response based. To provide data through single CAN node.
5. Multi node data visualization through master CAN node is implemented.
6. New parallel ID are added.

HW:54, SW:8.3.0.6.S, CV:0.19.43.0.4
-----------------------------------
1. Firmware reference is taken from 0.19.43.0.3.
2. Parallel node serial number is implemented (separate from production serial number), it is optional to keep, BMS will take production serial number, if parallel node serial number is not present.
3. All slave BMS Ignition, charge detect & shutdown are controlled from master, if it is connected through master.
4. Auto addressing logic is improved.
5. BMS data analysis are optimised for additional data.
6. In CAN transmit pause & auto retransmit is implemented.

HW:54, SW:8.3.1.6.S, CV:0.19.12.0.21
------------------------------------
1. Firmware reference is taken from CV:0.19.43.0.4.

HW:54, SW:8.4.0.6.S, CV:0.19.12.0.22
------------------------------------
1. Firmware reference is taken from CV:0.19.12.0.21
2. Charge detect pin is used for addressable LED data pin.
3. RS485 protocols are added (Pylontech, Voltronic, Pace. CAN: Pylontech) (copied from 0.19.12.0.19).
4. Pylontech CAN protocol is added (opied from 0.19.12.0.19).

HW:54, SW:8.4.0.6.S, CV:146.2.43.0.0
------------------------------------
1. Firmware reference is taken from CV:0.19.12.0.22