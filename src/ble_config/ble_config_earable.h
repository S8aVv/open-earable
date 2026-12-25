#ifndef OPEN_EARABLE_BLE_CONFIG_EARABLE_H
#define OPEN_EARABLE_BLE_CONFIG_EARABLE_H


extern const char * wavPlayServiceUuid;
extern const char * wavPlayUuid;
extern const char * batteryServiceUuid;
extern const char * playerStateUuid;
extern const char * batteryUuid;
extern const char * chargingUuid;
extern const char * buttonServiceUuid;
extern const char * buttonStateUuid;
extern const char * ledServiceUuid;
extern const char * ledSetStatusUuid;

// Time sync (UTC milliseconds since Unix epoch)
extern const char * timeSyncServiceUuid;
extern const char * timeValueUuid;

// Pre-exam smoke test (docs/smoke-test-protocol.md)
extern const char * smokeTestServiceUuid;
extern const char * smokeTestControlUuid;
extern const char * smokeTestStatusUuid;
extern const char * smokeTestDataUuid;


#endif //OPEN_EARABLE_BLE_CONFIG_EARABLE_H
