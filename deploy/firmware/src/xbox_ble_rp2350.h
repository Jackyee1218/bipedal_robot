#ifndef BIPED_XBOX_BLE_RP2350_H
#define BIPED_XBOX_BLE_RP2350_H

#include "xbox_control.h"

void xbox_ble_launch(void);
bool xbox_ble_request_pair(void);
xbox_sample xbox_ble_snapshot(bool consume_edges);

#endif
