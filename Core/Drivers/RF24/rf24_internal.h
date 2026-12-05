#ifndef DRIVERS_RF24_INTERNAL_H_
#define DRIVERS_RF24_INTERNAL_H_

#include "rf24.h"

extern uint8_t g_last_pid_code;
extern uint16_t g_last_pid_seq16;

void TelemPkt_BuildState(Packet1_t *p, const ControlSystem_t *sys, uint16_t seq);
void TelemPkt_BuildLegacyFrame(TelemetryFrame96_t *frame, const ControlSystem_t *sys, uint16_t seq);
void TelemPkt_BuildDebugFrame(DebugFrame96_t *frame, const ControlSystem_t *sys, uint16_t seq);

#endif
