#ifndef DRIVERS_RF24_TELEM_VARS_H_
#define DRIVERS_RF24_TELEM_VARS_H_

#include <stdint.h>

/* ============================================================
 *              VARIABLE SETS (telem_vars.def)
 * ============================================================ */
#define TV_TYPE_F32           0U
#define TV_TYPE_I16           1U
#define TV_TYPE_U16           2U
#define TV_TYPE_U8            3U
#define TV_TYPE_U32           4U

#define TV_MAX_SETS           8U
#define TV_SET_MAX_VARS       16U
#define TV_SET_ID_BASE        0x40U
#define TV_REC_MAX            29U

#define TV_SET_FLAG_T01       0x01U
#define TV_SET_FLAG_ON_CHANGE 0x02U

#define TV_OP_CLEAR           1U
#define TV_OP_SET             2U
#define TV_OP_ADD             3U
#define TV_OP_COMMIT          4U
#define TV_OP_DEFAULT         5U

#define TV_SET_IDS_PER_CMD    12U
#define TV_ADD_IDS_PER_CMD    14U

void     TelemVars_Init(void);
uint8_t  TelemVars_ApplyDefaults(void);
uint16_t TelemVars_Count(void);
uint16_t TelemVars_DefCrc(void);
uint16_t TelemVars_CfgCrc(void);
uint16_t TelemVars_Deferred(void);
uint8_t  TelemVars_NumSets(void);

uint8_t  TelemVars_Command(const int16_t *vals, uint8_t n_vals);
void     TelemVars_Pack(uint8_t *const data[], uint8_t used[], uint8_t n_containers, uint8_t cap, uint32_t now01);

#endif
