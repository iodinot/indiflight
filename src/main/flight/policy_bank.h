#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "common/streambuf.h"

enum { POLICY_POINT = 1, POLICY_COLUMN = 2, POINT_BYTES = 259568, REFERENCE_BYTES = 2352, COLUMN_BYTES = 244672, COLUMN_DIRECT_BYTES = 131552 };
bool policyBankCommand(sbuf_t *in, sbuf_t *out, bool armed);
bool policyBankColumnManaged(void);
bool policyBankPointReady(void);
bool policyBankColumnDirect(void);
unsigned policyBankRoute(void);
extern float columnReference[4];
uint32_t policyBankColumnModel(void);
void policyShadowBankReset(void);
void columnShadowBankReset(void);
uint8_t *columnBankData(void);
void columnLegacyReset(void);
extern bool pointBankActive;
extern float pointBankWeights[POINT_BYTES / 4];
extern float pointBankReferences[REFERENCE_BYTES / 4];

