#pragma once
#include <stdbool.h>
#include "common/time.h"
#include "common/streambuf.h"
#include "flight/policy_observation.h"

bool columnShadowReceive(sbuf_t *in, sbuf_t *out, timeUs_t now);
bool columnShadowWeights(sbuf_t *in, sbuf_t *out);
bool columnFeatureFresh(timeUs_t now);
bool columnOutputFresh(timeUs_t now);
void columnPolicyReset(void);
bool columnPolicyBegin(const policyObservation_t *obs, timeUs_t now, bool reference);
bool columnPolicyContinue(float command[4], bool *finished);
void columnPolicyPublish(uint32_t cost);
