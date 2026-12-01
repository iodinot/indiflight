#include <assert.h>
#include "position_hold.h"

int main(void)
{
    positionHoldState_e state = POSITION_HOLD_IDLE;
    assert(positionHoldStep(&state, false, true, true, true, false) == POSITION_HOLD_NONE);
    assert(positionHoldStep(&state, true, true, true, true, false) == POSITION_HOLD_CAPTURE);
    assert(positionHoldStep(&state, true, true, true, true, false) == POSITION_HOLD_KEEP);
    assert(positionHoldStep(&state, true, true, false, true, false) == POSITION_HOLD_KEEP);
    assert(positionHoldStep(&state, true, true, false, false, false) == POSITION_HOLD_FALLBACK);
    assert(positionHoldStep(&state, true, true, true, true, false) == POSITION_HOLD_FALLBACK);
    assert(positionHoldStep(&state, false, true, true, true, false) == POSITION_HOLD_NONE);
    assert(positionHoldStep(&state, true, true, true, true, false) == POSITION_HOLD_CAPTURE);
    assert(positionHoldStep(&state, true, false, true, true, false) == POSITION_HOLD_NONE);
    assert(positionHoldStep(&state, true, true, true, true, false) == POSITION_HOLD_FALLBACK);
    assert(positionHoldStep(&state, false, true, true, true, false) == POSITION_HOLD_NONE);
    assert(positionHoldStep(&state, true, true, false, false, false) == POSITION_HOLD_FALLBACK);
    assert(positionHoldStep(&state, true, true, true, true, false) == POSITION_HOLD_FALLBACK);
    assert(positionHoldStep(&state, false, true, false, false, true) == POSITION_HOLD_NONE);
    assert(positionHoldStep(&state, true, true, false, false, true) == POSITION_HOLD_FALLBACK);
    assert(positionHoldStep(&state, false, true, false, false, true) == POSITION_HOLD_NONE);
    assert(positionHoldStep(&state, true, true, true, true, true) == POSITION_HOLD_CAPTURE);
    assert(positionHoldStep(&state, true, true, false, false, true) == POSITION_HOLD_KEEP_HEIGHT);
    assert(positionHoldStep(&state, true, true, true, true, true) == POSITION_HOLD_KEEP_HEIGHT);
    assert(positionHoldStep(&state, true, true, false, false, false) == POSITION_HOLD_FALLBACK);
    assert(positionHoldStep(&state, true, true, true, true, true) == POSITION_HOLD_FALLBACK);
    return 0;
}
