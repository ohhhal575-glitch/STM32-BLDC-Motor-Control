#ifndef SPEED_CAPTURE_H
#define SPEED_CAPTURE_H

#include <stdint.h>

/* Software limits, not measured limits of the BLD-300B. */
#ifndef SPEED_TIMEOUT_MS
#define SPEED_TIMEOUT_MS       1000U
#endif
#define SPEED_REPORT_MS        500U
#define SPEED_TIMER_HZ         1000000UL
#define SPEED_MIN_PERIOD_TICKS 100U

#if (SPEED_TIMEOUT_MS == 0U) || (SPEED_TIMEOUT_MS > 60000U)
#error SPEED_TIMEOUT_MS_must_be_between_1_and_60000
#endif

enum { SPEED_WAITING, SPEED_NORMAL, SPEED_TIMEOUT, SPEED_ANOMALY };

typedef struct
{
  uint64_t lastTicks;
  uint64_t periodTicks;
  uint32_t lastPulseMs;
  uint8_t haveEdge;
  uint8_t validPeriod;
  uint8_t status;
  uint32_t errors;
  uint32_t sequence;
} SpeedCaptureState;

/* epoch is the overflow count in ticks at the time CNT was sampled.
 * Capture service latency MUST be less than one hardware timer period. */
static __inline uint64_t Speed_ExtendCapture(uint64_t epoch, uint32_t period,
                                    uint32_t captured, uint32_t counter)
{
  if (captured > counter)
  {
    if (epoch < period)
    {
      return 0U;
    }
    epoch -= period;
  }
  return epoch + captured;
}

static __inline void Speed_Reset(volatile SpeedCaptureState *state)
{
  state->lastTicks = 0U;
  state->periodTicks = 0U;
  state->lastPulseMs = 0U;
  state->haveEdge = 0U;
  state->validPeriod = 0U;
  state->status = SPEED_WAITING;
  state->errors = state->sequence = 0U;
}

static __inline void Speed_Invalidate(volatile SpeedCaptureState *state)
{
  state->haveEdge = state->validPeriod = 0U;
  state->status = SPEED_ANOMALY;
  state->errors++;
}
static __inline void Speed_CheckTimeout(volatile SpeedCaptureState *state, uint32_t now)
{
  if (state->haveEdge && ((uint32_t)(now-state->lastPulseMs) >= SPEED_TIMEOUT_MS)) {
    state->haveEdge = state->validPeriod = 0U;
    state->status = SPEED_TIMEOUT;
  }
}

/* ISR path: integer comparisons and subtraction only, no division/formatting. */
static __inline void Speed_OnEdge(volatile SpeedCaptureState *state,
                         uint64_t timestamp, uint32_t nowMs)
{
  uint64_t delta;

  if (state->haveEdge == 0U)
  {
    state->lastTicks = timestamp;
    state->lastPulseMs = nowMs;
    state->haveEdge = 1U;
    if (state->status != SPEED_ANOMALY) { state->status = SPEED_WAITING; }
    state->validPeriod = 0U;
    return;
  }
  if (timestamp <= state->lastTicks)
  {
    Speed_Invalidate(state);
    return;
  }
  delta = timestamp - state->lastTicks;
  state->lastTicks = timestamp;
  if (delta < SPEED_MIN_PERIOD_TICKS)
  {
    Speed_Invalidate(state);
    return;
  }
  state->lastPulseMs = nowMs;
  if (delta > ((uint64_t)SPEED_TIMEOUT_MS * 1000U))
  {
    /* First edge after a stop: use it only as the new reference. */
    state->status = SPEED_WAITING;
    state->validPeriod = 0U;
    return;
  }
  state->periodTicks = delta;
  state->validPeriod = 1U;
  state->status = SPEED_NORMAL;
  state->sequence++;
}

/* Foreground only. Result is hundredths of a hertz, rounded to nearest. */
static __inline uint32_t Speed_FrequencyCentiHz(const SpeedCaptureState *state,
                                      uint32_t nowMs)
{
  if ((state->validPeriod == 0U) ||
      (state->periodTicks < SPEED_MIN_PERIOD_TICKS) ||
      ((uint32_t)(nowMs - state->lastPulseMs) >= SPEED_TIMEOUT_MS))
  {
    return 0U;
  }
  return (uint32_t)(((uint64_t)SPEED_TIMER_HZ * 100U +
                    state->periodTicks / 2U) / state->periodTicks);
}

#endif
