-SM-001: The payload software shall control the mission with a state machine that has five states: PRELAUNCH, LAUNCHED, APOGEE, UNREEF and LAND.
-SM-002: When the payload software starts, the state machine shall enter the PRELAUNCH state.
-SM-003: When the measured acceleration, altitude and vertical velocity meet the launch conditions, the state machine shall change from PRELAUNCH to LAUNCHED.
-SM-004: When the payload reaches apogee, the state machine shall change to APOGEE.
-SM-005: When the state machine is in APOGEE and the software detects payload separation, the software shall send the deploy signal to the retention mechanism.
-SM-006: When the state machine is in APOGEE and the software detects payload separation, the software shall start the tracking function (Search Mode).
-SM-007: When the estimated altitude falls to 1,000 ft minus a margin n, the state machine shall change to UNREEF.
-SM-008: When the state machine enters UNREEF, the software shall command the unreefing mechanism to cut the reefing line.
-SM-009: The software shall set the margin n from the relative descent paths of the rocket and payload and the response time of the unreefing mechanism.
-SM-010: When the software detects touchdown, the state machine shall change to LAND.
-SM-011: While the state machine is in LAND, the software shall stop gimbal operations, save the recorded footage, and disable all processes that are not necessary.
-SM-012: While the state machine is in LAND, the software shall keep the GPS active for recovery.
-SM-013: The state machine shall apply each transition condition only after the condition stays true for a set number of iterations.
-SM-014: If a transition condition stops being true before it reaches the set number of iterations, then the state machine shall not change state.
-SM-015: The software shall set the transition thresholds and iteration counts from RocketPy simulations and Software-in-the-Loop (SIL) testing.
-SM-016: When the supply voltage falls below the set threshold, the software shall stop gimbal operations, save the recorded footage, and disable all processes that are not necessary.
-SM-017: The software shall monitor the supply voltage through the analogue-to-digital converter (ADC).

## Suggested provisional threshold defaults

These are starting values for implementation and are not flight-certified. SM-015 requires validation and adjustment using RocketPy simulations and Software-in-the-Loop testing. Confirmation counts are calls to `StateMachine.update()`; calibrate them for the actual update frequency.

-SM-018: The launch condition shall require acceleration magnitude of at least 15 m/s², altitude gain of at least 5 m from startup, and upward velocity of at least 5 m/s for 10 consecutive updates.
-SM-019: Apogee shall require downward velocity of at least 1 m/s and altitude at least 2 m below the detected peak for 10 consecutive updates.
-SM-020: Payload separation shall be confirmed for 3 consecutive updates before deployment and tracking actions run.
-SM-021: Unreefing shall begin at or below 900 ft (274.32 m), corresponding to a provisional 100 ft margin below 1,000 ft, for 10 consecutive updates.
-SM-022: Touchdown shall require absolute vertical velocity no greater than 0.5 m/s, acceleration magnitude between 8.5 and 11.2 m/s², and altitude variation no greater than 1 m over 5 updates, with the conditions held for 20 consecutive updates.
-SM-023: Low voltage shall be confirmed below 6.0 V for 5 consecutive updates.
-SM-024: Sensor values used by the state machine shall use an EMA alpha of 0.2.