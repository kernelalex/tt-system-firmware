.. _ttzp_fan_control:

P150A Fan Control
#################

P150A firmware supports explicit host fan control through
``TT_SMC_MSG_FAN_CONTROL_V1`` (``0xAB``). The interface changes the minimum fan
request without disabling the firmware thermal curve. The DMC selects the
highest automatic or manual request across the board.

Requests
********

Version 1 accepts ``AUTO`` and ``MANUAL`` modes. Automatic mode requires speed
and lease fields of zero. Manual speed is a percentage from 0 through 100 and
requires a lease from 1,000 through 30,000 ms. The effective speed is always at
least the P150A thermal-curve output, currently 20 percent at low temperature.
Hosts should renew a manual lease before it expires or explicitly restore
automatic mode.

CMFW and DMC enforce the lease independently. CMFW continues sending its
automatic thermal demand while a manual lease is active and refreshes the
effective floor with the remaining lease. This also restores the candidate
after a DMC-only restart. If the host or CMFW stops making progress while DMC
remains operational, DMC removes the manual request at lease expiry and
recomputes the board target. A stalled DMC cannot advance its lease timer;
board watchdog and reset recovery remain responsible for that failure mode.

Application Status
******************

CMFW waits up to 500 ms for a DMC status carrying the matching command token.
The DMC sends a correlated status after attempting to program the PWM. A failed
reduced-speed write triggers one best-effort 100 percent fallback and reports an
I/O error to the host. Timed-out and failed host commands are rolled back to
automatic mode.

Telemetry tags 78 through 81 report capabilities, requested/effective/applied
state, remaining lease time, and PWM faults. Capabilities remain zero until
CMFW receives a valid status from the new DMC implementation. CMFW advertises
status-register support in its ready message and periodic thermal updates, so
mixed firmware bundles neither expose unsupported control nor repeatedly access
an unsupported CMFW register, and DMC-only resets renegotiate automatically.

Compatibility
*************

``TT_SMC_MSG_FORCE_FAN_SPEED`` (``0xAC``) retains its existing wire format and
behavior for compatibility. New host software must use ``0xAB`` and verify the
capability telemetry before exposing fan controls. The legacy command does not
provide lease, thermal-floor, or applied-status guarantees.
