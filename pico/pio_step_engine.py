"""Optional RP2350/RP2040 PIO STEP burst generator (experimental on hardware).

One state machine per stepper axis, on SM IDs 0..3. Each burst is bounded and
its completion is acknowledged through the RX FIFO. The CPU may pause without
stretching an individual pulse, but it MUST service each motor to start further
bursts. Never treat the acknowledged step count as verified shaft position.

Wiring is unchanged: the PIO takes ownership of the configured STEP GPIO and
Python controls the corresponding DIR GPIO. Firmware uses 1 MHz PIO cycles;
loop overhead adds a few cycles to each nominal high/low period.

PIO is NOT a hardware emergency stop. A burst in progress can produce pulses
while Python is blocked. Limit burst duration and provide physical power cut.
"""
from machine import Pin
import rp2
from joint_config import PIO_CLOCK_HZ, PIO_STATE_MACHINE_IDS


@rp2.asm_pio(set_init=rp2.PIO.OUT_LOW)
def _pulse_burst():
    wrap_target()
    pull(block)             # count minus 1
    mov(x, osr)
    pull(block)             # desired half-period in 1 MHz clock cycles, minus overhead
    mov(isr, osr)
    label("pulse")
    mov(y, isr)
    set(pins, 1)
    label("high")
    jmp(y_dec, "high")
    mov(y, isr)
    set(pins, 0)
    label("low")
    jmp(y_dec, "low")
    jmp(x_dec, "pulse")
    push(block)             # exactly one acknowledgement for whole burst
    wrap()


class PioStepEngine:
    def __init__(self, joint_name, step_gpio):
        self.sm_id = PIO_STATE_MACHINE_IDS[joint_name]
        self.step_gpio = step_gpio
        self.sm = None
        self.pending = False
        self.restart()

    def restart(self):
        # After STOP, this re-claims GPIO from SIO and reinitializes the SM.
        self.sm = rp2.StateMachine(self.sm_id, _pulse_burst,
                                   freq=PIO_CLOCK_HZ,
                                   set_base=Pin(self.step_gpio))
        self.sm.active(1)
        self.pending = False

    def queue(self, pulses, half_period_us):
        if self.pending:
            raise RuntimeError("PIO burst already running")
        if not 1 <= pulses <= 65535:
            raise ValueError("PIO burst count out of range")
        # At 1 MHz, one PIO cycle is 1 us. Allow for instruction overhead.
        # A slightly longer HIGH/LOW than requested is preferable to a pulse
        # shorter than the driver's specified minimum (still must verify).
        delay = max(1, int(half_period_us * PIO_CLOCK_HZ / 1_000_000) - 3)
        # Two FIFO words; the PIO waits on pull() between bursts.
        self.sm.put(int(pulses) - 1)
        self.sm.put(delay)
        self.pending = True

    def poll_finished(self):
        if not self.pending or self.sm.rx_fifo() == 0:
            return False
        self.sm.get()  # PIO completion acknowledgment, non-blocking after rx_fifo
        self.pending = False
        return True

    def abort(self):
        if self.sm is not None:
            self.sm.active(0)
        # Restore SIO output-low for a best-effort low STEP state after STOP.
        # Physical driver power cutoff remains necessary.
        Pin(self.step_gpio, Pin.OUT, value=0)
        self.pending = False
