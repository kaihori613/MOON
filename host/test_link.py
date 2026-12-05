"""controller_v1's framed status block parses into the same dict as Rev B's line."""

from link import parse_status_block


def _block(state="IDLE", pos="1.234", target="2.000", duty="0", enc="[OK]",
           kill="Clear"):
    return [
        "----------------- SYSTEM STATUS -----------------",
        f" Mode/State : {state}",
        f" Position   : {pos} deg",
        f" Target     : {target} deg",
        f" Motor Duty : {duty} / 255 PWM",
        f" Encoder    : Raw 2048 (Zero: 2000) {enc}",
        f" Kill Switch: {kill}",
        " Controller : Serial Command",
        "-------------------------------------------------",
    ]


def test_idle_block():
    st = parse_status_block(_block())
    assert st["state"] == "IDLE"
    assert st["unit"] == "deg"
    assert st["pos"] == 1.234 and st["target"] == 2.0
    assert st["encoder_ok"] is True
    assert st["fault"] is None
    assert st["kill"] is False


def test_negative_position_and_signed_duty():
    st = parse_status_block(_block(state="MOVING", pos="-3.500", target="-4.000",
                                   duty="-120"))
    assert st["state"] == "MOVING"
    assert st["pos"] == -3.5 and st["target"] == -4.0
    assert st["duty"] == -120


def test_fault_is_named():
    st = parse_status_block(_block(state="FAULT [FAULT: stall]"))
    assert st["state"] == "FAULT"
    assert st["fault"] == "stall"


def test_encoder_error_and_kill():
    st = parse_status_block(_block(enc="[ERROR]", kill="THROWN (ACTIVE)"))
    assert st["encoder_ok"] is False
    assert st["kill"] is True


class _FakeSerial:
    """Replays lines the way pyserial's readline() returns them."""

    def __init__(self, lines):
        self.lines = [l.encode() + b"\r\n" for l in lines]
        self.written = []

    def readline(self):
        return self.lines.pop(0) if self.lines else b""

    def write(self, data):
        self.written.append(data)

    def flush(self):
        pass


def test_status_reads_the_block_past_telemetry():
    from link import ActuatorLink
    link = ActuatorLink("FAKE")
    link._ser = _FakeSerial(["MOVING  pos 1.100  tgt 2.000  duty 90", ""]
                            + _block(state="MOVING", duty="90"))
    st = link.status()
    assert link._ser.written == [b"s\n"]
    assert st["state"] == "MOVING" and st["duty"] == 90 and st["unit"] == "deg"
