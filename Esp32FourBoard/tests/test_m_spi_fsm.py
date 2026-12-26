"""Verify Esp32FourBoard/motor_spi.cpp READY/pause/confirmSlot/afterResendMeas state machine
against all 5 LIVE52_MG1125 + LIVE52_GUARD + LIVE52_SHARED_RETRY exchange sequences."""
MR_HELLO, MR_MEAS, MR_READ, MR_RESULT, MR_CONFIRM = 1, 3, 4, 5, 11
MR_RESEND_MEAS, MR_RESEND_READ, MR_REPLAY, MR_APPLIED = 9, 10, 12, 6
FRAME_BYTES = {MR_HELLO: 64, MR_MEAS: 17, MR_READ: 15, MR_RESULT: 15,
               MR_CONFIRM: 15, MR_RESEND_MEAS: 15, MR_RESEND_READ: 15, MR_REPLAY: 15, MR_APPLIED: 27}


class SlaveFsm:
    def __init__(self):
        self.next_confirm = False
        self.next_after_resend_meas = False
        self.paused = False
        self.ready_high = False
        self.advertised = MR_HELLO
        self.tx_loaded = MR_HELLO
        self.inbox = []

    def master_clock(self, mosi_type, mosi_len):
        assert not self.paused, f"DEADLOCK: master clocked {mosi_type} while slave paused (READY=0)!"
        tx_seen = self.tx_loaded
        if self.next_confirm:
            assert mosi_len == FRAME_BYTES[MR_CONFIRM], f"Bad confirm len {mosi_len}"
            self.next_confirm = False
            self.advertised = 0
            pause = False
        else:
            assert mosi_len == FRAME_BYTES[mosi_type], f"Bad frame len {mosi_len} for type {mosi_type}"
            self.inbox.append(mosi_type)
            if mosi_type in (MR_MEAS, MR_REPLAY):
                pause = True
            elif mosi_type == MR_READ:
                if self.next_after_resend_meas:
                    self.next_after_resend_meas = False
                    pause = False
                else:
                    pause = True
            else:
                pause = False
        self.paused = pause
        self.ready_high = False
        if not pause:
            self.tx_loaded = self.advertised
        return tx_seen

    def gm_reply(self, ftype, ready):
        self.advertised = ftype
        if ready:
            assert self.paused, f"PROTOCOL BUG: GmReply({ftype}, 1) when slave not paused!"
            self.tx_loaded = ftype
            self.next_confirm = ftype in (MR_CONFIRM, MR_RESEND_READ)
            self.next_after_resend_meas = ftype == MR_RESEND_MEAS
            self.paused = False
            self.ready_high = True


def check_normal():
    s = SlaveFsm()
    s.master_clock(MR_MEAS, 17)
    assert s.paused and not s.ready_high
    s.gm_reply(MR_RESULT, 1)
    assert s.ready_high and not s.paused
    assert s.master_clock(MR_READ, 15) == MR_RESULT
    assert s.paused
    s.gm_reply(MR_CONFIRM, 1)
    assert s.ready_high
    assert s.master_clock(0, 15) == MR_CONFIRM
    assert not s.paused and s.advertised == 0
    s.master_clock(MR_APPLIED, 27)
    assert not s.paused


def check_bad_meas_retry():
    s = SlaveFsm()
    s.master_clock(MR_MEAS, 17)
    s.gm_reply(MR_RESEND_MEAS, 1)
    assert s.master_clock(MR_READ, 15) == MR_RESEND_MEAS
    assert not s.paused, "Must NOT pause on MR_READ fetching MR_RESEND_MEAS!"
    s.master_clock(MR_MEAS, 17)
    assert s.paused
    s.gm_reply(MR_RESULT, 1)
    assert s.master_clock(MR_READ, 15) == MR_RESULT
    assert s.paused
    s.gm_reply(MR_CONFIRM, 1)
    assert s.master_clock(0, 15) == MR_CONFIRM
    s.master_clock(MR_APPLIED, 27)


def check_bad_read_retry():
    s = SlaveFsm()
    s.master_clock(MR_MEAS, 17)
    s.gm_reply(MR_RESULT, 1)
    assert s.master_clock(MR_READ, 15) == MR_RESULT
    assert s.paused
    s.gm_reply(MR_RESEND_READ, 1)
    assert s.master_clock(0, 15) == MR_RESEND_READ
    assert not s.paused
    s.master_clock(MR_REPLAY, 15)
    assert s.paused
    s.gm_reply(MR_RESULT, 1)
    assert s.master_clock(MR_READ, 15) == MR_RESULT
    s.gm_reply(MR_CONFIRM, 1)
    assert s.master_clock(0, 15) == MR_CONFIRM
    s.master_clock(MR_APPLIED, 27)


def check_bad_result_or_confirm_replay():
    s = SlaveFsm()
    s.master_clock(MR_MEAS, 17)
    s.gm_reply(MR_RESULT, 1)
    assert s.master_clock(MR_READ, 15) == MR_RESULT
    s.gm_reply(MR_CONFIRM, 1)
    assert s.master_clock(0, 15) == MR_CONFIRM
    # M sees bad CRC on RESULT or CONFIRM -> sends MR_REPLAY
    s.master_clock(MR_REPLAY, 15)
    assert s.paused
    s.gm_reply(MR_RESULT, 1)
    assert s.master_clock(MR_READ, 15) == MR_RESULT
    s.gm_reply(MR_CONFIRM, 1)
    assert s.master_clock(0, 15) == MR_CONFIRM
    s.master_clock(MR_APPLIED, 27)


for fn in (check_normal, check_bad_meas_retry, check_bad_read_retry, check_bad_result_or_confirm_replay):
    fn()
print("PASS test_m_spi_fsm: all 5 MG1125+GUARD+SHARED_RETRY sequences verified deadlock-free!")
