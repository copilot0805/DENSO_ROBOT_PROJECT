"""Test lớp bọc servo bằng một servo ST3215 giả trên cổng nối tiếp giả (chạy SDK Waveshare thật ở giữa)."""
import pytest
import serial

from rc5_gripper.servo_backend import ServoError, St3215Backend


class FakeServoSerial:
    """Mô phỏng giao thức STS: PING, READ, WRITE. Bộ nhớ servo là dict địa chỉ -> byte."""
    respond = True
    mem = {}
    err = 0          # byte lỗi servo gửi kèm mọi gói trả lời

    def __init__(self, *args, **kwargs):
        self._rx = bytearray()
        FakeServoSerial.log = []

    def reset_input_buffer(self): self._rx.clear()
    def flush(self): pass
    def close(self): pass

    @property
    def in_waiting(self): return len(self._rx)

    def read(self, n):
        out = bytes(self._rx[:n]); del self._rx[:n]; return out

    def write(self, data):
        p = bytes(bytearray(data))
        assert p[0] == 0xFF and p[1] == 0xFF
        assert (~sum(p[2:-1]) & 0xFF) == p[-1], 'checksum sai'
        sid, length, inst = p[2], p[3], p[4]
        params = list(p[5:-1])
        FakeServoSerial.log.append((inst, params))
        if FakeServoSerial.respond:
            if inst == 1:
                self._status(sid, [])
            elif inst == 2:
                addr, n = params
                self._status(sid, [FakeServoSerial.mem.get(addr + i, 0) for i in range(n)])
            elif inst == 3:
                addr, data = params[0], params[1:]
                for i, b in enumerate(data):
                    FakeServoSerial.mem[addr + i] = b
                self._status(sid, [])
        return len(p)

    def _status(self, sid, params):
        body = [sid, len(params) + 2, FakeServoSerial.err] + params
        self._rx += bytes([0xFF, 0xFF] + body + [~sum(body) & 0xFF])


@pytest.fixture
def fake(monkeypatch):
    monkeypatch.setattr(serial, 'Serial', FakeServoSerial)
    FakeServoSerial.respond = True
    FakeServoSerial.err = 0
    m = {3: 0x09, 4: 0x03}                        # model number (ST3215)
    # 56..70: vị trí 2048, tốc độ -100, tải -50, 7.4 V, 33 °C, moving=1, dòng 120
    for i, b in enumerate([0x00, 0x08, 0x64, 0x80, 0x32, 0x04, 74, 33, 0, 0, 1, 0, 0, 120, 0]):
        m[56 + i] = b
    FakeServoSerial.mem = m
    return FakeServoSerial


def test_open_and_read_state(fake):
    be = St3215Backend('/dev/fake', 1000000, 1)
    be.open()
    st = be.read_state()
    assert st.ticks == 2048
    assert st.speed == -100
    assert st.load == -50
    assert st.voltage == pytest.approx(7.4)
    assert st.temperature == 33
    assert st.moving == 1
    assert st.current == 120
    be.close()


def test_write_pos_layout(fake):
    be = St3215Backend('/dev/fake', 1000000, 1)
    be.open()
    assert be.write_pos(3000, 2400, 50)
    inst, params = fake.log[-1]
    assert inst == 3 and params[0] == 41                      # ghi từ địa chỉ ACC
    acc, pl, ph, _, _, sl, sh = params[1:]
    assert acc == 50 and pl | (ph << 8) == 3000 and sl | (sh << 8) == 2400


def test_torque(fake):
    be = St3215Backend('/dev/fake', 1000000, 1)
    be.open()
    assert be.torque(False)
    assert fake.mem[40] == 0
    assert be.torque(True)
    assert fake.mem[40] == 1


def test_open_fails_when_servo_silent(fake):
    fake.respond = False
    be = St3215Backend('/dev/fake', 1000000, 1)
    with pytest.raises(ServoError):
        be.open()


def test_overload_error_byte_does_not_block_commands(fake):
    """Servo đang báo quá tải: lệnh ghi vẫn tới servo, lỗi được báo ra chứ không làm lệnh thất bại."""
    be = St3215Backend('/dev/fake', 1000000, 1)
    be.open()
    fake.err = 32
    assert be.read_state().error == 32
    assert be.write_pos(500, 2400, 50)
    assert be.last_error == 32
    assert fake.mem[42] | (fake.mem[43] << 8) == 500
    assert be.recover()
    assert fake.mem[40] == 1
    assert [p[0] for i, p in fake.log[-2:]] == [40, 40]     # tắt rồi bật lực giữ


def test_serial_exception_does_not_kill_and_recovers(fake, monkeypatch):
    """pyserial ném lỗi giữa chừng ('multiple access on port'): trả None, lần đọc sau vẫn chạy."""
    be = St3215Backend('/dev/fake', 1000000, 1)
    be.open()
    real_read = FakeServoSerial.read

    def boom(self, n):
        raise serial.SerialException('device reports readiness to read but returned no data')
    monkeypatch.setattr(FakeServoSerial, 'read', boom)
    assert be.read_state() is None
    assert not be.write_pos(500, 2400, 50)
    assert 'readiness' in str(be.last_exception)
    monkeypatch.setattr(FakeServoSerial, 'read', real_read)
    assert be.read_state().ticks == 2048          # không kẹt cờ 'port busy' của SDK


def test_second_program_cannot_open_same_port():
    import os
    from rc5_gripper.servo_backend import _lock_exclusive
    master, slave = os.openpty()
    name = os.ttyname(slave)
    a = serial.Serial(name, timeout=0)
    b = serial.Serial(name, timeout=0)
    _lock_exclusive(a, name)
    with pytest.raises(ServoError, match='chương trình khác'):
        _lock_exclusive(b, name)
    a.close(); b.close(); os.close(master); os.close(slave)


def test_calibrate_middle_writes_unlock_128_lock(fake):
    be = St3215Backend('/dev/fake', 1000000, 1)
    be.open()
    n = len(fake.log)
    assert be.calibrate_middle()
    writes = [(p[0], p[1]) for inst, p in fake.log[n:] if inst == 3]
    assert writes == [(55, 0), (40, 128), (55, 1)]
