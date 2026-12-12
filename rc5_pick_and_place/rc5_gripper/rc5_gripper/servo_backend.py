"""Lớp bọc SDK Waveshare cho một servo ST3215. Chỉ lớp này chạm vào cổng nối tiếp.

Node chỉ dùng các hàm: open, close, write_pos, read_state, torque. Nhờ vậy test được bằng servo giả.
"""
from collections import namedtuple

ServoState = namedtuple('ServoState', 'ticks speed load voltage temperature moving current error',
                        defaults=(0,))  # error: byte lỗi servo gửi kèm gói trả lời (0 = bình thường)

# bản đồ bộ nhớ ST3215 (xem STservo_sdk/sts.py)
_ADDR_TORQUE_ENABLE = 40
_ADDR_PRESENT = 56      # 56..70: vị trí, tốc độ, tải, điện áp, nhiệt độ, ..., moving (66), ..., dòng (69-70)
_LEN_PRESENT = 15


class ServoError(RuntimeError):
    pass


def _lock_exclusive(ser, port):
    """Khoá cổng để chương trình thứ hai (probe, gripper.launch, code kẹp cũ dùng khoá) không mở chung.

    Hai chương trình cùng hỏi servo trên một bus thì gói trả lời bị xen nhau: đọc ra vị trí rác
    và pyserial báo 'multiple access on port'.
    """
    try:
        import fcntl
        fd = ser.fileno()
    except (ImportError, AttributeError, ValueError):
        return  # cổng giả trong test, hoặc hệ không có fcntl
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        raise ServoError('Cổng %s đang bị chương trình khác dùng. Tắt probe / gripper.launch / code kẹp cũ '
                         'rồi chạy lại (xem: fuser -v %s)' % (port, port))


class St3215Backend:
    def __init__(self, port, baudrate=1000000, servo_id=1):
        self.port = port
        self.baudrate = baudrate
        self.servo_id = servo_id
        self._ph = None
        self._pk = None
        self.last_error = 0   # byte lỗi servo trả về ở lần ghi/đọc gần nhất
        self.last_exception = None

    def open(self):
        try:
            from rc5_gripper.STservo_sdk import PortHandler, sts
        except ImportError as e:  # thiếu pyserial
            raise ServoError('Không nạp được SDK servo (%s). Cài: sudo apt install python3-serial' % e)
        self._ph = PortHandler(self.port)
        try:
            ok = self._ph.setBaudRate(self.baudrate)   # mở cổng một lần với đúng baudrate
        except Exception as e:  # serial.SerialException
            raise ServoError('Không mở được %s: %s' % (self.port, e))
        if not ok:
            raise ServoError('Không mở được %s @%d' % (self.port, self.baudrate))
        try:
            _lock_exclusive(self._ph.ser, self.port)
        except ServoError:
            self.close()
            raise
        self._pk = sts(self._ph)
        # kiểm tra có servo trả lời
        _model, result, _err = self._pk.ping(self.servo_id)
        if result != 0:
            raise ServoError('Servo ID %d không trả lời trên %s (%s)'
                             % (self.servo_id, self.port, self._pk.getTxRxResult(result)))

    def close(self):
        if self._ph is not None:
            try:
                self._ph.closePort()
            except Exception:
                pass
            self._ph = None

    def write_pos(self, ticks, speed, acc):
        """Ra lệnh tới vị trí `ticks`. Trả về True nếu gói lệnh tới servo và servo trả lời.

        Byte lỗi servo (quá tải, quá nhiệt...) không làm lệnh thất bại; nó được lưu ở self.last_error.
        """
        try:
            result, error = self._pk.WritePosEx(self.servo_id, int(ticks), int(speed), int(acc))
        except Exception as e:
            return self._io_failed(e, False)
        if result == 0:
            self.last_error = error
        return result == 0

    def read_state(self):
        """Đọc vị trí, tải, ... trong một gói. Trả về ServoState hoặc None nếu lỗi truyền thông."""
        try:
            data, result, err = self._pk.readTxRx(self.servo_id, _ADDR_PRESENT, _LEN_PRESENT)
        except Exception as e:
            return self._io_failed(e, None)
        if result != 0 or len(data) < _LEN_PRESENT:
            return None
        self.last_error = err
        w = lambda i: data[i] | (data[i + 1] << 8)
        sgn = self._pk.sts_tohost
        return ServoState(
            ticks=sgn(w(0), 15),
            speed=sgn(w(2), 15),
            load=sgn(w(4), 10),
            voltage=data[6] * 0.1,
            temperature=data[7],
            moving=data[10],
            current=w(13),
            error=err,
        )

    def torque(self, enable):
        try:
            result, error = self._pk.write1ByteTxRx(self.servo_id, _ADDR_TORQUE_ENABLE, 1 if enable else 0)
        except Exception as e:
            return self._io_failed(e, False)
        if result == 0:
            self.last_error = error
        return result == 0

    def recover(self):
        """Tắt rồi bật lại lực giữ, cách thường dùng để servo thoát trạng thái bảo vệ (quá tải...)."""
        import time
        ok = self.torque(False)
        time.sleep(0.05)
        return self.torque(True) and ok

    def _io_failed(self, exc, ret):
        """Lỗi cổng (USB chập chờn, chương trình khác chen vào): ghi lại, dọn bộ đệm, không làm node chết."""
        self.last_exception = exc
        if self._ph is not None:
            self._ph.is_using = False      # SDK không tự trả cờ này khi có ngoại lệ -> mọi lệnh sau sẽ 'port busy'
            try:
                self._ph.ser.reset_input_buffer()
            except Exception:
                pass
        return ret

    def reopen(self):
        """Đóng rồi mở lại cổng (sau khi USB tuột/attach lại). Ném ServoError nếu chưa mở được."""
        self.close()
        self.open()

    def calibrate_middle(self):
        """Đặt vị trí hiện tại của servo thành 2048 và lưu vào EEPROM (địa chỉ 40 ghi 128).

        Dùng khi hành trình kẹp vắt qua mốc 0/4095: servo chế độ vị trí chỉ đi thẳng trong 0..4095,
        nên một lệnh cắt qua mốc đó sẽ quay ngược chiều và ép vào chặn cơ khí.
        Mở khoá EEPROM (55 = 0) trước để giá trị còn sau khi tắt nguồn, rồi khoá lại (55 = 1).
        Trả về True nếu cả ba lệnh ghi tới servo.
        """
        import time
        try:
            r1, _ = self._pk.unLockEprom(self.servo_id)
            r2, _ = self._pk.write1ByteTxRx(self.servo_id, _ADDR_TORQUE_ENABLE, 128)
            time.sleep(0.1)
            r3, _ = self._pk.LockEprom(self.servo_id)
        except Exception as e:
            return self._io_failed(e, False)
        return r1 == 0 and r2 == 0 and r3 == 0
