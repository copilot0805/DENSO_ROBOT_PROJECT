#!/usr/bin/env python3
"""Bảng dạy RC5 (cửa sổ Qt), bố cục theo bảng MoveIt-Servo / Joint Rotate của luận văn denso_arm_metaquest.

Cần đang chạy real.launch.py (robot thật: hw:=true ... gripper:=st3215; robot ảo: không có hw):
    ros2 run rc5_teach panel demo          # chương trình ~/rc5_programs/demo.yaml (tạo mới nếu chưa có)

Nút − / +:  NHẤN NHANH = dời một bước (ô "Bước"), GIỮ = chạy liên tục tới khi thả (tốc độ ở thanh "Tốc độ").
Ảo:   chỉ robot bóng màu xanh trong RViz (lớp "Robot bóng (dạy)") di chuyển; kéo được thanh trượt từng khớp.
Thật: robot thật chạy theo; robot bóng màu cam hiện đích đang tới.
Phím (giữ được): Q/A J1, W/S J2, E/D J3, R/F J4, T/G J5, Y/H J6, ←/→ X, ↑/↓ Y, PgUp/PgDn Z, ,/. xoay;
Space = DỪNG.
"""
import glob
import math
import os
import queue
import re
import sys
import threading
import time

try:
    from python_qt_binding.QtCore import QEvent, QObject, Qt, QTimer
    from python_qt_binding.QtWidgets import (QAbstractSpinBox, QApplication, QButtonGroup, QComboBox,
                                             QDoubleSpinBox, QGridLayout, QGroupBox, QHBoxLayout, QLabel,
                                             QLineEdit, QListWidget, QMessageBox, QPlainTextEdit, QPushButton,
                                             QSlider, QSpinBox, QTabWidget, QVBoxLayout, QWidget)
except ImportError:  # chạy ngoài ROS (test)
    from PyQt5.QtCore import QEvent, QObject, Qt, QTimer
    from PyQt5.QtWidgets import (QAbstractSpinBox, QApplication, QButtonGroup, QComboBox, QDoubleSpinBox,
                                 QGridLayout, QGroupBox, QHBoxLayout, QLabel, QLineEdit, QListWidget, QMessageBox,
                                 QPlainTextEdit, QPushButton, QSlider, QSpinBox, QTabWidget, QVBoxLayout, QWidget)

from rc5_pick.geometry import matrix_from_quat, yaw_of
from rc5_teach import program as P
from rc5_teach.teach_core import TeachController, TeachError, tilt_deg

ARM = ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6']
GRIPPER_JOINT = 'gripper_gear_right_joint'
HOLD_S = 0.3            # giữ lâu hơn thế này thì chuyển sang chạy liên tục

KEYMAP = {
    Qt.Key_Q: ('joint', 0, +1), Qt.Key_A: ('joint', 0, -1),
    Qt.Key_W: ('joint', 1, +1), Qt.Key_S: ('joint', 1, -1),
    Qt.Key_E: ('joint', 2, +1), Qt.Key_D: ('joint', 2, -1),
    Qt.Key_R: ('joint', 3, +1), Qt.Key_F: ('joint', 3, -1),
    Qt.Key_T: ('joint', 4, +1), Qt.Key_G: ('joint', 4, -1),
    Qt.Key_Y: ('joint', 5, +1), Qt.Key_H: ('joint', 5, -1),
    Qt.Key_Right: ('cart', 0, +1), Qt.Key_Left: ('cart', 0, -1),
    Qt.Key_Up: ('cart', 1, +1), Qt.Key_Down: ('cart', 1, -1),
    Qt.Key_PageUp: ('cart', 2, +1), Qt.Key_PageDown: ('cart', 2, -1),
    Qt.Key_Period: ('cart', 3, +1), Qt.Key_Comma: ('cart', 3, -1),
}

STYLE = """
QPushButton { padding: 5px 8px; }
QPushButton#jog { font-size: 18px; font-weight: bold; min-width: 46px; min-height: 30px; }
QPushButton#jog:pressed { background: #ffd54f; }
QPushButton#mode { font-size: 14px; font-weight: bold; padding: 9px 14px; }
QPushButton#mode:checked[kind="virtual"] { background: #1e88e5; color: white; }
QPushButton#mode:checked[kind="real"] { background: #ef6c00; color: white; }
QPushButton#stop { background: #c62828; color: white; font-size: 15px; font-weight: bold; padding: 9px 18px; }
QPushButton#add { text-align: left; }
QLabel#value { font-family: monospace; font-size: 17px; font-weight: bold; min-width: 82px; }
QLabel#other { color: #888; font-family: monospace; }
QLabel#tcp { font-family: monospace; font-size: 14px; }
"""


class JogWorker(threading.Thread):
    """Luồng riêng xử lý nhấn/giữ/thả nút jog (gọi TeachController, có thể chờ dịch vụ ROS)."""

    def __init__(self, panel):
        super().__init__(daemon=True)
        self.p = panel
        self.ctrl = panel.ctrl
        self.q = queue.Queue()
        self.alive = True
        self.hold = None          # (key, t_press, nguồn)
        self.jogging = False
        self.ignored = set()      # nút bị bỏ qua lúc nhấn (đang bận): bỏ qua luôn lúc thả

    def press(self, key, src=None):
        self.q.put(('press', key, src))

    def release(self, key=None):
        self.q.put(('release', key, None))

    def stop_all(self):
        self.q.put(('stop', None, None))

    def _end_hold(self):
        if self.jogging:
            self.ctrl.jog_end()
        self.hold, self.jogging = None, False
        self.p.busy.clear()

    def _on_event(self, ev):
        kind, key, src = ev
        if kind == 'press':
            if self.hold is not None:
                return
            if self.p.busy.is_set():
                self.ignored.add(key)
                self.p.logq.put('Đang bận, chờ thao tác trước xong')
                return
            self.p.busy.set()
            self.hold = (key, time.monotonic(), src)
        elif kind == 'release':
            if key in self.ignored:
                self.ignored.discard(key)
                return
            if self.hold is None or (key is not None and key != self.hold[0]):
                return
            if not self.jogging:          # nhả nhanh: một bước
                k = self.hold[0]
                try:
                    self.ctrl.step(k[0], k[1], k[2], self.p.step_size())
                except TeachError as e:
                    self.p.logq.put('LỖI: %s' % e)
                except Exception as e:  # không để luồng chết
                    self.p.logq.put('LỖI (%s): %s' % (type(e).__name__, e))
            self._end_hold()
        elif kind == 'stop':
            self.ignored.clear()
            if self.hold is not None:
                self._end_hold()

    def run(self):
        t_last = time.monotonic()
        while self.alive:
            try:
                ev = self.q.get(timeout=0.05 if self.hold else 0.2)
            except queue.Empty:
                ev = None
            try:
                if ev is not None:
                    self._on_event(ev)
                now = time.monotonic()
                if self.hold is not None and not self.jogging and now - self.hold[1] >= HOLD_S:
                    k = self.hold[0]
                    self.ctrl.jog_begin(k[0], k[1], k[2])
                    self.jogging = True
                    t_last = now
                elif self.jogging:
                    self.ctrl.jog_tick(now - t_last)
                    t_last = now
            except TeachError as e:
                self.p.logq.put('LỖI: %s' % e)
                if self.hold is not None:
                    self.ignored.add(self.hold[0])
                self._end_hold()
            except Exception as e:
                self.p.logq.put('LỖI (%s): %s' % (type(e).__name__, e))
                if self.hold is not None:
                    self.ignored.add(self.hold[0])
                self._end_hold()


class _KeyFilter(QObject):
    def __init__(self, panel):
        super().__init__(panel)
        self.p = panel

    def eventFilter(self, obj, ev):
        t = ev.type()
        if t not in (QEvent.KeyPress, QEvent.KeyRelease):
            return False
        if not self.p.isActiveWindow() or isinstance(QApplication.focusWidget(), (QLineEdit, QAbstractSpinBox)):
            return False
        if ev.key() == Qt.Key_Space:
            if t == QEvent.KeyPress and not ev.isAutoRepeat():
                self.p._stop()
            return True
        key = KEYMAP.get(ev.key())
        if key is None or ev.modifiers() & (Qt.ControlModifier | Qt.AltModifier):
            return False
        if not ev.isAutoRepeat():
            if t == QEvent.KeyPress:
                self.p.worker.press(key)
            else:
                self.p.worker.release(key)
        return True


class Panel(QWidget):
    def __init__(self, ctrl, enable_robot=None, cancel_motion=None, path=''):
        super().__init__()
        self.ctrl = ctrl
        self.enable_robot = enable_robot or (lambda on: (False, 'không có dịch vụ enable'))
        self.cancel_motion = cancel_motion or (lambda: None)
        self.logq = queue.Queue()
        self.busy = threading.Event()
        self.robot_on = None
        ctrl.log = lambda m: self.logq.put(str(m))
        self.setWindowTitle('Bảng dạy RC5')
        self.setStyleSheet(STYLE)
        self._sliding = False
        self._tcp_q = None
        self._tcp_busy = False
        self._valid_q = None
        self._valid_busy = False
        self._build(path)
        self.worker = JogWorker(self)
        self.worker.start()
        self.keyfilter = _KeyFilter(self)
        app = QApplication.instance()
        if app is not None:
            app.installEventFilter(self.keyfilter)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self._tick)
        self.timer.start(100)
        self._refresh_steps(force=True)
        self._apply_mode_ui()

    # ------------------------------------------------------------------ dựng giao diện
    def _btn(self, text, fn, tip=None, name=None):
        b = QPushButton(text)
        b.clicked.connect(fn)
        if tip:
            b.setToolTip(tip)
        if name:
            b.setObjectName(name)
        return b

    def _hold(self, text, key, tip=None):
        b = QPushButton(text)
        b.setObjectName('jog')
        b.setFocusPolicy(Qt.NoFocus)
        b.pressed.connect(lambda: self.worker.press(key, b))
        b.released.connect(lambda: self.worker.release(key))
        b.setToolTip(tip or 'Nhấn nhanh: một bước. Giữ: chạy liên tục tới khi thả.')
        self.hold_buttons.append(b)
        return b

    def _build(self, path):
        self.hold_buttons = []
        root = QVBoxLayout(self)

        # ---- thanh trên: chế độ, robot thật, DỪNG
        top = QHBoxLayout()
        self.bt_virtual = QPushButton('ẢO · dạy trên mô phỏng')
        self.bt_real = QPushButton('THẬT · robot chạy theo')
        for b, kind in ((self.bt_virtual, 'virtual'), (self.bt_real, 'real')):
            b.setObjectName('mode')
            b.setProperty('kind', kind)
            b.setCheckable(True)
            b.setFocusPolicy(Qt.NoFocus)
            top.addWidget(b)
        self.bt_virtual.setChecked(True)
        self.mode_group = QButtonGroup(self)
        self.mode_group.setExclusive(True)
        self.mode_group.addButton(self.bt_virtual)
        self.mode_group.addButton(self.bt_real)
        self.bt_virtual.clicked.connect(lambda: self._switch_mode('virtual'))
        self.bt_real.clicked.connect(lambda: self._switch_mode('real'))
        top.addSpacing(12)
        self.lb_robot = QLabel('Robot thật: ?')
        top.addWidget(self.lb_robot)
        self.bt_robot = self._btn('Bật', self._toggle_robot, 'Bật/tắt bộ chạy quỹ đạo (lệnh tới robot thật)')
        self.bt_robot.setFocusPolicy(Qt.NoFocus)
        top.addWidget(self.bt_robot)
        top.addStretch(1)
        stop = self._btn('■ DỪNG  (Space)', self._stop, 'Dừng jog / phát lại (dừng khẩn vẫn là E-STOP)', 'stop')
        stop.setFocusPolicy(Qt.NoFocus)
        top.addWidget(stop)
        root.addLayout(top)

        self.lb_info = QLabel('tcp: —')
        self.lb_info.setObjectName('tcp')
        root.addWidget(self.lb_info)

        body = QHBoxLayout()
        root.addLayout(body, 1)

        # ---- trái: điều khiển
        left = QVBoxLayout()
        body.addLayout(left, 3)
        self.tabs = QTabWidget()
        self.tabs.setFocusPolicy(Qt.NoFocus)
        left.addWidget(self.tabs)

        wj = QWidget()
        g = QGridLayout(wj)
        g.setHorizontalSpacing(6)
        self.lb_val, self.lb_other, self.sliders = [], [], []
        for j in range(6):
            g.addWidget(QLabel('<b>J%d</b>' % (j + 1)), j, 0)
            g.addWidget(self._hold('−', ('joint', j, -1)), j, 1)
            v = QLabel('—')
            v.setObjectName('value')
            v.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            g.addWidget(v, j, 2)
            g.addWidget(self._hold('+', ('joint', j, +1)), j, 3)
            lo, hi = math.degrees(self.ctrl.lo[j]), math.degrees(self.ctrl.hi[j])
            g.addWidget(QLabel('%.0f' % lo), j, 4)
            s = QSlider(Qt.Horizontal)
            s.setRange(int(round(lo * 10)), int(round(hi * 10)))
            s.setFocusPolicy(Qt.NoFocus)
            s.setMinimumWidth(150)
            s.setToolTip('Chế độ Ảo: kéo để đặt thẳng góc khớp của robot bóng (như tab Joints của RViz)')
            s.valueChanged.connect(lambda val, j=j: self._on_slider(j, val))
            g.addWidget(s, j, 5)
            g.addWidget(QLabel('%.0f' % hi), j, 6)
            o = QLabel('')
            o.setObjectName('other')
            g.addWidget(o, j, 7)
            self.lb_val.append(v)
            self.sliders.append(s)
            self.lb_other.append(o)
        g.setColumnStretch(5, 1)
        self.tabs.addTab(wj, 'Khớp (J1–J6)')

        wc = QWidget()
        c = QGridLayout(wc)
        c.addWidget(self._hold('Y+  ra trước', ('cart', 1, +1)), 0, 1)
        c.addWidget(self._hold('X−', ('cart', 0, -1), 'sang trái (nhìn từ sau lưng robot)'), 1, 0)
        c.addWidget(self._hold('X+', ('cart', 0, +1), 'sang phải (nhìn từ sau lưng robot)'), 1, 2)
        c.addWidget(self._hold('Y−  về sau', ('cart', 1, -1)), 2, 1)
        c.addWidget(self._hold('Z+  lên', ('cart', 2, +1)), 0, 4)
        c.addWidget(self._hold('Z−  xuống', ('cart', 2, -1)), 2, 4)
        c.addWidget(self._hold('⟲ xoay', ('cart', 3, -1), 'xoay kẹp quanh trục Z (chiều kim đồng hồ nhìn từ trên)'),
                    3, 0)
        c.addWidget(self._hold('xoay ⟳', ('cart', 3, +1), 'xoay kẹp quanh trục Z (ngược kim đồng hồ nhìn từ trên)'),
                    3, 2)
        c.addWidget(self._btn('Kẹp chúc xuống', self._point_down, 'Giữ vị trí, đặt kẹp thẳng đứng hướng xuống'),
                    3, 4)
        c.setColumnMinimumWidth(3, 24)
        hint = QLabel('Trục theo base_link: Y+ là phía trước robot, Z+ hướng lên. Đi thẳng, giữ hướng kẹp.')
        hint.setWordWrap(True)
        c.addWidget(hint, 4, 0, 1, 5)
        self.tabs.addTab(wc, 'Đi thẳng XYZ')

        sp = QGroupBox('Cách jog')
        gs = QGridLayout(sp)
        gs.addWidget(QLabel('Tốc độ khi giữ:'), 0, 0)
        self.sl_speed = QSlider(Qt.Horizontal)
        self.sl_speed.setRange(1, 100)
        self.sl_speed.setValue(int(self.ctrl.speed_pct))
        self.sl_speed.setFocusPolicy(Qt.NoFocus)
        self.sl_speed.valueChanged.connect(self._on_speed)
        gs.addWidget(self.sl_speed, 0, 1)
        self.lb_speed = QLabel()
        gs.addWidget(self.lb_speed, 0, 2)
        gs.addWidget(QLabel('Bước khi nhấn nhanh:'), 1, 0)
        self.cb_step = QComboBox()
        self.cb_step.addItems(['0.1 ° / mm', '0.5 ° / mm', '1 ° / mm', '5 ° / mm', '10 ° / mm'])
        self.cb_step.setCurrentIndex(2)
        self.cb_step.setFocusPolicy(Qt.NoFocus)
        gs.addWidget(self.cb_step, 1, 1)
        keys = QLabel('Phím (giữ được): Q/A J1 · W/S J2 · E/D J3 · R/F J4 · T/G J5 · Y/H J6 · ←/→ X · ↑/↓ Y · '
                      'PgUp/PgDn Z · ,/. xoay · Space dừng')
        keys.setWordWrap(True)
        gs.addWidget(keys, 2, 0, 1, 3)
        gs.setColumnStretch(1, 1)
        self._on_speed(self.sl_speed.value())
        left.addWidget(sp)

        row = QHBoxLayout()
        row.addWidget(QLabel('Kẹp:'))
        row.addWidget(self._btn('Mở', lambda: self._run(self.ctrl.gripper, 'open')))
        row.addWidget(self._btn('Đóng', lambda: self._run(self.ctrl.gripper, 'close')))
        row.addSpacing(16)
        self.bt_copy = self._btn('Bóng ← Thật', lambda: self._run(self.ctrl.copy_real_to_virtual),
                                 'Đặt robot bóng trùng tư thế robot thật')
        self.bt_go_real = self._btn('Thật → Bóng', self._real_to_virtual,
                                    'Cho robot thật chạy (MoveIt) tới tư thế robot bóng')
        row.addWidget(self.bt_copy)
        row.addWidget(self.bt_go_real)
        row.addStretch(1)
        left.addLayout(row)

        # ---- phải: chương trình
        right = QVBoxLayout()
        body.addLayout(right, 2)
        gp = QGroupBox('Chương trình')
        v = QVBoxLayout(gp)
        hp = QHBoxLayout()
        self.cb_prog = QComboBox()
        self.cb_prog.setEditable(True)
        self.cb_prog.addItems(self._program_names())
        self.cb_prog.setEditText(path)
        hp.addWidget(self.cb_prog, 1)
        hp.addWidget(self._btn('Mở / tạo', self._open))
        v.addLayout(hp)
        self.list = QListWidget()
        self.list.setFocusPolicy(Qt.NoFocus)
        self.list.itemSelectionChanged.connect(self._on_select)
        self.list.itemDoubleClicked.connect(lambda _: self._goto())
        v.addWidget(self.list, 1)
        he = QHBoxLayout()
        he.addWidget(self._btn('Đi tới', self._goto,
                               'Đưa robot (bóng hoặc thật, theo chế độ) tới tư thế của bước đang chọn'))
        he.addWidget(self._btn('Ghi đè', self._overwrite, 'Thay điểm đang chọn bằng tư thế hiện tại'))
        he.addWidget(self._btn('▲', lambda: self._edit(self.ctrl.move_step, None, -1)))
        he.addWidget(self._btn('▼', lambda: self._edit(self.ctrl.move_step, None, +1)))
        he.addWidget(self._btn('Xoá', self._delete))
        v.addLayout(he)
        ga = QGroupBox('Ghi bước mới (chèn sau bước đang chọn)')
        a = QGridLayout(ga)
        a.addWidget(self._btn('+ Điểm tự do', lambda: self._edit(self.ctrl.record_free),
                              'Phát lại: robot đi tới cấu hình khớp này, đường đi do MoveIt chọn', 'add'), 0, 0)
        a.addWidget(self._btn('+ Điểm thẳng', lambda: self._edit(self.ctrl.record_line),
                              'Phát lại: robot đi ĐƯỜNG THẲNG tới vị trí tcp này, giữ hướng kẹp', 'add'), 0, 1)
        a.addWidget(self._btn('+ Mở kẹp', lambda: self._edit(self.ctrl.record_gripper, 'open'), name='add'), 1, 0)
        a.addWidget(self._btn('+ Đóng kẹp', lambda: self._edit(self.ctrl.record_gripper, 'close'), name='add'), 1, 1)
        hw = QHBoxLayout()
        self.sp_wait = QDoubleSpinBox()
        self.sp_wait.setRange(0.1, 30.0)
        self.sp_wait.setValue(1.0)
        self.sp_wait.setSuffix(' s')
        hw.addWidget(self._btn('+ Chờ', lambda: self._edit(self.ctrl.record_wait, self.sp_wait.value()),
                               name='add'))
        hw.addWidget(self.sp_wait)
        a.addLayout(hw, 2, 0, 1, 2)
        v.addWidget(ga)
        gr = QGroupBox('Phát lại')
        r = QHBoxLayout(gr)
        r.addWidget(QLabel('Số lần'))
        self.sp_loops = QSpinBox()
        self.sp_loops.setRange(1, 50)
        r.addWidget(self.sp_loops)
        r.addWidget(self._btn('▶ Xem trước', lambda: self._run(self.ctrl.replay, False, self.sp_loops.value()),
                              'Lập kế hoạch từ tư thế robot bóng; bấm Play ở Trajectory Slider trong RViz'))
        r.addWidget(self._btn('▶ Chạy robot thật', self._replay_real))
        v.addWidget(gr)
        right.addWidget(gp)

        # ---- dưới: trạng thái + log
        self.lb_status = QLabel('')
        self.lb_status.setWordWrap(True)
        root.addWidget(self.lb_status)
        self.logw = QPlainTextEdit()
        self.logw.setReadOnly(True)
        self.logw.setMaximumBlockCount(500)
        self.logw.setFixedHeight(80)
        self.logw.setFocusPolicy(Qt.NoFocus)
        root.addWidget(self.logw)

    # ------------------------------------------------------------------ tiện ích
    def _program_names(self):
        return sorted(os.path.splitext(os.path.basename(f))[0]
                      for f in glob.glob(os.path.join(P.default_dir(), '*.yaml')))

    def step_size(self):
        return float(re.match(r'[\d.]+', self.cb_step.currentText()).group())

    def _run(self, fn, *args, after=None):
        if self.busy.is_set():
            self.logq.put('Đang bận, chờ thao tác trước xong')
            return

        def work():
            try:
                fn(*args)
                if after:
                    after()
            except TeachError as e:
                self.logq.put('LỖI: %s' % e)
            except Exception as e:  # lỗi không lường trước: hiện ra, không làm sập bảng
                self.logq.put('LỖI (%s): %s' % (type(e).__name__, e))
            finally:
                self.busy.clear()
        self.busy.set()
        threading.Thread(target=work, daemon=True).start()

    def _edit(self, fn, *args):
        self._run(fn, *args, after=self._sel_from_ctrl)

    def _sel_from_ctrl(self):
        self._want_sel = True

    def _confirm(self, text):
        return QMessageBox.question(self, 'Xác nhận', text, QMessageBox.Yes | QMessageBox.No,
                                    QMessageBox.No) == QMessageBox.Yes

    # ------------------------------------------------------------------ chế độ, robot thật
    def _apply_mode_ui(self):
        real = self.ctrl.mode == 'real'
        self.bt_real.setChecked(real)
        self.bt_virtual.setChecked(not real)
        for s in self.sliders:
            s.setEnabled(not real)
        self.bt_copy.setEnabled(not real)
        self.bt_go_real.setEnabled(not real)

    def _switch_mode(self, mode):
        if mode == self.ctrl.mode:
            return
        if self.busy.is_set():
            self.logq.put('Đang bận: thả nút / chờ xong rồi đổi chế độ')
            self._apply_mode_ui()
            return
        if mode == 'real':
            if self.robot_on is not True:
                if not self._confirm('Chuyển sang THẬT và bật robot thật?\nTừ giờ mỗi lần jog, ROBOT THẬT sẽ chạy.\n'
                                     'Tay để gần E-STOP.'):
                    self._apply_mode_ui()
                    return
                if not self._enable(True):
                    self._apply_mode_ui()
                    return
        self.ctrl.set_mode(mode)
        if mode == 'real':
            self.ctrl.sync_ghost_to_real()
        self._apply_mode_ui()

    def _enable(self, on):
        ok, msg = self.enable_robot(on)
        if ok:
            self.robot_on = bool(on)
            self.logq.put('Robot thật: %s' % msg)
        else:
            self.logq.put('LỖI bật/tắt robot thật: %s' % msg)
        return ok

    def _toggle_robot(self):
        if self.robot_on:
            if self.ctrl.mode == 'real':
                self._switch_mode('virtual')
            self._enable(False)
        elif self._confirm('Bật robot thật (bộ chạy quỹ đạo)?\nTay để gần E-STOP.'):
            self._enable(True)

    # ------------------------------------------------------------------ thao tác
    def _on_speed(self, val):
        self.ctrl.set_speed(val)
        self.lb_speed.setText(self.ctrl.speed_text())

    def _on_slider(self, j, val):
        if self._sliding or self.ctrl.mode != 'virtual' or self.busy.is_set():
            return
        self.ctrl.set_ghost_joint(j, math.radians(val / 10.0))

    def _point_down(self):
        if self.ctrl.mode == 'real' and not self._confirm('Cho ROBOT THẬT xoay kẹp chúc thẳng xuống (MoveIt)?\n'
                                                          'Tay để gần E-STOP.'):
            return
        self._run(self.ctrl.point_down)

    def _goto(self):
        if self.ctrl.cursor is None:
            self.logq.put('Chọn một bước trong danh sách trước')
            return
        if self.ctrl.mode == 'real' and not self._confirm('Cho ROBOT THẬT chạy (MoveIt) tới bước %d?\n'
                                                          'Tay để gần E-STOP.' % (self.ctrl.cursor + 1)):
            return
        self._run(self.ctrl.goto_step, after=self._sel_from_ctrl)

    def _real_to_virtual(self):
        if self._confirm('Cho ROBOT THẬT chạy tới tư thế robot bóng?\nTay để gần E-STOP.'):
            self._run(self.ctrl.move_real_to_virtual)

    def _replay_real(self):
        if self._confirm('Phát lại %d bước trên ROBOT THẬT (%d lần), không hỏi từng bước?\nTay để gần E-STOP.'
                         % (len(self.ctrl.prog['steps']), self.sp_loops.value())):
            if self.robot_on is not True and not self._enable(True):
                return
            self._run(self.ctrl.replay, True, self.sp_loops.value())

    def _overwrite(self):
        if self.ctrl.cursor is None:
            self.logq.put('Chọn một bước điểm trong danh sách trước')
            return
        self._edit(self.ctrl.overwrite_step)

    def _delete(self):
        self._edit(self.ctrl.delete_step)

    def _stop(self):
        self.ctrl.stop_flag.set()
        self.worker.stop_all()
        if self.ctrl.mode == 'real':
            self.ctrl.send_jog(None)
        self.cancel_motion()
        self.logq.put('Đã yêu cầu dừng')

    def _open(self):
        name = self.cb_prog.currentText().strip()
        if name:
            self._run(self.ctrl.open_program, P.resolve(name), after=self._sel_from_ctrl)

    def _on_select(self):
        if self._refreshing:
            return
        rows = [self.list.row(i) for i in self.list.selectedItems()]
        self.ctrl.select(rows[0] if rows else None)

    def changeEvent(self, ev):
        # mất focus cửa sổ khi đang giữ phím: coi như thả (không để robot chạy mãi)
        if ev.type() == QEvent.ActivationChange and not self.isActiveWindow():
            self.worker.release(None)
        super().changeEvent(ev)

    def closeEvent(self, ev):
        self.worker.stop_all()
        self.worker.alive = False
        super().closeEvent(ev)

    # ------------------------------------------------------------------ cập nhật định kỳ
    _refreshing = False
    _want_sel = False

    def _refresh_steps(self, force=False):
        rows = self.ctrl.steps_text()
        same = rows == [self.list.item(i).text() for i in range(self.list.count())]
        if same and not force and not self._want_sel:
            return
        self._refreshing = True
        try:
            if not same or force:
                self.list.clear()
                self.list.addItems(rows)
            cur = self.ctrl.cursor
            if cur is not None and 0 <= cur < self.list.count():
                self.list.setCurrentRow(cur)
                self.list.scrollToItem(self.list.item(cur))
            else:
                self.list.clearSelection()
            self._want_sel = False
        finally:
            self._refreshing = False

    def _bg_tcp(self, q):
        def work():
            try:
                fk = self.ctrl.c.compute_fk(q)
                if fk is not None:
                    pos, quat = fk
                    yaw = math.degrees(yaw_of(matrix_from_quat(quat)))
                    self._tcp_text = 'tcp (%s):  x %7.1f   y %7.1f   z %7.1f mm   ·   xoay %6.1f°   ·   nghiêng %4.1f°' % (
                        'bóng' if self.ctrl.mode == 'virtual' else 'thật', pos[0] * 1000, pos[1] * 1000,
                        pos[2] * 1000, yaw, tilt_deg(quat))
            except Exception:
                pass
            finally:
                self._tcp_busy = False
        self._tcp_busy = True
        threading.Thread(target=work, daemon=True).start()

    def _bg_valid(self):
        def work():
            try:
                self.ctrl.check_ghost()
            except Exception:
                pass
            finally:
                self._valid_busy = False
        self._valid_busy = True
        threading.Thread(target=work, daemon=True).start()

    def _tick(self):
        last = None
        while True:
            try:
                m = self.logq.get_nowait()
            except queue.Empty:
                break
            self.logw.appendPlainText(m)
            last = m
        if last is not None:
            err = last.startswith('LỖI')
            self.lb_status.setText(last)
            self.lb_status.setStyleSheet('color: #c62828; font-weight: bold;' if err else 'color: #2e7d32;')

        ctrl = self.ctrl
        real = ctrl.mode == 'real'
        # nút giữ bị kéo chuột ra ngoài mà không có tín hiệu thả
        h = self.worker.hold
        if h is not None and isinstance(h[2], QPushButton) and not h[2].isDown():
            self.worker.release(h[0])
        if real and not self.busy.is_set():
            ctrl.sync_ghost_to_real()
        qr = ctrl.c.current_arm()
        qa = ctrl.qv if not real or qr is None else qr
        self._sliding = True
        try:
            for j in range(6):
                self.lb_val[j].setText('%7.1f°' % math.degrees(qa[j]))
                if not self.sliders[j].isSliderDown():
                    self.sliders[j].setValue(int(round(math.degrees(ctrl.qv[j] if not real else qa[j]) * 10)))
                if real:
                    self.lb_other[j].setText('đích %.1f°' % math.degrees(ctrl.qv[j]) if ctrl.jogging else '')
                else:
                    self.lb_other[j].setText('thật %.1f°' % math.degrees(qr[j]) if qr is not None else 'thật —')
        finally:
            self._sliding = False
        if self._tcp_q != list(qa) and not self._tcp_busy:
            self._tcp_q = list(qa)
            self._bg_tcp(list(qa))
        if not real and not ctrl.jogging and self._valid_q != ctrl.qv and not self._valid_busy:
            self._valid_q = list(ctrl.qv)
            self._bg_valid()
        info = getattr(self, '_tcp_text', 'tcp: —')
        if not real and not ctrl.ghost_ok:
            info += '      ⚠ BÓNG ' + ctrl.ghost_msg.upper()
        self.lb_info.setText(info)
        self.lb_info.setStyleSheet('color: #c62828;' if (not real and not ctrl.ghost_ok) else '')
        on = {True: '● BẬT', False: '○ TẮT', None: '? (chưa bật từ bảng)'}[self.robot_on]
        st = ctrl.jog_state() if real else ''
        self.lb_robot.setText('Robot thật: %s%s' % (on, ('   jog: ' + st) if st and st != 'idle' else ''))
        self.bt_robot.setText('Tắt' if self.robot_on else 'Bật')
        self._refresh_steps()


def main(argv=None):
    import argparse
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('name', nargs='?', default='demo', help='tên chương trình hoặc đường dẫn .yaml')
    ap.add_argument('--config', default=None, help='cấu hình rc5_pick')
    args, ros_args = ap.parse_known_args(argv)

    import rclpy
    from moveit_msgs.msg import DisplayRobotState, ObjectColor
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String
    from std_srvs.srv import SetBool

    from rc5_pick.moveit_client import MoveItClient
    from rc5_pick.pick_place import default_config, load_config

    cfg = load_config(args.config or default_config())
    rclpy.init(args=ros_args)
    node = Node('rc5_teach_panel')
    client = MoveItClient(node, cfg)
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pub_ghost = node.create_publisher(DisplayRobotState, '/rc5_teach/virtual_state', latched)
    pub_jog = node.create_publisher(JointState, '/rc5_trajectory_executor/jog', 10)
    links = []
    jog_st = {'v': 'idle'}

    def on_desc(msg):
        links[:] = re.findall(r'<link\s+name="([^"]+)"', msg.data)
    node.create_subscription(String, '/robot_description', on_desc, latched)

    def on_jog_state(msg):
        jog_st['v'] = msg.data
    node.create_subscription(String, '/rc5_trajectory_executor/jog_state', on_jog_state, latched)
    enable_cli = node.create_client(SetBool, '/rc5_trajectory_executor/enable')
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()

    last = {'q': None, 'g': None}
    holder = {}

    def publish_virtual(q, g):
        last['q'], last['g'] = list(q), g
        ctrl = holder.get('ctrl')
        if ctrl is not None and not ctrl.ghost_ok:
            rgb = (0.9, 0.1, 0.1)               # va chạm
        elif ctrl is not None and ctrl.mode == 'real':
            rgb = (1.0, 0.55, 0.0)              # đích của robot thật
        else:
            rgb = (0.1, 0.8, 0.3)
        m = DisplayRobotState()
        m.state.is_diff = False
        m.state.joint_state.name = ARM + [GRIPPER_JOINT]
        m.state.joint_state.position = [float(v) for v in q] + [float(g)]
        for name in links:
            oc = ObjectColor()
            oc.id = name
            oc.color.r, oc.color.g, oc.color.b, oc.color.a = rgb[0], rgb[1], rgb[2], 0.6
            m.highlight_links.append(oc)
        pub_ghost.publish(m)

    def send_jog(q):
        m = JointState()
        m.header.stamp = node.get_clock().now().to_msg()
        m.name = list(ARM)
        m.position = [] if q is None else [float(v) for v in q]
        pub_jog.publish(m)

    def enable_robot(on):
        if not enable_cli.wait_for_service(timeout_sec=2.0):
            return False, 'không thấy /rc5_trajectory_executor/enable (real.launch.py chưa chạy?)'
        req = SetBool.Request()
        req.data = bool(on)
        fut = enable_cli.call_async(req)
        res = client._wait(fut, 3.0)
        return (res is not None and res.success), (res.message if res is not None else 'hết giờ')

    path = P.resolve(args.name)
    ctrl = TeachController(client, cfg, path, publish_virtual=publish_virtual, send_jog=send_jog,
                           jog_state=lambda: jog_st['v'])
    holder['ctrl'] = ctrl
    app = QApplication(sys.argv[:1])
    panel = Panel(ctrl, enable_robot=enable_robot, cancel_motion=client.cancel_active, path=args.name)
    panel.resize(1180, 660)
    panel.show()

    def init_ghost():
        missing = client.wait_ready(20.0, need_hand=False)
        if missing:
            panel.logq.put('LỖI: chưa sẵn sàng: %s. Đã chạy real.launch.py chưa?' % ', '.join(missing))
            return
        try:
            ctrl.copy_real_to_virtual(quiet=True)
        except TeachError as e:
            panel.logq.put('LỖI: %s' % e)
        panel.logq.put('Sẵn sàng. Robot bóng (xanh) đang trùng robot thật. Nhấn nhanh − / + để nhích, giữ để chạy.')
    threading.Thread(target=init_ghost, daemon=True).start()

    # phát lại robot bóng mỗi giây (RViz mở sau vẫn thấy; cập nhật màu khi nhận được danh sách link)
    ghost_timer = QTimer()
    ghost_timer.timeout.connect(lambda: last['q'] is not None and publish_virtual(last['q'], last['g']))
    ghost_timer.start(1000)
    code = app.exec_() if hasattr(app, 'exec_') else app.exec()
    send_jog(None)
    ex.shutdown(timeout_sec=1.0)
    node.destroy_node()
    rclpy.try_shutdown()
    return code


if __name__ == '__main__':
    sys.exit(main())
