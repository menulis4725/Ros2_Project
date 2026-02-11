#!/usr/bin/env python3
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, String

from PyQt5 import QtCore, QtWidgets


# ---------------- UI helpers ----------------
def _mk_label(text: str, bold=False, pt: int = 12):
    lbl = QtWidgets.QLabel(text)
    f = lbl.font()
    f.setPointSize(pt)
    f.setBold(bool(bold))
    lbl.setFont(f)
    return lbl


class AccDashboard(Node, QtWidgets.QWidget):
    """
    Single-page ACC Dashboard (no Manual tab)

    Publishes:
      /acc/cmd   String  (commands forwarded to ESP32 CLI via your bridge)
        - "START"
        - "STOP"
        - "PROFILE NOLOAD" / "PROFILE LOAD"
        - "KP <val>" / "KI <val>"
        - "TRIML <int>" / "TRIMR <int>"
        - "RUNMAX <int>"   (only works if ESP32 CLI supports it)
        - "REBOOT"         (works if Pi bridge maps it to DTR reset / or ESP32 CLI supports it)

    Subscribes (accept multiple variants):
      distance: /acc/dist_m  OR /acc/telemetry/distance
      speed   : /acc/speed_f OR /acc/v_mps OR /acc/telemetry/v
    """

    def __init__(self):
        Node.__init__(self, "acc_dashboard")
        QtWidgets.QWidget.__init__(self)

        # --------- ROS2 pub ---------
        self.pub_cmd = self.create_publisher(String, "/acc/cmd", 10)

        # --------- ROS2 subs (telemetry) ---------
        self.tel_v = None
        self.tel_d = None
        self.tel_last_time = None

        # subscribe to multiple speed topics (whichever exists will update)
        self.sub_v0 = self.create_subscription(Float32, "/acc/speed_f", self.cb_v, 10)
        self.sub_v1 = self.create_subscription(Float32, "/acc/v_mps", self.cb_v, 10)
        self.sub_v2 = self.create_subscription(Float32, "/acc/telemetry/v", self.cb_v, 10)

        # distance
        self.sub_d1 = self.create_subscription(Float32, "/acc/dist_m", self.cb_d, 10)
        self.sub_d2 = self.create_subscription(Float32, "/acc/telemetry/distance", self.cb_d, 10)

        # --------- Profiles ---------
        self.PROFILES = {
            "NOLOAD": {
                "pid_kp": 48.0,
                "pid_ki": 6.0,
                "trimL": -16,
                "trimR": +23,
                "runmax": 1075,
                "vmax": 2.20,
            },
            "LOAD": {
                "pid_kp": 58.0,
                "pid_ki": 9.0,
                "trimL": -30,
                "trimR": +50,
                "runmax": 1100,
                "vmax": 2.20,
            },
        }
        self.active_profile = "NOLOAD"

        # --------- Last command (for display) ---------
        self.last_cmd_text = "STOP"
        self.last_cmd_time = None

        # --------- Qt timers: spin + refresh ---------
        self.qt_timer = QtCore.QTimer(self)
        self.qt_timer.timeout.connect(lambda: rclpy.spin_once(self, timeout_sec=0.0))
        self.qt_timer.start(10)

        self.ui_timer = QtCore.QTimer(self)
        self.ui_timer.timeout.connect(self.refresh_ui)
        self.ui_timer.start(100)

        # --------- Window base ---------
        self.setWindowTitle("ACC Dashboard")
        self.setMinimumWidth(720)

        # Make global font slightly bigger
        app = QtWidgets.QApplication.instance()
        if app:
            f = app.font()
            f.setPointSize(max(11, f.pointSize()))
            app.setFont(f)

        # --------- Build UI ---------
        self._build()

        # init fields from profile
        self._load_profile_to_fields(self.active_profile)
        self.refresh_ui()

    # ---------------- ROS callbacks ----------------
    def cb_v(self, msg: Float32):
        self.tel_v = float(msg.data)
        self.tel_last_time = time.time()

    def cb_d(self, msg: Float32):
        self.tel_d = float(msg.data)
        self.tel_last_time = time.time()

    # ---------------- Command helper ----------------
    def _pub_cmd(self, cmd: str):
        m = String()
        m.data = cmd
        self.pub_cmd.publish(m)
        self.last_cmd_text = cmd
        self.last_cmd_time = time.time()

    # ---------------- Build UI ----------------
    def _build(self):
        root = QtWidgets.QVBoxLayout()

        title = _mk_label("ACC Dashboard", bold=True, pt=18)
        title.setAlignment(QtCore.Qt.AlignCenter)
        root.addWidget(title)

        # --- Top status cards ---
        grp_live = QtWidgets.QGroupBox("Live Telemetry")
        g = QtWidgets.QGridLayout()

        self.out_tel_time = _mk_label("Last update: -", pt=12)
        self.out_tel_v = _mk_label("Current speed: -", bold=True, pt=14)
        self.out_tel_d = _mk_label("TF-Luna distance: -", bold=True, pt=14)

        g.addWidget(self.out_tel_time, 0, 0, 1, 2)
        g.addWidget(self.out_tel_v, 1, 0, 1, 2)
        g.addWidget(self.out_tel_d, 2, 0, 1, 2)

        grp_live.setLayout(g)
        root.addWidget(grp_live)

        # --- Profile + settings ---
        grp_cfg = QtWidgets.QGroupBox("Settings")
        cfg = QtWidgets.QGridLayout()

        self.combo_profile = QtWidgets.QComboBox()
        self.combo_profile.addItems(["NOLOAD", "LOAD"])
        self.combo_profile.currentTextChanged.connect(self.on_profile_changed)

        self.out_vmax = _mk_label("Max speed: -", pt=12)

        cfg.addWidget(_mk_label("Profile:", bold=True, pt=12), 0, 0)
        cfg.addWidget(self.combo_profile, 0, 1)
        cfg.addWidget(self.out_vmax, 0, 2)

        # PID display (from active profile / commanded)
        self.out_pid = _mk_label("PID: -", pt=12)
        cfg.addWidget(self.out_pid, 1, 0, 1, 3)

        # Editable fields (TRIM / RUNMAX) + Apply
        self.in_trimL = QtWidgets.QLineEdit()
        self.in_trimR = QtWidgets.QLineEdit()
        self.in_runmax = QtWidgets.QLineEdit()
        for w in (self.in_trimL, self.in_trimR, self.in_runmax):
            w.setMaximumWidth(120)

        cfg.addWidget(_mk_label("TRIM_L_RUN:", pt=12), 2, 0)
        cfg.addWidget(self.in_trimL, 2, 1)
        cfg.addWidget(_mk_label("TRIM_R_RUN:", pt=12), 3, 0)
        cfg.addWidget(self.in_trimR, 3, 1)
        cfg.addWidget(_mk_label("ESC_RUN_MAX_US:", pt=12), 4, 0)
        cfg.addWidget(self.in_runmax, 4, 1)

        self.btn_apply_params = QtWidgets.QPushButton("Apply TRIM/RUNMAX")
        self.btn_apply_params.setStyleSheet("font-weight: bold;")
        self.btn_apply_params.clicked.connect(self.on_apply_params)
        cfg.addWidget(self.btn_apply_params, 2, 2, 3, 1)

        grp_cfg.setLayout(cfg)
        root.addWidget(grp_cfg)

        # --- Control buttons ---
        grp_ctrl = QtWidgets.QGroupBox("Control")
        h = QtWidgets.QHBoxLayout()

        self.btn_start = QtWidgets.QPushButton("START")
        self.btn_start.setMinimumHeight(44)
        self.btn_start.setStyleSheet("font-weight: bold;")
        self.btn_start.clicked.connect(lambda: self._pub_cmd("START"))

        self.btn_stop = QtWidgets.QPushButton("STOP")
        self.btn_stop.setMinimumHeight(44)
        self.btn_stop.setStyleSheet("font-weight: bold; background-color: red; color: white;")
        self.btn_stop.clicked.connect(lambda: self._pub_cmd("STOP"))

        self.btn_reset = QtWidgets.QPushButton("RESET BOARD")
        self.btn_reset.setMinimumHeight(44)
        self.btn_reset.setStyleSheet("font-weight: bold;")
        self.btn_reset.clicked.connect(self.on_reset_board)

        self.out_cmd = _mk_label("CMD: -", bold=True, pt=12)

        h.addWidget(self.btn_start)
        h.addWidget(self.btn_stop)
        h.addWidget(self.btn_reset)
        h.addStretch(1)
        h.addWidget(self.out_cmd)

        grp_ctrl.setLayout(h)
        root.addWidget(grp_ctrl)

        # --- Footer / hints ---
        self.out_hint = _mk_label(
            "Note: PID/TRIM/RUNMAX shown are 'commanded profile' unless ESP32 reports them back.",
            pt=10
        )
        self.out_hint.setAlignment(QtCore.Qt.AlignCenter)
        root.addWidget(self.out_hint)

        self.setLayout(root)

    # ---------------- UI actions ----------------
    def _load_profile_to_fields(self, name: str):
        p = self.PROFILES[name]
        self.in_trimL.setText(str(int(p["trimL"])))
        self.in_trimR.setText(str(int(p["trimR"])))
        self.in_runmax.setText(str(int(p["runmax"])))

    def on_profile_changed(self, name: str):
        if name not in self.PROFILES:
            return
        self.active_profile = name
        self._load_profile_to_fields(name)

        # Send profile switch to ESP32
        self._pub_cmd(f"PROFILE {name}")

        # Also push PID set
        kp = self.PROFILES[name]["pid_kp"]
        ki = self.PROFILES[name]["pid_ki"]
        self._pub_cmd(f"KP {kp}")
        self._pub_cmd(f"KI {ki}")

    def on_apply_params(self):
        try:
            trimL = int(self.in_trimL.text().strip())
            trimR = int(self.in_trimR.text().strip())
            runmax = int(self.in_runmax.text().strip())
        except Exception:
            self.out_hint.setText("Invalid TRIM/RUNMAX. Use integers (e.g. -16, 23, 1075).")
            return

        p = self.PROFILES[self.active_profile]
        p["trimL"], p["trimR"], p["runmax"] = trimL, trimR, runmax

        self._pub_cmd(f"TRIML {trimL}")
        self._pub_cmd(f"TRIMR {trimR}")
        self._pub_cmd(f"RUNMAX {runmax}")

    def on_reset_board(self):
        self._pub_cmd("STOP")
        self._pub_cmd("REBOOT")

    # ---------------- refresh ----------------
    def refresh_ui(self):
        if self.tel_last_time is None:
            self.out_tel_time.setText("Last update: -")
        else:
            age = time.time() - self.tel_last_time
            self.out_tel_time.setText(
                f"Last update: {time.strftime('%H:%M:%S', time.localtime(self.tel_last_time))} (age {age:.2f}s)"
            )

        self.out_tel_v.setText("Current speed: -" if self.tel_v is None else f"Current speed: {self.tel_v:.2f} m/s")
        self.out_tel_d.setText("TF-Luna distance: -" if self.tel_d is None else f"TF-Luna distance: {self.tel_d:.2f} m")

        p = self.PROFILES[self.active_profile]
        self.out_vmax.setText(f"Max speed: {p['vmax']:.2f} m/s")
        self.out_pid.setText(f"PID (speed PI): Kp={p['pid_kp']:.2f}  Ki={p['pid_ki']:.2f}")

        self.out_cmd.setText(f"CMD: {self.last_cmd_text}")


def main():
    rclpy.init()
    app = QtWidgets.QApplication(sys.argv)
    gui = AccDashboard()
    gui.show()
    try:
        sys.exit(app.exec_())
    finally:
        gui.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

