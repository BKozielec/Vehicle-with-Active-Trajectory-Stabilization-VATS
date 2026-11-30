import json
import math
import random
import socket
import sys
import time
from PyQt6.QtCore import QTimer, Qt
from PyQt6.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QStackedWidget,
    QVBoxLayout,
    QWidget,
)
import pyqtgraph as pg

UDP_IP = "0.0.0.0"
UDP_PORT_RX = 5005
VEHICLE_IP = "192.168.0.236"
VEHICLE_PORT_TX = 5006

# ---------------- Model jazdy (sterowanie jak w grze) ----------------
# Prędkość wysyłana jako % pełnej prędkości pojazdu (ESP -> S:0..300 -> STM32 skaluje).
TX_PERIOD_MS = 50
DT = TX_PERIOD_MS / 1000.0

GEARS = {1: 30.0, 2: 55.0, 3: 100.0}   # max prędkość na biegu [% pełnej]
DEFAULT_GEAR = 1
REVERSE_FACTOR = 0.6                   # wsteczny: ułamek max prędkości biegu
START_PCT = 8.0                        # minimalny "gaz" przy ruszaniu (pokonanie oporów)
ACCEL_PCT_PER_S = 45.0                 # przyspieszanie (W / S)
COAST_DECEL_PCT_PER_S = 70.0           # zwalnianie po puszczeniu gazu
BRAKE_PCT_PER_S = 160.0                # hamowanie przeciwnym klawiszem

# Skręt. Limity muszą mieścić się w SERVO_ANGLE_MIN/MAX w STM32.
STEER_CENTER = 90
STEER_MIN = 45
STEER_MAX = 135
STEER_RATE_DEG_PER_S = 250.0           # skręcanie przy trzymaniu A/D
STEER_RETURN_DEG_PER_S = 300.0         # powrót do środka po puszczeniu (auto-centrowanie)
STEER_SPEED_REDUCTION = 0.35           # przy pełnej prędkości max skręt mniejszy o 35%


def approach(value, target, step):
    """Przesuwa value w stronę target o co najwyżej step."""
    if value < target:
        return min(target, value + step)
    return max(target, value - step)

STYLE_KEY_RELEASED = """
    QLabel {
        background-color: #2A2A2A;
        color: #777777;
        border: 2px solid #444444;
        border-radius: 10px;
        font-size: 24px;
        font-weight: bold;
    }
"""

STYLE_KEY_PRESSED = """
    QLabel {
        background-color: #00E676;
        color: #121212;
        border: 2px solid #00E676;
        border-radius: 10px;
        font-size: 26px;
        font-weight: bold;
    }
"""

DARK_STYLESHEET = """
    QMainWindow {
        background-color: #121212;
    }
    QWidget {
        color: #E0E0E0;
        font-family: 'Segoe UI', Arial, sans-serif;
        font-size: 13px;
    }
    QComboBox {
        background-color: #2A2A2A;
        border: 1px solid #444444;
        border-radius: 4px;
        padding: 5px 10px;
        color: #FFFFFF;
        min-width: 220px;
    }
    QCheckBox {
        font-weight: bold;
        color: #00E676;
    }
    #statusLabel {
        font-weight: bold;
        padding: 5px 12px;
        border-radius: 6px;
        font-size: 13px;
    }
    #cardWidget {
        background-color: #1E1E1E;
        border: 1px solid #333333;
        border-radius: 8px;
        padding: 12px;
    }
    #cardTitle {
        font-size: 14px;
        font-weight: bold;
        color: #00E676;
        margin-bottom: 6px;
    }
    #metricValue {
        font-size: 20px;
        font-weight: bold;
        color: #FFFFFF;
    }
"""


class TelemetryApp(QMainWindow):

    def __init__(self):
        super().__init__()
        self.setWindowTitle("VATS - Telemetry & Control Dashboard")
        self.resize(1100, 680)

        self.setFocusPolicy(Qt.FocusPolicy.StrongFocus)

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.sock.bind((UDP_IP, UDP_PORT_RX))
            self.sock.setblocking(False)
        except Exception as e:
            print(f"Ostrzeżenie gniazda UDP: {e}")

        self.manual_speed = 0
        self.throttle = 0.0
        self.gear = DEFAULT_GEAR
        self.auto_center = True
        self.manual_angle = float(STEER_CENTER)
        self.pressed_keys = set()
        self.sim_tick = 0
        self.last_rx_timestamp = 0

        self.max_samples = 200
        self.time_data = list(range(self.max_samples))
        self.yaw_ref_data = [0.0] * self.max_samples
        self.yaw_meas_data = [0.0] * self.max_samples

        self.key_labels = {}

        self.init_ui()

        self.rx_timer = QTimer()
        self.rx_timer.timeout.connect(self.read_udp_data)
        self.rx_timer.start(10)  # 100 Hz

        self.tx_timer = QTimer()
        self.tx_timer.timeout.connect(self.send_manual_commands)
        self.tx_timer.start(TX_PERIOD_MS)  # 20 Hz

        self.conn_watchdog_timer = QTimer()
        self.conn_watchdog_timer.timeout.connect(self.update_connection_status_ui)
        self.conn_watchdog_timer.start(200)  # Co 200 ms

    def init_ui(self):
        self.setStyleSheet(DARK_STYLESHEET)

        main_widget = QWidget()
        self.setCentralWidget(main_widget)
        main_layout = QVBoxLayout(main_widget)
        main_layout.setContentsMargins(15, 15, 15, 15)
        main_layout.setSpacing(12)

        top_bar = QHBoxLayout()

        top_bar.addWidget(QLabel("Tryb Pracy:"))
        self.mode_select = QComboBox()
        self.mode_select.addItems(
            ["1. Manual Control (WSAD)", "2. Autonomous ESP Telemetry"]
        )
        self.mode_select.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.mode_select.currentIndexChanged.connect(self.on_mode_changed)
        top_bar.addWidget(self.mode_select)

        top_bar.addSpacing(20)

        self.sim_checkbox = QCheckBox("Tryb Symulacji (Test UI)")
        self.sim_checkbox.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        top_bar.addWidget(self.sim_checkbox)

        top_bar.addStretch()

        self.status_label = QLabel("🔴 BRAK POŁĄCZENIA Z POJAZDEM")
        self.status_label.setObjectName("statusLabel")
        top_bar.addWidget(self.status_label)

        main_layout.addLayout(top_bar, stretch=0)

        self.stacked_widget = QStackedWidget()

        manual_page = QWidget()
        manual_layout = QHBoxLayout(manual_page)
        manual_layout.setContentsMargins(0, 0, 0, 0)
        manual_layout.setSpacing(15)

        keys_card = QWidget()
        keys_card.setObjectName("cardWidget")
        keys_card_layout = QVBoxLayout(keys_card)

        keys_title = QLabel("AKTYWNE STEROWANIE (WSAD)")
        keys_title.setObjectName("cardTitle")
        keys_title.setAlignment(Qt.AlignmentFlag.AlignCenter)
        keys_card_layout.addWidget(keys_title)

        grid_layout = QGridLayout()
        grid_layout.setSpacing(10)

        for key_char in ["W", "A", "S", "D", "X"]:
            lbl = QLabel(key_char)
            lbl.setFixedSize(70, 70)
            lbl.setAlignment(Qt.AlignmentFlag.AlignCenter)
            lbl.setStyleSheet(STYLE_KEY_RELEASED)
            self.key_labels[key_char] = lbl

        grid_layout.addWidget(self.key_labels["W"], 0, 1, Qt.AlignmentFlag.AlignCenter)
        grid_layout.addWidget(self.key_labels["A"], 1, 0, Qt.AlignmentFlag.AlignCenter)
        grid_layout.addWidget(self.key_labels["S"], 1, 1, Qt.AlignmentFlag.AlignCenter)
        grid_layout.addWidget(self.key_labels["D"], 1, 2, Qt.AlignmentFlag.AlignCenter)
        grid_layout.addWidget(self.key_labels["X"], 2, 1, Qt.AlignmentFlag.AlignCenter)

        hint = QLabel(
            "W/S – gaz / hamulec / wsteczny   A/D – skręt   X – prosto\n"
            "Spacja – hamulec ręczny   1/2/3 – bieg   C – auto-centrowanie skrętu"
        )
        hint.setAlignment(Qt.AlignmentFlag.AlignCenter)
        grid_layout.addWidget(hint, 3, 0, 1, 3)

        keys_card_layout.addStretch()
        keys_card_layout.addLayout(grid_layout)
        keys_card_layout.addStretch()

        manual_layout.addWidget(keys_card, stretch=2)

        info_card = QWidget()
        info_card.setObjectName("cardWidget")
        info_layout = QVBoxLayout(info_card)

        info_title = QLabel("TELEMETRIA NA ŻYWO")
        info_title.setObjectName("cardTitle")
        info_layout.addWidget(info_title)

        info_layout.addWidget(QLabel("Zadana Moc Silników (Moc PWM):"))
        self.val_speed = QLabel("0 %")
        self.val_speed.setObjectName("metricValue")
        info_layout.addWidget(self.val_speed)

        info_layout.addWidget(self.create_h_line())

        info_layout.addWidget(QLabel("Kąt Skrętu Osi Przedniej (Serwo):"))
        self.val_angle = QLabel("90° (Prosto)")
        self.val_angle.setObjectName("metricValue")
        info_layout.addWidget(self.val_angle)

        info_layout.addWidget(self.create_h_line())

        info_layout.addWidget(QLabel("Prędkość Obrotowa Kół (Enkodery N20):"))
        self.val_encoders = QLabel("L: 0 RPM  |  P: 0 RPM")
        self.val_encoders.setObjectName("metricValue")
        info_layout.addWidget(self.val_encoders)

        info_layout.addWidget(self.create_h_line())

        info_layout.addWidget(QLabel("Praca Stabilizatora Trajektorii (ESP):"))
        self.val_esp_offset = QLabel("Korekta Torque: 0 PWM")
        self.val_esp_offset.setObjectName("metricValue")
        info_layout.addWidget(self.val_esp_offset)

        info_layout.addStretch()
        manual_layout.addWidget(info_card, stretch=3)

        self.stacked_widget.addWidget(manual_page)

        auto_page = QWidget()
        auto_layout = QVBoxLayout(auto_page)
        auto_layout.setContentsMargins(0, 0, 0, 0)

        pg.setConfigOption("background", "#181818")
        pg.setConfigOption("foreground", "#CCCCCC")
        pg.setConfigOptions(antialias=True)

        self.plot_widget = pg.PlotWidget(
            title="<span style='color: #FFFFFF; font-size: 14px; font-weight: bold;'>Stabilizacja Trajektorii: Zadana vs Zmierzona Prędkość Kątowa (Yaw Rate)</span>"
        )
        self.plot_widget.setLabel("left", "Prędkość Kątowa ω_z", units="deg/s", color="#CCCCCC")
        self.plot_widget.setLabel("bottom", "Próbki", units="n", color="#CCCCCC")
        self.plot_widget.showGrid(x=True, y=True, alpha=0.25)
        self.plot_widget.setYRange(-60, 60)
        self.plot_widget.addLegend(offset=(10, 10))

        self.curve_ref = self.plot_widget.plot(
            self.time_data,
            self.yaw_ref_data,
            pen=pg.mkPen(color="#FF5252", width=2, style=Qt.PenStyle.DashLine),
            name="Zadana Kinematycznie (yaw_ref)",
        )
        self.curve_meas = self.plot_widget.plot(
            self.time_data,
            self.yaw_meas_data,
            pen=pg.mkPen(color="#00E676", width=2),
            name="Zmierzona IMU MPU-6500 (yaw_meas)",
        )

        auto_layout.addWidget(self.plot_widget)
        self.stacked_widget.addWidget(auto_page)

        main_layout.addWidget(self.stacked_widget, stretch=1)
        self.setFocus()

    def create_h_line(self):
        line = QFrame()
        line.setFrameShape(QFrame.Shape.HLine)
        line.setFrameShadow(QFrame.Shadow.Sunken)
        line.setStyleSheet("background-color: #2C2C2C; max-height: 1px;")
        return line

    def update_connection_status_ui(self):
        if self.sim_checkbox.isChecked():
            self.status_label.setText("🟡 TRYB SYMULACJI (TEST UI)")
            self.status_label.setStyleSheet(
                "color: #FFD600; background-color: #1E1E1E; border: 1px solid #FFD600;"
            )
            return

        if time.time() - self.last_rx_timestamp < 1.5:
            self.status_label.setText(f"🟢 POŁĄCZONO Z ESP32 ({VEHICLE_IP})")
            self.status_label.setStyleSheet(
                "color: #00E676; background-color: #1E1E1E; border: 1px solid #00E676;"
            )
        else:
            self.status_label.setText("🔴 BRAK POŁĄCZENIA Z POJAZDEM")
            self.status_label.setStyleSheet(
                "color: #FF1744; background-color: #1E1E1E; border: 1px solid #FF1744;"
            )

    def on_mode_changed(self, index):
        self.stacked_widget.setCurrentIndex(index)
        self.manual_angle = float(STEER_CENTER)
        self.throttle = 0.0
        self.manual_speed = 0
        self.update_angle_label()
        cmd = {"mode": index, "speed": 0, "angle": STEER_CENTER, "estop": 0}
        self.send_udp_json(cmd)
        self.setFocus()

    def keyPressEvent(self, event):
        if not event.isAutoRepeat():
            self.pressed_keys.add(event.key())
            if self.mode_select.currentIndex() == 0:
                key = event.key()
                if key == Qt.Key.Key_X:
                    self.manual_angle = float(STEER_CENTER)
                    self.update_angle_label()
                elif key == Qt.Key.Key_C:
                    self.auto_center = not self.auto_center
                    self.update_angle_label()
                elif key in (Qt.Key.Key_1, Qt.Key.Key_2, Qt.Key.Key_3):
                    self.gear = {Qt.Key.Key_1: 1, Qt.Key.Key_2: 2, Qt.Key.Key_3: 3}[key]
                    self.update_speed_label()
            self.update_manual_state()

    def keyReleaseEvent(self, event):
        if not event.isAutoRepeat() and event.key() in self.pressed_keys:
            self.pressed_keys.remove(event.key())
            self.update_manual_state()

    def update_manual_state(self):
        key_mapping = {
            Qt.Key.Key_W: "W",
            Qt.Key.Key_A: "A",
            Qt.Key.Key_S: "S",
            Qt.Key.Key_D: "D",
            Qt.Key.Key_X: "X",
        }

        for qt_key, char in key_mapping.items():
            if qt_key in self.pressed_keys:
                self.key_labels[char].setStyleSheet(STYLE_KEY_PRESSED)
            else:
                self.key_labels[char].setStyleSheet(STYLE_KEY_RELEASED)

    def update_speed_label(self):
        self.val_speed.setText(
            f"{self.manual_speed:+d} %   (bieg {self.gear}, max {GEARS[self.gear]:.0f}%)"
        )

    def update_throttle(self):
        """Wywoływane co TX_PERIOD_MS: płynne przyspieszanie, hamowanie i wsteczny."""
        gas = Qt.Key.Key_W in self.pressed_keys
        rev = Qt.Key.Key_S in self.pressed_keys
        handbrake = Qt.Key.Key_Space in self.pressed_keys
        gear_max = GEARS[self.gear]

        if handbrake:
            self.throttle = 0.0
        elif gas and not rev:
            if self.throttle < 0.0:
                self.throttle = approach(self.throttle, 0.0, BRAKE_PCT_PER_S * DT)
            else:
                if self.throttle < START_PCT:
                    self.throttle = START_PCT
                rate = ACCEL_PCT_PER_S if self.throttle < gear_max else COAST_DECEL_PCT_PER_S
                self.throttle = approach(self.throttle, gear_max, rate * DT)
        elif rev and not gas:
            rev_max = -gear_max * REVERSE_FACTOR
            if self.throttle > 0.0:
                self.throttle = approach(self.throttle, 0.0, BRAKE_PCT_PER_S * DT)
            else:
                if self.throttle > -START_PCT:
                    self.throttle = -START_PCT
                rate = ACCEL_PCT_PER_S if self.throttle > rev_max else COAST_DECEL_PCT_PER_S
                self.throttle = approach(self.throttle, rev_max, rate * DT)
        else:
            self.throttle = approach(self.throttle, 0.0, COAST_DECEL_PCT_PER_S * DT)
            if abs(self.throttle) < START_PCT:
                self.throttle = 0.0

        self.manual_speed = int(round(self.throttle))
        self.update_speed_label()

    def update_angle_label(self):
        angle = int(round(self.manual_angle))
        if angle < STEER_CENTER:
            angle_str = f"{angle}° (W Lewo)"
        elif angle > STEER_CENTER:
            angle_str = f"{angle}° (W Prawo)"
        else:
            angle_str = f"{angle}° (Prosto)"
        mode = "auto-centrowanie" if self.auto_center else "kąt zostaje"
        self.val_angle.setText(f"{angle_str}   [{mode}]")

    def update_steering(self):
        """Wywoływane co TX_PERIOD_MS. Trzymanie A/D szybko skręca; po puszczeniu
        koła wracają do środka (auto-centrowanie) albo zostają (klawisz C).
        Przy dużej prędkości maksymalny skręt jest mniejszy – stabilniejsza jazda."""
        left = Qt.Key.Key_A in self.pressed_keys
        right = Qt.Key.Key_D in self.pressed_keys

        speed_factor = min(1.0, abs(self.throttle) / 100.0)
        limit_scale = 1.0 - STEER_SPEED_REDUCTION * speed_factor
        lo = STEER_CENTER - (STEER_CENTER - STEER_MIN) * limit_scale
        hi = STEER_CENTER + (STEER_MAX - STEER_CENTER) * limit_scale

        if left and not right:
            self.manual_angle = approach(self.manual_angle, lo, STEER_RATE_DEG_PER_S * DT)
        elif right and not left:
            self.manual_angle = approach(self.manual_angle, hi, STEER_RATE_DEG_PER_S * DT)
        elif self.auto_center:
            self.manual_angle = approach(self.manual_angle, float(STEER_CENTER),
                                         STEER_RETURN_DEG_PER_S * DT)
        self.manual_angle = max(lo, min(hi, self.manual_angle))
        self.update_angle_label()

    def send_manual_commands(self):
        if self.mode_select.currentIndex() == 0:
            self.update_throttle()
            self.update_steering()
            cmd = {
                "mode": 0,
                "speed": self.manual_speed,
                "angle": int(round(self.manual_angle)),
                "estop": 0,
            }
            self.send_udp_json(cmd)

    def send_udp_json(self, data_dict):
        try:
            msg = json.dumps(data_dict).encode("utf-8")
            self.sock.sendto(msg, (VEHICLE_IP, VEHICLE_PORT_TX))
        except Exception:
            pass

    def read_udp_data(self):
        if self.sim_checkbox.isChecked():
            self.sim_tick += 1
            yaw_ref = 35.0 * math.sin(self.sim_tick * 0.05)
            yaw_meas = (
                35.0 * math.sin((self.sim_tick - 3) * 0.05)
                + random.uniform(-1.5, 1.5)
            )

            rpm_l = int(200 + yaw_meas * 1.2)
            rpm_r = int(200 - yaw_meas * 1.2)
            t_offset = int((yaw_ref - yaw_meas) * 2.5)

            self.update_telemetry_ui(
                yaw_ref, yaw_meas, rpm_l, rpm_r, t_offset
            )
            return

        try:
            while True:
                data, addr = self.sock.recvfrom(1024)
                payload = json.loads(data.decode("utf-8"))

                self.last_rx_timestamp = time.time()  # Aktualizacja czasu odbioru

                yaw_ref = payload.get("yaw_ref", 0.0)
                yaw_meas = payload.get("yaw_meas", 0.0)
                rpm_l = payload.get("rpm_l", 0)
                rpm_r = payload.get("rpm_r", 0)
                t_offset = payload.get("t_offset", 0)

                self.update_telemetry_ui(
                    yaw_ref, yaw_meas, rpm_l, rpm_r, t_offset
                )

        except (BlockingIOError, socket.error):
            pass
        except Exception as e:
            print("Błąd odebranej ramki:", e)

    def update_telemetry_ui(self, yaw_ref, yaw_meas, rpm_l, rpm_r, t_offset):
        self.yaw_ref_data.pop(0)
        self.yaw_ref_data.append(yaw_ref)

        self.yaw_meas_data.pop(0)
        self.yaw_meas_data.append(yaw_meas)

        self.curve_ref.setData(self.time_data, self.yaw_ref_data)
        self.curve_meas.setData(self.time_data, self.yaw_meas_data)

        self.val_encoders.setText(f"L: {rpm_l} RPM  |  P: {rpm_r} RPM")
        self.val_esp_offset.setText(f"Korekta Torque: {t_offset} PWM")

    def closeEvent(self, event):
        cmd = {"mode": 0, "speed": 0, "angle": 90, "estop": 1}
        self.send_udp_json(cmd)
        time.sleep(0.05)
        self.sock.close()
        event.accept()


if __name__ == "__main__":
    app = QApplication(sys.argv)
    window = TelemetryApp()
    window.show()
    sys.exit(app.exec())
