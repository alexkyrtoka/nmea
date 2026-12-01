"""
NMEA Tools
  1) Передача координат в формате NMEA (GPGGA + GPRMC) по TCP или через COM-порт.
  2) Расчёт координат корабля по двум камерам (засечка с двух точек, теорема синусов).
"""
import math
import socket
import threading
import tkinter as tk
from datetime import datetime, timezone
from tkinter import ttk

K = 111320.0  # метров в одном градусе широты


# ===================== NMEA =====================
def checksum(body):
    # Контрольная сумма NMEA: XOR всех символов между $ и *
    cs = 0
    for ch in body:
        cs ^= ord(ch)
    return "%02X" % cs


def wrap(body):
    return ("$%s*%s\r\n" % (body, checksum(body))).encode("ascii")


def build_nmea(lat, lon):
    # Два предложения: GPGGA (положение) и GPRMC (положение, скорость, курс, дата)
    now = datetime.now(timezone.utc)
    t = now.strftime("%H%M%S") + ".00"
    d = now.strftime("%d%m%y")
    ns = "N" if lat >= 0 else "S"
    ew = "E" if lon >= 0 else "W"
    a, o = abs(lat), abs(lon)
    la = "%02d%08.5f" % (int(a), (a - int(a)) * 60)   # ддмм.ммммм
    lo = "%03d%08.5f" % (int(o), (o - int(o)) * 60)   # дддмм.ммммм
    gga = "GPGGA,%s,%s,%s,%s,%s,1,08,0.9,0.0,M,0.0,M,," % (t, la, ns, lo, ew)
    rmc = "GPRMC,%s,A,%s,%s,%s,%s,0.0,0.0,%s,,,A" % (t, la, ns, lo, ew, d)
    return wrap(gga) + wrap(rmc)


# ===================== Корабль по двум камерам =====================
def locate_ship(latA, lonA, azA, latB, lonB, azB):
    # Градусы -> метры (плоское приближение, точно для расстояний в десятки км)
    cos_lat = math.cos(math.radians(latA))
    xB = (lonB - lonA) * K * cos_lat   # камера B относительно A, на восток, м
    yB = (latB - latA) * K             # камера B относительно A, на север, м
    c = math.hypot(xB, yB)             # расстояние между камерами
    if c < 1:
        raise ValueError("Камеры стоят в одной точке.")

    azAB = math.degrees(math.atan2(xB, yB)) % 360   # азимут от A к B
    azBA = (azAB + 180) % 360                       # азимут от B к A

    # Углы при A и при B (со знаком: с какой стороны от линии AB корабль)
    alpha = (azA - azAB + 180) % 360 - 180
    beta = (azBA - azB + 180) % 360 - 180
    angA, angB = abs(alpha), abs(beta)
    angC = 180 - angA - angB   # угол при корабле

    # Корабль должен быть с одной стороны от линии AB для обеих камер
    if alpha * beta <= 0 or angC <= 0:
        raise ValueError("Направления не пересекаются. Проверь азимуты.")

    # Теорема синусов: c / sin(C) = AC / sin(B) = BC / sin(A)
    dA = c * math.sin(math.radians(angB)) / math.sin(math.radians(angC))
    dB = c * math.sin(math.radians(angA)) / math.sin(math.radians(angC))

    # Координаты корабля: от камеры A на расстояние dA по азимуту azA
    x = dA * math.sin(math.radians(azA))
    y = dA * math.cos(math.radians(azA))
    lat = latA + y / K
    lon = lonA + x / (K * cos_lat)
    return c, angA, angB, angC, dA, dB, lat, lon


def num(text):
    try:
        return float(text.replace(",", ".").strip())
    except ValueError:
        raise ValueError("Введите числа во всех полях.")


def list_com_ports():
    try:
        from serial.tools import list_ports
        return [p.device for p in list_ports.comports()]
    except Exception:
        return []


# ===================== Каналы передачи =====================
class SockOut:
    def __init__(self, sock):
        self.sock = sock

    def send(self, data):
        self.sock.sendall(data)

    def close(self):
        try:
            self.sock.close()
        except OSError:
            pass


class SerialOut:
    def __init__(self, ser):
        self.ser = ser

    def send(self, data):
        self.ser.write(data)

    def close(self):
        try:
            self.ser.close()
        except Exception:
            pass


# ===================== Окно программы =====================
class App:
    def __init__(self, root):
        self.root = root
        root.title("NMEA Tools")
        root.protocol("WM_DELETE_WINDOW", self.close)
        self.thread = None
        self.stop = None
        self.had_error = False

        # переменные вкладки передачи
        self.lat = tk.StringVar(value="50.7472")
        self.lon = tk.StringVar(value="24.1589")
        self.mode = tk.StringVar(value="tcp")
        self.host = tk.StringVar(value="127.0.0.1")
        self.port = tk.StringVar(value="10110")
        self.listen = tk.BooleanVar(value=False)
        self.com = tk.StringVar(value="")
        self.baud = tk.StringVar(value="4800")
        self.status = tk.StringVar(value="Остановлено")

        # переменные вкладки корабля
        self.cam = {k: tk.StringVar() for k in ("latA", "lonA", "azA", "latB", "lonB", "azB")}
        for k, v in zip(("latA", "lonA", "azA", "latB", "lonB", "azB"),
                        ("50.0", "24.0", "45", "50.0", "24.04", "11")):
            self.cam[k].set(v)
        self.result = tk.StringVar(value="")
        self.ship = None

        self.nb = ttk.Notebook(root)
        self.nb.pack(fill="both", expand=True)
        self.tab1 = ttk.Frame(self.nb, padding=12)
        self.tab2 = ttk.Frame(self.nb, padding=12)
        self.nb.add(self.tab1, text="Передача NMEA")
        self.nb.add(self.tab2, text="Корабль по двум камерам")
        self.build_tab1()
        self.build_tab2()

    # ---------- вкладка 1 ----------
    def build_tab1(self):
        f = self.tab1
        ttk.Label(f, text="Широта (градусы):").grid(row=0, column=0, sticky="w", pady=2)
        ttk.Entry(f, textvariable=self.lat, width=20).grid(row=0, column=1, sticky="w")
        ttk.Label(f, text="Долгота (градусы):").grid(row=1, column=0, sticky="w", pady=2)
        ttk.Entry(f, textvariable=self.lon, width=20).grid(row=1, column=1, sticky="w")

        tcp = ttk.LabelFrame(f, text=" TCP ", padding=8)
        tcp.grid(row=2, column=0, columnspan=2, sticky="ew", pady=(10, 4))
        ttk.Radiobutton(tcp, text="Передавать по TCP", variable=self.mode,
                        value="tcp").grid(row=0, column=0, columnspan=2, sticky="w")
        ttk.Label(tcp, text="IP адрес:").grid(row=1, column=0, sticky="w", pady=2)
        ttk.Entry(tcp, textvariable=self.host, width=20).grid(row=1, column=1, sticky="w")
        ttk.Label(tcp, text="Порт:").grid(row=2, column=0, sticky="w", pady=2)
        ttk.Entry(tcp, textvariable=self.port, width=20).grid(row=2, column=1, sticky="w")
        ttk.Checkbutton(tcp, text="Ждать подключения (программа - сервер)",
                        variable=self.listen).grid(row=3, column=0, columnspan=2, sticky="w")

        com = ttk.LabelFrame(f, text=" COM-порт ", padding=8)
        com.grid(row=3, column=0, columnspan=2, sticky="ew", pady=4)
        ttk.Radiobutton(com, text="Передавать через COM-порт", variable=self.mode,
                        value="com").grid(row=0, column=0, columnspan=2, sticky="w")
        ttk.Label(com, text="Порт:").grid(row=1, column=0, sticky="w", pady=2)
        ports = list_com_ports()
        self.com.set(ports[0] if ports else "COM3")
        ttk.Combobox(com, textvariable=self.com, values=ports, width=18).grid(row=1, column=1, sticky="w")
        ttk.Label(com, text="Скорость:").grid(row=2, column=0, sticky="w", pady=2)
        ttk.Combobox(com, textvariable=self.baud, width=18,
                     values=["4800", "9600", "19200", "38400", "115200"]).grid(row=2, column=1, sticky="w")

        self.btn = ttk.Button(f, text="Старт", command=self.toggle)
        self.btn.grid(row=4, column=0, columnspan=2, sticky="ew", pady=(10, 4))
        ttk.Label(f, textvariable=self.status, wraplength=380).grid(row=5, column=0, columnspan=2, sticky="w")

        self.logbox = tk.Text(f, height=7, width=60, state="disabled")
        self.logbox.grid(row=6, column=0, columnspan=2, pady=(6, 0))

    def set_status(self, text):
        self.root.after(0, lambda: self.status.set(text))

    def log(self, text):
        def add():
            self.logbox.config(state="normal")
            self.logbox.insert("end", text + "\n")
            if int(self.logbox.index("end-1c").split(".")[0]) > 200:
                self.logbox.delete("1.0", "2.0")
            self.logbox.see("end")
            self.logbox.config(state="disabled")
        self.root.after(0, add)

    def toggle(self):
        if self.thread is not None and self.thread.is_alive():
            self.stop.set()
            return
        try:
            lat = num(self.lat.get())
            lon = num(self.lon.get())
            if not (-90 <= lat <= 90 and -180 <= lon <= 180):
                raise ValueError("Широта от -90 до 90, долгота от -180 до 180.")
            cfg = {"mode": self.mode.get(), "host": self.host.get().strip(),
                   "listen": self.listen.get(), "com": self.com.get().strip()}
            if cfg["mode"] == "tcp":
                cfg["port"] = int(self.port.get())
            else:
                cfg["baud"] = int(self.baud.get())
        except ValueError as e:
            self.status.set("Ошибка: %s" % e)
            return
        self.had_error = False
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self.worker, args=(lat, lon, cfg, self.stop), daemon=True)
        self.thread.start()
        self.btn.config(text="Стоп")

    def open_output(self, cfg, stop):
        if cfg["mode"] == "com":
            try:
                import serial
            except ImportError:
                raise RuntimeError("не установлен pyserial (pip install pyserial)")
            ser = serial.Serial(cfg["com"], cfg["baud"], timeout=1)
            self.set_status("Передача через %s, %s бод" % (cfg["com"], cfg["baud"]))
            return SerialOut(ser)

        if cfg["listen"]:
            srv = socket.socket()
            srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            srv.bind(("0.0.0.0", cfg["port"]))
            srv.listen(1)
            srv.settimeout(0.5)
            self.set_status("Жду подключения на порту %d..." % cfg["port"])
            try:
                while not stop.is_set():
                    try:
                        conn, addr = srv.accept()
                        self.set_status("Клиент подключился: %s" % addr[0])
                        return SockOut(conn)
                    except socket.timeout:
                        pass
            finally:
                srv.close()
            return None

        self.set_status("Подключаюсь к %s:%d..." % (cfg["host"], cfg["port"]))
        while not stop.is_set():
            try:
                sock = socket.create_connection((cfg["host"], cfg["port"]), timeout=3)
                self.set_status("Подключено, идёт передача")
                return SockOut(sock)
            except OSError:
                self.set_status("Нет соединения с %s:%d, повторяю..." % (cfg["host"], cfg["port"]))
                stop.wait(1.0)
        return None

    def worker(self, lat, lon, cfg, stop):
        out = None
        try:
            out = self.open_output(cfg, stop)
            while out is not None and not stop.is_set():
                data = build_nmea(lat, lon)
                out.send(data)
                self.log(data.decode().strip().replace("\r\n", "   "))
                stop.wait(1.0)
        except Exception as e:
            self.had_error = True
            self.set_status("Ошибка: %s" % e)
        finally:
            if out is not None:
                out.close()
            if not self.had_error:
                self.set_status("Остановлено")
            self.root.after(0, lambda: self.btn.config(text="Старт"))

    # ---------- вкладка 2 ----------
    def build_tab2(self):
        f = self.tab2
        ttk.Label(f, text="Известны координаты камер и азимут (градусы от севера) на корабль").grid(
            row=0, column=0, columnspan=4, sticky="w", pady=(0, 8))
        for col, (name, keys) in enumerate((("Камера A", ("latA", "lonA", "azA")),
                                            ("Камера B", ("latB", "lonB", "azB")))):
            box = ttk.LabelFrame(f, text=" %s " % name, padding=8)
            box.grid(row=1, column=col * 2, columnspan=2, sticky="n", padx=4)
            for r, (label, key) in enumerate(zip(("Широта", "Долгота", "Азимут на корабль"), keys)):
                ttk.Label(box, text=label + ":").grid(row=r, column=0, sticky="w", pady=2)
                ttk.Entry(box, textvariable=self.cam[key], width=14).grid(row=r, column=1)

        ttk.Button(f, text="Рассчитать", command=self.calc).grid(
            row=2, column=0, columnspan=4, sticky="ew", pady=(10, 4))
        ttk.Label(f, textvariable=self.result, justify="left", wraplength=420).grid(
            row=3, column=0, columnspan=4, sticky="w")
        self.send_btn = ttk.Button(f, text="Передать эти координаты в NMEA",
                                   command=self.to_tab1, state="disabled")
        self.send_btn.grid(row=4, column=0, columnspan=4, sticky="ew", pady=(8, 0))

    def calc(self):
        try:
            vals = [num(self.cam[k].get()) for k in ("latA", "lonA", "azA", "latB", "lonB", "azB")]
            c, angA, angB, angC, dA, dB, lat, lon = locate_ship(*vals)
        except ValueError as e:
            self.ship = None
            self.send_btn.config(state="disabled")
            self.result.set("Ошибка: %s" % e)
            return
        self.ship = (lat, lon)
        self.send_btn.config(state="normal")
        self.result.set(
            "Расстояние между камерами: %.1f м\n"
            "Углы: при A %.2f, при B %.2f, при корабле %.2f градусов\n"
            "От A до корабля: %.1f м\n"
            "От B до корабля: %.1f м\n"
            "Координаты корабля: широта %.6f, долгота %.6f" % (c, angA, angB, angC, dA, dB, lat, lon))

    def to_tab1(self):
        if self.ship:
            self.lat.set("%.6f" % self.ship[0])
            self.lon.set("%.6f" % self.ship[1])
            self.nb.select(self.tab1)

    def close(self):
        if self.stop is not None:
            self.stop.set()
        self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()
    App(root)
    root.mainloop()
