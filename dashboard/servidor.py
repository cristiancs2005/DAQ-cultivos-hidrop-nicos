"""
Dashboard del DAQ hidropónico - servidor local.

Universidad Nacional de Colombia - Ingeniería Electrónica
Autor: Cristian Castaño Saldarriaga

Hace de puente entre el DAQ (USB) y la página web (http://127.0.0.1:8770):
  - Lee el puerto serie. Las líneas "DAQ>{...}*XX" son mediciones (formato
    documentado en lib/telemetry/telemetry.h); el resto son mensajes de
    diagnóstico del firmware y se ignoran.
  - Pone la fecha y la hora a cada medición (el DAQ no tiene reloj).
  - Conserva las últimas 24 h en memoria y guarda todo en datos/daq_AAAA-MM-DD.csv.
  - Si el cable se desconecta, vuelve a conectarse solo.

Sólo es accesible desde este computador y no necesita Internet.
Requiere pyserial (ya viene con PlatformIO). Uso:
  python servidor.py              detecta el DAQ solo
  python servidor.py COM5         puerto fijo
  python servidor.py --simular    datos simulados, para probar sin la placa
"""
import argparse
import csv
import json
import math
import random
import threading
import time
import webbrowser
from collections import deque
from datetime import datetime, timedelta
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

import serial
import serial.tools.list_ports

HOST, PUERTO_HTTP = "127.0.0.1", 8770
VID_ESPRESSIF = 0x303A
PREFIJO = b"DAQ>"
VERSION_FORMATO = 2          # TELEMETRY_FORMAT_VERSION del firmware
HISTORIA_S = 24 * 3600
ESPERA_MEDICION_S = 35       # sin mediciones tras este tiempo, prueba otra placa conectada

CARPETA = Path(__file__).resolve().parent
CARPETA_DATOS = CARPETA / "datos"
ARCHIVOS_WEB = {
    "/": ("index.html", "text/html; charset=utf-8"),
    "/escudo_unal.png": ("escudo_unal.png", "image/png"),
}

# Campos de la línea USB, en el orden en que se envían a la página, y su columna en el CSV.
CAMPOS = {
    "ph": "ph",
    "ec": "conductividad_uS_cm",
    "t_aire": "temperatura_ambiente_C",
    "hr": "humedad_relativa_pct",
    "irr": "irradiancia_W_m2",
    "t_sol": "temperatura_solucion_C",
}
FORMATO_FECHA = "%Y-%m-%d %H:%M:%S"


def interpretar_linea(linea):
    """Devuelve la medición de una línea "DAQ>{...}*XX", o None si está dañada."""
    cuerpo, separador, suma = linea[len(PREFIJO):].strip().rpartition(b"*")
    if not separador:
        return None
    xor = 0
    for byte in cuerpo:
        xor ^= byte
    try:
        if xor != int(suma, 16):
            return None
        dato = json.loads(cuerpo)
    except ValueError:
        return None
    return dato if isinstance(dato, dict) and dato.get("v") == VERSION_FORMATO else None


class RegistroCSV:
    """Un archivo por día. Si el archivo está bloqueado (abierto en Excel), reintenta después."""

    def __init__(self):
        self.pendientes = []
        self.error = None

    @staticmethod
    def _archivo(fecha):
        return CARPETA_DATOS / f"daq_{fecha:%Y-%m-%d}.csv"

    def guardar(self, t, dato):
        fecha = datetime.fromtimestamp(t)
        fila = [fecha.strftime(FORMATO_FECHA)]
        fila += ["" if dato.get(c) is None else dato[c] for c in CAMPOS]
        fila.append(dato.get("fl", 0))
        self.pendientes.append((self._archivo(fecha), fila))
        try:
            while self.pendientes:
                archivo, fila = self.pendientes[0]
                CARPETA_DATOS.mkdir(exist_ok=True)
                nuevo = not archivo.exists()
                with archivo.open("a", newline="", encoding="utf-8") as f:
                    escritor = csv.writer(f)
                    if nuevo:
                        escritor.writerow(["fecha_hora", *CAMPOS.values(), "banderas"])
                    escritor.writerow(fila)
                self.pendientes.pop(0)
            self.error = None
        except OSError as e:
            self.error = f"No se pudo escribir {archivo.name} ({e.strerror}); se reintentará."

    def leer_ultimas_24h(self):
        ahora = datetime.now()
        limite = ahora - timedelta(seconds=HISTORIA_S)
        for dia in (ahora - timedelta(days=1), ahora):
            try:
                with self._archivo(dia).open(newline="", encoding="utf-8") as f:
                    for fila in csv.DictReader(f):
                        try:
                            fecha = datetime.strptime(fila["fecha_hora"], FORMATO_FECHA)
                            valores = [float(fila[c]) if fila[c] else None for c in CAMPOS.values()]
                            banderas = int(fila["banderas"])
                        except (KeyError, TypeError, ValueError):
                            continue  # fila incompleta (p. ej. por un corte de energía)
                        if limite <= fecha <= ahora:
                            yield fecha.timestamp(), valores, banderas
            except OSError:
                continue


class Daq:
    """Conexión con el DAQ (en un hilo propio) e historia de mediciones."""

    def __init__(self, puerto_fijo=None, simular=False):
        self.puerto_fijo = puerto_fijo
        self.simulado = simular
        self.sesion = str(time.time_ns())   # cambia si se reinicia el servidor
        self.conexion = "buscando"          # buscando | ocupado | conectado
        self.puerto = None
        self.equipo = None
        self.periodo = 5
        self.descartadas = 0
        self.seq = 0
        self.historia = deque()             # [seq, t, *CAMPOS, banderas]
        self.candado = threading.Lock()
        self.csv = None if simular else RegistroCSV()
        if self.csv:
            for t, valores, banderas in self.csv.leer_ultimas_24h():
                self._agregar(t, valores, banderas)
        threading.Thread(target=self._simular if simular else self._conectar, daemon=True).start()

    # ------------------------------------------------------------- mediciones
    def _agregar(self, t, valores, banderas):
        self.seq += 1
        self.historia.append([self.seq, round(t, 1), *valores, banderas])
        while self.historia and self.historia[0][1] < t - HISTORIA_S:
            self.historia.popleft()

    def procesar_linea(self, linea, t=None):
        """Registra una medición. Devuelve True si la línea era una medición válida."""
        inicio = linea.find(PREFIJO)
        if inicio < 0:
            return False
        dato = interpretar_linea(linea[inicio:])
        with self.candado:
            if dato is None:
                self.descartadas += 1
                return False
            t = t or time.time()
            self.equipo = dato.get("dev")
            self.periodo = dato.get("per") or self.periodo
            self._agregar(t, [dato.get(c) for c in CAMPOS], dato.get("fl", 0))
        if self.csv:
            self.csv.guardar(t, dato)
        return True

    # --------------------------------------------------------------- conexión
    def _candidatos(self):
        if self.puerto_fijo:
            return [self.puerto_fijo]
        return sorted(p.device for p in serial.tools.list_ports.comports() if p.vid == VID_ESPRESSIF)

    def _conectar(self):
        turno = 0
        while True:
            puertos = self._candidatos()
            if not puertos:
                self.conexion, self.puerto = "buscando", None
                time.sleep(1)
                continue
            self.puerto = puertos[turno % len(puertos)]
            turno += 1
            try:
                # DTR y RTS inactivos antes de abrir: así no se reinicia la placa.
                serie = serial.serial_for_url(self.puerto, do_not_open=True)
                serie.baudrate, serie.timeout = 115200, 0.5
                serie.dtr = serie.rts = False
                serie.open()
            except (serial.SerialException, OSError, ValueError):
                self.conexion = "ocupado"
                time.sleep(1)
                continue
            try:
                self.conexion = "conectado"
                self._leer(serie)
            except (serial.SerialException, OSError):
                self.conexion = "buscando"
            finally:
                serie.close()
            time.sleep(1)

    def _leer(self, serie):
        """Lee hasta que se desconecte. Si la placa nunca envía mediciones y hay
        otra conectada (p. ej. otro proyecto con ESP32), retorna para probarla."""
        resto = b""
        inicio = time.monotonic()
        es_el_daq = False
        while True:
            resto += serie.read(serie.in_waiting or 1)
            *lineas, resto = resto.split(b"\n")
            resto = resto[-4096:]
            for linea in lineas:
                es_el_daq |= self.procesar_linea(linea)
            if (not es_el_daq and time.monotonic() - inicio > ESPERA_MEDICION_S
                    and len(self._candidatos()) > 1):
                return

    # ------------------------------------------------------------- simulación
    def _simular(self):
        """Genera líneas con el mismo formato del firmware y las procesa igual."""
        self.conexion, self.puerto = "conectado", "simulación"
        inicio = time.time() - 2 * 3600
        n = 0
        while True:
            t = inicio + 5 * n
            time.sleep(max(0.0, t - time.time()))
            n += 1
            lenta = math.sin(2 * math.pi * t / 5400)
            sol = max(0.0, 620 + 180 * lenta + 60 * math.sin(t / 130) + random.gauss(0, 6))
            dato = {
                "v": VERSION_FORMATO, "dev": "daq01", "n": n, "up": 5 * n, "per": 5,
                "t_aire": round(24.5 + 2.1 * lenta + random.gauss(0, 0.03), 2),
                "hr": round(63 - 6 * lenta + random.gauss(0, 0.2), 1),
                "t_sol": round(21.2 + 0.6 * lenta, 2),
                "ph": round(6.1 + 0.12 * math.sin(t / 1900) + random.gauss(0, 0.008), 2),
                "ec": round(1450 + 45 * math.sin(t / 2600) + random.gauss(0, 3)),
                "irr": round(sol, 1), "fl": 63,
            }
            cuerpo = json.dumps(dato, separators=(",", ":")).encode()
            xor = 0
            for byte in cuerpo:
                xor ^= byte
            self.procesar_linea(PREFIJO + cuerpo + b"*%02X\r" % xor, t)

    # ----------------------------------------------------------------- página
    def instantanea(self, desde):
        with self.candado:
            nuevas = []
            for m in reversed(self.historia):
                if m[0] <= desde:
                    break
                nuevas.append(m)
            return {
                "sesion": self.sesion,
                "ahora": time.time(),
                "conexion": self.conexion,
                "puerto": self.puerto,
                "equipo": self.equipo,
                "periodo": self.periodo,
                "simulado": self.simulado,
                "descartadas": self.descartadas,
                "aviso": self.csv.error if self.csv else None,
                "campos": list(CAMPOS),
                "mediciones": nuevas[::-1],
            }


class Manejador(BaseHTTPRequestHandler):
    daq: Daq = None

    def log_message(self, *args):  # silencia el registro de cada petición
        pass

    def do_GET(self):
        url = urlparse(self.path)
        if url.path == "/api/datos":
            try:
                desde = int(parse_qs(url.query).get("desde", ["0"])[0])
            except ValueError:
                desde = 0
            cuerpo = json.dumps(self.daq.instantanea(desde), separators=(",", ":")).encode()
            self._responder(200, cuerpo, "application/json")
        elif url.path in ARCHIVOS_WEB:
            nombre, tipo = ARCHIVOS_WEB[url.path]
            self._responder(200, (CARPETA / nombre).read_bytes(), tipo)
        else:
            self._responder(404, b"No encontrado", "text/plain")

    def _responder(self, codigo, cuerpo, tipo):
        try:
            self.send_response(codigo)
            self.send_header("Content-Type", tipo)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(cuerpo)))
            self.end_headers()
            self.wfile.write(cuerpo)
        except ConnectionError:
            pass  # la página se cerró a mitad de la respuesta


class Servidor(ThreadingHTTPServer):
    allow_reuse_address = False   # en Windows permitiría dos servidores en el mismo puerto
    daemon_threads = True


def main():
    ap = argparse.ArgumentParser(description="Dashboard local del DAQ hidropónico")
    ap.add_argument("puerto", nargs="?", help="puerto serie, p. ej. COM5 (por defecto, automático)")
    ap.add_argument("--simular", action="store_true", help="usar datos simulados, sin la placa")
    ap.add_argument("--sin-navegador", action="store_true", help="no abrir el navegador")
    args = ap.parse_args()

    url = f"http://{HOST}:{PUERTO_HTTP}"
    try:
        servidor = Servidor((HOST, PUERTO_HTTP), Manejador)
    except OSError:
        print(f"El dashboard ya está abierto en otra ventana: {url}")
        if not args.sin_navegador:
            webbrowser.open(url)
        return

    Manejador.daq = Daq(args.puerto, args.simular)
    print(f"Dashboard del DAQ en {url}")
    print("Deje esta ventana abierta; ciérrela (o Ctrl+C) para terminar.")
    print("Cierre el Monitor Serie de VS Code: el puerto sólo admite un programa a la vez.")
    if not args.sin_navegador:
        threading.Timer(0.5, webbrowser.open, [url]).start()
    try:
        servidor.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
