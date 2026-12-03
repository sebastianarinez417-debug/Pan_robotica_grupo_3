import sys
import uselect
import neopixel
from machine import Pin, PWM
from time import ticks_ms, ticks_diff

TABLA = (0, 1, -1, 0, -1, 0, 0, 1, 1, 0, 0, -1, 0, -1, 1, 0)


class Encoder:
    def __init__(self, pin_a, pin_b):
        self.a = Pin(pin_a, Pin.IN, Pin.PULL_UP)
        self.b = Pin(pin_b, Pin.IN, Pin.PULL_UP)
        self.cuentas = 0
        self.prev = (self.a.value() << 1) | self.b.value()
        flancos = Pin.IRQ_RISING | Pin.IRQ_FALLING
        self.a.irq(trigger=flancos, handler=self._isr)
        self.b.irq(trigger=flancos, handler=self._isr)

    def _isr(self, pin):
        curr = (self.a.value() << 1) | self.b.value()
        self.cuentas += TABLA[(self.prev << 2) | curr]
        self.prev = curr


class Motor:
    def __init__(self, pin_in_a, pin_in_b, pin_en, invertir=False):
        self.i1 = Pin(pin_in_a, Pin.OUT)
        self.i2 = Pin(pin_in_b, Pin.OUT)
        self.en = PWM(Pin(pin_en))
        self.en.freq(1000)
        self.invertir = invertir
        self.parar()

    def mover(self, vel):
        if self.invertir:
            vel = -vel
        if vel > 0:
            self.i1.value(1)
            self.i2.value(0)
        elif vel < 0:
            self.i1.value(0)
            self.i2.value(1)
        else:
            self.i1.value(0)
            self.i2.value(0)
        self.en.duty_u16(int(min(abs(vel), 100) * 65535 / 100))

    def parar(self):
        self.i1.value(0)
        self.i2.value(0)
        self.en.duty_u16(0)


# CONFIGURACION FISICA
mot_der = Motor(14, 15, 9, invertir=True)
mot_izq = Motor(12, 13, 8, invertir=True)
enc_der = Encoder(3, 2)
enc_izq = Encoder(4, 5)

led1 = Pin(16, Pin.OUT, value=0)
led2 = Pin(17, Pin.OUT, value=0)
led3 = Pin(18, Pin.OUT, value=0)

NUM_LEDS = 8
tira_rgb = neopixel.NeoPixel(Pin(19), NUM_LEDS)

COLORES_RGB = {
    "IDLE": (0, 0, 40),  # Azul
    "MOVE": (0, 60, 0),  # Verde
    "SCAN": (60, 40, 0),  # Amarillo
    "ERR": (80, 0, 0),  # Rojo
    "DONE": (0, 60, 60),  # Cian
}

PERIODO_ENC_MS = 20
WATCHDOG_MS = 500

poll = uselect.poll()
poll.register(sys.stdin, uselect.POLLIN)

rx_buf = ""
last_enc_ms = ticks_ms()
last_pwm_ms = ticks_ms()
motores_activos = False


def set_rgb(estado):
    color = COLORES_RGB.get(estado, (0, 0, 0))
    for i in range(NUM_LEDS):
        tira_rgb[i] = color
    tira_rgb.write()


def procesar_linea(linea):
    global last_pwm_ms, motores_activos
    partes = linea.strip().split(",")
    if not partes:
        return

    cmd = partes[0]

    if cmd == "PWM" and len(partes) == 3:
        try:
            v_izq = int(partes[1])
            v_der = int(partes[2])
        except ValueError:
            return
        mot_izq.mover(v_izq)
        mot_der.mover(v_der)
        last_pwm_ms = ticks_ms()
        motores_activos = v_izq != 0 or v_der != 0

    elif cmd == "LEDS" and len(partes) == 4:
        led1.value(1 if partes[1] == "1" else 0)
        led2.value(1 if partes[2] == "1" else 0)
        led3.value(1 if partes[3] == "1" else 0)

    elif cmd == "RGB" and len(partes) == 2:
        set_rgb(partes[1])


try:
    set_rgb("IDLE")
    while True:
        while poll.poll(0):
            ch = sys.stdin.read(1)
            if ch == "\n":
                if rx_buf:
                    procesar_linea(rx_buf)
                    rx_buf = ""
            elif ch != "\r":
                if len(rx_buf) < 64:
                    rx_buf += ch
                else:
                    rx_buf = ""

        ahora = ticks_ms()

        if ticks_diff(ahora, last_enc_ms) >= PERIODO_ENC_MS:
            last_enc_ms = ahora
            print(f"ENC,{enc_izq.cuentas},{enc_der.cuentas}")

        if motores_activos and ticks_diff(ahora, last_pwm_ms) > WATCHDOG_MS:
            mot_izq.parar()
            mot_der.parar()
            motores_activos = False

finally:
    mot_izq.parar()
    mot_der.parar()
    led1.value(0)
    led2.value(0)
    led3.value(0)
    set_rgb("OFF")
