from machine import Pin, PWM
from time import sleep, ticks_ms, ticks_diff

# ===== ELIGE LA PRUEBA =====
# 1 = encoders a mano | 2 = cada rueda con motor (en el aire) | 3 = avanzar 1 m (en el piso)
MODO = 3
# ===========================

TABLA = (0, 1, -1, 0,
        -1, 0, 0, 1,
         1, 0, 0, -1,
         0, -1, 1, 0)

class Encoder:
    def __init__(self, pin_a, pin_b):
        self.a = Pin(pin_a, Pin.IN, Pin.PULL_UP)
        self.b = Pin(pin_b, Pin.IN, Pin.PULL_UP)
        self.cuentas = 0
        self.invalidas = 0
        self.prev = (self.a.value() << 1) | self.b.value()
        flancos = Pin.IRQ_RISING | Pin.IRQ_FALLING
        self.a.irq(trigger=flancos, handler=self._isr)
        self.b.irq(trigger=flancos, handler=self._isr)

    def _isr(self, pin):
        curr = (self.a.value() << 1) | self.b.value()
        paso = TABLA[(self.prev << 2) | curr]
        if paso == 0 and curr != self.prev:
            self.invalidas += 1
        self.cuentas += paso
        self.prev = curr

class Motor:
    def __init__(self, pin_in_a, pin_in_b, pin_en, invertir=False):
        self.i1 = Pin(pin_in_a, Pin.OUT)
        self.i2 = Pin(pin_in_b, Pin.OUT)
        self.en = PWM(Pin(pin_en))
        self.en.freq(1000)
        self.invertir = invertir
        self.parar()

    def mover(self, vel):            # % con signo: positivo = adelante
        if self.invertir:
            vel = -vel
        if vel > 0:
            self.i1.value(1); self.i2.value(0)
        elif vel < 0:
            self.i1.value(0); self.i2.value(1)
        else:
            self.i1.value(0); self.i2.value(0)
        self.en.duty_u16(int(min(abs(vel), 100) * 65535 / 100))

    def parar(self):
        self.i1.value(0); self.i2.value(0)
        self.en.duty_u16(0)

# ===================== CONFIGURACIÓN FÍSICA =====================
mot_der = Motor(14, 15, 9, invertir=True)    # canal A = rueda DERECHA
mot_izq = Motor(12, 13, 8, invertir=True)    # canal B = rueda IZQUIERDA
enc_der = Encoder(3, 2)                      # GP2/GP3, A y B intercambiados
enc_izq = Encoder(4, 5)                      # GP4/GP5
# ================================================================

def parar_todo():
    mot_izq.parar()
    mot_der.parar()

def probar_rueda(nombre, motor, enc):
    print("-> se mueve la rueda", nombre)
    enc.cuentas = 0
    motor.mover(40); sleep(1); motor.parar(); sleep(0.5)
    adel = enc.cuentas
    enc.cuentas = 0
    motor.mover(-40); sleep(1); motor.parar(); sleep(0.5)
    atras = enc.cuentas
    ok = adel > 0 and atras < 0
    print("  ", nombre, "| adelante:", adel, "| atras:", atras,
          "| OK" if ok else "| REVISAR")

try:
    if MODO == 1:
        print("MODO 1: gira cada rueda a MANO hacia ADELANTE (cuentas deben SUBIR)")
        while True:
            print("IZQ:", enc_izq.cuentas, "  DER:", enc_der.cuentas)
            sleep(0.3)

    elif MODO == 2:
        print("MODO 2: ruedas en el aire. Empieza en 3 s")
        sleep(3)
        probar_rueda("IZQUIERDA", mot_izq, enc_izq)
        probar_rueda("DERECHA", mot_der, enc_der)

    elif MODO == 3:
        KP = 0.2           # ganancia de corrección
        BASE = 50          # velocidad base en %
        META = 2000        # cuentas objetivo (1 m con N = 408.3)
        TIMEOUT_MS = 8000

        print("MODO 3: avanza 1 m. Empieza en 3 s, suelta el robot en el piso")
        sleep(3)
        enc_izq.cuentas = 0
        enc_der.cuentas = 0
        err_max = 0
        t0 = ticks_ms()

        while (enc_izq.cuentas + enc_der.cuentas) / 2 < META:
            if ticks_diff(ticks_ms(), t0) > TIMEOUT_MS:
                print("TIMEOUT: no llegó a la meta, revisa encoders")
                break
            error = enc_izq.cuentas - enc_der.cuentas   # >0: la izquierda va adelantada
            if abs(error) > err_max:
                err_max = abs(error)
            mot_izq.mover(max(0, min(100, BASE - KP * error)))
            mot_der.mover(max(0, min(100, BASE + KP * error)))
            sleep(0.01)

        t_total = ticks_diff(ticks_ms(), t0)
        parar_todo()
        sleep(1.5)       # deja que termine de rodar
        print("Final -> izq:", enc_izq.cuentas, " der:", enc_der.cuentas,
              " dif:", enc_izq.cuentas - enc_der.cuentas)
        print("Error maximo durante el avance:", err_max, "cuentas")
        print("Tiempo en movimiento:", t_total, "ms")
finally:
    parar_todo()
