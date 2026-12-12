# Test relee: cate un impuls de 0.5 s pe SUS, apoi pe JOS (cu interlock).
# Se opreste intai serviciul:  sudo systemctl stop hidraulica
# Third step: speed relay (GPIO 26) alone for 1 s, the motion relays stay OFF.
import RPi.GPIO as GPIO
import time

JOS = [21, 16]
SUS = [20, 12]
VITEZA = [26]     # speed relay: ON -> VFD at 25 Hz

GPIO.setwarnings(False)
GPIO.setmode(GPIO.BCM)
for p in JOS + SUS + VITEZA:
    GPIO.setup(p, GPIO.OUT, initial=GPIO.LOW)

def puls(pini, durata=0.5):
    for p in JOS + SUS:          # interlock: totul OFF inainte
        GPIO.output(p, GPIO.LOW)
    for p in pini:
        GPIO.output(p, GPIO.HIGH)
    time.sleep(durata)
    for p in pini:
        GPIO.output(p, GPIO.LOW)

try:
    input("Enter -> SUS 0.5 s")
    puls(SUS)
    input("Enter -> JOS 0.5 s")
    puls(JOS)
    input("Enter -> releu viteza (GPIO 26) 1 s")
    puls(VITEZA, 1.0)            # puls() switches SUS/JOS OFF first
    print("Gata")
finally:
    for p in JOS + SUS + VITEZA:
        GPIO.output(p, GPIO.LOW)
    GPIO.cleanup()
