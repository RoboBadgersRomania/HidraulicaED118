# Test relee: cate un impuls de 0.5 s pe SUS, apoi pe JOS (cu interlock).
# Se opreste intai serviciul:  sudo systemctl stop hidraulica
import RPi.GPIO as GPIO
import time

JOS = [21, 16]
SUS = [20, 12]

GPIO.setwarnings(False)
GPIO.setmode(GPIO.BCM)
for p in JOS + SUS:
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
    print("Gata")
finally:
    for p in JOS + SUS:
        GPIO.output(p, GPIO.LOW)
    GPIO.cleanup()
