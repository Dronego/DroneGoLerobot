"""Reconstitution du script initial d'adressage (EEPROM).
À conserver à titre historique ; préférer v0.2 qui vérifie le verrou.
Un seul moteur physiquement connecté, démonté, sans charge ; alimentation adaptée.
"""
import serial, time, sys

if len(sys.argv) != 4:
    sys.exit("Usage : python servo_set_id.py /dev/cu.usbmodem... ancien_ID nouvel_ID")
PORT, old, new = sys.argv[1:]
old, new = int(old), int(new)
if not (0 <= old <= 253 and 0 <= new <= 253 and old != new):
    sys.exit("ID invalide")
if input("Confirmer un seul servo physique, couple désactivé. Saisir EEPROM : ") != "EEPROM":
    sys.exit("Annulé")

def send(ser, sid, instruction, params=()):
    packet = [sid, len(params) + 2, instruction] + list(params)
    ser.reset_input_buffer()
    ser.write(bytes([255, 255] + packet + [(~sum(packet)) & 255]))
    ser.flush()
    time.sleep(.05)
    return ser.read_all()

def ping(ser, sid):
    r = send(ser,sid,1)
    return len(r)==6 and r[:2]==b'\xff\xff' and r[2]==sid and r[3]==2 and r[4]==0 and r[5]==(~sum(r[2:5])&255)

with serial.Serial(PORT, 1000000, timeout=.1) as ser:
    if not ping(ser,old) or ping(ser,new):
        sys.exit("Adresse source absente ou cible occupée")
    send(ser,old,3,[55,0])
    time.sleep(.1)
    send(ser,old,3,[5,new])
    time.sleep(.2)
    if ping(ser,new):
        send(ser,new,3,[55,1])
    else:
        send(ser,old,3,[55,1])
    if ping(ser,new) and not ping(ser,old):
        print(f"ID {new} détecté ; vérifier verrou EEPROM et persistance après coupure.")
    else:
        sys.exit("ECHEC : rescanner et vérifier le verrou EEPROM")
