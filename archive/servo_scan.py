"""Reconstitution du script initial de scan validé le 27/12/2026.
Sélectionner le port réel en argument. Lecture seule.
"""
import serial, time, sys

if len(sys.argv) != 2:
    sys.exit("Usage : python servo_scan.py /dev/cu.usbmodem...")
PORT = sys.argv[1]
BAUD = 1000000
with serial.Serial(PORT, BAUD, timeout=0.1) as ser:
    time.sleep(0.2)
    print("Port ouvert :", PORT)
    print("Debit :", BAUD)
    found = []
    for servo_id in range(254):
        ser.reset_input_buffer()
        packet = [0xFF, 0xFF, servo_id, 0x02, 0x01]
        packet.append((~sum(packet[2:])) & 0xFF)
        ser.write(bytes(packet))
        ser.flush()
        r = ser.read(6)
        if len(r) == 6 and r[:2] == b'\xff\xff' and r[2] == servo_id and r[3] == 2 and r[5] == ((~sum(r[2:5])) & 0xFF):
            print(f"Servo detecte : ID {servo_id}")
            print("Reponse :", r.hex(" "))
            print("Code erreur :", r[4])
            found.append(servo_id)
    print("Identifiants detectes :", found)
