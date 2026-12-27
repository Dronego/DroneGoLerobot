"""Reconstitution simplifiée de DroneGo Servo Manager v0.1.
Lecture seule, port passé en argument. L'interface historique exacte est
sur le Mac de l'opérateur. Préférer v0.3 pour les essais actuels.
"""
import serial, time, json, threading, sys
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

if len(sys.argv) != 2:
    sys.exit("Usage : python servo_monitor.py /dev/cu.usbmodem...")
PORT = sys.argv[1]
BAUD = 1000000
data = []
lock = threading.Lock()

def read_register(ser, sid, addr, count):
    p = [sid,4,2,addr,count]
    ser.reset_input_buffer()
    ser.write(bytes([255,255]+p+[(~sum(p))&255]))
    ser.flush()
    r=ser.read(count+6)
    if len(r)!=count+6 or r[:2]!=b'\xff\xff' or r[2]!=sid or r[3]!=count+2 or r[-1]!=(~sum(r[2:-1])&255):
        return None
    return r[4],r[5:-1]

def signed(value, bit):
    return -(value & (bit-1)) if value & bit else value

def monitor():
    global data
    with serial.Serial(PORT,BAUD,timeout=.03) as ser:
        while True:
            result=[]
            for sid in range(1,7):
                response=read_register(ser,sid,56,15)
                item={'id':sid,'online':False}
                if response:
                    error,r=response
                    pos=signed(int.from_bytes(r[0:2],'little'),32768)
                    item.update(online=True,position=pos,angle=round(pos*360/4096,2),
                                speed_raw=signed(int.from_bytes(r[2:4],'little'),32768),
                                load_raw=signed(int.from_bytes(r[4:6],'little'),1024),
                                voltage=r[6]/10,temperature=r[7],
                                current_raw=int.from_bytes(r[13:15],'little'),error=error)
                result.append(item)
            with lock: data=result
            time.sleep(.1)

HTML='''<!doctype html><html lang="fr"><meta charset="utf-8"><title>DroneGo Servo Manager v0.1 (archive)</title>
<style>body{font:16px sans-serif;background:#101820;color:#eef3f6;max-width:1000px;margin:32px auto}#grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(240px,1fr));gap:16px}article{background:#1b2834;padding:16px;border-radius:12px}svg{display:block;width:120px;margin:auto}strong{font-size:30px}</style>
<h1>DroneGo Servo Manager v0.1</h1><p>Archive reconstituée · lecture seule</p><div id="grid"></div>
<script>async function refresh(){try{const d=await(await fetch('/data',{cache:'no-store'})).json();document.getElementById('grid').innerHTML=d.map(s=>`<article><h2>ID ${s.id}</h2>${s.online?`<svg viewBox="0 0 120 120"><circle cx="60" cy="60" r="52" stroke="#344655" stroke-width="5" fill="none"/><g transform="rotate(${s.angle} 60 60)"><line x1="60" y1="60" x2="60" y2="16" stroke="#54d99a" stroke-width="5"/></g></svg><strong>${s.angle}°</strong><p>Encodeur ${s.position} · ${s.voltage} V · ${s.temperature} °C</p><p>Charge ${s.load_raw} · Courant ${s.current_raw} · Vitesse ${s.speed_raw} · Erreur ${s.error}</p>`:'Hors ligne'}</article>`).join('')}catch(e){}setTimeout(refresh,200)}refresh()</script></html>'''

class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path=='/data':
            with lock: payload=json.dumps(data).encode()
            typ='application/json'
        elif self.path=='/':
            payload=HTML.encode();typ='text/html; charset=utf-8'
        else:
            self.send_error(404);return
        self.send_response(200)
        self.send_header('Content-Type',typ)
        self.send_header('Content-Length',str(len(payload)))
        self.end_headers();self.wfile.write(payload)
    def log_message(self,*args): pass

threading.Thread(target=monitor,daemon=True).start()
print("DroneGo Servo Manager v0.1 (archive) — http://127.0.0.1:8080")
ThreadingHTTPServer(('127.0.0.1',8080),Handler).serve_forever()
