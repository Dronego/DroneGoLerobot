#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""DroneGo Servo Manager 0.3 — macOS / Python 3.9 / PySerial 3.5.
Lancement : python servo_manager.py ; simulation : python servo_manager.py --demo
Sources :
https://github.com/ftservo/FTServo_Arduino/blob/main/src/SMS_STS.h
https://github.com/ftservo/ftservo-wiki/blob/main/docs/en/reference/protocol/index.md
https://huggingface.co/docs/lerobot/so100
https://github.com/TheRobotStudio/SO-ARM100/blob/main/SO100.md
https://wiki.seeedstudio.com/robotics/soarm_physical_ai_course_chapter_6/
V0.3 : calibration du bras assemblé, aucun centrage ni écriture EEPROM.
Ne pas confondre avec zéro articulaire ou limites calibrées. Aucun offset modifié.
"""
import argparse
import os
import tempfile
import datetime
import json
import secrets
import threading
import time
from pathlib import Path
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

BAUD = 1000000
EXPECTED = set(range(1, 7))
NAMES = ['Base', 'Épaule', 'Coude', 'Inclinaison poignet', 'Rotation poignet', 'Pince']
LOGFILE = Path(__file__).resolve().with_name('servo_manager_v03.log')
CALFILE = Path(__file__).resolve().with_name('follower_calibration.json')
TOKEN = secrets.token_urlsafe(24)

def packet(sid, op, params=()):
    body = bytes([sid, len(params)+2, op]) + bytes(params)
    return b'\xff\xff' + body + bytes([~sum(body)&255])

def word(n):
    return int(n).to_bytes(2, 'little')

def u16(b, i=0):
    return int.from_bytes(b[i:i+2], 'little')

def signed(n, sign):
    return -(n & (sign-1)) if n & sign else n

def integer(d, key, lo, hi):
    val = d.get(key)
    if type(val) is not int or not lo <= val <= hi:
        raise ValueError(f'{key} : entier attendu entre {lo} et {hi}')
    return val

class Bus:
    def __init__(self, path):
        import serial
        self.ser = serial.Serial(path, BAUD, timeout=.004, write_timeout=.2, exclusive=True)

    def close(self):
        self.ser.close()

    def tx(self, sid, op, params=(), count=0, timeout=.045):
        self.ser.reset_input_buffer()
        self.ser.write(packet(sid, op, params))
        self.ser.flush()
        if sid == 254:
            return b'', 0
        deadline = time.monotonic() + timeout
        buf = bytearray()
        while time.monotonic() < deadline:
            buf.extend(self.ser.read(max(1, min(256, self.ser.in_waiting))))
            while len(buf) >= 4:
                start = buf.find(b'\xff\xff')
                if start < 0:
                    buf[:] = buf[-1:] if buf[-1] == 255 else b''
                    break
                del buf[:start]
                if len(buf) < 4:
                    break
                length = buf[3]
                if length < 2:
                    del buf[0]
                    continue
                total = length+4
                if len(buf) < total:
                    break
                frame = bytes(buf[:total])
                del buf[:total]
                if frame[2] == sid and length == count+2 and frame[-1] == (~sum(frame[2:-1])&255):
                    # Some adapters echo outgoing packets. A ping echo has instruction=1,
                    # and is ambiguous with voltage error; this tested Seeed adapter
                    # does not echo according to the user's v0.1 scans.
                    return frame[5:-1], frame[4]
        raise TimeoutError(f'ID {sid} : pas de réponse valide')

    def ping(self, sid):
        try:
            self.tx(sid, 1, timeout=.025)
            return True
        except TimeoutError:
            return False

    def read(self, sid, addr, count):
        return self.tx(sid, 2, [addr, count], count)

    def write(self, sid, addr, values):
        return self.tx(sid, 3, bytes([addr])+bytes(values))

class DemoBus:
    def __init__(self):
        self.reg = {}
        for sid in range(1, 7):
            r = bytearray(80)
            r[3:5] = word(777)
            r[5] = sid
            r[9:11] = word(0)
            r[11:13] = word(4095)
            r[42:44] = r[56:58] = word(2048+sid*25)
            r[55] = 1
            r[62:64] = bytes([50, 25])
            self.reg[sid] = r
    def close(self): pass
    def ping(self, sid): return sid in self.reg
    def read(self, sid, addr, count):
        if sid not in self.reg: raise TimeoutError(f'ID {sid} absent')
        return bytes(self.reg[sid][addr:addr+count]), 0
    def write(self, sid, addr, values):
        if sid == 254:
            for s in list(self.reg): self.write(s, addr, values)
            return b'', 0
        if sid not in self.reg: raise TimeoutError(f'ID {sid} absent')
        r = self.reg[sid]
        if addr == 5:
            if r[55]: raise ValueError('EEPROM verrouillée')
            self.reg[values[0]] = self.reg.pop(sid)
        r[addr:addr+len(values)] = bytes(values)
        if r[40] and addr in (40,41,42):
            r[56:58] = r[42:44]
        return b'', 0

class Manager:
    def __init__(self, demo=False, log=True, calpath=None):
        self.lock = threading.RLock()
        self.demo = demo
        self.log_enabled = log
        self.bus = None
        self.port = ''
        self.arm = 'Follower'
        self.allowed = False
        self.ids = set(EXPECTED)
        self.events = []
        self.last = []
        self.calpath = Path(calpath) if calpath is not None else (CALFILE.with_name('follower_calibration_demo.json') if demo else CALFILE)
        self.cal = {}
        self.cal_error = ''
        self.active_joint = None

    def log(self, msg):
        line = datetime.datetime.now().astimezone().isoformat(timespec='seconds')+' | '+msg
        self.events.append(line)
        self.events = self.events[-150:]
        if self.log_enabled:
            try:
                with LOGFILE.open('a', encoding='utf-8') as f: f.write(line+'\n')
            except OSError as exc:
                self.events.append('Journal disque indisponible : '+str(exc))

    def ports(self):
        if self.demo: return [{'device':'DEMO', 'label':'Simulation — aucun matériel'}]
        from serial.tools.list_ports import comports
        return [{'device':p.device, 'label':p.device+' — '+str(p.description)}
                for p in comports() if not p.device.startswith('/dev/tty.')]

    def connect(self, d):
        if self.bus: raise ValueError('Déconnecter le bus actuel avant de changer de port.')
        port = d.get('port')
        if port not in [p['device'] for p in self.ports()]:
            raise ValueError('Port non disponible ; actualiser la liste.')
        if d.get('arm') not in ('Leader','Follower'): raise ValueError('Bras invalide')
        self.bus = DemoBus() if self.demo else Bus(port)
        self.port, self.arm = port, d['arm']
        self.allowed = False
        self.ids = set(EXPECTED)
        self.active_joint = None
        self.cal = {}
        self.cal_error = ''
        if self.arm == 'Follower':
            try: self.load_cal()
            except Exception as exc:
                self.cal_error = str(exc)
                self.log('Calibration non chargée : '+self.cal_error)
        self.log(f'Connexion {self.arm} {port} ; lecture seule')

    def require(self):
        if not self.bus: raise ValueError('Connecter un bus.')

    def enable_required(self):
        self.require()
        if not self.allowed: raise ValueError('Commandes verrouillées : autoriser explicitement.')

    def read(self, sid, a, n):
        b, err = self.bus.read(sid,a,n)
        if err: raise ValueError(f'ID {sid} : statut erreur 0x{err:02X}')
        return b

    def write(self, sid, a, b):
        if not ((a == 40 and bytes(b) in (b'\x00',b'\x01')) or (a == 41 and len(b)==7)):
            raise ValueError('Écriture hors SRAM de commande interdite.')
        if self.arm == 'Leader' and not (a==40 and bytes(b)==b'\x00'):
            raise ValueError('Leader : aucune activation ni consigne.')
        _, err = self.bus.write(sid,a,b)
        if err: raise ValueError(f'ID {sid} : écriture {a}, statut 0x{err:02X}')

    def verify(self, sid, a, b):
        if self.read(sid,a,len(b)) != bytes(b):
            raise ValueError(f'ID {sid} : registre {a} non confirmé')

    def snapshot(self):
        result = []
        if not self.bus: return result
        for sid in sorted(self.ids):
            item = {'id':sid,'name':NAMES[sid-1] if sid in EXPECTED else 'Autre servo','online':False}
            try:
                block, error = self.bus.read(sid,40,31)
                item.update(online=True, torque=block[0], acc=block[1],
                    goal=signed(u16(block,2),32768), speed_goal=u16(block,6),
                    locked=block[15], pos=signed(u16(block,16),32768),
                    speed=signed(u16(block,18),32768), load=signed(u16(block,20),1024),
                    voltage=block[22]/10, temperature=block[23], status=block[25],
                    moving=bool(block[26]), current=u16(block,29), error=error)
                item['angle'] = round(item['pos']*360/4096,2)
            except Exception as exc:
                item['detail'] = str(exc)
            result.append(item)
        self.last = result
        return result

    def torque_off(self, sid):
        self.require()
        self.write(sid,40,[0])
        self.verify(sid,40,[0])
        self.log(f'ID {sid} : couple OFF vérifié')

    def stop(self):
        self.require()
        self.allowed = False
        problem = []
        try: self.write(254,40,[0])
        except Exception as exc: problem.append(str(exc))
        # Verify all expected / discovered addresses; no false claim of stop.
        checked = []
        for sid in sorted(self.ids):
            try:
                if self.bus.ping(sid):
                    self.torque_off(sid)
                    checked.append(sid)
                else: problem.append(f'ID {sid} absent/non vérifié')
            except Exception as exc: problem.append(f'ID {sid} : {exc}')
        msg = f'Couple OFF confirmé : {checked}. Non vérifiés : {problem or "aucun"}'
        self.log(msg)
        return msg

    def follower(self):
        self.enable_required()
        if self.arm != 'Follower':
            raise ValueError('Leader : lecture seule, aucun mouvement autorisé.')
        if self.cal_error:
            raise ValueError('Calibration illisible/incompatible : '+self.cal_error)

    def validate_doc(self, doc):
        if not isinstance(doc,dict) or doc.get('schema') != 1 or doc.get('port') != self.port or doc.get('arm') != 'Follower':
            raise ValueError('Fichier de calibration d’un autre port/bras ou schéma invalide.')
        joints = doc.get('joints')
        if not isinstance(joints,dict) or any(k not in [str(i) for i in EXPECTED] for k in joints):
            raise ValueError('Données articulaires invalides.')
        for c in joints.values():
            if not isinstance(c,dict) or set(c) != {'min','max','rest','reverse','validated'}:
                raise ValueError('Structure articulation invalide.')
            for k in ('min','max','rest'):
                if c[k] is not None and (type(c[k]) is not int or not 0 <= c[k] <= 4095):
                    raise ValueError('Position enregistrée invalide.')
            if type(c['reverse']) is not bool or type(c['validated']) is not bool:
                raise ValueError('Paramètre de calibration invalide.')
            lo,hi,rest=c['min'],c['max'],c['rest']
            if lo is not None and hi is not None and lo >= hi:
                raise ValueError('Limites incohérentes.')
            if rest is not None and ((lo is not None and rest < lo) or (hi is not None and rest > hi)):
                raise ValueError('Repos hors limites.')
            if c['validated'] and (None in (lo,hi,rest) or hi-lo < 2):
                raise ValueError('Calibration incomplète.')
        return joints

    def load_cal(self):
        if self.calpath.exists():
            self.cal = self.validate_doc(json.loads(self.calpath.read_text(encoding='utf-8')))
            self.log('Calibration JSON chargée pour '+self.port)

    def joint(self,sid):
        return dict(self.cal.get(str(sid), {'min':None,'max':None,'rest':None,'reverse':False,'validated':False}))

    def persist(self, sid, c):
        updated = dict(self.cal)
        updated[str(sid)] = c
        doc = {'schema':1,'arm':'Follower','port':self.port,'joints':updated,
               'updated':datetime.datetime.now().astimezone().isoformat(timespec='seconds')}
        self.validate_doc(doc)
        path = self.calpath
        # Same-directory atomic replace. No servo write.
        tmp = None
        try:
            with tempfile.NamedTemporaryFile(mode='w',encoding='utf-8',dir=path.parent,prefix='.cal-',delete=False) as f:
                tmp = f.name
                json.dump(doc,f,ensure_ascii=False,indent=2)
                f.flush()
                os.fsync(f.fileno())
            os.replace(tmp,path)
        finally:
            if tmp and os.path.exists(tmp): os.unlink(tmp)
        self.cal = updated

    def position_info(self, sid):
        self.follower()
        if sid not in EXPECTED: raise ValueError('ID hors articulations F1 à F6.')
        # Require full bus healthy and stationary before any new move.
        rows = self.snapshot()
        for i in EXPECTED:
            item = next((r for r in rows if r['id']==i),{})
            if not item.get('online') or item.get('error') or item.get('status') or not item.get('locked'):
                raise ValueError(f'ID {i} : communication, défaut ou EEPROM non verrouillée.')
            if item.get('moving'):
                raise ValueError(f'ID {i} encore en mouvement ; attendre.')
            if item.get('torque') and abs(item['pos']-item['goal']) > 8:
                raise ValueError(f'ID {i} : consigne non atteinte ; soutenir le bras, vérifier la charge.')
        if self.read(sid,33,1)[0] != 0:
            raise ValueError('Mode position 0 requis.')
        limits = self.read(sid,9,4)
        lo, hi = u16(limits), u16(limits,2)
        pos = signed(u16(self.read(sid,56,2)),32768)
        if not 0 <= lo < hi <= 4095 or not lo <= pos <= hi:
            raise ValueError('Position/limites EEPROM incompatibles.')
        c = self.joint(sid)
        if c['min'] is not None: lo=max(lo,c['min'])
        if c['max'] is not None: hi=min(hi,c['max'])
        if lo > hi or not lo <= pos <= hi:
            raise ValueError('Position hors limites logicielles ; vérifier la calibration.')
        return pos, lo, hi

    def target(self, sid, pos, speed, acc):
        self.write(sid,41,bytes([acc])+word(pos)+word(0)+word(speed))
        self.verify(sid,41,bytes([acc])+word(pos)+word(0)+word(speed))

    def torque_on(self, sid, d):
        if d.get('confirm') != 'COUPLE': raise ValueError('Confirmation COUPLE requise.')
        pos, _, _ = self.position_info(sid)
        if self.read(sid,40,1)[0] != 0: raise ValueError('Couple déjà actif.')
        try:
            self.target(sid,pos,50,5)
            self.write(sid,40,[1])
            self.verify(sid,40,[1])
        except Exception:
            self.allowed = False
            self.log('Activation non confirmée ; soutenir le bras et couper la puissance si nécessaire.')
            raise
        self.log(f'ID {sid} : couple ON, maintien à {pos}')

    def move(self, sid, d):
        pos, lo, hi = self.position_info(sid)
        if self.active_joint != sid: raise ValueError('Sélectionner cette articulation pour le mouvement.')
        if self.read(sid,40,1)[0] != 1: raise ValueError('Activer le couple individuellement.')
        speed = integer(d,'speed',1,100)
        acc = integer(d,'acc',1,10)
        c = self.joint(sid)
        kind = d.get('action')
        if kind == 'jog':
            delta = integer(d,'delta',-100,100)
            if delta not in (-100,-50,-10,-1,1,10,50,100):
                raise ValueError('Incrément non autorisé.')
            goal=pos + (-delta if c['reverse'] else delta)
        elif kind == 'move':
            if not c['validated']: raise ValueError('Consignes absolues : valider la calibration avant usage.')
            goal=integer(d,'goal',0,4095)
        elif kind == 'rest':
            if not c['validated']: raise ValueError('Repos : calibration validée requise.')
            goal=pos+max(-100,min(100,c['rest']-pos))
        else: raise ValueError('Mouvement inconnu.')
        if abs(goal-pos) > 100 or not lo <= goal <= hi:
            raise ValueError(f'Consigne {goal} interdite : limites {lo}..{hi}, incrément max 100.')
        try:
            self.target(sid,goal,speed,acc)
        except Exception:
            self.allowed = False
            self.log('Consigne non confirmée ; soutenir le bras, contrôler la puissance.')
            raise
        self.log(f'F{sid} : {kind}, {pos} → {goal}, vitesse {speed}, acc {acc}')
        return f'F{sid} : consigne {goal} relue. Vérifier la position et le dégagement.'

    def calibrate(self,sid,d):
        self.follower()
        if sid not in EXPECTED: raise ValueError('Articulation inconnue.')
        c=self.joint(sid)
        a=d.get('action')
        if a=='reset':
            if d.get('confirm')!='REINITIALISER': raise ValueError('Confirmation requise.')
            c={'min':None,'max':None,'rest':None,'reverse':False,'validated':False}
        elif a=='capture':
            if c['validated']: raise ValueError('Réinitialiser la calibration avant modification.')
            key=d.get('point')
            if key not in ('min','max','rest'): raise ValueError('Point inconnu.')
            # Capture only the actual settled position, never a setpoint.
            pos, _, _=self.position_info(sid)
            c[key]=pos
        elif a=='reverse':
            if c['validated']: raise ValueError('Réinitialiser avant inversion.')
            if type(d.get('value')) is not bool: raise ValueError('Sens invalide.')
            c['reverse']=d['value']
        elif a=='validate':
            if d.get('confirm')!='VALIDER': raise ValueError('Confirmation requise.')
            self.position_info(sid)
            c['validated']=True
        else: raise ValueError('Calibration inconnue.')
        self.persist(sid,c)
        self.log(f'F{sid} : calibration {a} sauvegardée {c}')
        return f'F{sid} : calibration enregistrée dans {self.calpath.name}.'

    def action(self, d):
        with self.lock:
            a = d.get('action')
            if a == 'connect': self.connect(d)
            elif a == 'disconnect':
                self.require()
                self.bus.close(); self.bus = None; self.allowed = False; self.port = ''
                self.active_joint=None
                self.log('Déconnexion ; aucun ordre de couple envoyé.')
            elif a == 'scan':
                # Short scan of the six assigned IDs only: avoid blocking an OFF
                # request behind a full 254-ID scan while the arm is powered.
                self.require()
                found=[i for i in sorted(EXPECTED) if self.bus.ping(i)]
                self.log('Scan F1..F6 : '+str(found))
                return found
            elif a == 'arm':
                self.require()
                if self.arm != 'Follower': raise ValueError('Leader : lecture seule.')
                if self.cal_error: raise ValueError(self.cal_error)
                if d.get('confirm') != 'AUTORISER': raise ValueError('Confirmation requise.')
                self.allowed = True
                self.active_joint=None
                self.log('Commandes autorisées explicitement')
            elif a == 'lock':
                self.allowed = False
                self.active_joint=None
                self.log('Commandes verrouillées ; couple inchangé')
            elif a == 'stop':
                self.active_joint=None
                return self.stop()
            elif a in ('off','on','select','jog','move','rest','capture','reverse','validate','reset'):
                sid = integer(d,'id',1,6)
                self.require()
                if a == 'off': self.torque_off(sid)
                elif a == 'on': self.torque_on(sid,d)
                elif a == 'select':
                    self.follower()
                    self.active_joint=sid
                    self.log(f'F{sid} sélectionné ; aucun mouvement.')
                elif a in ('jog','move','rest'): return self.move(sid,d)
                else: return self.calibrate(sid,d)
            else: raise ValueError('Action inconnue ou interdite en v0.3 (EEPROM et centrage désactivés).')
            return 'OK'

    def state(self):
        with self.lock:
            return {'demo':self.demo,'port':self.port,'arm':self.arm,
                'allowed':self.allowed,'servos':self.snapshot(),'log':self.events[-30:],
                'cal':self.cal if self.arm=='Follower' else {}, 'cal_error':self.cal_error,
                'active_joint':self.active_joint,'calfile':self.calpath.name}

HTML = r'''<!doctype html>
<html lang="fr"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>DroneGo Servo Manager 0.3</title>
<style>
:root{color-scheme:dark;--bg:#101820;--panel:#192832;--edge:#30444f;--muted:#a1b4bd;--green:#54d99a;--blue:#8ac8fa}
*{box-sizing:border-box}body{background:var(--bg);color:#eaf1f4;font:15px system-ui,sans-serif;max-width:1280px;margin:auto;padding:24px}h1{font-size:27px;margin:0}h2{font-size:17px;margin:0 0 12px}h3{font-size:15px;margin:0}.muted,small{color:var(--muted)}
header{display:flex;align-items:center;justify-content:space-between;flex-wrap:wrap;gap:12px;margin-bottom:20px}.panel,.card{background:var(--panel);border:1px solid var(--edge);border-radius:12px;padding:16px}.panel{margin-bottom:14px}.row{display:flex;gap:10px;align-items:center;flex-wrap:wrap}.spread{justify-content:space-between}label{display:flex;flex-direction:column;gap:5px;font-size:12px;color:var(--muted)}button,input,select{font:inherit;background:#101b23;color:#edf4f7;border:1px solid #485d6a;border-radius:7px;padding:8px}button{cursor:pointer}button:hover{border-color:var(--blue)}button:disabled{opacity:.42;cursor:not-allowed}button.primary{background:#1b553e;border-color:#408965}button.stop{background:#a52a35;border-color:#f27178;font-weight:700}input[type=number]{width:90px}select{max-width:100%}.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(280px,1fr));gap:14px}.dial{width:128px;height:128px;display:block;margin:auto}.angle{text-align:center;font-size:29px;font-weight:650;font-variant-numeric:tabular-nums}.meta{display:grid;grid-template-columns:1fr 1fr;gap:5px 12px;margin:12px 0;font-size:13px}.meta div{border-bottom:1px solid var(--edge);padding:5px 0;display:flex;justify-content:space-between;gap:4px}.ok{color:var(--green)}.bad{color:#ff9797}.warn{color:#ffd18e}.controls{border-top:1px solid var(--edge);padding-top:12px;margin-top:12px}.status{padding:10px;border-left:3px solid var(--blue);background:#14232e;margin-bottom:14px;white-space:pre-wrap;overflow-wrap:anywhere}pre{white-space:pre-wrap;max-height:250px;overflow:auto;font-size:12px}a{color:var(--blue)}details{margin-top:14px}summary{cursor:pointer}.inputrow{display:flex;gap:8px;flex-wrap:wrap}.inputrow label{flex:1} .inputrow input{width:100%}
</style></head><body>
<header><div><h1>DroneGo Servo Manager <small>v0.3</small></h1><div class="muted">SO-ARM100 Pro · Feetech STS3215 · 1 Mbit/s</div></div><div id="mode" class="warn">Lecture seule</div></header>
<div class="panel"><div class="row"><label>Bras<select id="arm"><option>Follower</option><option>Leader</option></select></label><label>Port USB<select id="port"></select></label><button id="refresh">Actualiser</button><button id="connect" class="primary">Connecter</button><button id="disconnect">Déconnecter</button><button id="scan">Vérifier ID 1–6</button></div><div class="row" style="margin-top:12px"><button id="unlock">Autoriser les commandes</button><button id="lock">Verrouiller les commandes</button><button id="stop" class="stop">COUPLE OFF — TOUS</button></div><p class="muted" style="margin-bottom:0">Un seul bus à la fois. Soutenir le bras avant de libérer le couple (risque de chute). Couper la puissance en cas de danger ; le bouton logiciel dépend du bus USB.</p></div>
<div class="status" id="message" role="status">Choisir le port, puis connecter.</div>
<div class="row spread" style="margin-bottom:12px"><h2 id="title">Servomoteurs</h2><span id="counts" class="muted">Non connecté</span></div>
<div class="grid" id="cards"></div>
<div class="panel"><h2>Calibration Follower</h2><p class="muted">Fixer et soutenir le bras. Autoriser les commandes, sélectionner un axe, activer son couple, puis avancer par petits pas. Garder une marge avant les butées et collisions ; ne jamais rechercher une butée sous effort. Capturer MIN, MAX et REPOS à partir de positions réellement atteintes, puis valider. Les limites sont numériques et non une garantie de dégagement entre axes. Aucun centrage automatique ni écriture EEPROM dans cette version.</p><div id="calstatus" class="muted"></div><p><a href="https://huggingface.co/docs/lerobot/so100" target="_blank" rel="noopener">Guide SO-100</a></p></div>
<details class="panel" open><summary>Journal des opérations</summary><pre id="log"></pre></details>
<script>
const $=id=>document.getElementById(id), token="__TOKEN__";
let state={port:'',allowed:false,servos:[]},busy=false, failed=false;
function msg(t){$('message').textContent=t}
async function request(path,data){
 const r=await fetch(path,{method:data?'POST':'GET',headers:data?{'Content-Type':'application/json','X-Servo-Token':token}:{},body:data?JSON.stringify(data):undefined,cache:'no-store'});
 const j=await r.json();if(!r.ok)throw Error(j.error||'Erreur HTTP');return j
}
async function act(action, data={}){
 if(busy)return;busy=true;updateButtons();msg('Commande en cours…');
 try{const j=await request('/api/action',{action,...data});msg(typeof j.result==='string'?j.result:JSON.stringify(j.result));await poll(true)}
 catch(e){msg('Erreur : '+e.message);await poll(true)}finally{busy=false;updateButtons()}
}
async function ports(){
 try{const list=await request('/api/ports');const old=$('port').value;$('port').replaceChildren();for(const p of list){const o=new Option(p.label,p.device);$('port').add(o)}if(list.some(p=>p.device===old))$('port').value=old;
 else {const preferred=list.find(p=>p.device.includes('usbmodem')||p.device==='DEMO');if(preferred)$('port').value=preferred.device}}
 catch(e){msg(e.message)}
}
function confirmText(text,word){return prompt(text+'\nSaisir '+word+' pour confirmer.')===word}
$('refresh').onclick=ports;$('connect').onclick=()=>act('connect',{port:$('port').value,arm:$('arm').value});
$('disconnect').onclick=()=>{if(confirm('Déconnecter ne désactive pas le couple. Bras soutenu et couple OFF ?'))act('disconnect')};
$('scan').onclick=()=>act('scan');$('unlock').onclick=()=>{if(confirmText('Vérifier physiquement que ce port est celui du Follower (les deux bras ont les mêmes ID), soutenir le bras, dégager la course et vérifier la tension. Aucune commande automatique.','AUTORISER'))act('arm',{confirm:'AUTORISER'})};
$('lock').onclick=()=>act('lock');
$('stop').onclick=async()=>{if(!confirm('Libérer tous les axes ? Soutenir le bras : il peut tomber.'))return;
try{const r=await request('/api/action',{action:'stop'});msg(r.result);await poll(true)}catch(e){msg('OFF NON CONFIRMÉ : '+e.message)}};

function build(s){
 const el=document.createElement('article');el.className='card';el.id='card'+s.id;
 el.innerHTML='<div class="row spread"><h3></h3><span class="online"></span></div><svg class="dial" viewBox="0 0 120 120"><circle cx="60" cy="60" r="52" stroke="#405663" stroke-width="5" fill="none"/><g class="needle"><line x1="60" y1="60" x2="60" y2="12" stroke="#54d99a" stroke-width="5" stroke-linecap="round"/></g><circle cx="60" cy="60" r="5" fill="#eaf1f4"/></svg><div class="angle">—</div><div class="meta"></div><div class="controls"><div class="row"><button class="select">Sélectionner F'+s.id+'</button><button class="on">Couple ON</button><button class="off">Couple OFF</button></div><div class="inputrow" style="margin:10px 0"><label>Vitesse brute<input class="speed" type="number" min="1" max="100" value="50"></label><label>Accélération brute<input class="acc" type="number" min="1" max="10" value="5"></label></div><div class="jog row"></div><p class="muted tiny">Incréments en pas (100 = 8,79°)</p><div class="calzone"><div class="caltext"></div><svg viewBox="0 0 300 30" width="100%" aria-label="Course encodeur"><rect x="5" y="12" width="290" height="6" rx="3" fill="#50636f"/><rect class="range" x="5" y="12" width="0" height="6" fill="#54d99a"/><line class="mark" x1="150" x2="150" y1="4" y2="26" stroke="#fff" stroke-width="2"/></svg><div class="row"><button class="capture" data-point="min">Capturer MIN</button><button class="capture" data-point="max">Capturer MAX</button><button class="capture" data-point="rest">Capturer REPOS</button></div><div class="row" style="margin:8px 0"><label style="flex-direction:row;align-items:center"><input class="reverse" type="checkbox"> Sens inversé</label><button class="validate">Valider</button><button class="reset">Réinitialiser</button></div><div class="row"><label>Consigne brute<input class="goal" type="number" min="0" max="4095" value="2048"></label><button class="move">Déplacer</button><button class="rest">Vers repos (100 pas max)</button></div></div></div>';
 const q=sel=>el.querySelector(sel);
 q('h3').textContent='ID '+s.id+' · '+s.name;
 const args=()=>({id:s.id,goal:Number(q('.goal').value),speed:Number(q('.speed').value),acc:Number(q('.acc').value)});
 q('.select').onclick=()=>act('select',{id:s.id});
 q('.on').onclick=()=>{if(confirmText('Le moteur peut bouger. Soutenir le bras, dégager la course et vérifier les câbles.','COUPLE'))act('on',{id:s.id,confirm:'COUPLE'})};
 q('.off').onclick=()=>{if(confirm('Soutenir la charge avant libération du couple. Continuer ?'))act('off',{id:s.id})};
 for(const n of [-100,-50,-10,-1,1,10,50,100]){const b=document.createElement('button');b.textContent=(n>0?'+':'')+n;b.className='jogbtn';b.onclick=()=>act('jog',{...args(),delta:n});q('.jog').append(b)}
 q('.move').onclick=()=>{if(confirm('Déplacer vers cette consigne brute ?'))act('move',args())};
 q('.rest').onclick=()=>act('rest',args());
 for(const b of el.querySelectorAll('.capture'))b.onclick=()=>act('capture',{id:s.id,point:b.dataset.point});
 q('.reverse').onchange=e=>act('reverse',{id:s.id,value:e.target.checked});
 q('.validate').onclick=()=>{if(confirmText('Les deux limites ont été vérifiées avec une marge de sécurité, ainsi que le repos ?','VALIDER'))act('validate',{id:s.id,confirm:'VALIDER'})};
 q('.reset').onclick=()=>{if(confirmText('Effacer les limites logicielles de cette articulation ? Aucun mouvement.','REINITIALISER'))act('reset',{id:s.id,confirm:'REINITIALISER'})};
 $('cards').append(el);return el
}
function render(){
 $('mode').textContent=(state.demo?'SIMULATION · ':'')+(state.allowed?'Commandes autorisées':'Lecture seule');
 $('mode').className=state.allowed?'ok':'warn';
 $('calstatus').textContent=state.cal_error?'Calibration bloquée : '+state.cal_error:(state.port&&state.arm==='Follower'?Object.values(state.cal||{}).filter(c=>c.validated).length+' / 6 validées · '+state.calfile+' · axe sélectionné : '+(state.active_joint?'F'+state.active_joint:'aucun'):'Leader : lecture seule.');
 $('title').textContent=state.port?'Bus '+state.arm:'Servomoteurs';
 $('counts').textContent=state.port?state.servos.filter(s=>s.online).length+' / '+state.servos.length+' détectés':'Non connecté';
 const ids=state.servos.map(s=>'card'+s.id);for(const el of [...$('cards').children])if(!ids.includes(el.id))el.remove();
 for(const s of state.servos){const el=$('card'+s.id)||build(s),q=sel=>el.querySelector(sel);
 q('.online').textContent=s.online?(s.torque?'Couple ON':'Couple OFF'):'Hors ligne';q('.online').className='online '+(s.online?(s.torque?'warn':'ok'):'bad');
 const c=(state.cal||{})[s.id]||{};
 q('.caltext').textContent=(c.validated?'✓ Calibré':'Non validé')+' · MIN '+(c.min??'—')+' · MAX '+(c.max??'—')+' · REPOS '+(c.rest??'—');
 q('.caltext').className='caltext '+(c.validated?'ok':'warn');
 q('.reverse').checked=!!c.reverse;
 q('.select').textContent=state.active_joint===s.id?'✓ Axe actif':'Sélectionner F'+s.id;
 el.style.borderColor=state.active_joint===s.id?'#54d99a':'';
 const x=v=>5+290*v/4095, l=c.min??0,h=c.max??4095;
 q('.range').setAttribute('x',x(l));q('.range').setAttribute('width',c.min!=null&&c.max!=null?Math.max(0,x(h)-x(l)):0);
 q('.mark').setAttribute('x1',x(s.online?s.pos:0));q('.mark').setAttribute('x2',x(s.online?s.pos:0));
 q('.angle').textContent=s.online?s.angle.toFixed(2)+'°':'—';q('.needle').setAttribute('transform','rotate('+(s.online?s.angle:0)+' 60 60)');
 const fields=s.online?[['Encodeur',s.pos],['Consigne',s.goal],['Angle relatif au repos',c.rest==null?'—':((s.pos-c.rest)*(c.reverse?-1:1)*360/4096).toFixed(2)+'°'],['Tension',s.voltage.toFixed(1)+' V'],['Température',s.temperature+' °C'],['Vitesse brute',s.speed],['Charge brute',s.load],['Courant brut',s.current],['Mouvement',s.moving?'Oui':'Non'],['Erreur / statut',s.error+' / '+s.status],['EEPROM',s.locked?'Verrouillée':'Déverrouillée']]:[['Réponse','Absente']];
 q('.meta').replaceChildren(...fields.map(([k,v])=>{const d=document.createElement('div'),a=document.createElement('span'),b=document.createElement('b');a.textContent=k;b.textContent=v;d.append(a,b);return d}));
 }
 $('log').textContent=state.log.join('\n');updateButtons()
}
function updateButtons(){
 const connected=!!state.port, locked=busy||failed, follower=state.arm==='Follower'&&!state.cal_error, can=connected&&follower&&state.allowed&&!locked;
 for(const id of ['refresh','connect','port','arm'])$(id).disabled=locked||connected;
 for(const id of ['disconnect','scan','lock'])$(id).disabled=locked||!connected;
 $('unlock').disabled=locked||!connected||!follower||state.allowed;
 $('stop').disabled=!connected;
 for(const s of state.servos){const el=$('card'+s.id);if(!el)continue;const q=x=>el.querySelector(x),c=(state.cal||{})[s.id]||{}, healthy=s.online&&!s.error&&!s.status&&!s.moving, selected=state.active_joint===s.id;
 q('.select').disabled=!can||!healthy||selected;
 q('.off').disabled=locked||!s.online;q('.on').disabled=!can||!healthy||s.torque!==0;
 const jog=!can||!healthy||!selected||s.torque!==1;
 for(const b of el.querySelectorAll('.jogbtn'))b.disabled=jog;
 for(const b of el.querySelectorAll('.capture'))b.disabled=!can||!healthy||!!c.validated;
 q('.reverse').disabled=!can||!!c.validated;
 q('.validate').disabled=!can||!healthy||!!c.validated||c.min==null||c.max==null||c.rest==null;
 q('.reset').disabled=!can;
 q('.move').disabled=jog||!c.validated;q('.rest').disabled=jog||!c.validated;
 }
}
async function poll(force=false){
 if(busy&&!force)return;
 try{state=await request('/api/state');failed=false;render()}catch(e){failed=true;msg('Communication avec le serveur interrompue : '+e.message);updateButtons()}
}
(async function loop(){await poll();setTimeout(loop,400)})();
ports();
</script></body></html>'''

def make_handler(manager, port):
    class Handler(BaseHTTPRequestHandler):
        def send_data(self, code, payload, typ='application/json'):
            if not isinstance(payload, bytes):
                payload = json.dumps(payload,ensure_ascii=False).encode('utf-8')
            self.send_response(code)
            self.send_header('Content-Type',typ+'; charset=utf-8')
            self.send_header('Content-Length',str(len(payload)))
            self.send_header('Cache-Control','no-store')
            self.send_header('X-Content-Type-Options','nosniff')
            self.end_headers()
            self.wfile.write(payload)
        def do_GET(self):
            if self.headers.get('Host') not in (f'127.0.0.1:{port}',f'localhost:{port}'):
                return self.send_data(403,{'error':'Hôte non autorisé'})
            try:
                if self.path=='/': return self.send_data(200,HTML.replace('__TOKEN__',TOKEN).encode(),'text/html')
                if self.path=='/api/state': return self.send_data(200,manager.state())
                if self.path=='/api/ports': return self.send_data(200,manager.ports())
                self.send_data(404,{'error':'Page inconnue'})
            except Exception as exc: self.send_data(500,{'error':str(exc)})
        def do_POST(self):
            if (self.path!='/api/action' or self.headers.get('X-Servo-Token')!=TOKEN or
                self.headers.get('Origin') not in (f'http://127.0.0.1:{port}',f'http://localhost:{port}') or
                self.headers.get('Host') not in (f'127.0.0.1:{port}',f'localhost:{port}')):
                return self.send_data(403,{'error':'Requête non autorisée'})
            try:
                n=int(self.headers.get('Content-Length','0'))
                if not 0<n<=4096: raise ValueError('Requête invalide')
                d=json.loads(self.rfile.read(n))
                result=manager.action(d)
                self.send_data(200,{'result':result})
            except Exception as exc:
                with manager.lock: manager.log('ERREUR : '+str(exc))
                self.send_data(400,{'error':str(exc)})
        def log_message(self,*args): pass
    return Handler

def self_test():
    assert packet(1,1)==bytes.fromhex('ff ff 01 02 01 fb')
    with tempfile.TemporaryDirectory() as td:
        path=Path(td)/'test.json'
        m=Manager(True,False,path)
        def act(action,**d): return m.action(dict(action=action,**d))
        def reject(action,**d):
            try: act(action,**d)
            except ValueError: return
            raise AssertionError('Action acceptée : '+action)
        act('connect',port='DEMO',arm='Leader')
        reject('arm',confirm='AUTORISER')
        reject('on',id=1,confirm='COUPLE')
        assert all(r[40]==0 for r in m.bus.reg.values())
        act('disconnect')
        act('connect',port='DEMO',arm='Follower')
        reject('on',id=1,confirm='COUPLE')
        act('arm',confirm='AUTORISER')
        reject('center',id=1,confirm='SERVO LIBRE')
        reject('id',id=1,new=9,confirm='EEPROM')
        act('on',id=1,confirm='COUPLE')
        reject('jog',id=1,delta=10,speed=50,acc=5)
        act('select',id=1)
        p=u16(m.bus.reg[1],56)
        act('jog',id=1,delta=-50,speed=50,acc=5)
        act('capture',id=1,point='min')
        reject('jog',id=1,delta=-1,speed=50,acc=5)
        act('jog',id=1,delta=100,speed=50,acc=5)
        act('capture',id=1,point='max')
        reject('jog',id=1,delta=1,speed=50,acc=5)
        act('jog',id=1,delta=-50,speed=50,acc=5)
        act('capture',id=1,point='rest')
        act('reverse',id=1,value=True)
        act('validate',id=1,confirm='VALIDER')
        assert m.cal['1']['validated'] and path.exists()
        reject('capture',id=1,point='min')
        reject('move',id=1,goal=p+51,speed=50,acc=5)
        reject('jog',id=1,delta=10,speed=101,acc=5)
        act('jog',id=1,delta=10,speed=50,acc=5)
        assert u16(m.bus.reg[1],56)==p-10
        act('rest',id=1,speed=50,acc=5)
        assert u16(m.bus.reg[1],56)==p
        act('stop')
        assert not m.allowed and all(r[40]==0 for r in m.bus.reg.values())
        act('disconnect'); act('connect',port='DEMO',arm='Follower')
        assert m.cal['1']['validated'] and not m.allowed
        assert m.cal['1']['rest']==p
        act('arm',confirm='AUTORISER')
        act('reset',id=1,confirm='REINITIALISER')
        assert not m.cal['1']['validated'] and m.cal['1']['min'] is None
        act('disconnect')
        path.write_text('{broken',encoding='utf-8')
        act('connect',port='DEMO',arm='Follower')
        assert m.cal_error
        reject('arm',confirm='AUTORISER')
    print('Autotest OK : Leader verrouillé, Follower, sélection, limites, sens, repos, arrêt, JSON et rejet EEPROM/centrage.')

def main():
    parser=argparse.ArgumentParser(description='DroneGo Servo Manager v0.3')
    parser.add_argument('--demo',action='store_true',help='Simulation, sans accès USB')
    parser.add_argument('--self-test',action='store_true',help='Tests sans matériel')
    parser.add_argument('--http-port',type=int,default=8080)
    args=parser.parse_args()
    if args.self_test: self_test(); return
    if not args.demo:
        try: import serial
        except ImportError: parser.error('PySerial manquant : python -m pip install pyserial==3.5')
    manager=Manager(args.demo)
    server=ThreadingHTTPServer(('127.0.0.1',args.http_port),make_handler(manager,args.http_port))
    print(f'DroneGo Servo Manager v0.3 — http://127.0.0.1:{args.http_port}',flush=True)
    print('Lecture seule au démarrage. Ctrl+C pour fermer. Arrêt logiciel ≠ arrêt physique.',flush=True)
    if args.demo: print('SIMULATION : aucun servo réel.',flush=True)
    try: server.serve_forever()
    except KeyboardInterrupt: pass
    finally:
        server.server_close()
        with manager.lock:
            if manager.bus: manager.bus.close()
        print('Serveur fermé. Aucun ordre de couple automatique ; couper la puissance si nécessaire.')

if __name__=='__main__': main()
