#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""DroneGo Servo Manager 0.6.2 — macOS / Python 3.9 / PySerial 3.5.
Lancement : python servo_manager_v06.py ; simulation : python servo_manager_v06.py --demo
Sources :
https://github.com/ftservo/FTServo_Arduino/blob/main/src/SMS_STS.h
https://github.com/ftservo/ftservo-wiki/blob/main/docs/en/reference/protocol/index.md
https://huggingface.co/docs/lerobot/so100
https://github.com/TheRobotStudio/SO-ARM100/blob/main/SO100.md
https://wiki.seeedstudio.com/robotics/soarm_physical_ai_course_chapter_6/
V0.5 : calibration passive du Leader et projection trois points ; aucun pilotage du Leader.
Ne pas confondre avec zéro articulaire ou limites calibrées. Aucun offset modifié.
"""
import argparse
import csv
import hashlib
import shutil
import math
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
LOGFILE = Path(__file__).resolve().with_name('servo_manager_v062.log')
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
            else: raise ValueError('Action inconnue ou interdite en v0.6.2 (EEPROM et centrage désactivés).')
            return 'OK'

    def state(self):
        with self.lock:
            return {'demo':self.demo,'port':self.port,'arm':self.arm,
                'allowed':self.allowed,'servos':self.snapshot(),'log':self.events[-30:],
                'cal':self.cal if self.arm=='Follower' else {}, 'cal_error':self.cal_error,
                'active_joint':self.active_joint,'calfile':self.calpath.name}

class MotionManager(Manager):
    """Teaching and incremental playback. No background motion worker."""
    def __init__(self, demo=False, log=True, calpath=None, posepath=None):
        super().__init__(demo,log,calpath)
        self.posepath=Path(posepath) if posepath is not None else self.calpath.with_name(
            'follower_program_demo.json' if demo else 'follower_program.json')
        self.telepath=self.posepath.with_suffix('.csv')
        self.poses={}
        self.sequence=[]
        self.global_rest=None
        self.program_error=''
        self.run=None
        self.run_status='Aucun programme préparé'
        self.last_step=0

    def fingerprint(self):
        return hashlib.sha256(json.dumps(self.cal,sort_keys=True,separators=(',',':')).encode()).hexdigest()

    def complete(self):
        self.follower()
        if self.program_error: raise ValueError(self.program_error)
        if any(not self.joint(i)['validated'] for i in EXPECTED):
            raise ValueError('Les six articulations doivent être calibrées.')

    def validate_vector(self,v):
        if not isinstance(v,dict) or set(v)!={str(i) for i in EXPECTED}:
            raise ValueError('Une posture doit contenir exactement six positions.')
        for i in EXPECTED:
            c=self.joint(i); x=v[str(i)]
            if not c['validated'] or type(x) is not int or not c['min']<=x<=c['max']:
                raise ValueError(f'F{i} : posture en dehors de la calibration.')
        return dict(v)

    def verify_hardware(self, i, x=None):
        if self.read(i,33,1)[0]!=0: raise ValueError(f'F{i} : mode position requis.')
        b=self.read(i,9,4); lo,hi=u16(b),u16(b,2)
        if not 0<=lo<hi<=4095: raise ValueError(f'F{i} : limites matérielles incohérentes.')
        if x is not None and not lo<=x<=hi: raise ValueError(f'F{i} : hors limites EEPROM.')

    def pose_rows(self, stationary=True, torque=True):
        self.complete()
        rows={str(r['id']):r for r in self.snapshot()}
        for i in sorted(EXPECTED):
            r=rows.get(str(i),{})
            if not r.get('online') or r.get('error') or r.get('status') or not r.get('locked'):
                raise ValueError(f'F{i} : défaut, connexion ou verrou EEPROM.')
            if torque and r.get('torque')!=1:
                raise ValueError(f'F{i} : activer le couple individuellement et soutenir le bras.')
            if stationary and (r.get('moving') or (r.get('torque') and abs(r['pos']-r['goal'])>8)):
                raise ValueError(f'F{i} : position non stabilisée.')
        self.validate_vector({k:r['pos'] for k,r in rows.items()})
        return rows

    def connect(self,d):
        super().connect(d)
        self.poses={};self.sequence=[];self.global_rest=None;self.program_error='';self.run=None
        self.run_status='Aucun programme préparé'
        if self.arm=='Follower' and self.posepath.exists():
            try:
                doc=json.loads(self.posepath.read_text(encoding='utf-8'))
                if doc.get('schema')!=1 or doc.get('port')!=self.port or doc.get('calibration_sha256')!=self.fingerprint():
                    raise ValueError('Programme d’un autre port ou calibration modifiée. Archiver le JSON avant de repartir.')
                poses=doc['poses']; seq=doc['sequence']; rest=doc['global_rest']
                if not isinstance(poses,dict) or len(poses)>100 or not isinstance(seq,list) or len(seq)>30:
                    raise ValueError('Structure du programme invalide.')
                for name,v in poses.items():
                    self.name(name); self.validate_vector(v)
                if any(type(n) is not str or n not in poses for n in seq) or (rest is not None and rest not in poses):
                    raise ValueError('Référence de posture invalide.')
                self.poses=poses;self.sequence=seq;self.global_rest=rest
            except Exception as exc:
                self.program_error='Programme non chargé : '+str(exc)
                self.log(self.program_error)

    def persist(self,sid,c):
        super().persist(sid,c)
        if self.poses or self.posepath.exists():
            self.program_error='Calibration modifiée : archiver le programme JSON avant réutilisation.'
            self.poses={}; self.sequence=[];self.global_rest=None

    def name(self,n):
        if not isinstance(n,str) or not n.strip() or len(n)>60 or n!=n.strip() or any(ord(x)<32 for x in n):
            raise ValueError('Nom non vide, 60 caractères maximum.')
        return n

    def save_program(self,poses,sequence,rest):
        doc={'schema':1,'port':self.port,'calibration_sha256':self.fingerprint(),
             'poses':poses,'sequence':sequence,'global_rest':rest}
        tmp=None
        try:
            with tempfile.NamedTemporaryFile(mode='w',encoding='utf-8',dir=self.posepath.parent,prefix='.program-',delete=False) as f:
                tmp=f.name;json.dump(doc,f,indent=2,ensure_ascii=False);f.flush();os.fsync(f.fileno())
            os.replace(tmp,self.posepath)
        finally:
            if tmp and os.path.exists(tmp): os.unlink(tmp)
        self.poses=poses; self.sequence=sequence;self.global_rest=rest

    def cancel_run(self,why,lock=False):
        self.run=None;self.run_status=why
        if lock: self.allowed=False;self.active_joint=None
        self.log(why)

    def telemetry(self,rows,kind):
        if not self.log_enabled: return
        fields=['timestamp','event','id','position','goal','speed_raw','load_raw','current_raw','voltage','temperature','error','status']
        try:
            new=not self.telepath.exists()
            with self.telepath.open('a',newline='',encoding='utf-8') as f:
                w=csv.writer(f)
                if new:w.writerow(fields)
                stamp=datetime.datetime.now().astimezone().isoformat(timespec='milliseconds')
                for i,r in sorted(rows.items()):
                    w.writerow([stamp,kind,i,r.get('pos'),r.get('goal'),r.get('speed'),r.get('load'),r.get('current'),r.get('voltage'),r.get('temperature'),r.get('error'),r.get('status')])
        except OSError as exc: self.log('CSV non enregistré : '+str(exc))

    def interpolation(self,start,goals):
        steps=[]
        prev=start
        for name,goal in goals:
            self.validate_vector(goal)
            n=max(1,math.ceil(max(abs(goal[k]-prev[k]) for k in prev)/20))
            for j in range(1,n+1):
                v={k:round(prev[k]+(goal[k]-prev[k])*j/n) for k in prev}
                steps.append((name,v))
            prev=goal
        if len(steps)>2500: raise ValueError('Séquence trop longue ; diviser le programme.')
        return steps

    def prepare(self,d):
        self.complete()
        if d.get('confirm')!='PREPARER': raise ValueError('Confirmation PREPARER requise.')
        if self.run: raise ValueError('Annuler le programme actuel.')
        speed=integer(d,'speed',1,50)
        acc=integer(d,'acc',1,5)
        rows=self.pose_rows()
        start={k:r['pos'] for k,r in rows.items()}
        kind=d.get('kind')
        if kind=='sequence':
            names=list(self.sequence)
        elif kind=='pose':
            names=[self.name(d.get('name'))]
        elif kind=='rest':
            if self.global_rest is None: raise ValueError('Capturer d’abord une posture globale de repos.')
            names=[self.global_rest]
        else: raise ValueError('Type de programme inconnu.')
        if not names or any(n not in self.poses for n in names): raise ValueError('Aucune posture disponible.')
        moves=self.interpolation(start,[(n,self.poses[n]) for n in names])
        for i in sorted(EXPECTED):
            k=str(i)
            vals=[start[k]]+[self.poses[n][k] for n in names]
            # Extremes suffice for the linear scalar intervals.
            self.verify_hardware(i,min(vals))
            self.verify_hardware(i,max(vals))
        self.run={'id':secrets.token_urlsafe(12),'steps':moves,'index':0,'pending':None,'since':0,
                  'start':start,'previous':start,'speed':speed,'acc':acc,'names':names}
        self.run_status=f'Préparé : {len(moves)} pas, aucune commande envoyée.'
        self.log(self.run_status)
        return self.run_status

    def advance(self,d):
        self.complete()
        r=self.run
        if not r or d.get('run_id')!=r['id']: raise ValueError('Programme absent ou périmé.')
        try:
            rows=self.pose_rows(stationary=False)
            if r['pending'] is not None:
                v=r['pending']
                if all(not x['moving'] and abs(x['pos']-v[k])<=8 for k,x in rows.items()):
                    self.telemetry(rows,'settled')
                    r['previous']=v;r['pending']=None;r['index']+=1
                    if r['index']==len(r['steps']):
                        self.cancel_run('Séquence terminée ; couple inchangé.')
                        return 'Terminé'
                    self.run_status=f"Pas {r['index']} / {len(r['steps'])} atteint."
                    return self.run_status
                if time.monotonic()-r['since']>8:
                    raise ValueError('Consigne non atteinte en 8 s.')
                return 'Attente de stabilisation'
            # No target issued while an unacknowledged old motion or drift remains.
            if any(x['moving'] or abs(x['pos']-r['previous'][k])>8 or abs(x['pos']-x['goal'])>8 for k,x in rows.items()):
                raise ValueError('Position initiale changée ou consigne précédente non atteinte.')
            if time.monotonic()-self.last_step<.2: return 'Temporisation'
            name,v=r['steps'][r['index']]
            self.validate_vector(v)
            for i in sorted(EXPECTED):
                k=str(i);self.verify_hardware(i,v[k])
                if abs(v[k]-rows[k]['pos'])>28: raise ValueError(f'F{i} : déplacement supérieur au pas autorisé.')
            for i in sorted(EXPECTED):
                k=str(i)
                if v[k]!=rows[k]['goal']:
                    self.target(i,v[k],r['speed'],r['acc'])
            r['pending']=v;r['since']=time.monotonic();self.last_step=r['since']
            self.telemetry(rows,'before_step')
            self.run_status=f"{name} · pas {r['index']+1} / {len(r['steps'])} envoyé"
            return self.run_status
        except Exception as exc:
            self.cancel_run('Programme interrompu : '+str(exc)+' ; couple inchangé.',lock=True)
            raise

    def action(self,d):
        with self.lock:
            a=d.get('action')
            if a in ('pause','stop','lock','disconnect','off'):
                if self.run: self.cancel_run('Programme interrompu à la dernière consigne ; couple inchangé.')
                if a=='pause': return self.run_status
                return super().action(d)
            if a=='advance': return self.advance(d)
            if self.run: raise ValueError('Programme préparé : interrompre avant toute autre commande.')
            if a=='prepare': return self.prepare(d)
            if a=='normalized':
                self.complete()
                sid=integer(d,'id',1,6); pct=integer(d,'pct',0,100)
                pos,lo,hi=self.position_info(sid)
                c=self.joint(sid);frac=(100-pct if c['reverse'] else pct)/100
                goal=round(c['min']+(c['max']-c['min'])*frac)
                target=pos+max(-20,min(20,goal-pos))
                return super().action(dict(action='move',id=sid,goal=target,speed=integer(d,'speed',1,50),acc=integer(d,'acc',1,5)))
            if a in ('pose_capture','pose_delete','seq_add','seq_clear','seq_remove','global_rest'):
                self.complete()
                poses=dict(self.poses);seq=list(self.sequence);rest=self.global_rest
                if a=='pose_capture':
                    n=self.name(d.get('name'))
                    if n in poses or len(poses)>=100: raise ValueError('Nom déjà utilisé ou limite de 100 postures.')
                    if d.get('confirm')!='POSTURE': raise ValueError('Confirmer la posture physique.')
                    rows=self.pose_rows()
                    poses[n]=self.validate_vector({k:r['pos'] for k,r in rows.items()})
                    self.telemetry(rows,'pose_capture')
                elif a=='seq_clear': seq=[]
                elif a=='seq_remove':
                    i=integer(d,'index',0,len(seq)-1);seq.pop(i)
                else:
                    n=self.name(d.get('name'))
                    if n not in poses: raise ValueError('Posture inconnue.')
                    if a=='pose_delete':
                        if n in seq or n==rest: raise ValueError('Retirer les références avant suppression.')
                        del poses[n]
                    elif a=='seq_add':
                        if len(seq)>=30: raise ValueError('30 postures maximum.')
                        seq.append(n)
                    elif a=='global_rest':
                        if d.get('confirm')!='REPOS': raise ValueError('Confirmer le repos global observé.')
                        rest=n
                self.save_program(poses,seq,rest)
                self.log('Programme sauvegardé : '+a)
                return 'Programme JSON sauvegardé.'
            return super().action(d)

    def state(self):
        with self.lock:
            d=super().state()
            run=self.run
            d.update(program_error=self.program_error,poses=self.poses,sequence=self.sequence,
                     global_rest=self.global_rest,run_status=self.run_status,
                     run=None if not run else {'id':run['id'],'index':run['index'],'total':len(run['steps']),
                     'pending':run['pending'] is not None,'names':run['names'],
                     'start':run['start'],'target':run['steps'][-1][1]})
            return d

class LeaderManager(MotionManager):
    """Passive teaching and offline correspondence; never drive the Leader."""
    def __init__(self,demo=False,log=True,calpath=None,posepath=None,leaderpath=None):
        super().__init__(demo,log,calpath,posepath)
        self.leaderpath=Path(leaderpath) if leaderpath is not None else self.calpath.with_name(
            'leader_calibration_demo.json' if demo else 'leader_calibration.json')
        self.leader_cal={}
        self.leader_error=''
        self.ref_cal={}
        self.ref_error=''
        self.leader_prev={}
        self.wrap_seen=set()

    def write(self,sid,a,b):
        if self.arm=='Leader':
            raise ValueError('Leader : aucune écriture série autorisée, même COUPLE OFF. Couper la puissance si nécessaire.')
        return super().write(sid,a,b)

    def connect(self,d):
        super().connect(d)
        self.leader_cal={};self.leader_error='';self.ref_cal={};self.ref_error=''
        self.leader_prev={};self.wrap_seen=set()
        if self.arm!='Leader':return
        if self.leaderpath.exists():
            try:
                doc=json.loads(self.leaderpath.read_text(encoding='utf-8'))
                if doc.get('schema')!=1 or doc.get('arm')!='Leader' or doc.get('port')!=self.port:
                    raise ValueError('Fichier Leader d’un autre port/bras ou schéma invalide.')
                self.leader_cal=self.validate_leader(doc.get('joints'))
            except Exception as exc:
                self.leader_error='Calibration Leader non chargée : '+str(exc)
                self.log(self.leader_error)
        try:
            doc=json.loads(self.calpath.read_text(encoding='utf-8'))
            # Validate reference using its own stored port, without touching connected bus.
            validator=Manager(self.demo,False,self.calpath)
            validator.port=doc.get('port')
            self.ref_cal=validator.validate_doc(doc)
            if set(self.ref_cal)!={str(i) for i in EXPECTED} or any(not c['validated'] for c in self.ref_cal.values()):
                raise ValueError('Les six articulations Follower doivent être validées.')
        except Exception as exc:
            self.ref_cal={}
            self.ref_error='Référence Follower indisponible : '+str(exc)

    def default_leader(self):
        return {'min':None,'max':None,'rest':None,'reverse':None,'validated':False}

    def leader_joint(self,sid):
        return dict(self.leader_cal.get(str(sid),self.default_leader()))

    def validate_leader(self,joints):
        if not isinstance(joints,dict) or any(k not in [str(i) for i in EXPECTED] for k in joints):
            raise ValueError('Structure Leader incorrecte.')
        for c in joints.values():
            if not isinstance(c,dict) or set(c)!=set(self.default_leader()):
                raise ValueError('Structure articulation Leader incorrecte.')
            for k in ('min','max','rest'):
                if c[k] is not None and (type(c[k]) is not int or not 0<=c[k]<=4095):
                    raise ValueError('Position brute invalide.')
            if c['reverse'] is not None and type(c['reverse']) is not bool:
                raise ValueError('Sens invalide.')
            if type(c['validated']) is not bool: raise ValueError('Validation invalide.')
            lo,hi,rest=c['min'],c['max'],c['rest']
            if lo is not None and hi is not None and lo>=hi:
                raise ValueError('MIN doit être inférieur à MAX (ordre numérique).')
            if rest is not None and ((lo is not None and rest<=lo) or (hi is not None and rest>=hi)):
                raise ValueError('REPOS doit être strictement entre MIN et MAX.')
            if c['validated'] and (None in (lo,hi,rest,c['reverse']) or min(rest-lo,hi-rest)<10):
                raise ValueError('Trois points distincts (marges ≥10 pas) et sens vérifié requis.')
        return joints

    def save_leader(self,sid,c):
        joints=dict(self.leader_cal);joints[str(sid)]=c
        self.validate_leader(joints)
        doc={'schema':1,'arm':'Leader','port':self.port,'joints':joints,
             'mapping':'piecewise_raw_v1','updated':datetime.datetime.now().astimezone().isoformat(timespec='seconds')}
        tmp=None
        try:
            with tempfile.NamedTemporaryFile(mode='w',encoding='utf-8',dir=self.leaderpath.parent,prefix='.leader-',delete=False) as f:
                tmp=f.name;json.dump(doc,f,indent=2,ensure_ascii=False);f.flush();os.fsync(f.fileno())
            os.replace(tmp,self.leaderpath)
        finally:
            if tmp and os.path.exists(tmp):os.unlink(tmp)
        self.leader_cal=joints

    def leader_required(self):
        self.require()
        if self.arm!='Leader':raise ValueError('Sélectionner le bus Leader.')
        if self.leader_error:raise ValueError(self.leader_error)

    def track(self,rows):
        for r in rows:
            sid=r['id']
            if not r.get('online') or r.get('error') or r.get('status') or not 0<=r.get('pos',-1)<=4095:
                self.leader_prev.pop(sid,None);continue
            p=r['pos']
            if sid in self.leader_prev and abs(p-self.leader_prev[sid])>2048:
                self.wrap_seen.add(sid)
            self.leader_prev[sid]=p

    def stable_leader(self,sid):
        self.leader_required()
        samples=[]
        for _ in range(3):
            rows=self.snapshot()
            self.track(rows)
            r=next((x for x in rows if x['id']==sid),{})
            if not r.get('online') or r.get('error') or r.get('status') or not r.get('locked'):
                raise ValueError(f'L{sid} : défaut série, matériel ou EEPROM.')
            if r.get('torque')!=0: raise ValueError(f'L{sid} : couple actif. Couper la puissance et vérifier.')
            if r.get('moving') or not 0<=r.get('pos',-1)<=4095:
                raise ValueError('Maintenir cette articulation immobile.')
            samples.append(r['pos'])
            if len(samples)<3:time.sleep(.035)
        if max(samples)-min(samples)>4:raise ValueError('Position instable ; maintenir puis réessayer.')
        if sid in self.wrap_seen:raise ValueError('Passage 4095/0 détecté. Réindexer mécaniquement hors tension ou limiter la course, puis réinitialiser cet axe.')
        return sorted(samples)[1]

    def project(self,sid,pos):
        c=self.leader_joint(sid);f=self.ref_cal.get(str(sid))
        if not c['validated'] or not f or sid in self.wrap_seen:return None
        if not c['min']<=pos<=c['max']:return None
        lo,mid,hi=c['min'],c['rest'],c['max']
        first,last=(f['max'],f['min']) if c['reverse'] else (f['min'],f['max'])
        if pos<=mid:
            return round(first+(f['rest']-first)*(pos-lo)/(mid-lo))
        return round(f['rest']+(last-f['rest'])*(pos-mid)/(hi-mid))

    def action(self,d):
        with self.lock:
            a=d.get('action')
            if a in ('leader_capture','leader_reverse','leader_validate','leader_reset'):
                self.leader_required()
                sid=integer(d,'id',1,6)
                c=self.leader_joint(sid)
                if a=='leader_reset':
                    if d.get('confirm')!='REINITIALISER':raise ValueError('Confirmation requise.')
                    c=self.default_leader()
                elif c['validated']:
                    raise ValueError('Réinitialiser cet axe avant modification.')
                elif a=='leader_capture':
                    key=d.get('point')
                    if key not in ('min','max','rest'):raise ValueError('Point inconnu.')
                    c[key]=self.stable_leader(sid)
                elif a=='leader_reverse':
                    if type(d.get('value')) is not bool:raise ValueError('Choisir un sens explicite.')
                    c['reverse']=d['value']
                elif a=='leader_validate':
                    if d.get('confirm')!='VALIDER':raise ValueError('Confirmation requise.')
                    self.stable_leader(sid)
                    if c['reverse'] is None:raise ValueError('Comparer le sens physique au Follower.')
                    c['validated']=True
                self.save_leader(sid,c)
                if a=='leader_reset':
                    self.wrap_seen.discard(sid);self.leader_prev.pop(sid,None)
                self.log(f'L{sid} : {a} sauvegardé {c} (aucune écriture servo)')
                return f'L{sid} : calibration sauvegardée.'
            if self.arm=='Leader' and a not in ('connect','disconnect','scan','lock','pause'):
                raise ValueError('Leader : uniquement lecture et calibration passive.')
            return super().action(d)

    def state(self):
        with self.lock:
            d=super().state()
            if self.arm=='Leader' and self.bus:
                self.track(d['servos'])
                for r in d['servos']:
                    sid=r['id'];p=r.get('pos')
                    r['center_error']=p-2048 if r.get('online') and type(p) is int else None
                    r['wrap_seen']=sid in self.wrap_seen
                    r['mapped']=self.project(sid,p) if r.get('online') and not r.get('error') and not r.get('status') and r.get('locked') and r.get('torque')==0 and type(p) is int else None
            d.update(leader_cal=self.leader_cal,leader_error=self.leader_error,
                     leader_file=self.leaderpath.name,ref_cal=self.ref_cal,ref_error=self.ref_error)
            return d

HTML = r'''<!doctype html>
<html lang="fr"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>DroneGo Servo Manager 0.6</title>
<style>
:root{color-scheme:dark;--bg:#101820;--panel:#192832;--edge:#30444f;--muted:#a1b4bd;--green:#54d99a;--blue:#8ac8fa}
*{box-sizing:border-box}body{background:var(--bg);color:#eaf1f4;font:15px system-ui,sans-serif;max-width:1280px;margin:auto;padding:24px}h1{font-size:27px;margin:0}h2{font-size:17px;margin:0 0 12px}h3{font-size:15px;margin:0}.muted,small{color:var(--muted)}
header{display:flex;align-items:center;justify-content:space-between;flex-wrap:wrap;gap:12px;margin-bottom:20px}.panel,.card{background:var(--panel);border:1px solid var(--edge);border-radius:12px;padding:16px}.panel{margin-bottom:14px}.row{display:flex;gap:10px;align-items:center;flex-wrap:wrap}.spread{justify-content:space-between}label{display:flex;flex-direction:column;gap:5px;font-size:12px;color:var(--muted)}button,input,select{font:inherit;background:#101b23;color:#edf4f7;border:1px solid #485d6a;border-radius:7px;padding:8px}button{cursor:pointer}button:hover{border-color:var(--blue)}button:disabled{opacity:.42;cursor:not-allowed}button.primary{background:#1b553e;border-color:#408965}button.stop{background:#a52a35;border-color:#f27178;font-weight:700}input[type=number]{width:90px}select{max-width:100%}.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(280px,1fr));gap:14px}.dial{width:128px;height:128px;display:block;margin:auto}.angle{text-align:center;font-size:29px;font-weight:650;font-variant-numeric:tabular-nums}.meta{display:grid;grid-template-columns:1fr 1fr;gap:5px 12px;margin:12px 0;font-size:13px}.meta div{border-bottom:1px solid var(--edge);padding:5px 0;display:flex;justify-content:space-between;gap:4px}.ok{color:var(--green)}.bad{color:#ff9797}.warn{color:#ffd18e}.controls{border-top:1px solid var(--edge);padding-top:12px;margin-top:12px}.status{padding:10px;border-left:3px solid var(--blue);background:#14232e;margin-bottom:14px;white-space:pre-wrap;overflow-wrap:anywhere}pre{white-space:pre-wrap;max-height:250px;overflow:auto;font-size:12px}a{color:var(--blue)}details{margin-top:14px}summary{cursor:pointer}.inputrow{display:flex;gap:8px;flex-wrap:wrap}.inputrow label{flex:1} .inputrow input{width:100%}
</style></head><body>
<header><div><h1>DroneGo Servo Manager <small>v0.6.2</small></h1><div class="muted">SO-ARM100 Pro · Feetech STS3215 · 1 Mbit/s</div></div><div id="mode" class="warn">Lecture seule</div></header>
<div class="panel"><div class="row"><label>Bras<select id="arm"><option>Follower</option><option>Leader</option></select></label><label>Port USB<select id="port"></select></label><button id="refresh">Actualiser</button><button id="connect" class="primary">Connecter</button><button id="disconnect">Déconnecter</button><button id="scan">Vérifier ID 1–6</button></div><div class="row" style="margin-top:12px"><button id="unlock">Autoriser les commandes</button><button id="lock">Verrouiller les commandes</button><button id="stop" class="stop">COUPLE OFF — TOUS</button></div><p class="muted" style="margin-bottom:0">Un seul bus à la fois. Soutenir le bras avant de libérer le couple (risque de chute). Couper la puissance en cas de danger ; le bouton logiciel dépend du bus USB.</p></div>
<div class="status" id="message" role="status">Choisir le port, puis connecter.</div>
<div class="row spread" style="margin-bottom:12px"><h2 id="title">Servomoteurs</h2><span id="counts" class="muted">Non connecté</span></div>
<div class="panel" id="leaderPanel" hidden><h2>Calibration passive du Leader</h2><p class="muted">Bouger manuellement un axe à la fois, sans forcer. MIN et MAX sont les valeurs numériques basse et haute, REPOS la posture de référence correspondant physiquement à celle du Follower (pas nécessairement 2048). Maintenir l’axe immobile lors de la capture. Choisir le sens en comparant physiquement les deux bras, puis valider. Aucun ordre moteur envoyé.</p><div id="leaderStatus"></div><p class="warn">Si la position franchit 4095/0 pendant la course, l’axe est bloqué pour la calibration : réindexer hors tension ou limiter la course. La projection est indicative, aucun Follower connecté ni commandé.</p></div>
<div class="panel" id="studio"><h2>Postures et séquences</h2>
<p class="warn">Fixer et soutenir le bras. Activer les six couples individuellement. Les limites articulaires ne détectent pas les collisions. Préparer puis vérifier le trajet, exécuter un pas à la fois pour les premiers essais. Lecture continue uniquement sous surveillance directe.</p>
<div id="programstatus" class="muted"></div><div class="row" style="margin-top:12px"><label>Nom de la posture<input id="poseName" maxlength="60" style="width:160px"></label><button id="capturePose">Capturer les six positions</button><label>Posture sauvegardée<select id="poseSelect"></select></label><button id="setRest">Définir repos global</button><button id="deletePose">Supprimer posture</button></div>
<div class="row" style="margin-top:12px"><button id="addPose">Ajouter à la séquence</button><button id="clearSeq">Vider la séquence</button></div><ol id="seqList"></ol>
<div class="row"><label>Vitesse brute<input type="number" id="playSpeed" min="1" max="50" value="30"></label><label>Accélération brute<input type="number" id="playAcc" min="1" max="5" value="3"></label><button id="prepPose">Préparer posture</button><button id="prepRest">Préparer repos</button><button id="prepSeq">Préparer séquence</button></div>
<div id="preview" class="muted" style="white-space:pre-wrap;margin:12px 0"></div>
<div class="row"><button id="singleStep">Un pas (max 20)</button><button id="play" class="primary">Lecture continue</button><button id="pause">Interrompre (maintien du couple)</button></div>
<p class="muted">L’interruption empêche les nouvelles consignes ; elle ne coupe pas le couple et une consigne déjà envoyée peut finir. Fermer l’onglet arrête l’envoi de nouveaux pas. En cas de danger utiliser la coupure de puissance adaptée.</p></div>
<div class="grid" id="cards"></div>
<div class="panel" id="followerCalPanel"><h2>Calibration Follower</h2><p class="muted">Fixer et soutenir le bras. Autoriser les commandes, sélectionner un axe, activer son couple, puis avancer par petits pas. Garder une marge avant les butées et collisions ; ne jamais rechercher une butée sous effort. Capturer MIN, MAX et REPOS à partir de positions réellement atteintes, puis valider. Les limites sont numériques et non une garantie de dégagement entre axes. Aucun centrage automatique ni écriture EEPROM dans cette version.</p><div id="calstatus" class="muted"></div><p><a href="https://huggingface.co/docs/lerobot/so100" target="_blank" rel="noopener">Guide SO-100</a></p></div>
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

let playing=false, advancing=false, playGeneration=0;
function chosen(){return $('poseSelect').value}
$('capturePose').onclick=()=>{if(confirmText('Le bras est stabilisé et la posture physique est libre de collision ?','POSTURE'))act('pose_capture',{name:$('poseName').value.trim(),confirm:'POSTURE'})};
$('setRest').onclick=()=>{if(confirmText('Cette posture complète observée a été vérifiée et convient au repos ?','REPOS'))act('global_rest',{name:chosen(),confirm:'REPOS'})};
$('deletePose').onclick=()=>{if(confirm('Supprimer cette posture enregistrée ?'))act('pose_delete',{name:chosen()})};
$('addPose').onclick=()=>act('seq_add',{name:chosen()});
$('clearSeq').onclick=()=>act('seq_clear');
function prepare(kind){if(confirmText('Vérifier le dégagement de tout le trajet. Préparation uniquement, sans mouvement.','PREPARER'))act('prepare',{kind,name:chosen(),speed:Number($('playSpeed').value),acc:Number($('playAcc').value),confirm:'PREPARER'})}
$('prepPose').onclick=()=>prepare('pose');$('prepRest').onclick=()=>prepare('rest');$('prepSeq').onclick=()=>prepare('sequence');
async function advanceOnce(runId){
 if(advancing||!runId)return;
 advancing=true;updateButtons();
 try{const j=await request('/api/action',{action:'advance',run_id:runId});msg(String(j.result));await poll(true)}
 catch(e){playing=false;msg('Programme interrompu : '+e.message);await poll(true)}
 finally{advancing=false;updateButtons()}
}
$('singleStep').onclick=async()=>{
 if(!state.run)return;
 const id=state.run.id, gen=++playGeneration;playing=true;updateButtons();
 await advanceOnce(id);
 while(playing&&gen===playGeneration&&state.run&&state.run.id===id&&state.run.pending&&!failed){
  await new Promise(r=>setTimeout(r,300));
  if(playing&&gen===playGeneration)await advanceOnce(id);
 }
 playing=false;updateButtons();
};
$('play').onclick=async()=>{
 if(!state.run||!confirmText('Lecture continue sous surveillance directe. Le trajet entier est-il dégagé ?','EXECUTER'))return;
 const id=state.run.id, gen=++playGeneration;playing=true;updateButtons();
 while(playing&&gen===playGeneration&&state.run&&state.run.id===id&&!failed){
  await advanceOnce(id);await new Promise(r=>setTimeout(r,300));
 }
 playing=false;updateButtons();
};
$('pause').onclick=async()=>{playing=false;++playGeneration;try{const r=await request('/api/action',{action:'pause'});msg(r.result);await poll(true)}catch(e){msg('Interruption non confirmée : '+e.message)}};
function renderProgram(){
 $('programstatus').textContent=state.program_error||((state.run_status||'')+' · Repos global : '+(state.global_rest||'non défini'));
 const p=$('poseSelect'),old=p.value,names=Object.keys(state.poses||{});if([...p.options].map(x=>x.value).join('|')!==names.join('|')){p.replaceChildren(...names.map(n=>new Option(n,n)));if(names.includes(old))p.value=old}
 $('seqList').replaceChildren(...(state.sequence||[]).map((n,i)=>{const li=document.createElement('li');li.textContent=n+' ';const b=document.createElement('button');b.textContent='Retirer';b.disabled=!!state.run||!state.allowed||busy||playing;b.onclick=()=>act('seq_remove',{index:i});li.append(b);return li}));
 const r=state.run;
 $('preview').textContent=r?'Postures : '+r.names.join(' → ')+'\nProgression : '+r.index+' / '+r.total+' pas\nDépart : '+Object.values(r.start).join(' · ')+'\nCible finale : '+Object.values(r.target).join(' · '):'';
}
function build(s){
 const el=document.createElement('article');el.className='card';el.id='card'+s.id;
 el.innerHTML='<div class="row spread"><h3></h3><span class="online"></span></div><svg class="dial" viewBox="0 0 120 120"><circle cx="60" cy="60" r="52" stroke="#405663" stroke-width="5" fill="none"/><g class="needle"><line x1="60" y1="60" x2="60" y2="12" stroke="#54d99a" stroke-width="5" stroke-linecap="round"/></g><circle cx="60" cy="60" r="5" fill="#eaf1f4"/></svg><div class="angle">—</div><div class="meta"></div><div class="controls"><div class="row"><button class="select">Sélectionner F'+s.id+'</button><button class="on">Couple ON</button><button class="off">Couple OFF</button></div><div class="inputrow" style="margin:10px 0"><label>Vitesse brute<input class="speed" type="number" min="1" max="100" value="50"></label><label>Accélération brute<input class="acc" type="number" min="1" max="10" value="5"></label></div><div class="jog row"></div><p class="muted tiny">Incréments en pas (100 = 8,79°)</p><div class="calzone"><div class="caltext"></div><label>Consigne normalisée <span class="pctval">50 %</span><input class="pct" type="range" min="0" max="100" step="1" value="50"></label><button class="pctgo">Avancer vers % (20 pas max)</button><svg viewBox="0 0 300 30" width="100%" aria-label="Course encodeur"><rect x="5" y="12" width="290" height="6" rx="3" fill="#50636f"/><rect class="range" x="5" y="12" width="0" height="6" fill="#54d99a"/><line class="mark" x1="150" x2="150" y1="4" y2="26" stroke="#fff" stroke-width="2"/></svg><div class="row"><button class="capture" data-point="min">Capturer MIN</button><button class="capture" data-point="max">Capturer MAX</button><button class="capture" data-point="rest">Capturer REPOS</button></div><div class="row" style="margin:8px 0"><label style="flex-direction:row;align-items:center"><input class="reverse" type="checkbox"> Sens inversé</label><button class="validate">Valider</button><button class="reset">Réinitialiser</button></div><div class="row"><label>Consigne brute<input class="goal" type="number" min="0" max="4095" value="2048"></label><button class="move">Déplacer</button><button class="rest">Vers repos (100 pas max)</button></div></div></div><div class="leaderControls" hidden style="border-top:1px solid #405663;padding-top:12px"><div class="centerText"></div><div class="lcalText" style="margin:8px 0"></div><svg viewBox="0 0 300 30" width="100%" aria-label="Course Leader"><rect x="5" y="12" width="290" height="6" rx="3" fill="#50636f"/><rect class="lrange" x="5" y="12" width="0" height="6" fill="#54d99a"/><line class="lmark" x1="150" x2="150" y1="4" y2="26" stroke="#fff" stroke-width="2"/></svg><div class="row"><button class="lcapture" data-point="min">Capturer MIN</button><button class="lcapture" data-point="max">Capturer MAX</button><button class="lcapture" data-point="rest">Capturer REPOS</button></div><div class="row" style="margin:8px 0"><label>Sens brut Leader → Follower<select class="lreverse"><option value="">À vérifier</option><option value="same">Même sens</option><option value="reverse">Inversé</option></select></label><button class="lvalidate">Valider</button><button class="lreset">Réinitialiser</button></div><div class="projection muted"></div></div>';
 const q=sel=>el.querySelector(sel);
 q('h3').textContent='ID '+s.id+' · '+s.name;
 const args=()=>({id:s.id,goal:Number(q('.goal').value),speed:Number(q('.speed').value),acc:Number(q('.acc').value)});
 q('.select').onclick=()=>act('select',{id:s.id});
 q('.on').onclick=()=>{if(confirmText('Le moteur peut bouger. Soutenir le bras, dégager la course et vérifier les câbles.','COUPLE'))act('on',{id:s.id,confirm:'COUPLE'})};
 q('.off').onclick=()=>{if(confirm('Soutenir la charge avant libération du couple. Continuer ?'))act('off',{id:s.id})};
 for(const n of [-100,-50,-10,-1,1,10,50,100]){const b=document.createElement('button');b.textContent=(n>0?'+':'')+n;b.className='jogbtn';b.onclick=()=>act('jog',{...args(),delta:n});q('.jog').append(b)}
 q('.move').onclick=()=>{if(confirm('Déplacer vers cette consigne brute ?'))act('move',args())};
 q('.rest').onclick=()=>act('rest',args());
 q('.pct').oninput=()=>{q('.pctval').textContent=q('.pct').value+' %'};
 q('.pctgo').onclick=()=>act('normalized',{...args(),pct:Number(q('.pct').value),speed:Math.min(50,Number(q('.speed').value)),acc:Math.min(5,Number(q('.acc').value))});

 for(const b of el.querySelectorAll('.capture'))b.onclick=()=>act('capture',{id:s.id,point:b.dataset.point});
 q('.reverse').onchange=e=>act('reverse',{id:s.id,value:e.target.checked});
 q('.validate').onclick=()=>{if(confirmText('Les deux limites ont été vérifiées avec une marge de sécurité, ainsi que le repos ?','VALIDER'))act('validate',{id:s.id,confirm:'VALIDER'})};
 q('.reset').onclick=()=>{if(confirmText('Effacer les limites logicielles de cette articulation ? Aucun mouvement.','REINITIALISER'))act('reset',{id:s.id,confirm:'REINITIALISER'})};
 for(const b of el.querySelectorAll('.lcapture'))b.onclick=()=>act('leader_capture',{id:s.id,point:b.dataset.point});
 q('.lreverse').onchange=e=>{if(e.target.value)act('leader_reverse',{id:s.id,value:e.target.value==='reverse'})};
 q('.lvalidate').onclick=()=>{if(confirmText('Les limites, la position de référence et le sens physique ont été vérifiés ?','VALIDER'))act('leader_validate',{id:s.id,confirm:'VALIDER'})};
 q('.lreset').onclick=()=>{if(confirmText('Effacer la calibration de cet axe Leader ?','REINITIALISER'))act('leader_reset',{id:s.id,confirm:'REINITIALISER'})};
 $('cards').append(el);return el
}
function render(){
 const leader=state.arm==='Leader';
 $('leaderPanel').hidden=!leader||!state.port;$('studio').hidden=leader;$('followerCalPanel').hidden=leader;
 $('leaderStatus').textContent=state.leader_error||((Object.values(state.leader_cal||{}).filter(c=>c.validated).length)+' / 6 Leader calibrés · '+(state.leader_file||'')+(state.ref_error?' · '+state.ref_error:' · Calibration Follower chargée pour projection'));
 $('mode').textContent=(state.demo?'SIMULATION · ':'')+(state.allowed?'Commandes autorisées':'Lecture seule');
 $('mode').className=state.allowed?'ok':'warn';
 $('calstatus').textContent=state.cal_error?'Calibration bloquée : '+state.cal_error:(state.port&&state.arm==='Follower'?Object.values(state.cal||{}).filter(c=>c.validated).length+' / 6 validées · '+state.calfile+' · axe sélectionné : '+(state.active_joint?'F'+state.active_joint:'aucun'):'Leader : lecture seule.');
 $('title').textContent=state.port?'Bus '+state.arm:'Servomoteurs';
 $('counts').textContent=state.port?state.servos.filter(s=>s.online).length+' / '+state.servos.length+' détectés':'Non connecté';
 const ids=state.servos.map(s=>'card'+s.id);for(const el of [...$('cards').children])if(!ids.includes(el.id))el.remove();
 for(const s of state.servos){const el=$('card'+s.id)||build(s),q=sel=>el.querySelector(sel);
 q('.online').textContent=s.online?(s.torque?'Couple ON':'Couple OFF'):'Hors ligne';q('.online').className='online '+(s.online?(s.torque?'warn':'ok'):'bad');
 const leader=state.arm==='Leader', lc=(state.leader_cal||{})[s.id]||{}, fc=(state.ref_cal||{})[s.id];
 q('h3').textContent=(leader?'L':'F')+s.id+' · '+s.name;
 q('.controls').hidden=leader;q('.leaderControls').hidden=!leader;
 const centered=s.center_error!=null&&Math.abs(s.center_error)<=5;
 q('.centerText').textContent=s.center_error==null?'Centrage : —':(centered?'✓ Centré':'Écart à 2048')+' : '+s.center_error+' pas';
 q('.centerText').className='centerText '+(centered?'ok':'warn');
 q('.lcalText').textContent=(lc.validated?'✓ Calibré':'Non validé')+' · MIN '+(lc.min??'—')+' · MAX '+(lc.max??'—')+' · REPOS '+(lc.rest??'—')+(s.wrap_seen?' · Passage 4095/0 !':'');
 q('.lcalText').className='lcalText '+(s.wrap_seen?'bad':lc.validated?'ok':'warn');
 q('.lreverse').value=lc.reverse==null?'':lc.reverse?'reverse':'same';
 const lx=v=>5+290*v/4095;
 q('.lrange').setAttribute('x',lx(lc.min??0));q('.lrange').setAttribute('width',lc.min!=null&&lc.max!=null?Math.max(0,lx(lc.max)-lx(lc.min)):0);
 q('.lmark').setAttribute('x1',lx(s.online?s.pos:0));q('.lmark').setAttribute('x2',lx(s.online?s.pos:0));
 q('.projection').textContent=s.mapped!=null?'Projection F'+s.id+' : '+s.mapped+' pas · '+((s.mapped-fc.rest)*(fc.reverse?-1:1)*360/4096).toFixed(2)+'° relatifs au repos':lc.validated?'Projection indisponible : hors plage, défaut ou référence manquante.':'Projection après validation.';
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
 renderProgram();$('log').textContent=state.log.join('\n');updateButtons()
}
function updateButtons(){
 const connected=!!state.port, locked=busy||failed||playing||advancing||!!state.run, follower=state.arm==='Follower'&&!state.cal_error, can=connected&&follower&&state.allowed&&!locked;
 for(const id of ['refresh','connect','port','arm'])$(id).disabled=locked||connected;
 for(const id of ['disconnect','scan','lock'])$(id).disabled=locked||!connected;
 $('unlock').disabled=locked||!connected||!follower||state.allowed;
 $('stop').disabled=!connected||state.arm==='Leader';
 const programReady=connected&&state.allowed&&state.arm==='Follower'&&!state.program_error&&!busy&&!failed&&!state.run&&Object.values(state.cal||{}).filter(c=>c.validated).length===6;
 const hasPose=!!$('poseSelect').value, allHeld=state.servos.length===6&&state.servos.every(s=>s.online&&s.torque===1&&!s.moving&&!s.error&&!s.status);
 for(const id of ['capturePose','setRest','deletePose','addPose','clearSeq','prepPose','prepRest','prepSeq'])$(id).disabled=!programReady;
 for(const id of ['setRest','deletePose','addPose','prepPose'])$(id).disabled||=!hasPose;
 $('prepPose').disabled||=!allHeld;$('prepRest').disabled||=!allHeld||!state.global_rest;$('prepSeq').disabled||=!allHeld||!(state.sequence||[]).length;
 $('capturePose').disabled||=!allHeld;
 $('singleStep').disabled=!state.run||playing||advancing||failed;
 $('play').disabled=!state.run||playing||advancing||failed;
 $('pause').disabled=!state.run&&!playing;

 for(const s of state.servos){const el=$('card'+s.id);if(!el)continue;const q=x=>el.querySelector(x),c=(state.cal||{})[s.id]||{}, healthy=s.online&&!s.error&&!s.status&&!s.moving, selected=state.active_joint===s.id;
 const lc=(state.leader_cal||{})[s.id]||{}, passive=connected&&state.arm==='Leader'&&!busy&&!failed&&!state.leader_error&&healthy&&s.torque===0;
 for(const b of el.querySelectorAll('.lcapture'))b.disabled=!passive||!!lc.validated||!!s.wrap_seen;
 q('.lreverse').disabled=!passive||!!lc.validated;
 q('.lvalidate').disabled=!passive||!!lc.validated||!!s.wrap_seen||lc.min==null||lc.max==null||lc.rest==null||lc.reverse==null;
 q('.lreset').disabled=!connected||state.arm!=='Leader'||busy||failed||!!state.leader_error;
 q('.select').disabled=!can||!healthy||selected;
 q('.off').disabled=locked||!s.online||state.arm==='Leader';q('.on').disabled=!can||!healthy||s.torque!==0;
 const jog=!can||!healthy||!selected||s.torque!==1;
 for(const b of el.querySelectorAll('.jogbtn'))b.disabled=jog;
 for(const b of el.querySelectorAll('.capture'))b.disabled=!can||!healthy||!!c.validated;
 q('.reverse').disabled=!can||!!c.validated;
 q('.validate').disabled=!can||!healthy||!!c.validated||c.min==null||c.max==null||c.rest==null;
 q('.reset').disabled=!can;
 q('.move').disabled=jog||!c.validated;q('.rest').disabled=jog||!c.validated;q('.pctgo').disabled=jog||!c.validated;
 }
}
async function poll(force=false){
 if((busy||advancing)&&!force)return;
 try{state=await request('/api/state');failed=false;render()}catch(e){failed=true;msg('Communication avec le serveur interrompue : '+e.message);updateButtons()}
}
(async function loop(){await poll();setTimeout(loop,400)})();
ports();
</script></body></html>'''

class ReadOnlyBus:
    def __init__(self,bus):self._bus=bus
    def read(self,*args):return self._bus.read(*args)
    def ping(self,*args):return self._bus.ping(*args)
    def close(self):return self._bus.close()
    def write(self,*args):raise ValueError('Bus Leader : écriture interdite.')

RECOVERY_TOL = 6
RECOVERY_MARGIN = 8

class DualManager:
    """Two independent serial ports. Every new command requires a browser request."""
    def __init__(self,demo=False,log=True,root=None):
        self.lock=threading.RLock()
        self.demo=demo;self.log_enabled=log;self.root=Path(root) if root is not None else CALFILE.parent
        self.fpath=self.root/('follower_calibration_demo.json' if demo else 'follower_calibration.json')
        self.lpath=self.root/('leader_calibration_demo.json' if demo else 'leader_calibration.json')
        self.recordpath=self.root/('teleop_demo.csv' if demo else 'teleop.csv')
        self.events=[];self.f=None;self.l=None;self.identity=False;self.challenge=None
        self.leader_doc=None;self.leader_raw=None;self.error='';self.bound=False
        self.run=None;self.recovery=None;self.tested=set();self.status='Observation seule'
        self.recording=False;self.last_record=0;self.last_tick=0

    def log(self,msg):
        stamp=datetime.datetime.now().astimezone().isoformat(timespec='seconds')
        line=stamp+' | '+msg;self.events=(self.events+[line])[-100:]
        if self.log_enabled:
            try:
                with (self.root/'servo_manager_v062.log').open('a',encoding='utf-8') as f:f.write(line+'\n')
            except OSError:pass

    def ports(self):
        if self.demo:return [{'device':x,'label':x+' (simulation)'} for x in ('DEMO-LEADER','DEMO-FOLLOWER')]
        return Manager(False,False).ports()

    def close(self):
        self.run=None;self.recovery=None;self.recording=False
        for m in (self.l,self.f):
            if m and m.bus:
                try:m.bus.close()
                except Exception as exc:self.log('Fermeture du port : '+str(exc))
                finally:m.bus=None
        self.l=None;self.f=None;self.identity=False;self.bound=False;self.challenge=None

    def connect(self,d):
        if self.f or self.l:raise ValueError('Déconnecter les deux bus au préalable.')
        lp,fp=d.get('leader'),d.get('follower')
        ports={p['device'] for p in self.ports()}
        if lp==fp or lp not in ports or fp not in ports:raise ValueError('Sélectionner deux ports USB distincts disponibles.')
        if self.demo and (lp,fp)!=('DEMO-LEADER','DEMO-FOLLOWER'):raise ValueError('Choisir les ports DEMO dans le bon ordre.')
        self.f=Manager(self.demo,False,self.fpath)
        self.l=LeaderManager(self.demo,False,self.fpath,leaderpath=self.lpath)
        self.f.arm='Follower';self.f.port=fp
        self.l.arm='Leader';self.l.port=lp
        self.error='';self.tested=set();self.bound=False;self.identity=False;self.challenge=None;self.status='Observation seule'
        try:
            self.l.bus=ReadOnlyBus(DemoBus() if self.demo else Bus(lp))
            self.f.bus=DemoBus() if self.demo else Bus(fp)
        except Exception:
            self.close();raise
        try:
            if self.demo and not self.fpath.exists():
                self.f.cal={str(i):{'min':1000,'max':3200,'rest':2048+i*25,'reverse':False,'validated':True} for i in EXPECTED}
            else:self.f.load_cal()
            if set(self.f.cal)!={str(i) for i in EXPECTED} or any(not c['validated'] for c in self.f.cal.values()):
                raise ValueError('Calibration Follower complète requise, associée à son port réel.')
            if self.demo and not self.lpath.exists():
                self.leader_doc={'schema':1,'arm':'Leader','port':lp,'mapping':'piecewise_raw_v1','joints':self.f.cal.copy()}
                self.leader_raw=None
            else:
                self.leader_raw=self.lpath.read_bytes()
                self.leader_doc=json.loads(self.leader_raw)
            doc=self.leader_doc
            if doc.get('schema')!=1 or doc.get('arm')!='Leader' or doc.get('mapping')!='piecewise_raw_v1':
                raise ValueError('Schéma Leader incompatible.')
            self.l.leader_cal=self.l.validate_leader(doc.get('joints'))
            if set(self.l.leader_cal)!={str(i) for i in EXPECTED} or any(not c['validated'] for c in self.l.leader_cal.values()):
                raise ValueError('Calibration Leader complète requise.')
            self.l.ref_cal=self.f.cal
            self.bound=doc.get('port')==lp
        except Exception as exc:self.error=str(exc)
        self.log(f'Deux bus ouverts en lecture seule ; Leader {lp}, Follower {fp}')
        return 'Connecté en observation. Vérifier physiquement les ports.'

    def require(self):
        if not self.l or not self.f:raise ValueError('Connecter les deux bus.')

    def rows(self):
        self.require()
        lr={r['id']:r for r in self.l.snapshot()}
        fr={r['id']:r for r in self.f.snapshot()}
        self.l.track(list(lr.values()))
        return lr,fr

    def healthy(self,lr,fr,held=False,stationary=False):
        for i in sorted(EXPECTED):
            l,f=lr.get(i,{}),fr.get(i,{})
            for label,r in [('L',l),('F',f)]:
                if not r.get('online') or r.get('error') or r.get('status') or not r.get('locked') or not 0<=r.get('pos',-1)<=4095:
                    raise ValueError(f'{label}{i} : communication, défaut ou EEPROM.')
            if l.get('torque')!=0:raise ValueError(f'L{i} : couple actif. Couper la puissance du Leader et vérifier.')
            if i in self.l.wrap_seen:raise ValueError(f'L{i} : passage 4095/0 détecté ; vérifier la calibration.')
            if held and f.get('torque')!=1:raise ValueError(f'F{i} : couple OFF ; soutenir le bras.')
            if stationary and (f.get('moving') or (f.get('torque') and abs(f['pos']-f['goal'])>8)):
                raise ValueError(f'F{i} : pas encore stabilisé.')

    def ready(self):
        self.require()
        if self.error:raise ValueError(self.error)
        if not self.identity or not self.bound:raise ValueError('Vérifier les ports et associer la calibration Leader.')
        if not self.f.allowed:raise ValueError('Autoriser explicitement les commandes Follower.')

    def identity_start(self):
        self.require()
        lr,fr=self.rows();self.healthy(lr,fr,stationary=True)
        self.challenge={'l':lr[1]['pos'],'f':{i:r['pos'] for i,r in fr.items()},'time':time.monotonic()}
        self.identity=False
        return 'Bouger uniquement la base du Leader de 30 pas ou plus, puis confirmer.'

    def identity_finish(self,d):
        if not self.challenge or time.monotonic()-self.challenge['time']>120:
            raise ValueError('Relancer le contrôle d’identité (120 s).')
        if d.get('confirm')!='LEADER':raise ValueError('Confirmation LEADER requise.')
        lr,fr=self.rows();self.healthy(lr,fr,stationary=True)
        c=self.challenge
        if abs(lr[1]['pos']-c['l'])<30 or any(abs(fr[i]['pos']-c['f'][i])>8 for i in EXPECTED):
            raise ValueError('Le déplacement du Leader seul n’est pas confirmé.')
        self.identity=True;self.challenge=None
        self.log('Contrôle physique des deux bus confirmé (L1 déplacé, Follower stable).')
        return 'Identité confirmée. Aucune commande moteur envoyée.'

    def bind(self,d):
        self.require()
        if not self.identity or self.error or self.bound:raise ValueError('Association impossible ou inutile.')
        if d.get('confirm')!='ASSOCIER':raise ValueError('Confirmation ASSOCIER requise.')
        if self.leader_raw is None or self.lpath.read_bytes()!=self.leader_raw:raise ValueError('Fichier Leader modifié depuis la connexion ; reconnecter.')
        backup=self.lpath.with_name(self.lpath.stem+'.backup-'+datetime.datetime.now().strftime('%Y%m%d-%H%M%S-%f')+'.json')
        shutil.copy2(self.lpath,backup)
        doc=dict(self.leader_doc);doc['port']=self.l.port
        doc['port_reassociated']=datetime.datetime.now().astimezone().isoformat(timespec='seconds')
        tmp=None
        try:
            with tempfile.NamedTemporaryFile(mode='w',encoding='utf-8',dir=self.root,prefix='.leader-',delete=False) as f:
                tmp=f.name;json.dump(doc,f,indent=2,ensure_ascii=False);f.flush();os.fsync(f.fileno())
            os.replace(tmp,self.lpath)
        finally:
            if tmp and os.path.exists(tmp):os.unlink(tmp)
        self.leader_doc=doc;self.leader_raw=self.lpath.read_bytes();self.bound=True
        self.log('Calibration Leader réassociée ; sauvegarde '+backup.name)
        return 'Port Leader réassocié ; les six valeurs et sens sont inchangés.'

    def map_axis(self,i,lr,fr):
        c=self.f.joint(i)
        target=self.l.project(i,lr[i]['pos'])
        if target is None or not c['validated'] or not c['min']<=fr[i]['pos']<=c['max']:
            raise ValueError(f'F{i}/L{i} : hors plage calibrée ou projection indisponible.')
        return target

    def hardware_bounds(self,i):
        if self.f.read(i,33,1)[0]!=0:raise ValueError(f'F{i} : mode position requis.')
        b=self.f.read(i,9,4);lo,hi=u16(b),u16(b,2)
        if not 0<=lo<hi<=4095:raise ValueError(f'F{i} : limites matérielles invalides.')
        return lo,hi

    def hardware(self,i,x):
        lo,hi=self.hardware_bounds(i);c=self.f.joint(i)
        if not max(lo,c['min'])<=x<=min(hi,c['max']):
            raise ValueError(f'F{i} : consigne hors limites matérielles/logicielles.')

    def all_inside(self,fr):
        for i in EXPECTED:
            c=self.f.joint(i)
            if not c['validated'] or not c['min']<=fr[i]['pos']<=c['max']:
                raise ValueError(f'F{i} : position réelle hors limites ; récupération ciblée nécessaire.')

    def recovery_start(self,d):
        self.ready()
        i=integer(d,'id',1,6)
        if d.get('confirm')!='RECUPERER':raise ValueError('Confirmation RECUPERER requise.')
        lr,fr=self.rows();self.healthy(lr,fr,stationary=True)
        p=fr[i]['pos'];c=self.f.joint(i);lo,hi=self.hardware_bounds(i)
        if not c['validated'] or not lo<=p<=hi:
            raise ValueError('Position ou calibration incompatible avec les limites matérielles.')
        if p<c['min']:direction=1;boundary=c['min'];end=min(c['max'],boundary+RECOVERY_MARGIN)
        elif p>c['max']:direction=-1;boundary=c['max'];end=max(c['min'],boundary-RECOVERY_MARGIN)
        else:raise ValueError('Position déjà dans la plage calibrée.')
        if abs(p-boundary)>100 or not lo<=end<=hi:
            raise ValueError('Récupération refusée : écart >100 pas ou limite matérielle incompatible.')
        try:
            # Exception étroite : maintien à la position mesurée, jamais un saut vers la limite.
            self.f.target(i,p,20,3)
            if fr[i]['torque']==0:
                self.f.write(i,40,[1])
            self.f.verify(i,40,[1])
            self.recovery={'id':secrets.token_urlsafe(12),'axis':i,'direction':direction,
                'boundary':boundary,'end':end,'initial':p,'last_pos':p,'goal':p,'step_from':p,
                'baseline':{j:fr[j]['pos'] for j in EXPECTED if j!=i},
                'pending':True,'since':time.monotonic(),'last':time.monotonic(),'seq':0}
            self.status=f'F{i} : maintien demandé à {p}. Attendre la stabilisation.'
            self.log(self.status)
            return self.status
        except Exception:
            self.cancel('Maintien non confirmé ; commandes verrouillées, couple incertain.',True)
            raise

    def recovery_observe(self,lr,fr):
        r=self.recovery
        if not r:return
        i=r['axis'];f=fr[i];p=f['pos'];direction=r['direction']
        self.healthy(lr,fr)
        lo,hi=self.hardware_bounds(i)
        if f['torque']!=1 or not lo<=p<=hi or f['goal']!=r['goal']:
            raise ValueError(f'F{i} : maintien, consigne ou limite matérielle incohérente.')
        if any(abs(fr[j]['pos']-x)>8 or fr[j]['moving'] for j,x in r['baseline'].items()):
            raise ValueError('Un autre axe Follower a bougé ; soutenir le bras.')
        if direction*(p-r['last_pos']) < -3 or direction*(p-r['initial']) < -3 or direction*(p-r['end'])>3 or direction*(p-r['goal'])>3:
            raise ValueError(f'F{i} : dérive ou dépassement du trajet autorisé.')
        now=time.monotonic()
        if now-r['last']>60:raise ValueError('Récupération expirée (60 s).')
        err=abs(p-r['goal'])
        stopped=not f['moving'] and f.get('speed')==0
        if r['pending']:
            # Accept a small static tracking error, not a stalled or reversing step.
            progressed=r['seq']==0 or direction*(p-r['step_from'])>=1
            if stopped and err<=RECOVERY_TOL and progressed:
                r['pending']=False;r['last_pos']=p
                self.log(f'F{i} : stabilisé à {p}, consigne {r["goal"]}, écart {err} pas.')
            elif now-r['since']>5:
                raise ValueError(f'Maintien/pas non stabilisé en 5 s (réel {p}, consigne {r["goal"]}, écart {err}, vitesse {f.get("speed")}, charge {f.get("load")}, courant {f.get("current")}).')
        elif not stopped or err>RECOVERY_TOL:
            raise ValueError('Position de maintien non stabilisée.')
        c=self.f.joint(i)
        if not r['pending'] and c['min']<=p<=c['max'] and c['min']<=r['goal']<=c['max']:
            self.cancel(f'F{i} : revenu dans la plage ({p}, consigne {r["goal"]}) ; couple conservé. Vérifier les autres axes.')
        elif not r['pending']:
            self.status=f'F{i} : réel {p}, consigne {r["goal"]}, écart {err} ; prochain pas manuel vers {r["boundary"]}.'

    def recovery_step(self,d):
        self.ready()
        r=self.recovery
        if not r or d.get('recovery_id')!=r['id'] or d.get('id')!=r['axis'] or d.get('seq')!=r['seq']:
            raise ValueError('Récupération absente, expirée ou demande périmée.')
        try:
            lr,fr=self.rows();self.recovery_observe(lr,fr)
            if not self.recovery:return self.status
            if r['pending']:return 'Attendre la stabilisation, aucun ordre envoyé.'
            i=r['axis'];p=fr[i]['pos'];direction=r['direction']
            goal=p+direction*min(10,abs(r['end']-p))
            lo,hi=self.hardware_bounds(i)
            if not lo<=goal<=hi or not 0<direction*(goal-p)<=10 or direction*(goal-r['end'])>0:
                raise ValueError('Pas de récupération invalide.')
            self.f.target(i,goal,20,3)
            r['goal']=goal;r['step_from']=p;r['pending']=True;r['since']=r['last']=time.monotonic();r['seq']+=1
            self.status=f'F{i} : pas de récupération {p} → {goal}, attendre.'
            self.log(self.status)
            return self.status
        except Exception as exc:
            self.cancel('Récupération interrompue : '+str(exc)+' ; couple inchangé.',True)
            raise

    def cancel(self,why,lock=False):
        self.run=None;self.recovery=None;self.status=why
        if lock and self.f:self.f.allowed=False
        self.log(why)
        return why

    def align(self,d):
        self.ready()
        i=integer(d,'id',1,6)
        if d.get('confirm')!='ALIGNER':raise ValueError('Confirmation ALIGNER requise.')
        speed=integer(d,'speed',1,50)
        lr,fr=self.rows();self.healthy(lr,fr,held=True,stationary=True);self.all_inside(fr)
        mapped=self.map_axis(i,lr,fr);p=fr[i]['pos']
        goal=p+max(-20,min(20,mapped-p))
        self.hardware(i,goal)
        if goal!=fr[i]['goal']:
            try:self.f.target(i,goal,speed,3)
            except Exception:
                self.cancel('Alignement non confirmé ; commandes verrouillées.',True);raise
        self.log(f'Alignement F{i} : {p} → {goal}')
        return f'F{i} : pas vers projection {mapped}, consigne {goal}. Vérifier le dégagement.'

    def start(self,d):
        self.ready()
        if d.get('confirm')!='SUIVRE':raise ValueError('Confirmation SUIVRE requise.')
        axes=d.get('axes')
        if not isinstance(axes,list) or not axes or len(axes)>6 or any(type(i) is not int or i not in EXPECTED for i in axes) or len(set(axes))!=len(axes):
            raise ValueError('Choisir un axe, ou les six après validation individuelle.')
        if len(axes)>1 and (set(axes)!=EXPECTED or self.tested!=EXPECTED):
            raise ValueError('Tester et stabiliser chaque axe individuellement avant le suivi collectif.')
        lr,fr=self.rows();self.healthy(lr,fr,held=True,stationary=True);self.all_inside(fr)
        for i in axes:
            target=self.map_axis(i,lr,fr);self.hardware(i,target)
            if abs(target-fr[i]['pos'])>30:raise ValueError(f'F{i} : écart initial >30 pas. Aligner progressivement avant le suivi.')
        self.run={'id':secrets.token_urlsafe(12),'axes':axes,'speed':integer(d,'speed',1,50),
                  'pending':{},'since':0,'moved':set(),'last':time.monotonic(),'mode':'armed'}
        self.status='Suivi armé ; aucune consigne tant que le bouton de suivi n’est pas actionné.'
        self.log(self.status)
        return self.status

    def step(self,d):
        self.ready()
        r=self.run
        if not r or d.get('run_id')!=r['id']:raise ValueError('Suivi absent ou expiré.')
        try:
            # Browser must keep requesting steps; a delayed request cannot resume a run.
            now=time.monotonic()
            ttl=3 if r['mode']=='continuous' else 60
            if now-r['last']>ttl:raise ValueError('Requête de suivi expirée. Réarmer.')
            mode=d.get('mode','single')
            if mode not in ('single','continuous'):raise ValueError('Mode de suivi invalide.')
            r['mode']=mode;r['last']=now
            lr,fr=self.rows();self.healthy(lr,fr,held=True)
            mapped={i:self.map_axis(i,lr,fr) for i in r['axes']}
            for i in EXPECTED:
                c=self.f.joint(i)
                if not c['min']<=fr[i]['pos']<=c['max']:raise ValueError(f'F{i} : position réelle hors limites.')
            if r['pending']:
                if all(not fr[i]['moving'] and abs(fr[i]['pos']-x)<=8 for i,x in r['pending'].items()):
                    if len(r['axes'])==1 and r['moved']:
                        self.tested.update(r['moved'])
                    r['pending']={}
                    return 'Pas stabilisé'
                if now-r['since']>4:raise ValueError('Retour de position non stabilisé en 4 s.')
                return 'Attend retour de position'
            if any(f['moving'] or abs(f['pos']-f['goal'])>8 for f in fr.values()):
                raise ValueError('Une articulation Follower n’est pas à sa consigne.')
            if now-self.last_tick<.12:return 'Temporisation'
            goals={}
            for i in r['axes']:
                p=fr[i]['pos'];goal=p+max(-20,min(20,mapped[i]-p))
                if abs(mapped[i]-p)<=3:continue
                self.hardware(i,goal)
                if goal!=fr[i]['goal']:goals[i]=goal
            for i,goal in goals.items():
                self.f.target(i,goal,r['speed'],3)
                r['moved'].add(i)
            if goals:r['pending']=goals;r['since']=time.monotonic();self.last_tick=r['since']
            return 'Consignes envoyées' if goals else 'À la position demandée'
        except Exception as exc:
            self.cancel('Suivi interrompu : '+str(exc)+' ; couple inchangé.',True)
            raise

    def record(self,lr,fr):
        if not self.recording or time.monotonic()-self.last_record<.15:return
        self.last_record=time.monotonic()
        try:
            new=not self.recordpath.exists()
            with self.recordpath.open('a',encoding='utf-8',newline='') as f:
                w=csv.writer(f)
                if new:w.writerow(['timestamp','axis','leader_position','follower_projection','follower_position','follower_goal','follower_current_raw','follower_load_raw','voltage','temperature','error','status','following'])
                stamp=datetime.datetime.now().astimezone().isoformat(timespec='milliseconds')
                for i in sorted(EXPECTED):
                    l,ff=lr[i],fr[i]
                    mapped=self.l.project(i,l['pos']) if l.get('online') and self.bound and self.identity else None
                    w.writerow([stamp,i,l.get('pos'),mapped,ff.get('pos'),ff.get('goal'),ff.get('current'),ff.get('load'),ff.get('voltage'),ff.get('temperature'),ff.get('error'),ff.get('status'),bool(self.run and i in self.run['axes'])])
        except OSError as exc:self.recording=False;self.log('CSV : '+str(exc))

    def action(self,d):
        with self.lock:
            a=d.get('action')
            if a=='connect':return self.connect(d)
            if a=='pause':return self.cancel('Suivi interrompu ; dernière consigne et couple conservés.')
            if a=='disconnect':
                self.close();return 'Bus fermés ; aucun ordre de couple envoyé.'
            self.require()
            if a=='record':
                if type(d.get('value')) is not bool:raise ValueError('Valeur invalide.')
                self.recording=d['value'];return 'Enregistrement actif' if self.recording else 'Enregistrement arrêté'
            if a=='demo_jog':
                if not self.demo:raise ValueError('Simulation uniquement.')
                i=integer(d,'id',1,6);delta=integer(d,'delta',-100,100)
                b=self.l.bus._bus;pos=u16(b.reg[i],56)
                b.reg[i][56:58]=word(max(1000,min(3200,pos+delta)));return 'Geste simulé'
            if a=='step':
                if self.recovery:raise ValueError('Récupération en cours.')
                return self.step(d)
            if a=='power_off':
                if not self.identity:raise ValueError('Identité physique non vérifiée ; utiliser la coupure de puissance adaptée.')
                if d.get('confirm')!='COUPLE OFF':raise ValueError('Confirmation requise.')
                self.cancel('Suivi interrompu ; libération du couple demandée.')
                return self.f.stop()
            if a=='lock':
                return self.cancel('Commandes verrouillées ; couple inchangé.',True)
            if self.run:raise ValueError('Interrompre le suivi avant toute autre commande.')
            if a=='recover_step':return self.recovery_step(d)
            if self.recovery:raise ValueError('Terminer ou interrompre la récupération avant toute autre commande.')
            if a=='recover_start':return self.recovery_start(d)
            if a=='identity_start':return self.identity_start()
            if a=='identity_finish':return self.identity_finish(d)
            if a=='bind':return self.bind(d)
            if a=='arm':
                if self.error or not self.identity or not self.bound:raise ValueError('Vérifier l’identité et les calibrations.')
                if d.get('confirm')!='AUTORISER':raise ValueError('Confirmation requise.')
                lr,fr=self.rows();self.healthy(lr,fr,stationary=True)
                self.f.allowed=True;return 'Commandes Follower autorisées ; aucun mouvement.'
            if a=='on':
                self.ready();lr,fr=self.rows();self.healthy(lr,fr,stationary=True)
                i=integer(d,'id',1,6)
                self.f.torque_on(i,d);return f'F{i} : couple ON vérifié.'
            if a=='off':
                self.ready()
                if d.get('confirm')!='COUPLE OFF':raise ValueError('Confirmation requise.')
                i=integer(d,'id',1,6);self.f.torque_off(i);return f'F{i} : couple OFF.'
            if a=='align':return self.align(d)
            if a=='start':return self.start(d)
            raise ValueError('Action inconnue.')

    def state(self):
        with self.lock:
            if self.run and time.monotonic()-self.run['last']>(3 if self.run['mode']=='continuous' else 60):
                self.cancel('Suivi expiré ; couple inchangé. Réarmer.',True)
            rows=[]
            if self.l and self.f:
                lr,fr=self.rows()
                if self.run:
                    try:self.healthy(lr,fr,held=True)
                    except Exception as exc:self.cancel('Suivi interrompu : '+str(exc)+' ; couple inchangé.',True)
                if self.recovery:
                    try:self.recovery_observe(lr,fr)
                    except Exception as exc:self.cancel('Récupération interrompue : '+str(exc)+' ; couple inchangé.',True)
                for i in sorted(EXPECTED):
                    l,f=lr[i],fr[i]
                    c=self.f.joint(i)
                    outside=(f['pos']-c['min'] if f['pos']<c['min'] else f['pos']-c['max'] if f['pos']>c['max'] else 0) if f.get('online') and c['validated'] else None
                    projected=self.l.project(i,l['pos']) if l.get('online') and not l.get('error') and not l.get('status') and l.get('torque')==0 else None
                    rows.append({'id':i,'name':NAMES[i-1],'leader':l,'follower':f,'mapped':projected,
                                 'delta':projected-f['pos'] if projected is not None and f.get('online') else None,
                                 'wrap':i in self.l.wrap_seen,'tested':i in self.tested,'min':c['min'],'max':c['max'],'outside':outside})
                self.record(lr,fr)
            return {'demo':self.demo,'connected':bool(self.l and self.f),'leader_port':self.l.port if self.l else '',
                    'follower_port':self.f.port if self.f else '', 'identity':self.identity,'challenge':bool(self.challenge),
                    'bound':self.bound,'error':self.error,'allowed':bool(self.f and self.f.allowed),
                    'run':None if not self.run else {'id':self.run['id'],'axes':self.run['axes'],'pending':bool(self.run['pending'])},
                    'recovery':None if not self.recovery else {k:self.recovery[k] for k in ('id','axis','pending','seq')},
                    'recording':self.recording,'rows':rows,'status':self.status,'log':self.events[-25:]}

DUAL_HTML=r"""<!doctype html><html lang="fr"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1"><title>DroneGo Servo Manager v0.6.2</title>
<style>
:root{color-scheme:dark;--panel:#192832;--edge:#30444f;--muted:#a1b4bd;--green:#54d99a;--blue:#8ac8fa}
*{box-sizing:border-box}body{background:#101820;color:#eaf1f4;font:15px system-ui,sans-serif;max-width:1280px;margin:auto;padding:20px}h1{font-size:26px;margin:0}h2{font-size:17px;margin:0 0 10px}.panel{background:var(--panel);border:1px solid var(--edge);border-radius:12px;padding:16px;margin:14px 0}.row{display:flex;flex-wrap:wrap;gap:8px;align-items:center}label{display:flex;flex-direction:column;gap:4px;font-size:12px;color:var(--muted)}button,input,select{font:inherit;background:#101b23;color:#edf4f7;border:1px solid #485d6a;border-radius:7px;padding:8px}button{cursor:pointer}button:disabled{opacity:.42;cursor:not-allowed}button.primary{background:#1b553e;border-color:#408965}.warn{color:#ffd18e}.bad{color:#ff9797}.ok{color:var(--green)}.muted,small{color:var(--muted)}.danger{background:#a52a35}.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(280px,1fr));gap:12px}.card{background:#192832;border:1px solid var(--edge);border-radius:12px;padding:14px}.pair{display:grid;grid-template-columns:1fr 1fr;gap:8px}.side{background:#101b23;border-radius:8px;padding:10px}.num{font-size:25px;font-weight:650;font-variant-numeric:tabular-nums}.data{font-size:12px;color:var(--muted);white-space:pre-line}.stage{font-size:14px;white-space:pre-wrap;overflow-wrap:anywhere}pre{white-space:pre-wrap;max-height:220px;overflow:auto;font-size:12px}.status{border-left:3px solid var(--blue);padding:10px;background:#14232e;overflow-wrap:anywhere}input[type=number]{width:75px}select{max-width:100%}.track{height:5px;background:#405663;margin:8px 0;position:relative}.mark{width:3px;height:13px;position:absolute;top:-4px;background:var(--blue)}.mark.f{background:var(--green)}.controls{margin-top:9px}
</style></head><body>
<h1>DroneGo Servo Manager <small>v0.6.2 · Téléopération</small></h1>
<p class="muted">SO-ARM100 · deux bus USB indépendants · Leader passif</p>
<div class="panel"><h2>1. Connexion et contrôle des ports</h2><div class="row"><label>Leader USB<select id="lp"></select></label><label>Follower USB<select id="fp"></select></label><button id="refresh">Actualiser</button><button id="connect" class="primary">Connecter en observation</button><button id="disconnect">Déconnecter</button></div><p class="muted">Déplacer seulement la base du Leader lors du contrôle. Le Follower doit rester immobile et soutenu. Identifier physiquement les câbles.</p><div class="row"><button id="idStart">Mesurer référence</button><button id="idFinish">Confirmer déplacement Leader</button><button id="bind">Réassocier port Leader</button><button id="demoMove" hidden>Simuler geste L1 +50</button></div><p id="identity" class="stage"></p></div>
<div class="panel"><h2>2. Autorisation et suivi</h2><p class="warn">Fixer et soutenir le bras, garder le volume de travail dégagé. Activer le couple Follower axe par axe. Le suivi conserve le couple en cas d'interruption ; la dernière consigne peut finir. Une coupure physique reste indispensable en cas de danger. Aucun contrôle anticollision.</p><div class="row"><button id="arm">Autoriser commandes</button><button id="lock">Verrouiller</button><label>Axe de suivi<select id="axis"><option value="1">F1 Base</option><option value="2">F2 Épaule</option><option value="3">F3 Coude</option><option value="4">F4 Inclinaison</option><option value="5">F5 Rotation</option><option value="6">F6 Pince</option><option value="all">Tous (après tests individuels)</option></select></label><label>Vitesse brute<input type="number" id="speed" min="1" max="50" value="30"></label><button id="align">Aligner un pas</button><button id="start" class="primary">Armer le suivi</button><button id="one">Un pas de suivi</button><button id="follow" class="primary">Suivi continu</button><button id="pause">Interrompre</button><button id="offAll" class="danger">COUPLE OFF — Follower</button></div><p id="progress" class="stage"></p><div class="row"><button id="record">Enregistrer CSV</button><span id="recordState" class="muted"></span></div></div>
<div class="status" id="msg" role="status">Choisir les deux ports.</div><div class="grid" id="cards"></div><details class="panel"><summary>Journal</summary><pre id="log"></pre></details>
<script>
const $=id=>document.getElementById(id),token="__TOKEN__";
let S={rows:[],connected:false},busy=false,failed=false,playing=false,stepping=false,gen=0;
function message(s){$('msg').textContent=s}
async function request(path,data){const r=await fetch(path,{method:data?'POST':'GET',headers:data?{'Content-Type':'application/json','X-Servo-Token':token}:{},body:data?JSON.stringify(data):undefined,cache:'no-store'});const j=await r.json();if(!r.ok)throw Error(j.error||'Erreur HTTP');return j}
async function ports(){try{const a=await request('/api/ports');for(const [id,pref] of [['lp','5A4B0491541'],['fp','58FA1019661']]){const e=$(id),old=e.value;e.replaceChildren(new Option('Choisir…',''),...a.map(p=>new Option(p.label,p.device)));if(a.some(p=>p.device===old))e.value=old;else {const q=a.find(p=>p.device.includes(pref)||p.device===(id==='lp'?'DEMO-LEADER':'DEMO-FOLLOWER'));if(q)e.value=q.device}}}catch(e){message(e.message)}}
function confirmText(t,w){return prompt(t+'\nSaisir '+w+' pour confirmer.')===w}
async function act(action,d={}){if(busy)return;busy=true;buttons();try{const j=await request('/api/action',{action,...d});message(String(j.result));await poll(true)}catch(e){message('Erreur : '+e.message);await poll(true)}finally{busy=false;buttons()}}
async function interrupt(action,d={}){playing=false;++gen;try{const r=await request('/api/action',{action,...d});message(String(r.result));await poll(true)}catch(e){message('Interruption non confirmée : '+e.message)}}
$('refresh').onclick=ports;$('connect').onclick=()=>act('connect',{leader:$('lp').value,follower:$('fp').value});
$('disconnect').onclick=()=>{if(confirm('Déconnecter sans désactiver le couple ? Bras soutenu ?'))interrupt('disconnect')};
$('idStart').onclick=()=>act('identity_start');$('idFinish').onclick=()=>{if(confirmText('Tu as déplacé uniquement la base physique du Leader et le Follower est resté immobile ?','LEADER'))act('identity_finish',{confirm:'LEADER'})};
$('bind').onclick=()=>{if(confirmText('Les mêmes six servos Leader ont seulement changé de carte USB ? Sauvegarder puis réassocier le fichier.','ASSOCIER'))act('bind',{confirm:'ASSOCIER'})};
$('arm').onclick=()=>{if(confirmText('Bras fixé, soutenu, volume libre et alimentation correcte ?','AUTORISER'))act('arm',{confirm:'AUTORISER'})};
$('lock').onclick=()=>interrupt('lock');$('pause').onclick=()=>interrupt('pause');
$('offAll').onclick=()=>{if(confirmText('Le bras peut tomber. Soutenir avant de libérer le couple.','COUPLE OFF'))interrupt('power_off',{confirm:'COUPLE OFF'})};
$('align').onclick=()=>{if(confirmText('Le mouvement de l’axe sélectionné vers le Leader est libre ?','ALIGNER'))act('align',{id:Number($('axis').value),speed:Number($('speed').value),confirm:'ALIGNER'})};
$('start').onclick=()=>{if(confirmText('Trajet dégagé et bras sous surveillance ? Aucun mouvement à cet instant.','SUIVRE'))act('start',{axes:$('axis').value==='all'?[1,2,3,4,5,6]:[Number($('axis').value)],speed:Number($('speed').value),confirm:'SUIVRE'})};
$('record').onclick=()=>act('record',{value:!S.recording});$('demoMove').onclick=()=>act('demo_jog',{id:1,delta:50});
async function step(id,mode='single'){if(stepping)return;stepping=true;buttons();try{const r=await request('/api/action',{action:'step',run_id:id,mode});message(String(r.result));await poll(true)}catch(e){playing=false;message('Suivi interrompu : '+e.message);await poll(true)}finally{stepping=false;buttons()}}
$('one').onclick=async()=>{if(!S.run)return;const id=S.run.id,g=++gen;playing=true;buttons();await step(id,'single');while(playing&&gen===g&&S.run&&S.run.id===id&&S.run.pending&&!failed){await new Promise(r=>setTimeout(r,150));if(playing&&gen===g)await step(id,'single')}playing=false;buttons()};
$('follow').onclick=async()=>{if(!S.run||!confirmText('Suivi continu uniquement sous surveillance directe.','EXECUTER'))return;const id=S.run.id,g=++gen;playing=true;buttons();while(playing&&gen===g&&S.run&&S.run.id===id&&!failed){await step(id,'continuous');await new Promise(r=>setTimeout(r,150))}playing=false;buttons()};
function card(r){const e=document.createElement('article');e.className='card';e.id='axis'+r.id;e.innerHTML='<h2></h2><div class="pair"><div class="side"><small>Leader brut</small><div class="num lnum"></div><small>Projection Follower</small><div class="num mapped"></div></div><div class="side"><small>Follower réel</small><div class="num fnum"></div><small>Écart projection</small><div class="num delta"></div></div></div><div class="track"><span class="mark l"></span><span class="mark f"></span></div><p class="data ld"></p><p class="data fd"></p><div class="row controls"><button class="on">Couple F ON</button><button class="off">Couple F OFF</button><button class="recover" hidden>Maintenir / Récupérer</button><button class="recoverstep" hidden>Pas vers plage (10 max.)</button><button class="demo" hidden>Simuler +20</button></div>';
 const q=x=>e.querySelector(x);q('h2').textContent='Axe '+r.id+' · '+r.name;
 q('.on').onclick=()=>{if(confirmText('Maintenir le bras et dégager l’axe F'+r.id+'.','COUPLE'))act('on',{id:r.id,confirm:'COUPLE'})};
 q('.off').onclick=()=>{if(confirmText('Soutenir le bras avant de libérer F'+r.id+'.','COUPLE OFF'))act('off',{id:r.id,confirm:'COUPLE OFF'})};
 q('.recover').onclick=()=>{if(confirmText('Soutenir tout le bras, vérifier que la position actuelle est mécaniquement sûre, sans butée ni collision et que le trajet vers la plage est libre. F'+r.id+' : activation du maintien à la position mesurée. Ne pas forcer.','RECUPERER'))act('recover_start',{id:r.id,confirm:'RECUPERER'})};
 q('.recoverstep').onclick=()=>{const v=S.recovery;if(v&&v.axis===r.id&&!v.pending)act('recover_step',{id:r.id,recovery_id:v.id,seq:v.seq})};
 q('.demo').onclick=()=>act('demo_jog',{id:r.id,delta:20});$('cards').append(e);return e}
function render(){
 $('identity').textContent=(S.demo?'SIMULATION · ':'')+(S.error?'Calibration : '+S.error:S.identity?'Identité confirmée · '+(S.bound?'Calibration associée':'Réassociation Leader requise'):S.challenge?'Maintenant, déplacer uniquement la base du Leader puis confirmer.':'Identité non confirmée.');
 $('progress').textContent=(S.status||'')+' · axes testés : '+S.rows.filter(r=>r.tested).length+'/6'+(S.run?' · suivi '+S.run.axes.join(', '):'');
 $('recordState').textContent=S.recording?'CSV actif':'CSV arrêté';$('record').textContent=S.recording?'Arrêter CSV':'Enregistrer CSV';
 $('demoMove').hidden=!S.demo;
 for(const e of [...$('cards').children])if(!S.rows.some(r=>e.id==='axis'+r.id))e.remove();
 for(const r of S.rows){const e=$('axis'+r.id)||card(r),q=x=>e.querySelector(x),l=r.leader,f=r.follower;
 q('.lnum').textContent=l.online?l.pos:'—';q('.mapped').textContent=r.mapped??'—';q('.fnum').textContent=f.online?f.pos:'—';q('.delta').textContent=r.delta??'—';
 q('.delta').className='num delta '+(r.delta!=null&&Math.abs(r.delta)<=30?'ok':'warn');
 q('.mark.l').style.left=((r.mapped??0)/4095*100)+'%';q('.mark.f').style.left=((f.pos??0)/4095*100)+'%';
 q('.ld').textContent=l.online?'Leader : couple '+(l.torque?'ON !':'OFF')+' · erreur/statut '+l.error+'/'+l.status+(r.wrap?' · ROLLOVER !':''):'Leader hors ligne';
 q('.fd').textContent=f.online?'Follower : couple '+(f.torque?'ON':'OFF')+' · '+f.voltage+' V · '+f.temperature+' °C\nCharge '+f.load+' · courant brut '+f.current+' · erreur/statut '+f.error+'/'+f.status:'Follower hors ligne';
 q('.fd').textContent+='\nConsigne '+(f.goal??'—')+' · écart consigne '+(f.online?Math.abs(f.goal-f.pos):'—')+' · '+(f.moving?'en mouvement':'immobile')+'\nPlage : '+(r.min??'—')+' à '+(r.max??'—')+(r.outside?' · HORS PLAGE '+r.outside+' pas':'');
 q('.demo').hidden=!S.demo;
 }$('log').textContent=(S.log||[]).join('\n');buttons()
}
function buttons(){
 const connected=S.connected,ready=connected&&S.identity&&S.bound&&!S.error&&S.allowed,locked=busy||failed||playing||stepping||!!S.run||!!S.recovery;
 const allHeld=S.rows.length===6&&S.rows.every(r=>r.follower.online&&r.follower.torque===1&&!r.follower.error&&!r.follower.status);
 for(const id of ['lp','fp','refresh','connect'])$(id).disabled=connected||busy;
 $('disconnect').disabled=!connected;
 $('idStart').disabled=!connected||locked||S.allowed;$('idFinish').disabled=!S.challenge||locked;
 $('bind').disabled=!S.identity||S.bound||!!S.error||locked;
 $('arm').disabled=!connected||!S.identity||!S.bound||!!S.error||locked||S.allowed;
 $('lock').disabled=!connected;$('offAll').disabled=!connected||!S.identity;
 $('axis').disabled=locked;$('speed').disabled=locked;
 const all=$('axis').value==='all';
 const allInside=S.rows.length===6&&S.rows.every(r=>r.outside===0);
 $('align').disabled=!ready||!allHeld||!allInside||locked||all;
 $('start').disabled=!ready||!allHeld||!allInside||locked||(all&&S.rows.some(r=>!r.tested));
 $('one').disabled=!S.run||playing||stepping||failed;
 $('follow').disabled=!S.run||playing||stepping||failed;
 $('pause').disabled=!S.run&&!playing&&!S.recovery;$('record').disabled=!connected||busy;
 $('demoMove').disabled=!connected||busy;
 for(const r of S.rows){const e=$('axis'+r.id);if(!e)continue;e.querySelector('.on').disabled=!ready||locked||r.follower.torque!==0||!r.follower.online||r.outside!==0;
 const rec=e.querySelector('.recover'),next=e.querySelector('.recoverstep'),active=S.recovery&&S.recovery.axis===r.id;
 rec.hidden=!r.outside||!!S.recovery;rec.disabled=!ready||locked||!r.outside||Math.abs(r.outside)>100;
 next.hidden=!active;next.disabled=!active||S.recovery.pending||busy||failed||!ready;e.querySelector('.off').disabled=!ready||locked||r.follower.torque!==1;e.querySelector('.demo').disabled=!connected||busy}
}
$('axis').onchange=buttons;
async function poll(force=false){if((busy||stepping)&&!force)return;try{S=await request('/api/state');failed=false;render()}catch(e){failed=true;playing=false;message('Communication interrompue : '+e.message);buttons()}}
(async function loop(){await poll();setTimeout(loop,400)})();ports()
</script></body></html>"""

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

def motion_test():
    with tempfile.TemporaryDirectory() as td:
        root=Path(td)
        m=MotionManager(True,False,root/'cal.json',root/'program.json')
        def a(action,**d):return m.action(dict(action=action,**d))
        def reject(action,**d):
            try:a(action,**d)
            except ValueError:return
            raise AssertionError(action)
        a('connect',port='DEMO',arm='Follower')
        a('arm',confirm='AUTORISER')
        for i in EXPECTED:
            m.persist(i,{'min':1800,'max':2500,'rest':2050,'reverse':False,'validated':True})
        reject('prepare',kind='sequence',speed=30,acc=3,confirm='PREPARER')
        for i in EXPECTED:a('on',id=i,confirm='COUPLE')
        a('pose_capture',name='A',confirm='POSTURE')
        a('global_rest',name='A',confirm='REPOS')
        a('select',id=1)
        a('normalized',id=1,pct=100,speed=30,acc=3)
        assert u16(m.bus.reg[1],56)==2093
        a('pose_capture',name='B',confirm='POSTURE')
        a('seq_add',name='A');a('seq_add',name='B')
        a('prepare',kind='sequence',speed=30,acc=3,confirm='PREPARER')
        rid=m.run['id']
        reject('jog',id=1,delta=10,speed=20,acc=3)
        while m.run:
            m.last_step=0
            a('advance',run_id=rid)
        assert u16(m.bus.reg[1],56)==2093
        a('prepare',kind='rest',speed=30,acc=3,confirm='PREPARER')
        rid=m.run['id'];a('pause');reject('advance',run_id=rid)
        a('disconnect');a('connect',port='DEMO',arm='Follower')
        assert m.global_rest=='A' and m.sequence==['A','B'] and not m.allowed
        a('arm',confirm='AUTORISER')
        for i in EXPECTED:a('on',id=i,confirm='COUPLE')
        a('prepare',kind='pose',name='B',speed=30,acc=3,confirm='PREPARER')
        rid=m.run['id'];m.bus.reg[3][65]=1
        reject('advance',run_id=rid)
        assert not m.run and not m.allowed
    print('Autotest hérité v0.4 : postures, repos global, JSON, interpolation, interruption, défaut et rechargement OK.')

def leader_test():
    with tempfile.TemporaryDirectory() as td:
        root=Path(td)
        m=LeaderManager(True,False,root/'cal.json',root/'program.json',root/'leader.json')
        def a(action,**d):return m.action(dict(action=action,**d))
        def reject(action,**d):
            try:a(action,**d)
            except ValueError:return
            raise AssertionError(action)
        a('connect',port='DEMO',arm='Follower')
        a('arm',confirm='AUTORISER')
        for i in EXPECTED:m.persist(i,{'min':1000,'max':3000,'rest':1800,'reverse':False,'validated':True})
        a('disconnect');a('connect',port='DEMO',arm='Leader')
        reject('arm',confirm='AUTORISER');reject('off',id=1);reject('stop')
        initial={i:bytes(r) for i,r in m.bus.reg.items()}
        for i in EXPECTED:
            for name,p in [('min',700),('max',2800),('rest',2000)]:
                # Simulate continuous sweep crossing intermediate raw samples.
                cur=u16(m.bus.reg[i],56)
                m.bus.reg[i][56:58]=word((cur+p)//2);m.state()
                m.bus.reg[i][56:58]=word(p)
                a('leader_capture',id=i,point=name)
            a('leader_reverse',id=i,value=(i==2))
            a('leader_validate',id=i,confirm='VALIDER')
        assert m.project(1,700)==1000 and m.project(1,2000)==1800 and m.project(1,2800)==3000
        assert m.project(2,700)==3000 and m.project(2,2000)==1800 and m.project(2,2800)==1000
        assert m.project(1,699) is None
        assert all(bytes(r[:56])==initial[i][:56] for i,r in m.bus.reg.items())
        a('disconnect');a('connect',port='DEMO',arm='Leader')
        assert len([c for c in m.leader_cal.values() if c['validated']])==6 and m.ref_cal
        m.bus.reg[1][56:58]=word(4090);m.state()
        m.bus.reg[1][56:58]=word(3);m.state()
        assert 1 in m.wrap_seen and m.project(1,2000) is None
        a('leader_reset',id=1,confirm='REINITIALISER')
        m.bus.reg[1][40]=1;reject('leader_capture',id=1,point='min')
        m.bus.reg[1][40]=0
        m.bus.reg[1][56:58]=word(1000);a('leader_capture',id=1,point='min')
        m.bus.reg[1][56:58]=word(2000);a('leader_capture',id=1,point='max')
        m.bus.reg[1][56:58]=word(1500);a('leader_capture',id=1,point='rest')
        reject('leader_validate',id=1,confirm='VALIDER')
    print('Autotest hérité v0.5 : calibration passive, persistance, mapping 3 points et sens inverse, verrou total des écritures, rollover et refus couple actif OK.')

def dual_test():
    with tempfile.TemporaryDirectory() as td:
        m=DualManager(True,False,td)
        def a(action,**d):return m.action(dict(action=action,**d))
        def reject(action,**d):
            try:a(action,**d)
            except ValueError:return
            raise AssertionError(action)
        reject('connect',leader='DEMO-LEADER',follower='DEMO-LEADER')
        a('connect',leader='DEMO-LEADER',follower='DEMO-FOLLOWER')
        reject('arm',confirm='AUTORISER')
        a('identity_start');reject('identity_finish',confirm='LEADER')
        a('demo_jog',id=1,delta=50);a('identity_finish',confirm='LEADER')
        a('arm',confirm='AUTORISER')
        for i in EXPECTED:a('on',id=i,confirm='COUPLE')
        reject('start',axes=[1],speed=30,confirm='SUIVRE')
        a('align',id=1,speed=30,confirm='ALIGNER')
        a('start',axes=[1],speed=30,confirm='SUIVRE');rid=m.run['id']
        a('step',run_id=rid);a('step',run_id=rid)
        assert 1 in m.tested
        a('pause');reject('step',run_id=rid)
        reject('start',axes=[1,2,3,4,5,6],speed=30,confirm='SUIVRE')
        a('start',axes=[1],speed=30,confirm='SUIVRE');rid=m.run['id']
        m.f.bus.reg[3][65]=1;reject('step',run_id=rid)
        assert m.run is None and not m.f.allowed
        try:m.l.bus.write(1,40,[1])
        except ValueError:pass
        else:raise AssertionError('Leader write')
        m.close()
    print('Autotest v0.6.2 : double bus, identité, armement, alignement, suivi, refus collectif, arrêt et défaut OK.')

def recovery_test():
    with tempfile.TemporaryDirectory() as td:
        m=DualManager(True,False,td)
        def a(action,**d):return m.action(dict(action=action,**d))
        def reject(action,**d):
            try:a(action,**d)
            except ValueError:return
            raise AssertionError(action)
        a('connect',leader='DEMO-LEADER',follower='DEMO-FOLLOWER')
        a('identity_start');a('demo_jog',id=1,delta=50);a('identity_finish',confirm='LEADER');a('arm',confirm='AUTORISER')
        m.f.cal['2'].update(min=2023,max=4088,rest=2176)
        b=m.f.bus;reg=b.reg[2]
        reg[56:58]=word(1963)
        before={i:bytes(b.reg[i]) for i in EXPECTED if i!=2}
        cal=json.dumps(m.f.cal,sort_keys=True)
        reject('on',id=2,confirm='COUPLE')
        reject('recover_start',id=2,confirm='NON')
        reg[56:58]=word(1922);reject('recover_start',id=2,confirm='RECUPERER')
        reg[56:58]=word(1963);reg[9:11]=word(2000);reject('recover_start',id=2,confirm='RECUPERER')
        reg[9:11]=word(0)
        a('recover_start',id=2,confirm='RECUPERER')
        assert u16(reg,56)==1963 and reg[40]==1
        reject('on',id=1,confirm='COUPLE')
        reject('align',id=2,speed=20,confirm='ALIGNER')
        reject('start',axes=[2],speed=20,confirm='SUIVRE')
        reject('recover_step',id=1,recovery_id=m.recovery['id'],seq=0)
        steps=0
        while m.recovery:
            state=m.state()
            r=state['recovery']
            if not r:break
            old=u16(reg,56)
            a('recover_step',id=2,recovery_id=r['id'],seq=r['seq'])
            assert 0<u16(reg,56)-old<=10
            reject('recover_step',id=2,recovery_id=r['id'],seq=r['seq'])
            steps+=1
            assert steps<=7
        assert u16(reg,56)>=2023 and steps==6
        assert cal==json.dumps(m.f.cal,sort_keys=True)
        assert before=={i:bytes(b.reg[i]) for i in EXPECTED if i!=2}
        assert not m.fpath.exists() and not m.lpath.exists()
        # High side and cancellation must not release torque or issue subsequent goals.
        reg[56:58]=reg[42:44]=word(4093)
        a('recover_start',id=2,confirm='RECUPERER');r=m.state()['recovery']
        a('recover_step',id=2,recovery_id=r['id'],seq=r['seq'])
        assert u16(reg,56)==4083
        m.state();assert m.recovery is None
        reg[56:58]=reg[42:44]=word(1963)
        a('recover_start',id=2,confirm='RECUPERER');r=m.state()['recovery']
        a('lock');reject('recover_step',id=2,recovery_id=r['id'],seq=r['seq'])
        assert reg[40]==1 and u16(reg,56)==1963
        a('arm',confirm='AUTORISER')
        # Reproduce the measured F2 after the real v0.6.1 timeout.
        reg[56:58]=word(1980);reg[42:44]=word(1985)
        a('recover_start',id=2,confirm='RECUPERER')
        steps=0
        while m.recovery:
            r=m.state()['recovery']
            if not r:break
            old=u16(reg,56)
            a('recover_step',id=2,recovery_id=r['id'],seq=r['seq'])
            goal=u16(reg,42)
            assert 0<goal-old<=10
            # Actual servo stops 5 counts short of each goal.
            reg[56:58]=word(goal-5)
            assert u16(reg,56)>old
            steps+=1
            assert steps<=10
        assert steps==9 and u16(reg,56)==2025 and u16(reg,42)==2030
        assert cal==json.dumps(m.f.cal,sort_keys=True)
        assert before=={i:bytes(b.reg[i]) for i in EXPECTED if i!=2}
        # A stalled 10-count step still times out and locks.
        reg[56:58]=reg[42:44]=word(1980)
        a('recover_start',id=2,confirm='RECUPERER');r=m.state()['recovery']
        a('recover_step',id=2,recovery_id=r['id'],seq=r['seq'])
        reg[56:58]=word(1980)
        m.recovery['since']-=6
        m.state()
        assert m.recovery is None and not m.f.allowed and reg[40]==1
        m.close()
    print('Autotest v0.6.2 : écart statique simulé de 5 pas, F2 1980 → 2025 en 9 pas manuels ; blocage réel toujours refusé.')
    print('Autotest récupération : F2 1963 → 2023, sens inverse, limites, refus, isolation, annulation et calibration intacte OK.')

def main():
    parser=argparse.ArgumentParser(description='DroneGo Servo Manager v0.6.2')
    parser.add_argument('--demo',action='store_true',help='Simulation, sans accès USB')
    parser.add_argument('--self-test',action='store_true',help='Tests sans matériel')
    parser.add_argument('--http-port',type=int,default=8080)
    parser.add_argument('--maintenance',action='store_true',help='Interface monobus v0.5 : calibration et postures')
    args=parser.parse_args()
    if args.self_test: self_test(); motion_test(); leader_test(); dual_test(); recovery_test(); return
    if not args.demo:
        try: import serial
        except ImportError: parser.error('PySerial manquant : python -m pip install pyserial==3.5')
    global HTML
    if args.maintenance: manager=LeaderManager(args.demo)
    else: manager=DualManager(args.demo);HTML=DUAL_HTML
    server=ThreadingHTTPServer(('127.0.0.1',args.http_port),make_handler(manager,args.http_port))
    print(f'DroneGo Servo Manager v0.6.2 — http://127.0.0.1:{args.http_port}',flush=True)
    print('Lecture seule au démarrage. Ctrl+C pour fermer. Arrêt logiciel ≠ arrêt physique.',flush=True)
    if args.demo: print('SIMULATION : aucun servo réel.',flush=True)
    try: server.serve_forever()
    except KeyboardInterrupt: pass
    finally:
        server.server_close()
        with manager.lock:
            if isinstance(manager,DualManager):manager.close()
            elif manager.bus:manager.bus.close()
        print('Serveur fermé. Aucun ordre de couple automatique ; couper la puissance si nécessaire.')

if __name__=='__main__': main()
