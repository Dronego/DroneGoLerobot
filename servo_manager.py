#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""DroneGo Servo Manager 0.2 — macOS / Python 3.9 / PySerial 3.5.
Lancement : python servo_manager.py ; simulation : python servo_manager.py --demo
Sources :
https://github.com/ftservo/FTServo_Arduino/blob/main/src/SMS_STS.h
https://github.com/ftservo/ftservo-wiki/blob/main/docs/en/reference/protocol/index.md
https://huggingface.co/docs/lerobot/so100
https://github.com/TheRobotStudio/SO-ARM100/blob/main/SO100.md
https://wiki.seeedstudio.com/robotics/soarm_physical_ai_course_chapter_6/
2048 est le milieu numérique (180°), utilisé dans l'ancienne procédure SO100.
Ne pas confondre avec zéro articulaire ou limites calibrées. Aucun offset modifié.
"""
import argparse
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
LOGFILE = Path(__file__).resolve().with_name('servo_manager.log')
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
    def __init__(self, demo=False, log=True):
        self.lock = threading.RLock()
        self.demo = demo
        self.log_enabled = log
        self.bus = None
        self.port = ''
        self.arm = 'Leader'
        self.allowed = False
        self.ids = set(EXPECTED)
        self.events = []
        self.last = []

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

    def scan(self):
        self.require()
        found = [i for i in range(254) if self.bus.ping(i)]
        self.ids = EXPECTED | set(found)
        self.log('Scan : '+str(found))
        return found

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

    def position_info(self, sid):
        self.enable_required()
        mode = self.read(sid,33,1)[0]
        if self.read(sid,65,1)[0]: raise ValueError(f'ID {sid} : défaut matériel actif.')
        if mode != 0: raise ValueError(f'ID {sid} : mode {mode}, position mode 0 requis.')
        limits = self.read(sid,9,4)
        lo, hi = u16(limits), u16(limits,2)
        pos = signed(u16(self.read(sid,56,2)),32768)
        if not 0 <= lo < hi <= 4095 or not lo <= pos <= hi:
            raise ValueError('Position/limites EEPROM incompatibles avec un mouvement sûr.')
        return pos, lo, hi

    def target(self, sid, pos, speed, acc):
        self.write(sid,41,bytes([acc])+word(pos)+word(0)+word(speed))
        self.verify(sid,41,bytes([acc])+word(pos)+word(0)+word(speed))

    def torque_on(self, sid, d):
        if d.get('confirm') != 'COUPLE': raise ValueError('Confirmation COUPLE requise.')
        pos, _, _ = self.position_info(sid)
        if self.read(sid,40,1)[0] != 0: raise ValueError('Couple déjà actif ; OFF avant réactivation.')
        # Preload the measured position, not a stale goal. A firmware may energize
        # on goal write, so this action itself requires explicit clearance.
        try:
            self.target(sid,pos,100,10)
            self.write(sid,40,[1])
            self.verify(sid,40,[1])
        except Exception:
            self.allowed = False
            try: self.torque_off(sid)
            except Exception as exc: self.log('Couple OFF non confirmé : '+str(exc))
            raise
        self.log(f'ID {sid} : couple ON, maintien à {pos}')

    def move(self, sid, d, center=False):
        pos, lo, hi = self.position_info(sid)
        speed = integer(d,'speed',1,500)
        acc = integer(d,'acc',1,50)
        goal = 2048 if center else integer(d,'goal',0,4095)
        if not lo <= goal <= hi: raise ValueError(f'Consigne hors limites EEPROM {lo}..{hi}')
        if self.read(sid,40,1)[0] != 1: raise ValueError('Activer le couple individuellement avant mouvement.')
        if center:
            if d.get('confirm') != 'SERVO LIBRE':
                raise ValueError('Servo démonté, sans charge et sans obstacle : confirmation requise.')
            if self.scan() != [sid]: raise ValueError('Centrage : un seul servo physique sur le bus.')
        else:
            if d.get('confirm') != 'MOUVEMENT': raise ValueError('Confirmation MOUVEMENT requise.')
            if abs(goal-pos) > 128: raise ValueError('Déplacement limité à 128 pas (~11,25°) par commande avant calibration.')
        try:
            self.target(sid,goal,speed,acc)
        except Exception:
            self.allowed = False
            self.log('Consigne non confirmée ; vérifier le moteur, soutenir le bras avant COUPLE OFF.')
            raise
        self.log(f'ID {sid} : consigne {goal}, vitesse {speed}, accélération {acc}')
        return 'Consigne relue ; vérifier la position réelle avant toute autre commande.'

    def set_id(self, d):
        self.enable_required()
        old = integer(d,'id',0,253)
        new = integer(d,'new',0,253)
        if old == new: raise ValueError('Identifiants identiques.')
        if d.get('confirm') != 'EEPROM': raise ValueError('Confirmation EEPROM requise.')
        if self.scan() != [old]: raise ValueError('Isoler physiquement un seul servo et vérifier son ID.')
        if self.read(old,40,1)[0] != 0: raise ValueError('Désactiver le couple avant adressage.')
        try:
            self.write(old,55,[0])
            self.verify(old,55,[0])
            # ID change ACK can arrive under old or new ID; verify by readback.
            try: self.write(old,5,[new])
            except TimeoutError: pass
            time.sleep(.15)
            if not self.bus.ping(new) or self.bus.ping(old):
                raise ValueError('Nouvel ID non confirmé ; rescanner.')
            self.verify(new,5,[new])
        finally:
            # Attempt convergence to locked state regardless of write outcome.
            failures = []
            for sid in (new,old):
                if self.bus.ping(sid):
                    try:
                        self.write(sid,55,[1])
                        self.verify(sid,55,[1])
                    except Exception as exc: failures.append(str(exc))
            if failures:
                self.log('ATTENTION verrouillage EEPROM non confirmé : '+str(failures))
                raise ValueError('Verrouillage non confirmé ; couper l’alimentation et contrôler.')
        self.ids = EXPECTED | {new}
        self.allowed = False
        self.log(f'EEPROM : ID {old} -> {new}, verrouillé. Vérifier après redémarrage.')
        return 'Nouvel ID confirmé. Couper/rétablir l’alimentation puis rescanner pour vérifier la persistance.'

    def action(self, d):
        with self.lock:
            a = d.get('action')
            if a == 'connect': self.connect(d)
            elif a == 'disconnect':
                self.require()
                # No hidden motor writes; user must stop or support hardware.
                self.bus.close(); self.bus = None; self.allowed = False; self.port = ''
                self.log('Déconnexion ; aucun ordre de couple envoyé.')
            elif a == 'scan': return self.scan()
            elif a == 'arm':
                self.require()
                if d.get('confirm') != 'AUTORISER': raise ValueError('Confirmation requise.')
                self.allowed = True
                self.log('Commandes autorisées explicitement')
            elif a == 'lock':
                self.allowed = False
                self.log('Commandes verrouillées ; couple inchangé')
            elif a == 'stop': return self.stop()
            elif a == 'id': return self.set_id(d)
            elif a in ('off','on','move','center'):
                sid = integer(d,'id',0,253)
                self.require()
                if a == 'off': self.torque_off(sid)
                elif a == 'on': self.torque_on(sid,d)
                else: return self.move(sid,d,a=='center')
            else: raise ValueError('Action inconnue')
            return 'OK'

    def state(self):
        with self.lock:
            return {'demo':self.demo,'port':self.port,'arm':self.arm,
                'allowed':self.allowed,'servos':self.snapshot(),'log':self.events[-30:]}

HTML = r'''<!doctype html>
<html lang="fr"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>DroneGo Servo Manager 0.2</title>
<style>
:root{color-scheme:dark;--bg:#101820;--panel:#192832;--edge:#30444f;--muted:#a1b4bd;--green:#54d99a;--blue:#8ac8fa}
*{box-sizing:border-box}body{background:var(--bg);color:#eaf1f4;font:15px system-ui,sans-serif;max-width:1280px;margin:auto;padding:24px}h1{font-size:27px;margin:0}h2{font-size:17px;margin:0 0 12px}h3{font-size:15px;margin:0}.muted,small{color:var(--muted)}
header{display:flex;align-items:center;justify-content:space-between;flex-wrap:wrap;gap:12px;margin-bottom:20px}.panel,.card{background:var(--panel);border:1px solid var(--edge);border-radius:12px;padding:16px}.panel{margin-bottom:14px}.row{display:flex;gap:10px;align-items:center;flex-wrap:wrap}.spread{justify-content:space-between}label{display:flex;flex-direction:column;gap:5px;font-size:12px;color:var(--muted)}button,input,select{font:inherit;background:#101b23;color:#edf4f7;border:1px solid #485d6a;border-radius:7px;padding:8px}button{cursor:pointer}button:hover{border-color:var(--blue)}button:disabled{opacity:.42;cursor:not-allowed}button.primary{background:#1b553e;border-color:#408965}button.stop{background:#a52a35;border-color:#f27178;font-weight:700}input[type=number]{width:90px}select{max-width:100%}.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(280px,1fr));gap:14px}.dial{width:128px;height:128px;display:block;margin:auto}.angle{text-align:center;font-size:29px;font-weight:650;font-variant-numeric:tabular-nums}.meta{display:grid;grid-template-columns:1fr 1fr;gap:5px 12px;margin:12px 0;font-size:13px}.meta div{border-bottom:1px solid var(--edge);padding:5px 0;display:flex;justify-content:space-between;gap:4px}.ok{color:var(--green)}.bad{color:#ff9797}.warn{color:#ffd18e}.controls{border-top:1px solid var(--edge);padding-top:12px;margin-top:12px}.status{padding:10px;border-left:3px solid var(--blue);background:#14232e;margin-bottom:14px;white-space:pre-wrap;overflow-wrap:anywhere}pre{white-space:pre-wrap;max-height:250px;overflow:auto;font-size:12px}a{color:var(--blue)}details{margin-top:14px}summary{cursor:pointer}.inputrow{display:flex;gap:8px;flex-wrap:wrap}.inputrow label{flex:1} .inputrow input{width:100%}
</style></head><body>
<header><div><h1>DroneGo Servo Manager <small>v0.2</small></h1><div class="muted">SO-ARM100 Pro · Feetech STS3215 · 1 Mbit/s</div></div><div id="mode" class="warn">Lecture seule</div></header>
<div class="panel"><div class="row"><label>Bras<select id="arm"><option>Leader</option><option>Follower</option></select></label><label>Port USB<select id="port"></select></label><button id="refresh">Actualiser</button><button id="connect" class="primary">Connecter</button><button id="disconnect">Déconnecter</button><button id="scan">Scanner tous les ID</button></div><div class="row" style="margin-top:12px"><button id="unlock">Autoriser les commandes</button><button id="lock">Verrouiller les commandes</button><button id="stop" class="stop">COUPLE OFF — TOUS</button></div><p class="muted" style="margin-bottom:0">Un seul bus à la fois. Soutenir le bras avant de libérer le couple (risque de chute). Couper la puissance en cas de danger ; le bouton logiciel dépend du bus USB.</p></div>
<div class="status" id="message" role="status">Choisir le port, puis connecter.</div>
<div class="row spread" style="margin-bottom:12px"><h2 id="title">Servomoteurs</h2><span id="counts" class="muted">Non connecté</span></div>
<div class="grid" id="cards"></div>
<details class="panel"><summary>Adressage EEPROM — un seul servo physiquement connecté</summary><p class="warn">Couper l'alimentation avant de changer les câbles. Vérifier que le couple est OFF, et qu'un seul moteur est connecté, même si plusieurs partagent le même ID. Cette opération modifie l'EEPROM.</p><div class="row"><label>ID actuel<input id="old" type="number" min="0" max="253" value="1"></label><label>Nouvel ID<input id="new" type="number" min="0" max="253" value="2"></label><button id="setid">Écrire et vérifier l'ID</button></div></details>
<details class="panel"><summary>Référence de montage SO-100</summary><p>2048 = milieu numérique de l'encodeur (180°), pas un zéro articulaire. La procédure historique SO-100 centre les servos avant montage. Le bouton de centrage ne modifie ni offset ni limites et exige un seul servo démonté. Respecter l'orientation des palonniers et des pièces dans le guide officiel ; calibrer les articulations après assemblage.</p><a href="https://huggingface.co/docs/lerobot/so100" target="_blank" rel="noopener">Guide SO-100</a> · <a href="https://github.com/TheRobotStudio/SO-ARM100/blob/main/SO100.md" target="_blank" rel="noopener">TheRobotStudio</a> · <a href="https://github.com/ftservo/FTServo_Arduino/blob/main/src/SMS_STS.h" target="_blank" rel="noopener">Registres Feetech</a></details>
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
 if(busy)return;busy=true;updateButtons();msg(action==='scan'||action==='center'||action==='id'?'Opération en cours (scan complet, quelques secondes)…':'Commande en cours…');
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
$('scan').onclick=()=>act('scan');$('unlock').onclick=()=>{if(confirmText('Assurer un espace libre, fixer les moteurs et vérifier la tension. Aucune commande automatique.','AUTORISER'))act('arm',{confirm:'AUTORISER'})};
$('lock').onclick=()=>act('lock');$('stop').onclick=()=>{if(confirm('Libérer tous les axes ? Soutenir le bras : il peut tomber.'))act('stop')};
$('setid').onclick=()=>{if(confirmText('Un seul servo physiquement connecté, couple OFF. Écriture permanente de l’identifiant.','EEPROM'))act('id',{id:Number($('old').value),new:Number($('new').value),confirm:'EEPROM'})};
function build(s){
 const el=document.createElement('article');el.className='card';el.id='card'+s.id;
 el.innerHTML='<div class="row spread"><h3></h3><span class="online"></span></div><svg class="dial" viewBox="0 0 120 120"><circle cx="60" cy="60" r="52" stroke="#405663" stroke-width="5" fill="none"/><g class="needle"><line x1="60" y1="60" x2="60" y2="12" stroke="#54d99a" stroke-width="5" stroke-linecap="round"/></g><circle cx="60" cy="60" r="5" fill="#eaf1f4"/></svg><div class="angle">—</div><div class="meta"></div><div class="controls"><div class="row"><button class="on">Couple ON</button><button class="off">Couple OFF</button></div><div class="inputrow" style="margin:10px 0"><label>Position (pas)<input class="goal" type="number" min="0" max="4095" value="2048"></label><label>Vitesse (brute)<input class="speed" type="number" min="1" max="500" value="100"></label><label>Accél. (brute)<input class="acc" type="number" min="1" max="50" value="10"></label></div><div class="row"><button class="move">Déplacer</button><button class="use">Copier position</button><button class="center">Centrer 2048</button></div><small>Déplacement limité à 128 pas hors centrage.</small></div>';
 const q=sel=>el.querySelector(sel);
 q('h3').textContent='ID '+s.id+' · '+s.name;
 const args=()=>({id:s.id,goal:Number(q('.goal').value),speed:Number(q('.speed').value),acc:Number(q('.acc').value)});
 q('.on').onclick=()=>{if(confirmText('Le moteur peut se mettre en mouvement. Espace libre et servo fixé ?','COUPLE'))act('on',{id:s.id,confirm:'COUPLE'})};
 q('.off').onclick=()=>{if(confirm('Soutenir la charge avant libération du couple. Continuer ?'))act('off',{id:s.id})};
 q('.move').onclick=()=>{if(confirmText('Appliquer la consigne au servo '+s.id+' ?','MOUVEMENT'))act('move',{...args(),confirm:'MOUVEMENT'})};
 q('.center').onclick=()=>{if(confirmText('Un seul moteur branché, démonté, fixé et libre sur toute sa course ?','SERVO LIBRE'))act('center',{...args(),confirm:'SERVO LIBRE'})};
 q('.use').onclick=()=>{const v=state.servos.find(x=>x.id===s.id);if(v&&v.online)q('.goal').value=v.pos};
 $('cards').append(el);return el
}
function render(){
 $('mode').textContent=(state.demo?'SIMULATION · ':'')+(state.allowed?'Commandes autorisées':'Lecture seule');
 $('mode').className=state.allowed?'ok':'warn';
 $('title').textContent=state.port?'Bus '+state.arm:'Servomoteurs';
 $('counts').textContent=state.port?state.servos.filter(s=>s.online).length+' / '+state.servos.length+' détectés':'Non connecté';
 const ids=state.servos.map(s=>'card'+s.id);for(const el of [...$('cards').children])if(!ids.includes(el.id))el.remove();
 for(const s of state.servos){const el=$('card'+s.id)||build(s),q=sel=>el.querySelector(sel);
 q('.online').textContent=s.online?(s.torque?'Couple ON':'Couple OFF'):'Hors ligne';q('.online').className='online '+(s.online?(s.torque?'warn':'ok'):'bad');
 q('.angle').textContent=s.online?s.angle.toFixed(2)+'°':'—';q('.needle').setAttribute('transform','rotate('+(s.online?s.angle:0)+' 60 60)');
 const fields=s.online?[['Encodeur',s.pos],['Consigne',s.goal],['Tension',s.voltage.toFixed(1)+' V'],['Température',s.temperature+' °C'],['Vitesse brute',s.speed],['Charge brute',s.load],['Courant brut',s.current],['Mouvement',s.moving?'Oui':'Non'],['Erreur / statut',s.error+' / '+s.status],['EEPROM',s.locked?'Verrouillée':'Déverrouillée']]:[['Réponse','Absente']];
 q('.meta').replaceChildren(...fields.map(([k,v])=>{const d=document.createElement('div'),a=document.createElement('span'),b=document.createElement('b');a.textContent=k;b.textContent=v;d.append(a,b);return d}));
 }
 $('log').textContent=state.log.join('\n');updateButtons()
}
function updateButtons(){
 const connected=!!state.port, locked=busy||failed;
 for(const id of ['refresh','connect','port','arm'])$(id).disabled=locked||connected;
 for(const id of ['disconnect','scan','unlock','lock','stop'])$(id).disabled=locked||!connected;
 $('setid').disabled=locked||!state.allowed||!connected;
 for(const s of state.servos){const el=$('card'+s.id);if(!el)continue;const q=x=>el.querySelector(x);q('.off').disabled=locked||!s.online;q('.on').disabled=locked||!state.allowed||!s.online||s.torque!==0||!!s.error||!!s.status;
 for(const c of ['.move','.center'])q(c).disabled=locked||!state.allowed||!s.online||s.torque!==1||!!s.error||!!s.status;q('.use').disabled=!s.online}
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
    m=Manager(True,False)
    m.action({'action':'connect','port':'DEMO','arm':'Leader'})
    assert len(m.state()['servos'])==6 and not m.allowed
    try: m.action({'action':'on','id':1,'confirm':'COUPLE'})
    except ValueError: pass
    else: raise AssertionError('commandes non verrouillées')
    m.action({'action':'arm','confirm':'AUTORISER'})
    m.action({'action':'on','id':1,'confirm':'COUPLE'})
    assert m.bus.reg[1][40]==1
    pos=u16(m.bus.reg[1],56)
    try: m.action({'action':'move','id':1,'goal':pos+200,'speed':100,'acc':10,'confirm':'MOUVEMENT'})
    except ValueError: pass
    else: raise AssertionError('limite delta ignorée')
    m.action({'action':'move','id':1,'goal':pos+50,'speed':100,'acc':10,'confirm':'MOUVEMENT'})
    assert u16(m.bus.reg[1],56)==pos+50
    m.action({'action':'stop'})
    assert not m.allowed and all(r[40]==0 for r in m.bus.reg.values())
    m.action({'action':'arm','confirm':'AUTORISER'})
    try: m.action({'action':'id','id':1,'new':9,'confirm':'EEPROM'})
    except ValueError: pass
    else: raise AssertionError('adressage multi-servo accepté')
    m.bus.reg={1:m.bus.reg[1]}
    m.action({'action':'id','id':1,'new':9,'confirm':'EEPROM'})
    assert 9 in m.bus.reg and 1 not in m.bus.reg and m.bus.reg[9][55]==1
    m.action({'action':'arm','confirm':'AUTORISER'})
    m.action({'action':'on','id':9,'confirm':'COUPLE'})
    m.action({'action':'center','id':9,'speed':100,'acc':10,'confirm':'SERVO LIBRE'})
    assert u16(m.bus.reg[9],56)==2048
    print('Autotest OK : trame, verrouillage, mouvement, limites, arrêt, EEPROM, centrage (simulation).')

def main():
    parser=argparse.ArgumentParser(description='DroneGo Servo Manager v0.2')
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
    print(f'DroneGo Servo Manager v0.2 — http://127.0.0.1:{args.http_port}',flush=True)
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
