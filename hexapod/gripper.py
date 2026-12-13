"""One/two-servo gripper. No assumed mechanical limits or channel assignment."""
import hashlib
import json
import math
import struct


def validate(config):
    g=config.get('gripper',{'enabled':False,'servos':[]})
    if type(g.get('enabled')) is not bool:raise ValueError('gripper.enabled must be boolean')
    if not g['enabled']:return []
    if g.get('calibrated') is not True:raise ValueError('Gripper needs measured calibration')
    servos=g.get('servos',[])
    if len(servos) not in (1,2):raise ValueError('Gripper needs one or two servo profiles')
    channels={(s['board'],s['channel']) for s in config['servos']}
    for s in servos:
        if type(s['board'])is not int or s['board'] not in (0,1) or type(s['channel'])is not int or not 0<=s['channel']<16:
            raise ValueError('Invalid gripper channel')
        key=(s['board'],s['channel'])
        if key in channels:raise ValueError('Gripper channel conflicts with another servo')
        channels.add(key)
        for k in ('min_us','max_us','open_us','closed_us','neutral_us'):
            if type(s[k])is not int:raise ValueError('Gripper pulses must be integer microseconds')
        if not 500<=s['min_us']<s['max_us']<=2500:raise ValueError('Invalid gripper limits')
        if any(not s['min_us']<=s[k]<=s['max_us'] for k in ('open_us','closed_us','neutral_us')):
            raise ValueError('Gripper endpoint outside limits')
    return servos


def fingerprint(config):
    servos=validate(config)
    return list(struct.unpack('<8H',hashlib.sha256(json.dumps(servos,sort_keys=True,separators=(',',':')).encode()).digest()[:16]))


class Gripper:
    def __init__(self,config):
        self.servos=validate(config)
        self.targets=[s['neutral_us'] for s in self.servos]
        self.position=None
    def command(self,position):
        if not self.servos:raise ValueError('Gripper is disabled until channels and measured limits are supplied')
        if isinstance(position,bool) or not isinstance(position,(int,float)) or not math.isfinite(position) or not 0<=position<=1:
            raise ValueError('Gripper position must be 0 (open) through 1 (closed)')
        self.targets=[round(s['open_us']+position*(s['closed_us']-s['open_us'])) for s in self.servos]
        self.position=position
    def reset(self):
        self.targets=[s['neutral_us'] for s in self.servos];self.position=None
