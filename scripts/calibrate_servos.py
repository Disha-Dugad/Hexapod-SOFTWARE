"""Convert measured joint-angle/pulse pairs; never enables motors."""
import argparse,csv,json,math,sys,tempfile
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from hexapod.kinematics import load_config,neutral_feet,solve_body,pulses

def apply(c,rows):
 if len(rows)!=18 or {r['name'] for r in rows}!={s['name'] for s in c['servos']}:raise ValueError('Need exactly one row per joint')
 data={r['name']:r for r in rows}
 for s in c['servos']:
  r=data[s['name']];v={k:float(r[k]) for k in ('angle1_deg','pulse1_us','angle2_deg','pulse2_us','min_deg','max_deg','min_us','max_us')}
  if not all(math.isfinite(x) for x in v.values()):raise ValueError('Nonfinite calibration')
  if any(v[k]!=int(v[k]) for k in ('pulse1_us','pulse2_us','min_us','max_us')):raise ValueError('Whole microseconds required')
  a,b=map(math.radians,(v['angle1_deg'],v['angle2_deg']))
  if abs(b-a)<.05 or v['pulse1_us']==v['pulse2_us']:raise ValueError('Separated measurements required')
  if not all(v['min_deg']<=v[k]<=v['max_deg'] for k in ('angle1_deg','angle2_deg')):raise ValueError('Angle outside limits')
  if not all(v['min_us']<=v[k]<=v['max_us'] for k in ('pulse1_us','pulse2_us')):raise ValueError('Pulse outside limits')
  slope=(v['pulse2_us']-v['pulse1_us'])/(b-a)
  # New measured joint calibration supersedes any imported sheet curve.
  s.pop('angle_pulse_curve',None)
  s.update(zero_us=v['pulse1_us']-slope*a,direction=1 if slope>0 else -1,us_per_rad=abs(slope),min_rad=math.radians(v['min_deg']),max_rad=math.radians(v['max_deg']),min_us=int(v['min_us']),max_us=int(v['max_us']))
 c['calibrated']=False
 return c

def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('config');p.add_argument('csv');p.add_argument('output',type=Path);a=p.parse_args()
 if a.output.exists():p.error('Choose a new output filename')
 with open(a.csv,newline='') as f:c=apply(load_config(a.config),list(csv.DictReader(f)))
 with tempfile.TemporaryDirectory() as d:
  t=Path(d)/'c.json';t.write_text(json.dumps(c));c=load_config(t);pulses(solve_body(neutral_feet(c),c),c)
 a.output.write_text(json.dumps(c,indent=2));print('Values applied; calibration flag remains false pending physical review.')
if __name__=='__main__':main()
