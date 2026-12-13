import copy,json,struct,time,unittest
from pathlib import Path
from unittest.mock import patch
import numpy as np
from hexapod.imu_bno055 import BNO055,rotation,validate
from hexapod.kinematics import load_config
from hexapod.server import Runtime
ROOT=Path(__file__).resolve().parents[1]

class Bus:
    def __init__(self,n):self.reg={0:0xA0,0x35:255,0x39:5,0x3A:0};self.closed=False;self.q=[16384,0,0,0]
    def write_byte_data(self,a,r,v):self.reg[r]=v
    def read_byte_data(self,a,r):return self.reg.get(r,0)
    def read_i2c_block_data(self,a,r,n):return list(struct.pack('<16h',100,-200,981,0,0,0,16,-32,48,0,0,0,*self.q))
    def close(self):self.closed=True
    def write_i2c_block_data(self,a,r,v):self.offsets=v

class ImuTests(unittest.TestCase):
    def setUp(self):self.profile=json.loads((ROOT/'config/runtime.json').read_text())['imu']
    def device(self):return BNO055(self.profile,Bus,lambda _:None)
    def test_units_and_fusion(self):
        d=self.device();s=d.read();np.testing.assert_allclose(s['accel_mps2'],[1,-2,9.81]);np.testing.assert_allclose(s['gyro_dps'],[1,-2,3]);self.assertAlmostEqual(s['roll_deg'],0);self.assertIsNone(s['yaw_deg']);d.close();self.assertTrue(d.bus.closed)
    def test_mount_rotation(self):
        self.profile['mounting_rpy_deg']=[90,0,0];s=self.device().read()
        self.assertAlmostEqual(s['roll_deg'],-90);np.testing.assert_allclose(s['accel_mps2'],[1,-9.81,-2],atol=1e-8)
    def test_ndof_requires_calibration_for_yaw(self):
        self.profile['fusion_mode']='NDOF';d=self.device();self.assertAlmostEqual(d.read()['yaw_deg'],0)
        d.bus.reg[0x35]=0;self.assertIsNone(d.read()['yaw_deg'])
    def test_invalid_profile_before_bus_open(self):
        for key,value in [('address','0x68'),('rate_hz',float('nan')),('timeout_s',float('nan')),('calibration_bytes',[0]),('mounting_rpy_deg',[0,float('nan'),0])]:
            p=copy.deepcopy(self.profile);p[key]=value
            with self.assertRaises(ValueError):BNO055(p,lambda _:self.fail('bus opened'),lambda _:None)
    def test_chip_mismatch_closes_bus(self):
        b=Bus(1);b.reg[0]=0
        with self.assertRaises(OSError):BNO055(self.profile,lambda _:b,lambda _:None)
        self.assertTrue(b.closed)
    def test_sensor_fault_and_bad_quaternion(self):
        d=self.device();d.bus.reg[0x3A]=1
        with self.assertRaises(OSError):d.read()
        d.bus.reg[0x3A]=0;d.bus.q=[0]*4
        with self.assertRaises(ValueError):d.read()
    def test_staleness_and_error_do_not_fault_motors(self):
        r=Runtime(load_config(ROOT/'config/robot.example.json'),settings={'imu':self.profile})
        now=time.monotonic();r.consume(dict(kind='imu',monotonic=now,roll_deg=10),now)
        self.assertTrue(r.snapshot()['imu_connected'])
        r.imu_time-=1;self.assertFalse(r.snapshot()['imu_connected'])
        r.consume(dict(kind='error',sensor='imu',error='read failed'),now)
        self.assertFalse(r.controller.fault)
    def test_demo_starts_no_sensor_process(self):
        r=Runtime(load_config(ROOT/'config/robot.example.json'))
        with patch('multiprocessing.get_context',side_effect=AssertionError('hardware worker')):r.start_sensors()

if __name__=='__main__':unittest.main()
