import sys,tempfile,unittest,csv
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'common/src'))
from piper_spad_core.measurement import run_measurements
from piper_spad_core.dry_run import DryRunPort
class Tests(unittest.TestCase):
 def test_backends_share_sequence_and_timed_release(self):
  traces=[]
  with tempfile.TemporaryDirectory() as folder:
   for backend in ['mujoco','real']:
    p=DryRunPort(Path(folder)/backend,backend)
    run_measurements(p,2,np.eye(4),np.eye(4))
    stages=[e['stage'] for e in p.events];traces.append(stages)
    self.assertEqual(stages.count('OBSERVE'),1)
    # 额外的一次启动夹爪闭合发生在第一次观测前。
    self.assertEqual(stages.count('INSERT'),2);self.assertEqual(stages.count('CLOSE_HEAD'),3)
    self.assertEqual(stages[-1],'SLEEP_REACHED')
    for i,event in enumerate(p.events):
     if event['stage']=='CLOSE_HEAD':self.assertEqual(p.events[i+1]['time_s']-event['time_s'],3.)
    with (p.path/'measurements.csv').open() as stream:self.assertEqual(len(list(csv.DictReader(stream))),2)
   self.assertEqual(traces[0],traces[1])
 def test_failed_insertion_never_closes_or_blindly_returns(self):
  with tempfile.TemporaryDirectory() as folder:
   p=DryRunPort(Path(folder)/'failed');original=p.move_tip
   def move(pos,rot,stage):
    if stage=='INSERT':raise RuntimeError('arrival failed')
    original(pos,rot,stage)
   p.move_tip=move
   with self.assertRaisesRegex(RuntimeError,'arrival failed'):run_measurements(p,1,np.eye(4),np.eye(4))
   # 启动夹爪测试允许发生；失败插入后不能保存或回 sleep。
   self.assertFalse(any(e['stage'] in ('SLEEP','SAVE') for e in p.events))
if __name__=='__main__':unittest.main()
