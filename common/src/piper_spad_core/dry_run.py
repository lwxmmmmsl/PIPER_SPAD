"""Transport-free port exercising the production measurement sequence."""
import time
import numpy as np

class DryRunPort:
    def __init__(self,path,backend='mock'):
        self.path=path;path.mkdir(parents=True,exist_ok=False)
        self.backend=backend;self.cfg={'retreat_distance_m':.03,'tool_orientation':'leaf_normal_radial_orthogonal','hold_s':3.}
        self.rows=[];self.events=[];self.virtual_time=0.
    def event(self,stage,**detail):self.events.append(dict(stage=stage,time_s=self.virtual_time,**detail))
    def gripper(self,closed):self.event('CLOSE_HEAD' if closed else 'OPEN_HEAD')
    def environment(self,target=None):pass
    def observe(self,index):
        self.event('OBSERVE')
        return {'candidates':[
            {'position_base_m':[.2,.1,.3],'normal_base':[0,0,1]},
            {'position_base_m':[.2,.2,.3],'normal_base':[0,0,1]},
        ]}
    def select_orientation(self,*args):return np.eye(3)
    def move_tip(self,position,rotation,stage):self.event(stage);self.event(stage+'_REACHED')
    def timed_gripper_press(self):
        self.gripper(True);self.virtual_time+=self.cfg['hold_s'];self.gripper(False)
    def read_result(self):return dict(value=42.3,unit='SPAD_debug',source='fixed_debug_value',valid_measurement=False)
