"""Report switch tracking and camera visibility; never feed fixture truth to policy."""
import json
import cv2
import hydra
import numpy as np
from scipy.spatial.transform import Rotation
from h1_2_wbc.configuration import CONFIG_DIR
from h1_2_wbc.envs.interaction import WorkbenchState
from h1_2_wbc.runtime.workbench import WorkbenchSimulation
from experiments.newton_switch import SwitchTask


@hydra.main(version_base='1.3', config_path=str(CONFIG_DIR), config_name='switch')
def main(config):
    config.run.headless = True
    rows=[]
    with WorkbenchSimulation(config, SwitchTask) as sim:
        sim.make_task()
        task,env=sim.task,sim.env
        state=sim.state
        next_sample=0.
        while state.time < config.run.seconds and not task.finished:
            detect,force=task.camera_request(state)
            if detect:state=env.observe(detect=detect,force_camera=force)
            action=task.act(state)
            _,_,_,_,info=env.step(action)
            state=WorkbenchState(**info['state'])
            if state.time+1e-8>=next_sample:
                task.motion.update(state)
                m=task.motion;goal=m.arm_goal
                row=dict(time=state.time,stage=task.stage,tip=m.data.site('index_tip').xpos.tolist(),switch_on=state.switch_on)
                if goal:
                    position,rotation,_,_=goal
                    row['position_error_m']=float(np.linalg.norm(m.data.site('index_tip').xpos-position))
                    current=m.data.xmat[m.model.body('right_base_link').id].reshape(3,3)
                    row['rotation_error_deg']=float(np.rad2deg(Rotation.from_matrix(rotation@current.T).magnitude()))
                env.render_camera(True,detect='switch')
                hsv=cv2.cvtColor(env.last_rgb,cv2.COLOR_RGB2HSV)
                mask=(hsv[:,:,0]>98)&(hsv[:,:,0]<125)&(hsv[:,:,1]>110)&(hsv[:,:,2]>45)
                row['blue_pixels']=int(mask.sum());row['detected']=env.switch_observation is not None
                rows.append(row);print(json.dumps(row),flush=True)
                cv2.imwrite(str(sim.output/f'diagnostic_{int(next_sample):02}.png'),cv2.cvtColor(env.last_rgb,cv2.COLOR_RGB2BGR))
                next_sample+=1.
        (sim.output/'diagnostics.json').write_text(json.dumps(rows,indent=2))


if __name__=='__main__':main()
