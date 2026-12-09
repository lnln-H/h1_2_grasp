"""Generate simulated Q12 views; never claim real-world visibility or path safety."""
import argparse,json,re,tempfile
from pathlib import Path
import numpy as np, cv2, mujoco, yaml
from scipy.spatial.transform import Rotation
from h1_2_wbc.configuration import load_config
from h1_2_wbc.model_builders.scene import build_scene
from h1_2_wbc.joints import JOINT_NAMES
from h1_2_wbc.perception.hand_eye import Checkerboard, observe_board, board_image

def main():
    ROOT=Path(__file__).resolve().parents[2]
    parser=argparse.ArgumentParser(description='Generate simulated Q12 viewpoints; not validated for physical execution')
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    cfg=load_config(config_name='standing_grasp');cfg.simulation.robot.self_collision=True
    scene,_=build_scene(cfg,Path(tempfile.mkdtemp(prefix='q12_board_generation_')));m=mujoco.MjModel.from_xml_path(str(scene));d=mujoco.MjData(m)
    deploy=yaml.safe_load((ROOT/'realworld/grasp/config.yaml').read_text())
    profile=yaml.safe_load((ROOT/deploy['policy_config']).read_text())['profile']['control']['default_joint_pos']
    def nominal(name):
     hits=[v for k,v in profile.items() if re.fullmatch(k,name)];assert len(hits)==1,(name,hits);return hits[0]
    for name in JOINT_NAMES:d.qpos[m.jnt_qposadr[m.joint(name).id]]=nominal(name)
    mujoco.mj_forward(m,d); floor=m.geom('floor').id
    foot=[]
    for side in ('left','right'):
     i=m.geom(side+'_ankle_roll_link_collision_0').id;foot.append(mujoco.mj_geomDistance(m,d,floor,i,2,None))
    free=m.joint('floating_base_joint').id; d.qpos[m.jnt_qposadr[free]+2]-=min(foot);mujoco.mj_forward(m,d)
    pel=m.body('pelvis').id; h=float(d.xpos[pel,2]);print('pelvis height',h,'feet',foot,flush=True)
    cam=m.camera('wrist_camera').id; cam_body=m.cam_bodyid[cam]; addrs=np.array([m.jnt_qposadr[m.joint(n).id] for n in JOINT_NAMES[20:27]]);Rconv=np.diag([1.,-1.,-1.]);K=np.array([[606.8712158203125,0,322.1031494140625],[0,606.8580322265625,252.84719848632812],[0,0,1.]])
    # Inner-corner frame-independent sample grid spans the full 180 x 135 mm outer pattern.
    xy=np.array([[x,y,0] for x in np.linspace(-.09,.09,5) for y in np.linspace(-.0675,.0675,5)])
    baseR=d.xmat[pel].reshape(3,3).copy();basepos=d.xpos[pel].copy();center=basepos+baseR@np.array([.5,.25,0]);center[2]=.75;world=xy+center
    names=[]
    for i in range(m.nbody):names.append(m.body(i).name or '')
    arm=lambda n: n.startswith(('right_shoulder','right_elbow','right_wrist','right_base','right_thumb','right_index','right_middle','right_ring','right_little'))
    others=lambda n: n in ('pelvis','torso_link') or n.startswith(('left_shoulder','left_elbow','left_wrist','left_base','left_thumb','left_index','left_middle','left_ring','left_little'))
    def collision():
     for c in d.contact:
      a,b=names[m.geom_bodyid[c.geom1]],names[m.geom_bodyid[c.geom2]]
      if c.dist < -0.001 and ((arm(a) and others(b)) or (arm(b) and others(a))):return True
     return False
    mask=np.array([0,1,0,0,0,0],np.uint8)
    texture, source = board_image(Checkerboard())
    def assess(q, rays=True):
     d.qpos[addrs]=q;mujoco.mj_forward(m,d)
     if collision():return None
     P=d.cam_xpos[cam].copy(); R=d.cam_xmat[cam].reshape(3,3)@Rconv
     vec=(world-P)@R;z=vec[:,2]
     if z.min()<.22 or z.max()>1.3 or float(R[2,2])>-.30:return None
     uv=vec[:,:2]/z[:,None]*[K[0,0],K[1,1]]+[K[0,2],K[1,2]]
     if uv[:,0].min()<25 or uv[:,0].max()>615 or uv[:,1].min()<25 or uv[:,1].max()>455:return None
     if rays:
      for target in world:
       v=target-P;dist=np.linalg.norm(v);v/=dist;idx=np.array([-1],np.int32);ray=mujoco.mj_ray(m,d,P,v,mask,0,cam_body,idx)
       if ray>=0 and ray<dist-.003:return None
     corners=uv[[0,20,24,4]].astype(np.float32)
     image=cv2.warpPerspective(texture,cv2.getPerspectiveTransform(source,corners),(640,480),borderValue=190)
     observation=observe_board(image,Checkerboard(),K,np.zeros(5))
     if observation is None or observation[1]>1.5:return None
     return {'pixel_bounds':[float(uv[:,0].min()),float(uv[:,1].min()),float(uv[:,0].max()),float(uv[:,1].max())], 'depth_range_m':[float(z.min()),float(z.max())], 'camera_forward_world_z':float(R[2,2])}
    seed=np.array([-.49240276,-.58543735,1.52098554,.38441891,-.34889286,-.16954611,-.41899776])
    rng=np.random.default_rng(20261119); half=np.array([.20,.20,.28,.25,.30,.22,.30]);lo=np.maximum(seed-half,m.jnt_range[[m.joint(n).id for n in JOINT_NAMES[20:27]],0]+.03);hi=np.minimum(seed+half,m.jnt_range[[m.joint(n).id for n in JOINT_NAMES[20:27]],1]-.03)
    print('seed',assess(seed),'lo',lo,'hi',hi,flush=True)
    candidates=[]
    for i in range(50000):
     q=rng.uniform(lo,hi);a=assess(q)
     if a is not None:candidates.append((q,a))
     if len(candidates)>=200:break
    print('samples',i+1,'viable',len(candidates),flush=True)
    if len(candidates)<30:raise RuntimeError('Not enough candidates; leave live file unchanged')
    # Order nearby configurations to reduce, but not certify, transitions.
    remaining=candidates.copy(); chosen=[];current=np.array([nominal(n) for n in JOINT_NAMES[20:27]])
    while remaining and len(chosen)<30:
     k=int(np.argmin([np.linalg.norm(q-current) for q,_ in remaining]));q,a=remaining.pop(k);chosen.append((q,a));current=q
    hands=[]
    for q,a in chosen:
     d.qpos[addrs]=q;mujoco.mj_forward(m,d);hand=m.body('right_base_link').id;hands.append(d.xmat[hand].reshape(3,3).copy())
    angles=np.array([Rotation.from_matrix(hands[i].T@hands[j]).as_rotvec() for i in range(30) for j in range(i)])
    print('excitation',np.linalg.svd(angles,compute_uv=False)/np.sqrt(len(angles)),flush=True)
    result={'status':'SIMULATION_CANDIDATES_ONLY','warning':'Nominal wrist camera only, not real calibrated extrinsics; torso/other-arm static checks only. No collision-free path, table, cable or balance verification; do not execute directly.', 'unit':'radian','joint_names':list(JOINT_NAMES[20:27]),'generation':{'seed':20261119,'board_center_pelvis_xy_m':[.5,.25],'board_center_ground_z_m':.75,'board_orientation':'horizontal_face_up','board_pattern_size_m':[.18,.135],'default_pelvis_height_m':h,'pelvis_height_method':'current deployment policy default joint positions, upright pelvis, both feet collision geometry touching horizontal floor','candidate_count':len(candidates),'tested_count':i+1,'sampling_min_rad':lo.tolist(),'sampling_max_rad':hi.tolist(),'intrinsics_source':'real right camera_info previously read at 640x480','fx_fy_cx_cy':[float(K[0,0]),float(K[1,1]),float(K[0,2]),float(K[1,2])],'wrist_camera':'MuJoCo nominal wrist_camera, uncalibrated','pixel_margin':25,'visibility':'25 projected board points, robot visual mesh rays excluding camera parent, synthetic OpenCV checkerboard detection and RMS <= 1.5 px','collision_check':'static arm vs torso/pelvis/other arm: penetration > 1mm rejected; excludes real table','rotation_excitation_singular_values_rad':(np.linalg.svd(angles,compute_uv=False)/np.sqrt(len(angles))).tolist()},'waypoints':[{'id':f'P{i+1:02}', 'right_arm_q_rad':np.round(q,6).tolist(),'projection':a} for i,(q,a) in enumerate(chosen)]}
    prior=np.array([nominal(n) for n in JOINT_NAMES[20:27]])
    colliding=[]
    for index,(goal,_) in enumerate(chosen):
     for travel in np.linspace(0,float(np.max(np.abs(goal-prior))),81):
      d.qpos[addrs]=prior+np.clip(goal-prior,-travel,travel); mujoco.mj_forward(m,d)
      if collision():
       colliding.append((index+1,float(travel))); break
     prior=goal
    # Down on the remote executes a different per-joint path; validate reverse segments too.
    for index in range(1,len(chosen)):
     prior=chosen[index][0]; goal=chosen[index-1][0]
     for travel in np.linspace(0,float(np.max(np.abs(goal-prior))),81):
      d.qpos[addrs]=prior+np.clip(goal-prior,-travel,travel); mujoco.mj_forward(m,d)
      if collision():
       colliding.append((f'P{index+1:02}->P{index:02}',float(travel))); break
    print('sampled forward/reverse torso/other arm collision segments',colliding,flush=True)
    if colliding:
     raise RuntimeError(f'Sampled path collision: {colliding}; no waypoint file written')
    result['generation']['sampled_transition_check'] = '81 samples per segment from default pose and in both waypoint directions using the controller per-joint bounded-step path; torso/pelvis/other-arm contacts >1mm rejected; not continuous and no environment/cable/balance validation'
    args.output.parent.mkdir(parents=True,exist_ok=True)
    if args.output.exists():
     raise FileExistsError(f'Refusing to overwrite existing file: {args.output}')
    args.output.write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8')
    print('Wrote', args.output, flush=True)


if __name__ == "__main__":
    main()
