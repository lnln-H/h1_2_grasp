"""Verify real ON/OFF contact and visual confirmation in the shared framework."""
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import hydra
from omegaconf import OmegaConf
from experiments.newton_switch import run
from h1_2_wbc.configuration import CONFIG_DIR, asset_path
from h1_2_wbc.paths import PROJECT_DIR


def fixture_scene(config, path, *, shift=None, visible=True):
    """Create an evaluator fixture; task receives no fixture coordinates."""
    source=asset_path(config.scene.xml)
    tree=ET.parse(source)
    for include in tree.getroot().findall('include'):
        include.set('file',str(source.parent/include.get('file')))
    panel=tree.find("worldbody/body[@name='switch_panel']")
    if shift:
        panel.set('pos',' '.join(str(float(a)+b) for a,b in zip(panel.get('pos').split(),shift)))
    if not visible:panel.find("geom[@name='switch_base']").set('rgba','.3 .3 .3 1')
    tree.write(path,encoding='utf-8',xml_declaration=True)
    return str(path)


@hydra.main(version_base='1.3',config_path=str(CONFIG_DIR),config_name='switch')
def main(config):
    output=PROJECT_DIR/'outputs/switch_acceptance'
    output.mkdir(parents=True,exist_ok=True)
    results=[]
    for name,on,shift,visible in [('on',True,None,True),('off',False,None,True),
                                  ('shifted_on',True,[0.,.03,.02],True),('no_visual_target',True,None,False)]:
        cfg=OmegaConf.create(OmegaConf.to_container(config,resolve=False))
        cfg.task.position_source="vision"
        cfg.task.desired_on=on
        cfg.task.randomize_position=False
        cfg.run.headless=True
        cfg.run.render_sensors=True
        cfg.run.realtime=False
        cfg.run.snapshot=True
        cfg.run.require_success=False
        cfg.run.episodes=1
        cfg.run.output_dir=str(output/name)
        cfg.scene.xml=fixture_scene(cfg,output/f'{name}.xml',shift=shift,visible=visible)
        result=run(cfg)
        if visible:
            assert result['success'] and result['index_contact'] and result['visual_verified'],(name,result['reason'])
            assert result['switch_on']==on
        else:
            assert not result['success'] and not result['index_contact']
            assert all(e['stage']!='PRESS' for e in result['events'])
        results.append(dict(case=name,expected_on=on,expected_visible=visible,result=result))
        (output/'verification.json').write_text(json.dumps(results,indent=2))
    print('PASS: shared Newton/MuJoCo switch ON/OFF, shifted panel, missing-target guard')


if __name__=='__main__':main()
