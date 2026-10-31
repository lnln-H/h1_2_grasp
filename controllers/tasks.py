"""Small, inspectable manipulation state machines."""
import numpy as np
from controllers.constants import GRASP_ROTATION, WALL_ROTATION


class GraspTask:
    def __init__(self, bench):
        self.w = bench
        self.stage = 'OBSERVE'
        self.start = bench.data.time
        self.position = None
        self.finished = False
        self.success = False
        self.reason = ''
        self.hold_time = 0.
        self.events = []
        bench.set_grasp_hand(0)
        bench.move(np.array(bench.config['grasp_observe']))

    def transition(self, stage):
        self.stage, self.start = stage, self.w.data.time
        self.events.append({'time': round(self.start, 3), 'stage': stage})
        print(f'[{self.start:5.2f}s] grasp: {stage}', flush=True)

    def fail(self, reason):
        self.finished = True
        self.success = False
        self.reason = reason
        self.transition('FAILED')

    def tick(self):
        w = self.w
        elapsed = w.data.time - self.start
        try:
            if self.stage == 'OBSERVE':
                if elapsed > 3.:
                    w.render_camera()
                    if w.observation:
                        self.position = w.observation['position'].copy()
                        w.move(self.position + [0, 0, .13])
                        self.transition('PREGRASP')
                    elif elapsed > 7:
                        self.fail('Wrist camera cannot detect the red block')
            elif self.stage == 'PREGRASP' and elapsed > 3:
                w.render_camera(True)
                if w.observation:
                    self.position = w.observation['position'].copy()
                w.move(self.position + [0, 0, .008])
                self.transition('APPROACH')
            elif self.stage == 'APPROACH' and elapsed > 4:
                w.set_grasp_hand(1)
                self.transition('CLOSE')
            elif self.stage == 'CLOSE' and elapsed > 3.5:
                if not w.opposing_contacts():
                    self.fail('No opposing thumb/finger contacts after closing')
                else:
                    w.move(self.position + [0, 0, .035])
                    self.transition('TEST_LIFT')
            elif self.stage == 'TEST_LIFT' and elapsed > 2.5:
                # Ground truth is evaluator-only, never fed into grasp planning.
                if w.data.xpos[w.object_body, 2] < w.config['table_height'] + .03:
                    self.fail('Object did not follow during test lift')
                else:
                    w.move(self.position + [0, 0, .14])
                    self.transition('LIFT')
            elif self.stage == 'LIFT' and elapsed > 1:
                self.transition('HOLD')
            elif self.stage == 'HOLD':
                if w.data.xpos[w.object_body, 2] > w.config['table_height'] + .10 and w.opposing_contacts():
                    self.hold_time += w.model.opt.timestep
                else:
                    self.hold_time = 0
                if self.hold_time >= 3:
                    self.success = True
                    w.move(self.position + [0, 0, .015])
                    self.transition('LOWER')
                elif elapsed > 6:
                    self.fail('Could not hold block 8 cm above table for 3 seconds')
            elif self.stage == 'LOWER' and elapsed > 4:
                w.set_grasp_hand(0)
                self.transition('RELEASE')
            elif self.stage == 'RELEASE' and elapsed > 3:
                w.move(self.position + [0, 0, .15])
                self.transition('DONE')
                self.finished = True
        except RuntimeError as e:
            self.fail(str(e))


class SwitchTask:
    """Observe -> RGB-D frame pose -> align -> press -> retract -> visual verify.

    Targets are derived exclusively from image observations. Simulator hinge
    position supplies contact-stage feedback only; it is not a localization input.
    """
    def __init__(self, bench, on=True):
        self.w = bench
        self.on = on
        self.stage = 'OBSERVE_SWITCH'
        self.start = bench.data.time
        self.finished = self.success = False
        self.reason = ''
        self.events = []
        self.had_contact = False
        self.index_contact = False
        self.last_waypoint = -1.
        self.last_offset = .10
        self.retract_from = -.025
        self.position = self.normal = self.rotation = None
        self.detected_center = None
        self.visual_verified = False
        self.last_observation_attempt = -1.
        bench.set_hand(.85, pointing=True)
        # This is a generic viewing posture, not the fixture's position.
        bench.move(np.array(bench.config['wall_observe_tip']),
                   site_name='index_tip', rotation=WALL_ROTATION)

    def transition(self, stage):
        self.stage, self.start = stage, self.w.data.time
        self.events.append({'time': round(self.start, 3), 'stage': stage})
        print(f'[{self.start:5.2f}s] wall switch: {stage}', flush=True)

    def fail(self, reason):
        self.finished = True
        self.success = False
        self.reason = reason
        self.transition('FAILED')

    def localize(self):
        self.w.render_camera(True)
        obs = self.w.switch_observation
        if obs is None:
            return False
        center, n, up = obs['center'], obs['normal'], obs['up']
        self.detected_center = center.copy()
        # Geometry prior: upper/lower press areas and face thickness of this
        # standard switch type; no world fixture coordinates enter this path.
        self.position = center + up*(.023 if self.on else -.023) + n*.016
        self.normal = n.copy()
        self.rotation = np.column_stack([up, n, np.cross(up, n)])
        return True

    def move_offset(self, offset):
        self.w.move(self.position + self.normal*offset,
                    site_name='index_tip', rotation=self.rotation)

    def tick(self):
        elapsed = self.w.data.time - self.start
        rocker = self.w.model.geom('switch_rocker').id
        for i in range(self.w.data.ncon):
            c = self.w.data.contact[i]
            if rocker in (c.geom1, c.geom2):
                other = c.geom2 if c.geom1 == rocker else c.geom1
                name = self.w.model.body(self.w.model.geom_bodyid[other]).name
                if name.startswith('R_'):
                    self.had_contact = True
                    if 'index' in name:
                        self.index_contact = True
        try:
            if self.stage == 'OBSERVE_SWITCH' and elapsed > 3.:
                if self.w.data.time-self.last_observation_attempt < .15:
                    return
                self.last_observation_attempt = self.w.data.time
                if self.localize():
                    self.move_offset(.10)
                    self.transition('ALIGN_SWITCH')
                elif elapsed > 7.:
                    self.fail('Wrist RGB-D cannot identify a complete blue switch frame')
            elif self.stage == 'ALIGN_SWITCH' and elapsed > 4.:
                # Re-estimate at close range before committing to contact.
                if not self.localize():
                    self.fail('Switch lost from wrist view before pressing')
                else:
                    self.move_offset(.10)
                    self.transition('APPROACH_SWITCH')
            elif self.stage == 'APPROACH_SWITCH' and elapsed > 2.:
                self.transition('PRESS')
                self.last_waypoint = -1.
            elif self.stage == 'PRESS' and self.index_contact and self.w.switch_state == self.on:
                self.retract_from = self.last_offset
                self.transition('RETRACT')
                self.last_waypoint = -1.
            elif self.stage == 'PRESS' and elapsed <= 5:
                if elapsed-self.last_waypoint > .10:
                    self.last_waypoint = elapsed
                    self.last_offset = .10 - .135*min(elapsed/3.5, 1.)
                    self.move_offset(self.last_offset)
            elif self.stage == 'PRESS' and elapsed > 5:
                self.retract_from = self.last_offset
                self.transition('RETRACT')
                self.last_waypoint = -1.
            elif self.stage == 'RETRACT' and elapsed <= 4:
                if elapsed-self.last_waypoint > .10:
                    self.last_waypoint = elapsed
                    distance = self.retract_from+(.14-self.retract_from)*min(elapsed/2.5, 1.)
                    self.move_offset(distance)
            elif self.stage == 'RETRACT' and elapsed > 4:
                self.transition('VERIFY_SWITCH')
            elif self.stage == 'VERIFY_SWITCH' and elapsed > .3:
                if self.w.data.time-self.last_observation_attempt < .15:
                    return
                self.last_observation_attempt = self.w.data.time
                self.w.render_camera(True)
                obs = self.w.switch_observation
                self.visual_verified = obs is not None and obs['state'] == self.on
                if self.visual_verified and self.index_contact:
                    self.finished = self.success = True
                    self.transition('DONE')
                elif elapsed > 2.:
                    self.fail('Requested rocker state not confirmed by wrist depth after retraction')
        except RuntimeError as e:
            self.fail(str(e))
