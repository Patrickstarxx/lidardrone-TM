"""Pinned startup variants for this private SITL only. No in-flight parameter changes."""
from pathlib import Path
from typing import NamedTuple


class HeightProfile(NamedTuple):
    name: str
    reference: int
    ev_ctrl: int
    rc_sha256: str
    delayed: bool = False

    @property
    def baro(self):
        return self.reference == 0

    @property
    def ev_height(self):
        return bool(self.ev_ctrl & 2)

    @property
    def parameters(self):
        return {'EKF2_HGT_REF': self.reference, 'EKF2_GPS_CTRL': 0,
                'EKF2_EV_CTRL': self.ev_ctrl, 'EKF2_BARO_CTRL': 1}

    @property
    def required_height_aids(self):
        return (('estimator_aid_src_baro_hgt',) if self.baro else ()) + (
            ('estimator_aid_src_ev_hgt',) if self.ev_height else ())

    def startup(self):
        # In this PX4 revision baro fusion is already enabled. Preserve all other settings.
        return (f'param set EKF2_HGT_REF {self.reference}\n'
                f'param set EKF2_GPS_CTRL 0\nparam set EKF2_EV_CTRL {self.ev_ctrl}\n')

    def private_rc(self, original):
        params = '\n. px4-rc.params\n'
        start = '\tekf2 start &\n'
        if original.count(params) != 1 or original.count(start) != 1:
            raise ValueError('Unexpected PX4 SITL startup script')
        script = original.replace(params, params + self.startup())
        # Optional fixed wall-time pre-roll during SITL boot. Gazebo and sensors
        # run normally. No position or sensor-dependent wait and no EKF restart.
        if self.delayed:
            script = script.replace(start, '\tsleep 1\n' + start)
        return script

    def matches(self, params, flags):
        return (params['EKF2_HGT_REF'] == self.reference and params['EKF2_EV_CTRL'] == self.ev_ctrl
                and params['EKF2_GPS_CTRL'] == 0
                and not any(flags[k].any() for k in ('cs_gps', 'cs_gps_hgt', 'cs_gps_yaw'))
                and flags['cs_ev_pos'].any() and bool(flags['cs_ev_hgt'].any()) == self.ev_height
                and (not self.baro or (params['EKF2_BARO_CTRL'] == 1 and flags['cs_baro_hgt'].any())))


# PX4 v1.15.2 EKF/common.h. EV bit 0 selects horizontal position, bit 1 selects height.
PROFILES = {
    'ev': HeightProfile('ev', 3, 3, '1cc6f9dd7bb3a66f81c731fa5096e8fd75842807935806032de04face6abc94e'),
    'baro': HeightProfile('baro', 0, 1, '50ac35cd834c4eefff10e34a0fdb6d6329137d139f6c9b87454bf9f3495e35b9'),
    'baro-ref': HeightProfile('baro-ref', 0, 3, '16ccf2daa108cb722aeafd38579669ac542aafc8d7b17b9cc7340fc199d9cd92'),
    'baro-delayed': HeightProfile('baro-delayed', 0, 1, '59baaf6dc414d1002909c432756eb540dc9f87c984dc1369922575ceb72f8452', True),
    'baro-ref-delayed': HeightProfile('baro-ref-delayed', 0, 3, '91a04bce966de98b62e28cd382bf250ccfb2699ef9114ec9852dd0135c7f5e6b', True),
}


def read_profile(run, *, historical=False):
    f = Path(run) / 'height-profile.txt'
    if historical and not f.exists():
        return PROFILES['ev']
    name = f.read_text().strip()
    if name not in PROFILES or (name != 'ev' and (Path(run)/'route-count.txt').read_text().strip() != '7'):
        raise ValueError('Unexpected SITL height profile or route')
    return PROFILES[name]
