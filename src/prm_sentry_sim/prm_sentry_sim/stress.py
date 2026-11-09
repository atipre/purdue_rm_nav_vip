"""Synthetic, deliberately uncalibrated robustness experiments; never hardware profiles."""
import xml.etree.ElementTree as ET


def stress_configuration(sdf, mode, seed):
    if mode not in ('nominal', 'scan_noise', 'scan_dropout', 'odom_bias'):
        raise ValueError('Unknown stress profile')
    if isinstance(seed,bool): raise ValueError('stress_seed cannot be boolean')
    try: seed = int(seed)
    except (TypeError, ValueError) as error: raise ValueError('stress_seed must be an integer') from error
    if not 0 <= seed < 2**31: raise ValueError('stress_seed must be in [0, 2^31)')
    if mode == 'odom_bias':
        root = ET.fromstring(sdf)
        drive = root.find("model/plugin[@name='prm_sentry_sim::GuardedOmniDrive']")
        if drive is None: raise ValueError('Odometry bias experiment requires the omni proxy')
        for field, value in [('odom_linear_scale', 1.1), ('odom_yaw_scale', .9)]:
            ET.SubElement(drive, field).text = str(value)
        sdf = ET.tostring(root, encoding='unicode')
    scan = mode in ('scan_noise', 'scan_dropout')
    return sdf, ({'use_sim_time': True, 'seed': seed,
                  'range_stddev': .03 if mode == 'scan_noise' else 0.,
                  'scan_drop_probability': .15 if mode == 'scan_dropout' else 0.} if scan else None)
