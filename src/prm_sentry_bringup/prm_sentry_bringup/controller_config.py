"""Keep default DWB intact; expose a matched-envelope DWB/MPPI experiment."""
import math


def configure_controller(parameters, profile, choice, mppi=None):
    if choice not in ('dwb', 'dwb_matched', 'mppi'):
        raise ValueError('controller must be dwb, dwb_matched or mppi')
    v, w = min(.3, profile['max_linear_speed']), min(.8, profile['max_angular_speed'])
    component_limit = v if choice == 'dwb' else v/math.sqrt(2)
    server = parameters['controller_server']['ros__parameters']
    if choice == 'mppi':
        if mppi is None or mppi.get('motion_model') != 'Omni':
            raise ValueError('MPPI configuration must explicitly support Omni')
        server['FollowPath'] = dict(mppi)
        server['FollowPath'].update(vx_max=component_limit, vx_min=-component_limit,
                                    vy_max=component_limit, wz_max=w)
    else:
        controller = server['FollowPath']
        for axis in ('x', 'y'):
            controller['max_vel_'+axis] = component_limit
            controller['min_vel_'+axis] = -component_limit
            controller['acc_lim_'+axis] = min(.8, profile['max_acceleration']/math.sqrt(2))
            controller['decel_lim_'+axis] = -controller['acc_lim_'+axis]
        controller['max_speed_xy'] = v; controller['max_vel_theta'] = w
    return parameters
