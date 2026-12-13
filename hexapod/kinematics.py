import json
import math
import numpy as np


def load_config(path):
    with open(path) as f:
        c = json.load(f)
    def require(condition, message):
        if not condition:
            raise ValueError(message)
    require(len(c['legs']) == 6 and len(c['servos']) == 18, 'Need six legs and 18 servos')
    require([x['name'] for x in c['legs']] == ['LF', 'LM', 'LR', 'RF', 'RM', 'RR'], 'Invalid leg order')
    channels = [(s['board'], s['channel']) for s in c['servos']]
    require(len(set(channels)) == 18, 'Duplicate servo channel')
    for s in c['servos']:
        require(s['board'] in (0, 1) and isinstance(s['channel'],int) and 0 <= s['channel'] < 16, 'Invalid channel')
        require(500 <= s['min_us'] < s['max_us'] <= 2500, 'Invalid pulse limits')
        require(s['direction'] in (-1, 1) and s['us_per_rad'] > 0, 'Invalid servo scale')
        require(s['min_rad'] < s['max_rad'], 'Invalid joint limits')
        require(all(math.isfinite(s[k]) for k in ('zero_us','us_per_rad','min_rad','max_rad')), 'Nonfinite calibration')
        if 'angle_pulse_curve' in s:
            curve = s['angle_pulse_curve']
            points = np.asarray(curve['points_deg_us'], dtype=float)
            require(points.ndim == 2 and points.shape[1] == 2 and len(points) >= 2,
                    'Need at least two angle/pulse curve points for '+s['name'])
            require(np.isfinite(points).all(), 'Nonfinite servo curve')
            require(np.all(np.diff(points[:, 0]) > 0), 'Curve angles must increase')
            delta = np.diff(points[:, 1])
            require(np.all(delta > 0) or np.all(delta < 0), 'Curve pulses must be strictly monotonic')
            require(curve['sign'] in (-1, 1), 'Invalid curve sign')
            require(all(math.isfinite(curve[k]) for k in
                        ('min_deg','max_deg','neutral_sheet_deg','neutral_ik_deg')),
                    'Nonfinite curve reference')
            require(points[0, 0] <= curve['min_deg'] < curve['max_deg'] <= points[-1, 0],
                    'Curve angle limits outside measured points')
            require(curve['min_deg'] <= curve['neutral_sheet_deg'] <= curve['max_deg'],
                    'Curve neutral outside angle limits')
    require(len(c['links_m']) == 3 and all(math.isfinite(v) and v > 0 for v in c['links_m']), 'Invalid link lengths')
    require(type(c['calibrated']) is bool, 'calibrated must be boolean')
    require(set(c['validated_terrains']) <= {'flat','rough'}, 'Invalid terrain allowlist')
    for leg in c['legs']:
        require(len(leg['origin_m']) == 3 and all(math.isfinite(v) for v in leg['origin_m']) and math.isfinite(leg['yaw_rad']), 'Invalid leg mount')
    for key, count in [('neutral_leg_m',3),('com_xy_m',2)]:
        require(len(c[key]) == count and all(math.isfinite(v) for v in c[key]), 'Invalid '+key)
    require(0 < c['support_margin_m'] < 0.1, 'Invalid margins')
    require(len(c['pca_oscillator_hz']) == 2 and all(20000000 < h < 30000000 for h in c['pca_oscillator_hz']), 'Invalid oscillator calibration')
    from .gripper import validate
    validate(c)
    return c


def ik(point, links):
    """Leg frame: x outwards, y tangential, z up. Positive knee bends down."""
    x, y, z = map(float, point)
    a, b, c = links
    if not all(math.isfinite(v) for v in point):
        raise ValueError('Nonfinite foot target')
    r = math.hypot(x, y) - a
    d = math.hypot(r, z)
    if r <= 0 or d >= b+c-1e-6 or d <= abs(b-c)+1e-6:
        raise ValueError('Foot target outside nonsingular workspace')
    knee = math.acos((r*r+z*z-b*b-c*c)/(2*b*c))
    hip = math.atan2(z, r) + math.atan2(c*math.sin(knee), b+c*math.cos(knee))
    return np.array([math.atan2(y, x), hip, knee])


def fk(q, links):
    yaw, hip, knee = q
    a, b, c = links
    r = a + b*math.cos(hip) + c*math.cos(hip-knee)
    return np.array([r*math.cos(yaw), r*math.sin(yaw),
                     b*math.sin(hip)+c*math.sin(hip-knee)])


def rotation(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def neutral_feet(config):
    return np.array([np.array(l['origin_m']) + rotation(l['yaw_rad']) @
                     np.array(config['neutral_leg_m']) for l in config['legs']])


def solve_body(feet, config):
    return np.concatenate([ik(rotation(l['yaw_rad']).T @
        (p-np.array(l['origin_m'])), config['links_m'])
        for p, l in zip(feet, config['legs'])])


def pulses(q, config):
    if len(q) != 18:
        raise ValueError('Expected 18 joints')
    result = []
    for angle, s in zip(q, config['servos']):
        if not math.isfinite(angle) or not s['min_rad'] <= angle <= s['max_rad']:
            raise ValueError(f"Joint limit exceeded for {s['name']}: {math.degrees(angle):.2f} degrees")
        if 'angle_pulse_curve' in s:
            curve = s['angle_pulse_curve']
            # Sheet angles and IK angles have different zero references.
            # Preserve the supplied standing pulse and apply only the IK delta.
            sheet_deg = curve['neutral_sheet_deg'] + curve['sign'] * (
                math.degrees(angle) - curve['neutral_ik_deg'])
            points = np.asarray(curve['points_deg_us'], dtype=float)
            low = max(curve['min_deg'], points[0, 0])
            high = min(curve['max_deg'], points[-1, 0])
            if not low <= sheet_deg <= high:
                raise ValueError('Servo curve angle exceeded for '+s['name'])
            value = round(float(np.interp(sheet_deg, points[:, 0], points[:, 1])))
        else:
            value = round(s['zero_us'] + s['direction']*angle*s['us_per_rad'])
        if not s['min_us'] <= value <= s['max_us']:
            raise ValueError(f"Pulse limit exceeded for {s['name']}: {value} us; target rejected, not clipped")
        result.append(value)
    return result
