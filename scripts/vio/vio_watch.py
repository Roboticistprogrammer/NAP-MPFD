"""Event-only watch: OpenVINS odometry start/stop + PX4 EKF2 vision-fusion flags + local position validity."""
import time, math, rclpy
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from px4_msgs.msg import EstimatorStatusFlags, VehicleLocalPosition, VehicleStatus
rclpy.init(); n = rclpy.create_node('vio_watch')
st = {'odom_t': 0, 'odom_n': 0, 'flags': None, 'lp': None, 'arm': None, 'last_pos': None}
out = lambda s: print(time.strftime('%H:%M:%S'), s, flush=True)
def odom(m):
    if st['odom_n'] == 0: out('✅ OpenVINS initialised: /ov_msckf/odomimu is publishing')
    st['odom_n'] += 1; st['odom_t'] = time.time(); p = m.pose.pose.position; st['last_pos'] = (p.x, p.y, p.z)
def flags(m):
    f = tuple((k, getattr(m, k)) for k in ('cs_yaw_align', 'cs_ev_pos', 'cs_ev_hgt', 'cs_ev_vel', 'cs_ev_yaw', 'cs_ev_yaw_fault'))
    if f != st['flags']:
        out('EKF2: ' + ', '.join(f"{k.replace('cs_','')}={'Y' if v else 'n'}" for k, v in f)); st['flags'] = f
def lp(m):
    s = (m.xy_valid, m.z_valid, m.v_xy_valid, m.heading_good_for_control)
    if s != st['lp']:
        out(f'local position: xy_valid={s[0]} z_valid={s[1]} v_xy_valid={s[2]} heading_good={s[3]} (x={m.x:.2f} y={m.y:.2f} z={m.z:.2f})'); st['lp'] = s
def vs(m):
    if m.arming_state != st['arm']:
        if st['arm'] is not None: out('🚨 ARMED' if m.arming_state == 2 else 'disarmed')
        st['arm'] = m.arming_state
n.create_subscription(Odometry, '/ov_msckf/odomimu', odom, 10)
n.create_subscription(EstimatorStatusFlags, '/fmu/out/estimator_status_flags', flags, qos_profile_sensor_data)
n.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position', lp, qos_profile_sensor_data)
n.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v1', vs, qos_profile_sensor_data)
def tick():
    if st['odom_n'] and time.time() - st['odom_t'] > 2:
        out('⚠️ OpenVINS odometry stopped (>2 s without /ov_msckf/odomimu)'); st['odom_n'] = 0
n.create_timer(1.0, tick)
out('watch started')
rclpy.spin(n)
