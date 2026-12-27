"""Report gaps in /fmu/out/sensor_combined (PX4 -> Pi over DDS) and a summary every 30 s."""
import time, rclpy
from rclpy.qos import qos_profile_sensor_data
from px4_msgs.msg import SensorCombined
rclpy.init(); n = rclpy.create_node('dds_gapwatch')
st = {'last': None, 'n': 0, 'maxgap': 0.0, 't0': time.time(), 'dead': False}
out = lambda s: print(time.strftime('%H:%M:%S'), s, flush=True)
def cb(m):
    now = time.time()
    if st['last'] is not None:
        g = now - st['last']
        st['maxgap'] = max(st['maxgap'], g)
        if g > 0.15: out(f'⚠️ gap {g*1000:.0f} ms in PX4 data')
    if st['dead']: out('✅ PX4 data flowing again'); st['dead'] = False
    st['last'] = now; st['n'] += 1
def tick():
    now = time.time()
    if st['last'] and now - st['last'] > 2 and not st['dead']:
        out('🚨 PX4 data STOPPED (>2 s) — link down'); st['dead'] = True
    if now - st['t0'] >= 300:
        out(f"summary: {st['n']/(now-st['t0']):.0f} Hz, max gap {st['maxgap']*1000:.0f} ms"); st.update(n=0, maxgap=0.0, t0=now)
n.create_subscription(SensorCombined, '/fmu/out/sensor_combined', cb, qos_profile_sensor_data)
n.create_timer(0.5, tick); out('gap watch started')
rclpy.spin(n)
