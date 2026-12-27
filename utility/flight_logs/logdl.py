"""Download PX4 ulogs over MAVLink LOG_REQUEST_* (radio or USB). Usage: logdl.py PORT BAUD OUTDIR [N_LAST]"""
import sys, time
from pymavlink import mavutil
port, baud, outdir = sys.argv[1], int(sys.argv[2]), sys.argv[3]
nlast = int(sys.argv[4]) if len(sys.argv) > 4 else 2
m = mavutil.mavlink_connection(port, baud=baud, source_system=250, source_component=191)
m.wait_heartbeat(timeout=10)
m.mav.log_request_list_send(m.target_system, m.target_component, 0, 0xffff)
entries = {}; t = time.time()
while time.time() - t < 8:
    e = m.recv_match(type='LOG_ENTRY', blocking=True, timeout=1)
    if e and e.size: entries[e.id] = e
    if e and e.num_logs and len(entries) >= e.num_logs: break
ids = sorted(entries)[-nlast:]
print('logs on vehicle:', len(entries), 'downloading ids', ids, [entries[i].size for i in ids], flush=True)
for lid in reversed(ids):
    size = entries[lid].size; buf = bytearray(size); got = [False] * ((size + 89) // 90)
    fn = f"{outdir}/log_{lid}_{time.strftime('%Y%m%d-%H%M%S', time.gmtime(entries[lid].time_utc))}.ulg"
    t0 = time.time(); last_print = 0
    while not all(got):
        first = got.index(False); end = first
        while end < len(got) and not got[end] and end - first < 512: end += 1
        m.mav.log_request_data_send(m.target_system, m.target_component, lid, first * 90, (end - first) * 90)
        tq = time.time()
        while time.time() - tq < 1.5:
            d = m.recv_match(type='LOG_DATA', blocking=True, timeout=0.5)
            if not d or d.id != lid: continue
            tq = time.time(); i = d.ofs // 90
            if i < len(got) and not got[i]:
                buf[d.ofs:d.ofs + d.count] = bytes(d.data[:d.count]); got[i] = True
            if got[first:end] and all(got[first:end]): break
        done = sum(got) / len(got)
        if time.time() - last_print > 30: print(f'  log {lid}: {done*100:.0f}% ({time.time()-t0:.0f} s)', flush=True); last_print = time.time()
    open(fn, 'wb').write(buf); print('saved', fn, size, f'{time.time()-t0:.0f} s', flush=True)
m.mav.log_request_end_send(m.target_system, m.target_component)
