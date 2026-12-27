#!/usr/bin/env python3
"""ROS Noetic: encoder odometry + optional cmd_vel bridge for ROBOT HUMG V5.7 HAMMING.
Keep the existing lidar_udp_v52.py running separately.
Default is odometry-only. Explicit _allow_drive:=true and web enable required.
"""
import math
import secrets
import socket
import struct
import threading
import time
import zlib

ESP = ('192.168.4.1', 11415)
PORT = 11414
SUB_MAGIC = 0x37425553
ODOM_MAGIC = 0x374d444f
CMD_MAGIC = 0x37444d43
ODOM = struct.Struct('<7I8fI')
MAX_V, MAX_W = 0.12, 0.75


def ham_encode(n):
    a,b,c,d = ((n>>i)&1 for i in (3,2,1,0))
    q = ((a^b^d)<<7)|((a^c^d)<<6)|(a<<5)|((b^c^d)<<4)|(b<<3)|(c<<2)|(d<<1)
    return q | (bin(q).count('1') & 1)


def ham_decode(q):
    syn = 0
    for i in range(1,8):
        if q & (1<<(8-i)): syn ^= i
    odd = bin(q).count('1') & 1
    if syn and not odd: raise ValueError('Hamming double-bit error')
    if odd: q ^= 1<<(8-(syn or 8))
    return ((q>>2)&8)|((q>>1)&7), odd


def ham_pack(data):
    return bytes(ham_encode(n) for b in data for n in (b>>4,b&15))


def ham_unpack(data):
    if len(data)%2: raise ValueError('Hamming length')
    out = bytearray(); corrected = 0
    for i in range(0,len(data),2):
        a,x=ham_decode(data[i]); b,y=ham_decode(data[i+1])
        out.append((a<<4)|b); corrected += x+y
    return bytes(out), corrected


def with_crc(body):
    return body + struct.pack('<I', zlib.crc32(body))


def subscription(client, allow):
    return ham_pack(with_crc(struct.pack('<3I', SUB_MAGIC, client, int(allow))))


def command(boot, client, token, seq, stamp_ms, v, w):
    if not (math.isfinite(v) and math.isfinite(w)):
        raise ValueError('nonfinite velocity')
    v = max(-MAX_V, min(MAX_V, v))
    w = max(-MAX_W, min(MAX_W, w))
    return ham_pack(with_crc(struct.pack('<6I2f', CMD_MAGIC, boot, client, token,
                                seq, stamp_ms, v, w)))


def parse_odom(data, client):
    data, corrected = ham_unpack(data)
    if len(data) != ODOM.size or zlib.crc32(data[:-4]) != int.from_bytes(data[-4:], 'little'):
        raise ValueError('size or CRC')
    magic, boot, cid, seq, ms, token, flags, x, y, yaw, v, w, _, rpm_l, rpm_r, _ = ODOM.unpack(data)
    if magic != ODOM_MAGIC or cid != client or flags & ~3:
        raise ValueError('wrong client or header')
    if bool(flags & 1) != bool(token) or (flags & 2 and not flags & 1):
        raise ValueError('mode')
    if not all(math.isfinite(n) for n in (x, y, yaw, v, w, rpm_l, rpm_r)):
        raise ValueError('nonfinite odometry')
    return boot, seq, ms, token, flags, x, y, yaw, v, w, rpm_l, rpm_r, corrected


def newer(seq, prev):
    return 0 < ((seq - prev) & 0xffffffff) < 0x80000000


def main():
    import rospy
    import tf
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import Twist
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String

    rospy.init_node('odom_udp_v53')
    allow = rospy.get_param('~allow_drive', False) is True
    client = secrets.randbits(32) or 1
    pub = rospy.Publisher('/odom', Odometry, queue_size=5)
    status = rospy.Publisher('/robot_ros_status', String, queue_size=2)
    tf_pub = tf.TransformBroadcaster()
    lock = threading.Lock()
    latest_cmd = None
    cmd_number = 0
    scan_at = None

    def on_cmd(msg):
        nonlocal latest_cmd, cmd_number
        v, w = msg.linear.x, msg.angular.z
        with lock:
            cmd_number += 1
            latest_cmd = (cmd_number, time.monotonic(), v, w)

    def on_scan(msg):
        nonlocal scan_at
        age = (rospy.Time.now() - msg.header.stamp).to_sec()
        good = msg.header.frame_id.lstrip('/') == 'laser_frame' and -0.1 <= age <= 0.6
        # Reject empty/invalid scans; this is only a freshness gate, not collision detection.
        good = good and sum(math.isfinite(r) and msg.range_min <= r <= msg.range_max
                            for r in msg.ranges) >= 20
        with lock:
            scan_at = time.monotonic() if good else None

    if allow:
        rospy.Subscriber('/cmd_vel', Twist, on_cmd, queue_size=1)
        rospy.Subscriber('/scan', LaserScan, on_scan, queue_size=1)

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(('', PORT))
    sock.settimeout(0.05)
    rospy.loginfo('V5.7 HAMMING odom UDP; allow_drive=%s. ESP 192.168.4.1:11415', allow)

    boot_id = prev = None
    active_token = 0
    arm_seen_at = 0.
    last_sent_number = -1
    cmd_seq = 0
    next_sub = 0.
    last_rx = None
    last_log = time.monotonic()
    received = 0
    x = y = yaw = v = w = 0.
    flags = 0
    try:
        while not rospy.is_shutdown():
            now = time.monotonic()
            if now >= next_sub:
                next_sub = now + 0.5
                try:
                    sock.sendto(subscription(client, allow), ESP)
                except OSError as exc:
                    rospy.logwarn_throttle(3, 'WiFi: ' + str(exc))

            try:
                data, addr = sock.recvfrom(512)
            except socket.timeout:
                data, addr = None, None
            except OSError as exc:
                rospy.logwarn_throttle(3, str(exc))
                time.sleep(0.05)
                data, addr = None, None

            if data is not None and addr == ESP:
                try:
                    b, q, ms, token, mode, px, py, pyaw, pv, pw, rl, rr, corrected = parse_odom(data, client)
                    rospy.loginfo_throttle(1, f'HAM RX RPM L={rl:.2f} R={rr:.2f} corrected={corrected} wire={data[104:108].hex()}')
                except ValueError as exc:
                    rospy.logwarn_throttle(3, 'Bad odom: ' + str(exc))
                else:
                    # Accept only fresh sequence numbers from current ESP boot.
                    if b == boot_id and not newer(q, prev):
                        continue
                    if b != boot_id:
                        if boot_id is not None:
                            rospy.logwarn('ESP restarted; stop navigation and set initial pose again.')
                        active_token = 0
                        boot_id = b
                    prev = q
                    now = time.monotonic()
                    last_rx = now
                    received += 1
                    x, y, yaw, v, w, flags = px, py, pyaw, pv, pw, mode
                    if token != active_token:
                        active_token = token
                        arm_seen_at = now
                        last_sent_number = -1
                        cmd_seq = 0
                        rospy.loginfo('ROS control %s', 'enabled' if token else 'disabled')

                    # ESP and PC clocks are not synchronized; use the ROS receive time.
                    stamp = rospy.Time.now()
                    quat = (0., 0., math.sin(yaw / 2), math.cos(yaw / 2))
                    odom = Odometry()
                    odom.header.stamp = stamp
                    odom.header.frame_id = 'odom'
                    odom.child_frame_id = 'base_link'
                    odom.pose.pose.position.x = x
                    odom.pose.pose.position.y = y
                    (odom.pose.pose.orientation.x, odom.pose.pose.orientation.y,
                     odom.pose.pose.orientation.z, odom.pose.pose.orientation.w) = quat
                    odom.twist.twist.linear.x = v
                    odom.twist.twist.angular.z = w
                    # Provisional planar covariances: tune with measured odometry error.
                    for i, value in enumerate((0.04, 0.04, 1e6, 1e6, 1e6, 0.09)):
                        odom.pose.covariance[7*i] = value
                    for i, value in enumerate((0.02, 0.02, 1e6, 1e6, 1e6, 0.04)):
                        odom.twist.covariance[7*i] = value
                    pub.publish(odom)
                    tf_pub.sendTransform((x, y, 0.), quat, stamp, 'base_link', 'odom')

                    if allow and active_token:
                        with lock:
                            cmd, last_scan = latest_cmd, scan_at
                        if cmd is not None:
                            number, at, cv, cw = cmd
                            fresh = (number != last_sent_number and at > arm_seen_at
                                     and 0 <= now-at <= 0.25)
                            scan_ok = last_scan is not None and 0 <= now-last_scan <= 0.5
                            if fresh and scan_ok:
                                cmd_seq = (cmd_seq + 1) & 0xffffffff
                                try:
                                    packet = command(b, client, token, cmd_seq, ms, cv, cw)
                                    sock.sendto(packet, ESP)
                                    rospy.loginfo_throttle(1, f'HAM TX v={cv:.3f} w={cw:.3f} bits={packet[48:52].hex()}')
                                    last_sent_number = number
                                except (ValueError, OSError) as exc:
                                    rospy.logwarn_throttle(3, 'cmd_vel not sent: ' + str(exc))

            now = time.monotonic()
            if now-last_log >= 1.:
                mode = 'ROS_MOVE' if flags & 2 else 'ROS_READY' if flags & 1 else 'LOCKED'
                if last_rx is None or now-last_rx > 0.5:
                    mode = 'OFFLINE'
                line = (f'odom_hz={received/(now-last_log):.1f} mode={mode} '
                        f'x={x:.3f} y={y:.3f} yaw={math.degrees(yaw):.1f}deg '
                        f'v={v:.3f} w={w:.3f}')
                status.publish(String(data=line))
                rospy.loginfo(line)
                received = 0
                last_log = now
    finally:
        # Best-effort revoke drive permission, hardware timeout also handles link loss.
        try:
            sock.sendto(subscription(client, False), ESP)
        except OSError:
            pass
        sock.close()


if __name__ == '__main__':
    main()
