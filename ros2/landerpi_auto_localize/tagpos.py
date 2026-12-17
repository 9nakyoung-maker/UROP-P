#!/usr/bin/env python3
# tagpos.py - 벽 태그(AprilTag tag36h11)로 로봇 위치 찾기
#   python3 tagpos.py check  : 카메라·IMU·태그가 보이는지 확인 (로봇 안 움직임)
#   python3 tagpos.py learn  : 지금 보이는 태그의 위치를 지도에 기억 (로봇 위치가 맞을 때만!)
#   python3 tagpos.py find   : 제자리에서 돌며 태그 찾기 -> 위치 확정 -> 1바퀴 정밀 보정
#   python3 tagpos.py watch  : 계속 켜 두기. 들렸다 내려놓으면 자동으로 find 실행
import sys, time, math, json, os
import numpy as np, cv2
VERSION = 'tagpos-10'

# 태그 번호: 검은 테두리 한 변 길이(m). 자로 재서 고치기
TAG_SIZES = {1: 0.05, 2: 0.05, 3: 0.05}   # 1=홈 캐비닛, 2=스위치, 3=흰 캐비닛 (작은 스티커)
TAG_IDS = list(TAG_SIZES)
MAX_DIST = 1.5         # 이보다 먼 태그는 무시(m) - 작은 스티커라 가까운 것만
IMG_TOPIC = '/ascamera/camera_publisher/rgb0/image'
INFO_TOPIC = '/ascamera/camera_publisher/rgb0/camera_info'
CMD_TOPIC = '/controller/cmd_vel'
BASE, MAP = 'base_footprint', 'map'
DB = os.path.expanduser('~/shared/tags.json')
SPIN = 0.4             # 회전 속도(rad/s)
# 팔(카메라) 자세: 주행 자세에서 4번 서보(손목)만 펴서 카메라를 위로 든다
ARM_TOPIC = '/ros_robot_controller/bus_servo/set_position'
DRIVE_POSE = {1: 495, 2: 676, 3: 30, 4: 129, 5: 501}   # 팀 기록의 주행 자세
WRIST_ID = 4
WRIST_TRY = [129, 189, 249, 309, 369, 429]              # 점점 위로
FAR_UP = 120            # 멀리 볼 때 손목을 더 드는 양 (약 30도)
WRIST_MAX = 700
POSE_DB = os.path.expanduser('~/shared/tagpose.json')

# ---------------- 계산 도우미 (ROS 없이 동작) ----------------
def T(R, t):
    M = np.eye(4); M[:3, :3] = R; M[:3, 3] = np.ravel(t); return M

def inv(M):
    R, t = M[:3, :3], M[:3, 3]; return T(R.T, -R.T @ t)

def yaw_of(M):
    return math.atan2(M[1, 0], M[0, 0])

def quat_to_R(x, y, z, w):
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])

# 카메라 위치를 TF로 못 찾을 때 쓰는 기본값 (광학좌표: z 앞, x 오른쪽, y 아래)
DEFAULT_BASE_CAM = T(np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float), [0.10, 0.0, 0.20])

def make_detector():
    for mod in ('pupil_apriltags', 'dt_apriltags'):
        try:
            Det = __import__(mod, fromlist=['Detector']).Detector
            return ('pupil', Det(families='tag36h11'))
        except Exception:
            pass
    D = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    try:
        P = cv2.aruco.DetectorParameters()
        P.minMarkerPerimeterRate = 0.01          # 작은(먼) 태그도 찾기
        P.adaptiveThreshWinSizeMax = 53
        P.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        return ('aruco', cv2.aruco.ArucoDetector(D, P))
    except AttributeError:
        return ('aruco_old', D)

def detect(det, gray, K, dist, sizes=None):
    """[(id, T_cam_tag)] 반환. 크기 1로 계산한 뒤 태그별 실제 크기로 거리 보정"""
    sizes = sizes or TAG_SIZES
    out = _detect(det, gray, K, dist)
    res = []
    for i, M in out:
        if i in sizes:
            M = M.copy(); M[:3, 3] *= sizes[i]; res.append((i, M))
    return res

def _detect(det, gray, K, dist, size=1.0):
    kind, d = det
    out = []
    if kind == 'pupil':
        for r in d.detect(gray, estimate_tag_pose=True,
                          camera_params=(K[0, 0], K[1, 1], K[0, 2], K[1, 2]), tag_size=size):
            out.append((int(r.tag_id), T(r.pose_R, r.pose_t)))
        return out
    if kind == 'aruco':
        corners, ids, _ = d.detectMarkers(gray)
    else:
        corners, ids, _ = cv2.aruco.detectMarkers(gray, d)
    if ids is None:
        return out
    h = size / 2
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float32)
    for c, i in zip(corners, ids.ravel()):
        ok, rv, tv = cv2.solvePnP(obj, c.reshape(4, 2).astype(np.float32), K, dist,
                                  flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if ok:
            out.append((int(i), T(cv2.Rodrigues(rv)[0], tv)))
    return out

def robot_from_tag(T_map_tag, T_cam_tag, T_base_cam):
    """태그를 보고 로봇(base) 위치 계산 -> (x, y, yaw)"""
    M = T_map_tag @ inv(T_cam_tag) @ inv(T_base_cam)
    return M[0, 3], M[1, 3], yaw_of(M)

def tag_in_map(T_map_base, T_base_cam, T_cam_tag):
    return T_map_base @ T_base_cam @ T_cam_tag

# ---------------- 라이다로 '옮겨졌는지' 판단 (ROS 없이 동작) ----------------
def scan_bins(ranges, angle_min, angle_inc, rmin, rmax, nb=360):
    """라이다 한 장을 1도 칸 360개로 정리 (점 개수가 매번 달라도 비교 가능). 없는 칸은 nan"""
    r = np.asarray(ranges, float)
    ok = np.isfinite(r) & (r > max(rmin, 0.05)) & (r < rmax)
    ang = (angle_min + angle_inc * np.arange(len(r))) % (2 * math.pi)
    b = (ang[ok] / (2 * math.pi) * nb).astype(int) % nb
    out = np.full(nb, np.inf)
    np.minimum.at(out, b, r[ok])
    out[np.isinf(out)] = np.nan
    return out

def scan_change(a, b, tol=0.15):
    """두 라이다 사진이 얼마나 다른지 0~1 (1=완전히 다름). 기준(a)에 값이 있는 칸만 비교"""
    va = ~np.isnan(a)
    if va.sum() < 30:
        return 0.0
    vb = ~np.isnan(b)
    diff = np.abs(np.where(vb, b, 1e9) - a) > tol + 0.03 * np.nan_to_num(a)   # 멀수록 조금 더 봐줌
    return float(np.mean(diff[va]))

# ---------------- ROS 부분 ----------------
def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else 'check'
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data as SQ
    from sensor_msgs.msg import Image, CameraInfo, Imu
    from geometry_msgs.msg import Twist, PoseWithCovarianceStamped
    from cv_bridge import CvBridge
    import tf2_ros

    rclpy.init()
    n = Node('tagpos_node')
    br = CvBridge()
    st = {'img': None, 'K': None, 'D': np.zeros(5), 'imu': [], 'cmd_t': 0.0, 'arm_t': 0.0}
    # 카메라 영상은 크고(초당 수십 MB) 무거워서, 태그를 볼 때만 받고 평소엔 끊어 둠 (로봇 CPU·와이파이 아끼기)
    st['img_sub'] = None

    def cam_on():
        if st['img_sub'] is None:
            st['img_sub'] = n.create_subscription(Image, IMG_TOPIC, lambda m: st.__setitem__('img', m), SQ)
            return True
        return False

    def cam_off():
        if st['img_sub'] is not None:
            try:
                n.destroy_subscription(st['img_sub'])
            except Exception:
                pass
            st['img_sub'] = None
        st['img'] = None

    def on_info(m):
        st['K'] = np.array(m.k, float).reshape(3, 3)
        if len(m.d) >= 4:
            st['D'] = np.array(m.d, float)
    n.create_subscription(CameraInfo, INFO_TOPIC, on_info, SQ)

    def on_cmd(m):
        if abs(m.linear.x) + abs(m.linear.y) + abs(m.angular.z) > 1e-3:
            st['cmd_t'] = time.time()
    n.create_subscription(Twist, CMD_TOPIC, on_cmd, 10)
    pub_cmd = n.create_publisher(Twist, CMD_TOPIC, 10)
    pub_init = n.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
    try:
        from ros_robot_controller_msgs.msg import ServosPosition, ServoPosition
        pub_arm = n.create_publisher(ServosPosition, ARM_TOPIC, 10)
        # 다른 프로그램(arm go switch 등)이 팔을 움직일 때도 '들림'으로 착각하지 않게 기록
        n.create_subscription(ServosPosition, ARM_TOPIC, lambda m: st.__setitem__('arm_t', time.time()), 10)
    except Exception as e:
        pub_arm = None
        print('[주의] 팔 제어 메시지를 못 불러옴:', e, flush=True)
    tfb = tf2_ros.Buffer(); tf2_ros.TransformListener(tfb, n)
    det = make_detector()
    print(f'[tagpos {VERSION}] 태그 인식 방식: {det[0]}, 태그 크기(cm): { {k: v*100 for k, v in TAG_SIZES.items()} }', flush=True)

    def spin(sec):
        end = time.time() + sec
        while time.time() < end:
            rclpy.spin_once(n, timeout_sec=0.02)

    last_err = ['']

    def lookup(parent, child, wait=0.0):
        end = time.time() + wait
        while True:
            try:
                t = tfb.lookup_transform(parent, child, rclpy.time.Time())
                q, p = t.transform.rotation, t.transform.translation
                return T(quat_to_R(q.x, q.y, q.z, q.w), [p.x, p.y, p.z])
            except Exception as e:
                last_err[0] = str(e).splitlines()[0][:150]
            if time.time() > end:
                return None
            rclpy.spin_once(n, timeout_sec=0.1)

    def frame():
        new = cam_on()
        st['img'] = None
        end = time.time() + (6.0 if new else 2.0)   # 방금 카메라를 켰으면 첫 사진까지 조금 더 기다림
        while st['img'] is None and time.time() < end:
            rclpy.spin_once(n, timeout_sec=0.05)
        m = st['img']
        if m is None:
            return None, None, None
        img = br.imgmsg_to_cv2(m, 'bgr8')
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        K = st['K']
        if K is None:   # camera_info가 없으면 화면 크기로 대충 추정
            h, w = gray.shape; f = 0.9 * w
            K = np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1]])
        bc = lookup(BASE, m.header.frame_id) if m.header.frame_id else None
        dets = [(i, M) for i, M in detect(det, gray, K, st['D'])
                if i in TAG_IDS and np.linalg.norm(M[:3, 3]) < MAX_DIST]
        return dets, (bc if bc is not None else DEFAULT_BASE_CAM), bc is not None

    def move(wz):
        t = Twist(); t.angular.z = float(wz); pub_cmd.publish(t)

    def stop():
        for _ in range(5):
            move(0.0); spin(0.05)

    def load():
        try:
            return {int(k): np.array(v) for k, v in json.load(open(DB)).items()}
        except Exception:
            return {}

    def arm(pose, dur=0.8):
        if pub_arm is None:
            return
        st['arm_t'] = time.time()
        m = ServosPosition(); m.duration = float(dur)
        m.position = [ServoPosition(id=int(k), position=int(v)) for k, v in pose.items()]
        pub_arm.publish(m); spin(0.1); pub_arm.publish(m); spin(dur + 0.8)   # 혹시 놓칠까 두 번 보냄

    def look_pose():
        try:
            return {int(k): int(v) for k, v in json.load(open(POSE_DB)).items()}
        except Exception:
            return None

    spin(1.0)
    end = time.time() + 3.0
    while st['K'] is None and time.time() < end:
        spin(0.1)

    # ---------- check : 팔을 조금씩 들면서 태그가 보이는 자세 찾기 ----------
    if mode == 'check':
        print('카메라 정보:', '있음' if st['K'] is not None else '없음(추정값 사용)', flush=True)
        found = None
        for p4 in WRIST_TRY:
            pose = dict(DRIVE_POSE); pose[WRIST_ID] = p4
            arm(pose)
            seen = []
            for _ in range(3):
                dets, bc, tfok = frame()
                if dets is None:
                    print('카메라 영상이 안 옴 -> 카메라 켜기 필요'); arm(DRIVE_POSE); return
                seen += dets
            if st['img'] is not None:
                snap = br.imgmsg_to_cv2(st['img'], 'bgr8')
                cv2.imwrite(os.path.expanduser(f'~/shared/tagcheck_{p4}.jpg'), snap)
            ids = sorted({i for i, _ in seen})
            dist = {i: round(float(np.linalg.norm(M[:3, 3])), 2) for i, M in seen}
            print(f'팔 높이 {p4}: 보이는 태그 {dist if ids else "없음"}', flush=True)
            if ids:
                found = pose; break
        if found:
            json.dump({str(k): v for k, v in found.items()}, open(POSE_DB, 'w'))
            print(f'==> 태그가 보이는 팔 자세 저장 완료 (4번={found[WRIST_ID]}). 이제 tplearn', flush=True)
        else:
            print('==> 어느 높이에서도 태그가 안 보임. 로봇 앞이 태그를 향하게, 0.6~1m 거리로 맞추고 다시', flush=True)
        arm(DRIVE_POSE)
        print('기억된 태그:', sorted(load().keys()) or '없음')
        return

    # ---------- learn ----------
    if mode == 'learn':
        lp = look_pose()
        if lp is None:
            print('팔 자세가 없음 -> tpcheck 먼저'); return
        mb = lookup(MAP, BASE, wait=8.0)
        if mb is None:
            print('로봇 위치(map)를 8초 동안 못 받음 -> RViz에 로봇이 보이는지 확인')
            print('   이유:', last_err[0]); return
        print(f'로봇 위치 확인: x={mb[0,3]:.2f}, y={mb[1,3]:.2f}', flush=True)
        arm(lp)
        acc = {}
        for _ in range(25):
            dets, bc, _ = frame()
            if dets is None:
                print('카메라 영상이 안 옴'); return
            mb = lookup(MAP, BASE, wait=1.0)
            if mb is None:
                continue
            for i, M in dets:
                acc.setdefault(i, []).append(tag_in_map(mb, bc, M))
        arm(DRIVE_POSE)
        if not acc:
            print('태그가 하나도 안 보임 -> 태그가 로봇 정면 0.5~1m 앞에 오게 하고 다시'); return
        db = load()
        for i, Ms in acc.items():
            if len(Ms) < 8:
                print(f'태그 {i}: 잘 안 보여서 건너뜀({len(Ms)}번)'); continue
            best = Ms[len(Ms) // 2].copy(); best[:3, 3] = np.mean([M[:3, 3] for M in Ms], axis=0)
            db[i] = best
            print(f'태그 {i} 기억함: map x={best[0,3]:.2f}, y={best[1,3]:.2f}', flush=True)
        json.dump({str(k): v.tolist() for k, v in db.items()}, open(DB, 'w'))
        print('저장:', DB, '| 지금까지 기억된 태그:', sorted(db.keys()))
        return

    def set_pose(x, y, a):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = MAP
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(a / 2), math.cos(a / 2)
        cov = [0.0] * 36; cov[0] = cov[7] = 0.09; cov[35] = 0.05; msg.pose.covariance = cov
        for _ in range(3):
            pub_init.publish(msg); spin(0.2)

    def refine():
        arm(DRIVE_POSE)
        print('[find] 1바퀴 돌며 정밀 보정...', flush=True)
        t0 = time.time()
        while time.time() - t0 < 2 * math.pi / SPIN:
            move(SPIN); spin(0.1)
        stop()

    # ---------- find ----------
    def find():
        db = load()
        if not db:
            print('기억된 태그가 없음 -> learn 먼저'); return False
        near = look_pose() or dict(DRIVE_POSE)
        far = dict(near); far[WRIST_ID] = min(near[WRIST_ID] + FAR_UP, WRIST_MAX)
        hits, STEP, found = 0, 0.8, False         # 한 번에 약 18도씩 (0.4rad/s x 0.8s)
        n_step = int(2 * math.pi / (SPIN * STEP)) + 1               # 1바퀴
        for name, pose in (('멀리 보기(카메라 위로)', far), ('가까이 보기', near)):
            arm(pose)
            print(f'[find] {name}: 팔 4번={pose[WRIST_ID]}. 조금 돌고 멈춰서 보기 반복...', flush=True)
            for k in range(n_step):
                if k:
                    t0 = time.time()
                    while time.time() - t0 < STEP:     # 조금 돌기
                        move(SPIN); spin(0.05)
                    stop(); spin(0.35)                 # 멈추고 흔들림 가라앉히기 (사진이 안 번지게)
                hits = 0
                for _ in range(3):
                    dets, bc, _ = frame()
                    if dets is None:
                        stop(); arm(DRIVE_POSE); print('카메라 영상이 안 옴'); return False
                    hits += any(i in db for i, _ in dets)
                if hits >= 2:
                    print(f'[find] 태그 발견! ({name}, {k * 18}도 돈 곳)', flush=True)
                    found = True; break
            if found:
                break
        stop()
        if not found:
            arm(DRIVE_POSE); print('[find] 태그를 못 찾음. 태그에서 1.3m 안쪽(바닥 타일 2칸 정도)에 놓았는지 확인'); return False
        if pose is far:                            # 기억할 때 쓴 자세로 다시 보면 더 정확 -> 보이면 그걸로
            arm(near)
            seen = 0
            for _ in range(3):
                dets, bc, _ = frame()
                seen += any(i in db for i, _ in dets or [])
            if seen < 2:
                arm(far)
        spin(0.5)
        xs, ys, cs, ss, used = [], [], [], [], set()
        for _ in range(12):
            dets, bc, _ = frame()
            for i, M in dets or []:
                if i in db:
                    x, y, a = robot_from_tag(db[i], M, bc)
                    xs.append(x); ys.append(y); cs.append(math.cos(a)); ss.append(math.sin(a)); used.add(i)
        if len(xs) < 4:
            arm(DRIVE_POSE); print('[find] 태그가 흔들려서 다시 시도 필요'); return False
        x, y, a = float(np.median(xs)), float(np.median(ys)), math.atan2(np.mean(ss), np.mean(cs))
        set_pose(x, y, a)
        print(f'[find] 태그 {sorted(used)} 보고 위치 확정: x={x:.2f}, y={y:.2f}, 방향={math.degrees(a):.0f}도', flush=True)
        refine()
        print('[find] 완료 - RViz 점선이 벽과 겹치는지 확인', flush=True)
        return True

    if mode == 'find':
        find(); return

    # ---------- watch ----------
    if mode == 'watch':
        # 자동 감지가 두 개 켜지면 둘이 동시에 로봇을 돌리니까, 이미 켜져 있으면 새로 안 켬
        lock = '/tmp/tagpos_watch.pid'
        try:
            old = int(open(lock).read().strip())
            if old != os.getpid():
                os.kill(old, 0)
                print(f'[watch] 자동 감지가 이미 켜져 있어요 (navstart가 켰어요). 또 켤 필요 없어요. 기록 보기: twinlog', flush=True)
                return
        except Exception:
            pass
        open(lock, 'w').write(str(os.getpid()))
        import atexit
        atexit.register(lambda: os.path.exists(lock) and open(lock).read().strip() == str(os.getpid()) and os.remove(lock))
        from geometry_msgs.msg import Twist as _Tw
        tt = n.get_topic_names_and_types()
        # 주행 명령이 나오는 토픽은 전부 감시 (Nav2, Unity, 키보드 등 무엇이 움직여도 '주행 중'으로 앎)
        for t, ty in tt:
            if 'cmd_vel' in t and 'geometry_msgs/msg/Twist' in ty and t != CMD_TOPIC:
                n.create_subscription(_Tw, t, on_cmd, 10)
        imu_ts = [t for t, ty in tt if 'sensor_msgs/msg/Imu' in ty]
        scan_ts = [t for t, ty in tt if 'sensor_msgs/msg/LaserScan' in ty]
        scan_ts.sort(key=lambda t: (t != '/scan', len(t)))
        st['scan'] = None
        if imu_ts:
            n.create_subscription(Imu, imu_ts[0], lambda m: st['imu'].append(
                (time.time(), m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z)), SQ)
        if scan_ts:
            from sensor_msgs.msg import LaserScan
            st['ssign'], st['stry'] = None, 0

            def on_scan(m):
                # 라이다가 뒤집혀 달려 있으면(아래를 보게) 각도 방향이 반대 -> TF로 한 번 확인해서 맞춤
                if st['ssign'] is None and st['stry'] < 50:
                    st['stry'] += 1
                    fid = getattr(getattr(m, 'header', None), 'frame_id', '')
                    M = lookup(BASE, fid) if fid else None
                    if M is not None:
                        st['ssign'] = -1.0 if M[2, 2] < -0.5 else 1.0
                sg = st['ssign'] or 1.0
                st['scan'] = (time.time(), scan_bins(m.ranges, sg * m.angle_min, sg * m.angle_increment,
                                                     m.range_min, m.range_max))
            n.create_subscription(LaserScan, scan_ts[0], on_scan, SQ)
        print(f'[watch] 감지 센서: IMU={imu_ts[0] if imu_ts else "없음"}, 라이다={scan_ts[0] if scan_ts else "없음"}', flush=True)
        if not imu_ts and not scan_ts:
            print('[watch] IMU도 라이다도 없음 -> navstart 가 켜져 있는지 확인'); return
        print('[watch] 3초간 로봇을 만지지 마세요 (기준 잡는 중)...', flush=True)
        st['imu'].clear(); spin(3.0)
        use_imu = len(st['imu']) >= 20
        use_scan = st['scan'] is not None
        if not use_imu and not use_scan:
            print('[watch] 센서 값이 안 들어옴 -> navstart 가 켜져 있는지 확인'); return
        g = np.array([0, 0, 9.8]); g0 = 9.8; use_tilt = False; noise = 0.01
        if use_imu:
            A0 = np.array([a[1:] for a in st['imu']])
            g = A0.mean(0); g0 = float(np.linalg.norm(g))
            use_tilt = g0 > 0.5            # 중력이 빠진 IMU면 기울기 판단은 끔
            if not use_tilt:
                g0 = 9.8
            noise = float(np.percentile(np.abs(np.linalg.norm(A0, axis=1) - g0), 90)) / g0
            # 0.15초 평균값이 가만히 있을 때 얼마나 흔들리는지 재서 '들림' 기준을 로봇에 맞게 정함
            T0 = np.array([a[0] for a in st['imu']]); mdev, mtilt = [0.0], [0.0]
            for t0 in np.arange(T0[0], T0[-1] - 0.15, 0.05):
                W = A0[(T0 >= t0) & (T0 < t0 + 0.15)]
                if len(W) >= 3:
                    m = W.mean(0); mdev.append(abs(float(np.linalg.norm(m)) - g0) / g0)
                    if use_tilt:
                        mtilt.append(math.degrees(math.acos(float(np.clip(np.dot(m, g) / (np.linalg.norm(m) * g0 + 1e-9), -1, 1)))))
        else:
            mdev, mtilt = [0.0], [0.0]
        LIFT = max(0.08, 3 * max(mdev))   # 이만큼 흔들리면 '들림'
        TILT = max(5.0, 3 * max(mtilt))   # 이만큼 기울면 '들림'
        CALM = max(0.04, 2 * noise)       # 이보다 작으면 '가만히 있음'
        home = None                       # 시작 자리(홈 테이프) 라이다 사진 + 위치 기억
        if use_scan:
            mb = lookup(MAP, BASE, wait=3.0)
            if mb is not None and st['scan'] is not None:
                home = (float(mb[0, 3]), float(mb[1, 3]), yaw_of(mb), st['scan'][1].copy())
                print(f'[watch] 시작 자리 기억: x={home[0]:.2f}, y={home[1]:.2f} (여기로 다시 옮겨도 자동으로 알아챔)', flush=True)
        print(f'[watch] 기준 완료 (IMU 사용={use_imu}, 라이다 사용={use_scan}, 떨림 {noise:.3f}, 들림기준 {LIFT:.2f}/{TILT:.0f}도)', flush=True)
        print('[watch] 준비 완료! 이제 로봇을 들어서 태그 근처에 내려놓기만 하면 알아서 위치를 찾아요. (끄기: navstop)', flush=True)

        def imu_measure(win, use_mean):
            B = [a[1:] for a in st['imu'] if time.time() - a[0] < win]
            if len(B) < 3:
                return None, None
            B = np.array(B); m = B.mean(0)
            if use_mean:     # 짧은 구간 평균: 순간 잡음은 줄이고 '들어 올리는 힘'은 남김
                d = abs(float(np.linalg.norm(m)) - g0) / g0
            else:            # 가만히 있는지: 90% 값으로 판단 (튀는 값 몇 개는 무시)
                d = float(np.percentile(np.abs(np.linalg.norm(B, axis=1) - g0), 90)) / g0
            tilt = 0.0
            if use_tilt:
                c = np.dot(m, g) / (np.linalg.norm(m) * g0 + 1e-9)
                tilt = math.degrees(math.acos(float(np.clip(c, -1, 1))))
            return d, tilt

        state, calm_since = 'idle', None
        hist = []                  # 최근 0.8초 동안 '이상함' 기록
        ref, ref_t = None, 0.0     # 라이다 기준 사진
        prev_scans = []            # 최근 라이다 사진들 (내려놓은 뒤 멈췄는지 보기)
        moved_cnt = 0
        while rclpy.ok():
            spin(0.1)
            now = time.time()
            st['imu'] = [a for a in st['imu'] if now - a[0] < 1.0]
            sc = st['scan'][1] if (use_scan and st['scan'] is not None and now - st['scan'][0] < 1.0) else None
            if sc is not None and (not prev_scans or prev_scans[-1][1] is not sc):
                prev_scans.append((now, sc))
            prev_scans = [p for p in prev_scans if now - p[0] < 1.5]
            busy = (now - st['cmd_t'] < 3.0) or (now - st['arm_t'] < 3.0)   # 주행/팔 동작 중

            if state == 'idle':
                if busy:
                    hist.clear(); ref = None; moved_cnt = 0; continue
                reason = None
                if use_imu:
                    d, tl_ = imu_measure(0.15, True)
                    if d is not None:
                        hist.append(d > LIFT or tl_ > TILT)
                        hist = hist[-8:]
                        if sum(hist) >= 3:              # 0.8초 안에 3번 이상 이상함 -> 들림 (쿵 한 번은 무시)
                            reason = f'IMU (흔들림 {d:.2f}, 기울기 {tl_:.0f}도)'
                if use_scan and not use_imu and sc is not None:
                    if ref is None:
                        ref, ref_t = sc, now
                    else:
                        ch = scan_change(ref, sc)
                        moved_cnt = moved_cnt + 1 if ch > 0.5 else 0
                        if moved_cnt >= 3 and reason is None:
                            reason = f'라이다 (주변 {ch * 100:.0f}% 바뀜)'
                        if ch < 0.2 and now - ref_t > 10:      # 의자 이동 같은 작은 변화는 천천히 따라감
                            ref, ref_t = sc, now
                if reason:
                    state, calm_since, hist, moved_cnt = 'lifted', None, [], 0
                    st['stat_t'] = now
                    print(f'[watch] 들림 감지! {reason} -> 내려놓으면 1.5초 뒤 시작', flush=True)

            elif state == 'lifted':
                if use_imu:       # 흔들림 센서가 있으면 그것만 보고 판단 (옆에서 사람이 움직여도 상관없음)
                    d, tl_ = imu_measure(0.6, False)
                    calm = d is not None and d < CALM and tl_ < max(6.0, TILT)
                    why = f'흔들림 {(d or 0):.3f} (기준 {CALM:.3f} 아래), 기울기 {(tl_ or 0):.0f}도 (6도 아래)'
                else:             # 흔들림 센서가 없을 때만 라이다로 판단
                    old = [p for p in prev_scans if now - p[0] > 0.8]
                    ch = scan_change(old[0][1], sc) if (sc is not None and old) else 1.0
                    calm = ch < 0.3
                    why = f'라이다 변화 {ch * 100:.0f}% (30% 아래)'
                if now - st.get('stat_t', 0) > 5.0:   # 5초마다 지금 상태를 보여 줌
                    st['stat_t'] = now
                    print(f'[watch] 내려놓기 기다리는 중... {why}', flush=True)
                if calm:
                    calm_since = calm_since or now
                    if now - calm_since > 1.5:
                        print('[watch] 내려놓음 -> 위치 찾기 시작 (최대 1~2분, 로봇 만지지 마세요)', flush=True)
                        ok = find()
                        if not ok and home is not None:      # 태그가 없으면: 시작 자리(홈)로 돌아온 건지 라이다로 확인
                            spin(0.6)
                            cur = st['scan'][1]
                            best = min(range(360), key=lambda k: scan_change(home[3], np.roll(cur, k)))
                            chg = scan_change(home[3], np.roll(cur, best))
                            print(f'[watch] 시작 자리와 비교: 차이 {chg * 100:.0f}%', flush=True)
                            if chg < 0.2:
                                ya = home[2] + math.radians(best)
                                set_pose(home[0], home[1], ya)
                                print(f'[watch] 시작 자리(홈)로 돌아온 걸 알아챔 -> 위치 확정 x={home[0]:.2f}, y={home[1]:.2f}', flush=True)
                                refine(); ok = True
                        print('[watch] ' + ('위치 찾기 성공! RViz/Unity 확인. 다시 대기 중' if ok else
                                            '위치 찾기 실패. 태그 1m 안쪽에 다시 들었다 놓으면 재시도 (홈이면 imhome)') , flush=True)
                        cam_off()
                        state, calm_since, hist, ref, moved_cnt = 'idle', None, [], None, 0
                        st['imu'].clear(); st['cmd_t'] = time.time()
                else:
                    calm_since = None
        return

    print('사용법: python3 tagpos.py check | learn | find | watch')

if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
