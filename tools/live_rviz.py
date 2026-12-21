#!/usr/bin/env python3
"""카메라 4대 + 라이다 1대 실시간 보기 — ROS 2 / RViz (방위각 지연 0).

record.py 는 찍어서 디스크에 남기는 도구다. 이 파일은 남기지 않고 지금
보이는 것만 보여 준다. 리그를 세우고 "지금 네 대가 다 보이는가, 라이다와
겹치는가" 를 눈으로 확인할 때 쓴다.

--------------------------------------------------------------------------
방위각 지연 0

  조건 ③(conditions/e1_c3_zero_delay.yaml)이 그 설정이다.

      trigger_delay_us      CAM1~CAM4 모두 0      네 대가 동시에 노출
      phaselock_offset_deg  0                     PPS 순간 라이다는 방위각 0

  시차 발사(조건 ②)와 달리 네 대가 같은 순간을 찍으므로, 라이다 한 회전
  100 ms 중 앞(0°)을 보는 순간에만 카메라와 라이다가 겹친다. 옆·뒤
  카메라는 최대 50 ms 어긋난다 — 이 뷰어로 보면 그 어긋남이 그대로 보인다.
  그게 조건 ③ 의 목적이므로 여기서 보정하지 않는다.

  다른 조건 파일을 주면 지연이 0 인지 검사하고, 0 이 아니면 거부한다
  (--allow-nonzero-delay 로 통과시킬 수 있다).

--------------------------------------------------------------------------
내는 토픽

    /camsync/cam1..4/image_raw    sensor_msgs/Image      bgr8, 10 Hz
    /camsync/cam1..4/camera_info  sensor_msgs/CameraInfo  intrinsics 가 있을 때만
    /camsync/quad/image_raw       sensor_msgs/Image      네 대를 2x2 로 붙인 것
    /camsync/velodyne_points      sensor_msgs/PointCloud2 회전마다 1장, 10 Hz
    /tf_static                    velodyne → camN_link → camN_optical

  QoS 는 전부 best-effort / depth 1 이다 (센서 데이터 관례). 보는 쪽이
  늦으면 최신 것만 보고 밀린 것은 버린다. RViz 설정도 best-effort 로 맞춰
  두었다 — reliable 로 두면 토픽이 아예 붙지 않는다.

--------------------------------------------------------------------------
카메라 프레임의 자세는 둘 중 하나다

  calib/extrinsics/CAM<N>_*_extrinsic.json 이 있으면 그 값(라이다→카메라)을
  뒤집어 TF 에 그대로 쓴다. 이 경우 RViz 에서 카메라가 실제 위치에 선다.

  없으면 방위각 표(sync_cam.CAMERA_AZIMUTH_DEG) 대로 회전만 주고 평행이동은
  0 이다. '어느 쪽을 보는 카메라인지' 만 맞는 임시 자세이고, 라이다 점을
  이미지에 투영해 겹쳐 보는 용도로는 쓸 수 없다. 어느 쪽을 썼는지는 실행할 때
  로그에 찍는다.

--------------------------------------------------------------------------
실행

    python3 tools/live_rviz.py                     조건 ③ 으로 전부 켜고 RViz
    python3 tools/live_rviz.py --no-cams           라이다만
    python3 tools/live_rviz.py --no-rviz           토픽만 (ros2 topic hz 로 확인)
    python3 tools/live_rviz.py --image-scale 0.5   이미지 크게 (대역폭 4배)
    python3 tools/live_rviz.py --record 60         RViz 창을 60초 녹화하고 스스로 종료

  ROS 환경을 source 하지 않아도 된다. rclpy 가 없으면 /opt/ros/<distro>/setup.bash
  를 읽고 스스로 다시 실행한다.

  Ctrl+C 로 끝낸다. 끝날 때 MCU 에 STOP 을 보내 FSYNC 를 멈춘다.
"""

import argparse
import array
import glob
import json
import os
import queue
import re
import shlex
import signal
import socket
import struct
import subprocess
import sys
import threading
import time

_HERE = os.path.dirname(os.path.abspath(__file__))
_ROOT = os.path.dirname(_HERE)
_LIB = os.path.join(_ROOT, "camsync")
for _p in (_HERE, _LIB):
    if _p not in sys.path:
        sys.path.insert(0, _p)

LIDAR_IP = "192.168.1.201"
DATA_PORT = 2368
POSITION_PORT = 8308
PACKET_BYTES = 1206

DEFAULT_CONDITION = os.path.join(_ROOT, "conditions", "e1_c3_zero_delay.yaml")
DEFAULT_RVIZ = os.path.join(_HERE, "live_rviz.rviz")

# 노출 끝 → 호스트 도착 (센서 읽기 + USB3). timebase.py 와 같은 실측값.
CAM_TRANSFER_S = 0.0071

# 변환 스레드 수. 한 프레임 디모자이크가 10~20 ms 라 4대 10 Hz 를 받으려면
# 한 스레드로는 빠듯하다 (cv2 는 GIL 을 놓으므로 스레드로 병렬이 된다).
N_CONVERTERS = 4


# ===========================================================================
#  ROS 환경 — 없으면 source 하고 스스로 다시 실행한다
# ===========================================================================
def _ensure_ros():
    try:
        import rclpy  # noqa: F401
        return
    except ImportError:
        pass

    if os.environ.get("LIVE_RVIZ_REEXEC"):
        raise SystemExit(
            "rclpy 를 불러올 수 없습니다. ROS 2 가 설치되어 있는지 확인하세요:\n"
            "  ls /opt/ros\n"
            "  source /opt/ros/humble/setup.bash && python3 tools/live_rviz.py")

    setups = sorted(glob.glob("/opt/ros/*/setup.bash"))
    if not setups:
        raise SystemExit(
            "ROS 2 를 찾지 못했습니다 (/opt/ros/*/setup.bash 없음).\n"
            "  이 뷰어는 rclpy 와 rviz2 가 필요합니다.")
    setup = setups[-1]
    print(f"[알림] ROS 환경이 없어 {setup} 를 읽고 다시 실행합니다.")
    env = dict(os.environ, LIVE_RVIZ_REEXEC="1")
    cmd = (f'source {shlex.quote(setup)} >/dev/null 2>&1 && '
           f'exec python3 {shlex.quote(os.path.abspath(__file__))} "$@"')
    os.execve("/bin/bash", ["/bin/bash", "-c", cmd, "bash"] + sys.argv[1:], env)


_ensure_ros()

# cv2 (pip 패키지) 를 import 하면 자기 안에 든 Qt 플러그인을 쓰라고 환경변수를
# 바꿔 놓는다 (QT_QPA_PLATFORM_PLUGIN_PATH, QT_QPA_FONTDIR, LD_LIBRARY_PATH).
# 그 환경을 그대로 물려받은 rviz2 는 시스템 Qt 가 아니라 cv2 의 플러그인을
# 집어 들고 "Could not load the Qt platform plugin xcb" 로 즉시 죽는다
# (2026-11-30 확인). 그래서 import 하기 전의 환경을 떠 두고, rviz2 는
# 이 환경으로 띄운다.
_ENV_BEFORE_CV2 = dict(os.environ)

import numpy as np                                                # noqa: E402
import cv2                                                        # noqa: E402
import rclpy                                                      # noqa: E402
from rclpy.node import Node                                       # noqa: E402
from rclpy.qos import (QoSProfile, QoSReliabilityPolicy,          # noqa: E402
                       QoSHistoryPolicy)
from builtin_interfaces.msg import Time as RosTime                # noqa: E402
from geometry_msgs.msg import TransformStamped                    # noqa: E402
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField  # noqa: E402
from tf2_ros import StaticTransformBroadcaster                    # noqa: E402

import vlp16                                                      # noqa: E402

# ※ OpenCV 의 Bayer 이름은 카메라(GenICam) 이름과 R/B 가 뒤바뀌어 있다.
#   카메라 BayerGB(0,0 이 G, 옆이 B) 에는 cv2.COLOR_BayerGR2BGR 가 맞다.
#   이름 그대로 BayerGB2BGR 를 쓰면 빨강이 파랑으로 나온다 (2026-09-22 확인).
BAYER_CV = {
    "BayerRG": cv2.COLOR_BayerBG2BGR, "BayerGB": cv2.COLOR_BayerGR2BGR,
    "BayerGR": cv2.COLOR_BayerGB2BGR, "BayerBG": cv2.COLOR_BayerRG2BGR,
}


def bayer_code(pixfmt):
    """'BayerGB12' 처럼 비트수가 붙은 이름에서도 변환 코드를 찾는다.

    표에 8 비트 이름만 넣어 두면 BayerGB12 가 걸리지 않아 조용히
    GRAY2BGR 로 떨어지고, 디모자이크가 아예 안 된 채 흑백으로 보인다
    (축소하면 모자이크가 평균돼 그럴듯해 보여서 알아채기 어렵다).
    """
    if not pixfmt:
        return None
    return BAYER_CV.get(pixfmt.rstrip("0123456789"))


# ===========================================================================
#  라이다 — UDP 를 받아 회전 단위로 묶는다
# ===========================================================================
class LiveLidar:
    """UDP 2368 을 계속 받아 한 회전이 모이면 콜백을 부른다.

    pcap 을 쓰지 않는다. lidar_capture.VelodyneCapture 는 받은 패킷을
    파일로 흘려보내는 구조라 여기서는 쓸 수 없다 (쓰기 스레드가 큐를
    비워 버려서 페이로드가 남지 않는다). 소켓 설정은 그쪽과 같다.

    회전 경계는 방위각이 되돌아가는 지점이다. 패킷 안의 첫 블록 방위각만
    보면 되므로 디코딩 없이 2 바이트만 읽는다.
    """

    # 되돌아감 판정 문턱(0.01도 단위). 한 패킷은 10 Hz 에서 약 4.3도
    # 진행하므로, 180도를 문턱으로 두면 패킷 몇 개가 빠져도 오판하지 않는다.
    WRAP_THRESHOLD = 18000
    # 안전장치: 회전 경계를 못 찾아도 이 수를 넘으면 끊어서 내보낸다.
    # 10 Hz 단일반사에서 한 회전은 약 75 패킷이다.
    MAX_PACKETS = 400

    def __init__(self, on_revolution, expect_src=None):
        self.on_revolution = on_revolution
        self.expect_src = expect_src
        self.last_pps_state = None
        self.stats = {"recv": 0, "foreign": 0, "short": 0, "revolutions": 0,
                      "decode_error": 0, "dropped": 0}
        self._socks = []
        self._threads = []
        self._stop = threading.Event()

    def open(self):
        for port, fn in ((DATA_PORT, self._recv_data),
                         (POSITION_PORT, self._recv_position)):
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            try:
                s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 8 << 20)
            except OSError:
                pass
            try:
                s.bind(("", port))
            except OSError as e:
                self.close()
                raise RuntimeError(
                    f"UDP {port} 를 열 수 없습니다: {e}\n"
                    f"  다른 프로그램이 쓰고 있을 수 있습니다 "
                    f"(record.py, VeloView, 이전 실행).\n"
                    f"  확인:  ss -ulpn 'sport = :{port}'") from e
            s.settimeout(0.5)
            self._socks.append(s)
            t = threading.Thread(target=fn, args=(s,), daemon=True)
            t.start()
            self._threads.append(t)
        return self

    # ------------------------------------------------------------ 데이터 포트
    def _recv_data(self, sock):
        payloads, times = [], []
        prev_az = None
        while not self._stop.is_set():
            try:
                p, src = sock.recvfrom(2048)
            except socket.timeout:
                continue
            except OSError:
                if self._stop.is_set():
                    return
                time.sleep(0.01)
                continue
            now = time.time()
            if self.expect_src and src[0] != self.expect_src:
                self.stats["foreign"] += 1
                continue
            if len(p) != PACKET_BYTES:
                self.stats["short"] += 1
                continue
            self.stats["recv"] += 1

            az = struct.unpack_from("<H", p, 2)[0]
            if (prev_az is not None and az < prev_az - self.WRAP_THRESHOLD
                    and payloads):
                self._flush(payloads, times)
                payloads, times = [], []
            prev_az = az

            payloads.append(p)
            times.append(now)
            if len(payloads) >= self.MAX_PACKETS:
                self._flush(payloads, times)
                payloads, times = [], []
                prev_az = None

    def _flush(self, payloads, times):
        """한 회전을 디코딩해 콜백에 넘긴다.

        디코딩을 이 스레드에서 하는 이유: 한 회전 75 패킷을 푸는 데 몇
        밀리초면 되고, 커널 수신 버퍼가 8 MB(약 9초치)라 그 사이 패킷이
        유실되지 않는다. 스레드를 하나 더 두는 복잡함보다 낫다.
        """
        try:
            dec = vlp16.decode(b"".join(payloads),
                               host_times=np.asarray(times, dtype=np.float64),
                               n_packets=len(payloads))
        except NotImplementedError as e:
            # Dual return 모드. 설정을 바꿔야 한다 — 매 회전 찍지 않는다.
            if self.stats["decode_error"] == 0:
                print(f"\n[실패] 라이다 패킷을 풀 수 없습니다: {e}")
            self.stats["decode_error"] += 1
            return
        except (ValueError, IndexError) as e:
            self.stats["decode_error"] += 1
            if self.stats["decode_error"] == 1:
                print(f"\n[주의] 라이다 디코딩 오류: {e}")
            return
        self.stats["revolutions"] += 1
        self.on_revolution(dec, times[0])

    # ------------------------------------------------------------ 위치 포트
    def _recv_position(self, sock):
        while not self._stop.is_set():
            try:
                p, src = sock.recvfrom(2048)
            except socket.timeout:
                continue
            except OSError:
                if self._stop.is_set():
                    return
                time.sleep(0.01)
                continue
            if self.expect_src and src[0] != self.expect_src:
                continue
            if len(p) >= 512:
                self.last_pps_state = p[202]

    def close(self):
        self._stop.set()
        for s in self._socks:
            try:
                s.close()
            except OSError:
                pass
        self._socks = []
        for t in self._threads:
            t.join(timeout=1.0)
        self._threads = []


# ===========================================================================
#  메시지 만들기
# ===========================================================================
#  x,y,z,intensity 는 float32, ring 은 uint16, time 은 회전 시작 기준 초.
#  velodyne_pointcloud 가 내는 필드 구성과 같게 맞췄다. ring 뒤에 2 바이트를
#  비워 time 을 4 바이트 경계에 둔다 (한 점 24 B).
_CLOUD_DT = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"),
                      ("intensity", "<f4"), ("ring", "<u2"),
                      ("_pad", "<u2"), ("time", "<f4")])

_CLOUD_FIELDS = [
    PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
    PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
    PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
    PointField(name="intensity", offset=12, datatype=PointField.FLOAT32, count=1),
    PointField(name="ring", offset=16, datatype=PointField.UINT16, count=1),
    PointField(name="time", offset=20, datatype=PointField.FLOAT32, count=1),
]


def ros_time(unix_s):
    t = RosTime()
    t.sec = int(unix_s)
    t.nanosec = int(round((unix_s - t.sec) * 1e9))
    if t.nanosec >= 1_000_000_000:          # 반올림이 1초를 넘긴 경우
        t.sec += 1
        t.nanosec -= 1_000_000_000
    return t


def _u8(buf):
    """uint8[] 필드에 넣을 값. 반드시 array.array('B') 로 넘긴다.

    bytes 를 그대로 대입하면 rclpy 가 원소를 하나씩 파이썬으로 검사한다
    (int 인지, 0~255 인지). 450 kB 이미지 한 장에 35 ms, array 로 넘기면
    0.03 ms 다 (2026-12-01 실측). 그 검사는 GIL 을 쥐고 돌기 때문에
    네 대 + 2x2 합성 + 포인트클라우드를 합치면 1초에 3초어치가 넘어,
    화면이 몇 초씩 밀리고 라이다 수신 스레드까지 굶어 패킷을 흘렸다.
    """
    return array.array("B", buf)


def image_msg(bgr, stamp_s, frame_id):
    m = Image()
    m.header.stamp = ros_time(stamp_s)
    m.header.frame_id = frame_id
    m.height, m.width = bgr.shape[:2]
    m.encoding = "bgr8"
    m.is_bigendian = 0
    m.step = int(bgr.shape[1]) * 3
    m.data = _u8(bgr.tobytes())
    return m


def cloud_msg(dec, stamp_s, frame_id):
    n = len(dec.xyz)
    rec = np.zeros(n, dtype=_CLOUD_DT)
    rec["x"] = dec.xyz[:, 0]
    rec["y"] = dec.xyz[:, 1]
    rec["z"] = dec.xyz[:, 2]
    rec["intensity"] = dec.intensity
    rec["ring"] = dec.ring
    rec["time"] = dec.time

    m = PointCloud2()
    m.header.stamp = ros_time(stamp_s)
    m.header.frame_id = frame_id
    m.height = 1
    m.width = n
    m.fields = _CLOUD_FIELDS
    m.is_bigendian = False
    m.point_step = _CLOUD_DT.itemsize
    m.row_step = m.point_step * n
    m.is_dense = True
    m.data = _u8(rec.tobytes())
    return m


def quat_from_matrix(R):
    """회전행렬 → 쿼터니언 (x, y, z, w). 대각합이 음수인 경우도 처리한다."""
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0.0:
        s = np.sqrt(tr + 1.0) * 2.0
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    return float(x), float(y), float(z), float(w)


def load_extrinsic(slot):
    """calib/extrinsics/CAM<N>_*_extrinsic.json → velodyne 에서 본 camN_optical.

    파일은 라이다→카메라 방향으로 적혀 있다 (p_cam = R p_lidar + t, 카메라는
    광학 관례 x 우 · y 하 · z 전방). TF 는 반대 방향(부모 velodyne 안에서의
    카메라 자세)이 필요하므로 뒤집는다.

        R_tf = R^T        t_tf = -R^T t

    파일이 없거나 형식이 다르면 None 을 돌려주고, 부르는 쪽이 방위각 표로
    임시 자세를 만든다.
    """
    pat = os.path.join(_ROOT, "calib", "extrinsics",
                       f"CAM{slot}_*_extrinsic.json")
    cands = sorted(glob.glob(pat))
    if not cands:
        return None
    path = cands[0]
    try:
        with open(path, "r", encoding="utf-8") as f:
            d = json.load(f)
        R = np.asarray(d["R_lidar_to_cam"], dtype=np.float64).reshape(3, 3)
        t = np.asarray(d["t_lidar_to_cam"], dtype=np.float64).reshape(3)
    except (OSError, ValueError, KeyError, TypeError) as e:
        print(f"[주의] {os.path.basename(path)} 을 읽지 못해 방위각 표를 "
              f"씁니다: {e}")
        return None
    return R.T, -(R.T @ t), os.path.basename(path)


def load_camera_info(serial, width, height, scale, frame_id):
    """calib/intrinsics/<시리얼>.yaml 을 CameraInfo 로. 없으면 None.

    이미지를 줄여서 내므로 K 도 같은 비율로 줄인다. 왜곡계수는 비율과
    무관하므로 그대로 둔다.
    """
    path = os.path.join(_ROOT, "calib", "intrinsics", f"{serial}.yaml")
    if not os.path.exists(path):
        return None
    fs = cv2.FileStorage(path, cv2.FILE_STORAGE_READ)
    try:
        K = fs.getNode("camera_matrix").mat()
        D = fs.getNode("distortion_coefficients").mat()
    finally:
        fs.release()
    if K is None:
        return None
    K = np.asarray(K, dtype=np.float64).copy()
    K[:2, :] *= scale

    info = CameraInfo()
    info.header.frame_id = frame_id
    info.width = int(width)
    info.height = int(height)
    info.distortion_model = "plumb_bob"
    info.d = [float(v) for v in np.asarray(D).ravel()] if D is not None else []
    info.k = [float(v) for v in K.ravel()]
    info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    info.p = [K[0, 0], 0.0, K[0, 2], 0.0,
              0.0, K[1, 1], K[1, 2], 0.0,
              0.0, 0.0, 1.0, 0.0]
    return info


# ===========================================================================
#  노드
# ===========================================================================
class LiveNode(Node):
    """카메라 프레임과 라이다 회전을 토픽으로 내보낸다.

    퍼블리시는 전부 타이머(= executor 스레드) 안에서 한다. 디모자이크처럼
    무거운 일은 변환 스레드가 미리 해서 큐에 넣는다. 수집 쪽(sync_cam)이
    콜백에서 디스크를 건드리지 않는 것과 같은 이유다 — 변환이 밀리면
    카메라 수신 큐가 차고, 그 유실은 FrameID 로만 드러난다.
    """

    LIDAR_FRAME = "velodyne"

    def __init__(self, cams, image_scale=0.25, boost=True, quad=True,
                 lidar=None):
        super().__init__("camsync_live")
        self.cams = cams
        self.scale = image_scale
        self.boost = boost
        self.want_quad = quad
        self.lidar = lidar

        qos = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                         history=QoSHistoryPolicy.KEEP_LAST, depth=1)

        self.slots = list(getattr(cams, "slots", [])) if cams else []
        self.pub_img, self.pub_info, self.info_msg = {}, {}, {}
        self.cam_by_slot = {}
        for cam in (cams.cams if cams else []):
            s = cam.slot
            self.cam_by_slot[s] = cam
            self.pub_img[s] = self.create_publisher(
                Image, f"/camsync/cam{s}/image_raw", qos)
            self.pub_info[s] = self.create_publisher(
                CameraInfo, f"/camsync/cam{s}/camera_info", qos)
            w = int(round((cam.width or 2048) * image_scale))
            h = int(round((cam.height or 1200) * image_scale))
            info = load_camera_info(cam.sn, w, h, image_scale,
                                    f"cam{s}_optical")
            self.info_msg[s] = info
            if info is None:
                self.get_logger().warning(
                    f"CAM{s}({cam.sn}): calib/intrinsics/{cam.sn}.yaml 이 없어 "
                    f"camera_info 를 내지 않습니다.")

        self.pub_quad = (self.create_publisher(Image, "/camsync/quad/image_raw",
                                               qos) if quad else None)
        self.pub_cloud = self.create_publisher(
            PointCloud2, "/camsync/velodyne_points", qos)

        # 변환 스레드 → 퍼블리시 타이머
        self.ready = queue.Queue(maxsize=40)
        self.cloud_q = queue.Queue(maxsize=8)
        self._small = {}                 # 슬롯 -> 축소 이미지 (quad 용)
        self._hi = {}                    # 슬롯 -> 채널별 밝기 기준 (보정용)
        self._counts = {"image": 0, "cloud": 0, "late": 0}
        self._last_fid = {}
        self._stop = threading.Event()

        self._tf = StaticTransformBroadcaster(self)
        self._tf.sendTransform(self._static_transforms())

        self._workers = []
        if cams:
            for _ in range(N_CONVERTERS):
                t = threading.Thread(target=self._convert_loop, daemon=True)
                t.start()
                self._workers.append(t)

        self.create_timer(0.005, self._publish_ready)
        if quad:
            self.create_timer(0.1, self._publish_quad)
        self.create_timer(2.0, self._report)
        self._t0 = time.time()

    # ---------------------------------------------------------------- TF
    def _static_transforms(self):
        """velodyne → camN_link → camN_optical.

        방위각은 라이다 기준, 위에서 볼 때 시계 방향이다 (rig.yaml 주석).
        ROS 는 반시계 방향이 양수이므로 yaw = -방위각 이다.
        camN_link 는 x 가 카메라 정면(ROS 본체 관례), camN_optical 은
        z 가 정면 (이미지 관례). 그 사이 회전은 고정값이다.

        평행이동은 0 이다 — calib/extrinsics 가 아직 없다. 방향만 맞다.
        """
        import sync_cam
        out = []
        now = self.get_clock().now().to_msg()

        # base_link → velodyne (항등). 카메라를 안 쓸 때도 velodyne 프레임이
        # TF 에 있어야 한다 — RViz 는 Fixed Frame 이 TF 에 없으면 아무것도
        # 그리지 않고 "Fixed Frame does not exist" 만 띄운다. 라이다만 보는
        # 경우에 TF 가 하나도 없으면 그 상태가 된다.
        base = TransformStamped()
        base.header.stamp = now
        base.header.frame_id = "base_link"
        base.child_frame_id = self.LIDAR_FRAME
        base.transform.rotation.w = 1.0
        out.append(base)
        for slot in sorted(self.cam_by_slot):
            ext = load_extrinsic(slot)
            if ext is not None:
                R, tvec, fname = ext
                x, y, z, w = quat_from_matrix(R)
                m = TransformStamped()
                m.header.stamp = now
                m.header.frame_id = self.LIDAR_FRAME
                m.child_frame_id = f"cam{slot}_optical"
                m.transform.translation.x = float(tvec[0])
                m.transform.translation.y = float(tvec[1])
                m.transform.translation.z = float(tvec[2])
                (m.transform.rotation.x, m.transform.rotation.y,
                 m.transform.rotation.z, m.transform.rotation.w) = x, y, z, w
                out.append(m)

                # 본체 프레임도 같이 둔다 (광학 → 본체 = 고정 회전의 역).
                b = TransformStamped()
                b.header.stamp = now
                b.header.frame_id = f"cam{slot}_optical"
                b.child_frame_id = f"cam{slot}_link"
                b.transform.rotation.x = 0.5
                b.transform.rotation.y = -0.5
                b.transform.rotation.z = 0.5
                b.transform.rotation.w = 0.5
                out.append(b)
                self.get_logger().info(
                    f"CAM{slot}: extrinsic {fname} 사용 "
                    f"(라이다 기준 {tvec[0]:+.3f}, {tvec[1]:+.3f}, "
                    f"{tvec[2]:+.3f} m)")
                continue

            az = sync_cam.camera_azimuth_deg(slot) or 0.0
            yaw = -np.deg2rad(az)
            t = TransformStamped()
            t.header.stamp = now
            t.header.frame_id = self.LIDAR_FRAME
            t.child_frame_id = f"cam{slot}_link"
            t.transform.rotation.z = float(np.sin(yaw / 2.0))
            t.transform.rotation.w = float(np.cos(yaw / 2.0))
            out.append(t)

            o = TransformStamped()
            o.header.stamp = now
            o.header.frame_id = f"cam{slot}_link"
            o.child_frame_id = f"cam{slot}_optical"
            # 본체(x 전방, y 좌, z 상) → 광학(z 전방, x 우, y 하)
            o.transform.rotation.x = -0.5
            o.transform.rotation.y = 0.5
            o.transform.rotation.z = -0.5
            o.transform.rotation.w = 0.5
            out.append(o)
            self.get_logger().warning(
                f"CAM{slot}: extrinsic 이 없어 방위각 {az:g}° 만 쓴 임시 "
                f"자세입니다 (위치는 라이다 원점).")
        return out

    # ------------------------------------------------------------ 카메라 변환
    def _convert_loop(self):
        """cams.queue 에서 원본 베이어를 꺼내 화면용 BGR 로 바꾼다."""
        q = self.cams.queue
        while not self._stop.is_set():
            try:
                idx, fid, cam_ts, recv, arr = q.get(timeout=0.2)
            except queue.Empty:
                continue
            slot = (self.slots[idx] if idx < len(self.slots) else idx + 1)
            cam = self.cam_by_slot.get(slot)
            try:
                bgr = self._to_display(arr, cam)
            except cv2.error as e:
                self.get_logger().warning(f"CAM{slot} 변환 실패: {e}")
                continue

            # 노출 중앙 시각. 호스트 도착에서 전송 시간과 노출 절반을 뺀다.
            # MCU 로그 없이 얻을 수 있는 최선이고 보기용으로는 충분하다
            # (정밀한 시각은 timebase.py 가 EXP 줄로 따로 구한다).
            exp_s = (cam.exposure_us or 0.0) / 1e6 if cam else 0.0
            stamp = recv - CAM_TRANSFER_S - exp_s / 2.0

            msg = image_msg(bgr, stamp, f"cam{slot}_optical")
            try:
                self.ready.put_nowait((slot, fid, stamp, msg, bgr))
            except queue.Full:
                self._counts["late"] += 1

    def _to_display(self, arr, cam):
        """원본 베이어(12 bit uint16) → 화면용 8 bit BGR.

        순서가 중요하다. 디모자이크는 반드시 원본 해상도에서 해야 한다
        (모자이크를 먼저 줄이면 색이 섞인다). 밝기 보정은 줄인 뒤에 하면
        퍼센타일 계산이 훨씬 싸고 결과는 거의 같다.
        """
        code = bayer_code(cam.pixel_format if cam else None)
        if arr.ndim == 2:
            img = (cv2.cvtColor(arr, code) if code
                   else cv2.cvtColor(arr, cv2.COLOR_GRAY2BGR))
        else:
            img = arr

        if self.scale != 1.0:
            h = max(1, int(round(img.shape[0] * self.scale)))
            w = max(1, int(round(img.shape[1] * self.scale)))
            img = cv2.resize(img, (w, h), interpolation=cv2.INTER_AREA)

        if self.boost:
            # 상위 0.5% 를 흰색으로 잡고 감마로 어두운 쪽을 끌어올린다.
            # 퍼센타일은 채널마다 따로 낸다 — 셋을 묶으면 화면이 초록으로
            # 뜬다 (베이어는 초록 화소가 두 배다).
            #
            # 화소 전체에 float 연산을 돌리면 안 된다. numpy 는 GIL 을 쥔 채
            # 돌기 때문에 변환 스레드 네 개가 라이다 수신 스레드와 퍼블리시
            # 타이머를 굶긴다 (2026-12-01 실측: 네 대를 켜면 대당 5.3 Hz,
            # 라이다 4 회전/s 로 떨어지고 화면이 몇 초씩 밀렸다). 그래서
            #   - 퍼센타일은 3 화소마다 하나씩 솎아 낸 것으로 구하고
            #   - 감마는 4096 칸짜리 표를 만들어 화소는 표만 찾게 한다.
            # 표를 8 비트로 줄인 뒤에 만들면 안 된다. 어두운 쪽 계조가
            # 감마를 걸기 전에 뭉개진다 (이 리그의 화면은 대부분 어둡다).
            slot = cam.slot if cam else 0
            hi = np.maximum(np.percentile(img[::3, ::3], 99.5, axis=(0, 1)),
                            1.0)
            prev = self._hi.get(slot)
            if prev is not None:
                # 프레임마다 기준이 튀면 화면이 깜빡인다. 앞 값과 섞는다.
                hi = 0.8 * prev + 0.2 * hi
            self._hi[slot] = hi
            idx = np.arange(4096, dtype=np.float32)
            lut = (np.power(np.clip(idx[None, :] / hi[:, None], 0.0, 1.0),
                            0.55) * 255.0).astype(np.uint8)      # (3, 4096)
            out = np.empty(img.shape, np.uint8)
            for c in range(3):
                np.take(lut[c], img[..., c], mode="clip", out=out[..., c])
            return out
        if img.dtype != np.uint8:
            return cv2.convertScaleAbs(img, alpha=255.0 / 4095.0)
        return img

    # --------------------------------------------------------- 라이다 콜백
    def on_revolution(self, dec, first_host_ts):
        """LiveLidar 수신 스레드가 부른다. 여기서는 큐에만 넣는다."""
        if len(dec) == 0:
            return
        try:
            self.cloud_q.put_nowait((dec, first_host_ts))
        except queue.Full:
            self._counts["late"] += 1

    # ------------------------------------------------------------ 퍼블리시
    def _publish_ready(self):
        published = 0
        while published < 8:
            try:
                slot, fid, stamp, msg, bgr = self.ready.get_nowait()
            except queue.Empty:
                break
            # 보는 쪽이 없는 토픽은 내지 않는다. 한 장이 0.46 MB 라 네 대를
            # 10 Hz 로 다 내면 18 MB/s 가 DDS 로 나간다. 기본 화면은 2x2
            # 한 장만 보므로 그 대역폭이 통째로 낭비였다.
            if self.pub_img[slot].get_subscription_count() > 0:
                self.pub_img[slot].publish(msg)
            info = self.info_msg.get(slot)
            if info is not None and \
                    self.pub_info[slot].get_subscription_count() > 0:
                info.header.stamp = msg.header.stamp
                self.pub_info[slot].publish(info)
            self._small[slot] = bgr
            self._last_fid[slot] = fid
            self._counts["image"] += 1
            published += 1

        while True:
            try:
                dec, ts = self.cloud_q.get_nowait()
            except queue.Empty:
                break
            if self.pub_cloud.get_subscription_count() > 0:
                self.pub_cloud.publish(cloud_msg(dec, ts, self.LIDAR_FRAME))
            self._counts["cloud"] += 1

    def _publish_quad(self):
        """네 대를 2x2 로 붙여 하나의 토픽으로 낸다.

        RViz 의 Image 디스플레이는 창마다 하나씩 뜨므로, 네 개를 켜면
        창 배치가 설정 파일 하나로는 정해지지 않는다. 2x2 한 장이면
        배치가 항상 같고, 개별 토픽도 그대로 남아 있다.
        """
        if not self._small or self.pub_quad.get_subscription_count() == 0:
            return
        tiles = []
        for slot in sorted(self.cam_by_slot):
            img = self._small.get(slot)
            if img is None:
                ref = next(iter(self._small.values()))
                img = np.zeros_like(ref)
                label = f"CAM{slot} (no frame)"
            else:
                img = img.copy()
                label = f"CAM{slot} {_position(slot)}"
            cv2.rectangle(img, (0, 0), (img.shape[1], 22), (0, 0, 0), -1)
            cv2.putText(img, label, (6, 16), cv2.FONT_HERSHEY_SIMPLEX,
                        0.45, (80, 230, 140), 1)
            tiles.append(img)

        shape = tiles[0].shape
        tiles = [t if t.shape == shape
                 else cv2.resize(t, (shape[1], shape[0])) for t in tiles]
        while len(tiles) < 4:
            tiles.append(np.zeros(shape, np.uint8))
        grid = np.vstack([np.hstack(tiles[0:2]), np.hstack(tiles[2:4])])
        self.pub_quad.publish(image_msg(grid, time.time(), self.LIDAR_FRAME))

    # ---------------------------------------------------------------- 상태
    def _report(self):
        el = max(time.time() - self._t0, 1e-6)
        pps = None
        if self.lidar is not None:
            pps = vlp16.PPS_STATES.get(self.lidar.last_pps_state, "?")
        ids = " ".join(f"CAM{s}:{self._last_fid.get(s, 0)}"
                       for s in sorted(self.cam_by_slot))
        print(f"\r  {el:6.1f}s  이미지 {self._counts['image'] / el:4.1f}/s "
              f"회전 {self._counts['cloud'] / el:4.1f}/s  "
              f"PPS {pps}  {ids}  밀림 {self._counts['late']}   ",
              end="", flush=True)

    def shutdown(self):
        self._stop.set()
        for t in self._workers:
            t.join(timeout=1.0)


def _position(slot):
    """방위각으로 사람이 읽을 이름을 만든다 (별도 표를 두지 않는다)."""
    import sync_cam
    az = sync_cam.camera_azimuth_deg(slot)
    if az is None:
        return ""
    return {0: "front", 90: "right", 180: "rear", 270: "left"}.get(
        int(round(az)) % 360, f"{az:g}deg")


# ===========================================================================
#  준비 과정
# ===========================================================================
def check_condition(path, allow_nonzero):
    """조건 파일을 읽고 '방위각 지연 0' 인지 확인한다."""
    import condition as condition_mod
    try:
        cond = condition_mod.load(path)
    except (OSError, condition_mod.ConditionError) as e:
        print(f"[실패] 조건 파일: {e}")
        return None
    if cond["mode"] != "trigger":
        print(f"[실패] 조건 {cond['id']} 는 mode: {cond['mode']} 입니다. "
              f"이 뷰어는 트리거 모드만 봅니다.")
        return None

    delays = cond["trigger_delay_us"] or {}
    nonzero = {f"CAM{s}": v for s, v in sorted(delays.items()) if v}
    if nonzero and not allow_nonzero:
        print(f"[실패] 조건 {cond['id']} 의 지연이 0 이 아닙니다: {nonzero}")
        print( "       '방위각 지연 0' 으로 보려면 조건 ③ 을 쓰세요:")
        print(f"         --condition {os.path.relpath(DEFAULT_CONDITION, os.getcwd())}")
        print( "       그래도 이 조건으로 보려면 --allow-nonzero-delay")
        return None
    if nonzero:
        print(f"[주의] 지연이 0 이 아닙니다: {nonzero} (--allow-nonzero-delay)")

    off = cond["phaselock_offset_deg"]
    print(f"조건 {cond['id']}  ({cond['file']}, sha256 {cond['sha256'][:12]})")
    print(f"  노출 {cond['exposure_us'] / 1000:g} ms · "
          f"지연 {'모두 0' if not nonzero else nonzero} · "
          f"Phase Lock offset {'건드리지 않음' if off is None else f'{off:g}°'}")
    return cond


def write_rviz_config(path, slots):
    """RViz 설정을 만든다. 이미 있으면 건드리지 않는다 (사람이 고쳐 쓰므로)."""
    if os.path.exists(path):
        return path

    def topic(t, depth=5):
        return (f"      Topic:\n"
                f"        Depth: {depth}\n"
                f"        Durability Policy: Volatile\n"
                f"        History Policy: Keep Last\n"
                f"        Reliability Policy: Best Effort\n"
                f"        Value: {t}\n")

    parts = ["""Panels:
  - Class: rviz_common/Displays
    Name: Displays
    Property Tree Widget:
      Expanded: ~
      Splitter Ratio: 0.5
  - Class: rviz_common/Views
    Name: Views
Visualization Manager:
  Class: ""
  Name: root
  Displays:
    - Class: rviz_default_plugins/Grid
      Alpha: 0.4
      Cell Size: 1
      Color: 120; 120; 120
      Enabled: true
      Line Style:
        Line Width: 0.03
        Value: Lines
      Name: Grid
      Normal Cell Count: 0
      Offset:
        X: 0
        Y: 0
        Z: 0
      Plane: XY
      Plane Cell Count: 40
      Reference Frame: velodyne
      Value: true
    - Class: rviz_default_plugins/PointCloud2
      Alpha: 1
      Autocompute Intensity Bounds: true
      Autocompute Value Bounds:
        Max Value: 10
        Min Value: -10
        Value: true
      Axis: Z
      Channel Name: intensity
      Color: 255; 255; 255
      Color Transformer: Intensity
      Decay Time: 0
      Enabled: true
      Invert Rainbow: false
      Max Color: 255; 255; 255
      Max Intensity: 255
      Min Color: 0; 0; 0
      Min Intensity: 0
      Name: velodyne_points
      Position Transformer: XYZ
      Selectable: true
      Size (Pixels): 3
      Size (m): 0.03
      Style: Flat Squares
"""]
    parts.append(topic("/camsync/velodyne_points"))
    parts.append("""      Use Fixed Frame: true
      Use rainbow: true
      Value: true
    - Class: rviz_default_plugins/TF
      Enabled: true
      Frame Timeout: 15
      Frames:
        All Enabled: true
      Marker Scale: 1
      Name: TF
      Show Arrows: true
      Show Axes: true
      Show Names: true
      Update Interval: 0
      Value: true
    - Class: rviz_default_plugins/Image
      Enabled: true
      Max Value: 1
      Median window: 5
      Min Value: 0
      Name: CAM 1-4 (quad)
      Normalize Range: true
""")
    parts.append(topic("/camsync/quad/image_raw"))
    parts.append("      Value: true\n")

    # 개별 카메라는 꺼 둔 채로 넣어 둔다. 창 배치가 설정 하나로는 정해지지
    # 않으므로 기본은 2x2 한 장이고, 필요하면 여기서 켠다.
    for s in slots:
        parts.append(f"""    - Class: rviz_default_plugins/Image
      Enabled: false
      Max Value: 1
      Median window: 5
      Min Value: 0
      Name: CAM{s} {_position(s)}
      Normalize Range: true
""")
        parts.append(topic(f"/camsync/cam{s}/image_raw"))
        parts.append("      Value: false\n")

    parts.append("""  Enabled: true
  Global Options:
    Background Color: 25; 25; 30
    Fixed Frame: velodyne
    Frame Rate: 30
  Name: root
  Tools:
    - Class: rviz_default_plugins/MoveCamera
    - Class: rviz_default_plugins/Select
    - Class: rviz_default_plugins/Measure
      Line color: 128; 128; 0
  Transformation:
    Current:
      Class: rviz_default_plugins/TF
  Value: true
  Views:
    Current:
      Class: rviz_default_plugins/Orbit
      Distance: 30
      Enable Stereo Rendering:
        Stereo Eye Separation: 0.06
        Stereo Focal Distance: 1
        Swap Stereo Eyes: false
        Value: false
      Focal Point:
        X: 0
        Y: 0
        Z: 0
      Focal Shape Fixed Size: true
      Focal Shape Size: 0.05
      Invert Z Axis: false
      Name: Current View
      Near Clip Distance: 0.01
      Pitch: 0.6
      Target Frame: velodyne
      Value: Orbit (rviz)
      Yaw: 3.14
    Saved: ~
Window Geometry:
  Displays:
    collapsed: false
  Height: 1000
  Hide Left Dock: false
  Hide Right Dock: true
  Width: 1600
  X: 60
  Y: 60
""")
    with open(path, "w", encoding="utf-8") as f:
        f.write("".join(parts))
    print(f"RViz 설정을 새로 만들었습니다: {path}")
    return path


# ===========================================================================
#  화면 녹화 — RViz 창을 mp4 로
# ===========================================================================
def find_rviz_window():
    """RViz 창의 (x, y, w, h). 못 찾으면 None.

    xwininfo -root -tree 의 줄은 이렇게 생겼다:
        0x4a00007 "/.../live_rviz.rviz* - RViz": ("rviz2" "rviz2")  1600x1000+0+0  +60+97
    앞의 WxH 가 크기, 맨 뒤 +X+Y 가 화면 기준 위치다. Qt 가 같은 이름으로
    1x1 짜리 보조 창을 만들기도 하므로 가장 큰 것을 고른다.
    """
    try:
        out = subprocess.run(["xwininfo", "-root", "-tree"], env=_ENV_BEFORE_CV2,
                             capture_output=True, text=True, timeout=5).stdout
    except (OSError, subprocess.SubprocessError):
        return None
    best = None
    for line in out.splitlines():
        m = re.search(r'"[^"]*RViz\*?":.*?(\d+)x(\d+)[+-]\d+[+-]\d+'
                      r'\s+([+-]\d+)([+-]\d+)\s*$', line)
        if not m:
            continue
        w, h, x, y = (int(v) for v in m.groups())
        if best is None or w * h > best[2] * best[3]:
            best = (x, y, w, h)
    return best


def screen_size():
    try:
        out = subprocess.run(["xwininfo", "-root"], env=_ENV_BEFORE_CV2,
                             capture_output=True, text=True, timeout=5).stdout
        w = int(re.search(r"Width:\s*(\d+)", out).group(1))
        h = int(re.search(r"Height:\s*(\d+)", out).group(1))
        return w, h
    except (OSError, subprocess.SubprocessError, AttributeError):
        return None


def start_screen_record(path, seconds, fps=15):
    """ffmpeg(x11grab) 로 RViz 창을 seconds 초 녹화한다. Popen 을 돌려준다.

    창을 못 찾으면 화면 전체를 찍는다. 창이 화면 밖으로 걸쳐 있으면
    x11grab 이 거부하므로 화면 안으로 잘라 넣고, H.264(yuv420p)는 가로
    세로가 짝수여야 해서 홀수면 한 줄 줄인다.

    녹화 중에 창을 옮기거나 다른 창으로 가리면 그대로 찍힌다 — 화면의
    그 자리를 찍는 것이지 창 내용을 따로 받아 오는 것이 아니다.
    """
    scr = screen_size()
    win = find_rviz_window()
    if win is None:
        if scr is None:
            print("[주의] 화면 크기를 알 수 없어 녹화하지 못합니다.")
            return None
        x, y, w, h = 0, 0, scr[0], scr[1]
        print("[주의] RViz 창을 찾지 못해 화면 전체를 녹화합니다.")
    else:
        x, y, w, h = win
        if scr is not None:
            x0, y0 = max(x, 0), max(y, 0)
            w = min(x + w, scr[0]) - x0
            h = min(y + h, scr[1]) - y0
            x, y = x0, y0
    w -= w % 2
    h -= h % 2
    if w < 16 or h < 16:
        print("[주의] 녹화할 영역이 너무 작습니다.")
        return None

    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    display = _ENV_BEFORE_CV2.get("DISPLAY", ":0")
    cmd = ["ffmpeg", "-y", "-loglevel", "error",
           "-f", "x11grab", "-framerate", str(fps),
           "-video_size", f"{w}x{h}", "-i", f"{display}+{x},{y}",
           "-t", f"{seconds:g}",
           "-c:v", "libx264", "-preset", "veryfast", "-crf", "23",
           "-pix_fmt", "yuv420p", path]
    try:
        proc = subprocess.Popen(cmd, env=_ENV_BEFORE_CV2,
                                stdin=subprocess.DEVNULL)
    except FileNotFoundError:
        print("[주의] ffmpeg 가 없어 녹화하지 못합니다.")
        return None
    print(f"\n녹화 시작: {w}x{h} @ {fps} fps, {seconds:g}초 → {path}")
    return proc


# ===========================================================================
#  main
# ===========================================================================
def main():
    ap = argparse.ArgumentParser(
        description="카메라 4대 + 라이다 1대 실시간 보기 (방위각 지연 0)",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    ap.add_argument("--condition", default=DEFAULT_CONDITION, metavar="YAML",
                    help="조건 파일. 기본은 조건 ③ (지연 0)")
    ap.add_argument("--allow-nonzero-delay", action="store_true",
                    help="지연이 0 이 아닌 조건도 허용한다")
    ap.add_argument("--lidar-ip", default=LIDAR_IP,
                    help="라이다 IP ('any' 면 송신지를 가리지 않는다)")
    ap.add_argument("--port", default=None, help="MCU 시리얼 포트")
    ap.add_argument("--image-scale", type=float, default=0.25,
                    help="이미지 축소 비율 (1.0 = 원본 2048x1200)")
    ap.add_argument("--no-boost", action="store_true",
                    help="밝기 보정 없이 raw 그대로 (어둡게 보인다)")
    ap.add_argument("--no-quad", action="store_true",
                    help="2x2 합성 토픽을 내지 않는다")
    ap.add_argument("--no-cams", action="store_true", help="라이다만 본다")
    ap.add_argument("--no-lidar", action="store_true", help="카메라만 본다")
    ap.add_argument("--no-rviz", action="store_true",
                    help="RViz 를 띄우지 않고 토픽만 낸다")
    ap.add_argument("--no-phaselock", action="store_true",
                    help="라이다 Phase Lock 을 건드리지 않는다")
    ap.add_argument("--rviz-config", default=DEFAULT_RVIZ)
    ap.add_argument("--duration", type=float, default=0.0,
                    help="이 초가 지나면 스스로 끝낸다 (0 = Ctrl+C 까지)")
    ap.add_argument("--record", type=float, default=0.0, metavar="초",
                    help="RViz 창을 이 시간만큼 mp4 로 녹화하고, 끝나면 RViz 와 "
                         "함께 스스로 종료한다 (0 = 녹화 안 함)")
    ap.add_argument("--record-out", default=None, metavar="MP4",
                    help="녹화 파일. 기본은 sessions/live_video/live_<시각>.mp4")
    ap.add_argument("--record-warmup", type=float, default=10.0, metavar="초",
                    help="RViz 를 띄운 뒤 녹화를 시작하기까지 기다리는 시간 "
                         "(창이 뜨고 토픽이 붙을 때까지)")
    args = ap.parse_args()
    if args.record > 0 and args.no_rviz:
        print("[실패] --record 는 RViz 창을 찍습니다. --no-rviz 와 함께 쓸 수 "
              "없습니다.")
        return 1
    if args.record > 0 and not args.record_out:
        args.record_out = os.path.join(
            _ROOT, "sessions", "live_video",
            time.strftime("live_%Y%m%d_%H%M%S.mp4"))

    import record            # 라이다 점검·MCU 찾기를 그대로 쓴다

    cond = check_condition(args.condition, args.allow_nonzero_delay)
    if cond is None:
        return 1
    print()

    # ------------------------------------------------------------ 라이다 점검
    lidar = None
    if not args.no_lidar:
        info = record.lidar_preflight()
        if not record.print_lidar_preflight(info):
            return 1
        print()

    # ------------------------------------------------- 라이다 Phase Lock
    ip = LIDAR_IP if args.lidar_ip == "any" else args.lidar_ip
    want_off = cond["phaselock_offset_deg"]
    if not args.no_lidar and not args.no_phaselock and want_off is not None:
        import lidar_config
        state, msg = lidar_config.ensure_phaselock(ip, want_off, save=False)
        if state == "failed":
            print(f"[실패] Phase Lock offset 을 {want_off:g}° 로 맞추지 "
                  f"못했습니다 ({msg}).")
            return 1
        print(f"라이다 Phase Lock  {msg}")
        if state == "changed":
            print("  조건값으로 바꿨습니다 (플래시 저장 안 함). 위상이 자리 "
                  "잡는 데 1분쯤 걸립니다 — 그 전 회전은 시각이 덜 정확합니다.")
        print()

    node = mcu = cams_ctx = cams = rviz = rec = None
    rec_tried = False
    rviz_started = 0.0
    exit_code = 0
    try:
        # ------------------------------------------------------- 라이다 수신
        if not args.no_lidar:
            lidar = LiveLidar(on_revolution=lambda *a: None,
                              expect_src=None if args.lidar_ip == "any" else ip)
            lidar.open()

        # ----------------------------------------------------------- 카메라
        slots, sns = [], []
        if not args.no_cams:
            import sync_cam
            import collect
            import gxipy as gx
            dm = gx.DeviceManager()
            _, dev_list = dm.update_device_list()
            found = {d.get("sn") for d in dev_list}
            del dm
            for i, sn in enumerate(sync_cam.CAMERA_SNS):
                if sn in found:
                    slots.append(i + 1)
                    sns.append(sn)
            if not sns:
                print("[실패] CAMERA_SNS 중 연결된 카메라가 없습니다.")
                print(f"       연결된 sn: {sorted(found)}")
                print( "       tools/list_cams.py 로 확인하세요.")
                return 1
            missing = [sn for sn in sync_cam.CAMERA_SNS if sn not in found]
            if missing:
                print(f"[주의] 연결 안 된 카메라 {len(missing)} 대를 "
                      f"건너뜁니다: {missing}")
            print("사용할 카메라: " +
                  ", ".join(f"CAM{s}({sn})" for s, sn in zip(slots, sns)))
            print()

            # 카메라를 MCU 보다 먼저 연다. 이 도구가 이미 돌고 있는데 한 번
            # 더 실행하면 카메라 열기에서 "The device has been open" 으로
            # 죽는데, 그 전에 MCU 포트를 열어 버리면 ESP32 가 리셋되어 먼저
            # 돌던 쪽의 FSYNC 까지 끊긴다 (2026-12-01 에 실제로 그랬다).
            cams_ctx = sync_cam.CameraArray(
                sns=sns, exposure_us=cond["exposure_us"],
                gain_db=(cond["gain_db"] if cond["gain_db"] is not None
                         else sync_cam.DEFAULT_GAIN_DB),
                trigger_delays_us=cond["trigger_delay_us"])
            cams = cams_ctx.__enter__()

            # ------------------------------------------------------- MCU
            # 트리거 모드라서 FSYNC 가 없으면 카메라는 한 장도 찍지 않는다.
            port = args.port or record.find_mcu_port()
            if port is None:
                print("[실패] ESP32 를 찾지 못했습니다 (FSYNC 가 없으면 "
                      "카메라가 찍지 않습니다).")
                print("  ls /dev/ttyACM*  ·  lsusb -d 303a:")
                print("  라이다만 보려면:  --no-cams")
                return 1
            print(f"MCU 포트: {port}")
            mcu = collect.McuLink(port)
            mcu.start_reader()
            if not mcu.wait_ready(10.0):
                mcu.send("")
                mcu.send("PING")
                if not mcu._ready.wait(5.0):
                    print("[실패] MCU READY 를 받지 못했습니다.")
                    return 1
            print("MCU READY")

            # 포트를 여느라 ESP32 가 리셋됐다. PPS 가 돌아올 때까지 기다린다.
            if lidar is not None:
                record.wait_pps_lock(lidar)
            print()

            collect.send_trigger_delays(mcu, cams)

        # ------------------------------------------------------------ 노드
        rclpy.init()
        node = LiveNode(cams, image_scale=args.image_scale,
                        boost=not args.no_boost, quad=not args.no_quad,
                        lidar=lidar)
        if lidar is not None:
            lidar.on_revolution = node.on_revolution

        if mcu is not None:
            mcu.send("GO")
            print("MCU GO — FSYNC 10 Hz 시작\n")

        # ------------------------------------------------------------ RViz
        if not args.no_rviz:
            # 꽂혀 있지 않은 카메라의 디스플레이도 넣어 둔다. 설정 파일은
            # 한 번만 만들어지므로, 지금 한 대만 꽂혀 있다고 해서 나중에
            # 네 대를 꽂았을 때 개별 토픽이 빠져 있으면 안 된다.
            cfg = write_rviz_config(args.rviz_config, [1, 2, 3, 4])
            try:
                rviz = subprocess.Popen(["rviz2", "-d", cfg],
                                        env=_ENV_BEFORE_CV2)
                rviz_started = time.time()
                print(f"RViz 실행 (설정 {cfg})")
            except FileNotFoundError:
                print("[주의] rviz2 를 찾지 못했습니다. 토픽만 냅니다.")
        print("토픽:  /camsync/quad/image_raw  /camsync/cam<N>/image_raw  "
              "/camsync/velodyne_points")
        print("Ctrl+C 로 끝냅니다.\n")

        t0 = time.time()
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            if args.duration and time.time() - t0 >= args.duration:
                break

            # 녹화: 창이 뜨고 토픽이 붙을 시간을 준 뒤에 시작한다.
            if (args.record > 0 and rviz is not None and not rec_tried
                    and time.time() - rviz_started >= args.record_warmup):
                rec_tried = True
                rec = start_screen_record(args.record_out, args.record)
                if rec is None:
                    exit_code = 1
                    break
            if rec is not None and rec.poll() is not None:
                ok = rec.returncode == 0 and os.path.exists(args.record_out)
                size = os.path.getsize(args.record_out) / 1e6 if ok else 0.0
                print(f"\n녹화 {'완료' if ok else '실패'}"
                      + (f": {args.record_out} ({size:.1f} MB)" if ok
                         else f" (ffmpeg 종료코드 {rec.returncode})")
                      + " — RViz 와 함께 끝냅니다.")
                if not ok:
                    exit_code = 1
                rec = None
                break
            if rviz is not None and rviz.poll() is not None:
                # 띄운 직후에 죽은 것은 사람이 창을 닫은 게 아니라 RViz 가
                # 시작하지 못한 것이다. 그 때문에 수집 쪽까지 끌고 내려가지
                # 않는다 — 토픽은 계속 내보내고 사람이 따로 띄울 수 있게 한다.
                if time.time() - rviz_started < 5.0:
                    print(f"\n[주의] RViz 가 시작하지 못했습니다 "
                          f"(종료코드 {rviz.returncode}). 위에 찍힌 Qt/Ogre "
                          f"메시지를 보세요. 토픽은 계속 냅니다.")
                    print(f"       따로 띄우려면:  rviz2 -d {cfg}")
                    rviz = None
                else:
                    print("\nRViz 창이 닫혔습니다 — 끝냅니다.")
                    break
    except KeyboardInterrupt:
        print("\n[중단]")
    except (RuntimeError, OSError, ValueError) as e:
        print(f"\n[실패] {e}")
        exit_code = 1
    finally:
        print()
        if node is not None:
            node.shutdown()
            if lidar is not None:
                print(f"라이다: 패킷 {lidar.stats['recv']}  "
                      f"회전 {lidar.stats['revolutions']}  "
                      f"디코딩오류 {lidar.stats['decode_error']}")
            node.destroy_node()
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass
        if rec is not None and rec.poll() is None:
            # 도중에 끝나는 경우. SIGINT 를 줘야 ffmpeg 가 mp4 를 마무리한다
            # (그냥 죽이면 moov 가 안 써져서 재생되지 않는 파일이 남는다).
            rec.send_signal(signal.SIGINT)
            try:
                rec.wait(timeout=10)
                print(f"녹화 중단 — 여기까지 저장: {args.record_out}")
            except subprocess.TimeoutExpired:
                rec.kill()
        if rviz is not None and rviz.poll() is None:
            rviz.terminate()
            try:
                rviz.wait(timeout=5)
            except subprocess.TimeoutExpired:
                rviz.kill()
        if cams_ctx is not None:
            if cams is not None:
                cams.print_stats()
            cams_ctx.__exit__(None, None, None)
        if mcu is not None:
            try:
                mcu.send("STOP")
            except Exception:
                pass
            mcu.close()
            print("MCU STOP")
        if lidar is not None:
            lidar.close()
    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
