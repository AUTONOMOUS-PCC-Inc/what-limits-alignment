"""조건 파일이 카메라 설정과 MCU 통보까지 그대로 전달되는지 검산한다.

카메라 SDK 와 시리얼 없이 돈다. gxipy 와 serial 은 가짜로 바꿔 끼우고,
카메라는 설정값을 받아 적기만 하는 가짜를 쓴다. 그래서 여기서 확인되는 것은
"코드가 어떤 값을 카메라에 쓰려 하는가" 까지다. 카메라가 그 값을 실제로
적용하는지는 수집 장비에서 봐야 한다.

    python tests/test_condition.py        (pytest 로도 돈다)
"""

import glob
import os
import sys
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "camsync"))

# --- 가짜 모듈: 실제 SDK / 시리얼을 불러오지 않게 한다 -----------------------
_gx = types.ModuleType("gxipy")
sys.modules["gxipy"] = _gx
_serial = types.ModuleType("serial")
_serial.tools = types.ModuleType("serial.tools")
_serial.tools.list_ports = types.ModuleType("serial.tools.list_ports")
sys.modules["serial"] = _serial
sys.modules["serial.tools"] = _serial.tools
sys.modules["serial.tools.list_ports"] = _serial.tools.list_ports

import condition  # noqa: E402
import sync_cam  # noqa: E402
import collect  # noqa: E402


class _Feature:
    def __init__(self, store, name):
        self.store, self.name = store, name

    def set(self, v):
        self.store[self.name] = v

    def get(self):
        return self.store.get(self.name, 0)

    def get_range(self):
        return {"min": 0.0, "max": 3_000_000.0}


class _Control:
    def __init__(self):
        self.values = {"Width": 1920, "Height": 1200}

    def _f(self, name):
        return _Feature(self.values, name)

    get_enum_feature = get_float_feature = get_int_feature = get_bool_feature = _f


class _Stream:
    def set_acquisition_buffer_number(self, n):
        pass


class _Device:
    def __init__(self):
        self.rc = _Control()
        self.data_stream = [_Stream()]

    def get_remote_device_feature_control(self):
        return self.rc

    def stream_off(self):
        pass

    def close_device(self):
        pass


class _Manager:
    def __init__(self):
        self.devices = {sn: _Device() for sn in sync_cam.CAMERA_SNS}

    def update_device_list(self):
        return len(self.devices), [{"sn": sn} for sn in self.devices]

    def open_device_by_sn(self, sn):
        return self.devices[sn]


class _Mcu:
    """받은 DLY 를 그대로 되돌려 주는 가짜 MCU."""

    def __init__(self, echo=True):
        self.sent, self.last_lines, self.echo = [], [], echo

    def send(self, line):
        self.sent.append(line)
        if self.echo and line.startswith("DLY,"):
            self.last_lines.append(line)


def _open(delays, exposure_us=8000.0):
    """가짜 카메라 4대를 조건의 지연으로 연다. (CameraArray, _Manager)"""
    mgr = _Manager()
    _gx.DeviceManager = lambda: mgr
    sync_cam.TriggerCamera.stream_on = lambda self: None      # 수신 스레드 없이
    arr = sync_cam.CameraArray(exposure_us=exposure_us, gain_db=0.0,
                               trigger_delays_us=delays)
    arr.__enter__()
    return arr, mgr


def _cond(name):
    return condition.load(os.path.join(ROOT, "conditions", name + ".yaml"))


# ---------------------------------------------------------------------------
def test_all_condition_files_load():
    files = sorted(glob.glob(os.path.join(ROOT, "conditions", "*.yaml")))
    assert len(files) == 7, files
    ids = [condition.load(f)["id"] for f in files]
    assert len(set(ids)) == len(ids), ids


def test_values_match_the_plan():
    c2, c3, c4 = _cond("e1_c2_azimuth_delay"), _cond("e1_c3_zero_delay"), \
        _cond("e1_c4_mid_exposure")
    # ② 방위각/360 × 100 ms. 슬롯 1~4 = 90°, 270°, 0°, 180°
    assert c2["trigger_delay_us"] == {1: 25000, 2: 75000, 3: 0, 4: 50000}
    for s in condition.SLOTS:
        assert c2["trigger_delay_us"][s] == sync_cam.trigger_delay_us(s)
    assert set(c3["trigger_delay_us"].values()) == {0.0}
    # ④ 는 ② 에서 노출 절반만큼 앞당긴다. 지연이 0 인 CAM3 은 그대로다.
    half = c4["exposure_us"] / 2
    for s in (1, 2, 4):
        assert c4["trigger_delay_us"][s] == c2["trigger_delay_us"][s] - half
    assert c4["trigger_delay_us"][3] == 0
    assert c4["trigger_delay_us"][2] == 71000 and c4["trigger_delay_us"][4] == 46000
    # ⑤ 는 노출만 다르다
    for name, exp in (("e1_c5_exp2ms", 2000), ("e1_c5_exp4ms", 4000)):
        c5 = _cond(name)
        assert c5["exposure_us"] == exp
        assert c5["trigger_delay_us"] == c2["trigger_delay_us"]
    # 트리거 조건은 모두 offset 0 (트리거가 빔 0° 통과에 나간다는 가정)
    for c in (c2, c3, c4):
        assert c["phaselock_offset_deg"] == 0.0
    assert _cond("e1_c1_freerun")["mode"] == "freerun"


def test_delays_reach_camera_and_mcu():
    for name in ("e1_c2_azimuth_delay", "e1_c3_zero_delay", "e1_c4_mid_exposure",
                 "e1_c5_exp2ms"):
        cond = _cond(name)
        arr, mgr = _open(cond["trigger_delay_us"], cond["exposure_us"])
        for slot, sn in enumerate(sync_cam.CAMERA_SNS, start=1):
            written = mgr.devices[sn].rc.values
            assert written["TriggerDelay"] == cond["trigger_delay_us"][slot], name
            assert written["ExposureTime"] == cond["exposure_us"], name
        meta = arr.meta()
        assert meta["trigger"]["delay_source"] == "condition"
        assert [c["trigger_delay_us"] for c in meta["cameras"]] == \
            [cond["trigger_delay_us"][s] for s in condition.SLOTS]
        # 카메라가 향한 방향은 지연과 무관하게 표의 값
        assert [c["azimuth_deg"] for c in meta["cameras"]] == \
            sync_cam.CAMERA_AZIMUTH_DEG

        mcu = _Mcu()
        assert collect.send_trigger_delays(mcu, arr) is True
        want = "DLY," + ",".join(str(int(cond["trigger_delay_us"][s]))
                                 for s in condition.SLOTS)
        assert mcu.sent == [want], (name, mcu.sent)


def test_without_condition_behaviour_is_unchanged():
    arr, mgr = _open(None)
    for slot, sn in enumerate(sync_cam.CAMERA_SNS, start=1):
        assert mgr.devices[sn].rc.values["TriggerDelay"] == \
            sync_cam.trigger_delay_us(slot)
    assert arr.meta()["trigger"]["delay_source"] == "azimuth_table"


def test_exposure_that_overruns_the_period_is_rejected():
    # 지연 90 ms + 노출 8 ms + 읽기 8 ms > 주기 100 ms
    try:
        _open({1: 0, 2: 90000, 3: 0, 4: 0})
    except ValueError:
        return
    raise AssertionError("주기를 넘는 지연을 받아들였다")


def test_bad_files_are_rejected(tmp_dir=None):
    import tempfile
    base = ("mode: trigger\nexposure_us: 8000\nphaselock_offset_deg: 0\n"
            "trigger_delay_us: {CAM1: 0, CAM2: 0, CAM3: 0, CAM4: 0}\n")
    bad = {
        "오타 항목": base + "triger_delay: 1\n",
        "카메라 누락": base.replace(", CAM4: 0", ""),
        "음수 지연": base.replace("CAM2: 0", "CAM2: -1"),
        "모드 없음": base.replace("mode: trigger\n", ""),
        "freerun 에 지연": base.replace("mode: trigger", "mode: freerun"),
        "offset 범위": base.replace("phaselock_offset_deg: 0", "phaselock_offset_deg: 360"),
    }
    with tempfile.TemporaryDirectory() as d:
        ok = os.path.join(d, "ok.yaml")
        open(ok, "w", encoding="utf-8").write(base)
        condition.load(ok)
        for label, text in bad.items():
            p = os.path.join(d, "bad.yaml")
            open(p, "w", encoding="utf-8").write(text)
            try:
                condition.load(p)
            except condition.ConditionError:
                continue
            raise AssertionError(f"받아들이면 안 되는 파일을 받았다: {label}")


def test_command_line_cannot_contradict_the_condition():
    c2 = _cond("e1_c2_azimuth_delay")
    assert condition.resolve(c2, None, None, 0.0) == (8000.0, 0.0)
    assert condition.resolve(c2, 8000.0, 6.0, 0.0) == (8000.0, 6.0)
    try:
        condition.resolve(c2, 4000.0, None, 0.0)
    except condition.ConditionError:
        return
    raise AssertionError("조건과 다른 --exposure 를 받아들였다")


if __name__ == "__main__":
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print(f"{len(tests)} 개 통과")
