"""실험 조건 파일 읽기.

조건 하나에 파일 하나(conditions/*.yaml). 수집 도구는 --condition 으로 파일을
받아 그 값을 카메라·라이다에 넣고, 파일 내용을 세션의 meta.json 에 그대로
남긴다. 코드를 고치지 않고 조건을 바꾸기 위한 것이다.

    mode: trigger                 # trigger | freerun
    exposure_us: 8000
    gain_db: null                 # null 이면 --gain 또는 기본값
    trigger_delay_us:             # mode: trigger 에서만. 네 대 모두 적는다
      CAM1: 25000
      CAM2: 75000
      CAM3: 0
      CAM4: 50000
    phaselock_offset_deg: 0.0     # null 이면 라이다 설정을 건드리지 않는다

CAM<N> 은 sync_cam.CAMERA_SNS 의 순서(물리 슬롯)다. 방향이 아니다.

이 모듈은 카메라 SDK 나 시리얼을 쓰지 않으므로 수집 장비 없이도 불러올 수 있다.
"""

import hashlib
import os
import subprocess

SLOTS = (1, 2, 3, 4)
MODES = ("trigger", "freerun")
TRIGGER_PERIOD_US = 100000.0

_KEYS = {"id", "name", "mode", "exposure_us", "gain_db", "trigger_delay_us",
         "phaselock_offset_deg", "fps", "note"}


class ConditionError(ValueError):
    """조건 파일이 잘못됐거나 명령줄 값과 어긋난다."""


def _number(data, key, path, allow_none=False):
    v = data.get(key)
    if v is None:
        if allow_none:
            return None
        raise ConditionError(f"{path}: '{key}' 가 없습니다.")
    if isinstance(v, bool) or not isinstance(v, (int, float)):
        raise ConditionError(f"{path}: '{key}' 는 숫자여야 합니다 (지금 {v!r}).")
    return float(v)


def load(path):
    """조건 파일을 읽어 검사한 dict 를 돌려준다. 잘못되면 ConditionError."""
    import yaml

    with open(path, "rb") as f:
        raw = f.read()
    try:
        data = yaml.safe_load(raw.decode("utf-8"))
    except yaml.YAMLError as e:
        raise ConditionError(f"{path}: YAML 을 읽지 못했습니다: {e}") from e
    if not isinstance(data, dict):
        raise ConditionError(f"{path}: 내용이 비었거나 형식이 다릅니다.")

    unknown = sorted(set(data) - _KEYS)
    if unknown:
        raise ConditionError(
            f"{path}: 모르는 항목 {unknown}. 쓸 수 있는 항목: {sorted(_KEYS)}")

    mode = data.get("mode")
    if mode not in MODES:
        raise ConditionError(f"{path}: 'mode' 는 {MODES} 중 하나여야 합니다 "
                             f"(지금 {mode!r}).")

    exposure = _number(data, "exposure_us", path)
    if not 0 < exposure < TRIGGER_PERIOD_US:
        raise ConditionError(f"{path}: exposure_us {exposure:g} 가 범위 밖입니다.")
    gain = _number(data, "gain_db", path, allow_none=True)

    offset = _number(data, "phaselock_offset_deg", path, allow_none=True)
    if offset is not None and not 0.0 <= offset < 360.0:
        raise ConditionError(f"{path}: phaselock_offset_deg 는 0 이상 360 미만.")

    delays = None
    raw_delays = data.get("trigger_delay_us")
    if mode == "trigger":
        if not isinstance(raw_delays, dict):
            raise ConditionError(f"{path}: 'trigger_delay_us' 에 CAM1~CAM4 를 "
                                 f"적어야 합니다.")
        want = {f"CAM{s}" for s in SLOTS}
        if set(raw_delays) != want:
            raise ConditionError(
                f"{path}: trigger_delay_us 는 {sorted(want)} 네 개를 모두, "
                f"그것만 적어야 합니다 (지금 {sorted(raw_delays)}).")
        delays = {}
        for s in SLOTS:
            v = raw_delays[f"CAM{s}"]
            if isinstance(v, bool) or not isinstance(v, (int, float)):
                raise ConditionError(f"{path}: CAM{s} 지연이 숫자가 아닙니다.")
            if not 0 <= v < TRIGGER_PERIOD_US:
                raise ConditionError(f"{path}: CAM{s} 지연 {v:g} us 가 0 이상 "
                                     f"{TRIGGER_PERIOD_US:g} 미만이 아닙니다.")
            delays[s] = float(v)
    elif raw_delays is not None:
        raise ConditionError(f"{path}: mode: freerun 에는 trigger_delay_us 를 "
                             f"적지 않습니다 (트리거가 없습니다).")

    fps = _number(data, "fps", path, allow_none=True)
    if fps is not None and mode != "freerun":
        raise ConditionError(f"{path}: 'fps' 는 mode: freerun 에서만 씁니다.")

    return {
        "id": str(data.get("id") or os.path.splitext(os.path.basename(path))[0]),
        "name": data.get("name"),
        "mode": mode,
        "exposure_us": exposure,
        "gain_db": gain,
        "trigger_delay_us": delays,            # {슬롯: us} 또는 None
        "phaselock_offset_deg": offset,
        "fps": fps,
        "note": data.get("note"),
        "file": os.path.basename(path),
        "sha256": hashlib.sha256(raw).hexdigest(),
    }


def resolve(cond, cli_exposure, cli_gain, default_gain):
    """조건과 명령줄 값을 합쳐 (노출 us, 게인 dB) 를 정한다.

    조건 파일에 적힌 값을 명령줄에서 다르게 주면 거부한다. 어느 쪽으로
    찍혔는지 헷갈리는 세션을 만들지 않기 위해서다.
    """
    exposure = cond["exposure_us"]
    if cli_exposure is not None and abs(cli_exposure - exposure) > 0.5:
        raise ConditionError(
            f"--exposure {cli_exposure:g} 가 조건 {cond['id']} 의 "
            f"{exposure:g} us 와 다릅니다. 조건 파일을 쓸 때는 --exposure 를 빼세요.")
    if cond["gain_db"] is not None:
        gain = cond["gain_db"]
        if cli_gain is not None and abs(cli_gain - gain) > 1e-6:
            raise ConditionError(
                f"--gain {cli_gain:g} 가 조건 {cond['id']} 의 {gain:g} dB 와 "
                f"다릅니다.")
    else:
        gain = cli_gain if cli_gain is not None else default_gain
    return exposure, gain


def meta_block(cond):
    """meta.json 에 넣을 형태. 슬롯 키를 CAM<N> 으로 되돌린다."""
    out = dict(cond)
    if cond["trigger_delay_us"] is not None:
        out["trigger_delay_us"] = {f"CAM{s}": v
                                   for s, v in cond["trigger_delay_us"].items()}
    return out


def repo_state(root):
    """수집 스크립트의 git 커밋. git 이 없거나 저장소가 아니면 None."""
    def git(*a):
        return subprocess.run(["git", "-C", root, *a], capture_output=True,
                              text=True, timeout=5)
    try:
        head = git("rev-parse", "HEAD")
        if head.returncode != 0:
            return None
        status = git("status", "--porcelain")
        return {"commit": head.stdout.strip(),
                "dirty": bool(status.stdout.strip())}
    except (OSError, subprocess.SubprocessError):
        return None
