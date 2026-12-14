#
# Orbbec Gemini 330 시리즈 (330L/336L) + RTAB-Map
#
# RGB-D + rtabmap 본체 — 카메라(zed|orbbec)·odom(EKF|VO)·sim/실물은 인자 3개(camera, launch_odometry,
# use_sim_time)로 고른다. 기본값 = 제품 형상(env AEIROBOT_CAMERA→zed, EKF, 실물, force_3dof).
# (구 rtabmap_with_gui 구조에서 출발 — 그 런치는 2026-09-09 삭제됨.)
#   1. 스테레오 입력 → RGB-D 입력 (subscribe_depth)
#   2. 외부 odom(/odometry/filtered) → rtabmap_odom rgbd_odometry (VO) 노드 추가
#   3. 카메라 드라이버(aeirobot_orbbec_camera gemini_camera → gemini_330_series)를 포함 실행
#   4. localization argument로 매핑/위치추정 모드 선택 (GUI 서비스 전환 대신 런치 인자)
#   5. force_3dof argument: 로봇 탑재 시 true, 손으로 들고 테스트 시 false
#   6. camera argument: orbbec | zed — 카메라 종류는 sim/실물과 **별개**의 축이다.
#      프리셋은 토픽 3종 + 드라이버 기동 여부만. 기본값은 env AEIROBOT_CAMERA
#      (배포본 ~/.aeirobot/drive.env), 없으면 zed.
#   7. odom 소스는 카메라와 무관하게 기본 외부 EKF(/odometry/filtered). VO 는 launch_odometry:=true.
#
# 사용법:
#   매핑:     ros2 launch rtabmap_launch aeirobot_rtabmap.launch.py
#   위치추정: ros2 launch rtabmap_launch aeirobot_rtabmap.launch.py localization:=true
#   Orbbec:   ros2 launch rtabmap_launch aeirobot_rtabmap.launch.py camera:=orbbec
#   (기본 zed. sim 이면 use_sim_time:=true 추가)
#
# 토픽 (camera_name=camera 기준):
#   rgb   : /camera/color/image_raw
#   depth : /camera/depth/image_raw   (depth_registration:=true → color에 정렬됨)
#   info  : /camera/color/camera_info
#

import importlib.util
import os
import re
import sqlite3
from aeirobot_toolbox.generation import lookup_generation


# ── 세대 판정 (세대 표 alice_parameters generations.yaml) ──
# 허리와 무관한 M2 판정은 family(alice_m2·alice_m2.1 같다). 설정 폴더는 세대 → family 덮어쓰기:
# <config>/<세대> 가 있으면 세대 폴더, 없으면 M2 계열은 alice_m2, 그 밖(빈 세대 포함)은 alice_m1(종전 규칙).
# 예전 `== 'alice_m2'` 비교는 alice_m2.1 을 M1 설정으로 조용히 돌렸다. 표에 없는 세대는 GenerationError 로 멈춘다.
def _family():
    gen = os.environ.get('ALICE_GENERATION', '').strip()
    return lookup_generation(gen)['family'] if gen else ''


def _config_generation(config_dir):
    gen = os.environ.get('ALICE_GENERATION', '').strip()
    m2 = _family() == 'alice_m2'   # 표에 없는 이름은 여기서 GenerationError — 폴더를 보기 전에 이름부터 확인한다
    if gen and os.path.isdir(os.path.join(config_dir, gen)):
        return gen
    return 'alice_m2' if m2 else 'alice_m1'


# 특징 추출기(SuperPoint 가중치 · SuperGlue 파이썬, ALIKED · LightGlue 파이썬) 위치 — 소스 트리
# `alice_navigation/localization/feature_extractors`. 어느 묶음을 쓸지는 아래 _feature_params 가 정한다.
# ROS_WS env 를 먼저 보되, 그 아래에 실제로 없으면 이 런치 파일 자신의 위치에서 유도한다 (symlink-install 이라 realpath 가
# 소스 트리를 가리킨다). Orin dev 이미지 ENV 가 x86 기본값(/home/aeirobot/aeirobot_sim_ws)이라 profile 셸을 안 탄 `docker exec` 에서
# SuperPoint 가 "No model is loaded" 로 죽던 실측 (2026-09-10) — env 하나에 LC 전체를 걸지 않는다.
_FEATURE_KEYS = ('superpoint_v1.pt', os.path.join('aliked_lightglue', 'rtabmap_lightglue.py'))


def _feature_extractors_dir():
    ws = os.environ.get('ROS_WS', '')
    cands = [os.path.join(ws, 'src', 'alice_navigation', 'localization', 'feature_extractors')] if ws else []
    here = os.path.dirname(os.path.realpath(__file__))          # .../localization/rtabmap_ros_0.23.4/rtabmap_launch/launch
    cands.append(os.path.normpath(os.path.join(here, '..', '..', '..', 'feature_extractors')))
    for c in cands:
        if any(os.path.isfile(os.path.join(c, key)) for key in _FEATURE_KEYS):
            return c
    raise RuntimeError(f"feature_extractors 를 못 찾았다 ({' · '.join(_FEATURE_KEYS)} 둘 다 없음): {cands} — ROS_WS 와 소스 트리를 확인할 것")

FEATURE_EXTRACTORS = _feature_extractors_dir()
ROS_WS = os.environ.get('ROS_WS') or os.path.normpath(os.path.join(FEATURE_EXTRACTORS, '..', '..', '..', '..'))

# 맵 DB 저장 위치 (slam_manager 워크플로와 동일한 맵 루트 slam/).
# ~/.ros 를 안 쓰는 이유는 aeirobot_slam_manager/lifelong_maps.py 헤더 주석 참고.
MAP_ROOT = os.environ.get('AEIROBOT_MAP_ROOT') or os.path.expanduser('~/.aeirobot/maps')
MAP_DIR = os.path.join(MAP_ROOT, 'slam')
os.makedirs(MAP_DIR, exist_ok=True)

import yaml

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            SetLaunchConfiguration, TimerAction)
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, SetParameter
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


# ── 카메라 프리셋 (camera:=orbbec|zed) — sim/실물 축과도, odom 소스 축과도 독립 ──
# 프리셋이 정하는 건 **토픽 3종 + 드라이버를 여기서 띄우는지** 뿐이다.
#   orbbec: 실물 Gemini, /camera/* — 드라이버(aeirobot_orbbec_camera gemini_camera)를 이 launch 가 띄운다
#   zed:    실물 zed2i / Isaac ZED, /aeirobot/vslam_* — 드라이버는 외부(aeirobot_zed_camera / Isaac)
# odom 소스는 카메라와 무관하게 **기본 외부 EKF(/odometry/filtered)** 다. 로봇에 달린 카메라는
# 둘 다 EKF 를 쓴다 — orbbec 이 VO 를 썼던 건 로봇 미탑재 손테스트 시절 잔재. VO 가 필요하면
# launch_odometry:=true 만 주면 odom_topic(odom)·subscribe_odom_info(true)·use_imu(orbbec 만 true)
# 가 따라온다. 같은 이름 인자를 명시하면(빈 값이 아니면) 항상 인자가 이긴다.
_CAM_PRESETS = {
    'orbbec': {
        'rgb_topic': '/camera/color/image_raw',
        'depth_topic': '/camera/depth/image_raw',
        'camera_info_topic': '/camera/color/camera_info',
        'launch_camera': 'true',
    },
    'zed': {
        'rgb_topic': '/aeirobot/vslam_left_image',
        'depth_topic': '/aeirobot/vslam_depth',
        'camera_info_topic': '/aeirobot/vslam_left_camera_info',
        'launch_camera': 'false',
    },
    # ALICE M2 카메라 세트 — 토픽·드라이버는 alice_m2/m2_rtabmap.launch.py 가 M2 카메라 yaml(config/alice_m2/cameras.yaml)에서 채워 넘긴다
    'orbbec_m2': {
        'rgb_topic': '',
        'depth_topic': '',
        'camera_info_topic': '',
        'launch_camera': 'false',
    },
}
_CAMERA_DEFAULT = os.environ.get('AEIROBOT_CAMERA', 'zed')


def _apply_camera_preset(context, *_):
    """빈 인자만 채운다 (명시 인자 우선): 카메라 프리셋 → odom 소스 기본값(launch_odometry 기준)."""
    cam = LaunchConfiguration('camera').perform(context)
    if cam not in _CAM_PRESETS:
        raise RuntimeError(f"[aeirobot_rtabmap] camera:={cam!r} — 가능한 값: {', '.join(_CAM_PRESETS)}")
    resolved = dict(_CAM_PRESETS[cam])
    vo = (LaunchConfiguration('launch_odometry').perform(context) or 'false').lower() in ('true', '1')
    if vo:
        # rgbd_odometry 는 odom→base TF 를 발행한다(publish_tf 기본 true). EKF(robot_localization,
        # publish_tf true)와 같이 돌면 같은 에지를 둘이 쓰고, rtabmap 의 map→odom 은 VO odom 기준이라
        # map→base 가 틀어진다. VO 는 외부 odom 이 없는 구성(핸드헬드·bag) 전용 — 매니저 프로파일은
        # ekf 프로세스를 항상 띄우므로 launch_odometry:=true 를 넣지 말 것.
        print('[aeirobot_rtabmap] VO 모드(launch_odometry:=true): rgbd_odometry 가 odom→base TF 를 발행한다. '
              'EKF(wio_ekf) 와 동시 기동 금지 — 핸드헬드/bag 전용.')
    resolved.update({
        'launch_odometry': 'true' if vo else 'false',
        'odom_topic': 'odom' if vo else '/odometry/filtered',
        'subscribe_odom_info': 'true' if vo else 'false',   # 외부 odom 은 odom_info 미발행
        'use_imu': 'true' if (vo and cam == 'orbbec') else 'false',   # madgwick 은 VO 중력 정렬용
    })
    return [SetLaunchConfiguration(k, v) for k, v in resolved.items()
            if LaunchConfiguration(k).perform(context) == '']


def _s(v):
    if isinstance(v, bool):
        return 'true' if v else 'false'
    return str(v)


def _load_tuning(path):
    """config/<세대>/rtabmap_params.yaml → {노드이름: {'Xxx/Yyy': '문자열'}}.

    rtabmap 코어 파라미터는 전부 string 선언이라 yaml 타입추론(0.11→double, false→bool)이
    그대로 노드에 닿으면 declare 시 타입 충돌로 죽는다. 여기서 문자열로 정규화해 그 함정을
    없앤다 — 고객이 따옴표를 빼도 안전. 배포본은 launch 본문이 .so 로 봉인되므로 튠 값은
    이 yaml 과 feature_matching.yaml 이 유일한 손잡이다 (docker/docs/55-user-config.md)."""
    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}
    if not isinstance(data, dict):
        raise RuntimeError(f'[aeirobot_rtabmap] {path}: 최상위는 노드별 맵(rtabmap:/rgbd_odometry:)이어야 함')
    out = {}
    for node, params in data.items():
        if params is None:
            params = {}
        if not isinstance(params, dict):
            raise RuntimeError(f'[aeirobot_rtabmap] {path}: {node}: 아래는 "Xxx/Yyy: 값" 맵이어야 함')
        out[node] = {k: _s(v) for k, v in params.items()}
    return out


# 특징 추출 · 매칭 묶음 — config/<세대>/feature_matching.yaml 의 use 한 줄이 sets 에서 고른다 (rtabmap_params.yaml 옆 파일).
# 묶음마다 다른 값(추출 · 매칭 임계, 특징점 수, 루프 수락 문턱)을 묶음별로 적어 두어 한 줄로 바꿔도 그 묶음으로 검증한 값이 따라온다.
# 묶음 안의 mapping: · localization: 은 그 모드에서만 덧씌운다. 조정 지침은 config/README.md.
# 돌려주는 것은 (묶음 이름, {'Xxx/Yyy': '문자열'}). 파일이 없으면 멈춘다 — 옛 rtabmap_params.yaml 만으로 띄우면 M2 는 전에 프로필이
# 넘기던 루프 수락 문턱(1.5 · 매핑 50) 없이 돌게 된다.
def _load_feature_set(path, localization):
    if not os.path.isfile(path):
        raise RuntimeError(f'[aeirobot_rtabmap] {path} 가 없다 — 특징 추출 · 매칭 묶음을 정하는 파일이다 (rtabmap_params.yaml 옆). '
                           '배포본은 aeirobot up 으로 config 를 다시 시딩하고, 개발 워크스페이스는 rtabmap_launch 를 다시 빌드할 것')
    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}
    sets = data.get('sets') if isinstance(data, dict) else None
    name = data.get('use') if isinstance(data, dict) else None
    if not isinstance(sets, dict) or not isinstance(sets.get(name), dict):
        names = ' · '.join(map(str, sets)) if isinstance(sets, dict) else '(sets 가 없다)'
        raise RuntimeError(f'[aeirobot_rtabmap] {path}: use: {name} 은 sets 에 없는 이름이다 — 고를 수 있는 것: {names}')
    chosen = dict(sets[name])
    modes = {mode: chosen.pop(mode, None) for mode in ('mapping', 'localization')}
    for mode, values in modes.items():          # 안 쓰는 모드도 지금 본다 — 그 모드로 처음 띄울 때 멈추지 않게
        if values is not None and not isinstance(values, dict):
            raise RuntimeError(f'[aeirobot_rtabmap] {path}: {name}: {mode}: 아래는 "Xxx/Yyy: 값" 맵이어야 함')
    nested = sorted({str(k) for part in (chosen, *filter(None, modes.values())) for k, v in part.items() if isinstance(v, (dict, list))})
    if nested:
        raise RuntimeError(f'[aeirobot_rtabmap] {path}: {name}: {" · ".join(nested)} 는 "Xxx/Yyy: 값" 한 줄이어야 함 (들여쓰기 확인)')
    chosen.update(modes['localization' if localization else 'mapping'] or {})
    if _s(chosen.get('Kp/DetectorStrategy')) not in ('11', '15'):       # 그 밖의 번호는 모델 · 스크립트 경로 없이 특징점 0개로 돈다
        raise RuntimeError(f"[aeirobot_rtabmap] {path}: {name}: Kp/DetectorStrategy 는 11(SuperPoint) 또는 15(ALIKED)여야 한다 "
                           f"— 지금 값: {chosen.get('Kp/DetectorStrategy')}")
    return str(name), {str(k): _s(v) for k, v in chosen.items()}


# feature_matching.yaml 로 옮긴 키의 옛 출하값. .seed 가 없는 구 설치나 편집해 둔 기기에는 옛 rtabmap_params.yaml 이 그대로 남아
# 이 키들을 아직 갖고 있다. 옛 출하값 그대로면 남은 줄일 뿐이라 묶음이 정하고, 다른 값이면 누가 고친 것이라 덮지 않고 멈춘다.
_MOVED_DEFAULTS = {'Kp/DetectorStrategy': '11', 'Kp/MaxFeatures': '1000', 'Vis/MaxFeatures': '1000', 'Vis/CorNNType': '6',
                   'Vis/MinInliers': '30', 'RGBD/OptimizeMaxError': '3.0'}


def _same(a, b):
    """문자열로 정규화한 두 값이 같은가 — 숫자는 숫자로 견준다 ('3' 과 '3.0')."""
    try:
        return float(a) == float(b)
    except (TypeError, ValueError):
        return a == b


# 묶음(Kp/DetectorStrategy)이 정하는 나머지 값.
#   11 = SuperPoint + SuperGlue — 지금까지 쓰던 것. MagicLeap 비상업 · 연구용 라이선스라 고객 배포본에는 못 싣는다.
#   15 = ALIKED + LightGlue    — 바꿔 갈 것 (BSD-3 · Apache-2.0, feature_extractors/aliked_lightglue/README.md).
# 돌려주는 것은 (조정 값 기본, 묶음이 정하는 값). 조정 값 기본은 묶음(사본 포함)이 그 키를 안 적었을 때 쓰인다 — yaml 에 같은
# 키가 있으면 yaml 이 이긴다. 묶음이 정하는 값(Vis/FeatureType · 모델 이름 · 경로)은 yaml 을 덮는다 — 묶음이 섞이지 않게.
# 스크립트 · 모델 경로는 워크스페이스 위치(ROS_WS)에 묶여 있어 여기서 계산한다. 그 밖의 값(rtabmap 내장 추출기)은 손대지 않는다.
def _feature_params(strategy):
    if strategy == '11':
        return ({'SuperPoint/Threshold': '0.005', 'SuperPoint/NMSRadius': '4',
                 'PyMatcher/Iterations': '40', 'PyMatcher/Threshold': '0.2'},
                {'Vis/FeatureType': '11', 'PyMatcher/Model': 'indoor',
                 'SuperPoint/ModelPath': os.path.join(FEATURE_EXTRACTORS, 'superpoint_v1.pt'),
                 'PyMatcher/Path': os.path.join(FEATURE_EXTRACTORS, 'SuperGluePretrainedNetwork', 'rtabmap_superglue.py')})
    if strategy == '15':
        # PyMatcher/Threshold = LightGlue filter_threshold, PyMatcher/Model = 추출기에 맞는 LightGlue 가중치 이름
        return ({'PyMatcher/Threshold': '0.1'},
                {'Vis/FeatureType': '15', 'PyMatcher/Model': 'aliked',
                 'PyDetector/Path': os.path.join(FEATURE_EXTRACTORS, 'aliked_lightglue', 'rtabmap_aliked.py'),
                 'PyMatcher/Path': os.path.join(FEATURE_EXTRACTORS, 'aliked_lightglue', 'rtabmap_lightglue.py')})
    return {}, {}


# 고른 묶음의 모델 · 가중치가 없으면 띄우지 않는다. 그냥 두면 rtabmap 은 특징점 0개로 계속 돈다
# (SuperPoint "No model is loaded", ALIKED 는 프레임마다 스크립트 init UERROR — 어느 쪽이든 루프 클로저 없음).
# SuperPoint 쪽은 전부터 보던 것(superpoint_v1.pt)만 본다.
def _check_feature_files(strategy):
    if strategy == '11':
        model = os.path.join(FEATURE_EXTRACTORS, 'superpoint_v1.pt')
        if not os.path.isfile(model):
            raise RuntimeError(f'[aeirobot_rtabmap] SuperPoint 가중치가 없다: {model}')
    elif strategy == '15':
        script = os.path.join(FEATURE_EXTRACTORS, 'aliked_lightglue', 'local_weights.py')
        if not os.path.isfile(script):
            raise RuntimeError(f'[aeirobot_rtabmap] ALIKED · LightGlue 스크립트가 없다: {os.path.dirname(script)}')
        spec = importlib.util.spec_from_file_location('aliked_lightglue_local_weights', script)
        local_weights = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(local_weights)
        local_weights.check()               # 스크립트와 같은 순서로 찾는다 — 찾는 폴더와 받는 곳이 예외 메시지에 있다


# 위치추정 모드는 맵 DB 를 그대로 읽는다. 그 맵을 만든 특징 추출기가 지금 설정과 다르면 디스크립터 차원이 달라
# (SuperPoint 256 ↔ ALIKED 128) rtabmap 이 단어 사전 검색의 UASSERT 로 죽는다 — 띄우기 전에 막는다. 묶음을 바꿔 볼 때
# 옛 맵을 그대로 둔 실수를 여기서 잡는다 (feature_matching.yaml 의 use 를 되돌리면 그 맵은 다시 쓸 수 있다).
# 매핑 모드는 -d 로 DB 를 새로 만들므로 보지 않는다.
def _check_map_detector(db_path, want):
    db_path = os.path.expanduser(db_path)
    if not want or not os.path.isfile(db_path):
        return
    try:
        con = sqlite3.connect(f'file:{db_path}?mode=ro', uri=True)
        try:
            row = con.execute('SELECT parameters FROM Info ORDER BY time_enter DESC LIMIT 1').fetchone()
        finally:
            con.close()
    except sqlite3.Error:
        return                                  # 빈 파일 · 옛 형식 — rtabmap 이 판단한다
    have = dict(kv.split(':', 1) for kv in (row[0] if row and row[0] else '').split(';') if ':' in kv).get('Kp/DetectorStrategy')
    if have and have != want:
        raise RuntimeError(
            f"[aeirobot_rtabmap] 맵 {db_path} 는 Kp/DetectorStrategy {have} 로 만들어졌는데 지금 설정은 {want} 이다 — "
            f"디스크립터가 달라 이 맵으로는 위치추정을 못 한다. 맵을 다시 만들거나 rtabmap-reprocess 로 특징을 다시 뽑을 것")


def launch_setup(context, *args, **kwargs):

    localization = LaunchConfiguration('localization')
    force_3dof = LaunchConfiguration('force_3dof')

    wait_imu = (LaunchConfiguration('wait_imu_to_init').perform(context)
                or LaunchConfiguration('use_imu').perform(context)).lower() in ('true', '1')

    # rtabmap_threads=0 은 "제한 없음" 인데 OMP_NUM_THREADS=0 을 그대로 주면 libtorch(특징 추출)가
    # "Invalid OMP_NUM_THREADS ... nthreads > 0" 예외를 특징 추출마다 찍는다 (2026-09-09 Orin 실측, 50회/분).
    # 0 이면 env 를 아예 안 준다 (= 상류 기본, 코어 수만큼).
    _thr = LaunchConfiguration('rtabmap_threads').perform(context).strip()
    thread_env = ({} if _thr in ('', '0') else
                  {k: _thr for k in ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS')})

    params_path = LaunchConfiguration('rtabmap_params').perform(context)
    tuning = _load_tuning(params_path)
    core = tuning.get('rtabmap', {})
    is_localization = localization.perform(context) == 'true'
    feature_path = os.path.join(os.path.dirname(params_path), 'feature_matching.yaml')
    set_name, feature_set = _load_feature_set(feature_path, is_localization)
    strategy = feature_set['Kp/DetectorStrategy']
    leftover = {k: core[k] for k in feature_set if k in core and not _same(core[k], feature_set[k])}
    tuned = {k: v for k, v in leftover.items() if not _same(v, _MOVED_DEFAULTS.get(k))}
    if tuned:                                   # _MOVED_DEFAULTS 주석 — 고쳐 둔 값을 조용히 덮지 않는다
        raise RuntimeError(
            f'[aeirobot_rtabmap] {params_path} 에 고쳐 둔 값이 있는데 이 키는 이제 {feature_path} 의 묶음({set_name})이 정한다: '
            + ', '.join(f'{k} {v} (묶음 값 {feature_set[k]})' for k, v in sorted(tuned.items()))
            + ' — 쓸 값을 feature_matching.yaml 의 묶음에 적고 rtabmap_params.yaml 에서 그 줄을 지울 것 (Kp/DetectorStrategy 는 use 로 고른다)')
    feature_tunables, feature_fixed = _feature_params(strategy)
    _check_feature_files(strategy)
    if is_localization:
        _check_map_detector(LaunchConfiguration('database_path').perform(context), strategy)
    # detection_rate:=N 이 명시되면 yaml 의 Rtabmap/DetectionRate 를 덮는다 (빈 값 = yaml).
    detection_rate = LaunchConfiguration('detection_rate').perform(context)
    detection_override = {'Rtabmap/DetectionRate': detection_rate} if detection_rate else {}

    # 오돔을 TF 로 읽고 노드 간 링크 분산을 직접 준다 (odom_frame_id 가 비면 지금과 같다 = 토픽 odom).
    # rtabmap 은 odom 메시지의 twist.covariance 를 링크 공분산으로 쓰는데(CoreWrapper), robot_localization EKF 는
    # 그 칸에 속도 공분산(자이로 잡음 ~1e-6)을 넣어 방향을 수백 배 과신 → 맞는 루프 클로저를 버린다.
    # 쓰는 곳: M2 외부 odom (m2_config.rtabmap_args). 시뮬 A/B 2026-10-16: 궤적 RMSE 0.12~0.14 → 0.027 m.
    # 라이다 점군 입력 (scan_cloud) — 비면 지금과 같다 (카메라만). 쓰는 곳: M2 (m2_scan_merge 의 2D 라이다 2대 + dToF 2대
    # base_footprint 점군, m2_config.rtabmap_args). 격자(Grid/Sensor)·복셀 등 코어 값은 세대 튠 yaml 이 정한다.
    scan_cloud_topic = LaunchConfiguration('scan_cloud_topic').perform(context).strip()
    scan_params = ({'subscribe_scan_cloud': True,
                    'scan_cloud_is_2d': LaunchConfiguration('scan_cloud_is_2d').perform(context).lower() in ('true', '1'),
                    'qos_scan': ParameterValue(LaunchConfiguration('qos'), value_type=int)}
                   if scan_cloud_topic else {})
    scan_remap = [('scan_cloud', scan_cloud_topic)] if scan_cloud_topic else []

    odom_tf = {}
    odom_frame_id = LaunchConfiguration('odom_frame_id').perform(context).strip()
    if odom_frame_id:
        odom_tf['odom_frame_id'] = odom_frame_id
        for k in ('odom_tf_linear_variance', 'odom_tf_angular_variance'):
            v = LaunchConfiguration(k).perform(context).strip()
            if v:
                odom_tf[k] = float(v)

    # 카메라가 sensor_data(Best Effort) QoS로 발행하므로 맞춰줌
    # rgbd_odometry는 이미지 QoS를 'qos'로, rtabmap/viz는 'qos_image'로 받음
    common_params = {
        'frame_id': LaunchConfiguration('frame_id'),
        'subscribe_depth': True,
        # bag 재생 검증 시 false (bag에 odom_info 미수록 — true면 동기화 무한 대기)
        'subscribe_odom_info': LaunchConfiguration('subscribe_odom_info'),
        'approx_sync': LaunchConfiguration('approx_sync'),
        'wait_for_transform': LaunchConfiguration('wait_for_transform'),
        'topic_queue_size': LaunchConfiguration('topic_queue_size'),
        'sync_queue_size': LaunchConfiguration('sync_queue_size'),
        # 기본 2(Best Effort) = 라이브 카메라용. bag 재생은 qos:=1(Reliable) 로 —
        # 고해상도 raw 버스트 + 시스템 부하 시 best-effort 가 depth 만 드랍해
        # sync 가 조용히 죽는다 (실측: best-effort 3건 vs reliable 341/341).
        'qos': ParameterValue(LaunchConfiguration('qos'), value_type=int),
        'qos_image': ParameterValue(LaunchConfiguration('qos'), value_type=int),
        'qos_camera_info': ParameterValue(LaunchConfiguration('qos'), value_type=int),
        'qos_odom': ParameterValue(LaunchConfiguration('qos'), value_type=int),
    }

    remappings = [
        ('rgb/image', LaunchConfiguration('rgb_topic')),
        ('rgb/camera_info', LaunchConfiguration('camera_info_topic')),
        ('depth/image', LaunchConfiguration('depth_topic')),
        ('imu', LaunchConfiguration('imu_topic')),
    ]

    # 카메라 여러 대: rgbdx_sync 출력(RGBDImages)을 받는다 — 예: aeirobot_orbbec_camera m2_camera.launch.py. 빈 값이면 종전 그대로.
    # rtabmap rgbd_cameras:=N 경로는 이 빌드에서 안 된다(rtabmap_sync RTABMAP_SYNC_MULTI_RGBD=OFF) — rgbd_cameras=0 + rgbd_images.
    # 멀티카메라 PnP 는 OpenGV 가 있어야 하는데 설치된 core 에 없다 → Vis/EstimationType 0(3D-3D).
    # SuperGlue 는 카메라 1대일 때만 쓰인다 → Vis/CorNNType 5(BF cross-check), 모델을 로드하지 않는다.
    # LightGlue 스크립트는 카메라 여러 대도 받는다 (rtabmap 포크의 PyMatcher 가 MULTI_CAMERA 를 선언한 스크립트에 이어 붙인
    # 특징점을 넘긴다) — yaml 의 Vis/CorNNType 6 을 그대로 둔다. 그 수정이 없는 rtabmap core 에서는 BF 로 떨어진다.
    # 카메라끼리 스탬프가 어긋나므로 odom_sensor_sync 로 각 카메라 자세를 odom 시점에 맞춘다.
    rgbd_images = LaunchConfiguration('rgbd_images_topic').perform(context)
    rgbdx = ({'subscribe_depth': False, 'subscribe_rgbd': True, 'rgbd_cameras': 0, 'subscribe_odom_info': False}
             if rgbd_images else {})
    rgbdx_slam = ({**rgbdx, 'odom_sensor_sync': True, 'Vis/EstimationType': '0',
                   **({} if strategy == '15' else {'Vis/CorNNType': '5'})}
                  if rgbd_images else {})
    rgbdx_remap = [('rgbd_images', rgbd_images)] if rgbd_images else []

    # 무엇이 적용되는지 시작 로그에 남긴다: 묶음 키의 최종값(launch 가 덮은 것 · rtabmap_args 까지), 안 쓰인 옛 줄, 인자가 덮은 yaml 값
    cli = dict(re.findall(r'--(\S+/\S+)\s+(\S+)', LaunchConfiguration('rtabmap_args').perform(context)))
    final = {**feature_fixed, **rgbdx_slam, **cli}
    print(f"[aeirobot_rtabmap] 특징 묶음 {set_name} ({'위치추정' if is_localization else '매핑'} 적용 값, {feature_path}): "
          + ' '.join(f'{k}={final.get(k, v)}' for k, v in sorted(feature_set.items())))
    if leftover:
        print('[aeirobot_rtabmap] 참고: rtabmap_params.yaml 에 남은 옛 기본값은 안 쓰인다 (지워도 된다) — '
              + ', '.join(f'{k} {v}' for k, v in sorted(leftover.items())))
    from_yaml = {**core, **feature_set}
    overridden = [f'{k} {from_yaml[k]} → {v}' for k, v in sorted(cli.items()) if k in from_yaml and not _same(from_yaml[k], v)]
    if overridden:
        print('[aeirobot_rtabmap] 주의: rtabmap_args 가 yaml 의 값을 덮는다 — ' + ', '.join(overridden))

    # 시뮬 정답 자세 — ground_truth_topic(nav_msgs/Odometry)을 주면 그것을 TF 로 옮기는 노드를 띄우고, rtabmap 이 맵 노드마다
    # 정답 자세를 DB 에 남긴다 (Node.ground_truth_pose → 위치추정 · 맵의 절대 오차를 잴 수 있다).
    # 기본은 끔: 정답 TF 가 없는데 켜 두면 rtabmap 이 프레임마다 wait_for_transform 만큼 기다린다. Isaac 프로필만 준다.
    gt_topic = LaunchConfiguration('ground_truth_topic').perform(context)
    gt_frames = {'frame_id': 'sim_ground_truth', 'child_frame_id': 'sim_ground_truth_base'}
    gt_params = ({'ground_truth_frame_id': gt_frames['frame_id'], 'ground_truth_base_frame_id': gt_frames['child_frame_id']}
                 if gt_topic else {})
    gt_nodes = [Node(package='rtabmap_launch', executable='ground_truth_tf.py', name='ground_truth_tf', output='screen',
                     parameters=[gt_frames], remappings=[('ground_truth', gt_topic)])] if gt_topic else []

    return [
        SetParameter(name='use_sim_time', value=LaunchConfiguration('use_sim_time')),
        *gt_nodes,

        ### IMU orientation 필터 (orbbec IMU는 raw만 발행 — rtabmap은 orientation 필요) ###
        Node(
            package='imu_filter_madgwick', executable='imu_filter_madgwick_node', name='imu_filter', output='screen',
            parameters=[{'use_mag': False, 'world_frame': 'enu', 'publish_tf': False}],
            remappings=[('imu/data_raw', '/camera/gyro_accel/sample'),
                        ('imu/data', LaunchConfiguration('imu_topic'))],
            condition=IfCondition(LaunchConfiguration('use_imu'))),

        ### Visual Odometry (rtabmap 제공 RGB-D VO — 기본 GFTT, SuperPoint · ALIKED 는 rtabmap 노드 전용) ###
        Node(
            condition=IfCondition(LaunchConfiguration('launch_odometry')),
            package='rtabmap_odom', executable='rgbd_odometry', name='rgbd_odometry', output='screen',
            # 튠 값(Odom/ResetCountdown 등)은 config/<세대>/rtabmap_params.yaml rgbd_odometry: 절.
            parameters=[{**common_params, **tuning.get('rgbd_odometry', {}), **{
                'wait_imu_to_init': wait_imu,
                'Reg/Force3DoF': ParameterValue(force_3dof, value_type=str),
            }}],
            remappings=remappings,
            # 로거는 네임스페이스 포함 이름(rtabmap.rgbd_odometry) — 노드명만 쓰면 무효과 (2026-07-23 실측)
            arguments=["--ros-args", "--log-level",
                       [LaunchConfiguration('namespace'), '.rgbd_odometry:=', LaunchConfiguration('log_level')]],
            prefix=LaunchConfiguration('launch_prefix'),
            namespace=LaunchConfiguration('namespace')),

        ### Visual SLAM (with_gui와 동일하게 3초 지연 시작) ###
        TimerAction(period=3.0, actions=[
        Node(
            package='rtabmap_slam', executable='rtabmap', name='rtabmap', output='screen',
            # GB급 DB의 사전 저장이 끝나기 전에 launch가 종료 신호를 올리지 않는다.
            sigterm_timeout='60', sigkill_timeout='10',
            # 튠 값(Grid/Vis/Kp/Optimizer/LC 임계 …)은 config/<세대>/rtabmap_params.yaml rtabmap: 절, 특징 묶음과 묶음마다 다른
            # 값은 그 옆 feature_matching.yaml. 여기 남은 것은 launch 인자·환경으로 계산되는 값만 — yaml 보다 뒤라 yaml 을 덮는다.
            parameters=[{**common_params, **feature_tunables, **core, **feature_set, **{
                'map_frame_id': LaunchConfiguration('map_frame_id'),
                'publish_tf': LaunchConfiguration('publish_tf_map'),
                'initial_pose': LaunchConfiguration('initial_pose'),
                'database_path': LaunchConfiguration('database_path'),
                'odom_sensor_sync': LaunchConfiguration('odom_sensor_sync'),
                'config_path': LaunchConfiguration('cfg').perform(context),
                'odom_correction': LaunchConfiguration('odom_correction'),

                # ============================================================
                # 모드 선택: localization argument (with_gui는 GUI 서비스로 전환)
                # ParameterValue(str) 필수: substitution 결과는 yaml 타입추론으로
                # bool이 되어 rtabmap의 string 선언과 충돌
                # ============================================================
                'Mem/IncrementalMemory': ParameterValue(
                    PythonExpression(["'false' if '", localization, "' == 'true' else 'true'"]), value_type=str),
                # WM 노드 수 상한(0=무제한). VO 발산 등으로 전역을 가상 이동해도
                # WM 캐시가 맵 전체로 퍼지지 못하게 하는 안전벨트 (setup 3.29)
                'Rtabmap/MemoryThr': ParameterValue(LaunchConfiguration('memory_thr'), value_type=str),
                'Mem/InitWMWithAllNodes': ParameterValue(
                    PythonExpression(["'true' if '", localization, "' == 'true' else 'false'"]), value_type=str),

                # 3DoF 강제는 평면 주행 로봇 전용. 손으로 들고 테스트하면 pitch/roll/z가
                # 깎여서 이동량이 노드 생성 임계값에 못 미쳐 맵이 안 자람 (WM=1 고정 증상)
                'Reg/Force3DoF': ParameterValue(force_3dof, value_type=str),
                'RGBD/ForceOdom3DoF': ParameterValue(force_3dof, value_type=str),

            }, **feature_fixed, **detection_override, **rgbdx_slam, **odom_tf, **scan_params, **gt_params}],
            # odom_topic 기본 'odom'(상대) = 종전 그대로 VO(/rtabmap/odom) 소비.
            # 외부 odom(EKF 등) 쓸 땐 launch_odometry:=false odom_topic:=/odometry/filtered
            remappings=remappings + [('map', LaunchConfiguration('map_topic')),
                                     ('odom', LaunchConfiguration('odom_topic'))] + rgbdx_remap + scan_remap,
            # 매핑 모드는 -d(기존 DB 삭제 후 새로 시작), localization 모드는 DB 유지·로드
            arguments=[
                LaunchConfiguration('rtabmap_args'),
                PythonExpression(["'' if '", localization, "' == 'true' else '-d'"]),
                "--ros-args", "--log-level",
                [LaunchConfiguration('namespace'), '.rtabmap:=', LaunchConfiguration('log_level')]],
            prefix=LaunchConfiguration('launch_prefix'),
            namespace=LaunchConfiguration('namespace'),
            # HERoEHS lifelong: 스레드 풀 상한 (CPU 예산 — setup 3.44).
            # OpenCV/PCL/BLAS가 제한 없이 코어 수만큼 풀을 열어 스레드 433개 중
            # 36개가 각 3~9%씩 소모 중이었다(실측 206%). 상위 런치의
            # SetEnvironmentVariable은 이 노드가 TimerAction 안에 있어 스코프가
            # 닿지 않으므로 노드에 직접 주입한다.
            # 값은 코어 수가 아니라 **CPU 예산**에서 유도 — Orin/Thor 이식 가능.
            additional_env={
                **thread_env,   # rtabmap_threads (0 이면 비움 — 위 launch_setup 주석)
                # HERoEHS lifelong: glibc 아레나 상한 (메모리 성장 대책 — setup 3.78).
                # rtabmap은 스레드 433개(3.44 실측)라 아레나가 코어 수 기준으로 열려
                # 할당·해제 churn이 OS로 반환되지 않고 RSS로 쌓인다. khronos는 3.30에서
                # 같은 처방(MALLOC_ARENA_MAX=4)으로 GB급 성장을 잡았는데 rtabmap엔
                # 미적용 상태였다. glibc는 0을 범위 밖으로 무시하므로 0 = 미적용(A/B용).
                'MALLOC_ARENA_MAX': LaunchConfiguration('rtabmap_arena_max'),
            }),
        ]),  # TimerAction 닫기

        ### Rtabmap GUI ###
        Node(
            package='rtabmap_viz', executable='rtabmap_viz', name='rtabmap_viz', output='screen',
            parameters=[common_params] + ([rgbdx] if rgbdx else []),
            # odom remap 은 rtabmap 노드와 동일하게 — 외부 odom(EKF) 구성에서
            # 기본 /rtabmap/odom 만 기다리면 동기화가 영영 안 찬다 (5초 경고 반복)
            remappings=remappings + [('odom', LaunchConfiguration('odom_topic'))] + rgbdx_remap,
            condition=IfCondition(LaunchConfiguration('rtabmap_viz')),
            arguments=[LaunchConfiguration('gui_cfg')],
            prefix=LaunchConfiguration('launch_prefix'),
            namespace=LaunchConfiguration('namespace')),

        ### Rviz ###
        Node(
            package='rviz2', executable='rviz2', name='rviz2', output='screen',
            condition=IfCondition(LaunchConfiguration('rviz')),
            # sim clock 이면 rviz 도 sim time 이어야 TF 가 맞는다 (없으면 벽시계로 조회해 전부 too old)
            parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
            arguments=[['-d'], [LaunchConfiguration('rviz_cfg')]]),
    ]


def generate_launch_description():

    config_rviz = os.path.join(
        get_package_share_directory('rtabmap_launch'), 'launch', 'config', 'rgbd.rviz'
    )
    # 튠 yaml 세대 폴더 — config/<세대> 가 있으면 그것, 없으면 M2 계열 alice_m2 · 그 외(빈 값 포함) alice_m1 (파일 이름은 같다)
    gen = _config_generation(os.path.join(get_package_share_directory('rtabmap_launch'), 'config'))

    return LaunchDescription([

        # Arguments
        ## 모드 선택
        DeclareLaunchArgument('localization', default_value='true', description='true: 기존 DB로 위치추정 모드, false: 매핑 모드'),
        DeclareLaunchArgument('force_3dof', default_value='true', description='true: 평면(3DoF) 강제 — 로봇 탑재 시 사용. 손으로 들고 테스트할 땐 false'),
        DeclareLaunchArgument('rtabmap_params',
                              default_value=os.path.join(get_package_share_directory('rtabmap_launch'),
                                                         'config', gen, 'rtabmap_params.yaml'),
                              description='rtabmap/rgbd_odometry 코어 파라미터 튠 yaml (노드별 평면 맵, 값은 문자열로 정규화)'),
        DeclareLaunchArgument('detection_rate', default_value='',
                              description='loop closure 감지율 [Hz]. 빈 값(기본)=yaml 의 Rtabmap/DetectionRate. '
                                          'GPU 경합 시(라이프롱 스택 노트북 구동) 1 권장'),
        DeclareLaunchArgument('memory_thr', default_value='0',
                              description='Rtabmap/MemoryThr — WM 노드 수 상한(0=무제한). localization 에서 상한을 두면 LTM 퇴출·재소환이 '
                                          '전체 재최적화를 불러 맵이 움직인다(alice_navigation lifelong README) — 0 유지. '
                                          '3.29 의 350 권장은 철회(2026-10-02)'),
        DeclareLaunchArgument('rtabmap_threads', default_value='0',
                              description='rtabmap의 OpenCV/PCL/BLAS 스레드 풀 상한. '
                                          '0=제한 없음(코어 수만큼 = 상류 기본). CPU 예산이 있는 '
                                          '배포에선 4 권장 — 코어 수가 아니라 예산에서 유도한 값이라 '
                                          'Orin/Thor 이식 가능 (setup 3.44)'),
        DeclareLaunchArgument('rtabmap_arena_max', default_value='0',
                              description='rtabmap 노드의 glibc MALLOC_ARENA_MAX. '
                                          '0=미적용(glibc가 범위 밖으로 무시 = 상류 기본). '
                                          '메모리 성장 대책은 4 — khronos 검증 처방과 동일 (setup 3.78)'),

        ## GUI ON / OFF
        DeclareLaunchArgument('rtabmap_viz', default_value='true', description='Launch RTAB-Map UI (optional).'),
        DeclareLaunchArgument('rviz',        default_value='true', description='Launch RVIZ (optional).'),

        ## odom tf 보정
        DeclareLaunchArgument('odom_correction', default_value='true', description='loop closing 상황에서 odom tf 옮길건지 말건지 선택하는 변수'),

        DeclareLaunchArgument('use_sim_time', default_value='false', description='Use simulation (Gazebo) clock if true'),
        DeclareLaunchArgument('launch_odometry', default_value='',   # 빈 값 = false (외부 EKF odom)
                              description='rgbd_odometry 실행 여부. bag 재생 검증(odom이 bag에 있음)이면 false'),
        DeclareLaunchArgument('subscribe_odom_info', default_value='',
                              description='odom_info 구독. bag 재생 검증(미수록)이면 false'),
        DeclareLaunchArgument('log_level',    default_value='info', description="ROS logging level (debug, info, warn, error)."),

        # Config files
        DeclareLaunchArgument('cfg',      default_value='',                        description='RTAB-Map config file path (*.ini).'),
        DeclareLaunchArgument('gui_cfg',  default_value='~/.ros/rtabmap_gui.ini',  description='Configuration path of rtabmap_viz.'),
        DeclareLaunchArgument('rviz_cfg', default_value=config_rviz,               description='Configuration path of rviz2.'),

        DeclareLaunchArgument('frame_id',       default_value='base_footprint',    description='기준 프레임 (카메라 런치가 base_footprint->camera_link tf 발행)'),
        DeclareLaunchArgument('map_frame_id',   default_value='map',               description=''),
        DeclareLaunchArgument('map_topic',      default_value='map',               description=''),
        DeclareLaunchArgument('publish_tf_map', default_value='true',              description=''),
        DeclareLaunchArgument('namespace',      default_value='rtabmap',           description=''),
        DeclareLaunchArgument('database_path',  default_value=os.path.join(MAP_DIR, 'orbbec_rtabmap.db'),
                              description='맵 DB 경로 (매핑 모드는 시작 시 삭제 후 새로 생성, localization 모드는 로드). 예: database_path:=~/.aeirobot/maps/slam/field_x.db'),
        DeclareLaunchArgument('qos', default_value='2', description='구독 QoS: 2=BestEffort(라이브 카메라), 1=Reliable(bag 재생 — 드랍 방지)'),
        DeclareLaunchArgument('topic_queue_size', default_value='10',              description=''),
        DeclareLaunchArgument('sync_queue_size',  default_value='10',              description=''),
        DeclareLaunchArgument('wait_for_transform', default_value='0.2',           description=''),
        DeclareLaunchArgument('rtabmap_args',   default_value='',                  description='Can be used to pass RTAB-Map\'s parameters or other flags like --udebug'),
        DeclareLaunchArgument('launch_prefix',  default_value='',                  description=''),
        DeclareLaunchArgument('initial_pose',   default_value='',                  description=''),
        DeclareLaunchArgument('odom_sensor_sync', default_value='false',           description=''),

        DeclareLaunchArgument('approx_sync', default_value='true', description='rgb/depth 근사 시간동기화 (enable_frame_sync 완벽하면 false 가능)'),

        # 외부 오도매트리 (sim/EKF): 기본 'odom'(상대 = VO 출력 /rtabmap/odom, 종전 동작).
        # launch_odometry:=false 와 함께 /odometry/filtered 등 절대 토픽 지정
        DeclareLaunchArgument('odom_topic', default_value='',
                              description='rtabmap odom 입력. 기본은 VO(rgbd_odometry) 출력. '
                                          '외부 odom(robot_localization EKF)이면 launch_odometry:=false 와 함께 지정'),
        DeclareLaunchArgument('ground_truth_topic', default_value='',
                              description='시뮬 정답 자세 Odometry 토픽. 주면 맵 노드마다 정답 자세를 DB 에 남긴다 '
                                          '(Isaac M1 /aeirobot/sim/gt_odom, M2 /aeirobot/odometry_gt). 비우면 끔(실물)'),
        DeclareLaunchArgument('scan_cloud_topic', default_value='',
                              description='라이다 점군 입력(scan_cloud). 비우면 카메라만(종전). M2 = /m2/scan_cloud (m2_scan_merge)'),
        DeclareLaunchArgument('scan_cloud_is_2d', default_value='false',
                              description='scan_cloud 를 2D 스캔(x·y)으로 볼지. M2 는 dToF 가 섞인 3D 라 false'),
        DeclareLaunchArgument('odom_frame_id', default_value='',
                              description='비우면 odom 토픽(종전). 프레임을 주면 rtabmap 이 odom 을 TF 로 읽고(토픽 구독 안 함) '
                                          '링크 분산은 아래 두 값 — EKF 의 twist 공분산(자이로 잡음)을 링크 공분산으로 쓰지 않게'),
        DeclareLaunchArgument('odom_tf_linear_variance', default_value='',
                              description='odom_frame_id 를 줄 때 노드 간 링크 위치 분산 [m²]. 비면 rtabmap 기본(0.001)'),
        DeclareLaunchArgument('odom_tf_angular_variance', default_value='',
                              description='odom_frame_id 를 줄 때 노드 간 링크 방향 분산 [rad²]. 비면 rtabmap 기본(0.001)'),

        # RGB-D 토픽 — 빈 값(기본)이면 camera 프리셋 (orbbec: /camera/*, zed: /aeirobot/vslam_*)
        DeclareLaunchArgument('rgb_topic',         default_value='', description='빈 값 = camera 프리셋'),
        DeclareLaunchArgument('depth_topic',       default_value='', description='빈 값 = camera 프리셋'),
        DeclareLaunchArgument('camera_info_topic', default_value='', description='빈 값 = camera 프리셋'),
        DeclareLaunchArgument('rgbd_images_topic', default_value='',
                              description='카메라 여러 대의 rgbdx_sync 출력(RGBDImages). 빈 값 = rgb/depth 1대 (종전). '
                                          'M2 는 alice_m2/m2_rtabmap.launch.py 가 채운다'),

        # imu (use_imu:=true → 카메라 내장 IMU 활성화 + madgwick 필터로 orientation 추정 → VO 중력 정렬)
        DeclareLaunchArgument('use_imu',          default_value='',             description='카메라 내장 IMU를 VO 중력 정렬에 사용 (imu_filter_madgwick 패키지 필요). 빈 값 = orbbec+VO 일 때만 true'),
        DeclareLaunchArgument('imu_topic',        default_value='/rtabmap/imu',  description='orientation이 채워진 IMU 토픽 (madgwick 필터 출력)'),
        # 기본 = use_imu. 빈 값이면 프리셋 적용 뒤 launch_setup 에서 use_imu 값을 따른다
        # (DeclareLaunchArgument 의 default 는 선언 시점에 굳어 프리셋 전 값 '' 을 잡는다).
        DeclareLaunchArgument('wait_imu_to_init', default_value='', description='빈 값 = use_imu 와 동일'),

        # 카메라 드라이버
        DeclareLaunchArgument('launch_camera', default_value='', description='카메라 드라이버 포함 실행 여부 (이미 켜져 있으면 false). 빈 값 = camera 프리셋'),

        # 카메라 종류 — sim/실물과 별개 축. 빈 인자를 프리셋·odom 기본값으로 여기서 채운다.
        # 이 OpaqueFunction 이 아래 노드/include 보다 먼저 와야 한다 (IfCondition·remap 이 그 값을 읽는다).
        DeclareLaunchArgument('camera', default_value=_CAMERA_DEFAULT,
                              description='orbbec | zed (토픽·드라이버만 바뀜, odom 소스는 별개). 기본 = env AEIROBOT_CAMERA, 없으면 zed'),
        OpaqueFunction(function=_apply_camera_preset),
    ] + _orbbec_camera_include() + [
        OpaqueFunction(function=launch_setup)
    ])


def _orbbec_camera_include():
    """Gemini 드라이버 — 인자 한 벌·장착 TF 는 aeirobot_orbbec_camera gemini_camera (매니저 camera 프로세스와 공유).
    launch_camera 는 프리셋이 채운다(orbbec=true, zed=false). 매니저 아래선 false 로 넘어온다."""
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('aeirobot_orbbec_camera'), 'launch', 'gemini_camera.launch.py')),
            launch_arguments={'use_imu': LaunchConfiguration('use_imu')}.items(),
            condition=IfCondition(LaunchConfiguration('launch_camera')),
        ),
    ]
