# RPi5 MC 브링업 — 세션 로그

> ⚠ 이 파일은 저장소에 커밋해 유지한다. 직전 세션의
> `project_rpi5_mc_bringup/` 및 `session_log.md`는 저장소에 push되지 않아
> 세션 종료와 함께 **유실**되었다 (원격 브랜치
> `claude/offboard-node-flight-debug-*`도 삭제됨). 이후 세션 산출물은 반드시
> 이 디렉터리에 기록하고 push할 것.

---

## 2026-07-03 — offboard 미개시 / 3m 호버 후 40초 착륙 원인 분석

### 비행 증상 (launch 로그 기준, ArduPilot + MAVROS + Docker)

1. `offboard_node`가 "불러와지지 않는 것처럼" 보임 — 시작 후 **약 47초간
   무출력** (10:50:08 launch → 10:50:55 첫 출력)
2. 첫 출력이 numpy `RuntimeWarning: divide by zero` 4종 → 직후 ARM 요청
3. ARM 0.56초 뒤 `AUTO.TAKEOFF 요청 -> CLIMBING`, 이후 **어떤 상태 전이
   로그도 없음**
4. 기체는 약 3.2 m(local z)까지 상승 후 호버, ARM 후 약 32초에 하강 시작,
   약 46초에 착지·disarm
5. planner 경고(`NR pos residual 0.500m`)는 **Ctrl-C 후에야** 출력됨
6. 지상 대기(disarmed) 중 local z가 1.96 → 0.65 m로 **약 1.3 m 드리프트**

### 원인 분석 (증거 → 결론)

#### A. [확정·재현됨] 변경한 WP가 NaN 궤적을 만들어 경로추종이 불가능했다

- numpy 경고 위치(`function_base.py:1085`)는 `np.gradient(f, x)`의
  비균일 간격 분기 — **x에 연속 중복값(ds=0)이 있을 때만** 발생.
- 이번에 변경한 항목이 "목표천이고도 + WP 2곳"이라는 점에서, 천이고도
  WP가 **이륙점 수직 상방(같은 N,E, 고도만 다름)** 에 놓인 것으로 추정.
- 시뮬레이터 저장소의 동일 planner(`Eta3ClothoidPlannerV3`)로 **재현
  성공**: 수직상승 WP 입력 → 경로 맨 앞(s=0)에 완전 중복점 2개 생성 →
  `np.gradient(pos, s)`에서 비행 로그와 동일한 divide-by-zero 경고 +
  **NaN** 발생. (`vtol_sim/tests/test_eta3_v3_degenerate_wp.py`)
- NaN이 섞인 setpoint는 MAVROS/ArduPilot이 전량 무시한다 → CLIMBING 이후
  유도가 전혀 걸리지 않음 → **offboard(경로추종)가 한 번도 시작되지 못한
  직접 원인**.
- `NR pos residual 0.500m` 경고도 같은 퇴화 지오메트리로 NR이 수렴하지
  못한 결과 (부수 증상).

#### B. [확정] 로그가 안 보인 것은 stdout 블록 버퍼링 + 초기 계획 지연

- 증거: planner의 raw `print()` 경고가 Ctrl-C(프로세스 종료 = flush)
  후에야 출력됨. `ros2 launch` 하에서 stdout이 파이프로 연결되면 Python이
  블록 버퍼링을 쓴다. rclpy logger 출력만 실시간으로 보였음.
- 47초 무출력 구간은 죽은 게 아니라 **NR planning 계산 중** (RPi5에서
  clip 3회 재시도 × 60 iter × 수치 야코비안 — 퇴화 WP로 수렴 실패 시
  최악 경로를 탐). "가끔만 불러와진다"는 인상은 (계산시간 변동 + 버퍼링)
  조합이 원인.

#### C. [유력] 3m 호버·미도달은 이륙고도/판정고도 불일치 + local z 드리프트

- 이륙(CommandTOL 또는 TAKEOFF)은 명령한 고도까지만 오른다. 호버 고도
  3.2 m는 이륙 명령 고도가 ~3 m였다는 뜻 — **변경한 목표천이고도가 이륙
  명령에는 반영되지 않았을 가능성**.
- CLIMBING → 다음 상태 판정이 local z 기준이면: 지상에서 z가 0.65~1.96 m
  를 오가는 드리프트(±1.3 m)가 실측됨 → 고도 판정 자체가 부정확.
- 결과: 판정 미충족으로 CLIMBING에서 영구 대기 (또는 다음 상태로 갔어도
  A의 NaN setpoint로 유도 불가) → 호버 지속.
- 40초 후 착륙의 주체는 로그만으로 미확정: ① node 내부 타임아웃 →
  LAND (print 버퍼링으로 로그 안 보였을 수 있음) ② ArduPilot failsafe
  (GCS/배터리). → **FC dataflash 로그에서 해당 시각 MODE 변경/failsafe
  이벤트 확인 필요.**

#### D. [유력] 50% lift-up 실패는 ARM→TAKEOFF 레이스

- 로그상 ARM 요청 0.56초 뒤 TAKEOFF 요청. ArduCopter는 arm 직후 모터
  스풀업/EKF 정착 전 takeoff 명령을 거부할 수 있다. **ack 확인·재시도가
  없으면** 거부가 그대로 "안 뜸"이 된다.
- 참고: `AUTO.TAKEOFF`, `OFFBOARD`는 PX4 전용 모드 문자열. ArduPilot은
  `GUIDED` + CommandTOL + SET_POSITION_TARGET_LOCAL_NED 스트리밍이 정석.

### 이 저장소에서 완료한 수정 (planner v3.3)

`vtol_sim_checkpoint1_1/vtol_sim/path_planning/eta3clothoid_v3_1_planner.py`

1. 2D 퇴화 WP(수평거리 < 0.1 m) 자동 병합 + 경고 (고도는 나중 WP 채택)
2. 출력 경로 s strictly increasing 보장 (중복점 제거 안전망) → 어떤
   입력에서도 `np.gradient` NaN 불가
3. 경고 print `flush=True`

상세: `path_planning/eta3clothoid_planner_CHANGES_v3_3.md`
회귀 테스트: `tests/test_eta3_v3_degenerate_wp.py` (기존
`test_checkpoint1.py` 포함 전체 통과 확인)

### ▶ 다음 실기체 작업 전 RPi(fc_ros)에 적용할 체크리스트

fc_ros 소스는 이 저장소에 없으므로(RPi/도커 이미지 내), 아래를 순서대로
적용한다.

- [ ] **planner 복사본 동기화**: offboard_node에 포팅된
      Eta3ClothoidPlannerV3에 v3.3 수정(위 1·2·3) 반영
- [ ] **미션 WP 정리**: 천이고도 WP를 planner 입력에서 제거. 이륙 →
      천이고도 상승은 상태기계가 CommandTOL(alt=**목표천이고도**)로 수행.
      planner에는 순항 WP만 전달. (planner 입력의 첫 WP 고도 = 천이고도)
- [ ] **이륙 명령 고도 = 목표천이고도** 일치 확인 (이번 비행은 3 m까지만
      올라감 — 이륙 명령이 구 값/기본값이었는지 확인)
- [ ] **preflight 궤적 검증 후 ARM**: plan() 결과에 대해
      `np.isfinite(전 배열)` + s 단조증가 + 잔차 임계 검사. 실패 시 ARM
      거부하고 즉시 로그. (NaN 궤적으로 이륙하는 일이 다시는 없도록)
- [ ] **ARM/TAKEOFF 시퀀스**: ARM ack 확인 → ≥2 s 대기(스풀업) →
      CommandTOL ack 확인, 거부 시 1 s 간격 재시도(최대 5회) → 50% 실패
      해소
- [ ] **고도 판정 소스 교체**: local z 대신
      `mavros/global_position/rel_alt`(또는 이륙 순간 z를 기준점으로 한
      상대고도) 사용, 도달 마진 ±0.5 m
- [ ] **모드 문자열**: ArduPilot용 `GUIDED` 사용 확인 (`AUTO.TAKEOFF`/
      `OFFBOARD`는 PX4 전용). setpoint는 GUIDED에서
      `setpoint_raw/local` 스트리밍
- [ ] **로그 가시화**: launch에서 각 Node에 `output='screen'`,
      `emulate_tty=True`, env `PYTHONUNBUFFERED=1`. 상태 전이는 print가
      아닌 `get_logger().info()` 사용
- [ ] **FC dataflash 로그 확인**: 이번 비행의 40초 시점 MODE 변경 주체
      확인 (node LAND 명령 vs failsafe). failsafe였다면 FS_GCS_ENABLE,
      배터리 임계 점검
- [ ] 지상 테스트: 프로펠러 제거 상태에서 launch → ARM 거부/승인,
      상태 전이 로그, setpoint 스트림(`ros2 topic hz`, NaN 여부) 확인 후
      비행 재시도

## 2026-07-03 (2) — 쿼드 직선 검증 경로 (ETA3 배제, 이륙고도 10 m)

증명 비행을 위해 planner 요인을 완전히 배제하는 최소 구성.

### 추가된 코드

- `vtol_sim/path_planning/straight_line_planner.py` — `StraightLinePlanner`
  - WP 간 3D 직선 + ds 간격 샘플링, curvature=0, NR/최적화 없음
    (RPi5에서 계획시간 ~1 ms — 기존 47초 무출력 구간 소멸)
  - s는 3D 호 길이 → 수직 상승 WP도 유효, np.gradient NaN 구조적 불가
  - 시뮬레이터 등록명: `--planner straight`
  - 테스트: `tests/test_straight_line_planner.py`

### RPi(fc_ros) 적용 절차 — 쿼드 검증 비행

1. **planner 교체**: `straight_line_planner.py`를 fc_ros의 planner 모듈
   위치(eta3 포팅본 옆)에 복사하고 import 경로만 맞춘다.
   offboard_node에서:
   ```python
   # from ... import Eta3ClothoidPlannerV3      ← 주석 처리
   from ....straight_line_planner import StraightLinePlanner
   self.planner = StraightLinePlanner(ds=1.0)   # 기존 Eta3...(...) 대체
   ```
2. **이륙고도 10 m 일치** (지난 비행은 3 m에서 멈춤):
   - CommandTOL(이륙 명령) altitude = **10.0**
   - CLIMBING 완료 판정 임계 = **9.5 m** (마진 0.5), 판정 소스는
     `mavros/global_position/rel_alt` (local z는 ±1.3 m 드리프트 실측)
3. **WP 목록** (`[N, E, h(+up)]`, h는 이륙점 기준 상대고도):
   - 첫 WP = `[0.0, 0.0, 10.0]` — 이륙 완료 지점. **지면 WP([0,0,0])나
     수직상승 WP를 planner에 넣지 않는다** (상승은 CommandTOL 담당).
   - 이후 순항 WP 전부 h=10.0 유지. 검증용 예:
     `[0,0,10] → [30,0,10] → [30,20,10]` (전방 30 m, 우측 20 m)
4. **launch**:
   ```bash
   PYTHONUNBUFFERED=1 ros2 launch fc_ros phase2.launch.py vehicle_type:=mc
   ```
5. **비행 전 지상 확인** (프로펠러 제거):
   - offboard_node 시작 즉시 planning 로그가 보이는지 (버퍼링 해소 확인)
   - `ros2 topic echo /mavros/setpoint_raw/local` 등 setpoint 토픽에
     NaN이 없는지, `ros2 topic hz`로 스트림 주기(≥10 Hz) 확인
   - ARM ack → 2 s → CommandTOL(10 m) ack 확인 로그가 찍히는지

### 판단 근거 요약 (한 줄)

**offboard가 안 걸린 진범은 "천이고도 WP(이륙점 수직 상방) → 중복
경로점 → NaN 궤적"이고, 로그가 안 보인 건 stdout 버퍼링, 3 m 호버는
이륙고도 불일치 + local z 드리프트, 50% 실패는 ARM→TAKEOFF 레이스다.**

---

## 2026-07-06 — 세션 마감 기록 (미적용 상태로 비행 종료)

### 현재 상태 (사실 그대로)

- **2026-07-03 비행은 위 수정·체크리스트를 하나도 적용하지 못한 채
  종료되었다.** RPi/도커의 fc_ros는 결함이 있던 당시 상태 그대로다.
- 이 저장소(브랜치 `claude/offboard-node-flight-debug-2s7i6n`)에는
  아래가 완료·검증되어 있다:
  1. planner v3.3 — 2D 퇴화 WP 병합 + s 단조 보장 (NaN 궤적 원인 제거),
     회귀 테스트 포함
  2. `StraightLinePlanner` — 쿼드 검증용 직선 planner (계획 ~1 ms),
     `--planner straight`, 테스트 포함
  3. 본 파일의 원인 분석 + RPi(fc_ros) 적용 체크리스트 2벌
     (§2026-07-03, §2026-07-03 (2))
- 시뮬레이터 도메인 전체 테스트 통과 확인:
  `test_checkpoint1.py`, `test_eta3_v3_degenerate_wp.py`,
  `test_straight_line_planner.py`

### 다음 세션 재개 지점

1. RPi 호스트에서
   `git clone -b claude/offboard-node-flight-debug-2s7i6n <repo>` (또는 pull)
2. §2026-07-03 (2)의 "RPi(fc_ros) 적용 절차" 1→5단계 수행
   (planner 교체, 이륙고도 10 m 일치, WP 3점, PYTHONUNBUFFERED,
   프로펠러 제거 지상 확인)
3. 성공 시 §2026-07-03 체크리스트의 나머지 항목(ack 재시도, rel_alt
   판정 등)을 본 비행 구성에 반영

### 저장 규칙 관련 메모

- 사용자가 "저장 규칙을 변경했다"고 알렸으나, 원격 전 브랜치(7/3 이후
  신규 커밋 없음)·로컬 작업트리·CLAUDE.md·사용자 설정에서 변경된 규칙을
  **찾지 못했다** (변경이 이 저장소/환경에 반영되지 않은 것으로 보임).
- 따라서 본 기록은 종전 규칙(이 디렉터리에 기록, 작업 브랜치에 push)을
  따랐다. **새 규칙이 다른 위치/브랜치/형식을 요구하면 다음 세션에서
  이 기록을 그 규칙에 맞게 이관할 것.** 규칙은 루트 `CLAUDE.md`에
  명문화해 두어야 세션 간 유실되지 않는다.
