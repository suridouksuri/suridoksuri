# η³-Clothoid Planner v3.2 → v3.3 변경점

파일: `eta3clothoid_v3_1_planner.py` (클래스 `Eta3ClothoidPlannerV3`)

## 배경 — 실기체 브링업 중 발견된 결함 (2026-07-03)

RPi5 + ArduPilot 실기체 비행에서 offboard_node가 경로추종을 한 번도
시작하지 못했다. launch 로그의 증거:

```
[offboard_node-2] numpy/lib/function_base.py:1085: RuntimeWarning: divide by zero encountered in true_divide
[offboard_node-2]   b = (dx2 - dx1) / (dx1 * dx2)
...
[offboard_node-2] [Eta3ClothoidPlannerV3] WARNING: NR pos residual 0.500m is large. ...
```

`function_base.py:1085` 는 `np.gradient(f, x)`의 비균일 간격 분기로,
**x(=경로 호길이 s)에 연속 중복값이 있을 때만** divide-by-zero가 난다.

## 근본 원인

미션 WP 목록에 **이륙점 수직 상방의 천이고도 WP** (같은 N,E, 고도만 다른
WP)가 포함되면:

1. `wps_2d`에서 두 WP가 동일점 → 해당 segment의 chord = 0
2. `_clothoid_sample` + affine 보정이 **완전히 동일한 경로점 2개** 생성
   (경로 맨 앞, s=0에 두 점)
3. 고도 보간 `np.interp`가 ds=0 구간에서 고도 점프
4. 하류(offboard_node)의 `np.gradient(pos, s)` → divide-by-zero → **NaN 궤적**
5. NaN setpoint는 FC가 전량 거부 → 경로추종 미개시

재현 및 회귀 테스트: `tests/test_eta3_v3_degenerate_wp.py`

## 변경 사항

### 1. 2D 퇴화 WP 병합 (입력 검증)

`plan()` 진입 시 수평거리 `min_wp_chord`(기본 0.1 m) 미만의 연속 WP를
직전 WP에 병합한다. 고도는 **나중 WP 값**을 채택한다(순항 경로는 상승
완료 고도에서 시작). 병합 발생 시 경고를 출력한다.

병합 후 WP가 2개 미만이면(전 WP가 한 지점) 명확한 `ValueError`.

> 설계 원칙: **수직 상승 구간은 2D planner가 표현할 수 없다.**
> 이륙 → 천이고도 상승은 상위 상태기계(이륙/천이 로직)가 담당하고,
> planner에는 순항 경로 WP만 넣어야 한다.

### 2. s strictly increasing 보장 (출력 안전망)

최종 경로 조립 후 `ds ≤ 1e-9`인 중복점을 제거하고 wp 마크를 살아남는
점으로 재매핑한다. 어떤 입력에서도 `np.gradient(f, s)`가 NaN을 만들 수
없다.

### 3. 경고 print에 `flush=True`

`ros2 launch` 하에서 stdout이 파이프 블록 버퍼링되어 planner 경고가
프로세스 종료 시점(Ctrl-C)에야 보이던 문제. 경고성 print에 flush를 적용.
(노드 쪽에서는 `PYTHONUNBUFFERED=1` 또는 launch `emulate_tty=True` 병행 권장)

### 4. 생성자 파라미터 추가

```python
Eta3ClothoidPlannerV3(..., min_wp_chord=0.1)   # 2D 퇴화 판정 임계 (m)
```

기존 호출부는 수정 불필요 (기본값 하위호환).

## 주의 — fc_ros 포팅 복사본 동기화

실기체 `fc_ros` 패키지의 offboard_node에는 이 planner의 **포팅 복사본**
(영문 메시지)이 들어 있다. 본 v3.3 수정을 그 복사본에도 반영해야
실기체에서 효력이 있다. 적용 절차는
`project_rpi5_mc_bringup/session_log.md` 참조.
