# TeamRobot 6WD 로버 하판 조립 모델

FreeCAD 1.1.4로 만든 6륜 로버 하판 조립 모델입니다.
- 실제 STEP 형상: DYNAMIXEL, Jetson Orin Nano
- 공식 치수로 만든 단순화 형상: OpenCR, TFmini Plus, LB-012

모터는 **브래킷 없이 하판에 직접** 체결합니다. 하판 위 좌우에는 **높이 80, 두께 7의 벽**이 있습니다.
모델 전체는 `build_rover.py` 하나로 다시 만들 수 있습니다. 검증 결과와 미확정 사항은 [design_review.md](design_review.md)에 정리되어 있습니다.

![미리보기](preview.png)

## 1. 산출물

| 파일 | 내용 |
|---|---|
| `TeamRobot_6WD_Chassis.FCStd` | 편집 가능한 조립 모델 (약 15 MB). 스프레드시트 `Params`로 주요 치수와 배치를 조정 |
| `TeamRobot_6WD_Chassis.step` | 조립 STEP (약 65 MB, 최상위 부품 90개, 솔리드 1566개). 재가져오기 검사 통과 |
| `build_rover.py` | 모델 생성, 검증, STEP 내보내기, 미리보기 스크립트 |
| `verify_outputs.py` | 별도 프로세스에서 FCStd 열기, 파라미터 갱신, STEP 재가져오기를 검사 |
| `run_build.sh` | 두 스크립트를 순서대로 실행 (SIGKILL 시 1회 재시도) |
| `build_rover.log`, `verify_outputs.log`, `build_report.json` | 실행 로그와 수치 결과 (배치 bbox, 간섭, 간격, 구멍 정렬 등) |
| `preview.png` | 2x2 합성 (위 사시도, 아래 사시도, 위 평면, 아래 평면) |
| `preview_top.png`, `preview_bottom.png` | 상단 사시도, 하단 사시도 |
| `preview_plan_top.png`, `preview_plan_bottom.png`, `preview_front.png` | 평면(위·아래), 정면 |
| `design_review.md` | 치수·방향·간섭 검증, 실제/단순화 형상 구분, 추가 확인 항목 |

> STEP 파일이 65 MB입니다. GitHub는 50 MB를 넘으면 경고하고 100 MB부터 거부하므로, 저장소에 올릴 때는 Git LFS를 고려하세요.

## 2. 실행 방법

```bash
cd TeamRobot/6WD_Chassis
./run_build.sh          # 약 4분, 메모리 최대 약 3.5 GB
```

수동으로 실행하려면:

```bash
S=$(mktemp -d); mkdir -p $S/fchome
cd $S && FREECAD_USER_HOME=$S/fchome QT_QPA_PLATFORM=offscreen \
  ~/Application/FreeCAD_1.1.4-Linux-x86_64-py311.AppImage /path/to/build_rover.py
# 이어서 verify_outputs.py 도 같은 방식으로 실행
```

- **FreeCAD 버전**: 1.1.4 (AppImage `~/Application/FreeCAD_1.1.4-Linux-x86_64-py311.AppImage`, Python 3.11).
  - `/usr/bin/freecad`와 `freecadcmd`는 0.21.2라서 1.1 파일을 제대로 열지 못합니다. 사용하지 않습니다.
  - FreeCAD 모듈은 시스템 Python에서 쓸 수 없습니다.
- `QT_QPA_PLATFORM=offscreen`은 GUI 모듈을 쓰되 창을 띄우지 않는 설정입니다. 색상·표시 상태 저장과 이미지 저장에 필요합니다.
- `FREECAD_USER_HOME`은 사용자 FreeCAD 설정과 분리하기 위한 것입니다.
- 결과는 `build_rover.log`에서 확인합니다.
- STEP 경로는 환경 변수 `TEAMROBOT_DXL_STEP`, `TEAMROBOT_JETSON_STEP`으로 바꿀 수 있습니다. 지정하지 않으면 `./STEP/` → 이 폴더 → `~/Downloads` 순으로 찾습니다.
- 이 PC에서는 원인 불명의 SIGKILL(종료 코드 137)이 가끔 발생합니다. OOM 기록은 없고, 다시 실행하면 정상 완료됩니다. `run_build.sh`는 이 경우에만 1회 재시도합니다.

## 3. 사용한 STEP 파일

작업 디렉터리에는 STEP 파일이 없어서 홈 디렉터리를 검색했고, `~/Downloads`에서 두 파일만 찾았습니다.
두 파일은 **읽기만** 하며, 실행 전후 SHA-256이 같은지 확인합니다.

| 부품 | 파일 | 크기 | 실제 내용 |
|---|---|---|---|
| DYNAMIXEL | `~/Downloads/XW430.N105.I105.STP` | 1,132,153 B | **XW430** (방수형, N105 혼, I105 아이들러, WEIPU 커넥터). XM430-W210-T가 아님 |
| Jetson Orin Nano | `~/Downloads/Jetson_Orin_Nano_DevKit_3D_STEP_Model/P3766-P3768SKU4-P3767ENVELOPE.stp` | 74,004,141 B | **개발자 키트 전체** (캐리어 P3768, 모듈 P3767, 방열판·팬, 하부 프레임 375-0137), 솔리드 1393개 |

- **OpenCR 1.0, TFmini Plus, LB-012 배터리는 STEP 파일이 없었습니다.** 공식 자료의 외형 치수로 만든 단순화 참조 형상입니다 (출처: design_review.md 7절).
- **모터 STEP 주의**: XW430과 XM430은 케이스 외형(28.5 x 46.5 x 34)과 출력축 위치가 같습니다. 하지만 측면 탭 구멍 위치, 혼 돌출량, 커넥터 위치가 다릅니다.
  - 모터 외형과 배치에만 XW430 STEP을 씁니다.
  - **하판의 모터 체결 구멍, 혼 면, 커넥터 위치는 XM430 공식 도면값**으로 설계했습니다.
  - ROBOTIS의 XM430 STEP으로 교체하는 것을 권장합니다.

## 4. 좌표계와 배치

- 원점: 하판 중심, **하판 윗면 Z = 0** (하판은 Z −9 ~ 0)
- +X = 로버 오른쪽 (좌우 250), +Y = 로버 전방 (전후 270), +Z = 위 (오른손 좌표계)
- 하판: 250 (X) x 270 (Y) x 9 단일 솔리드, 중심 대칭

| 부품 | 위치 (mm) | 비고 |
|---|---|---|
| BasePlate | X ±125, Y ±135, Z −9 ~ 0 | 아래 "하판 구멍" 참고 |
| SideWall_L / R | X −95 ~ −88 / 88 ~ 95, Y ±135, Z 0 ~ 80 | 두께 7, 높이 80, 하판 전체 길이. **모터 나사홀 안쪽**. 벽마다 M3x12 4개로 아래에서 고정 |
| Motor_L1 / L2 / L3 | 출력축 중심 (−109, +100 / 0 / −100, −23.25) | 눕힘. 출력축은 −X (왼쪽 바깥). 측면이 하판 아랫면(Z −9)에 직접 닿음 |
| Motor_R1 / R2 / R3 | 출력축 중심 (+109, +100 / 0 / −100, −23.25) | 눕힘. 출력축은 +X (오른쪽 바깥) |
| 모터 고정 나사 (모터당 4개) | (±103, ±115) x (축 Y −4, −28) | 하판 윗면 카운터보어 Ø5.5 x 3 + M2.5x8 렌치볼트 → XM430 측면 탭 |
| OpenCR_Bottom | 중심 (0, 0), Z −32.7 ~ −13.8 | 부품면이 아래. M3 스페이서 8 + PH M3x8 4개 |
| TFmini_Front | X ±17.5, Y 111 ~ 132, Z −30.5 ~ −12 | 렌즈면이 +Y (하판 앞 끝에서 3 mm 안쪽). Lidar_Bracket으로 고정 |
| Jetson_Top | X ±51.5, Y −129.4 ~ −38.5, Z 0 ~ 34.8 | 하부 프레임째 고정. I/O는 뒤(−Y), 방열 배기는 좌우. 코너 클램프 4개 |
| Battery_1 / 2 | 중심 (0, −10) / (0, 35), Z 3 ~ 29 | 긴 변이 X 방향. 크래들과 벨크로 스트랩 2개씩 |
| OpenCR_Top | 중심 (0, 95.5), Z 4.8 ~ 23.7 | 부품면이 위. DXL 커넥터 변이 앞 |
| WheelRef_* (참조) | 혼 면 \|X\| 128부터 바깥으로 폭 20, Ø65, 중심 Z −23.25 | **바퀴 치수 미확정, 참조용** |

전체 크기(바퀴 참조 Ø65 x 20 기준)는 약 296 (X) x 270 (Y)입니다. 높이는 지면에서 벽 위까지 약 135.75입니다.

**하판 구멍** (모든 위치는 스케치 구속 = `Params` 수식):

| 구멍 | 개수 | 규격 |
|---|---:|---|
| 모터 M2.5 통과 | 24 | Ø2.9 + 윗면 카운터보어 Ø5.5 x 3 |
| 벽 M3 통과 | 8 | Ø3.4 + 아랫면 카운터보어 Ø6.5 x 3.4 |
| 윗면 M3 탭 | 16 | Ø2.5 x 7 (상단 OpenCR, Jetson 클램프, 배터리 크래들) |
| 아랫면 M3 탭 | 6 | Ø2.5 x 7 (하단 OpenCR, 라이다 브래킷) |
| 케이블 장공 | 2 | 30 x 12, 위치 (±70, −20) |
| 모터 커넥터 회피 홈 | 6 | 아랫면, 깊이 1 |

## 5. 모델 구조 (FCStd 트리)

```
Params                         스프레드시트 (LIVE 파라미터 + 측정 상수 + 스크립트 전용 값)
Chassis/BasePlate              PartDesign Body: PlateOutline -> PlatePad -> 구멍·카운터보어·장공·회피 홈 스케치 8개 + Pocket 8개
Chassis/Side_Walls/SideWall_L,R  PartDesign Body: 외곽 스케치 -> Pad(WallH) -> 아랫면 M3 탭 Pocket (모두 Params 수식)
Motors/Motor_L1..R3            App::Link -> STEP_Originals 의 DYNAMIXEL 루트 (원본 형상 그대로, 배치는 Link Placement)
Bottom_Components              OpenCR_Bottom, TFmini_Front
Top_Components                 Jetson_Top (App::Link -> Jetson STEP 루트), OpenCR_Top, Battery_1, Battery_2
Mounting_Brackets              Lidar_Bracket, Jetson_Clamp_*, Battery_Cradle_*, Battery_Strap_*   (모터 브래킷 없음)
Fasteners/FS_*                 나사 64개 (M2.5x8 렌치볼트 24, M3x12 렌치볼트 8, M3 스페이서 8, PH M3x8 22, PH M2x6 2)
Reference                      WheelRef_*, ShaftDir_* (출력축 방향 빨간 화살표), TFmini_FOV_Display
Reference/Clearance_Zones      접근·배기·시야·커넥터·나사 공구 여유 공간 41개 (숨김, 간섭 검사용)
STEP_Originals                 가져온 STEP 원본 (숨김, 수정 금지)
DesignNotes                    설계 메모
```

- 부품을 하나의 솔리드로 합치지 않고 객체별로 유지했습니다. 각 객체의 설명(Label2)에 상태를 적었습니다 (STEP / 단순화 / 설계 제안).
- STEP 내보내기 때는 App::Link를 같은 이름의 App::Part로 감쌉니다. 그래서 STEP 안에서도 `Motor_L1`, `Jetson_Top` 등의 이름이 유지됩니다.

## 6. 설계 파라미터

### LIVE (FreeCAD 스프레드시트 `Params`)
B열 값을 바꾸고 재계산하면 하판 구멍과 해당 부품이 함께 움직입니다.
`verify_outputs.py`에서 확인한 동작:
- MotorPitch 100 → 90: 모터, 모터 나사, 하판 M2.5 구멍 16개가 이동하고, 벽 고정 구멍 8개가 모터 사이 구간으로 이동합니다.
- PlateW 250 → 260: 하판 폭과 모터 위치가 함께 바뀝니다.

| 이름 | 값 | 상태 | 의미 |
|---|---:|---|---|
| PlateW / PlateL / PlateT | 250 / 270 / 9 | 지시서 | 하판 치수 |
| WallH / WallT | 80 / 7 | 지시서 | 좌우 벽 높이와 두께 |
| WallInnerX | 88 | 설계 제안 | 벽 안쪽 면 \|X\| (바깥 면 = 95). 모터 나사 축(\|X\| 103)에서 8 mm |
| MotorPitch | 100 | 설계 제안 | 모터 축 전후 간격 (축 Y = +P, 0, −P) |
| HornOutset | 3 | 가정 | XM430 혼 면이 하판 측면보다 바깥으로 나온 거리 (바퀴-하판 틈) |
| WheelD / WheelW | 65 / 20 | **가정 (미확정)** | 바퀴 참조 형상 전용 |
| OcrBotX / OcrBotY | 0 / 0 | 설계 제안 | 하단 OpenCR 중심 |
| OcrTopX / OcrTopY | 0 / 95.5 | 설계 제안 | 상단 OpenCR 중심 |
| JetX / JetRearY | 0 / −129 | 설계 제안 | Jetson 프레임 중심 X, 뒤쪽 바깥면 Y |
| Bat1X, Bat1Y / Bat2X, Bat2Y | 0, −10 / 0, 35 | 설계 제안 | 배터리 중심 |
| LidarX / LidarRecess | 0 / 3 | 설계 제안 | TFmini 렌즈면 X, 앞 가장자리에서 들어간 거리 |
| DxlHornFace | 19 | 공식 도면 | XM430 HN12-N101 혼 면 로컬 Z (케이스 앞면 + 2). **수정 금지** |
| DxlCaseHalfX | 14.25 | STEP 측정 | 케이스 반폭 = 눕혔을 때 축 높이. **수정 금지** |

### SCRIPT 전용 (`build_rover.py` 상단, 바꾸면 스크립트 재실행)

| 이름 | 값 | 의미 |
|---|---:|---|
| MOTOR_SCREW_L / MOTOR_CB_D, MOTOR_CB_H | 8 / 5.5, 3 | 모터 나사 M2.5 길이, 하판 윗면 카운터보어 (물림 = 8 − (9 − 3) = 2.0) |
| CONN_RELIEF | 1 | 하판 아랫면 모터 커넥터 회피 홈 깊이 |
| WALL_SCREW_L / WALL_CB_D, WALL_CB_H / WALL_TAP_DEPTH | 12 / 6.5, 3.4 / 10 | 벽 고정 M3 길이, 하판 아랫면 카운터보어, 벽 탭 깊이 (물림 6.4) |
| TOOL_D | 10 | 나사 공구 접근 여유 지름 (검사용) |
| TAP_DEPTH | 7 | 하판 M3 탭(또는 인서트) 깊이 |
| STANDOFF_L / STANDOFF_STUD | 8 / 6 | OpenCR M3 수-암 스페이서 |
| JCLAMP, CRADLE, SLOTS | 딕셔너리 | Jetson 클램프, 배터리 크래들, 케이블 장공 |
| XM430, OPENCR, TFMINI, BATTERY | 딕셔너리 | 공식 자료 치수 (출처는 design_review.md 7절) |

PlateT를 바꾸면 부품 위치는 따라오지만, 나사 길이와 카운터보어 깊이는 스크립트를 다시 실행해야 맞습니다.

## 7. 미확정 치수와 설계 가정 (요약)

자세한 목록은 [design_review.md 9절](design_review.md#9-추가로-측정확인해야-할-항목)에 있습니다.

1. **모터**: 하판 직접 체결은 XM430 실물의 측면 탭 위치와 깊이(도면값: 축에서 4·28 mm 아래, 앞면에서 11·23 mm, DP3.0 max)에 전적으로 의존합니다. 실물로 확인하기 전에는 하판을 가공하지 마세요. 커넥터 위치는 도면 축척 근사입니다.
2. **벽**: 높이와 두께는 지시값입니다. 위치(안쪽 면 |X| 88), 고정 방식(아래에서 M3 4개), 재질은 설계 제안입니다.
3. **바퀴**: 지름·폭·허브·혼 체결 방식 모두 미정이며, Ø65 x 20은 참조용입니다.
   - 축 간격 100 기준으로 지름 95 이하여야 인접 바퀴와 닿지 않습니다.
   - 아래쪽 커넥터 플러그를 고려하면 지름 68.5 이상을 권장합니다.
4. **하판 재질과 나사산 방식**(탭 / 열압입 인서트 / 너트)이 미정입니다. 모델은 M3 탭 드릴 Ø2.5입니다.
5. **브래킷류**(라이다 브래킷, Jetson 클램프, 배터리 크래들·스트랩)와 케이블 장공은 **설계 제안(시제품용)** 입니다.
6. **OpenCR**: 부품 높이와 커넥터 위치는 도면 축척 근사입니다. 상단 OpenCR 나사는 PH M3x8로 가정했습니다.
7. **배터리**: 커넥터와 케이블 위치는 미확인(+X 끝면 가정)입니다. **직렬/병렬은 결정하지 않았습니다.**
8. **TFmini**: 수평으로 달면 시야 아래쪽 가장자리가 약 0.48–0.80 m 앞에서 지면에 닿습니다 (Ø65 가정).

## 8. 검증 결과 (요약)

| 항목 | 결과 |
|---|---|
| 하판 250 x 270 x 9, 단일 유효 솔리드, 부피 = 예상값 | 통과 |
| 좌우 벽 높이 80, 두께 7, 길이 270, 하판 윗면 위 | 통과 |
| 모터 6 (좌 3, 우 3), OpenCR 2, 배터리 2, Jetson 1, TFmini 1 | 통과 |
| 모든 모터 출력축이 하판과 평행하고 좌측 −X, 우측 +X를 향함 | 6/6 통과 |
| **모터 나사홀과 벽** | 나사 축 ~ 벽 면 최소 8.0 mm, 카운터보어 가장자리 ~ 벽 5.25 mm, 나사 위 공구 공간(Ø10 x 100) 24곳 모두 비어 있음 |
| 구멍 정렬 (하판 M2.5 ↔ XM430 도면 탭, 벽 탭 ↔ 하판, OpenCR ↔ 스페이서 ↔ 하판, TFmini ↔ 브래킷) | 편차 0.000 mm |
| 윗면 막힌 구멍과 아랫면 막힌 구멍 | 가장자리 간 최소 5.01 mm (같은 축에 없음) |
| 실제 부품 90개 전체 쌍 간섭 | **0건** (나사 물림 64건 모두 설계 길이와 일치) |
| 여유 공간 41개 | 모두 비어 있음 (모터 위쪽 커넥터 6개는 하판에 가려 사용 불가로 확인) |
| FCStd 다시 열기, 재계산 오류 없음, 파라미터 변경 시 모델 갱신 | 통과 (`verify_outputs.log` 22/22) |
| STEP 재가져오기: 이름 90개, 솔리드 1566개, 부품별 부피, bbox | 통과 |
