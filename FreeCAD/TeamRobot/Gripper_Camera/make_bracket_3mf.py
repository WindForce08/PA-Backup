#!/usr/bin/env python3
"""집게 카메라 브래킷 STL -> Bambu Studio 3MF (+ --check: Bambu Studio CLI 슬라이스 검사)

STL/GripperCam_Bracket.stl (make_gripper_cam_bracket.py 가 출력 자세로 저장: -Z 쪽 귀판 바깥면이 베드) 을
3MF/GripperCam_Bracket.3mf 로 만든다. 3MF 작성 함수와 출력 설정은 6WD 차체와 같은 것을 쓴다
(../6WD_Chassis/make_print_3mf.py, print_profile_X2D_PLA_Matte.json: X2D 0.4, 0.20mm, PLA Matte, 외벽 5, 채움 40%).
위쪽 귀판 아래가 떠 있으므로 이 객체만 서포트(트리 자동)를 켠다. 차체 쪽 파일은 읽기만 한다.

사용: python3 make_bracket_3mf.py           3MF 만들기
      python3 make_bracket_3mf.py --check   + 슬라이스 -> 3MF/slice_report.txt (경고도 실패)
"""
import glob, importlib.util, json, os, subprocess, sys, tempfile, time

HERE = os.path.dirname(os.path.abspath(__file__))
CHASSIS = os.path.join(HERE, '..', '6WD_Chassis')
NAME = 'GripperCam_Bracket'
STL = os.path.join(HERE, 'STL', NAME + '.stl')
OUT = os.path.join(HERE, '3MF')

sys.dont_write_bytecode = True            # 차체 폴더에 __pycache__ 를 만들지 않음
spec = importlib.util.spec_from_file_location('chassis_3mf', os.path.join(CHASSIS, 'make_print_3mf.py'))
m3 = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m3)
m3.SUPPORT = {NAME}                       # 이 객체만 서포트 켬


def check(path):
    app = os.environ.get('BAMBU') or (sorted(glob.glob(os.path.expanduser('~/Application/BambuStudio*.AppImage'))) or [None])[-1]
    assert app and os.path.exists(app), 'Bambu Studio AppImage 를 찾지 못함 (환경 변수 BAMBU)'
    with tempfile.TemporaryDirectory() as td:
        r = subprocess.run([app, '--slice', '0', '--outputdir', td, path], capture_output=True, text=True, timeout=900)
        rj = os.path.join(td, 'result.json')
        res = json.load(open(rj)) if os.path.exists(rj) else {}
    code = res.get('return_code', r.returncode)
    lines = [f'Bambu Studio CLI 슬라이스 검사 ({os.path.basename(app)}, {time.strftime("%Y-%m-%d %H:%M:%S")})',
             '설정: ../6WD_Chassis/print_profile_X2D_PLA_Matte.json (X2D 0.4, 0.20mm Standard, PLA Matte, 외벽 5, 채움 40%), 서포트 트리(자동)',
             f'{os.path.basename(path)}: {res.get("error_string", "result.json 없음")} (코드 {code})']
    ok = code == 0
    for pl in res.get('sliced_plates', []):
        g = sum(f['total_used_g'] for f in pl.get('filaments', []))
        t = pl.get('total_predication', 0)
        lines.append(f'  판 {pl["id"]}: {int(t // 3600)}h {int(t % 3600 // 60)}m, 필라멘트 {g:.1f} g'
                     + (f'  경고: {pl["warning_message"]}' if pl.get('warning_message') else '  경고 없음'))
        ok &= not pl.get('warning_message')
    open(os.path.join(OUT, 'slice_report.txt'), 'w', encoding='utf-8').write('\n'.join(lines) + '\n')
    print('\n'.join(lines))
    return ok


def main():
    os.makedirs(OUT, exist_ok=True)
    profile = open(os.path.join(CHASSIS, 'print_profile_X2D_PLA_Matte.json'), 'rb').read()
    v, t = m3.read_stl(STL)
    m3.check_closed(NAME, t)
    lo, hi = m3.bbox(v)
    parts = {NAME: dict(verts=v, tris=t, lo=lo, hi=hi)}
    pos = m3.layout([[NAME]], parts)
    p = os.path.join(OUT, NAME + '.3mf')
    m3.write_3mf(p, 'TeamRobot 집게 카메라 브래킷', [('집게 카메라 브래킷', pos)], parts, profile)
    print(f'{os.path.basename(p)}: 베드 {hi[0] - lo[0]:.1f} x {hi[1] - lo[1]:.1f}, 높이 {hi[2] - lo[2]:.1f} ({os.path.getsize(p) / 1e3:.0f} kB)')
    if '--check' in sys.argv:
        sys.exit(0 if check(p) else 1)


if __name__ == '__main__':
    main()
