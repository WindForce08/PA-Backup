import importlib.machinery, importlib.util, json, sys
loader = importlib.machinery.SourceFileLoader('nl_drive', '/home/pa31/GIT/LogiCat/src/turtlebot3_manipulation_bringup/scripts/nl_drive')
spec = importlib.util.spec_from_loader('nl_drive', loader); m = importlib.util.module_from_spec(spec); loader.exec_module(m)
cases = [
 ('앞으로 30센티 가줘', 'forward 0.30 m'), ('뒤로 20cm 가', 'backward 0.20 m'), ('왼쪽으로 90도 돌아', 'turn_left 90 deg'),
 ('오른쪽으로 반 바퀴 돌아줘', 'turn_right 180 deg'), ('앞으로 50cm 가고 오른쪽으로 45도 돌아', 'forward 0.50 m, turn_right 45 deg'),
 ('조금만 후진해', 'backward 0.20 m'), ('좌회전', 'turn_left 90 deg'), ('한 바퀴 돌아', 'REJECT'), ('멈춰', 'stop'),
 ('사진 찍어줘', 'REJECT'), ('앞으로 2미터 가', 'REJECT'), ('move forward 40 centimeters then turn left 30 degrees', 'forward 0.40 m, turn_left 30 deg'),
 ('뒤로 10센티 갔다가 오른쪽으로 돌아', 'backward 0.10 m, turn_right 90 deg'), ('직진 1미터', 'forward 1.00 m')]
ok = 0; times = []
for s, exp in cases:
    steps, took = m.interpret(s, 'qwen3:4b', 'http://127.0.0.1:11434/api/chat'); times.append(took)
    reason = m.check(s, steps); got = 'REJECT' if reason else m.describe(steps)
    ok += got == exp
    print(f"{'OK ' if got == exp else 'BAD'} {took:4.1f}s  {s:38s} -> {m.describe(steps)}" + (f'  [거부: {reason}]' if reason else '') + ('' if got == exp else f'   (expected {exp})'))
print(f'{ok}/{len(cases)} as expected; latency median {sorted(times)[len(times)//2]:.1f} s, max {max(times):.1f} s')
