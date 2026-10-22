"""TeamRobot 학습한 정책 재생 (train.py 와 같고 Isaac Lab 3.0 RSL-RL 재생 진입점을 씀).

    cd TeamRobot/IsaacLab
    ~/pa-course/IsaacLab-6.1/.venv/bin/python train.py --task TeamRobot-Drive-Direct --num_envs 64 --max_iterations 300 --viz none
    재생: play.py 같은 인자 (+ --checkpoint latest)

로그·체크포인트: ./logs/rsl_rl/teamrobot_drive/<시각>/
"""

import os
import sys

import warp as wp

wp.config.enable_backward = False

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import teamrobot_isaac  # noqa: E402,F401  (gym 등록)

from isaaclab_rl.entrypoints import run_play_cli, run_train_cli  # noqa: E402

if __name__ == "__main__":
    argv = sys.argv[1:]
    if "--rl_library" not in argv:
        argv = ["--rl_library", "rsl_rl"] + argv
    play = os.path.basename(sys.argv[0]).startswith("play")
    raise SystemExit((run_play_cli if play else run_train_cli)(argv))
