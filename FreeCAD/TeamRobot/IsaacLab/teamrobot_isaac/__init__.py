"""TeamRobot 6WD 로버 + RM-X52 (손목 롤) Isaac Lab 3.0 자산·과제.

이 패키지를 import 하면 과제가 gym 에 등록된다 (진입점은 문자열이라 앱 실행 전에 import 해도 됨).
"""

import gymnasium as gym

from . import agents

gym.register(
    id="TeamRobot-Drive-Direct",
    entry_point=f"{__name__}.drive_env:TeamRobotDriveEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.drive_env_cfg:TeamRobotDriveEnvCfg",
        "rsl_rl_cfg_entry_point": f"{agents.__name__}.rsl_rl_ppo_cfg:TeamRobotDrivePPORunnerCfg",
        "default_agent": "rsl_rl",
    },
)
