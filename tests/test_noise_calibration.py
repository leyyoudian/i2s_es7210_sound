import os
import pathlib
import subprocess
from msvc import VCVARS, CL

ROOT = pathlib.Path(__file__).resolve().parents[1]


def test_quiet_profile_rejection_timer_and_boot(tmp_path):
    output = subprocess.check_output(f'cmd /c ""{VCVARS}" >nul && set"', text=True)
    env = os.environ.copy()
    env.update(line.split('=', 1) for line in output.splitlines() if '=' in line)
    executable = tmp_path / 'noise_calibration.exe'
    subprocess.run([str(CL), '/nologo', '/utf-8', '/std:c11', '/W4',
                    '/I'+str(ROOT/'main/doa'),
                    str(ROOT/'main/doa/noise_calibration.c'),
                    str(ROOT/'tests/test_noise_calibration_main.c'), '/Fe:'+str(executable)],
                   check=True, env=env, cwd=tmp_path)
    subprocess.run([str(executable)], check=True)
