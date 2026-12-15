"""Launch isolated child processes; never mutate the caller's shell."""
import argparse
import os
from pathlib import Path
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
DEFAULTS = {
    'perception': str(ROOT / '.conda/perception'),
    'ros': '/usr',
}
# Preserve desktop/session access but never inherit Python, ROS, Conda or loader paths.
PASSTHROUGH = ('HOME', 'USER', 'LOGNAME', 'LANG', 'LC_ALL', 'LC_CTYPE', 'TERM',
               'DISPLAY', 'WAYLAND_DISPLAY', 'XAUTHORITY', 'XDG_RUNTIME_DIR',
               'DBUS_SESSION_BUS_ADDRESS', 'CUDA_VISIBLE_DEVICES')


def clean_environment(profile):
    env = {key: os.environ[key] for key in PASSTHROUGH if key in os.environ}
    env.update(PATH='/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin',
               PYTHONNOUSERSITE='1', PIPER_SPAD_ROOT=str(ROOT), PIPER_SPAD_PROFILE=profile)
    return env


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('profile', choices=DEFAULTS)
    parser.add_argument('--check', action='store_true', help='Check selected runtime without starting hardware')
    parser.add_argument('--shell', action='store_true', help='Open child Bash without user startup files')
    parser.add_argument('command', nargs=argparse.REMAINDER, help='Use -- before the command')
    args = parser.parse_args()
    command = args.command
    # REMAINDER captures profile-following options; normalize documented forms.
    if command == ['--check']: args.check=True; command=[]
    if command == ['--shell']: args.shell=True; command=[]
    if command[:1] == ['--']: command=command[1:]
    if sum((args.check, args.shell, bool(command))) != 1:
        parser.error('Choose --check, --shell, or -- COMMAND [ARGS...]')
    if args.profile == 'ros' and os.environ.get('PIPER_SPAD_ROS_PREFIX'):
        parser.error('PIPER_SPAD_ROS_PREFIX is retired; ROS uses /usr/bin/python3')
    prefix = Path(os.environ.get('PIPER_SPAD_'+args.profile.upper()+'_PREFIX', DEFAULTS[args.profile])).expanduser().resolve()
    if args.profile != 'ros' and not (prefix/'bin/python').is_file():
        parser.error(f'Missing interpreter: {prefix}/bin/python')
    env=clean_environment(args.profile)
    env['PIPER_SPAD_ENV_PREFIX']=str(prefix)
    env['PYTHONPATH']=str(ROOT/'common/src')
    if args.profile=='ros':
        env['PYTHONPATH'] += ':'+str(ROOT/'ros2/src')
    if args.profile=='perception':
        env['PYTHONPATH'] += ':'+str(ROOT/'perception/src')
    if args.profile=='perception':
        configured=os.environ.get('PIPER_SPAD_CONDA_SH')
        if configured:
            conda_sh=Path(configured).expanduser()
        else:
            conda_bin=os.environ.get('CONDA_EXE') or shutil.which('conda')
            if not conda_bin:
                # 子进程环境被刻意清理过，可能看不到用户 shell 中的 conda。
                # 如果目标环境已经存在，直接把它的 bin 放到 PATH 即可运行，
                # 不需要再次激活 Conda；这也支持无 Conda 命令的部署机。
                if (prefix/'bin/python').is_file():
                    env['PATH']=str(prefix/'bin')+':'+env['PATH']
                    setup=''
                    conda_sh=None
                else:
                    parser.error('找不到 conda；请设置 PIPER_SPAD_CONDA_SH 或 PIPER_SPAD_CONDA_BIN')
            else:
                try:
                    base=subprocess.check_output([conda_bin,'info','--base'],text=True,stderr=subprocess.DEVNULL).strip()
                except (OSError,subprocess.CalledProcessError):
                    parser.error('无法通过 conda info 获取 Conda 根目录；请设置 PIPER_SPAD_CONDA_SH')
                conda_sh=Path(base)/'etc/profile.d/conda.sh'
        if conda_sh is not None:
            if not conda_sh.is_file(): parser.error(f'Missing Conda activation: {conda_sh}')
            env['PIPER_SPAD_CONDA_SH']=str(conda_sh)
            setup='source "$PIPER_SPAD_CONDA_SH"\nconda activate "$PIPER_SPAD_ENV_PREFIX"\n'
    if args.profile=='ros':
        setup=''
        env.pop('PYTHONNOUSERSITE', None)  # Match normal system Python, including user-installed SDK.
        if not Path('/opt/ros/humble/setup.bash').is_file(): parser.error('ROS Humble is not installed')
        # Domain 87 is a development default, not a claim of security isolation.
        # Preserve an explicitly configured ROS environment.  The project
        # override variables remain available, while the old hard-coded
        # domain 87 must not silently isolate the measurement process from the
        # official Piper driver (commonly running on domain 0).
        env['ROS_DOMAIN_ID']=os.environ.get('PIPER_SPAD_ROS_DOMAIN_ID',os.environ.get('ROS_DOMAIN_ID','87'))
        localhost=os.environ.get('PIPER_SPAD_ROS_LOCALHOST_ONLY',os.environ.get('ROS_LOCALHOST_ONLY','1'))
        if localhost not in ('0','1'): parser.error('PIPER_SPAD_ROS_LOCALHOST_ONLY must be 0 or 1')
        env['ROS_LOCALHOST_ONLY']=localhost
        env['ROS_LOG_DIR']=str(ROOT/'runs/ros-logs')
        setup += 'source /opt/ros/humble/setup.bash\n'
        configured_driver=os.environ.get('PIPER_SPAD_PIPER_ROS_WS')
        if configured_driver:
            driver=Path(configured_driver).expanduser().resolve()
        else:
            candidates=(ROOT/'external/src/piper_ros',ROOT.parent/'piper_ros')
            driver=next((path for path in candidates if (path/'install/local_setup.bash').is_file()),candidates[0]).resolve()
        driver_setup=driver/'install/local_setup.bash'
        if not driver_setup.is_file(): parser.error(f'Missing compiled piper_ros overlay: {driver_setup}')
        env['PIPER_SPAD_DRIVER_OVERLAY']=str(driver_setup)
        setup+='source "$PIPER_SPAD_DRIVER_OVERLAY"\n'
        setup+='export PATH="$PIPER_SPAD_ENV_PREFIX/bin:$PATH"\n'
    if args.profile=='ros' and command and command[0] in ('python', 'python3'):
        command[0]='/usr/bin/python3'
    if args.check: command=['/usr/bin/python3' if args.profile=='ros' else 'python',str(ROOT/'environments/check.py')]
    if args.shell:
        env['PS1']=f'(piper-{args.profile}) \\w\\$ '
        command=['/bin/bash','--noprofile','--norc','-i']
    # Positional arguments, not interpolated shell code, preserve spaces and literals.
    completed=subprocess.run(['/bin/bash','--noprofile','--norc','-c',
                              'set -e\n'+setup+'exec "$@"','piper-spad',*command],env=env)
    return completed.returncode

if __name__=='__main__': sys.exit(main())
