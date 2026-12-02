"""Launcher integration tests: no models, simulation app, or ROS nodes started."""
import json
import os
from pathlib import Path
import subprocess
import unittest
ROOT=Path(__file__).resolve().parents[1]
RUN=ROOT/'environments/run.sh'
class EnvironmentTests(unittest.TestCase):
    def test_profiles_discard_foreign_environment(self):
        for profile in ('ros','perception'):
            with self.subTest(profile=profile):
                env=dict(os.environ, PYTHONPATH='/tmp/foreign-python',PYTHONHOME='/tmp/foreign-home',
                         LD_LIBRARY_PATH='/tmp/foreign-libs',AMENT_PREFIX_PATH='/tmp/foreign-ros',
                         CMAKE_PREFIX_PATH='/tmp/foreign-cmake',ROS_DISTRO='foreign',
                         CONDA_PREFIX='/tmp/foreign-conda',VIRTUAL_ENV='/tmp/foreign-venv',
                         BASH_ENV='/tmp/foreign-bash-env')
                # PYTHONHOME also affects the launcher's system Python: runner must sanitize it first.
                result=subprocess.run([str(RUN),profile,'--check'],env=env,text=True,capture_output=True)
                self.assertEqual(result.returncode,0,result.stderr+result.stdout)
                self.assertEqual(json.loads(result.stdout)['state'],'PASS')
    def test_ocr_profile_removed(self):
        result=subprocess.run([str(RUN),'ocr','--check'],capture_output=True,text=True)
        self.assertNotEqual(result.returncode,0)
        self.assertIn('invalid choice',result.stderr)

    def test_perception_has_no_legacy_site_packages(self):
        result=subprocess.run([str(RUN),'perception','--','python','-c',
            'import sys,json; print(json.dumps(sys.path))'],capture_output=True,text=True)
        self.assertEqual(result.returncode,0,result.stderr)
        paths=json.loads(result.stdout)
        self.assertFalse(any('env_perception' in p or '.venv_ocr' in p for p in paths))

    def test_ros_uses_system_python(self):
        result=subprocess.run([str(RUN),'ros','--check'],capture_output=True,text=True)
        self.assertEqual(result.returncode,0,result.stderr+result.stdout)
        report=json.loads(result.stdout)
        self.assertEqual(report['python'],'/usr/bin/python3')
        self.assertEqual(report['prefix'],report['base_prefix'])

    def test_arguments_and_exit_status(self):
        literal='space $HOME `echo invalid` "quotes"'
        result=subprocess.run([str(RUN),'ros','--','python','-c',
            'import sys; print(sys.argv[1]); sys.exit(7)',literal],capture_output=True,text=True)
        self.assertEqual(result.returncode,7,result.stderr)
        self.assertEqual(result.stdout.strip(),literal)
    def test_nested_mujoco_domain_preserved(self):
        env = dict(os.environ, PIPER_SPAD_ROS_DOMAIN_ID='95')
        wrapper = str(ROOT / 'mujoco/env.sh')
        result = subprocess.run([wrapper, wrapper, '/usr/bin/python3', '-c',
            'import os; print(os.environ["ROS_DOMAIN_ID"])'], env=env,
            capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(result.stdout.strip(), '95')

    def test_localhost_override(self):
        env=dict(os.environ,PIPER_SPAD_ROS_LOCALHOST_ONLY='0',PIPER_SPAD_ROS_DOMAIN_ID='0')
        result=subprocess.run([str(RUN),'ros','--','python','-c',
            'import os;print(os.environ["ROS_LOCALHOST_ONLY"],os.environ["ROS_DOMAIN_ID"])'],env=env,text=True,capture_output=True)
        self.assertEqual(result.returncode,0,result.stderr)
        self.assertEqual(result.stdout.strip(),'0 0')
        env['PIPER_SPAD_ROS_LOCALHOST_ONLY']='invalid'
        result=subprocess.run([str(RUN),'ros','--check'],env=env,text=True,capture_output=True)
        self.assertNotEqual(result.returncode,0)

    def test_missing_environment_fails(self):
        env=dict(os.environ,PIPER_SPAD_PIPER_ROS_WS='/tmp/nonexistent-piper-spad-workspace')
        result=subprocess.run([str(RUN),'ros','--check'],env=env,capture_output=True,text=True)
        self.assertNotEqual(result.returncode,0)
        self.assertIn('Missing compiled piper_ros overlay',result.stderr)
if __name__=='__main__': unittest.main()
