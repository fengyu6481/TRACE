import pathlib,subprocess,shlex,json
p=pathlib.Path('E:/robot engineer/TRACE/offboard/nav_baseline_1115');out=pathlib.Path((p/'last_repair_dir.txt').read_text());w='/mnt/e/robot engineer/TRACE/offboard/nav_baseline_1115'
env='source /opt/ros/humble/setup.bash; source /home/ubuntu/ros2_ws/install/setup.bash; export PYTHONPATH=/home/ubuntu/ros2_ws/src/trace/trace_autonomy:${PYTHONPATH}; '
commands={'computer_tests.log':env+'/usr/bin/python3 '+shlex.quote(w+'/test_transport_regressions.py'),'geometry_tests.log':'/usr/bin/python3 '+shlex.quote(w+'/test_region_geometry.py'),'depth_validation.log':env+'/usr/bin/python3 '+shlex.quote(w+'/optimize_depth_transport.py')}
for name,cmd in commands.items():
 r=subprocess.run(['wsl','-d','TRACE-Humble','--exec','bash','--noprofile','--norc','-c',cmd],text=True,capture_output=True,encoding='utf-8',errors='replace',timeout=30)
 (out/name).write_text(r.stdout+r.stderr,encoding='utf-8');print(name,'exit',r.returncode,(r.stdout+r.stderr)[-1600:]);assert r.returncode==0

