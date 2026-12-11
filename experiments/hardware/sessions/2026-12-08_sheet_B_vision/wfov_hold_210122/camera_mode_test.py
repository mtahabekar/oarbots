"""Temporary camera-only mode comparison; original arguments/parameters are saved for restore."""
import argparse,json,os,signal,subprocess,time
from pathlib import Path
import yaml
p=argparse.ArgumentParser();p.add_argument('action',choices=['start','restore']);p.add_argument('--robot',choices=['blue','silver'],required=True);p.add_argument('--state',type=Path,required=True);a=p.parse_args()
ws=Path.home()/'fabric_ws'; exe=str(ws/'install/azure_kinect_ros_driver/lib/azure_kinect_ros_driver/node')
folder=a.state;folder.mkdir(parents=True,exist_ok=True)
def cameras():
 result=[]
 for path in Path('/proc').glob('[0-9]*/cmdline'):
  try: argv=[x.decode() for x in path.read_bytes().split(b'\0') if x]
  except (OSError,UnicodeDecodeError):continue
  if argv and argv[0]==exe:result.append((int(path.parent.name),argv))
 return result
if a.action=='start':
 if (folder/'original_argv.json').exists():raise SystemExit('Original state already saved: restore it before another start')
 current=cameras()
 if len(current)!=1:raise SystemExit(f'Expected one camera process, got {len(current)}')
 pid,argv=current[0];index=argv.index('--params-file')+1
 original=Path(argv[index]);raw=original.read_text();(folder/'original.yaml').write_text(raw)
 argv[index]=str(folder/'original.yaml');(folder/'original_argv.json').write_text(json.dumps(argv))
 config=yaml.safe_load(raw);changed=0
 for node in config.values():
  if isinstance(node,dict) and 'depth_mode' in node.get('ros__parameters',{}):
   node['ros__parameters']['depth_mode']='WFOV_2X2BINNED';changed+=1
 if changed!=1:raise SystemExit(f'Expected one camera mode, got {changed}')
 (folder/'wfov.yaml').write_text(yaml.safe_dump(config,sort_keys=False))
 command=list(argv);command[index]=str(folder/'wfov.yaml');unit='fabric-camera-mode-test'
else:
 command=json.loads((folder/'original_argv.json').read_text());unit='fabric-camera-recovery'
subprocess.run(['systemctl','--user','is-active','--quiet','fabric-stack'],check=True)
for service in ['fabric-camera-mode-test','fabric-camera-recovery']:
 if subprocess.run(['systemctl','--user','is-active','--quiet',service]).returncode==0:
  subprocess.run(['systemctl','--user','stop',service],check=True)
for pid,argv in cameras():
 os.kill(pid,signal.SIGINT)
 end=time.monotonic()+12
 while any(p==pid for p,_ in cameras()) and time.monotonic()<end:time.sleep(.1)
 if any(p==pid for p,_ in cameras()):raise SystemExit('Camera did not exit; no replacement started')
env={'RMW_IMPLEMENTATION':'rmw_cyclonedds_cpp','ROS_DOMAIN_ID':'17','CYCLONEDDS_URI':f'file://{ws}/run/cyclonedds.xml','ROS_LOG_DIR':str(ws/'run/ros_log'),'DISPLAY':':2','__GLX_VENDOR_LIBRARY_NAME':'nvidia','__NV_PRIME_RENDER_OFFLOAD':'1','__VK_LAYER_NV_optimus':'NVIDIA_only'}
args=['systemd-run','--user','--quiet','--collect',f'--unit={unit}','-p','BindsTo=fabric-stack.service','-p','After=fabric-stack.service','-p','KillMode=control-group','-p','TimeoutStopSec=15','-p',f'StandardOutput=append:{folder}/{a.action}.log','-p',f'StandardError=append:{folder}/{a.action}.log']
args += [f'--setenv={k}={v}' for k,v in env.items()]
args += ['bash','-c',f'source /opt/ros/jazzy/setup.bash; source {ws}/install/setup.bash; exec "$@"','camera',*command]
subprocess.run(args,check=True)
print(f'{a.robot}: {a.action} camera-only service {unit}; original settings saved in {folder}',flush=True)
