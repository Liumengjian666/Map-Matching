import json,subprocess,sys
from pathlib import Path
p=Path('../../run/task.json')
d=dict(task='§100 室内HDL公平对照',plan_sha='0be88a2527591d1ca1dc5529233759c2fbfff562',git_sha=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),completed=['接管','输入校验'],active=sys.argv[1],inputs=['m4_r9_ws/run','6d6868e25'],results='见~/hdl_indoor_ws/run/serial.log',remaining='验证及归档',failure='',fixes='0/1',next_command='tail ~/hdl_indoor_ws/run/serial.log')
if len(sys.argv)>2:d.update(json.loads(sys.argv[2]))
p.write_text(json.dumps(d,ensure_ascii=False))
subprocess.run(['python3','/home/jian/classic_plan_ws/docs/workflow/resume.py','--save',p],check=True)
