import json,subprocess,sys
from pathlib import Path
p=Path('../../run/task.json')
d=dict(task='§99 HDL运动补偿公平性',plan_sha='5fe8470266f9769af0e96f09465073230b6f7483',git_sha=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),completed=['接管','输入校验'],active=sys.argv[1],inputs=['m4_deskew_ws/run','c530a2c5e'],results='见~/hdl_deskew_ws/run/serial.log',remaining='验证及归档',failure='',fixes='0/1',next_command='tail ~/m4_chart_ws/run/serial.log')
if len(sys.argv)>2:d.update(json.loads(sys.argv[2]))
p.write_text(json.dumps(d,ensure_ascii=False))
subprocess.run(['python3','/home/jian/classic_plan_ws/docs/workflow/resume.py','--save',p],check=True)
