import json,subprocess,sys
from pathlib import Path
p=Path('../../run/task.json')
d=dict(task='§98 连续表面',plan_sha='59a3162e2a08270f0e35c999cf2dc5dc84097ca7',git_sha=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),completed=['接管','输入校验'],active=sys.argv[1],inputs=['m4_deskew_ws/run','0878a1f33'],results='见~/m4_cont_ws/run/serial.log',remaining='验证及归档',failure='',fixes='0/1',next_command='tail ~/m4_chart_ws/run/serial.log')
if len(sys.argv)>2:d.update(json.loads(sys.argv[2]))
p.write_text(json.dumps(d,ensure_ascii=False))
subprocess.run(['python3','/home/jian/classic_plan_ws/docs/workflow/resume.py','--save',p],check=True)
