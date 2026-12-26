import json,subprocess,sys
from pathlib import Path
p=Path('../../run/task.json')
d=dict(task='§97 真实局部表面',plan_sha='92ea588f3b66b673de74dfc7e184bed7e50c9310',git_sha=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),completed=['预注册','输入校验'],active=sys.argv[1],inputs=['m4_deskew_ws/run','381191b2c'],results='见~/m4_chart_ws/run/serial.log',remaining='验证及归档',failure='',fixes='0/1',next_command='tail ~/m4_chart_ws/run/serial.log')
if len(sys.argv)>2:d.update(json.loads(sys.argv[2]))
p.write_text(json.dumps(d,ensure_ascii=False))
subprocess.run(['python3','/home/jian/classic_plan_ws/docs/workflow/resume.py','--save',p],check=True)
