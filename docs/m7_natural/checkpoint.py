import json,subprocess,sys
from pathlib import Path
p=Path('../../run/task.json')
d=dict(task='§95 原双洞低成本均匀前端',plan_sha='47b0641c779595bd4aa4b59ac3ce81c4030eac37',git_sha=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),completed=['预注册','输入校验'],active=sys.argv[1],inputs=['m4_deskew_ws/run','9d54bb16c'],results='见~/m7_natural_ws/run/serial.log',remaining='验证及归档',failure='',fixes='0/1',next_command='tail ~/m7_natural_ws/run/serial.log')
if len(sys.argv)>2:d.update(json.loads(sys.argv[2]))
p.write_text(json.dumps(d,ensure_ascii=False))
subprocess.run(['python3','/home/jian/classic_plan_ws/docs/workflow/resume.py','--save',p],check=True)
