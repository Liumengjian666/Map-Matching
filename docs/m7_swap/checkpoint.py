import json,subprocess,sys
from pathlib import Path
p=Path('../../run/task.json')
d=dict(task='§93 M1/M7 交换测次双洞',plan_sha='89bd48a04434766b78e60d4b1644df8107de77fc',git_sha=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),completed=['预注册','输入校验'],active=sys.argv[1],inputs=['m4_swap_ws/run','fa5a7f194'],results='见~/m7_swap_ws/run/serial.log',remaining='验证及归档',failure='',fixes='0/1',next_command='tail ~/m7_swap_ws/run/serial.log')
if len(sys.argv)>2:d.update(json.loads(sys.argv[2]))
p.write_text(json.dumps(d,ensure_ascii=False))
subprocess.run(['python3','/home/jian/classic_plan_ws/docs/workflow/resume.py','--save',p],check=True)
