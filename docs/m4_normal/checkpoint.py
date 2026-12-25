import json,subprocess,sys
from pathlib import Path
p=Path('../../run/task.json')
d=dict(task='§96 子格高度消融',plan_sha='e4fdf1a6ce4f1358903c0922978934c47707b6df',git_sha=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),completed=['预注册','输入校验'],active=sys.argv[1],inputs=['m4_deskew_ws/run','92e317cc2'],results='见~/m4_height_ctrl_ws/run/serial.log',remaining='验证及归档',failure='',fixes='0/1',next_command='tail ~/m4_height_ctrl_ws/run/serial.log')
if len(sys.argv)>2:d.update(json.loads(sys.argv[2]))
p.write_text(json.dumps(d,ensure_ascii=False))
subprocess.run(['python3','/home/jian/classic_plan_ws/docs/workflow/resume.py','--save',p],check=True)
