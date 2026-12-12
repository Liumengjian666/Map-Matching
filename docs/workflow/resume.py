"""Read official plan by immutable SHA. Never launch experiments."""
import argparse, json, os, re, subprocess, tempfile
from pathlib import Path
root = Path(__file__).resolve().parents[2]
def git(*args):
    return subprocess.check_output(['git', *args], cwd=root, text=True,
        env=dict(os.environ,GIT_TERMINAL_PROMPT='0'), timeout=60).strip()
branch='refs/heads/research/current-innovation-plan'
repo='https://github.com/Liumengjian666/Map-Matching.git'
path='docs/current_innovation/RESEARCH_PLAN.md'
state=(root/git('rev-parse','--git-common-dir')).resolve()/'map-matching-checkpoint.json'
def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--snapshot',help='offline 40-char SHA already verified by operator')
    parser.add_argument('--save',type=Path,help='local JSON checkpoint, never executed')
    args=parser.parse_args()
    if args.save:
        obj=json.loads(args.save.read_text())
        keys='task plan_sha git_sha completed active inputs results remaining failure fixes next_command'.split()
        if not isinstance(obj,dict) or set(keys)-obj.keys(): raise ValueError(keys)
        with tempfile.NamedTemporaryFile(mode='w',dir=state.parent,delete=False) as f:
            json.dump(obj,f,ensure_ascii=False,indent=2)
            f.flush()
            os.fsync(f.fileno())
        os.replace(f.name,state)
        print(state)
        return
    sha=args.snapshot or git('ls-remote','--exit-code',repo,branch).split()[0]
    if not re.fullmatch('[0-9a-f]{40}',sha): raise ValueError('invalid SHA')
    if not args.snapshot and subprocess.call(['git','cat-file','-e',sha],cwd=root):
        git('fetch','--no-tags','--no-write-fetch-head',repo,sha)
    plan=git('show',sha+':'+path)
    sections=re.split(r'(?m)(?=^## [0-9]+[.、])',plan)
    if len(sections)<2: raise ValueError('Review plan manually')
    last=sections[-1]
    print('OFFLINE' if args.snapshot else 'REMOTE',sha,plan.splitlines()[1])
    for s in sections:
        if re.match(r'^## (1|2|3|34)[.、]',s):print(s.splitlines()[0])
    print(last)
    print('WAIT_REVIEW' if re.search('待科研总控验收|停止等待验收|未批准新研发',last) else 'VERIFY_SCOPE_MANUALLY')
    if state.exists():
        obj=json.loads(state.read_text())
        print('CHECKPOINT' if obj['plan_sha']==sha else 'STALE_SHA: reconcile before action',obj)
    else: print('No local checkpoint. Read the latest signed-off evidence.')
if __name__=='__main__':main()
