import pathlib,subprocess,json,time
d=pathlib.Path(__file__).parent;r=d/'results/10000'
with(r/'capture.log').open('w')as f:
 p=subprocess.Popen(['bash',str(d/'run.sh'),'--frames','10000','--timeout','100','--csv',str(r/'frames.csv')],stdout=f,stderr=subprocess.STDOUT,cwd=d)
 rc=p.wait()
v=subprocess.run(['python3',str(d/'tools/verify_capture_csv.py'),str(r/'frames.csv'),'10000','--output',str(r/'verification.json')],capture_output=True,text=True)
(r/'status.json').write_text(json.dumps({'exit_code':rc,'verify_exit':v.returncode}))
