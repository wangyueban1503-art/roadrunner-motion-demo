from pathlib import Path
import sys,subprocess
ROOT=Path(__file__).resolve().parent
command=sys.argv[1] if len(sys.argv)>1 else 'help'
args=sys.argv[2:]
scripts={'simulate':'08-Physics-Motions/simulate.py','fit-complex':'08-Physics-Motions/fit_complex.py','fit':'07-Retarget-Pipeline/scripts/optimize_motion.py','validate':'07-Retarget-Pipeline/scripts/validate_pipeline.py','view':'08-Physics-Motions/view_mujoco.py','export-web':'08-Physics-Motions/export_web.py'}
if command=='serve':subprocess.run([sys.executable,'-m','http.server','8765','--directory',str(ROOT/'04-Web-Demo/dist')],check=True)
elif command in scripts:subprocess.run([sys.executable,str(ROOT/scripts[command]),*args],check=True)
else:print('Commands: serve, fit, fit-complex, simulate, validate, view, export-web. Example: python run.py simulate crouch --controller lqr')
