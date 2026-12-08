from pathlib import Path
from http.server import ThreadingHTTPServer,SimpleHTTPRequestHandler
import threading,subprocess,shutil
BASE=Path(__file__).resolve().parent;WEB=BASE.parent/'05-GitHub-Deploy' if (BASE.parent/'05-GitHub-Deploy').exists() else BASE.parent.parent;DEST=WEB/'controller/scenes'
if (BASE/'scene-source').exists():shutil.copytree(BASE/'scene-source',DEST,dirs_exist_ok=True)
(BASE/'outputs').mkdir(exist_ok=True)
class Handler(SimpleHTTPRequestHandler):
 def __init__(self,*a,**k):super().__init__(*a,directory=str(WEB),**k)
 def translate_path(self,path):return str(BASE/'export-scenes.html') if path.startswith('/_export') else super().translate_path(path)
 def do_POST(self):
  name=self.path.removeprefix('/_save/');assert name in ['flat-ground','hilly-terrain','obstacle-park','sandy-beach','urban-sidewalk']
  b=self.rfile.read(int(self.headers['Content-Length']));(BASE/'outputs'/(name+'.json')).write_bytes(b);self.send_response(200);self.end_headers()
 def log_message(self,*a):pass
server=ThreadingHTTPServer(('127.0.0.1',8781),Handler);threading.Thread(target=server.serve_forever,daemon=True).start()
try:
 r=subprocess.run(['C:/Program Files (x86)/Microsoft/Edge/Application/msedge.exe','--headless','--no-first-run','--no-proxy-server','--user-data-dir='+str(BASE/'browser-export-cache'),'--dump-dom','--virtual-time-budget=15000','http://127.0.0.1:8781/_export'],capture_output=True,timeout=150)
 text=r.stdout.decode('utf8','replace');(BASE/'scene-export.html').write_bytes(text.encode('utf8'));print(text[text.find('<pre'):text.find('</pre>')+6],flush=True)
 assert 'PASS exported' in text
finally:server.shutdown()
