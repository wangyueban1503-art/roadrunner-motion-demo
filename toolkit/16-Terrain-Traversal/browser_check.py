from pathlib import Path
from http.server import ThreadingHTTPServer,SimpleHTTPRequestHandler
import subprocess,threading,json,time
BASE=Path(__file__).resolve().parent;WEB=BASE.parent/'05-GitHub-Deploy' if (BASE.parent/'05-GitHub-Deploy').exists() else BASE.parent.parent
class Handler(SimpleHTTPRequestHandler):
 extensions_map={**SimpleHTTPRequestHandler.extensions_map,'.mjs':'text/javascript'}
 def __init__(self,*a,**k):super().__init__(*a,directory=str(WEB),**k)
 def translate_path(self,path):return str(BASE/'browser-test.html') if path.startswith('/_terrain-test') else super().translate_path(path)
 def do_POST(self):
  b=self.rfile.read(int(self.headers['Content-Length']));(BASE/'browser-report.json').write_bytes(b);self.send_response(200);self.end_headers()
 def log_message(self,*a):pass
s=ThreadingHTTPServer(('127.0.0.1',8783),Handler);threading.Thread(target=s.serve_forever,daemon=True).start()
try:
 r=subprocess.run(['C:/Program Files (x86)/Microsoft/Edge/Application/msedge.exe','--headless','--no-first-run','--no-proxy-server','--user-data-dir='+str(BASE/'browser-qa-final'),'--renderer-process-limit=1','--js-flags=--max-old-space-size=256','--enable-unsafe-swiftshader','--window-size=1460,1480','--screenshot='+str(BASE/'traversal-preview.png'),'--dump-dom','--virtual-time-budget=22000','http://127.0.0.1:8783/_terrain-test'],capture_output=True,timeout=240);t=r.stdout.decode('utf8','replace');(BASE/'browser-rendered.html').write_bytes(t.encode());print(t[t.find('<pre'):t.find('</pre>')+6],flush=True);print(r.stderr.decode('utf8','replace')[-500:]);assert json.loads((BASE/'browser-report.json').read_text())['passed']
finally:s.shutdown()
