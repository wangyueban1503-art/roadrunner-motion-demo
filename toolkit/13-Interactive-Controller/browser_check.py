from pathlib import Path
from http.server import ThreadingHTTPServer,SimpleHTTPRequestHandler
import threading,subprocess,json
BASE=Path(__file__).resolve().parent;WEB=BASE.parent/'05-GitHub-Deploy' if (BASE.parent/'05-GitHub-Deploy').exists() else BASE.parent.parent
class Handler(SimpleHTTPRequestHandler):
    extensions_map={**SimpleHTTPRequestHandler.extensions_map,'.mjs':'text/javascript','.js':'text/javascript'}
    def __init__(self,*a,**kw):super().__init__(*a,directory=str(WEB),**kw)
    def translate_path(self,path):
        if path.startswith('/_interactive-qa.html'):return str(BASE/'browser-test.html')
        return super().translate_path(path)
    def log_message(self,*a):print(a[0]%a[1:],flush=True)
server=ThreadingHTTPServer(('127.0.0.1',8779),Handler);threading.Thread(target=server.serve_forever,daemon=True).start()
args=['C:/Program Files (x86)/Microsoft/Edge/Application/msedge.exe','--headless','--no-first-run','--no-proxy-server','--user-data-dir='+str(BASE/'browser-check-fresh'),'--enable-unsafe-swiftshader','--use-angle=swiftshader','--screenshot='+str(BASE/'interactive-preview.png'),'--dump-dom','--window-size=1440,1300','--virtual-time-budget=24000','http://127.0.0.1:8779/_interactive-qa.html?fresh=2']
try:
    result=subprocess.run(args,capture_output=True,timeout=90);html=result.stdout.decode('utf8','replace');(BASE/'browser-rendered.html').write_text(html,encoding='utf8');print(html[html.find('<pre'):html.find('</pre>')+6]);print(result.stderr.decode('utf8','replace')[-800:])
finally:server.shutdown()
