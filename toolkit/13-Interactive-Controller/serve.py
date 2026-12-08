"""Serve the portable demo with explicit ES-module MIME types."""
from pathlib import Path
from http.server import ThreadingHTTPServer,SimpleHTTPRequestHandler
from functools import partial
import webbrowser,sys
BASE=Path(__file__).resolve().parent
ROOT=BASE if (BASE/'interactive.html').exists() else BASE.parent/'05-GitHub-Deploy' if (BASE.parent/'05-GitHub-Deploy').exists() else BASE.parent.parent
class Handler(SimpleHTTPRequestHandler):
    extensions_map={**SimpleHTTPRequestHandler.extensions_map,'.mjs':'text/javascript','.js':'text/javascript'}
with ThreadingHTTPServer(('127.0.0.1',0),partial(Handler,directory=str(ROOT))) as server:
    url=f'http://127.0.0.1:{server.server_port}/interactive.html';print(url,flush=True)
    if '--open' in sys.argv:webbrowser.open(url)
    try:server.serve_forever()
    except KeyboardInterrupt:pass
