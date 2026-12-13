"""Run actual GUI JavaScript with a DOM model against real HTTP and mocked motor IO."""
from pathlib import Path
import secrets
import socket
import subprocess
import sys
import tempfile
import time
import urllib.request

root=Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory() as tmp:
    for mode,gripper in (('manual',False),('hardware',False),('manual',True),('hardware',True)):
        with socket.socket() as sock:
            sock.bind(('127.0.0.1',0));port=sock.getsockname()[1]
        token=Path(tmp)/'control.token';token.write_text(secrets.token_urlsafe(32));url=f'http://127.0.0.1:{port}'
        proc=subprocess.Popen([sys.executable,'tests/browser_server.py','--mode',mode,'--port',str(port),'--token-file',str(token)]+(['--test-gripper'] if gripper else []),cwd=root)
        try:
            for _ in range(60):
                try:urllib.request.urlopen(url,timeout=.2).close();break
                except OSError:time.sleep(.05)
            subprocess.run(['node','tests/test_browser.cjs',url,str(token)],cwd=root,check=True)
        finally:
            proc.terminate();proc.wait(timeout=3)
