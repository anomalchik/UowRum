"""Drive the real common file dialog belonging to the test process only."""
import ctypes as c
from ctypes import wintypes as w
from pathlib import Path
import tempfile
import subprocess
import sys
import time
import os

user = c.windll.user32
enum = c.WINFUNCTYPE(w.BOOL, w.HWND, w.LPARAM)
user.SendMessageW.argtypes = [w.HWND,w.UINT,w.WPARAM,c.c_void_p]

def find(pid):
    windows=[]
    @enum
    def visit(hwnd,_):
        owner=w.DWORD()
        user.GetWindowThreadProcessId(hwnd,c.byref(owner))
        if owner.value==pid and user.IsWindowVisible(hwnd):
            buf=c.create_unicode_buffer(256)
            user.GetClassNameW(hwnd,buf,len(buf))
            if buf.value=="#32770":
                windows.append(hwnd)
        return True
    user.EnumWindows(visit,0)
    return windows

def run(folder,clicks,target,current=None):
    dest=folder/f"dialog-{time.time_ns()}.png"
    args=[sys.argv[1],"--snapshot",dest]
    if current: args.append(current)
    for x,y in clicks:
        args.extend(["--drag",str(x),str(y),str(x),str(y)])
    p=subprocess.Popen(args,stdout=subprocess.PIPE,env=dict(os.environ,SLINT_SCALE_FACTOR="1"))
    try:
        deadline=time.monotonic()+10
        while p.poll() is None and time.monotonic()<deadline:
            for dlg in find(p.pid):
                if target:
                    # WM_SETTEXT is marshalled across processes, unlike CDM_*.
                    edits=[]
                    @enum
                    def child(hwnd,_):
                        buf=c.create_unicode_buffer(128)
                        user.GetClassNameW(hwnd,buf,len(buf))
                        if buf.value=="Edit" and user.IsWindowVisible(hwnd):
                            edits.append(hwnd)
                        return True
                    user.EnumChildWindows(dlg,child,0)
                    if not edits:
                        continue
                    user.SendMessageW(edits[-1],0xC,0,c.c_wchar_p(str(target)))
                user.PostMessageW(dlg,0x111,1 if target else 2,0)
                return p.communicate(timeout=90)[0]
            time.sleep(.03)
        raise AssertionError(f"No dialog after {clicks}, exit={p.poll()}")
    finally:
        if p.poll() is None:
            p.kill()
            p.wait()

if __name__=="__main__":
    import json
    from PIL import Image
    with tempfile.TemporaryDirectory() as tmp:
        root=Path(tmp)
        save=[(20,12),(70,102)]
        create=[(20,12),(70,46),(466,400)]
        assert b"checked=0" in run(root,create+[(775,345)],None)
        assert b"checked=0" in run(root,create+save,None)
        path=root/"Первое сохранение"
        run(root,create+save,path)
        project=path.with_suffix(".uow")
        assert project.read_bytes()[:4]==b"UOW\x01"
        assert b"checked=0" in run(root,[(22,48)],project)
        copy=root/"Второй проект.uow"
        run(root,[(20,12),(70,130)],copy,project)
        assert copy.read_bytes()==project.read_bytes()
        for clicks,name in (([(20,12),(70,74)],"simple"),([(22,48)],"Новый проект")):
            folder=root/name
            folder.mkdir()
            Image.new("RGB",(16,16)).save(folder/"a.png")
            target=folder/"project.json"
            target.write_text(json.dumps(dict(schema=2,mode="object",views=[
                dict(photo="a.png",width=16,height=16,metadata=dict(orientation=1))])))
            assert b"checked=1" in run(root,clicks,target)
            assert b"checked=1" in run(root,clicks,None,target)
            broken=folder/"bad"/"project.json"
            broken.parent.mkdir()
            broken.write_text("{")
            result=run(root,clicks,broken,target)
            assert b"checked=1" in result and b"parse_error" in result,result
        corrupt=root/"битый.uow"
        corrupt.write_bytes(project.read_bytes()[:-1])
        result=run(root,[(22,48)],corrupt,target)
        assert b"checked=1" in result and "Повреждён файл проекта".encode() in result,result
        # A malformed pose file must fail before replacing the currently open project.
        (folder/"cameras.json").write_text("{")
        result=run(root,[(22,48)],target,project)
        assert b"checked=0" in result and b"parse_error" in result,result
        # Test register-uow.ps1 against an isolated HKCU test key and clean it up.
        import winreg
        script=Path(__file__).resolve().parents[1]/"tools/register-uow.ps1"
        subkey=r"Software\UowRumTestClasses"
        try:
            subprocess.run(["powershell","-NoProfile","-ExecutionPolicy","Bypass","-File",str(script),
                            "-Executable",sys.argv[1],"-RegistryRoot",f"HKCU:\\{subkey}"],check=True,timeout=30)
            for ext in ("uow","uowz"):
                with winreg.OpenKey(winreg.HKEY_CURRENT_USER,rf"{subkey}\.{ext}") as k:
                    assert winreg.QueryValue(k,"")=="UowRum.Project"
            with winreg.OpenKey(winreg.HKEY_CURRENT_USER,rf"{subkey}\UowRum.Project\shell\open\command") as k:
                assert winreg.QueryValue(k,"")==f'"{Path(sys.argv[1]).resolve()}" "%1"'
        finally:
            subprocess.run(["powershell","-NoProfile","-Command",
                            f"Remove-Item -LiteralPath 'HKCU:\\{subkey}' -Recurse -Force -ErrorAction SilentlyContinue"],
                           timeout=15)
