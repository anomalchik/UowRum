"""Keep translations complete, free of duplicates and in use."""
import json
from pathlib import Path
import re

root=Path(__file__).resolve().parents[1]

def load(path):
    pairs=json.loads(path.read_text(encoding="utf-8"),object_pairs_hook=list)
    keys=[k for k,_ in pairs]
    assert len(keys)==len(set(keys)),(path.name,"repeated keys")
    return dict(pairs)

languages={p.stem:load(p) for p in (root/"res/strings").glob("*.json")}
base=languages["ru"]
assert len(languages)>1
for code,texts in languages.items():
    assert texts.keys()==base.keys(),(code,texts.keys()^base.keys())
    for key,text in texts.items():
        assert text.strip(),(code,key)
        slots=lambda s:sorted(re.findall(r"\{\w+\}",s))
        assert slots(text)==slots(base[key]),(code,key)
seen={}
for key,text in base.items():
    other=seen.setdefault(text.casefold(),key)
    assert other==key,f"{key} repeats {other}: {text}"

# Russian is only a translation: code, comments, scripts and documents are in English.
for folder in ("apps","cmake","core","docs","gpu","include","io","res","tests","tools","vision"):
    for path in (root/folder).rglob("*"):
        if path.suffix in (".hpp",".cpp",".comp",".slint",".java",".py",".ps1",".md",".json",".xml",".svg",".txt",".cmake") and path!=root/"res/strings/ru.json":
            assert not re.search("[\u0400-\u04ff]",path.read_text(encoding="utf-8")),f"{path}: Russian outside res/strings/ru.json"
for name in ("README.md","CMakeLists.txt","THIRD_PARTY_NOTICES.md"):
    assert not re.search("[\u0400-\u04ff]",(root/name).read_text(encoding="utf-8")),name

used=set()
for path in [*(root/"apps/desktop").iterdir(),*(root/"apps/common").iterdir()]:
    if path.suffix in (".hpp",".cpp",".slint"):
        source=path.read_text(encoding="utf-8")
        used|=set(re.findall(r"\bS(?:::|\.)([a-z]\w*)",source))
for path in (root/"apps/android").rglob("*.java"):
    source=path.read_text(encoding="utf-8")
    used|=set(re.findall(r'"([a-z]\w*)"',source)) & base.keys()
    asked=set(re.findall(r'Text\.get\(\w+(?:\.this)?,"(\w+)"',source))
    assert asked<=base.keys(),(path.name,asked-base.keys())
choices=(root/"apps/common/stages.hpp").read_text(encoding="utf-8").split("parameterList")[1].split("return list;")[0]
named=set(re.findall(r'"([a-z]+_[a-z_]+|no|fast|pixels)"',choices))
named|=set(re.findall(r'"(preset_\w+)"',(root/"apps/common/stages.hpp").read_text(encoding="utf-8")))
assert named<=base.keys(),named-base.keys()
used|=named
assert base.keys()-used<={"language_name"},base.keys()-used-{"language_name"}
print(f"{len(base)} strings, {len(languages)} languages")
