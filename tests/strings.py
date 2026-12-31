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

languages={p.stem:load(p) for p in (root/"strings").glob("*.json")}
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

used=set()
for path in (root/"apps/desktop").iterdir():
    if path.suffix in (".hpp",".cpp",".slint"):
        source=path.read_text(encoding="utf-8")
        assert not re.search("[А-Яа-яЁё]",source),f"{path.name}: move text to strings/"
        used|=set(re.findall(r"\bS(?:::|\.)([a-z]\w*)",source))
for path in (root/"apps/android").rglob("*.java"):
    source=path.read_text(encoding="utf-8")
    assert not re.search("[А-Яа-яЁё]",source),f"{path.name}: move text to strings/"
    used|=set(re.findall(r'"([a-z]\w*)"',source)) & base.keys()
assert base.keys()-used=={"language_name"},base.keys()-used-{"language_name"}
print(f"{len(base)} strings, {len(languages)} languages")
