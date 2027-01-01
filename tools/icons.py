"""One set of icons, res/icons/*.svg, for every platform.

icons.py android SOURCES TARGET   vector drawables for the names used in the Java sources, and the icon of the application
icons.py ico                      res/icons/app.ico for Windows, from app.svg (requires Pillow)
"""
from pathlib import Path
import re,sys
import xml.etree.ElementTree as xml

root=Path(__file__).resolve().parents[1]
icons=root/"res/icons"
STYLE={"fill","stroke","stroke-width","stroke-linecap","stroke-linejoin","fill-rule"}
HEAD='<?xml version="1.0" encoding="utf-8"?>\n'
SPACE='xmlns:android="http://schemas.android.com/apk/res/android"'

def colour(value):
    return "#"+"".join(c*2 for c in value[1:]) if re.fullmatch("#[0-9a-f]{3}",value) else value

def ellipse(cx,cy,rx,ry):
    return f"M{cx-rx:g},{cy:g}A{rx:g},{ry:g} 0,1 1,{cx+rx:g} {cy:g}A{rx:g},{ry:g} 0,1 1,{cx-rx:g} {cy:g}Z"

def outline(tag,a):
    n=lambda key:float(a.get(key,0))
    if tag=="path": return a["d"]
    if tag=="circle": return ellipse(n("cx"),n("cy"),n("r"),n("r"))
    if tag=="ellipse": return ellipse(n("cx"),n("cy"),n("rx"),n("ry"))
    if tag=="rect":
        x,y,w,h,r=n("x"),n("y"),n("width"),n("height"),n("rx")
        if not r: return f"M{x:g},{y:g}h{w:g}v{h:g}h{-w:g}z"
        arc=lambda dx,dy:f"a{r:g},{r:g} 0,0 1,{dx:g} {dy:g}"
        return f"M{x+r:g},{y:g}h{w-2*r:g}{arc(r,r)}v{h-2*r:g}{arc(-r,r)}h{2*r-w:g}{arc(-r,-r)}v{2*r-h:g}{arc(r,-r)}z"
    raise ValueError(f"unsupported element {tag}")

def shapes(path):
    """Side of the square picture and its shapes: outline and style."""
    top=xml.parse(path).getroot()
    side=float(top.get("viewBox","0 0 "+top.get("width","0")+" 0").split()[2])
    found=[]
    def walk(node,style):
        style=style|{k:v for k,v in node.attrib.items() if k in STYLE}
        tag=node.tag.split("}")[-1]
        if tag in ("svg","g"):
            assert "transform" not in node.attrib,(path.name,"transform")
            for child in node: walk(child,style)
            return
        unknown={"transform","stroke-dasharray","opacity"}&node.attrib.keys()
        assert not unknown,(path.name,unknown)
        found.append((outline(tag,node.attrib),style))
    walk(top,{})
    return side,found

def vector(side,dp,body):
    return (f'{HEAD}<vector {SPACE} android:width="{dp:g}dp" android:height="{dp:g}dp"\n'
            f'    android:viewportWidth="{side:g}" android:viewportHeight="{side:g}">\n{body}</vector>\n')

def body(items):
    text=""
    for data,s in items:
        line=""
        fill=s.get("fill","#000000")
        if fill!="none": line+=f' android:fillColor="{colour(fill)}"'
        if s.get("fill-rule")=="evenodd": line+=' android:fillType="evenOdd"'
        if s.get("stroke","none")!="none":
            line+=f' android:strokeColor="{colour(s["stroke"])}" android:strokeWidth="{s.get("stroke-width","1")}"'
            line+=f' android:strokeLineCap="{s.get("stroke-linecap","butt")}" android:strokeLineJoin="{s.get("stroke-linejoin","miter")}"'
        text+=f'    <path{line}\n        android:pathData="{data}"/>\n'
    return text

def android(sources,target):
    target.mkdir(parents=True,exist_ok=True)
    used=set()
    for path in sources.rglob("*.java"): used|=set(re.findall(r"(?<!android\.)R\.drawable\.(\w+)",path.read_text(encoding="utf-8")))
    for name in used:
        side,items=shapes(icons/(name.replace("_","-")+".svg"))
        (target/f"{name}.xml").write_text(vector(side,84 if side>24 else 24,body(items)),encoding="utf-8")
    # The system cuts the background to its own shape, the picture has to keep to the middle.
    side,(back,*items)=shapes(icons/"app.svg")
    wide=side*5/3
    inside=f'    <group android:translateX="{(wide-side)/2:g}" android:translateY="{(wide-side)/2:g}">\n{body(items)}    </group>\n'
    (target/"launcher.xml").write_text(vector(wide,108,inside),encoding="utf-8")
    (target/"icon.xml").write_text(f'{HEAD}<adaptive-icon {SPACE}>\n    <background><color android:color="{back[1]["fill"]}"/></background>\n'
                                   '    <foreground android:drawable="@drawable/launcher"/>\n</adaptive-icon>\n',encoding="utf-8")
    return len(used)

def lines(data):
    """Polygons of a path made of straight lines."""
    parts=[]
    x=y=0.
    command=""
    numbers=re.findall(r"[a-zA-Z]|-?(?:\d+\.\d*|\.\d+|\d+)",data)
    while numbers:
        if numbers[0].isalpha(): command=numbers.pop(0)
        if command in "zZ":
            parts[-1].append(parts[-1][0]);x,y=parts[-1][0]
            continue
        value=float(numbers.pop(0))
        if command in "vV": y=value if command=="V" else y+value
        elif command in "hH": x=value if command=="H" else x+value
        else:
            other=float(numbers.pop(0))
            assert command in "mMlL",command
            x,y=(value,other) if command.isupper() else (x+value,y+other)
        if command in "mM":
            parts.append([])
            command="L" if command=="M" else "l"
        parts[-1].append((x,y))
    return parts

def ico():
    from PIL import Image,ImageDraw
    side,(back,*items)=shapes(icons/"app.svg")
    def draw(size):
        big=max(1,2048//size)*size
        k=big/side
        picture=Image.new("RGBA",(big,big))
        d=ImageDraw.Draw(picture)
        d.rounded_rectangle((0,0,big-1,big-1),5*k,fill=back[1]["fill"])
        for data,style in items:
            # Never thinner than a pixel.
            w=max(float(style["stroke-width"]),side/size*1.15)*k
            for part in lines(data):
                points=[(x*k,y*k) for x,y in part]
                d.line(points,fill=style["stroke"],width=round(w))
                for x,y in points: d.ellipse((x-w/2,y-w/2,x+w/2,y+w/2),fill=style["stroke"])
        return picture.resize((size,size),Image.LANCZOS)
    pictures=[draw(n) for n in (16,20,24,32,40,48,64,128,256)]
    pictures[-1].save(icons/"app.ico",sizes=[p.size for p in pictures],append_images=pictures[:-1])

if __name__=="__main__":
    if sys.argv[1:2]==["ico"]: ico()
    elif len(sys.argv)==4 and sys.argv[1]=="android": print(android(Path(sys.argv[2]),Path(sys.argv[3])),"icons")
    else: sys.exit(__doc__)
