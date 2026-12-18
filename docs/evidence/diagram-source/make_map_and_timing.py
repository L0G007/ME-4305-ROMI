from pathlib import Path
from xml.sax.saxutils import escape
import ast, csv
import argparse

here=Path(__file__).resolve()
parser=argparse.ArgumentParser()
parser.add_argument("--firmware", type=Path, default=here.parents[3]/"firmware")
parser.add_argument("--output", type=Path, default=here.parents[1]/"figures")
inputs=parser.parse_args()
assets=inputs.output
assets.mkdir(parents=True,exist_ok=True)
fw=inputs.firmware
code=ast.parse((fw/"GPS.py").read_text())
coords={}
for node in code.body:
    if isinstance(node,ast.Assign) and isinstance(node.targets[0],ast.Name):
        name=node.targets[0].id
        if name.startswith("CP") or name=="MAP_ORIGIN_MM":
            try:
                val=ast.literal_eval(node.value)
                if isinstance(val,tuple) and len(val)==2: coords[name]=val
            except (ValueError,TypeError): pass
coords["CP0"]=coords["MAP_ORIGIN_MM"]

def svg(name,w,h,title,description,body):
    out=(f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w} {h}"'
         f' role="img" aria-labelledby="title desc" width="{w}" height="{h}">\n'
         f'<title id="title">{escape(title)}</title><desc id="desc">{escape(description)}</desc>\n'
         '<style>text{font-family:system-ui,-apple-system,BlinkMacSystemFont,"Segoe UI",sans-serif}'
         '.label{fill:#18293a;font-weight:700}.sub{fill:#455665}.mono{font-family:ui-monospace,monospace}'
         '.pin{paint-order:stroke;stroke:#f8faf6;stroke-width:4px;stroke-linejoin:round}</style>\n'
         +body+'\n</svg>\n')
    (assets/name).write_text(out,encoding="utf-8")

def tx(x,y,s,sz=15,cls='sub',anchor='start',fill=None):
    color=f' fill="{fill}"' if fill else ''
    return f'<text x="{x}" y="{y}" font-size="{sz}" class="{cls}" text-anchor="{anchor}"{color}>{escape(s)}</text>\n'

arrow=(' <defs><marker id="arr" viewBox="0 0 10 10" refX="8.5" refY="5" markerWidth="6" '
       'markerHeight="6" orient="auto-start-reverse"><path d="M0 0 10 5 0 10Z" fill="#314b59"/></marker>'
       '<marker id="orange" viewBox="0 0 10 10" refX="8.5" refY="5" markerWidth="6" '
       'markerHeight="6" orient="auto-start-reverse"><path d="M0 0 10 5 0 10Z" fill="#a75b22"/></marker></defs>\n')
labels=(("CP0","CP0 / CP8",21,-24,"start"),("CP1","CP1",0,-15,"middle"),
        ("CP2","CP2",0,-15,"middle"),("CP3","CP3",5,27,"middle"),
        ("CP4A","CP4A",0,27,"middle"),("CP4B","CP4B",-13,-14,"end"),
        ("CP4C","CP4C",0,-15,"middle"),("CP4D","CP4D",13,-12,"start"),
        ("CP5","CP5",-8,27,"end"),("CP6","CP6",0,27,"middle"),
        ("CP7","CP7",12,-10,"start"))
p=['<rect width="1100" height="510" fill="#f8faf6"/>\n',arrow]
p.append(tx(56,33,'FIRMWARE MAP  /  CHECKPOINT COORDINATES',14,'label mono'))
p.append('<g transform="translate(55 430) scale(.41 -.41)">\n')
p.append('<rect x="0" y="0" width="2400" height="900" rx="20" fill="#f0f4ed" stroke="#d7e2d9" stroke-width="2"/>\n')
for x in range(200,2400,200):
    p.append(f'<path d="M{x} 0V900" stroke="#dee7dd" stroke-width="2"/>\n')
for y in range(100,900,100):
    p.append(f'<path d="M0 {y}H2400" stroke="#dee7dd" stroke-width="2"/>\n')
p.append('<path d="M150 800H1200 M500 600H1400 C1600 600 1600 800 1800 800 H2075 Q2235 800 2275 600 M1300 100H1775 M1145 100H1000 C920 100 865 225 800 225 S650 100 600 100 S463 225 400 225 S268 100 200 100" stroke="#285a58" stroke-width="12" fill="none" stroke-linecap="round"/>\n')
p.append('<circle cx="1300" cy="300" r="200" stroke="#285a58" stroke-width="12" fill="none"/>\n')
p.append('<path d="M1300 100 A200 200 0 0 0 1100 300 M1300 500 A200 200 0 0 0 1500 300" fill="none" stroke="#314b59" stroke-width="10" marker-end="url(#arr)"/>\n')
p.append('<path d="M1650 350 V600 H2400 M1650 350H2400" stroke="#a0aca7" stroke-width="3" stroke-dasharray="12 11" fill="#dce5db" fill-opacity=".55"/>\n')
p.append('<path d="M1650 350V600" fill="none" stroke="#52625d" stroke-width="14" stroke-linecap="round"/>\n')
p.append('<path d="M400 800 C450 780 480 655 535 603 M2075 800L2000 475H1755 M1775 475V225H2075 M1775 225V100 M1300 100H1155 M200 100L400 500 L125 775" stroke="#a75b22" stroke-width="8" stroke-dasharray="20 13" fill="none" stroke-linecap="round"/>\n')
p.append('<path d="M2125 225H2220" stroke="#a75b22" stroke-width="7" marker-end="url(#orange)" fill="none"/><circle cx="2025" cy="225" r="29" fill="#f8faf6" stroke="#a75b22" stroke-width="6"/><circle cx="2275" cy="225" r="58" fill="none" stroke="#a75b22" stroke-width="4" stroke-dasharray="9 9"/>\n')
p.append('</g>\n')
for pos in [0,600,1200,1800,2400]:
    p.append(tx(round(55+.41*pos,2),451,str(pos),12,'sub mono','middle'))
for pos in [0,300,600,900]:
    p.append(tx(47,434-.41*pos,str(pos),12,'sub mono','end'))
for key,name,dx,dy,anchor in labels:
    x,y=coords[key]; x,y=round(55+x*.41,2),round(430-y*.41,2)
    p.append(f'<circle cx="{x}" cy="{y}" r="5.5" fill="#142b35" stroke="#f8faf6" stroke-width="2"/>')
    p.append(tx(x+dx,y+dy,name,16,'label pin',anchor))
p.append(tx(820,222,'BUMPER WALL',13,'label mono'))
p.append(tx(895,371,'Cup target',13,'label pin'))
p.append(tx(588,313,'ONE LOOP',12,'label mono','middle'))
p.append('<path d="M56 478h32" stroke="#285a58" stroke-width="4"/><path d="M194 478h32" stroke="#a75b22" stroke-width="3" stroke-dasharray="7 5"/>\n')
p.extend([tx(99,483,'Tape guide',14),tx(237,483,'Off-tape route (schematic)',14),tx(1040,483,'Axes in mm',13,'sub mono','end')])
svg("course-map.svg",1100,510,"Course coordinates and intended route","Programmed map coordinates from GPS.py shown on a schematic track. CP0 to CP2 crosses lanes and follows tape. A wall switch detects garage contact before the cup move. CP4A to CP4D forms a clockwise lap; the planned return is CP5, CP6, CP7 and reverse into CP8. Dashed lines are schematic off-tape moves, not measured paths.",''.join(p))

data=list(csv.DictReader((here.parents[1]/"checkpoint-times.csv").open()))
def sec(s):
    m,s=s.split(":")
    return 60*int(m)+int(s)
def clock(s):
    return "%d:%02d" % divmod(s,60)
stages=[("CP4A","#13745b"),("CP4B","#305776"),("CP4C","#a55722"),("CP4D","#6c5092")]
p=['<rect width="1100" height="320" fill="#f8faf6"/>\n',tx(39,37,'CIRCLE CHECKPOINTS  /  THREE PRACTICE RUNS',16,'label mono')]
x0,x1=123,1041
sx=lambda t: round(x0+(x1-x0)*(t-75)/50,2)
for t in range(75,126,5):
    x=sx(t)
    p += [f'<path d="M{x} 69V242" stroke="#dde6dd"/>',tx(x,263,clock(t),13,'sub mono','middle')]
for i,row in enumerate(data):
    y=101+i*58
    p += [tx(38,y+5,f'RUN{i+1}',14,'label mono'),f'<path d="M{sx(sec(row["CP4A"]))} {y}H{sx(sec(row["CP4D"]))}" stroke="#9db5ab" stroke-width="3"/>']
    for key,col in stages:
        x=sx(sec(row[key]))
        p += [f'<circle cx="{x}" cy="{y}" r="7" fill="{col}" stroke="#f8faf6" stroke-width="2"/>',tx(x,y-15,row[key],13,'label mono','middle')]
for i,(tag,col) in enumerate(stages):
    x=126+i*109
    p += [f'<circle cx="{x}" cy="291" r="5" fill="{col}"/>',tx(x+13,296,tag,13,'label')]
p += [tx(1041,296,'Elapsed time from first motion',14,'sub','end')]
svg('practice-checkpoint-times.svg',1100,320,'Practice trial circle checkpoint timings','Elapsed times for four first-pass circle checkpoints in three trials. From CP4A to CP4D elapsed time was 28, 27 and 28 seconds, respectively. See the adjacent table for every timestamp.', ''.join(p))
