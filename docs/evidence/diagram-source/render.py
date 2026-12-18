"""Generate code-style vector figures and editable draw.io pages."""
from html import escape
from textwrap import wrap
from math import sqrt
import json
import os
from pathlib import Path
import subprocess as sp
from xml.etree import ElementTree as ET
from spec import D

P=Path(__file__).resolve().parent
OUT=Path(os.environ.get('ROMI_DIAGRAM_OUTPUT',P/'diagrams'))
XML=ET.Element('mxfile',host='app.diagrams.net')
# Explicit task diagram routing keeps period/priority boxes and typed interfaces separate.
TASK_LAYOUT=(1435,625,
    {'irq':(38,32,290,132),'poll':(489,32,360,132),
     'pose':(38,345,290,133),'steer':(489,345,360,133),'wheel':(1021,345,374,133)},
    [
      ([(328,104),(489,104)],(408,75)),
      ([(622,164),(622,239),(207,239),(207,345)],(416,204)),
      ([(328,407),(489,407)],(408,326)),
      ([(489,460),(328,460)],(408,482)),
      ([(849,407),(1021,407)],(935,341)),
      ([(1021,460),(849,460)],(935,482)),
      ([(1204,478),(1204,575),(160,575),(160,478)],(710,537))
    ])

FEEDBACK_LAYOUT=(1435,440,
    {'sense':(42,118,232,117),'steer':(359,118,259,117),'pi':(710,118,260,117),
     'drive':(1071,118,286,117),'encoder':(822,295,347,110)},
    [
       ([(274,174),(359,174)],(316,151)),
       ([(618,174),(710,174)],(664,151)),
       ([(970,174),(1071,174)],(1021,151)),
       ([(1196,235),(1196,353),(1169,353)],(1302,283)),
       ([(822,354),(770,354),(770,235)],(677,304)),
       ([(1196,118),(1196,58),(158,58),(158,118)],(675,45)),
    ])
MANUAL={"task-diagram":TASK_LAYOUT,"feedback-block":FEEDBACK_LAYOUT}

def esc(s): return json.dumps(s,ensure_ascii=False)

def dot_code(d):
    lines=[f'digraph "{d.slug}" {{',
        f'graph [rankdir={d.layout}, bgcolor="white", pad=0.12, nodesep=0.32, ranksep=0.53, splines=spline];',
        'node [fontname="DejaVu Sans", fontsize=14, penwidth=1.15, color="#202020", margin="0.16,0.10"];',
        'edge [fontname="DejaVu Sans Mono", fontsize=10.6, penwidth=1.03, color="#202020", arrowsize=0.75];']
    for key,(title,acts,kind) in d.nodes.items():
        shape='ellipse' if kind=='state' else 'box'
        body=''.join(f'<BR/><FONT FACE="DejaVu Sans Mono" POINT-SIZE="11">{escape(x)}</FONT>' for x in acts)
        label=f'<<B>{escape(title)}</B>{body}>'
        lines.append(f'{key} [shape={shape}, label={label}];')
    if d.slug=='gps-route-std':
        lines += ['s2 -> s4 [style=invis];','s3 -> s5 [style=invis];']
    for row in d.rows:
        lines.append('{rank=same; '+';'.join(row)+';}')
    for idx,(a,b,g,back) in enumerate(d.edges):
        if a==b:
            guard=loop_label(g)
            # Reserve space to the left of the state. The real return connector
            # is drawn with ports on its perimeter rather than Graphviz's
            # default loop, which can obscure the arrowhead.
            lines.append(f'loop_{idx} [shape=box,style=invis,label={esc(guard + "        ")}];')
            lines.append(f'{{rank=same; loop_{idx}; {a};}}')
            lines.append(f'loop_{idx} -> {a} [style=invis,weight=25];')
            continue
        args=f'label={esc(g)}'
        if back:
            args+=',constraint=false'
        lines.append(f'{a} -> {b} [{args}];')
    return '\n'.join(lines+['}',''])

def loop_label(raw):
    return '\n'.join(line for piece in raw.splitlines()
                      for line in wrap(piece,width=28,break_long_words=False,break_on_hyphens=False))

def loop_ports(box):
    x,y,w,h=box
    cx,cy=x+w/2,y+h/2
    yoff=.50*h/2
    xport=cx-sqrt(1-.50**2)*w/2
    bow=x-17
    return [(xport,cy-yoff),(bow,cy-yoff),(bow,cy+yoff),(xport,cy+yoff)]

def svg_loops(svg,d):
    import re
    def ellipse(key):
        m=re.search(r'<g id="node[^"]+" class="node">\s*<title>'+key+r'</title>\s*<ellipse [^>]*cx="([^"]+)" cy="([^"]+)" rx="([^"]+)" ry="([^"]+)"',svg)
        assert m, (d.slug,key)
        cx,cy,rx,ry=map(float,m.groups())
        return cx-rx,cy-ry,2*rx,2*ry
    leftmost=0.0
    parts=['<defs><marker id="loop-arr" viewBox="0 0 10 10" refX="9.6" refY="5" markerWidth="8" markerHeight="8" orient="auto"><path d="M0 0L10 5L0 10z" fill="#202020"/></marker></defs>']
    for idx,(a,b,g,_) in enumerate(d.edges):
        if a!=b:
            continue
        x,y,w,h=ellipse(a)
        ps=loop_ports((x,y,w,h))
        label_x=ps[1][0]-7
        rows=loop_label(g).splitlines()
        top=y+h/2-(len(rows)-1)*6+3
        leftmost=min(leftmost,label_x-6.45*max(map(len,rows))-9)
        coords=' '.join(f'{p:.2f},{q:.2f}' for p,q in ps)
        parts.append(f'<g class="state-self-loop" data-state="{a}"><title>{escape(g)}</title><polyline points="{coords}" fill="none" stroke="#202020" stroke-width="1.12" stroke-linejoin="round" marker-end="url(#loop-arr)"/>')
        for n,row in enumerate(rows):
            parts.append(f'<text x="{label_x:.2f}" y="{top+n*12:.2f}" text-anchor="end" font-family="DejaVu Sans Mono" font-size="10.6" fill="#202020" stroke="#ffffff" stroke-width="2.4" paint-order="stroke">{escape(row)}</text>')
        parts.append('</g>')
    svg=svg.replace('</g>\n</svg>', '\n'.join(parts)+'\n</g>\n</svg>')
    # Keep the figure boundary outside the leftmost guard even if Graphviz
    # placed the invisible label bay on the opposite side of a state.
    match=re.search(r'translate\(([-.\d]+) ([-.\d]+)\)',svg)
    if match is not None:
        need=max(0.0,-(leftmost+float(match.group(1))))
        if need:
            v=re.search(r'viewBox="([-.\d]+) ([-.\d]+) ([-.\d]+) ([-.\d]+)"',svg)
            assert v
            x,y,w,h=map(float,v.groups())
            svg=re.sub(r'width="[.\d]+pt"',f'width="{w+need:.2f}pt"',svg,count=1)
            svg=svg[:svg.index(v.group(0))]+svg[svg.index(v.group(0)):].replace(v.group(0),f'viewBox="{x-need:.2f} {y:.2f} {w+need:.2f} {h:.2f}"',1)
    return svg

def task_svg(d):
    w,h,boxes,arrows=MANUAL[d.slug]
    parts=[f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" viewBox="0 0 {w} {h}" role="img" aria-labelledby="title">',f'<title id="title">{escape(d.title)}</title>',
           '<rect width="100%" height="100%" fill="white"/><defs><marker id="arrow" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto"><path d="M0 0L10 5L0 10z" fill="#181818"/></marker></defs>']
    def t(x,y,label,kind='arrow'):
        family='DejaVu Sans Mono' if kind=='arrow' else 'DejaVu Sans'
        size=({'title':16,'body':14,'arrow':12} if d.slug=='feedback-block' else {'title':19,'body':17,'arrow':13})[kind]
        weight='font-weight="bold"' if kind=='title' else ''
        return f'<text x="{x}" y="{y}" font-family="{family}" font-size="{size}" {weight} fill="#181818" text-anchor="middle">{escape(label)}</text>'
    for id,(title,acts,_) in d.nodes.items():
        x,y,bw,bh=boxes[id]
        parts.append(f'<rect x="{x}" y="{y}" width="{bw}" height="{bh}" fill="white" stroke="#181818" stroke-width="1.8"/>')
        if d.slug=='task-diagram':
            parts.append(f'<line x1="{x}" y1="{y+38}" x2="{x+bw}" y2="{y+38}" stroke="#181818" stroke-width="1.8"/>')
        parts.append(t(x+bw/2,y+25,title,'title'))
        for i,line in enumerate(acts): parts.append(t(x+bw/2,y+63+i*23,line,'body'))
    for (_,_,label,_),(route,(x,y)) in zip(d.edges,arrows):
        xy=' '.join(f'{a},{b}' for a,b in route)
        parts.append(f'<polyline points="{xy}" fill="none" stroke="#181818" stroke-width="1.8" marker-end="url(#arrow)"/>')
        for i,line in enumerate(label.splitlines()): parts.append(t(x,y+i*17,line))
    return '\n'.join(parts+['</svg>\n'])

def connect_cell(parent, i, edge, points=None, boxes=None, label=None):
    a,b,guard,_=edge
    base='html=1;fontFamily=monospace;fontSize=12;endArrow=block;endFill=1;strokeColor=#181818;labelBackgroundColor=#ffffff;'
    if points:
        x,y,w,h=boxes[a]; tx,ty,tw,th=boxes[b]
        p0,p1=points[0],points[-1]
        base+=(f'exitX={(p0[0]-x)/w:.4f};exitY={(p0[1]-y)/h:.4f};exitPerimeter=0;'
               f'entryX={(p1[0]-tx)/tw:.4f};entryY={(p1[1]-ty)/th:.4f};entryPerimeter=0;')
    else:
        base+='edgeStyle=orthogonalEdgeStyle;loopStyle=orthogonalLoopStyle;rounded=0;'
    if a==b:
        base+='edgeStyle=segmentEdgeStyle;orthogonalLoop=0;rounded=0;'
    edgecell=ET.SubElement(parent,'mxCell' ,id=f'e{i}',parent='1',edge='1',source=a,target=b,
                           value=escape(label if label is not None else guard).replace('\n','<br>'),style=base)
    geom=ET.SubElement(edgecell,'mxGeometry',attrib={'as':'geometry','relative':'1'})
    if a==b:
        geom.set('x','0')
        geom.set('y','0')
        # Label outside the U, never over its return arrowhead.
        ET.SubElement(geom,'mxPoint',x=str(-18-3*max(len(z) for z in (label or guard).splitlines())),y='0',attrib={'as':'offset'})
    if points and len(points)>2:
        arr=ET.SubElement(geom,'Array',attrib={'as':'points'})
        for x,y in points[1:-1]: ET.SubElement(arr,'mxPoint',x=str(x+20),y=str(y+52))

def edit_page(d, plain=None):
    source=Path('upload')/d.original
    original=ET.parse(source).getroot().find('diagram/mxGraphModel') if source.is_file() else None
    props=original.attrib if original is not None else {'grid':'1','gridSize':'10','page':'1','pageScale':'1'}
    p=ET.SubElement(XML,'diagram',id=d.slug,name=d.title)
    custom=d.slug in MANUAL
    boxes={}
    if custom:
        width,height,boxes,routes=MANUAL[d.slug]
    else:
        for ln in plain:
            typ,*cols=ln
            if typ=='graph':
                width,height=(float(x)*110 for x in cols[1:3])
            if typ=='node':
                k=cols[0]
                cx,cy,w,h=(float(x)*110 for x in cols[1:5])
                boxes[k]=(cx-w/2,height-cy-h/2,w,h)
    if not custom:
        leftmost=min([0]+[loop_ports(boxes[a])[1][0]-18-7*max(map(len,loop_label(g).splitlines()))
                               for a,b,g,_ in d.edges if a==b])
        if leftmost<0:
            boxes={key:(x-leftmost,y,w,h) for key,(x,y,w,h) in boxes.items()}
            width-=leftmost
    m=ET.SubElement(p,'mxGraphModel' ,dict(props,pageWidth=str(int(width+90)),pageHeight=str(int(height+225)),dx='0',dy='0'))
    n=ET.SubElement(m,'root')
    ET.SubElement(n,'mxCell',id='0')
    ET.SubElement(n,'mxCell',id='1',parent='0')
    def cell(key,label,x,y,w,h,style,parent='1'):
        c=ET.SubElement(n,'mxCell',id=key,vertex='1',parent=parent,value=label,style=style)
        ET.SubElement(c,'mxGeometry',x=str(x),y=str(y),width=str(w),height=str(h),attrib={'as':'geometry'})
    cell('title',escape(d.title),18,8,width+8,33,'text;html=1;align=left;fontStyle=1;fontSize=21;')
    for k,(t,acts,kind) in d.nodes.items():
        x,y,w,h=boxes[k]
        if kind=='task':
            cell(k,escape(t),x+20,y+52,w,h,
                 'swimlane;html=1;startSize=38;horizontal=1;rounded=0;fontStyle=1;fontSize=17;fillColor=#ffffff;strokeColor=#181818;')
            body='<br>'.join(escape(x) for x in acts)
            cell(k+'_body',body,7,42,w-14,h-47,'text;html=1;align=center;verticalAlign=middle;fontSize=15;',parent=k)
        else:
            body='<b>'+escape(t)+'</b>'+''.join('<br><font face="monospace">'+escape(x)+'</font>' for x in acts)
            shape='ellipse' if kind=='state' else 'rectangle'
            cell(k,body,x+20,y+52,w,h,
                 f'{shape};whiteSpace=wrap;html=1;fillColor=#ffffff;strokeColor=#181818;fontSize=13;')
    for i,e in enumerate(d.edges):
        a,b,g,_=e
        if a==b:
            connect_cell(n,i,e,loop_ports(boxes[a]),boxes,loop_label(g))
        else:
            connect_cell(n,i,e,routes[i][0] if custom else None,boxes)
    cell('caption',escape(d.source)+'<br>'+escape(d.note),20,height+65,width+45,100,
         'text;html=1;whiteSpace=wrap;align=left;verticalAlign=top;fontSize=13;')

def build():
    OUT.mkdir(parents=True,exist_ok=True)
    for d in D:
        if d.slug in MANUAL:
            svg=task_svg(d)
            edit_page(d)
        else:
            dot=dot_code(d)
            svg=sp.check_output(['dot','-Tsvg'],input=dot,text=True)
            import shlex
            svg=svg_loops(svg,d)
            plain=sp.check_output(['dot','-Tplain'],input=dot,text=True)
            edit_page(d,[shlex.split(ln) for ln in plain.splitlines() if ln])
        (OUT/(d.slug+'.svg')).write_text(svg)
    ET.indent(XML)
    ET.ElementTree(XML).write(OUT/'Romi_Final_Diagrams.drawio',encoding='utf-8',xml_declaration=True)

if __name__=='__main__':
    build()
