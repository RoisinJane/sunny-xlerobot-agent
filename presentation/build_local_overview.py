from pathlib import Path
from xml.sax.saxutils import escape
import zipfile
from PIL import Image, ImageDraw, ImageFont

OUT=Path(__file__).parent / 'local_overview'
OUT.mkdir(exist_ok=True)
W,H=1920,1080
C={'ink':'182B49','muted':'61718A','blue':'2463CC','teal':'087F8C','purple':'7452AD','amber':'AD7419','line':'C9D5E5','bg':'F5F8FC'}
FONT='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
BOLD='/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc'
slides=[]
class Slide:
 def __init__(self,title,sub,num):
  self.items=[]; self.title=title
  self.rect(0,0,W,H,'FFFFFF',None)
  self.rect(60,57,9,58,C['blue'],None)
  self.text(92,49,title,44,C['ink'],True)
  self.text(92,120,sub,23,C['muted'])
  self.text(60,1025,'SUNNY XLEROBOT  /  2026.09  /  ARCHITECTURE / NOT LIVE STATUS',18,C['muted'])
  self.text(1780,1020,f'{num:02d} / 01',22,C['muted'])
 def rect(self,x,y,w,h,fill,stroke=None,dash=False):self.items.append(('rect',x,y,w,h,fill,stroke,dash))
 def text(self,x,y,s,size=24,color=None,bold=False):
  while ImageFont.truetype(BOLD if bold else FONT,size).getlength(s)>1860-x: size-=1
  self.items.append(('text',x,y,s,size,color or C['ink'],bold))
 def box(self,x,y,w,h,title,lines,color='blue',dash=False,fill='F5F8FC'):
  self.rect(x,y,w,h,fill,C[color],dash)
  size=29
  while ImageFont.truetype(BOLD,size).getlength(title)>w-44: size-=1
  self.text(x+22,y+18,title,size,C[color],True)
  for i,l in enumerate(lines):
   body_size=21
   while ImageFont.truetype(FONT,body_size).getlength(l)>w-44: body_size-=1
   self.text(x+22,y+60+i*29,l,body_size)
 def arrow(self,x1,y1,x2,y2,color='blue',dash=False,both=False):self.items.append(('line',x1,y1,x2,y2,C.get(color,color),dash,both))
 def label(self,x,y,s,color='muted'):self.text(x,y,s,20,C[color])

s=Slide('Sunny XLeRobot · System Overview','Natural language → Tool calls → Local robot control → State and visual feedback',1)
s.box(60,200,390,130,'Cloud Model',['GPT-6 Astra · Reasoning / tool use'],'purple',fill='F6F2FB')
s.arrow(250,330,250,390,'purple',both=True);s.label(273,345,'API','purple')
s.text(530,212,'AI-driven decisions. On-robot execution.',34,C['ink'],True)
s.text(530,269,'The model selects tools; Jetson executes motor commands.',24,C['muted'])
s.text(530,309,'State and camera observations support the next decision.',24,C['muted'])
s.box(60,390,390,200,'Local · AI Client',['Codex CLI','ros-mcp · ROS tool adapter','Robot spec: sunnyxlerobot.yaml'])
s.box(530,390,390,200,'Jetson · ROS Transport',['WebSocket over SSH tunnel','rosbridge + rosapi','ROS 2 Humble · Ubuntu 22.04'])
s.box(1000,390,390,200,'Jetson · Robot Control',['xlerobot_bridge','Local loop / feedback / stop','LeRobot Feetech motor interface'])
s.box(1470,390,390,200,'XLeRobot · Hardware',['Two arms: 5 joints + gripper each','Head: 2 joints','Base: 3 omni wheels'],'teal',fill='EDF8F7')
for x in [450,920,1390]:s.arrow(x,470,x+80,470,both=True)
s.label(550,615,'Blue links: commands → / state and results ←')
s.box(1470,740,390,150,'Three Cameras',['Head: Gemini 335 RGB','Left wrist RGB / right wrist RGB'],'teal',fill='EDF8F7')
s.box(1000,740,390,150,'Camera Nodes',['Publish ROS Image','On-demand images → Agent'],'teal',fill='EDF8F7')
s.box(530,740,390,150,'web_video_server',['ROS images → HTTP video','Access through SSH tunnel'],'teal',fill='EDF8F7')
s.box(60,740,390,150,'Local Browser',['Live video for the operator','Agent vision uses image tools'],'teal',fill='EDF8F7')
for x in [1470,1000,530]:s.arrow(x,820,x-80,820,'teal')
s.arrow(1195,740,1195,690,'teal');s.arrow(1195,690,250,690,'teal');s.arrow(250,690,250,590,'teal');s.label(530,656,'On-demand images → Agent','teal')
s.rect(60,936,1800,58,'FFF7E8',None)
s.text(82,948,'Task extensions: kinematics / hand-eye / depth / pick-and-place / Nav2 / delivery — software added; hardware validation pending',24,C['amber'])
slides.append(s)

# Export exactly the same layout to SVG, high resolution PNG and editable OOXML.
def rgb(c):return '#'+c
for index,s in enumerate(slides,1):
 svg=[f'<svg xmlns="http://www.w3.org/2000/svg" width="1920" height="1080" viewBox="0 0 1920 1080">']
 im=Image.new('RGB',(3840,2160),'white'); d=ImageDraw.Draw(im)
 for item in s.items:
  kind,*a=item
  if kind=='rect':
   x,y,w,h,fill,stroke,dash=a
   svg.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="12" fill="#{fill}" stroke="#{stroke or fill}" stroke-width="2"'+(' stroke-dasharray="10 7"' if dash else '')+'/>')
   d.rounded_rectangle((x*2,y*2,(x+w)*2,(y+h)*2),radius=20,fill=rgb(fill),outline=rgb(stroke) if stroke else None,width=3)
   if dash and stroke:
    for xx in range(int(x+12),int(x+w-12),18):
     for yy in (y,y+h):d.line((xx*2,yy*2,min(xx+10,x+w-12)*2,yy*2),fill=rgb(stroke),width=5)
  elif kind=='text':
   x,y,t,size,color,bold=a
   svg.append(f'<text x="{x}" y="{y+size}" font-family="Noto Sans CJK SC,Microsoft YaHei,sans-serif" font-size="{size}" font-weight="{700 if bold else 400}" fill="#{color}">{escape(t)}</text>')
   f=ImageFont.truetype(BOLD if bold else FONT,size*2)
   d.text((x*2,y*2),t,font=f,fill=rgb(color),anchor='lt')
  else:
   x1,y1,x2,y2,color,dash,both=a
   svg.append(f'<path d="M{x1} {y1} L{x2} {y2}" stroke="#{color}" stroke-width="3" fill="none"'+(' stroke-dasharray="9 6"' if dash else '')+'/>')
   if dash:
    import math
    length=math.hypot(x2-x1,y2-y1)
    for off in range(0,int(length),16):
     end=min(off+9,length);d.line(((x1+(x2-x1)*off/length)*2,(y1+(y2-y1)*off/length)*2,(x1+(x2-x1)*end/length)*2,(y1+(y2-y1)*end/length)*2),fill=rgb(color),width=5)
   else:d.line((x1*2,y1*2,x2*2,y2*2),fill=rgb(color),width=5)
   import math
   for xx,yy,px,py in [(x2,y2,x1,y1)]+([(x1,y1,x2,y2)] if both else []):
    angle=math.atan2(yy-py,xx-px); pts=[(xx,yy),(xx-12*math.cos(angle)+6*math.sin(angle),yy-12*math.sin(angle)-6*math.cos(angle)),(xx-12*math.cos(angle)-6*math.sin(angle),yy-12*math.sin(angle)+6*math.cos(angle))]
    svg.append('<polygon points="'+' '.join(f'{u},{v}' for u,v in pts)+f'" fill="#{color}"/>')
    d.polygon([(u*2,v*2) for u,v in pts],fill=rgb(color))
 svg.append('</svg>');(OUT/'System_Overview_Local.svg').write_text('\n'.join(svg));im.save(OUT/'System_Overview_Local.png')

NS='xmlns:a="http://schemas.openxmlformats.org/drawingml/2006/main" xmlns:r="http://schemas.openxmlformats.org/officeDocument/2006/relationships" xmlns:p="http://schemas.openxmlformats.org/presentationml/2006/main"'
def emu(x):return round(x*6350)
def xf(x,y,w,h,flip=''):return f'<a:xfrm {flip}><a:off x="{emu(x)}" y="{emu(y)}"/><a:ext cx="{emu(w)}" cy="{emu(h)}"/></a:xfrm>'
def color(c):return f'<a:solidFill><a:srgbClr val="{c}"/></a:solidFill>'
parts={}
def add(path,s):parts[path]=s
for index,s in enumerate(slides,1):
 shapes=['<p:nvGrpSpPr><p:cNvPr id="1" name=""/><p:cNvGrpSpPr/><p:nvPr/></p:nvGrpSpPr><p:grpSpPr/>']
 for sid,item in enumerate(s.items,2):
  kind,*a=item
  if kind=='line':
   x1,y1,x2,y2,c,dash,both=a
   shapes.append(f'<p:cxnSp><p:nvCxnSpPr><p:cNvPr id="{sid}" name="Arrow {sid}"/><p:cNvCxnSpPr/><p:nvPr/></p:nvCxnSpPr><p:spPr>'+xf(min(x1,x2),min(y1,y2),abs(x2-x1),abs(y2-y1),f'flipH="{int(x2<x1)}" flipV="{int(y2<y1)}"')+f'<a:prstGeom prst="line"><a:avLst/></a:prstGeom><a:ln w="19050">{color(c)}'+('<a:prstDash val="dash"/>' if dash else '')+('<a:headEnd type="triangle"/>' if both else '')+'<a:tailEnd type="triangle"/></a:ln></p:spPr></p:cxnSp>');continue
  nv=f'<p:nvSpPr><p:cNvPr id="{sid}" name="{kind} {sid}"/><p:cNvSpPr/><p:nvPr/></p:nvSpPr>'
  if kind=='rect':
   x,y,w,h,fill,stroke,dash=a
   props=xf(x,y,w,h)+'<a:prstGeom prst="roundRect"><a:avLst><a:gd name="adj" fmla="val 5000"/></a:avLst></a:prstGeom>'+color(fill)
   props+=f'<a:ln w="12700">{color(stroke)}'+('<a:prstDash val="dash"/>' if dash else '')+'</a:ln>' if stroke else '<a:ln><a:noFill/></a:ln>'
   body=''
  else:
   x,y,t,size,c,bold=a;w=min(1860-x,max(100,len(t)*size));h=size*1.7
   props=xf(x,y,w,h)+'<a:prstGeom prst="rect"><a:avLst/></a:prstGeom><a:noFill/><a:ln><a:noFill/></a:ln>'
   body=f'<p:txBody><a:bodyPr wrap="none" lIns="0" rIns="0" tIns="0" bIns="0"/><a:lstStyle/><a:p><a:pPr/><a:r><a:rPr lang="en-US" sz="{round(size*50)}" b="{int(bold)}">{color(c)}<a:latin typeface="Noto Sans CJK SC"/><a:ea typeface="Noto Sans CJK SC"/></a:rPr><a:t>{escape(t)}</a:t></a:r><a:endParaRPr/></a:p></p:txBody>'
  shapes.append(f'<p:sp>{nv}<p:spPr>{props}</p:spPr>{body}</p:sp>')
 add(f'ppt/slides/slide{index}.xml',f'<p:sld {NS}><p:cSld><p:spTree>'+''.join(shapes)+'</p:spTree></p:cSld><p:clrMapOvr><a:masterClrMapping/></p:clrMapOvr></p:sld>')
 add(f'ppt/slides/_rels/slide{index}.xml.rels','<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships"><Relationship Id="rId1" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/slideLayout" Target="../slideLayouts/slideLayout1.xml"/></Relationships>')
add('ppt/presentation.xml',f'<p:presentation {NS}><p:sldMasterIdLst><p:sldMasterId id="2147483648" r:id="rId3"/></p:sldMasterIdLst><p:sldIdLst><p:sldId id="256" r:id="rId1"/></p:sldIdLst><p:sldSz cx="12192000" cy="6858000"/><p:notesSz cx="6858000" cy="9144000"/></p:presentation>')
REL='http://schemas.openxmlformats.org/officeDocument/2006/relationships/'
def rels(entries):return '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'+''.join(f'<Relationship Id="rId{i}" Type="{REL+t}" Target="{p}"/>' for i,t,p in entries)+'</Relationships>'
add('_rels/.rels',rels([(1,'officeDocument','ppt/presentation.xml')]))
add('ppt/_rels/presentation.xml.rels',rels([(1,'slide','slides/slide1.xml'),(3,'slideMaster','slideMasters/slideMaster1.xml')]))
group='<p:spTree><p:nvGrpSpPr><p:cNvPr id="1" name=""/><p:cNvGrpSpPr/><p:nvPr/></p:nvGrpSpPr><p:grpSpPr/></p:spTree>'
add('ppt/slideMasters/slideMaster1.xml',f'<p:sldMaster {NS}><p:cSld>{group}</p:cSld><p:clrMap accent1="accent1" accent2="accent2" accent3="accent3" accent4="accent4" accent5="accent5" accent6="accent6" bg1="lt1" bg2="lt2" folHlink="folHlink" hlink="hlink" tx1="dk1" tx2="dk2"/><p:sldLayoutIdLst><p:sldLayoutId id="2147483649" r:id="rId1"/></p:sldLayoutIdLst></p:sldMaster>')
add('ppt/slideMasters/_rels/slideMaster1.xml.rels',rels([(1,'slideLayout','../slideLayouts/slideLayout1.xml')]))
add('ppt/slideLayouts/slideLayout1.xml',f'<p:sldLayout {NS} type="blank" preserve="1"><p:cSld name="Blank">{group}</p:cSld><p:clrMapOvr><a:masterClrMapping/></p:clrMapOvr></p:sldLayout>')
add('ppt/slideLayouts/_rels/slideLayout1.xml.rels',rels([(1,'slideMaster','../slideMasters/slideMaster1.xml')]))
ct={'ppt/presentation.xml':'presentation.main','ppt/slides/slide1.xml':'slide','ppt/slideMasters/slideMaster1.xml':'slideMaster','ppt/slideLayouts/slideLayout1.xml':'slideLayout'}
add('[Content_Types].xml','<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="xml" ContentType="application/xml"/>'+''.join(f'<Override PartName="/{p}" ContentType="application/vnd.openxmlformats-officedocument.presentationml.{t}+xml"/>' for p,t in ct.items())+'</Types>')
with zipfile.ZipFile(OUT/'Sunny_System_Overview_Local.pptx','w',zipfile.ZIP_DEFLATED) as z:
 for p,v in parts.items():z.writestr(p,v)
print('Created single-slide editable PPTX, SVG and 4K PNG files in',OUT)
