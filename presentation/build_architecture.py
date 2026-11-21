from pathlib import Path
from xml.sax.saxutils import escape
import zipfile
from PIL import Image, ImageDraw, ImageFont

OUT=Path(__file__).parent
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
  self.text(1780,1020,f'{num:02d} / 02',22,C['muted'])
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
s.box(530,200,860,130,'Alternative Entry: Inspect Robots Agent',['LLMAgentPolicy + Sunny adapter; shares the same ROS executor'],'purple',True,'F6F2FB')
s.arrow(1200,330,1200,390,'purple',True)
s.box(60,390,390,200,'MacBook · AI Client',['Codex CLI','ros-mcp · ROS tool adapter','Robot spec: sunnyxlerobot.yaml'])
s.box(530,390,390,200,'Jetson · ROS Transport',['WebSocket over SSH tunnel','rosbridge + rosapi','ROS 2 Humble · Ubuntu 22.04'])
s.box(1000,390,390,200,'Jetson · Robot Control',['xlerobot_bridge','Local loop / feedback / stop','LeRobot Feetech motor interface'])
s.box(1470,390,390,200,'XLeRobot · Hardware',['Two arms: 5 joints + gripper each','Head: 2 joints','Base: 3 omni wheels'],'teal',fill='EDF8F7')
for x in [450,920,1390]:s.arrow(x,470,x+80,470,both=True)
s.label(550,615,'Blue links: commands → / state and results ←')
s.box(1470,740,390,150,'Three Cameras',['Head: Gemini 335 RGB','Left wrist RGB / right wrist RGB'],'teal',fill='EDF8F7')
s.box(1000,740,390,150,'Camera Nodes',['Publish ROS Image','On-demand images → Agent'],'teal',fill='EDF8F7')
s.box(530,740,390,150,'web_video_server',['ROS images → HTTP video','Access through SSH tunnel'],'teal',fill='EDF8F7')
s.box(60,740,390,150,'Mac Browser',['Live video for the operator','Agent vision uses image tools'],'teal',fill='EDF8F7')
for x in [1470,1000,530]:s.arrow(x,820,x-80,820,'teal')
s.arrow(1195,740,1195,690,'teal');s.arrow(1195,690,250,690,'teal');s.arrow(250,690,250,590,'teal');s.label(530,656,'On-demand images → Agent','teal')
s.rect(60,936,1800,58,'FFF7E8',None)
s.text(82,948,'Task extensions: kinematics / hand-eye / depth / pick-and-place / Nav2 / delivery — software added; hardware validation pending',24,C['amber'])
slides.append(s)

s=Slide('Sunny XLeRobot · Detailed Architecture','Two agent entry points share one ROS executor, with separate control, vision and autonomous task layers',2)
for x,w,title in [(50,400,'MACBOOK / CLOUD MODEL'),(490,930,'JETSON · ROS 2 HUMBLE'),(1460,410,'ROBOT / USB HARDWARE')]:
 s.rect(x,188,w,750,'F5F8FC',None);s.rect(x,188,w,57,'E7EEF8',None);s.text(x+18,202,title,25,C['ink'],True)
s.box(70,275,360,135,'Codex CLI + Cloud Model',['Task reasoning / tool calls','Decide from state and images'])
s.box(70,480,360,125,'ros-mcp',['ROS discovery / tool calls','WebSocket over SSH tunnel'])
s.arrow(250,410,250,480,both=True)
s.box(510,275,430,140,'Inspect Robots Entry',['LLMAgentPolicy → Sunny adapter','Observe → Act → Stop → Observe'],'purple',True,'F6F2FB')
s.box(980,275,420,140,'Task Extensions · Pending',['Trajectories / depth / hand-eye','Pick-and-place / Nav2 / delivery'],'amber',True,'FFF7E8')
s.arrow(740,415,740,445,'purple',True);s.arrow(740,445,960,445,'purple',True);s.arrow(960,445,960,480,'purple',True)
s.arrow(1190,415,1190,440,'amber',True);s.arrow(1190,440,1020,440,'amber',True);s.arrow(1020,440,1020,480,'amber',True)
s.box(510,480,270,150,'ROS Transport',['rosbridge + rosapi','Local port 9090','Services / topics / actions'])
s.box(825,480,270,150,'xlerobot_bridge',['ROS service endpoints','Local control loop','State / diagnostics / stop'])
s.box(1140,480,260,150,'Feetech Backend',['LeRobot bus driver','2 stable by-id serial ports','Single serial-port owner'])
s.arrow(430,550,510,550,both=True);s.arrow(780,550,825,550,both=True);s.arrow(1095,550,1140,550,both=True)
s.box(1480,480,370,150,'Actuators',['Bus 1: left arm + head','Bus 2: right arm + omni base','Encoder feedback → Controller'],'teal',fill='EDF8F7')
s.arrow(1400,550,1480,550,both=True)
s.rect(510,657,890,95,'EAF0F9',None)
s.text(529,668,'Services: get_status / enable / move_joints / move_base / stop',22,C['blue'])
s.text(529,707,'Guards: calibration hash / target bounds / speed / timeouts / stop and faults',21,C['ink'])
s.box(1480,785,370,120,'Three RGB Cameras',['Head / left wrist / right wrist'],'teal',fill='EDF8F7')
s.box(1140,785,260,120,'Camera Nodes',['ROS Image + timestamps'],'teal',fill='EDF8F7')
s.box(825,785,270,120,'web_video_server',['Images → HTTP video'],'teal',fill='EDF8F7')
s.box(70,785,360,120,'Mac Browser',['View video via SSH forwarding'],'teal',fill='EDF8F7')
s.arrow(1480,845,1400,845,'teal');s.arrow(1140,845,1095,845,'teal');s.arrow(825,845,430,845,'teal')
s.label(485,860,'Video for the operator','teal')
s.arrow(1270,785,1270,770,'teal');s.arrow(1270,770,500,770,'teal');s.arrow(500,770,500,641,'teal');s.arrow(500,641,645,641,'teal');s.arrow(645,641,645,630,'teal');s.label(550,762,'', 'teal')
s.label(80,680,'Robot spec: sunnyxlerobot.yaml')
s.label(80,716,'Image tools / Observation → Model')
s.rect(50,951,1820,53,'FFF7E8',None)
s.text(70,963,'Solid: existing control / vision   |   Purple dashed: agent API loop pending   |   Orange dashed: task hardware validation pending',22,C['amber'])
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
 svg.append('</svg>');(OUT/f'0{index}_architecture.svg').write_text('\n'.join(svg));im.save(OUT/f'0{index}_architecture.png')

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
add('ppt/presentation.xml',f'<p:presentation {NS}><p:sldMasterIdLst><p:sldMasterId id="2147483648" r:id="rId3"/></p:sldMasterIdLst><p:sldIdLst><p:sldId id="256" r:id="rId1"/><p:sldId id="257" r:id="rId2"/></p:sldIdLst><p:sldSz cx="12192000" cy="6858000"/><p:notesSz cx="6858000" cy="9144000"/></p:presentation>')
REL='http://schemas.openxmlformats.org/officeDocument/2006/relationships/'
def rels(entries):return '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'+''.join(f'<Relationship Id="rId{i}" Type="{REL+t}" Target="{p}"/>' for i,t,p in entries)+'</Relationships>'
add('_rels/.rels',rels([(1,'officeDocument','ppt/presentation.xml')]))
add('ppt/_rels/presentation.xml.rels',rels([(1,'slide','slides/slide1.xml'),(2,'slide','slides/slide2.xml'),(3,'slideMaster','slideMasters/slideMaster1.xml')]))
group='<p:spTree><p:nvGrpSpPr><p:cNvPr id="1" name=""/><p:cNvGrpSpPr/><p:nvPr/></p:nvGrpSpPr><p:grpSpPr/></p:spTree>'
add('ppt/slideMasters/slideMaster1.xml',f'<p:sldMaster {NS}><p:cSld>{group}</p:cSld><p:clrMap accent1="accent1" accent2="accent2" accent3="accent3" accent4="accent4" accent5="accent5" accent6="accent6" bg1="lt1" bg2="lt2" folHlink="folHlink" hlink="hlink" tx1="dk1" tx2="dk2"/><p:sldLayoutIdLst><p:sldLayoutId id="2147483649" r:id="rId1"/></p:sldLayoutIdLst></p:sldMaster>')
add('ppt/slideMasters/_rels/slideMaster1.xml.rels',rels([(1,'slideLayout','../slideLayouts/slideLayout1.xml')]))
add('ppt/slideLayouts/slideLayout1.xml',f'<p:sldLayout {NS} type="blank" preserve="1"><p:cSld name="Blank">{group}</p:cSld><p:clrMapOvr><a:masterClrMapping/></p:clrMapOvr></p:sldLayout>')
add('ppt/slideLayouts/_rels/slideLayout1.xml.rels',rels([(1,'slideMaster','../slideMasters/slideMaster1.xml')]))
ct={'ppt/presentation.xml':'presentation.main','ppt/slides/slide1.xml':'slide','ppt/slides/slide2.xml':'slide','ppt/slideMasters/slideMaster1.xml':'slideMaster','ppt/slideLayouts/slideLayout1.xml':'slideLayout'}
add('[Content_Types].xml','<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="xml" ContentType="application/xml"/>'+''.join(f'<Override PartName="/{p}" ContentType="application/vnd.openxmlformats-officedocument.presentationml.{t}+xml"/>' for p,t in ct.items())+'</Types>')
with zipfile.ZipFile(OUT/'Sunny_XLeRobot_Architecture.pptx','w',zipfile.ZIP_DEFLATED) as z:
 for p,v in parts.items():z.writestr(p,v)
print('Created 2-slide editable PPTX, SVG and 4K PNG files in',OUT)
