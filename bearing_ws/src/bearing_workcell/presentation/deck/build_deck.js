const P=require("pptxgenjs"),fs=require("fs"),React=require("react"),{renderToStaticMarkup}=require("react-dom/server"),sharp=require("sharp"),Lu=require("react-icons/lu"),{applyTheme}=require(process.env.PPTX_SKILL+"/scripts/apply_theme.js");
const V=(process.env.VIDEO_DIR||"videos")+"/",CAP="../captures/",VAR=process.env.VAR||"base",OUT=process.env.OUT||"deck.pptx";
const N=JSON.parse(fs.readFileSync("notes.json","utf8"));
const NAME="데이터 기반 베어링 후공정 비전 검사·분류 및 AMR 배치 이송 자동화 시스템";
const THEME={name:"베어링 디지털 트윈",headFontFace:"맑은 고딕",bodyFontFace:"맑은 고딕",colors:{dk1:"122B3A",lt1:"FFFFFF",dk2:"526D7A",lt2:"F2F7F9",accent1:"0D6E7E",accent2:"D97706",accent3:"10B981",accent4:"1B5E8A",accent5:"5EEAD4",accent6:"C0392B",hlink:"0D6E7E",folHlink:"526D7A"}};
const D={base:{line:"D3E0E8",tint:"E3F1F4",pl:"B5D"+"9E0",col1:"E8F"+"2F7",bar:"122B3A",bg:"img/bg.png",rad:1,sub:"C9D"+"CE3",mint:"5EEAD4",pillbg:"12474"+"D"},
dark:{line:"2B4358",tint:"16324A",pl:"2F6B8A",col1:"1A3044",bar:"0B5C73",bg:"img/bg_dark.png",rad:1,sub:"B9CBD8",mint:"7DF3E1",pillbg:"14364A"},
char:{line:"D9DADC",tint:"FFF1E3",pl:"F2B273",col1:"F1F1F2",bar:"26282C",bg:"img/bg_char.png",rad:.02,sub:"D2D3D6",mint:"FFB45C",pillbg:"3A3C41",band:1}}[VAR];
if(VAR=="dark")Object.assign(THEME.colors,{dk1:"EDF4F8",lt1:"0E1A26",dk2:"A9BFCC",lt2:"152636",accent1:"3CC8D6",accent2:"F59E3B",accent3:"34D399",accent4:"2F7FB8",accent6:"FF7B72"});
if(VAR=="char")Object.assign(THEME.colors,{dk1:"26282C",dk2:"5F6368",lt2:"F6F6F7",accent1:"C2560A",accent2:"E8730C",accent3:"5F6368",accent4:"3A3D43",accent6:"B3261E"});
const p=new P();p.layout="LAYOUT_WIDE";p.title=NAME;p.author="강주호, 임나경";p.theme={headFontFace:"맑은 고딕",bodyFontFace:"맑은 고딕"};
const C=p.SchemeColor,INK=C.text1,W=C.background1,GR=C.text2,PALE=C.background2,TEAL=C.accent1,OR=C.accent2,GN=C.accent3,BL=C.accent4,MINT=D.mint,RED=C.accent6,LINE=D.line,TINT=D.tint,WT="FFFFFF";
const X=.48,FW=12.37;
const ph=(name,type,x,y,w,h,o)=>({placeholder:{options:Object.assign({name,type,x,y,w,h,margin:0},o),text:""}});
p.defineSlideMaster({title:"표지",background:{path:D.bg},objects:[ph("title","title",.63,2.2,8.3,1.25,{fontSize:32,bold:true,color:WT,valign:"top",align:"left"}),ph("body","body",.63,3.6,8.1,.8,{fontSize:16,color:D.sub,valign:"top",align:"left"})]});
p.defineSlideMaster({title:"본문",background:{color:W},objects:[...(D.band?[{rect:{x:0,y:0,w:13.333,h:1.24,fill:{color:D.bar}}}]:[]),ph("title","title",X,.3,9.2,.55,{fontSize:28,bold:true,color:D.band?WT:INK,valign:"middle",align:"left"}),ph("sub","body",X,.86,12.3,.32,{fontSize:15,color:D.band?D.sub:GR,valign:"middle",align:"left"}),
 {line:{x:X,y:7.1,w:FW,h:0,line:{color:LINE,width:.75}}},{text:{text:NAME,options:{x:X,y:7.15,w:8,h:.25,fontSize:10,color:GR,margin:0}}}],slideNumber:{x:12.25,y:7.15,w:.6,h:.25,fontSize:10,color:GR,align:"right",margin:0}});
["도입","실물 공정","AI 구현","팀 협업","마무리","부록"].forEach(t=>p.addSection({title:t}));
let n=0;const icons={};
async function loadIcons(){for(const k of ["LuEye","LuGrab","LuBot","LuTruck","LuRuler","LuScanSearch","LuMessageSquareWarning","LuRadio","LuBox","LuFactory","LuCircleCheck","LuHand","LuLayers","LuDatabase","LuBan","LuListChecks","LuSearch","LuUserCheck"]){if(!Lu[k])throw Error("icon "+k);const svg=renderToStaticMarkup(React.createElement(Lu[k],{size:256,color:"#FFFFFF"}));icons[k]="image/png;base64,"+(await sharp(Buffer.from(svg)).png().toBuffer()).toString("base64");}}
function T(s,t,x,y,w,h,o={}){s.addText(t,Object.assign({isTextBox:true,x,y,w,h,margin:0,fontSize:15,color:INK,valign:"top",align:"left",objectName:"글"},o));}
const pillW=t=>[...t].reduce((a,c)=>a+(c.charCodeAt(0)>255?.165:.095),.3);
function PILL(s,t,x,y,o={}){const w=o.w||pillW(t);s.addText(t,{shape:"roundRect",rectRadius:.15*D.rad,x,y,w,h:.3,fill:{color:o.fill||TINT},line:{color:o.line||D.pl,width:1},color:o.color||TEAL,bold:true,fontSize:11,align:"center",valign:"middle",margin:0,objectName:"배지 "+t});return w;}
function S(sec,title,sub,pill,note){const s=p.addSlide({masterName:"본문",sectionTitle:sec});s.addText(title,{placeholder:"title"});s.addText(sub,{placeholder:"sub"});const w=pillW(pill);PILL(s,pill,X+FW-w,.4);s.addNotes(note);n++;return s;}
const CARD=(s,x,y,w,h,o={})=>s.addShape("roundRect",{x,y,w,h,rectRadius:.12*D.rad,fill:{color:o.fill||PALE},line:{color:o.line||LINE,width:o.lw||1},objectName:"카드"});
function IC(s,k,x,y,col=TEAL,d=.56){s.addShape("ellipse",{x,y,w:d,h:d,fill:{color:col},objectName:"아이콘 배경"});s.addImage({data:icons[k],x:x+d*.24,y:y+d*.24,w:d*.52,h:d*.52,altText:"",objectName:"아이콘"});}
// 카드: 아이콘 + 라벨 + 제목 + 설명
function FC(s,x,y,w,h,k,col,lab,tt,body,o={}){CARD(s,x,y,w,h);IC(s,k,x+.2,y+.2,col);T(s,[...(lab?[{text:lab,options:{bold:true,fontSize:12,color:col,breakLine:true}}]:[]),{text:tt,options:{bold:true,fontSize:o.ts||17,breakLine:true}},{text:body,options:{fontSize:o.bs||14,color:GR}}],x+.92,y+.17,w-1.05,h-.25);}
function BAR(s,lab,txt,y,h=.5){s.addText([{text:lab+"   ",options:{bold:true,color:MINT}},{text:txt,options:{color:WT}}],{shape:"roundRect",rectRadius:.1*D.rad,x:X,y,w:FW,h,fill:{color:D.bar},fontSize:15,align:"left",valign:"middle",margin:[14,10,0,0],objectName:"강조 바"});}
const dim=f=>{const b=fs.readFileSync(f);if(b[0]==0x89)return[b.readUInt32BE(16),b.readUInt32BE(20)];let i=2;while(i<b.length){const m=b[i+1],l=b.readUInt16BE(i+2);if(m>=0xC0&&m<=0xC2)return[b.readUInt16BE(i+7),b.readUInt16BE(i+5)];i+=2+l;}};
function I(s,f,x,y,w,alt){const[a,b]=dim(f);const h=w*b/a;s.addImage({path:f,x,y,w,h,altText:alt,objectName:"그림 "+alt.slice(0,14)});return h;}
function SLOT(s,name,how,x,y,w,h){s.addText([{text:"자료 넣을 자리",options:{fontSize:12,bold:true,color:OR,breakLine:true}},{text:name,options:{fontSize:18,bold:true,color:INK,breakLine:true}},{text:how,options:{fontSize:13,color:GR}}],{shape:"roundRect",rectRadius:.12*D.rad,x,y,w,h,fill:{color:W},line:{color:OR,width:1.75,dashType:"dash"},align:"center",valign:"middle",margin:12,paraSpaceAfter:5,objectName:"자료자리 "+name});}
const vid=(s,f,cov,x,y,w,h)=>s.addMedia({type:"video",path:V+f,cover:"image/png;base64,"+fs.readFileSync(cov).toString("base64"),x,y,w,h,objectName:"영상"});
function TB(s,head,rows,x,y,w,colW,o={}){const b={type:"solid",pt:.75,color:LINE},bd=[b,b,b,b];
 s.addTable([head.map(h=>({text:h,options:{bold:true,color:WT,fill:{color:BL},fontSize:13,border:bd}}))].concat(rows.map(r=>r.map((c,i)=>{const q=typeof c==="string"?{text:c,options:{}}:c;return{text:q.text,options:Object.assign({border:bd},i==0&&o.first!==false?{bold:true,fill:{color:D.col1}}:{},q.options)};}))),Object.assign({x,y,w,colW,fontSize:14,color:INK,valign:"middle",margin:[.05,.12,.05,.12],objectName:"표"},o.t));}
const AR=(s,x,y,w,h,o={})=>s.addShape("line",{x,y,w,h,line:Object.assign({color:TEAL,width:1.75,endArrowType:"triangle"},o),objectName:"화살표"});

(async()=>{await loadIcons();
// 1 표지
{const s=p.addSlide({masterName:"표지",sectionTitle:"도입"});n++;
PILL(s,"SSAFY 16기 임베디드 로봇 · 관통 프로젝트",.63,.55,{fill:D.pillbg,line:D.mint,color:MINT,w:3.9});
T(s,"2026.12.09 — 2026.12.24",9.2,.55,3.5,.3,{fontSize:12,bold:true,color:D.sub,align:"right",valign:"middle"});
T(s,"디지털 트윈 기반 AI 품질검사 및 다중 로봇 협업 물류 자동화",.63,1.78,8.3,.32,{fontSize:15,bold:true,color:MINT});
s.addText([{text:"데이터 기반 베어링 후공정 비전 검사·분류",options:{breakLine:true}},{text:"및 AMR 배치 이송 자동화 시스템"}],{placeholder:"title"});
s.addText("AI가 불량을 찾고, 로봇 세 대가 분류해 옮기고, 디지털 트윈이 실물을 따라 움직인다",{placeholder:"body"});
s.addImage({path:"img/cover_crop.jpg",x:9.2,y:1.35,w:3.5,h:3.5*1120/1334,altText:"컨베이어, SO-101, Dobot, TurtleBot3가 놓인 실물 작업대",objectName:"작업대 사진"});
[["01 · 프로젝트 목표","검사부터 이송까지 자동화","607ZZ 정상품만 골라 담아 이송하고 빈 트레이를 돌려받는다"],["02 · AI 구현","검사 · 집기 학습 · 장애 진단","젯슨 YOLO, 모방·강화학습, SSAFY GMS Gemini"],["03 · 팀","강주호 · 임나경","강주호: 로봇 통합, 불량 검사, MES\n임나경: 집기 학습, 디지털 트윈"]].forEach(([a,b,c],i)=>{const x=.63+i*4.09;
s.addShape("roundRect",{x,y:5.2,w:3.89,h:1.75,rectRadius:.12*D.rad,fill:{color:WT,transparency:90},line:{color:"6E97A3",width:.75},objectName:"카드"});
T(s,[{text:a,options:{fontSize:12,bold:true,color:MINT,breakLine:true}},{text:b,options:{fontSize:17,bold:true,color:WT,breakLine:true}},{text:c,options:{fontSize:14,color:"D9E6EB"}}],x+.2,5.35,3.55,1.5,{paraSpaceAfter:3});});
s.addNotes(N[0]);}
// 2
{const s=S("도입","프로젝트 목표","검사부터 분류, 이송까지 AI와 로봇으로 잇는다","목표",N[1]);
s.addText([{text:"607ZZ 정상품만 골라 담아 보내고, 빈 트레이까지 돌려받는 자동화 공정",options:{color:WT,bold:true}}],{shape:"roundRect",rectRadius:.1*D.rad,x:X,y:1.35,w:FW,h:.95,fill:{color:D.bar},fontSize:24,align:"center",valign:"middle",margin:8,objectName:"프로젝트 목표 문장"});
CARD(s,X,2.5,6.2,4.4);T(s,"왜 필요한가",X+.2,2.62,5.8,.4,{fontSize:16,bold:true,valign:"middle"});
s.addImage({path:"img/three_crop.jpg",x:X+.2,y:3.1,w:5.8,h:2.127,altText:"왼쪽부터 608ZZ, 606ZZ, 607ZZ 베어링",objectName:"베어링 3종 사진"});
[["608ZZ","22 mm · 큼",.68],["606ZZ","17 mm · 작음",2.6],["607ZZ","19 mm · 정상 규격",4.43]].forEach(([a,b,x],i)=>T(s,[{text:a,options:{bold:true,fontSize:18,color:i==2?TEAL:INK,breakLine:true}},{text:b,options:{fontSize:14,color:GR}}],x,5.33,2.1,.68,{align:"center"}));
T(s,"지름이 2~3 mm만 달라 섞이면 눈으로 가려내기 어렵다",X+.2,6.2,5.8,.5,{fontSize:15,bold:true,align:"center",valign:"middle"});
[["LuSearch",OR,"AI로 불량 골라내기","다른 규격과 표면 불량을 찾아 따로 뺀다"],["LuTruck",TEAL,"로봇으로 옮기기","트레이에 담아 이송하고 빈 트레이를 돌려받는다"],["LuListChecks",BL,"한 화면에서 관리하기","공정 상태를 보고, 문제가 생기면 AI로 원인을 찾는다"]].forEach(([k,c,a,b],i)=>FC(s,6.88,2.5+i*1.5,5.97,1.4,k,c,"목표 "+(i+1),a,b,{ts:18,bs:15}));}
// 3
{const s=S("도입","시스템 구성과 역할","컴퓨터 5대가 로봇 3대와 컨베이어를 움직이고, 1대가 화면으로 보여 준다","최종 실물 실행 기준",N[2]);
const box=(x,y,w,h,t,ls,col,dev)=>{CARD(s,x,y,w,h,{fill:W,line:col,lw:1.75});T(s,[{text:t,options:{bold:true,fontSize:16,breakLine:true}}].concat(ls.map((l,i)=>({text:l.replace("*",""),options:{fontSize:14,bold:l[0]=="*",color:l[0]=="*"?OR:GR,breakLine:i<ls.length-1}}))),x+.17,y+.13,w-.25,h-.2);
 if(dev)s.addText(dev,{shape:"roundRect",rectRadius:.08*D.rad,x:x+.12,y:y+h-.52,w:w-.24,h:.4,fill:{color:col},color:WT,bold:true,fontSize:13,align:"center",valign:"middle",margin:0,objectName:"장비 "+dev});};
box(X,1.4,2.7,1.45,"SSAFY GMS",["*AI · Gemini 언어 모델","원인과 조치를 설명"],GN);
box(4.3,1.4,4.2,1.45,"운영 노트북",["공정 순서 지휘, MES","*AI · 장애 진단 에이전트 (조회만)"],INK);
box(9.4,1.4,3.45,1.45,"디지털 트윈 노트북",["Gazebo, RoboDK","보기 전용, 명령 안 보냄"],TEAL);
const xs=[X,3.75,7.02,10.2],w=2.65,y=4.15,h=1.95;
box(xs[0],y,w,h,"컨베이어 라즈베리파이",["베어링을 보내고 정지"],BL,"컨베이어 벨트");
box(xs[1],y,w,h,"TB3 라즈베리파이",["마커를 보고 도킹"],BL,"TurtleBot3 Waffle Pi");
box(xs[2],y,w,h,"중앙 라즈베리파이 5",["트레이 옮기기 제어","상태 신호 중계"],BL,"Dobot Magician");
box(xs[3],y,w,h,"Jetson Orin Nano",["*AI · YOLO 불량 검사","OpenCV 크기 측정"],OR,"SO-101 · D435i");
const L=(x,y,w,h,o={})=>s.addShape("line",{x,y,w,h,line:Object.assign({color:INK,width:1.75},o),objectName:"연결선"});const t2={beginArrowType:"triangle",endArrowType:"triangle"};
L(3.18,2.12,1.12,0,t2);PILL(s,"HTTPS",3.4,1.72,{w:.68});
L(6.4,2.85,0,.65);L(1.8,3.5,6.1,0);[1.8,5.07,7.9].forEach(x=>L(x,3.5,0,.65,{endArrowType:"triangle"}));PILL(s,"실행 명령 · Wi-Fi, SSH",2.4,3.35,{fill:W,line:INK,color:INK,w:2.0});
L(9.67,5.1,.53,0,t2);T(s,"USB-C",9.6,4.82,.67,.25,{fontSize:11,align:"center",bold:true});
L(6.4,5.1,.62,0,{color:TEAL,dashType:"dash",endArrowType:"triangle"});T(s,"UDP",6.4,4.82,.6,.25,{fontSize:11,align:"center",color:TEAL,bold:true});
L(9.52,2.85,0,1.3,{color:TEAL,dashType:"dash",beginArrowType:"triangle"});PILL(s,"상태 신호 5종 · UDP",9.75,3.35,{w:1.9});
T(s,[{text:"실선  ",options:{bold:true}},{text:"명령과 데이터       "},{text:"점선  ",options:{bold:true,color:TEAL}},{text:"화면 표시용 신호       "},{text:"주황  ",options:{bold:true,color:OR}},{text:"AI를 쓰는 곳"}],X,6.17,10,.28,{fontSize:13,color:GR});
BAR(s,"역할","강주호: 로봇 통합, 불량 검사, MES·진단 AI     임나경: 집기 학습, 디지털 트윈",6.52,.46);}
const SIDE=(s,a)=>a.forEach(([k,c,t,b],i)=>{const y=1.35+i*1.88;CARD(s,10.62,y,2.23,1.75);IC(s,k,10.77,y+.15,c,.42);T(s,t,11.28,y+.15,1.5,.42,{bold:true,fontSize:15,valign:"middle"});T(s,b,10.77,y+.7,1.98,1.0,{fontSize:13,color:GR});});
// 4
{const s=S("실물 공정","전체 공정 시연","공급부터 빈 트레이 반납까지 실물로 이어진다","영상 1 · 실물",N[3]);
vid(s,"최종시연_나란히_38초.mp4","img/v1.png",X,1.35,9.8,5.5125);
SIDE(s,[["LuCircleCheck",TEAL,"1회 완주","공급 → 적재 → 이송 → 반납, 실패 없음"],["LuBox",OR,"6번째 칸","5개는 미리 놓고 마지막 1개를 로봇이 적재"],["LuHand",GN,"하역은 수동","빈 트레이 반납은 로봇이 수행"]]);}
// 5
{const s=S("실물 공정","로봇 제어","가이드 밖에서 자세를 맞추고 직진해, 실패하던 도킹을 5번 모두 성공시켰다","실물 시험",N[4]);
FC(s,X,1.35,4.55,2.25,"LuGrab",TEAL,"SO-101","베어링 집기와 놓기","역기구학으로 위치를 계산해 트레이 두 개의 12칸 모두에 놓았다",{});
FC(s,X,3.75,4.55,2.25,"LuBox",BL,"Dobot Magician","트레이 싣기와 내리기","흡착컵으로 트레이를 들어 약 16초 만에 터틀봇에 싣는다",{});
CARD(s,5.23,1.35,7.62,4.65);s.addImage({path:"img/tb_crop.jpg",x:5.43,y:1.55,w:3.1,h:3.1*1060/1300,altText:"도킹 자리에 선 TurtleBot3와 마커",objectName:"도킹 사진"});
T(s,[{text:"TurtleBot3 정밀 도킹",options:{fontSize:12,bold:true,color:OR,breakLine:true}},{text:"5/5 성공",options:{fontSize:38,bold:true,color:OR,breakLine:true}},{text:"평균 오차 1.02 mm",options:{fontSize:18,bold:true}}],8.8,1.6,3.9,1.75);
T(s,"전면 카메라로 마커를 보고 위치와 각도를 맞춘다",8.8,3.4,3.85,.65,{fontSize:14,color:GR});
TB(s,["","방법","결과"],[["개선 전","좁은 가이드 안에서 방향을 고침","30초 초과로 실패"],["개선 후","넓은 곳에서 정렬한 뒤 직진만",{text:"5개 조건 모두 성공",options:{bold:true,color:TEAL}}]],5.43,4.3,7.22,[1.1,3.6,2.52],{t:{rowH:[.36,.55,.55]}});
BAR(s,"충돌 방지","한쪽 팔이 90° 비켜난 것을 확인한 뒤에만 다른 팔이 움직인다",6.25,.6);}
// 6
{const s=S("실물 공정","디지털 트윈","실물 신호 5종으로 화면 속 작업대가 함께 움직인다","실물 연동 · 8배속",N[5]);
vid(s,"디지털트윈_최종공정_8배속_33초.mp4","img/v3.png",X,1.35,FW,FW*568/1664);
[["LuRadio",TEAL,"실물에서 오는 신호","검사 · SO-101 · Dobot\n컨베이어 · TB3"],["LuBot",BL,"Gazebo","실물 작업대의 움직임을 재현"],["LuFactory",OR,"RoboDK (가상 공정)","TB3가 출발하면 포장·출하 1라인도 시작"]].forEach(([k,c,a,b],i)=>FC(s,X+i*4.19,5.75,3.99,1.18,k,c,"",a,b,{ts:16}));}
// 7
{const s=S("실물 공정","MES 관제 화면","작업 지시부터 상태 확인, 장애 진단까지 한 화면에서 한다","사용자 화면 · 현장 촬영",N[6]);
s.addImage({path:"img/mes_ui.jpg",x:X,y:1.35,w:8.42,h:4.65,altText:"MES 화면: 작업 지시, 운전 버튼, 트레이 현황, 이벤트 기록",objectName:"MES 화면"});
[["LuListChecks",TEAL,"작업 지시와 운전","누르면 안 되는 버튼은 상태에 맞춰 잠근다"],["LuLayers",BL,"한눈에 보는 현황","공정 단계와 트레이 칸을 색으로 구분한다"],["LuDatabase",GN,"실시간 기록","검사 수치와 로봇 동작이 시간순으로 쌓인다"],["LuMessageSquareWarning",OR,"버튼 하나로 진단","원인·영향·조치를 세 줄로 알려 준다"]].forEach(([k,c,a,b],i)=>FC(s,9.05,1.35+i*1.18,3.8,1.11,k,c,"",a,b,{ts:15,bs:13}));
BAR(s,"최종 시연","빈 트레이 복귀를 이 화면의 버튼으로 시작했다",6.25,.6);}
// 8a
{const s=S("AI 구현","불량 검사 방식","크기는 OpenCV로 재고, 표면 불량만 YOLO로 찾는다","AI 1 · 불량 검사",N[7]);
CARD(s,X,1.35,FW,4.65);
const bx=(x,w,t,sub,col,fill)=>s.addText([{text:t,options:{bold:true,fontSize:16,color:fill?WT:INK,breakLine:true}},{text:sub,options:{fontSize:13,color:fill?WT:GR}}],{shape:"roundRect",rectRadius:.1*D.rad,x,y:1.55,w,h:.85,fill:{color:fill||W},line:{color:col,width:1.75},align:"center",valign:"middle",margin:3,objectName:"단계 "+t});
const lb=(t,x,y)=>T(s,t,x,y,.95,.25,{fontSize:12,align:"center",color:GR});
bx(.73,2.1,"촬영","D435i · 벨트 정지 후",BL);AR(s,2.83,1.98,.45,0);bx(3.28,2.5,"1. 바깥지름 측정","OpenCV",BL);AR(s,5.78,1.98,.95,0);lb("607ZZ",5.75,1.67);bx(6.73,2.7,"2. 표면 불량 확률","YOLOv8s-cls · Jetson",OR,OR);AR(s,9.43,1.98,.95,0);lb("기준 미만",9.4,1.67);bx(10.38,2.2,"OK","트레이로",TEAL,TEAL);
[[4.53,"다른 규격","크기 NG"],[8.08,"기준 이상","표면 NG"]].forEach(([x,a,b])=>{AR(s,x,2.4,0,.4,{color:RED});T(s,a,x+.12,2.47,1.1,.25,{fontSize:12,color:GR});s.addText(b,{shape:"roundRect",rectRadius:.08*D.rad,x:x-.7,y:2.8,w:1.4,h:.38,fill:{color:RED},color:WT,bold:true,fontSize:14,align:"center",valign:"middle",margin:0,objectName:"판정 "+b});});
[["result_608_ng.jpg","크기 NG  ","608ZZ · 22.19 mm",.73],["result_607_defect_ng.jpg","표면 NG  ","607ZZ · 확률 1.00",3.6]].forEach(([f,a,b,x])=>{I(s,CAP+f,x,3.75,2.72,a+"젯슨 판정 화면");T(s,[{text:a,options:{bold:true,color:RED,fontSize:14}},{text:b,options:{fontSize:13}}],x,5.36,2.8,.3);});
T(s,"젯슨 핵심 코드",6.6,3.38,5.9,.3,{fontSize:14,bold:true,color:TEAL});
s.addImage({path:"img/code_key.png",x:6.6,y:3.75,w:6.02,h:1.545,altText:"베어링만 잘라 YOLO로 불량 확률을 구하고 기준 이상이면 NG로 정하는 코드",objectName:"핵심 코드"});
T(s,"베어링만 자르기 → 불량 확률 → 기준 이상이면 NG   (전체 코드는 부록 1)",6.6,5.36,6.02,.3,{fontSize:13,color:GR});
BAR(s,"구분 능력(AUC)","명암 비교 0.41~0.46  →  YOLOv8s 0.969     (0.5는 찍는 수준, 1은 완벽)",6.25,.6);}
// 8
{const s=S("AI 구현","데이터와 개선 과정","놓치거나 착각한 원인을 데이터에 넣어 다시 학습했다","AI 1 · 불량 검사",N[8]);
TB(s,["모델","문제","조치","결과"],[["v1 → v2","안쪽 고리의 표시 2건을 놓침","합성 불량을 안쪽 고리에도 생성",{text:"불량 검출\n14/16 → 15/16",options:{bold:true}}],["v2 → v3","카메라 잡음을 불량으로 착각","정상·불량 모두에 실제 수준의 잡음 추가",{text:"정상 판정\n2/5 → 10/10",options:{bold:true,color:TEAL}}]],X,1.4,7.75,[1.1,2.25,2.6,1.8],{t:{rowH:[.42,1.0,1.0]}});
CARD(s,X,4.1,7.75,1.85);T(s,"10/10",X+.3,4.1,2.6,1.85,{fontSize:54,bold:true,color:TEAL,valign:"middle"});
T(s,[{text:"정상 607ZZ를 정상으로 판정",options:{bold:true,fontSize:17,breakLine:true}},{text:"젯슨 실물, 불량 확률 평균 0.573 → 0.022",options:{fontSize:14,color:GR}}],3.5,4.1,4.6,1.85,{valign:"middle"});
SLOT(s,"정상 사진 / 합성 불량 사진","나란히 2~4장 · 담당 강주호",8.45,1.4,4.4,4.55);
BAR(s,"학습 원본","정상 40장, 불량 16장(네임펜 표시)에 합성 불량을 더했다",6.25,.6);}
// 10
{const s=S("AI 구현","AI 판단에서 로봇 동작까지","검사 결과에 따라 SO-101이 불량 3종을 모두 NG 구역으로 옮겼다","영상 2 · 실물",N[9]);
vid(s,"3가지비교_나란히_38초.mp4","img/v2.png",X,1.35,9.8,5.5125);
SIDE(s,[["LuRuler",BL,"608ZZ","22.19 mm, 크기 NG\n→ NG 구역으로 이동"],["LuRuler",BL,"606ZZ","17.25 mm, 크기 NG\n→ NG 구역으로 이동"],["LuScanSearch",OR,"607ZZ 오염","확률 1.00, 표면 NG\n→ NG 구역으로 이동"]]);}
const chart=(s,d,o)=>s.addChart("bar",d,Object.assign({barDir:"col",catAxisLabelFontFace:"+mn-lt",valAxisLabelFontFace:"+mn-lt",dataLabelFontFace:"+mn-lt",legendFontFace:"+mn-lt",titleFontFace:"+mn-lt",catAxisLabelFontSize:14,dataLabelFontSize:14,catAxisLabelColor:INK,dataLabelColor:INK,showValue:true,dataLabelPosition:"outEnd",valAxisHidden:true,valGridLine:{style:"none"},catGridLine:{style:"none"},showTitle:true,titleFontSize:14,titleColor:GR},o));
// 11
{const s=S("AI 구현","집기 학습","학습한 집기는 가장 작은 베어링에서 차이가 났다","AI 2 · 시뮬레이션",N[10]);
CARD(s,X,1.35,7.7,4.65);const l=["606ZZ (작음)","607ZZ","608ZZ (큼)"];
chart(s,[{name:"기구학",labels:l,values:[0,10,10]},{name:"모방학습",labels:l,values:[4,10,10]},{name:"모방학습 + 강화학습",labels:l,values:[5,10,10]}],{x:X+.15,y:1.45,w:7.4,h:4.45,title:"집기 성공 횟수 (각 10회)",chartColors:[C.accent4,C.accent2,C.accent1],showLegend:true,legendPos:"b",legendFontSize:14,legendColor:INK,valAxisMinVal:0,valAxisMaxVal:11,barGapWidthPct:60,altText:"베어링별 집기 성공 횟수 막대그래프",objectName:"집기 성공 그래프"});
CARD(s,8.4,1.35,4.45,1.6);T(s,[{text:"20/30 → ",options:{fontSize:26,bold:true,color:GR}},{text:"25/30",options:{fontSize:40,bold:true,color:TEAL}}],8.65,1.4,4.1,1.0,{valign:"middle"});T(s,"기구학 → 모방학습 + 강화학습",8.65,2.4,4.1,.35,{fontSize:14,color:GR});
CARD(s,8.4,3.1,4.45,2.9);["성공한 기구학 시연 14번을 모은다","모방학습: 시연을 따라 한다","강화학습(PPO): 해 보며 다듬는다"].forEach((t,i)=>{const y=3.38+i*.86;s.addText(String(i+1),{shape:"ellipse",x:8.62,y,w:.45,h:.45,fill:{color:[BL,OR,TEAL][i]},color:WT,bold:true,fontSize:14,align:"center",valign:"middle",margin:0,objectName:"순서 "+(i+1)});T(s,t,9.22,y-.1,3.55,.65,{valign:"middle",fontSize:15});});
BAR(s,"범위","시뮬레이션(Isaac Lab) 결과이며, 실물 SO-101은 기구학으로 움직인다",6.25,.6);}
// 12
{const s=S("AI 구현","장애 진단 AI 에이전트","기록에 있는 사실만 근거로 원인·영향·조치를 세 줄로 답한다","AI 3 · 생성형 AI",N[11]);
T(s,"프롬프트 (agent.py)",X,1.35,6.9,.3,{fontSize:14,bold:true,color:TEAL});I(s,CAP+"prompt_agent_diagnose.png",X,1.68,7.1,"장애 진단 프롬프트 agent.py 564~573행");
[["LuDatabase",TEAL,"사실을 함께 준다","DB 값을 JSON으로 전달"],["LuBan",OR,"창작을 금지한다","수치·원인 창작, 제어 명령 금지"],["LuListChecks",GN,"형식을 고정한다","원인 · 영향 · 조치 세 줄"]].forEach(([k,c,a,b],i)=>{const x=X+i*2.4,w=2.3;CARD(s,x,4.05,w,1.95);IC(s,k,x+.15,4.2,c,.46);T(s,[{text:a,options:{bold:true,fontSize:15,breakLine:true}},{text:b,options:{fontSize:13,color:GR}}],x+.15,4.78,w-.25,1.15);});
SLOT(s,"장애 진단 실행 화면","‘현재 상태 즉시 진단’ 결과\n‘GMS Live’ 표시 포함 · 담당 강주호",7.85,1.4,5.0,4.6);
BAR(s,"모델","gemini-2.5-flash-lite, 응답 평균 1.62초, 시험 6/6     로봇 제어는 하지 않는다",6.25,.6);}
// 13
{const s=S("팀 협업","협업과 AI 활용 개발","담당 구역을 나누고 자동 검사로 지키며, AI와 함께 원인을 찾았다","협업 · 프롬프트",N[12]);
CARD(s,X,1.35,7.0,2.6);IC(s,"LuUserCheck",X+.18,1.5,OR,.44);T(s,"둘이 함께 일한 방법",X+.78,1.5,6,.44,{fontSize:16,bold:true,valign:"middle"});
TB(s,["방법","한 일"],[["공통 규칙","담당 폴더와 연결 규격을 AGENTS.md 하나로 통일"],["PR 자동 검사","상대 담당 폴더를 고치면 검사 실패로 알림"],["결정 기록","설계를 바꾼 이유를 90건 넘게 문서로 남김"]],X+.18,2.08,6.64,[1.6,5.04],{t:{rowH:[.34,.44,.44,.44],fontSize:14}});
CARD(s,X,4.1,7.0,2.8);IC(s,"LuSearch",X+.18,4.24,TEAL,.44);T(s,"AI로 원인 찾기 · 프롬프트 원문",X+.78,4.24,6,.44,{fontSize:16,bold:true,valign:"middle"});
s.addText("“지금 터틀봇 움직이는게 실제 환경과 가제보 환경이 매치가 잘 안되는것 같은데 녹화 영상 … 이랑 신호기록 확인해서 분석해줘”",{shape:"roundRect",rectRadius:.08*D.rad,x:X+.18,y:4.8,w:6.64,h:1.0,fill:{color:W},line:{color:LINE,width:1},color:INK,fontSize:14,align:"left",valign:"middle",margin:8,objectName:"프롬프트 원문"});
T(s,[{text:"원인: 재도킹 때 이동 거리가 0부터 다시 시작",options:{breakLine:true}},{text:"화면 순간이동 31.8 cm → 0.0 cm (같은 기록으로 계산)",options:{bold:true,color:TEAL}}],X+.2,5.95,6.6,.75,{fontSize:14,paraSpaceAfter:3});
SLOT(s,"Antigravity 대화 화면","프롬프트와 결과가 함께 보이게 · 담당 강주호",7.7,1.35,5.15,2.6);SLOT(s,"Claude Code 대화 화면","터틀봇 영상 분석 질문과 결과 · 담당 임나경",7.7,4.1,5.15,2.8);}
// 14
{const s=S("마무리","계획 대비 구현 결과","핵심 기능은 실물로 구현했고, 두 가지는 범위와 방식을 바꿨다","계획과 결과",N[13]);
const st=(t,c)=>({text:t,options:{bold:true,color:WT,fill:{color:c},align:"center"}});
TB(s,["처음 계획","구현 결과","상태"],[
["AI 비전 규격·불량 검사","젯슨에서 크기와 표면을 판정하고 불량 3종을 분리",st("실물 완료",TEAL)],
["트레이 적재와 이송","공급 → 적재 → 이송 → 반납 1회 완주, 12칸 모두 적재 시험",st("실물 완료",TEAL)],
["이송 로봇 정밀 도킹","5개 조건 모두 성공, 평균 오차 1.02 mm",st("실물 완료",TEAL)],
["MES·기록·장애 진단 AI","데이터베이스를 껐다 켜도 기록 유실 0건, 중복 0건",st("완료",TEAL)],
["학습 기반 집기","시뮬레이션에서 20/30 → 25/30, 실물 적용은 다음 과제",st("시뮬레이션",OR)],
["중앙 ROS 2 공정 지휘","시뮬레이션에서 완주, 최종 실물은 운영 노트북이 지휘",st("방식 변경",OR)]],X,1.35,FW,[3.3,7.27,1.8],{t:{rowH:[.42,.7,.7,.7,.7,.7,.7],fontSize:16}});
BAR(s,"자동 시험 통과","파트 A 1,975건  ·  물류 제어 69건  ·  MES 10건",6.25,.6);}
// 14
{const s=S("마무리","결과와 다음 계획","실물로 끝까지 연결했고, 다음은 진짜 흠집 데이터다","실물 측정 결과",N[14]);
[["1회 완주",TEAL,"전체 공정 실물 실행","공급 → 적재 → 이송 → 반납"],["3/3",OR,"NG 분리","큰 규격, 작은 규격, 표면 불량"],["5/5",BL,"TurtleBot3 도킹","개선 전 실패 → 평균 오차 1.02 mm"]].forEach(([a,c,b,d],i)=>{const x=X+i*4.19;CARD(s,x,1.35,3.99,2.05);T(s,a,x+.22,1.42,3.6,.95,{fontSize:40,bold:true,color:c,valign:"middle"});T(s,[{text:b,options:{bold:true,fontSize:16,breakLine:true}},{text:d,options:{fontSize:14,color:GR}}],x+.22,2.42,3.65,.85);});
TB(s,["구분","지금의 한계","다음 계획"],[["불량 데이터","네임펜 표시라 실제 흠집은 시험하지 못함","실제 흠집·마모 베어링으로 데이터를 모아 재학습"],["집기 학습","시뮬레이션에서만 확인","카메라 오차를 넣어 학습한 뒤 실물 SO-101에서 비교"],["공정 지휘","운영 노트북이 SSH로 순서를 지휘","중앙 라즈베리파이가 ROS 2로 지휘하도록 이전"]],X,3.7,FW,[1.8,5.0,5.57],{t:{rowH:[.42,.85,.85,.85],fontSize:15}});}
// 부록
// 9
{const s=S("부록","부록 1. 젯슨 검사 코드","베어링만 잘라 불량 확률을 구하고 OK/NG를 판정한다","AI 1 · 주요 코드",N[15]);
I(s,CAP+"code_vision_inference.png",X,1.4,8.9,"젯슨 YOLO 추론 코드 d435i_inspect_service.py 230~249행");
[["241행","베어링만 112 px로 자르기"],["242행","YOLO로 불량 확률 계산"],["246행","여러 장이면 중앙값 사용"],["248행","기준값 이상이면 NG"]].forEach(([a,b],i)=>{const y=1.4+i*1.08;CARD(s,9.6,y,3.25,.98);T(s,[{text:a,options:{bold:true,fontSize:13,color:TEAL,breakLine:true}},{text:b,options:{fontSize:15,bold:true}}],9.78,y,3.0,.98,{valign:"middle"});});
BAR(s,"검사 1회 시간","906 ms → 107 ms     카메라를 계속 열어 둔 효과 포함, YOLO 추론만 17 ms",6.1,.7);}
{const s=S("부록","부록 2. 불량 검사 모델 비교","YOLOv8s가 네 모델 중 가장 잘 구분했다","실물 26장 · 2-Fold",N[16]);
const l=["YOLOv8s","YOLO11s","YOLOv8n","YOLO11n"];CARD(s,X,1.35,6.6,5.4);
chart(s,[{name:"AUC",labels:l,values:[.969,.875,.806,.594]}],{x:X+.15,y:1.45,w:6.3,h:5.2,title:"구분 능력 (AUC)",chartColors:[THEME.colors.accent1],dataLabelFormatCode:"0.000",valAxisMinVal:0,valAxisMaxVal:1.1,barGapWidthPct:70,altText:"모델 4종 AUC 막대그래프",objectName:"모델 비교 그래프"});
TB(s,["모델","정확도","추론 시간"],[[{text:"YOLOv8s-cls (채택)",options:{color:TEAL}},{text:"92.3%",options:{bold:true}},"3.0 ms"],["YOLO11s-cls","76.9%","3.7 ms"],["YOLOv8n-cls","69.2%","2.4 ms"],["YOLO11n-cls","65.4%","3.7 ms"]],7.35,1.35,5.5,[2.7,1.3,1.5],{t:{rowH:[.42,.75,.75,.75,.75],fontSize:16}});
T(s,"정확도는 기준값 0.50, 시간은 노트북 RTX 4050 기준",7.35,5.0,5.5,.35,{fontSize:13,color:GR});}
const two=(t,sub,pill,note,a)=>{const s=S("부록",t,sub,pill,note);a.forEach(([f,c],i)=>{const x=X+(i%2)*6.26,y=1.4+Math.floor(i/2)*2.75;T(s,c,x,y,6.1,.3,{fontSize:14,bold:true,color:TEAL});I(s,CAP+f,x,y+.35,6.1,c);});};
two("부록 3. 불량 검사 학습 코드","실제 카메라 수준의 잡음을 정상과 불량 모두에 넣어 학습했다","train_v3_noise_robust.py",N[17],[["code_vision_noise_augment.png","실제 카메라 수준의 잡음 넣기"],["code_vision_training.png","YOLO 학습"]]);
two("부록 4. 집기 학습 코드","모방학습으로 시작해 강화학습으로 다듬었다","시뮬레이션 · policy.py",N[18],[["code_pick_imitation.png","모방학습"],["code_pick_ppo.png","강화학습 (PPO)"]]);
two("부록 5. 장애 진단 프롬프트와 도구","모든 프롬프트에서 수치 창작을 막고, 도구는 조회만 허용했다","SSAFY GMS · agent.py",N[19],[["prompt_agent_query.png","자연어 질의 프롬프트"],["prompt_agent_report.png","개선 리포트 프롬프트"],["prompt_agent_health.png","라인 상태 요약 프롬프트"],["code_agent_tools.png","조회 도구 정의"]]);
{const s=S("부록","부록 6. 개발에 쓴 프롬프트와 결과","따옴표는 대화 원문이고, (요약)은 기록에 남긴 요약이다","프롬프트 모음",N[20]);
TB(s,["담당 · 도구","프롬프트","결과"],[
["강주호 · Antigravity","(요약) GMS 모델을 비교해 고르기","리포트·질의용 모델 30 → 4 크레딧"],
["임나경 · Claude Code","“녹화 영상 봤는데 소암이 움직이기는 하는데 베어링을 못잡네 이건어떻게 해야할까?”","화면이 오지 않는 신호를 기다린 것이 원인. 집게가 닫히고 열리는 것으로 집기를 표시"],
["임나경 · Claude Code","“roboDK 라인 시연은 실제 로봇 움직일 때 같이 연동해서 해야 의미가 있어.”","실물 TB3가 도킹 자리를 떠나면 RoboDK 1라인도 출발"],
["임나경 · Claude Code","“왜 yolo 다시 돌리는거야? 그대로 받아오면 되는건데”","AI가 노트북에서 YOLO를 다시 돌리자고 제안. 사람이 젯슨 판정을 그대로 쓰도록 결정"],
["임나경 · Claude Code","“지금 한 것들 모두 검토해서 커밋하고 푸시해줘”","중단 뒤 재시작하면 화면이 약 40 cm 어긋나는 오류를 발견해 수정"],
["공동\nAntigravity, Codex","(요약) 서로 다른 AI로 개발할 때 충돌을 막는 규칙 만들기","공통 지침서 AGENTS.md와 PR 자동 검사"],
["공동 · Antigravity","(요약) 코딩 전에 인터페이스와 배치를 모두 검토하기","로봇이 닿지 않던 NG 자리(403 mm)를 도달 범위 안으로 이동"]],X,1.35,FW,[2.5,5.1,4.77],{t:{rowH:[.42,.72,.72,.72,.72,.72,.72,.72]}});}
await p.writeFile({fileName:OUT});await applyTheme(OUT,THEME);
const z=await require("jszip").loadAsync(fs.readFileSync(OUT));
for(const f of Object.keys(z.files).filter(f=>/theme\/theme\d+\.xml$/.test(f)))z.file(f,(await z.file(f).async("string")).replace(/<a:ea typeface="[^"]*"/g,'<a:ea typeface="맑은 고딕"'));
Object.keys(z.files).filter(f=>z.files[f].dir).forEach(f=>{delete z.files[f];});
fs.writeFileSync(OUT,await z.generateAsync({type:"nodebuffer",compression:"DEFLATE"}));console.log("slides",n);})().catch(e=>{console.error(e);process.exit(1);});
