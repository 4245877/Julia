"use strict";
const $=id=>document.getElementById(id);
const shapes={bind:"Bind",rest:"Покой",open:"Раскрытие",partial:"Частичный сгиб",oppose:"Противопоставление"};
const views={palm:"Ладонь",back:"Тыл",side:"Большой палец",edge:"Ребро"};
const direct={bind:"Bind",oldRest:"Покой Original",oldOpen:"Раскрытие Original",oldOpp:"Противопоставление Original"};
const iso={jointL19:"MCP +4° из Bind",jointL17:"CMC +4° из Bind",freeL19:"MCP +4° из покоя"};
const cloth={static:"Relaxed",relaxR314:"relaxR · 314",wristR739:"wristR · 739",wristR360:"wristR · 360"};
const move=Object.fromEntries(Object.entries(shapes).slice(1));
const display=(x,n=2)=>Number(x).toFixed(n).replace(".",",");
const tags={A:"4А",B:"3Б",W:"Только веса",D:"Первый разрез"};
function controls(id,options,chosen,select){
  const bar=$(id); bar.replaceChildren();
  for(const [key,name] of Object.entries(options)){
    const b=document.createElement("button"); b.textContent=name; b.type="button";
    const toggle=()=>{for(const child of bar.children)child.setAttribute("aria-pressed",String(child===b));};
    b.onclick=()=>{toggle();select(key);};
    bar.append(b); if(key===chosen)toggle();
  }
}
function photo(file,title,caption){
  const src="Views/"+file+".png";
  return '<figure><a href="'+src+'" target="_blank" rel="noopener"><img width="640" height="640" src="'+src+'" alt="'+title+'"></a><figcaption><b>'+title+'</b><span>'+caption+'</span></figcaption></figure>';
}
function metric(tag,key,s){return DATA.summary.find(r=>r.model===tag&&r.pose===key&&r.side===s);}
let current="open",angle="palm",group="pair";
const tabs={pair:"Обе кисти 4А",compare:"Сетка слева",prior:"Перенос Original",clear:"Зазор большого"};
const steps={pair:shapes,compare:move,prior:direct,clear:iso};
function show(){
  const list=group==="pair"?["AL","AR"]:group==="prior"?["BL","BR"]:group==="clear"?["DL","AL"]:["BL","WL","AL"];
  $("photos").innerHTML=list.map(key=>{
    const [k,s]=key, r=metric(k,current,s);
    const title=tags[k]+(s==="L"?" · левая":" · правая");
    let caption;
    if(group==="clear"){
      const a=k==="D"?DATA.tight:DATA.cloth;
      caption=a[current].selfL+" пар кожи";
    } else caption=r.self+" пар кожи · "+display(r.area50pct)+"% граней с ΔS > 50%"+(+r.p03?" · p03 "+r.p03:"");
    return photo([group==="clear"&&k==="A"?"C":k,current,s,angle].join("_"),title,caption);
  }).join("");
  $("insight").textContent={
    pair:"Слева видны складка под средним пальцем и широкий промежуток у безымянного. Справа четыре пальца остаются общей группой. В режиме «Ребро» хорошо видна разница в сгибании.",
    compare:"Везде одинаковые матрицы пальцев и тела. На 3Б большой тянет соседнюю поверхность. Перераспределение весов уменьшает растяжение, но сохраняет перемычку. На 4А обе стенки движутся отдельно.",
    prior:"Диагностика на исходной 3Б, обе кисти получают одну позу Original. Счётчики относятся к телу в Bind. Для снимков руки отведены плечами, чтобы осмотреть кожу. p03 учитывает одежду отдельно.",
    clear:"Левый большой палец. У первого разреза сохранялись касания с обратной стенкой. В 4А изменён статический зазор, углы и веса совпадают. В режиме движения доступны обе поверхности с подсветкой пересечений."
  }[group];
  const rows=DATA.angles.filter(r=>r.model==="A"&&r.pose===current);
  $("angleBox").hidden=group!=="pair";
  $("angles").innerHTML=rows.map(r=>'<tr><td>'+(r.side==="L"?"Л":"П")+' · '+({T:"большой",I:"указательный",M:"средний",R:"безымянный",P:"мизинец"})[r.digit]+'</td>'+
    [r.base,r.spread,r.mid3D,r.end3D,r.tip_radial,r.tip_distal,r.tip_palmar,r.tip_axis_error_deg].map(v=>'<td>'+display(v,1)+'</td>').join("")+'</tr>').join("");
}
function switchGroup(key){
  group=key;
  if(!steps[key][current])current={pair:"rest",compare:"open",prior:"oldRest",clear:"jointL19"}[key];
  controls("poses",steps[key],current,x=>{current=x;show();});
  show();
}
controls("tabs",tabs,group,switchGroup);
controls("views",views,angle,x=>{angle=x;show();});
switchGroup(group);

let phase="static",finger="rest",clothSide="L";
function drawCloth(){
  const r=DATA.cloth[phase+"_"+finger], off=DATA.cloth[phase+"_off"];
  const caption=v=>"p03 "+v.p03+" · слева "+v.p03L+" · справа "+(+v.p03-v.p03L)+" · справа до "+display(v.R_mm)+" мм";
  $("fabric").innerHTML=photo(clothSide+"_"+phase+"_off","Пальцы выключены",caption(off))+photo(clothSide+"_"+phase+"_"+finger,move[finger],caption(r));
  $("clothRows").innerHTML=Object.entries({off:"Выключены",...move}).map(([key,label])=>{
    const id=phase+"_"+key,a=DATA.cloth[id],b=DATA.base[id];
    return '<tr'+(key===finger?' class="chosen"':'')+'><td>'+label+'</td>'+[b.p03,a.p03,a.p03L,+a.p03-a.p03L,a.nonDigit03,display(a.R_mm),a.p23].map(v=>'<td>'+v+'</td>').join("")+'</tr>';
  }).join("");
}
controls("phase",cloth,phase,k=>{phase=k;drawCloth();});
controls("side",{L:"Левая кисть",C:"Правая кисть"},clothSide,k=>{clothSide=k;drawCloth();});
controls("finger",move,finger,k=>{finger=k;drawCloth();});
drawCloth();

// A z-buffer lets the offline file work even if a browser disables WebGL for local pages.
function decode(s,type=Uint8Array){
  const raw=atob(s),a=new Uint8Array(raw.length);
  for(let i=0;i<a.length;i++)a[i]=raw.charCodeAt(i);
  return new type(a.buffer);
}
function renderHand(canvas,model,key,yaw,pitch,palette){
  const m=DATA.models[model];
  m.t??=decode(m.tri,Uint16Array); m.c??=decode(m.color);
  const r=m.frames[key];
  r.xyz??=decode(r[0],Int16Array); r.flag??=decode(r[1]);
  const t=m.t,p=r.xyz,h=canvas.width,ctx=canvas.getContext("2d");
  const image=ctx.createImageData(h,h), pixels=new Uint32Array(image.data.buffer);
  pixels.fill(0xff25201a);
  const depth=new Float32Array(h*h).fill(-1e5);
  const overlay=palette==="strain"&&$("xray").checked?new Uint8Array(h*h):null;
  const q=new Float32Array(p.length), n=new Float32Array(p.length);
  const a=Math.cos(yaw), b=Math.sin(yaw), c=Math.cos(pitch), d=Math.sin(pitch);
  const flip=model[1]==="L"?-1:1;
  for(let i=0;i<p.length;i+=3){
    const x=p[i]*.01+4*flip, y=p[i+1]*.01-72,z=p[i+2]*.01-24;
    const w=a*z-b*x;
    q[i]=a*x+b*z; q[i+1]=c*y-d*w; q[i+2]=d*y+c*w;
  }
  for(let i=0;i<t.length;i+=3){
    const j=3*t[i],k=3*t[i+1],l=3*t[i+2];
    const x=q[k]-q[j],y=q[k+1]-q[j+1],z=q[k+2]-q[j+2];
    const u=q[l]-q[j],v=q[l+1]-q[j+1],w=q[l+2]-q[j+2];
    const nx=y*w-v*z,ny=z*u-x*w,nz=x*v-y*u;
    for(let h=i;h<i+3;h++){
      const at=3*t[h]; n[at]+=nx;n[at+1]+=ny;n[at+2]+=nz;
    }
  }
  const scale=h/192;
  for(let i=0;i<p.length;i+=3){
    const x=n[i],y=n[i+1],z=n[i+2],len=Math.sqrt(x*x+y*y+z*z)||1;
    n[i]=.32+.59*Math.max(0,(-.42*x+.54*y+.73*z)/len)+.15*Math.abs(z)/len;
    q[i]=q[i]*scale+h/2; q[i+1]=h/2-q[i+1]*scale;
  }
  for(let i=0;i<t.length;i+=3){
    const j=t[i]*3,k=t[i+1]*3,l=t[i+2]*3;
    const x=q[j],y=q[j+1],z=q[j+2],u=q[k]-x,v=q[k+1]-y,w=q[l]-x,f=q[l+1]-y;
    const det=u*f-v*w;
    if(Math.abs(det)<.00001)continue;
    const z1=q[k+2]-z,z2=q[l+2]-z;
    const loX=Math.max(0,Math.ceil(Math.min(x,q[k],q[l]))),hiX=Math.min(h-1,Math.floor(Math.max(x,q[k],q[l])));
    const loY=Math.max(0,Math.ceil(Math.min(y,q[k+1],q[l+1]))),hiY=Math.min(h-1,Math.floor(Math.max(y,q[k+1],q[l+1])));
    const face=i/3,flag=(r.flag[face>>2]>>(6-2*(face%4)))&3;
    let R=230,G=201,B=176;
    if(palette==="strain"){
      if(flag===3){R=255;G=52;B=176;}
      else if(flag===1){R=255;G=108;B=59;}
      else if(flag===2){R=80;G=181;B=255;}
      else{R=187;G=200;B=205;}
    }else if(palette==="weight"){R=m.c[i];G=m.c[i+1];B=m.c[i+2];}
    for(let py=loY;py<=hiY;py++){
      for(let px=loX;px<=hiX;px++){
        const A=((px-x)*f-(py-y)*w)/det, B1=((py-y)*u-(px-x)*v)/det;
        if(A<0||B1<0||A+B1>1)continue;
        const loc=py*h+px,Z=z+A*z1+B1*z2;
        if(overlay&&flag===3)overlay[loc]=1;
        if(Z<=depth[loc])continue;
        depth[loc]=Z;
        const light=Math.min(1,n[j]+A*(n[k]-n[j])+B1*(n[l]-n[j]));
        pixels[loc]=0xff000000|((B*light)<<16)|((G*light)<<8)|(R*light);
      }
    }
  }
  if(overlay)for(let i=0;i<overlay.length;i++)if(overlay[i]){
    const k=4*i;
    image.data[k]=image.data[k]*.42+148;
    image.data[k+1]=image.data[k+1]*.42+26;
    image.data[k+2]=image.data[k+2]*.42+96;
  }
  ctx.putImageData(image,0,0);
  return r[2];
}

let mode="gripless",style="strain",yaw=.22,pitch=0,frame=30,playing=false,clock;
const options={gripless:"Покой → раскрытие → сгиб → покой",opposition:"Раскрытие → противопоставление → возврат",split:"3Б и 4А · раскрытие",fault:"Первый разрез и 4А · MCP +4°"};
const seq={gripless:[0,1,2],opposition:[3,4]};
const labels=["Покой → раскрытие","Раскрытие → сгиб","Сгиб → покой","Раскрытие → противопоставление","Противопоставление → раскрытие"];
function draw(){
  let pair=["AL","AR"], key, text;
  if(seq[mode]){
    const parts=seq[mode],at=Math.min(parts.length-1,Math.floor(frame/30));
    const index=parts[at],t=(frame-at*30)*4;
    key=121*index+t;text=labels[index]+" · "+t+" / 120";
  }else{
    const split=mode==="split"; pair=[split?"BL":"DL","AL"];key=split?"open":"jointL19";
    text=split?"Одинаковые углы · 62 и 0 пар":"Из Bind · 299 и 0 пар";
  }
  $("clock").textContent=text;
  $("time").value=frame;
  pair.forEach((model,i)=>{
    const count=renderHand($("hand"+i),model,key,yaw,pitch,style);
    $("label"+i).textContent=tags[model[0]]+" · "+(model[1]==="L"?"левая":"правая")+"  /  ΔS > 50% у "+count+" граней";
  });
}
function stop(){
  playing=false;cancelAnimationFrame(clock);$("play").textContent="Пуск";
}
function play(){
  if(playing){stop();return;}
  playing=true; $("play").textContent="Пауза";
  let start=performance.now()-frame*1000/30;
  const tick=now=>{
    const next=Math.floor((now-start)*30/1000)%(+$("time").max+1);
    if(frame!==next){frame=next;draw();}
    if(playing)clock=requestAnimationFrame(tick);
  };
  clock=requestAnimationFrame(tick);
}
$("play").onclick=play;
$("xray").onchange=draw;
$("time").oninput=()=>{stop();frame=+$("time").value;draw();};
controls("modes",options,mode,k=>{
  stop();mode=k;frame=0;
  $("time").max=seq[k]?seq[k].length*30:0;
  $("time").hidden=$("play").hidden=!seq[k];
  $("overlay").hidden=!!seq[k];
  $("xray").checked=!seq[k];
  draw();
});
controls("styles",{strain:"Деформация",weight:"Веса",plain:"Поверхность"},style,k=>{
  style=k;
  $("legend").hidden=k!=="strain";$("weights").hidden=k!=="weight";draw();
});
$("reset").onclick=()=>{yaw=0;pitch=0;draw();};
for(const el of [$("hand0"),$("hand1")]){
  let start=null;
  el.onpointerdown=e=>{
    start=[e.clientX,e.clientY,yaw,pitch];el.setPointerCapture(e.pointerId);
  };
  el.onpointermove=e=>{
    if(!start)return;
    yaw=start[2]+(e.clientX-start[0])*.012;
    pitch=Math.max(-1.4,Math.min(1.4,start[3]+(e.clientY-start[1])*.01));draw();
  };
  el.onlostpointercapture=()=>{start=null;};
}
document.addEventListener("visibilitychange",()=>{if(document.hidden)stop();});
draw();
