// Shared SVG renderer. Neither the chart geometry nor the exports need a DOM.
const green='#007e69',blue='#235bb2',purple='#8544b2',orange='#bf550e';
const fmt=(v,n=2)=>Number(v).toFixed(n), signed=v=>(v>0?'+':'')+fmt(v);
const axis1=['相对高度 / cm','距起飞点的水平距离 / cm'];
const axis2=['高度误差 / cm','水平位置误差 / cm'];
function series(name,color,points,dash=false){return {name,color,points,dash}}
function track(f,k,name,color){
 return series(name,color,f.data.map(a=>[a[0],a[k+2],Math.hypot(a[k],a[k+1])]))
}
function errors(f,k,name,color){
 return series(name,color,f.data.map(a=>[a[0],a[k+2]-a[3],Math.hypot(a[k]-a[1],a[k+1]-a[2])]))
}
function flightChart(f,mode){
 const s=f.stats;
 if(mode===1)return {label:'相对 NOKOV 的定位误差',axis:axis2,lines:[errors(f,4,'PX4',blue),errors(f,7,'OpenVINS',purple)],
 stats:[['PX4 三维 RMSE',fmt(s[13])],['OpenVINS 三维 RMSE',fmt(s[16])],['PX4 高度偏差',signed(s[11])],['OpenVINS 高度偏差',signed(s[14])]],
 note:'高度偏差为估计值减动捕值，正值表示估计偏高。下图为估计位置和动捕位置在水平面上的距离。'};
 if(mode===2){
 const volt=f.bat.map(a=>a[1]),pct=f.bat.map(a=>a[2]);
 return {label:'飞控电池遥测',axis:['电压 / V','剩余电量估计 / %'],lines:[
 series('电压',blue,f.bat.map(a=>[a[0],a[1],null])),
 series('剩余电量',orange,f.bat.map(a=>[a[0],null,a[2]]))],
 stats:[['首个采样电压',fmt(volt[0]),'V'],['最低采样电压',fmt(Math.min(...volt)),'V'],['最低电量读数',fmt(Math.min(...pct),0),'%'],['最后电量读数',fmt(pct.at(-1),0),'%']],
 note:'圆点为飞控采样值，连线仅示趋势。电池剩余电量为估计值。'};
 }
 if(mode===4)return {label:'三维飞行轨迹',lines:spaceSeries(f),
 stats:[[f.segment+'时长',fmt(s[0]),'s'],['动捕平均高度',fmt(s[1])],['水平跟踪 RMSE',fmt(f.metrics[0][6])],['三维跟踪 RMSE',fmt(f.metrics[0][7])]],
 note:'三轴等比例，原点为起飞前的平均位置。橙色虚线为实际下发的目标轨迹，自动降落阶段仅显示实测轨迹。'};
 return {label:'起飞到上锁',axis:axis1,
 lines:[track(f,1,'NOKOV',green),track(f,4,'PX4',blue),track(f,7,'OpenVINS',purple),series('目标',orange,f.sp.map(a=>[a[0],a[3],Math.hypot(a[1],a[2])]),true)],
 stats:[[f.segment+'时长',fmt(s[0]),'s'],['动捕平均高度',fmt(s[1])],['平均水平距离',fmt(s[6])],['落地后水平距离',fmt(s[10])]],
 note:f.segment+'段实测高度偏差 '+signed(s[4])+' cm，最后 5 秒动捕平均高度为 '+fmt(s[8])+' cm，高度标准差为 '+fmt(s[9])+' cm。'};
}
function bounds(lines,k){
 const vals=lines.flatMap(l=>l.points.map(p=>p[k]).filter(v=>v!==null));
 const lo=Math.min(...vals),hi=Math.max(...vals),span=hi-lo||1;
 const raw=span/5,unit=10**Math.floor(Math.log10(raw)),step=unit*[1,1.5,2,2.5,3,4,5,6,8,10].find(v=>v>=raw/unit);
 const a=lo>=0&&lo<span*.18?0:lo-span*.08,b=hi+span*.08;
 const ticks=[];
 for(let j=Math.ceil(a/step);j<=Math.floor(b/step);j++)ticks.push(+((j*step).toFixed(4)));
 return [a,b,ticks]
}

const ink='#14334d', gray='#47637b';
const esc=s=>String(s).replaceAll('&','&amp;').replaceAll('<','&lt;').replaceAll('>','&gt;');
const line=(x,y,a,b,col,dash='',stroke=1)=>`<line x1="${x}" x2="${a}" y1="${y}" y2="${b}" stroke="${col}" stroke-width="${stroke}" ${dash?'stroke-dasharray="'+dash+'"':''}/>`;
const text=(x,y,v,size=14,color=gray,anchor='start',weight=400)=>
  `<text x="${x}" y="${y}" font-size="${size}" fill="${color}" text-anchor="${anchor}" font-weight="${weight}">${esc(v)}</text>`;
const rect=(x,y,w,h,fill)=>`<rect x="${x}" y="${y}" width="${w}" height="${h}" fill="${fill}"/>`;

function plot(f,mode,chart,width,hidden=new Set(),paper=false){
 const mobile=width<600, bat=mode===2, height=paper?577:mobile?514:472;
 const top=36, ph=(height-top-74)/2, dy=ph+25;
 const x0=paper?64:55,x1=width-17,xmin=bat?Math.min(0,f.bat[0][0]):0,xmax=Math.ceil(f.end);
 const X=t=>x0+(x1-x0)*(t-xmin)/(xmax-xmin);
 const tick=(x,y,s,anchor='middle')=>text(x,y,s,paper?16:13,gray,anchor);
 let svg='';
 const stages=[[0,f.h,'起飞'],[f.h,f.l,f.segment+' '+fmt(f.stats[0])+' s'],
               [f.l,f.land,f.eight?'回中 / 降落':'自动降落'],[f.land,xmax,'落地 / 上锁']];
 for(const [a,b,v] of stages){
   const room=X(b)-X(a), short=v.includes('降落')?'降落':v;
   const label=room>v.length*15?v:short;
   if(room>label.length*15)svg+=tick(X((a+b)/2),19,label);
 }
 chart.axis.forEach((title,k)=>{
   const y=top+k*dy,[min,max,ticks]=bounds(chart.lines,k+1),Y=v=>y+(max-v)*ph/(max-min);
   svg+=rect(X(f.h),y,X(f.l)-X(f.h),ph,'#e7f6f1');
   const space=Math.max(3,...ticks.map(z=>String(z).length));
   const labelX=Math.max(12,(paper?37:33)-5*space);
   svg+=`<g transform="translate(${labelX} ${y+ph/2}) rotate(-90)">`+
        text(0,0,title,paper?17:mobile?13:14,ink,'middle',600)+'</g>';
   for(const z of ticks)svg+=line(x0,Y(z),x1,Y(z),z===0?'#97adbd':'#dce6ec')+tick(x0-6,Y(z)+4,z,'end');
   svg+=line(x0,y,x0,y+ph,'#b5c9d7')+line(x0,y+ph,x1,y+ph,'#b5c9d7');
   for(const t of [f.h,f.l,f.land,f.lock])svg+=line(X(t),y,X(t),y+ph,'#8caabd','3 4');
   if(k===1){
     const step=Math.max(1,Math.ceil(xmax/(mobile?6:14)));
     for(let t=0;t<=xmax;t+=step)svg+=tick(X(t),y+ph+21,t);
     svg+=tick((x0+x1)/2,height-6,'进入 TAKEOFF 后的时间 / s');
   }
   chart.lines.forEach((s,i)=>{
     if(hidden.has(i))return;
     let path='';
     for(const p of s.points){
       if(p[k+1]===null)continue;
       const x=fmt(X(p[0])),v=fmt(Y(p[k+1]));
       path+=(path?'L':'M')+x+' '+v;
       if(bat)svg+=`<circle cx="${x}" cy="${v}" r="3.5" fill="${s.color}"/>`;
     }
     if(path)svg+=`<path d="${path}" stroke="${s.color}" stroke-width="2.35" stroke-linejoin="round" fill="none" ${s.dash?'stroke-dasharray="7 5"':''}/>`;
   });
 });
 return {svg,height,x0,x1,xmin,xmax,X,top,bottom:top+ph+dy};
}

// Orthographic projection, equal scale on all three axes, in the aligned NOKOV frame.
function spaceSeries(f){
 const pos=(name,color,k)=>series(name,color,f.data.map(r=>[r[0],r[k],r[k+1],r[k+2]]));
 return [pos('NOKOV',green,1),pos('PX4',blue,4),pos('OpenVINS',purple,7),series('目标',orange,f.sp,true)];
}
function defaultView(f){
 const span=k=>Math.max(...f.sp.map(p=>p[k]))-Math.min(...f.sp.map(p=>p[k]));
 return {az:f.eight&&span(2)>span(1)?1.35:-.22,el:f.eight ? .62 : .40,zoom:1,segment:false};
}
function spacePlot(f,lines,width,height,hidden,view,paper=false){
 const {az,el,zoom,segment}=view, mobile=width<540;
 const sets=lines.map(l=>segment?l.points.filter(p=>p[0]>=f.h&&p[0]<f.l):l.points);
 const lo=[Infinity,Infinity,Infinity],hi=lo.map(()=>-Infinity);
 for(const pts of sets)for(const p of pts)for(let j=0;j<3;j++){
   lo[j]=Math.min(lo[j],p[j+1]);hi[j]=Math.max(hi[j],p[j+1]);
 }
 const span=hi.map((b,j)=>b-lo[j]),unit=Math.max(...span)/(mobile?4:6);
 const step=[1,2,5,10,20,25,50,100,200,500].find(x=>x>=unit)||Math.ceil(unit);
 const axes=span.map((d,k)=>{
   const mid=(lo[k]+hi[k])/2,r=Math.max(d*.53,step*.75);
   return [Math.min(lo[k],mid-r),Math.max(hi[k],mid+r)];
 });
 const [[xmin,xmax],[ymin,ymax],[zmin,zmax]]=axes;
 const c=Math.cos(az),s=Math.sin(az),a=Math.sin(el),b=Math.cos(el);
 const project=(x,y,z)=>[c*x+s*y,a*(s*x-c*y)-b*z];
 const corners=axes[0].flatMap(x=>axes[1].flatMap(y=>axes[2].map(z=>project(x,y,z))));
 const extent=k=>[Math.min(...corners.map(p=>p[k])),Math.max(...corners.map(p=>p[k]))];
 const [left,right]=extent(0),[top,bottom]=extent(1);
 const scale=zoom*Math.min((width-(mobile?124:170))/(right-left),(height-86)/(bottom-top));
 function xy(x,y,z){
   const [u,v]=project(x,y,z);
   return [width/2+(u-(left+right)/2)*scale,height/2-5+(v-(top+bottom)/2)*scale];
 }
 let svg='';
 const edge=(p,q,color='#cfdee8',w=1,dash='')=>{svg+=line(...xy(...p),...xy(...q),color,dash,w)};
 const tick=(k,fn)=>{
   for(let v=Math.ceil(axes[k][0]/step)*step;v<=axes[k][1];v+=step)fn(v);
 };
 const size=paper?16:mobile?11:13;
 const label=(p,dx,dy,str,anchor='middle',bold=false)=>{
   const [x,y]=xy(...p);
   svg+=text(x+dx,y+dy,str,size,bold?ink:gray,anchor,bold?600:400);
 };
 const nearY=c>=0?ymin:ymax,nearX=s>=0?xmax:xmin;
 const xLeft=c>=0?xmin:xmax,yLeft=s>=0?ymin:ymax;
 const base=[[xmin,ymin],[xmax,ymin],[xmax,ymax],[xmin,ymax]].map(([x,y])=>xy(x,y,zmin));
 svg+='<polygon points="'+base.map(p=>p.join(',')).join(' ')+'" fill="#f4f8fb" stroke="#c0d2de"/>';
 // Label the more horizontal edge below the plot and the other along its side.
 const bottomX=Math.abs(c)>=Math.abs(s),side=bottomX?(s>=0?1:-1):(c>=0?-1:1);
 const labelEdge=(p,isBottom,value)=>{
   if(isBottom)label(p,0,17,value);
   else label(p,side*7,4,value,side>0?'start':'end');
 };
 tick(0,x=>{
   edge([x,ymin,zmin],[x,ymax,zmin]);
   if(bottomX||a>.3)labelEdge([x,nearY,zmin],bottomX,x);
 });
 tick(1,y=>{
   edge([xmin,y,zmin],[xmax,y,zmin]);
   if(!bottomX||a>.3)labelEdge([nearX,y,zmin],!bottomX,y);
 });
 const zAxis=[xLeft,yLeft,zmin];
 if(b>.15){
   edge(zAxis,[xLeft,yLeft,zmax],'#91adbf',1.3);
   tick(2,z=>{
     const p=[xLeft,yLeft,z];
     if(z-zmin>.08*(zmax-zmin))label(p,-9,4,z,'end');
     edge(p,[xLeft,yLeft===ymin?ymax:ymin,z],'#d3e0ea',1,'3 5');
   });
   label([xLeft,yLeft,zmax],0,-12,'Z / cm','middle',true);
 }
 const midX=[(xmin+xmax)/2,nearY,zmin],midY=[nearX,(ymin+ymax)/2,zmin];
 label(bottomX?midX:midY,0,38,bottomX?'X / cm':'Y / cm','middle',true);
 if(a>.3){
   const [ux,uy]=xy(...(bottomX?midY:midX));
   svg+='<g transform="translate('+(ux+side*(paper?64:mobile?48:56))+' '+uy+') rotate(-90)">'+
     text(0,4,bottomX?'Y / cm':'X / cm',size,ink,'middle',600)+'</g>';
 }
 // Keep raw data for the cursor and statistics. Bound SVG complexity while rotating.
 for(const i of [2,1,0,3]){
   if(hidden.has(i))continue;
   const pts=sets[i],l=lines[i],stride=Math.max(1,Math.ceil(pts.length/2400));
   let d='';
   for(let j=0;j<pts.length;j+=stride){
     const [,x,y,z]=pts[j],p=xy(x,y,z);
     d+=(j?'L':'M')+fmt(p[0],1)+' '+fmt(p[1],1);
   }
   const last=xy(...pts.at(-1).slice(1));
   svg+='<path d="'+d+'L'+last.join(' ')+'" stroke="'+l.color+'" stroke-width="'+(i===0?2.8:2.2)+'" stroke-linejoin="round" fill="none" opacity="'+(i===1||i===2 ? .82 : 1)+'" '+(l.dash?'stroke-dasharray="8 5"':'')+'/>';
 }
 return {svg,xy};
}

function page(f,mode,hidden=new Set(),view=defaultView(f)){
 const stats=mode===3, chart=stats?null:flightChart(f,mode);
 const title=f.name+' '+f.segment+'闭环 · '+(stats?'跟踪与定位精度':chart.label);
 const subtitle=`${f.session}/${f.folder}     /     目标高度 ${fmt(f.height,0)} cm     /     爬升速度 ${f.speed} m/s     /     ${f.segment} ${fmt(f.stats[0])} s${mode===4&&view.segment?'    /    仅任务段':''}`;
 let svg=rect(0,0,1200,710,'white')+text(36,50,title,28,ink,'start',700)+text(36,83,subtitle,16);
 if(stats){
   svg+=statistics(f);
 }else{
   let legend='',x=1162;
   for(let i=chart.lines.length-1;i>=0;i--){
     if(hidden.has(i))continue;
     const l=chart.lines[i];
     x-=Array.from(l.name).reduce((w,c)=>w+(c.charCodeAt(0)>127?16:10),0);
     legend+=line(x-40,41,x-9,41,l.color,l.dash?'7 5':'',3)+text(x,47,l.name,16,ink);
     x-=58;
   }
   const graph=mode===4?spacePlot(f,chart.lines,1152,577,hidden,view,true):plot(f,mode,chart,1152,hidden,true);
   svg+=legend+'<svg x="24" y="105" width="1152" height="577">'+graph.svg+'</svg>';
 }
 return `<svg xmlns="http://www.w3.org/2000/svg" width="1200" height="710" viewBox="0 0 1200 710" font-family="Noto Sans CJK SC, Microsoft YaHei, sans-serif">${svg}</svg>`;
}

// The HTML tables and the PDF/SVG page use the same labels, values and palette.
const tableTheme={head:'#f3f7fa',sub:'#4b6275',rule:'#e4ebf0',body:'#132e45'};
function assessment(f){
 const rows=f.labels.map((label,i)=>[label,fmt(f.stats[i])]);
 return {
   groups:[[f.segment+'跟踪',rows.slice(0,11)],['相对动捕的定位误差',rows.slice(11)]],
   notes:['高度偏差为估计值减动捕值，正值表示高估。',
          '水平误差为同一时刻估计位置与动捕位置的平面距离。',
          'RMSE 为均方根误差。'+f.segment+'段使用 '+f.frames+' 帧动捕数据。',
          f.eight?'配置目标高度为 '+fmt(f.height)+' cm。':'悬停设定点相对高度为 '+fmt(f.goal[2])+' cm。']
 };
}

function statistics(f){
 const {groups,notes}=assessment(f);
 const {head,sub,rule,body}=tableTheme;
 let svg='';
 groups.forEach(([title,rows],index)=>{
   const x=42+576*index;
   svg+=text(x,135,title,20,body,'start',700)+rect(x,152,540,37,head);
   svg+=text(x+14,177,'指标',16,sub)+text(x+525,177,'本轮结果',16,sub,'end');
   svg+=line(x,189,x+540,189,rule);
   rows.forEach(([label,value],i)=>{
     const y=190+34*i;
     svg+=text(x+14,y+23,label,16,body)+text(x+525,y+23,value,16,body,'end',600);
     svg+=line(x,y+33,x+540,y+33,rule);
   });
 });
 svg+=text(618,440,'统计口径',19,body,'start',700);
 notes.forEach((n,i)=>svg+=text(618,470+i*28,n,16,sub));
 return svg+text(42,609,'坐标与时间对齐',19,body,'start',700)
   +text(42,640,'按每轮配置换算机体位姿，使用起飞前 1 秒的位置与偏航对齐。保留尺度和时间戳，以动捕采样时刻为准线性插值。',16,sub)
   +text(42,669,f.method,16,sub);
}

if(typeof document==='undefined'){
 const flight=JSON.parse(require('node:fs').readFileSync(0,'utf8'));
 process.stdout.write(JSON.stringify({trajectory:page(flight,0),trajectory_3d:page(flight,4),errors:page(flight,1),statistics:page(flight,3)}));
}
