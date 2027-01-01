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
 return {label:'起飞到上锁',axis:axis1,
 lines:[track(f,1,'NOKOV',green),track(f,4,'PX4',blue),track(f,7,'OpenVINS',purple),series('高度目标',orange,f.sp.map(a=>[...a,null]),true)],
 stats:[['悬停时长',fmt(s[0]),'s'],['动捕平均高度',fmt(s[1])],['平均水平距离',fmt(s[6])],['落地后水平距离',fmt(s[10])]],
 note:'实测悬停高度偏差 '+signed(s[4])+' cm，最后 5 秒动捕平均高度为 '+fmt(s[8])+' cm，高度标准差为 '+fmt(s[9])+' cm。'};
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
 const stages=[[0,f.h,'起飞'],[f.h,f.l,'悬停 '+fmt(f.stats[0])+' s'],
               [f.l,f.land,mobile?'降落':'自动降落'],[f.land,xmax,mobile?'上锁':'落地 / 上锁']];
 for(const [a,b,v] of stages) svg+=tick(X((a+b)/2),19,v);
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

function page(f,mode,hidden=new Set()){
 const stats=mode===3, chart=stats?null:flightChart(f,mode);
 const title=f.name+' 闭环 · '+(stats?'悬停跟踪与定位精度':chart.label);
 const subtitle=`${f.session}     /     目标高度 ${fmt(f.height,0)} cm     /     爬升速度 ${f.speed} m/s     /     悬停 ${fmt(f.stats[0])} s`;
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
   svg+=legend+'<g transform="translate(24 105)">'+plot(f,mode,chart,1152,hidden,true).svg+'</g>';
 }
 return `<svg xmlns="http://www.w3.org/2000/svg" width="1200" height="710" viewBox="0 0 1200 710" font-family="Noto Sans CJK SC, Microsoft YaHei, sans-serif">${svg}</svg>`;
}

// The HTML tables and the PDF/SVG page use the same labels, values and palette.
const tableTheme={head:'#f3f7fa',sub:'#4b6275',rule:'#e4ebf0',body:'#132e45'};
function assessment(f){
 const rows=f.labels.map((label,i)=>[label,fmt(f.stats[i])]);
 return {
   groups:[['悬停跟踪',rows.slice(0,11)],['相对动捕的定位误差',rows.slice(11)]],
   notes:['高度偏差为估计值减动捕值，正值表示高估。',
          '水平误差为同一时刻估计位置与动捕位置的平面距离。',
          'RMSE 为均方根误差。悬停段使用 '+f.frames+' 帧动捕数据。',
          '悬停设定点相对高度为 '+fmt(f.goal[2])+' cm。']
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
   +text(42,669,'按 HOVER 进入至 WAIT_LAND 前统计。跟踪偏差使用记录的悬停目标点。本轮数据仅反映短时悬停表现。',16,sub);
}

if(typeof document==='undefined'){
 const flight=JSON.parse(require('node:fs').readFileSync(0,'utf8'));
 process.stdout.write(JSON.stringify({trajectory:page(flight,0),errors:page(flight,1),statistics:page(flight,3)}));
}
