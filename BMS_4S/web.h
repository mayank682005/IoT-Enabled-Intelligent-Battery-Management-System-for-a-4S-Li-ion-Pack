#ifndef WEB_H
#define WEB_H

#include <Arduino.h>


const char index_html[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html><head><meta charset="UTF-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>4S BMS</title>
<style>
body{font-family:"Courier New",monospace;background:#030704;color:#3f3;display:flex;justify-content:center;align-items:center;min-height:100vh;margin:0;
background-image:linear-gradient(rgba(18,16,16,0) 50%,rgba(0,0,0,.25) 50%),linear-gradient(90deg,rgba(255,0,0,.06),rgba(0,255,0,.02),rgba(0,0,255,.06));background-size:100% 4px,6px 100%}
#ah{color:#F00}
.box{width:90%;max-width:650px;background:#070f08;padding:25px;border:2px solid #3f3;box-shadow:0 0 20px rgba(51,255,51,.2)}
.head{border-bottom:1px dashed #3f3;padding-bottom:10px;margin-bottom:20px;font-size:14px}
h1{font-size:18px;margin:15px 0 5px 0;text-transform:uppercase;text-shadow:0 0 8px rgba(51,255,51,.6)}
.grid{display:grid;grid-template-columns:1fr 1fr;gap:10px;margin-bottom:20px}
.cgrid{display:grid;grid-template-columns:repeat(4,1fr);gap:8px;margin-bottom:20px}
.db{border:1px solid #2c2;padding:8px;background:rgba(51,255,51,.02)}
.blink{animation:bl 1s linear infinite}@keyframes bl{50%{opacity:0}}
.cc{border:1px solid #3f3;padding:10px;background:#020502}
.btn-group{margin-bottom:10px;display:flex;gap:10px;flex-wrap:wrap}
button{background:#070f08;border:1px solid #3f3;color:#3f3;padding:8px 12px;cursor:pointer;font-family:inherit;font-size:12px;font-weight:bold}
button.active{background:#3f3;color:#030704}
input[type=range]{-webkit-appearance:none;width:100%;background:#020502;border:1px solid #3f3;height:8px;outline:none}
input[type=range]::-webkit-slider-thumb{-webkit-appearance:none;width:16px;height:16px;background:#3f3;cursor:pointer}
</style></head><body>
<div class="box">
<div class="head">4S_BMS_OS v2.0<br>STATUS: <span id="st" class="blink">ONLINE</span></div>
<h1>&gt; COMMAND CENTER</h1>
<div class="btn-group" style="margin-bottom:15px;">
<button id="btn-chg" onclick="sendCmd('toggleCharger')">CHARGER: LOADING...</button>
<button id="btn-bal" onclick="sendCmd('toggleBal')">BALANCER: LOADING...</button>
<button id="btn-out" onclick="sendCmd('toggleOut')">OUTPUT: LOADING...</button>
</div>
<div class="db" style="margin-bottom:20px;">
CURRENT LIMIT: <span id="lbl-lim">15</span> A
<input type="range" id="sld-lim" min="5" max="30" value="15" onchange="sendLimit(this.value)" oninput="document.getElementById('lbl-lim').innerText=this.value">
</div>
<h1>&gt; CORE TELEMETRY</h1>
<div class="grid">
<div class="db">PACK VOLTAGE: <span id="vt">0.0</span> V</div><div class="db">CURRENT: <span id="it">0.0</span> A</div>
<div class="db">POWER: <span id="wt">0.0</span> W</div><div class="db">CAPACITY: <span id="ah">0.0</span> mAh</div>
<div class="db" style="grid-column: span 2;">OUTPUT STAGE: <span id="out">OFF</span></div>
<div class="db" style="grid-column: span 2;">CHARGER STATUS: <span id="chg">OFF</span></div>
</div>
<h1>&gt; CELL VOLTAGES</h1>
<div class="cgrid">
<div class="db">C1:<span id="c1">0</span>V</div><div class="db">C2:<span id="c2">0</span>V</div>
<div class="db">C3:<span id="c3">0</span>V</div><div class="db">C4:<span id="c4">0</span>V</div>
</div>
<div class="db" style="margin-bottom:20px;">ACTIVE BALANCING: <span id="bal">IDLE</span></div>
<div class="db" style="margin-bottom:20px;">TEMPERATURE (LM35): <span id="tmax">0.0</span> &deg;C</div>
<h1>&gt; GRAPH CONFIGURATION</h1>
<div class="btn-group">
<button id="p_v" class="active" onclick="setParam('v')">VOLTAGE</button>
<button id="p_i" onclick="setParam('i')">CURRENT</button>
<button id="p_w" onclick="setParam('w')">POWER</button>
</div>
<div class="btn-group">
<button id="t_sec" class="active" onclick="setTime('sec')">REAL-TIME (SEC)</button>
<button id="t_min" onclick="setTime('min')">MINUTES</button>
<button id="t_hor" onclick="setTime('hor')">HOURS</button>
</div>
<div class="cc"><canvas id="rc" style="width:100%;height:180px"></canvas></div>
</div>
<script>
let cParam='v';let cTime='sec';let rawData={};
const cv=document.getElementById('rc');
function drawChart(data){
 const W=cv.clientWidth||300,H=180;cv.width=W;cv.height=H;
 const g=cv.getContext('2d');g.clearRect(0,0,W,H);
 if(!data.length)return;
 let mn=Math.min(...data),mx=Math.max(...data);
 if(mx-mn<1e-6){mn-=1;mx+=1}
 const pad=(mx-mn)*0.1;mn-=pad;mx+=pad;
 const L=48,R=6,T=8,B=8;
 g.font='10px Courier New';g.lineWidth=1;
 for(let k=0;k<=4;k++){
  const y=T+(H-T-B)*k/4;
  g.strokeStyle='#071f0a';g.beginPath();g.moveTo(L,y);g.lineTo(W-R,y);g.stroke();
  g.fillStyle='#3f3';g.fillText((mx-(mx-mn)*k/4).toFixed(2),2,y+3);
 }
 g.strokeStyle='#3f3';g.lineWidth=2;g.beginPath();
 data.forEach((v,i)=>{
  const x=L+(W-L-R)*i/((data.length-1)||1);
  const y=T+(H-T-B)*(1-(v-mn)/(mx-mn));
  if(i)g.lineTo(x,y);else g.moveTo(x,y);
 });
 g.stroke();
}
function setParam(p){cParam=p;['v','i','w'].forEach(x=>document.getElementById('p_'+x).classList.toggle('active',x===p));updateChart()}
function setTime(t){cTime=t;['sec','min','hor'].forEach(x=>document.getElementById('t_'+x).classList.toggle('active',x===t));updateChart()}
function updateChart(){
 if(!rawData.v_sec)return;
 let vArr=rawData['v_'+cTime];let iArr=rawData['i_'+cTime];let finalData=[];
 for(let i=0;i<vArr.length;i++){
  if(cParam==='v')finalData.push(vArr[i]);
  else if(cParam==='i')finalData.push(iArr[i]);
  else if(cParam==='w')finalData.push(vArr[i]*iArr[i]);
 }
 drawChart(finalData);
}
function sendCmd(endpoint){fetch('/api/'+endpoint)}
function sendLimit(val){fetch('/api/setLimit?value='+val)}
const balNames=['C1-C2','C3-C4','HALVES'];
setInterval(()=>{fetch('/api/data').then(r=>r.json()).then(d=>{
 rawData=d;
 document.getElementById('vt').innerText=d.total.toFixed(3);
 document.getElementById('it').innerText=d.current.toFixed(3);
 document.getElementById('wt').innerText=(d.total*d.current).toFixed(1);
 document.getElementById('ah').innerText=d.mah.toFixed(0);
 document.getElementById('tmax').innerText=d.tmax.toFixed(1);
 document.getElementById('out').innerText=d.out;
 document.getElementById('chg').innerText=d.chg;
 document.getElementById('btn-chg').innerText='CHARGER: '+(d.chg_req?'ON':'OFF');
 document.getElementById('btn-chg').className=d.chg_req?'active':'';
 for(let i=0;i<4;i++){document.getElementById('c'+(i+1)).innerText=d.cells[i].toFixed(2)}
 let b=[];
 for(let k=0;k<d.bal.length;k++){if(d.bal[k])b.push(balNames[k]);}
 document.getElementById('bal').innerText=b.length?b.join('  '):'IDLE';
 let st=document.getElementById('st');
 st.innerText=d.safety;
 st.style.color=(d.safety==='OPERATIONAL')?'#3f3':'#f33';
 document.getElementById('btn-bal').innerText='BALANCER: '+(d.b_en?'ON':'OFF');
 document.getElementById('btn-bal').className=d.b_en?'active':'';
 document.getElementById('btn-out').innerText='OUTPUT: '+(d.d_en?'ON':'OFF');
 document.getElementById('btn-out').className=d.d_en?'active':'';
 if(!document.getElementById('sld-lim').matches(':focus')){
  document.getElementById('sld-lim').value=d.c_lim;
  document.getElementById('lbl-lim').innerText=d.c_lim;
 }
 updateChart();});},1000);
</script></body></html>
)rawliteral";

#endif

