(function(root){
const TAU=Math.PI*2, DEG=Math.PI/180, MIN_L=4, MAX_L=6, TH=0, TOL=.25, STEP=TAU/8, COAST_SECONDS=3.5, PARK_ANGLE=Math.PI/2, RECOVERY_SECONDS=1.5;
const states=['IDLE','INITIALIZE','CALIBRATE','FLIGHT CONTROL','FAULT','STOP / RECOVERY'];
const details={
'IDLE':'Await start command. Actuator commands inhibited.',
'INITIALIZE':'Check modeled sensor and actuator interfaces.',
'CALIBRATE':'Establish joint orientation and wire reference.',
'FLIGHT CONTROL':'Track vertical figure-eight waypoints; coordinate steering and shaft extension.',
'FAULT':'Sensor fault latched. Normal flight commands inhibited; failsafe shaft retraction and forward hinge parking modeled.',
'STOP / RECOVERY':'Restore modeled feedback, return hinge to flight orientation, then manually return to IDLE.'};
const clamp=(x,a,b)=>Math.max(a,Math.min(b,x));
const norm=v=>{let n=Math.hypot(...v);return v.map(x=>x/n);};
const smoothstep=x=>x*x*(3-2*x);
const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
// A vertical figure-eight angular sweep, with depth varying due to telescoping shaft.
const pathPhase=ph=>ph+Math.PI/2;
const targetLength=ph=>MIN_L+(MAX_L-MIN_L)*Math.cos(pathPhase(ph))**2;
const pos=(ph,offset=0,len=targetLength(ph))=>{
 const t=pathPhase(ph),L=targetLength(ph),x=2.8*Math.sin(t),z=2.35+1.35*Math.sin(2*t),y=Math.sqrt(Math.max(0,L*L-x*x-z*z)),dir=norm([x,y,z]);
 const c=Math.cos(offset),s=Math.sin(offset);
 return [len*dir[0],len*(dir[1]*c-dir[2]*s),len*(dir[1]*s+dir[2]*c)];
};
class Model{
 constructor(){this.reset();}
 reset(){this.t=0;this.state='IDLE';this.elapsed=0;this.phase=0;this.theta=TH;this.length=MIN_L;this.extensionRate=0;this.rate=0;this.omega=0;this.u=0;this.phaseU=0;this.laps=0;this.sensor=true;this.trail=[];this.history=[];this.event='Ready for start';this.disturb=0;this.auto=false;this.injected=false;this.bumped=false;this.lastSample=0;this.loopTime=0;this.voltage=0;this.current=0;this.power=0;this.energy=0;this.lapEnergy=0;this.lastLapEnergy=null;this.powerHistory=[];this.speedHistory=[];this.tipSpeed=0;this.coast=null;this.hingeAngle=0;this.recoveryHingeStart=0;this.log=[['0.0','IDLE','Ready for start']];}
 get coasting(){return this.coast!==null;}
 get shutdownStatus(){return this.coasting?'COASTING (MODELED)':'MOTION SETTLED (MODELED)';}
 ready(){if(this.state==='FAULT')return !this.coasting;if(this.state==='STOP / RECOVERY')return !this.coasting&&this.sensor&&this.elapsed>=RECOVERY_SECONDS&&this.hingeAngle<=1e-6;return this.elapsed>={INITIALIZE:1.2,CALIBRATE:1.7}[this.state]||!['INITIALIZE','CALIBRATE'].includes(this.state);}
 beginCoast(retract=false){this.u=0;this.phaseU=0;this.extensionRate=0;this.disturb=0;if(Math.abs(this.omega)+Math.abs(this.rate)>0.001||(retract&&(this.length>MIN_L||this.hingeAngle<PARK_ANGLE)))this.coast={elapsed:0,omega:this.omega,rate:this.rate,length0:this.length,hinge0:this.hingeAngle,retract};else{this.coast=null;this.omega=0;this.rate=0;this.tipSpeed=0;}}
 coastStep(dt){if(!this.coast){this.omega=0;this.rate=0;return;}const c=this.coast,T=COAST_SECONDS,a=c.elapsed/T,b=Math.min(1,(c.elapsed+dt)/T);
 // Integrate a quadratic velocity decay over the step, so position is continuous and velocity reaches zero smoothly.
 const integral=T*((1-a)**3-(1-b)**3)/3;
 this.phase+=c.omega*integral;this.theta+=c.rate*integral;this.omega=c.omega*(1-b)**2;this.rate=c.rate*(1-b)**2;c.elapsed=b*T;
 // Independent modeled fail-safe return; normal steering and shaft commands remain inhibited.
 if(c.retract){const smooth=smoothstep(b);this.length=MIN_L+(c.length0-MIN_L)*(1-smooth);this.hingeAngle=c.hinge0+(PARK_ANGLE-c.hinge0)*smooth;}
 if(b===1){this.coast=null;this.omega=0;this.rate=0;this.event=this.state==='FAULT'?'Modeled motion settled — shaft fully retracted; hinge parked at 90°; fault remains latched':'Modeled motion settled — recovery check';this.log.unshift([this.t.toFixed(1),this.state,this.event]);}}

 can(next){if(next===this.state)return false;if(next==='FAULT')return this.state==='FLIGHT CONTROL';if(next==='STOP / RECOVERY')return ['INITIALIZE','CALIBRATE','FLIGHT CONTROL'].includes(this.state)||(this.state==='FAULT'&&this.ready());return (this.state==='IDLE'&&next==='INITIALIZE')||(this.state==='INITIALIZE'&&next==='CALIBRATE'&&this.ready())||(this.state==='CALIBRATE'&&next==='FLIGHT CONTROL'&&this.ready())||(this.state==='STOP / RECOVERY'&&next==='IDLE'&&this.ready());}
 set(next){if(!this.can(next))return false;let prev=this.state;this.state=next;this.elapsed=0;if(next==='FAULT'){this.sensor=false;this.beginCoast(true);this.event='Sensor dropout — normal commands inhibited; failsafe retraction, hinge tilt and coast modeled';}else if(next==='STOP / RECOVERY'){if(prev!=='FAULT')this.beginCoast();this.sensor=true;this.recoveryHingeStart=this.hingeAngle;this.event=prev==='FAULT'?'Manual recovery requested — feedback restored; hinge returning to flight orientation':this.coasting?'Normal stop — commands inhibited; passive coast modeled':'Recovery requested — waiting for checks';}else if(next==='FLIGHT CONTROL'){this.event='Vertical figure-eight tracking and shaft control enabled';this.loopTime=0;this.phase=0;this.hingeAngle=0;this.laps=0;this.lapEnergy=0;this.lastLapEnergy=null;this.history=[];this.trail=[];this.theta=TH;this.length=MIN_L;this.extensionRate=0;this.rate=0;}else if(next==='IDLE'){this.event='Reset completed — normal flight remains inhibited';this.coast=null;this.extensionRate=0;this.rate=0;this.omega=0;this.u=0;}else this.event=details[next];this.log.unshift([this.t.toFixed(1),next,this.event]);return true;}
 perturb(){if(this.state==='FLIGHT CONTROL'){this.disturb=.8;this.event='Flow disturbance injected';this.log.unshift([this.t.toFixed(1),'DISTURBANCE','Transient modeled flow load']);}}
 get error(){const a=pos(this.phase,this.theta,this.length),b=pos(this.phase);return Math.hypot(...a.map((x,i)=>x-b[i]));}
 get shaftMode(){return this.state==='FAULT'?(this.length>MIN_L+1e-6?'RETRACTING':'RETRACTED'):this.state!=='FLIGHT CONTROL'?'HOLD':this.extensionRate>.03?'EXTENDING':this.extensionRate<-.03?'RETRACTING':'HOLD';}
 get region(){const k=Math.cos(pathPhase(this.phase))**2;return k>.80?'CROSSOVER':k<.20?'OUTER EDGE':'TRANSIT';}
 get waypoint(){return (Math.floor(((this.phase%TAU+TAU)%TAU)/STEP)+1)%8;}
 step(dt){
  this.t+=dt;this.elapsed+=dt;
  if(this.auto){
   if(this.state==='IDLE'&&this.elapsed>.9&&this.log.length===1)this.set('INITIALIZE');
   else if(this.state==='INITIALIZE'&&this.ready())this.set('CALIBRATE');
   else if(this.state==='CALIBRATE'&&this.ready())this.set('FLIGHT CONTROL');
   else if(this.state==='FLIGHT CONTROL'){
    if(this.loopTime>5&&!this.bumped){this.perturb();this.bumped=true;}
    if(this.loopTime>14.5&&!this.injected){this.injected=true;this.set('FAULT');}
   } else if(this.state==='FAULT'&&this.ready()&&this.elapsed>COAST_SECONDS+.7)this.set('STOP / RECOVERY');
   else if(this.state==='STOP / RECOVERY'&&this.ready()){this.set('IDLE');this.auto=false;}
  }
  const flight=this.state==='FLIGHT CONTROL', previousLaps=this.laps, previousTip=pos(this.phase,this.theta,this.length);
  if(flight){this.loopTime+=dt;const err=TH-this.theta;this.u=clamp(7*err-2.8*this.rate,-1.0,1.0);const dist=this.disturb>0?.85:0;this.disturb=Math.max(0,this.disturb-dt);this.rate+=(this.u+dist-.6*this.rate)*dt;this.theta=clamp(this.theta+this.rate*dt,TH-.25,TH+.25);// Illustrative variable-speed schedule: an extended shaft sweeps faster than a retracted shaft.
const desiredOmega=.55+1.0*(this.length-MIN_L)/(MAX_L-MIN_L);this.phaseU=clamp(3*(desiredOmega-this.omega),-1,1);this.omega+=clamp(10*(desiredOmega-this.omega),-5,5)*dt;const prev=this.phase;this.phase+=this.omega*dt;const requested=targetLength(this.phase);this.extensionRate=clamp((requested-targetLength(prev))/dt+8*(targetLength(prev)-this.length),-3,3);this.length=clamp(this.length+this.extensionRate*dt,MIN_L,MAX_L);if(Math.floor(prev/STEP)!==Math.floor(this.phase/STEP)&&this.disturb<=0)this.event='Waypoint W'+this.waypoint+' selected';}
  else{this.u=0;this.extensionRate=0;this.phaseU=0;this.disturb=0;this.coastStep(dt);if(this.state==='STOP / RECOVERY'&&this.sensor&&!this.coasting){this.hingeAngle=this.recoveryHingeStart*(1-smoothstep(clamp(this.elapsed/RECOVERY_SECONDS,0,1)));}}
  const currentTip=pos(this.phase,this.theta,this.length);this.tipSpeed=(flight||this.coasting||this.omega>.001)?Math.hypot(...currentTip.map((v,i)=>v-previousTip[i]))/dt:0;
  // Illustrative unloaded speed-to-voltage model with fixed 20-ohm electrical load.
  // Not measured or predicted electrical performance. Energy is integrated over time.
  this.voltage=2*Math.abs(this.omega)/(.9/1.1);
  this.current=this.voltage/20;this.power=this.voltage*this.current;
  const dE=this.power*dt;this.energy+=dE;this.lapEnergy+=dE;
  if(flight){
   this.laps=Math.floor(this.phase/TAU);
   if(this.laps>previousLaps){this.lastLapEnergy=this.lapEnergy;this.lapEnergy=0;}
  }
  if(this.t-this.lastSample>.06){this.lastSample=this.t;if(flight||this.coasting){this.trail.push(pos(this.phase,this.theta,this.length));if(this.trail.length>210)this.trail.shift();}this.history.push([this.t,this.sensor?this.error:null]);this.powerHistory.push([this.t,this.power]);this.speedHistory.push([this.t,this.tipSpeed]);while(this.speedHistory.length>360)this.speedHistory.shift();while(this.powerHistory.length>360)this.powerHistory.shift();while(this.history.length>360)this.history.shift();}
 }
}
// The shaft tip is the leading-edge pivot, not the wing center. Rotation about the
// spanwise hinge folds the trailing edge outward along the shaft at 90 degrees,
// rather than sending it through the telescoping rod.
function wingPose(phase,theta,length,hingeAngle){
 const q=pos(phase,theta,length),shaftDir=norm(q);
 const ahead=pos(phase+.015),behind=pos(phase-.015),tangent=norm(ahead.map((v,i)=>v-behind[i]));
 const span=norm(cross(tangent,shaftDir)),chord=norm(cross(shaftDir,span));
 const c=Math.cos(hingeAngle),s=Math.sin(hingeAngle);
 const hingedChord=chord.map((v,i)=>v*c-shaftDir[i]*s);
 const hingedNormal=shaftDir.map((v,i)=>v*c+chord[i]*s);
 const at=(u,v,z=0)=>q.map((a,i)=>a+u*span[i]+(v-.28)*hingedChord[i]+z*hingedNormal[i]);
 return {pivot:q,shaftDir,span,chord:hingedChord,normal:hingedNormal,at};
}
const C={bg:'#071522',panel:'#0c2031',panel2:'#102a3c',edge:'#24465b',white:'#EAF5FC',muted:'#9DB7C8',cyan:'#62D5EA',blue:'#4E9DDE',pale:'#84BCD7',mint:'#66E3B1',red:'#FC8089',amber:'#F5BD6B'};
function render(ctx,m,angle=-.20){
 const W=1440,H=810;ctx.clearRect(0,0,W,H);ctx.fillStyle=C.bg;ctx.fillRect(0,0,W,H);
 function rr(x,y,w,h,r,fill,stroke){ctx.beginPath();ctx.roundRect(x,y,w,h,r);if(fill){ctx.fillStyle=fill;ctx.fill();}if(stroke){ctx.strokeStyle=stroke;ctx.lineWidth=1;ctx.stroke();}}
 function tx(str,x,y,size=18,color=C.white,weight='400',align='left'){ctx.font=weight+' '+size+'px Arial';ctx.textAlign=align;ctx.textBaseline='middle';ctx.fillStyle=color;ctx.fillText(str,x,y);}
 function ln(points,col,width=2,dash=[]){ctx.beginPath();ctx.setLineDash(dash);points.forEach((p,i)=>i?ctx.lineTo(...p):ctx.moveTo(...p));ctx.strokeStyle=col;ctx.lineWidth=width;ctx.lineCap='round';ctx.lineJoin='round';ctx.stroke();ctx.setLineDash([]);}
 function poly(points,fill,stroke=null,width=1){ctx.beginPath();points.forEach((p,i)=>i?ctx.lineTo(...p):ctx.moveTo(...p));ctx.closePath();ctx.fillStyle=fill;ctx.fill();if(stroke){ctx.strokeStyle=stroke;ctx.lineWidth=width;ctx.stroke();}}
 function dot(p,r,fill,stroke=null){ctx.beginPath();ctx.arc(p[0],p[1],r,0,TAU);ctx.fillStyle=fill;ctx.fill();if(stroke){ctx.strokeStyle=stroke;ctx.lineWidth=1.5;ctx.stroke();}}
 const active=m.state==='FAULT'?C.red:m.state==='FLIGHT CONTROL'?C.mint:C.cyan;
 tx('MARINE KITE',40,34,18,C.cyan,'700');tx('Kite Flight Demonstrator',40,68,30,C.white,'700');tx('TEAM 01  /  CDR  /  CONCEPTUAL MODEL',1400,34,14,C.muted,'700','right');
 rr(36,105,895,558,18,C.panel,C.edge);rr(950,105,454,558,18,C.panel,C.edge);
 tx('01  /  3D MOTION ENVELOPE',60,132,14,C.cyan,'700');tx('Telescoping shaft · curved 3D flight path · illustrative geometry',60,156,15,C.muted);
 // Orthographic oblique view of vertical sweep, with changing shaft depth.
 const ca=Math.cos(angle),sa=Math.sin(angle),S=83,ox=460,oy=505;
 const P=p=>{let x=p[0]*ca-p[1]*sa,y=p[0]*sa+p[1]*ca;return [ox+S*x,oy+S*(y*.20-p[2]*.90)];};
 const pv=P([0,0,0]),q=pos(m.phase,m.theta,m.length),qp=P(q),target=pos(m.waypoint*STEP),tp=P(target);
 const path=Array.from({length:241},(_,i)=>P(pos(TAU*i/240)));
 ctx.save();ctx.beginPath();ctx.rect(48,180,870,420);ctx.clip();
 for(let i=-4;i<=4;i++){ln([P([i,-1,-.85]),P([i,5,-.85])],'#173449',1);ln([P([-4,i,-.85]),P([4,i,-.85])],'#173449',1);}
 for(let i=0;i<8;i++)ln([pv,P(pos(i*STEP))],'#285167',1,[4,6]);
 // projected tolerance region around reference; visual, not exact 3D swept tube
 ln(path,'rgba(67,156,203,.19)',TOL*2*S*.83);
 ln(path,C.cyan,3);
 for(let i=0;i<8;i++){const p=P(pos(i*STEP));dot(p,4,i===m.waypoint&&m.state==='FLIGHT CONTROL'?C.mint:C.pale);}
 const arrow=(ph)=>{let x=P(pos(ph)),y=P(pos(ph+.025)),a=Math.atan2(y[1]-x[1],y[0]-x[0]);poly([[x[0]+10*Math.cos(a),x[1]+10*Math.sin(a)],[x[0]-7*Math.cos(a)+5*Math.sin(a),x[1]-7*Math.sin(a)-5*Math.cos(a)],[x[0]-7*Math.cos(a)-5*Math.sin(a),x[1]-7*Math.sin(a)+5*Math.cos(a)]],C.cyan);};
 for(let i=0;i<8;i++)arrow((i+.42)*STEP);
 const center=P(pos(Math.PI/2)),left=P(pos(Math.PI)),right=P(pos(0));
 dot(center,8,'rgba(245,189,107,.22)',C.amber);
 for(const edge of [left,right])dot(edge,7,'rgba(102,227,177,.20)',C.mint);
 if(m.trail.length>1)ln(m.trail.map(P),C.blue,2.5);
 // fixed base with tripod and shaded components
 const tube=(a,b,width,base,highlight)=>{ln([P(a),P(b)],'#06111A',width+4);ln([P(a),P(b)],base,width);ln([P(a),P(b)],highlight,Math.max(2,width*.26));};
 for(let i=0;i<3;i++){let ph=i*TAU/3+.4;tube([0,0,-.43],[1.0*Math.cos(ph),1.0*Math.sin(ph),-1.10],15,'#718794','#A5BBC3');}
 tube([0,0,-1.08],[0,0,-.22],24,'#708998','#B4CEDB');
 function box(center,w,d,h,fill){let [x,y,z]=center;let a=P([x-w/2,y-d/2,z]),b=P([x+w/2,y-d/2,z]),c=P([x+w/2,y+d/2,z]),e=P([x-w/2,y+d/2,z]);let A=P([x-w/2,y-d/2,z+h]),B=P([x+w/2,y-d/2,z+h]),D=P([x+w/2,y+d/2,z+h]),E=P([x-w/2,y+d/2,z+h]);poly([a,b,B,A],fill,'#34586A',1.2);poly([b,c,D,B],'#31627C','#34586A');poly([c,e,E,D],'#254F66','#34586A');poly([A,B,D,E],'#729CB4','#9CC3D5');}
 box([0,0,-.4],1.05,.8,.5,'#497F9D');box([.51,-.05,-.34],.35,.47,.38,'#536878');dot(pv,14,'#98C6D3','#D3E5EC');
 // Two nested shaft sections, with fixed outer sleeve and visible sliding inner rod.
 const shaftDir=norm(q),sleeve=shaftDir.map(v=>v*3.55);
 tube([0,0,0],sleeve,19,'#527C96','#9ABDD2');
 tube(sleeve,q,10,'#A5CEDD','#E2F4F8');dot(P(sleeve),10,'#456F85','#BAD4DE');dot(qp,7.5,'#8FC1D6','#CFF4F9');
 // CAD-style solid tapered wings, separate angled tip plates and a blue shaft-end
 // bearing housing. All parts retain their existing leading-edge pivot kinematics.
 const pose=wingPose(m.phase,m.theta,m.length,m.hingeAngle);
 const fixed=wingPose(m.phase,m.theta,m.length,0);
 const wing=(u,v,z=0)=>pose.at(u,v,z);
 // Scale the entire housing and bearing about the unchanged shaft-tip pivot.
 const HINGE_SCALE=.75;
 const bracket=(along,u,w)=>q.map((v,i)=>v+HINGE_SCALE*(along*shaftDir[i]+u*fixed.span[i]+w*fixed.chord[i]));
 const faces=[];
 const depth=p=>.90*(p[0]*sa+p[1]*ca)+.20*p[2];
 const face=(pts,fill,stroke='#253645',width=.8)=>faces.push({pts,fill,stroke,width,depth:pts.reduce((n,p)=>n+depth(p),0)/pts.length});
 // Long rectangular neck from the shaft, tapering into a rounded hinge boss.
 // Two substantial blue cheek plates surround the exposed steel bearing.
 const outline=[[-.51,-.17],[-.22,-.27],[.035,-.26],[.145,-.17],[.18,0],[.145,.17],[.035,.26],[-.22,.27],[-.51,.17]];
 for(const sign of [-1,1]){
  const inner=sign*.095,outer=sign*.235;
  face(outline.map(([a,w])=>bracket(a,outer,w)),sign===1?'#8AB5CB':'#55859F','#29495A',1.15);
  for(let i=0;i<outline.length;i++){
   const [a,w]=outline[i],[b,x]=outline[(i+1)%outline.length];
   face([bracket(a,inner,w),bracket(b,inner,x),bracket(b,outer,x),bracket(a,outer,w)],i<4?'#4E7890':'#6E9CB5','#29495A');
  }
 }
 face([bracket(-.51,-.235,-.17),bracket(-.51,.235,-.17),bracket(-.51,.235,.17),bracket(-.51,-.235,.17)],'#719EB7','#34586A');
 // Render a real annular boss and pin, rather than an oversized dot over the joint.
 const bearing=(u,r,a)=>bracket(r*Math.cos(a),u,r*Math.sin(a));
 for(const sign of [-1,1]){
  for(let i=0;i<20;i++){
   const a=i*TAU/20,b=(i+1)*TAU/20,u=sign*.242;
   face([bearing(u,.113,a),bearing(u,.113,b),bearing(u,.074,b),bearing(u,.074,a)],i<10?'#BFCBD0':'#657781','#3C4B54',.5);
   face([bearing(u,.073,a),bearing(u,.073,b),bearing(sign*.254,.05,b),bearing(sign*.254,.05,a)],'#424B51','#303C43',.4);
  }
 }
 // A light steel spanwise hinge pin extends through the stationary blue clevis.
 // Keep the slim pin long enough to reach both unchanged wing roots (±.225).
 const pin=(u,a)=>bearing(u/HINGE_SCALE,.048,a);
 for(let i=0;i<12;i++){
  const a=i*TAU/12,b=(i+1)*TAU/12;
  face([pin(-.235,a),pin(-.235,b),pin(.235,b),pin(.235,a)],i<6?'#C3CDD1':'#72838A','#43535C',.4);
 }
 // The reference has a narrow, almost straight leading edge and a strongly
 // tapered trailing edge. Four uninterrupted charcoal panels on each half
 // retain the silhouette, with thin seams and gently faceted airfoil thickness.
 const sections=[
  [.225,.28,-.28,.055],
  [.49,.26,-.23,.051],
  [.76,.235,-.17,.043],
  [1.03,.21,-.106,.036],
  [1.36,.18,-.041,.027]
 ];
 for(const sign of [-1,1]){
  const profile=([u,le,te,t])=>[wing(sign*u,le,0),wing(sign*u,le+(te-le)*.31,t),wing(sign*u,te,0),wing(sign*u,le+(te-le)*.31,-t)];
  const rings=sections.map(profile);
  for(let j=0;j<rings.length-1;j++){
   const a=rings[j],b=rings[j+1];
   for(let k=0;k<4;k++){
    const next=(k+1)%4;
    face([a[k],a[next],b[next],b[k]],['#575C60','#464B50','#383D41','#505559'][k],'#262C30',.75);
   }
  }
  face(rings[0],'#3D4247','#31383D');
  // Broad polygonal end fence, projecting across the airfoil on both sides.
  const tip=(u,v,z)=>wing(sign*u,v,z);
  const plate=[[1.36,.235,-.115],[1.36,.235,.12],[1.42,.13,.145],[1.42,-.12,.105],[1.42,-.15,-.08]];
  for(const dz of [-.018,.018]){
   face(plate.map(([u,v,z])=>tip(u+dz,v,z)),dz>0?'#92979A':'#62696C','#31383D',1);
  }
  for(let j=0;j<plate.length;j++){
   const [u,v,z]=plate[j],[a,b,c]=plate[(j+1)%plate.length];
   face([tip(u-.018,v,z),tip(a-.018,b,c),tip(a+.018,b,c),tip(u+.018,v,z)],'#565F64','#31383D',.8);
  }
 }
 // Depth order follows the camera so the visible wing, plates and bracket
 // occlude one another as the user rotates the view.
 faces.sort((a,b)=>a.depth-b.depth).forEach(f=>poly(f.pts.map(P),f.fill,f.stroke,f.width));
 if(m.state==='FLIGHT CONTROL'){dot(tp,10,'rgba(102,227,177,.18)',C.mint);dot(tp,3,C.mint);}
 ctx.restore();
 rr(60,181,178,112,10,'#102a3c',C.edge);
 tx('SHAFT MOTION',74,195,11,C.muted,'700');
 tx(m.shaftMode,74,216,19,m.state==='FAULT'?C.red:C.amber,'700');
 tx(m.region+'  ·  '+m.length.toFixed(2)+' in',74,237,13,C.white);tx('Kite speed  '+m.tipSpeed.toFixed(1)+' in/s',74,255,13,C.muted);
 tx('Hinge tilt  '+(m.hingeAngle/DEG).toFixed(0)+'°',74,275,13,m.state==='FAULT'?C.red:C.muted);
 // concise legend
 ln([[66,616],[100,616]],C.cyan,3);tx('Reference path',110,616,14,C.muted);ln([[244,616],[278,616]],'#376D83',9);tx('±0.25 in projected band',288,616,14,C.muted);dot([500,616],5,C.mint);tx('Retracted edges',513,616,14,C.muted);dot([645,616],5,C.amber);tx('Extended crossover',658,616,14,C.muted);
 tx('02  /  RASPBERRY PI 4  ·  OPERATOR GUI',976,132,14,C.cyan,'700');
 rr(975,151,405,58,10,C.panel2,C.edge);dot([994,172],5,active);tx(m.state,1007,172,21,active,'700');
 tx(m.state==='FAULT'?(m.coasting?'Coast · retract · hinge tilt (modeled)':'Settled · shaft retracted · hinge 90°'):m.state==='STOP / RECOVERY'?(m.coasting?'Commands inhibited · kite coasting (modeled)':'Recovery check · normal flight inhibited'):(m.sensor?'Position feedback valid':'Position feedback invalid'),994,194,13,m.state==='FAULT'?C.red:m.coasting?C.amber:C.muted);
 const err=m.sensor?Math.abs(m.error):null;
 const kv=(label,value,x,y,color=C.white,size=21)=>{tx(label,x,y,11,C.muted,'700');tx(value,x,y+20,size,color,'700');};
 rr(975,220,405,116,10,'#102c3a',C.edge);
 tx('GENERATOR OUTPUT  /  ILLUSTRATIVE',990,233,11,C.cyan,'700');
 tx(m.power.toFixed(3)+' W',990,260,30,C.mint,'700');
 tx((Math.abs(m.omega)*60/TAU).toFixed(1)+' cpm',1364,260,22,C.white,'700','right');
 tx('INSTANTANEOUS POWER',990,282,10,C.muted,'700');tx('CYCLES PER MINUTE',1364,282,10,C.muted,'700','right');
 ln([[990,291],[1364,291]],C.edge,1);
 tx(m.voltage.toFixed(2)+' V',990,312,19,C.white,'700');tx((m.current*1000).toFixed(1)+' mA',1168,312,19,C.white,'700','center');
 tx('20 Ω load',1364,312,12,C.muted,'400','right');
 kv('TOTAL ENERGY',m.energy.toFixed(2)+' J',978,351,C.white);kv('LAST COMPLETE CYCLE',m.lastLapEnergy===null?'—':m.lastLapEnergy.toFixed(2)+' J',1180,351,C.white);
 kv('3D TRACKING ERROR',err===null?'—':err.toFixed(3)+' in',978,400,err===null?C.red:err<=TOL?C.mint:C.amber);kv('COMPLETED CYCLES',String(m.laps),1180,400);
 tx('Limit ±0.250 in',978,437,11,C.muted);tx('Target '+(m.state==='FLIGHT CONTROL'?'W'+m.waypoint:'—'),1180,437,11,C.muted);
 kv('STEERING COMMAND',m.u.toFixed(2)+' pu',978,458);kv('SHAFT LENGTH',m.sensor?m.length.toFixed(2)+' / 6 in':'—',1180,458);
 function chart(title,data,x,y,w,h,lim,lineColor,threshold){
  tx(title,x,y-12,10,C.muted,'700');rr(x,y,w,h,7,'#081A29',C.edge);
  const Y=e=>y+h-6-Math.min(lim,Math.abs(e))/lim*(h-12);
  if(threshold){ln([[x+5,Y(threshold)],[x+w-5,Y(threshold)]],C.amber,1,[4,3]);tx('0.25',x+w-6,Y(threshold)-7,9,C.amber,'400','right');}
  const begin=Math.max(0,m.t-15);let seg=[];for(const [t,e] of data){if(t<begin||e===null){if(seg.length>1)ln(seg,lineColor,1.9);seg=[];continue;}seg.push([x+5+(t-begin)/15*(w-10),Y(e)]);}if(seg.length>1)ln(seg,lineColor,1.9);
 }
 chart('TRACKING ERROR',m.history,978,518,126,106,.4,C.cyan,TOL);
 chart('KITE SPEED',m.speedHistory,1114,518,126,106,8,C.amber,0);
 chart('POWER (W)',m.powerHistory,1250,518,126,106,.8,C.mint,0);
 tx('0–0.4 in',978,637,10,C.muted);tx('0–8 in/s',1114,637,10,C.muted);tx('0–0.8 W',1250,637,10,C.muted);
 tx('03  /  FINITE STATE MACHINE',40,690,14,C.cyan,'700');tx('Active state highlighted   ·   fault override from active flight',1400,690,14,C.muted,'400','right');
 const normal=[['IDLE',40,175],['INITIALIZE',265,175],['CALIBRATE',490,175],['FLIGHT CONTROL',715,205],['STOP / RECOVERY',1190,210]];
 function stateBox(st,x,y,w,h){let cur=m.state===st;rr(x,y,w,h,8,cur?(st==='FAULT'?'#592B35':'#16473F'):C.panel,cur?active:C.edge);tx(st,x+w/2,y+h/2,14,cur?active:C.muted,'700','center');}
 function connect(points){ln(points,C.muted,1.5);let a=points[points.length-2],b=points[points.length-1],ang=Math.atan2(b[1]-a[1],b[0]-a[0]);poly([[b[0],b[1]],[b[0]-7*Math.cos(ang)+4*Math.sin(ang),b[1]-7*Math.sin(ang)-4*Math.cos(ang)],[b[0]-7*Math.cos(ang)-4*Math.sin(ang),b[1]-7*Math.sin(ang)+4*Math.cos(ang)]],C.muted);}
 normal.forEach(([st,x,w],i)=>{stateBox(st,x,706,w,39);if(i<normal.length-1)connect([[x+w+4,725],[normal[i+1][1]-5,725]]);});
 stateBox('FAULT',980,747,170,31);
 connect([[922,738],[946,738],[946,763],[976,763]]);
 connect([[1153,763],[1170,763],[1170,739],[1186,739]]);
 tx('Time '+m.t.toFixed(1)+' s   |   '+m.event,40,789,14,C.muted);
 }
 root.KiteModel={Model,render,states,details,pos,targetLength,wingPose};
})(typeof globalThis!=='undefined'?globalThis:this);
